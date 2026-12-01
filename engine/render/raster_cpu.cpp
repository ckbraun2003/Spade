#include "render/raster_cpu.hpp"
#include "render/segmentation.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "core/fp32_math.hpp"
#include "render/layer_gate.hpp"
#include "render/pbr_lite.hpp"
#include "render/raymarch.hpp"
#include "render/shadow.hpp"

namespace spade::render {

namespace {

// ---------------------------------------------------------------------------
// Camera-space math -- a DIRECT, UNCHANGED port of the wireframe rasterizer's
// own local Vec3/ScreenPoint/ViewContext/rasterization block (down to
// variable names). This block has zero dependency on RenderScene's concrete
// type -- it only ever touches a plain double Vec3/ScreenPoint -- so there is
// nothing scene-specific to adapt; see raster_cpu.hpp's own header for why
// porting it verbatim (rather than reworking it around glm::vec3/float) is
// the deliberate, lower-risk choice: it is the wireframe rasterizer's own
// thoroughly-commented, already-correct camera/projection/depth code, and
// this task is to port the rasterizer, not redesign it. Only the WORLD-SPACE
// GEOMETRY drawing functions further below (draw_mesh_item and the overlay
// passes) read RenderScene-typed inputs and are new/adapted.
// ---------------------------------------------------------------------------

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Rotates `v` by the unit quaternion q=(w,x,y,z) -- the standard optimized
// form: v' = v + 2*w*(u x v) + 2*(u x (u x v)), u = q.xyz.
Vec3 rotateByQuat(const double q[4], const Vec3& v) {
    const Vec3 u{q[1], q[2], q[3]};
    const Vec3 uCrossV = cross(u, v);
    return v + (uCrossV * (2.0 * q[0])) + (cross(u, uCrossV) * 2.0);
}

void quatConjugate(const double q[4], double out[4]) {
    out[0] = q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = -q[3];
}

struct ViewContext {
    double camPos[3];
    double camOrientationConj[4];  // world-to-camera rotation = conj(pose orientation)
    double fovY;
    double nearP;
    double farP;
    uint32_t width;
    uint32_t height;
};

Vec3 worldToCameraSpace(const ViewContext& vc, const Vec3& p) {
    const Vec3 rel{p.x - vc.camPos[0], p.y - vc.camPos[1], p.z - vc.camPos[2]};
    return rotateByQuat(vc.camOrientationConj, rel);
}

struct ScreenPoint {
    double x = 0.0, y = 0.0, invDepth = 0.0;
};

// tan32() (S7a Task R6; RELOCATED to render/scene.hpp at Task R8 fix round 1,
// review Minor 3) -- the interim wireframe rasterizer this replaced called
// std::tan() directly, which was legal there (it lived outside this
// engine's determinism contract); this file lives under
// engine/render/, which IS scanned by
// tools/tests/test_m1b_bar.cpp's BitPortability.NoLibmTranscendentalInEngineSource,
// so it uses scene.hpp's shared, sin32/cos32-built tan32() instead -- now
// render/raymarch.cpp's identical camera-ray need reads the SAME function
// rather than a second copy that could disagree with this one by a ulp.
//
// Projects an ALREADY near/far-valid camera-space point (pc.z in
// [-farP, -nearP]) to screen space. invDepth = 1/-pc.z (larger = closer).
ScreenPoint projectCameraSpace(const ViewContext& vc, const Vec3& pc) {
    const double f = 1.0 / tan32(vc.fovY * 0.5);
    const double aspect = static_cast<double>(vc.width) / static_cast<double>(vc.height);
    const double invNegZ = 1.0 / (-pc.z);
    const double xNdc = (f / aspect) * pc.x * invNegZ;
    const double yNdc = f * pc.y * invNegZ;
    ScreenPoint sp;
    sp.x = (xNdc * 0.5 + 0.5) * vc.width;
    sp.y = (1.0 - (yNdc * 0.5 + 0.5)) * vc.height;  // NDC +Y (up) -> screen +Y (down)
    sp.invDepth = invNegZ;
    return sp;
}

// Clips camera-space segment [p0, p1] to the half-space `keepLessEq ? z <=
// planeZ : z >= planeZ`, in place. Returns false if the whole segment is
// outside (nothing to draw).
bool clipSegmentToHalfSpace(Vec3& p0, Vec3& p1, double planeZ, bool keepLessEq) {
    const auto inside = [&](const Vec3& p) { return keepLessEq ? (p.z <= planeZ) : (p.z >= planeZ); };
    const bool in0 = inside(p0);
    const bool in1 = inside(p1);
    if (!in0 && !in1) {
        return false;
    }
    if (in0 && in1) {
        return true;
    }
    const double t = (planeZ - p0.z) / (p1.z - p0.z);
    const Vec3 clipPoint = p0 + (p1 - p0) * t;
    if (!in0) {
        p0 = clipPoint;
    } else {
        p1 = clipPoint;
    }
    return true;
}

// A clip vertex: camera-space position, plus a WORLD-SPACE normal (S7a Task
// R6, SR-18) interpolated at the SAME `t` the position is -- extending this
// payload, rather than forking clipPolygonToHalfSpace/clipTriangleNearFar
// into a second normal-aware copy, is exactly what Task R5b's own forward
// note (below, and this struct's prior comment) asked for.
//
// `normal` defaults to the zero vector so the overlay paths (draw_world_
// triangle/draw_world_segment, further below) -- which build a ClipVertex
// from position alone and never read `.normal` back -- stay exactly as
// terse as before; only draw_mesh_triangle_shaded's Gouraud path (SR-18)
// ever populates or reads it. Not normalized after a lerp (see
// shade_vertex_color's own comment on why that is fine): a mesh whose
// normal is genuinely constant across a triangle (a plane, SR-17's own
// load-bearing case) lerps to the SAME value bit-for-bit regardless.
//
// `world` (S7a Task R7, SR-24 -- a second field added to this struct, same
// posture as R6's own `normal` addition, and explicitly permitted by the
// R5b clipper bound comment below: adding a FIELD is safe, adding a third
// clip STAGE is not): the WORLD-space position, lerped at the SAME `t` as
// `pos`/`normal`. Feeds sample_shadow() -- but never directly: SR-24
// requires the shadow lookup to run PER PIXEL against a PERSPECTIVE-CORRECT
// world position, and this field only ever carries a per-VERTEX value.
// rasterizeTriangleGouraud (below) is what turns three of these into one
// perspective-correct per-pixel position, via invDepth-weighted
// interpolation -- never a plain barycentric lerp of the three `world`
// values directly, which would be screen-space-affine and visibly wrong
// across a large triangle. Defaults to the zero vector like `normal` --
// only draw_mesh_triangle_shaded's Gouraud path ever populates or reads it.
struct ClipVertex {
    Vec3 pos;
    glm::vec3 normal{0.0f};
    glm::vec3 world{0.0f};
};

// Fixed capacity: a triangle clipped against one plane yields at most 4
// vertices, against both planes at most 5 (SR-15's own bound) -- 8 is ample
// headroom, chosen once and not revisited, rather than sized exactly to
// that proven bound.
constexpr size_t kMaxClipVertices = 8;
using ClipPoly = std::array<ClipVertex, kMaxClipVertices>;

// Sutherland-Hodgman: clips the convex polygon `in[0..inCount)` against the
// half-space `keepLessEq ? z <= planeZ : z >= planeZ`, writing the result
// into `out` (from index 0) and returning its vertex count (0 if the whole
// polygon fell outside). `in` and `out` must be different buffers -- this
// is one step of a ping-pong, never in-place. Reuses
// clipSegmentToHalfSpace's own interpolation formula --
// t = (planeZ - cur.z) / (next.z - cur.z), cur + (next - cur) * t -- rather
// than a second one (SR-15's "What to build").
//
// Allocation-free (IMPORTANT 2, R5b review round 1): this used to return a
// freshly heap-allocated std::vector per call -- two mallocs per triangle,
// including on the overwhelmingly common wholly-inside path, at
// kTessellationDefaults' 5k-20k triangles/frame that is 15k-60k malloc/free
// pairs a frame for no reason (clipTriangleNearFar's own fast path below
// skips this function entirely on that path now, but this function stays
// allocation-free regardless, for the straddling case that does reach it).
//
// Capacity guard (MINOR, R5b review round 2): outCount = #inside +
// #sign-changes is provably <= 6 of kMaxClipVertices=8 for this function's
// only two call sites (clipTriangleNearFar clips a 3- then a <=4-vertex
// polygon, per-plane sign changes around a cycle are always even, and a
// triangle can have at most 3), so this can never fire today -- but it is
// cheap insurance against a silent out-of-bounds write if Task R6 or a
// future third clip stage (frustum side planes) ever raises inCount without
// this bound being re-derived first.
size_t clipPolygonToHalfSpace(const ClipPoly& in, size_t inCount, double planeZ, bool keepLessEq, ClipPoly& out) {
    if (inCount == 0) {
        return 0;
    }
    const auto inside = [&](const Vec3& p) { return keepLessEq ? (p.z <= planeZ) : (p.z >= planeZ); };
    size_t outCount = 0;
    for (size_t i = 0; i < inCount; ++i) {
        const ClipVertex& cur = in[i];
        const ClipVertex& next = in[(i + 1) % inCount];
        const bool curIn = inside(cur.pos);
        const bool nextIn = inside(next.pos);
        if (curIn) {
            assert(outCount < kMaxClipVertices && "clipPolygonToHalfSpace: output polygon exceeded kMaxClipVertices");
            out[outCount++] = cur;
        }
        if (curIn != nextIn) {
            const double t = (planeZ - cur.pos.z) / (next.pos.z - cur.pos.z);
            assert(outCount < kMaxClipVertices && "clipPolygonToHalfSpace: output polygon exceeded kMaxClipVertices");
            // Normal AND world position lerped at the SAME t as position
            // (SR-18/SR-24, ClipVertex's own comment) -- cast to float only
            // for the vec3 multiply; when cur.normal == next.normal
            // bit-for-bit (a constant-normal mesh, e.g. a plane),
            // next.normal - cur.normal is exactly the zero vector and this
            // reduces to cur.normal exactly, regardless of t's value or
            // precision. `world` has no such constant-value case in general
            // (two distinct clip vertices almost always have distinct world
            // positions), so no analogous exactness claim is made for it --
            // it is fed to sample_shadow() downstream, not compared for
            // equality anywhere.
            const float tf = static_cast<float>(t);
            out[outCount++] = ClipVertex{cur.pos + (next.pos - cur.pos) * t, cur.normal + (next.normal - cur.normal) * tf,
                                          cur.world + (next.world - cur.world) * tf};
        }
    }
    return outCount;
}

// Exact near/far clip of a camera-space triangle (SR-15), replacing the
// whole-triangle near/far rejection draw_world_triangle and
// draw_mesh_triangle_shaded used before this task. Writes the clipped
// polygon into `outPoly` and returns its vertex count (0 if the triangle is
// entirely outside either half-space -- the trivial-reject case still
// applies on that path, it is simply now a side effect of the general clip
// rather than a separate up-front check).
//
// Takes ClipVertex, not bare Vec3, at this boundary too (not just inside
// clipPolygonToHalfSpace) so Task R6's normal field is a pure addition when
// it lands here -- no signature change needed at either level.
//
// Clip order is FIXED (near, then far) for reproducibility and to read the
// same way as draw_world_segment's own two clipSegmentToHalfSpace calls --
// not because the two half-space intersections are order-dependent. They
// are not: intersecting two half-spaces is commutative, and far-then-near
// was verified to produce an identical covered pixel set on every geometry
// this file's tests exercise (order is observable only at the last ULP, on
// an edge that crosses both planes, as pure floating-point evaluation-order
// noise -- never as a different real-valued clip result).
size_t clipTriangleNearFar(const ViewContext& vc, const ClipVertex& a, const ClipVertex& b, const ClipVertex& c,
                           ClipPoly& outPoly) {
    // Fast path (IMPORTANT 2): all three vertices already inside both
    // half-spaces -- the overwhelmingly common case at kTessellationDefaults
    // triangle counts. Skips the Sutherland-Hodgman machinery (and its two
    // ClipPoly buffer copies) entirely and hands the original triangle
    // through unchanged -- byte-identical to running it through the general
    // path below (nothing would cross either plane, so that path would
    // produce these same three vertices in this same order too) and
    // byte-identical to this function's own pre-clipping behavior (the
    // same three points reaching the same three projectCameraSpace calls
    // downstream).
    const auto inRange = [&](const Vec3& p) { return p.z <= -vc.nearP && p.z >= -vc.farP; };
    if (inRange(a.pos) && inRange(b.pos) && inRange(c.pos)) {
        outPoly[0] = a;
        outPoly[1] = b;
        outPoly[2] = c;
        return 3;
    }
    ClipPoly triangle{a, b, c};
    ClipPoly afterNear;
    const size_t nearCount = clipPolygonToHalfSpace(triangle, 3, -vc.nearP, /*keepLessEq=*/true, afterNear);
    return clipPolygonToHalfSpace(afterNear, nearCount, -vc.farP, /*keepLessEq=*/false, outPoly);
}

// MN-14: the fixed opaque-byte value every BGRX8 pixel's 4th byte carries,
// unconditionally -- background clear and every draw call below write it
// identically, so no code path can leave it unset.
constexpr uint8_t kBgrxOpaqueByte = 0xFFu;

// RND-8: what a flow surface colouring reads of each pixel's surface, kept
// only when a colouring asks (walls_only, or an offset off the wall).
struct SurfaceInfo {
    glm::vec3 normal{0.0f};  // world, unit, turned toward the eye; 0 where unknown (lines)
    bool flow_wall = false;  // DrawItem::flow_wall of the item drawn here
    float flow_gain = 1.0f;  // DrawItem::flow_gain of the item drawn here
};

struct FrameBuffers {
    std::span<uint8_t> pixels;       // non-owning -- target.pixels is caller-owned (PA-1)
    std::vector<double>& depth;      // inverse view-space depth; 0 = infinitely far
    uint32_t width;
    uint32_t height;
    std::vector<SurfaceInfo>* surfaces = nullptr;  // per pixel, when a colouring reads them
    SurfaceInfo surface_now{};                     // what the pass drawing now records
    // DrawMode::normals: each pixel's world normal, recorded with its depth
    // by whatever wins it, and coloured last (colour_sensor_frame()).
    std::vector<glm::vec3>* normals = nullptr;
    glm::vec3 normal_now{0.0f};
    // DrawMode::segmentation: the colour the pass drawing now fills with.
    Rgb8 flat_now{0, 0, 0};
    // RND-11: the see-through pass blends with this alpha, 0..1, instead of replacing; negative is the opaque
    // passes' (the default). A blended pixel is depth-tested and writes no depth, surface or normal.
    float blend_alpha = -1.0f;
};

// Sets what the pixels drawn in a scope record, and clears it after.
class SurfaceScope {
  public:
    SurfaceScope(FrameBuffers& fb, const SurfaceInfo& info) : fb_(fb) { fb_.surface_now = info; }
    ~SurfaceScope() { fb_.surface_now = SurfaceInfo{}; }
    SurfaceScope(const SurfaceScope&) = delete;
    SurfaceScope& operator=(const SurfaceScope&) = delete;

  private:
    FrameBuffers& fb_;
};

void setPixelIfCloser(FrameBuffers& fb, int x, int y, double invDepth, uint8_t r, uint8_t g, uint8_t b) {
    if (x < 0 || y < 0 || x >= static_cast<int>(fb.width) || y >= static_cast<int>(fb.height)) {
        return;
    }
    const size_t idx = static_cast<size_t>(y) * fb.width + static_cast<size_t>(x);
    if (invDepth <= fb.depth[idx]) {
        return;  // farther than (or tied with) what's already there -- first writer at a tie wins
    }
    fb.depth[idx] = invDepth;
    uint8_t* px = &fb.pixels[idx * 4];
    px[0] = b;
    px[1] = g;
    px[2] = r;
    px[3] = kBgrxOpaqueByte;
    if (fb.surfaces != nullptr) (*fb.surfaces)[idx] = fb.surface_now;
    if (fb.normals != nullptr) (*fb.normals)[idx] = fb.normal_now;
}

// RND-11: src-over of `colour` (clamped to 0..1, float) at `alpha` onto the pixel's byte colour, one rounding:
// to_byte(dst / 255 * (1 - alpha) + colour * alpha), depth-tested as setPixelIfCloser() tests, writing no depth.
void blendPixelIfCloser(FrameBuffers& fb, int x, int y, double invDepth, const glm::vec3& colour, float alpha) {
    if (x < 0 || y < 0 || x >= static_cast<int>(fb.width) || y >= static_cast<int>(fb.height)) {
        return;
    }
    const size_t idx = static_cast<size_t>(y) * fb.width + static_cast<size_t>(x);
    if (invDepth <= fb.depth[idx]) {
        return;  // behind (or tied with) what is there
    }
    uint8_t* px = &fb.pixels[idx * 4];
    // The source is clamped to 0..1 first, as a blend stage clamps a fragment colour for a fixed-point target (a
    // bright lambert surface shades past 1): an opaque pixel is to_byte()d, which clamps it the same way.
    const float keep = 1.0f - alpha;
    px[0] = to_byte(static_cast<float>(px[0]) / 255.0f * keep + std::clamp(colour.b, 0.0f, 1.0f) * alpha);
    px[1] = to_byte(static_cast<float>(px[1]) / 255.0f * keep + std::clamp(colour.g, 0.0f, 1.0f) * alpha);
    px[2] = to_byte(static_cast<float>(px[2]) / 255.0f * keep + std::clamp(colour.r, 0.0f, 1.0f) * alpha);
}

// Simple parametric line walk (screen-space DDA) with linear invDepth
// interpolation.
void rasterizeLine(FrameBuffers& fb, const ScreenPoint& a, const ScreenPoint& b, uint8_t r, uint8_t g,
                    uint8_t bC) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    // ceil, not truncation: every step advances at most one pixel on the
    // major axis, so the line leaves no gaps (a truncated count stepped
    // 1.04 px on an 11.4 px segment and skipped a column).
    const int steps = static_cast<int>(std::ceil(std::max(std::fabs(dx), std::fabs(dy))));
    if (steps == 0) {
        setPixelIfCloser(fb, static_cast<int>(std::floor(a.x)), static_cast<int>(std::floor(a.y)), a.invDepth, r, g,
                          bC);
        return;
    }
    for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(steps);
        const double x = a.x + dx * t;
        const double y = a.y + dy * t;
        const double invD = a.invDepth + (b.invDepth - a.invDepth) * t;
        setPixelIfCloser(fb, static_cast<int>(std::floor(x)), static_cast<int>(std::floor(y)), invD, r, g, bC);
    }
}

double edgeFn(const ScreenPoint& a, const ScreenPoint& b, const ScreenPoint& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Flat-filled, depth-tested triangle over its screen-space bounding box.
// Fills regardless of winding (both (w0,w1,w2) all >=0 and all <=0 count as
// "inside") -- back-face culling, where it applies, is a decision made by
// the CALLER before reaching this function (draw_mesh_triangle_shaded,
// below), never inside it. That split is deliberate: this function is a
// direct, unchanged port of the wireframe rasterizer's own rasterizeTriangleFlat,
// which never culled either (its two winding-agnostic callers -- spawn/body
// markers -- never had a guaranteed winding to cull by).
void rasterizeTriangleFlat(FrameBuffers& fb, const ScreenPoint& v0, const ScreenPoint& v1, const ScreenPoint& v2,
                            uint8_t r, uint8_t g, uint8_t b) {
    const double area = edgeFn(v0, v1, v2);
    if (std::fabs(area) < 1e-9) {
        return;  // degenerate
    }
    const int x0 = std::max(0, static_cast<int>(std::floor(std::min({v0.x, v1.x, v2.x}))));
    const int x1 =
        std::min(static_cast<int>(fb.width) - 1, static_cast<int>(std::ceil(std::max({v0.x, v1.x, v2.x}))));
    const int y0 = std::max(0, static_cast<int>(std::floor(std::min({v0.y, v1.y, v2.y}))));
    const int y1 =
        std::min(static_cast<int>(fb.height) - 1, static_cast<int>(std::ceil(std::max({v0.y, v1.y, v2.y}))));
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const ScreenPoint p{x + 0.5, y + 0.5, 0.0};
            const double w0 = edgeFn(v1, v2, p);
            const double w1 = edgeFn(v2, v0, p);
            const double w2 = edgeFn(v0, v1, p);
            const bool inside = (w0 >= 0 && w1 >= 0 && w2 >= 0) || (w0 <= 0 && w1 <= 0 && w2 <= 0);
            if (!inside) {
                continue;
            }
            const double b0 = w0 / area, b1 = w1 / area, b2 = w2 / area;
            const double invD = b0 * v0.invDepth + b1 * v1.invDepth + b2 * v2.invDepth;
            setPixelIfCloser(fb, x, y, invD, r, g, b);
        }
    }
}

// ---------------------------------------------------------------------------
// Colors -- grid/bounds/spawn/drone unchanged from the wireframe rasterizer
// (drone body marker = the editor's own accent color #7C93FF,
// global-constraints.md). No "gate" color here: gate/primitive proxies are
// no longer overlay wireframes in this task -- they are real MeshData
// geometry drawn by draw_mesh_item, shaded by their own material. The old
// flat kBackgroundR/G/B constant is GONE (S7a Task R6): the background is now
// draw_sky_and_ground_background()'s vertical sky gradient + analytic ground,
// read from the scene's own Lighting rather than a fixed literal.
// ---------------------------------------------------------------------------

constexpr uint8_t kGridR = 90, kGridG = 90, kGridB = 90;
constexpr uint8_t kBoundsR = 90, kBoundsG = 140, kBoundsB = 200;
constexpr uint8_t kSpawnR = 190, kSpawnG = 90, kSpawnB = 170;
constexpr uint8_t kDroneR = 124, kDroneG = 147, kDroneB = 255;  // #7C93FF

// ---------------------------------------------------------------------------
// Adaptation boundary -- the only place double Vec3/raw double[4] quaternions
// meet RenderScene's glm::vec3/glm::quat (float). Converting at this single
// seam (rather than threading glm types through the ported block above) is
// what keeps the ported functions a byte-for-byte match to their source.
// ---------------------------------------------------------------------------

[[nodiscard]] Vec3 vec3d(const glm::vec3& v) {
    return Vec3{static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)};
}

// The inverse of vec3d() above -- draw_mesh_triangle_shaded (S7a Task R7)
// needs a WORLD-space `a`/`b`/`c` (its own Vec3 parameters, already widened
// to double via vec3d() at its one call site, draw_mesh_item) back as a
// glm::vec3 to populate ClipVertex::world. Exact, not merely approximate:
// float -> double widening never loses a bit, and every one of these Vec3
// values originated from a glm::vec3 (float) that fits exactly in a double,
// so narrowing back to float recovers the identical bit pattern -- no
// precision lost on the round trip.
[[nodiscard]] glm::vec3 vec3f(const Vec3& v) {
    return glm::vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
}

// to_byte() (S7a Task R6; RELOCATED to render/scene.hpp at Task R8 fix
// round 1, review Minor 3): the byte quantizer every draw call below still
// calls exactly as before -- now the same function render/raymarch.cpp
// calls too, since R9 compares the bytes it produces.

// ---------------------------------------------------------------------------
// Shading (S7a Task R6, ruling SR-18) -- ShadedColor/shade_vertex_color()
// RELOCATED to render/scene.hpp at Task R8, alongside transform_normal(),
// because Task R8's raymarcher became a THIRD call site needing the exact
// same function (see scene.hpp's own comment there for the full "why shared,
// not duplicated" reasoning). Everything below still calls it exactly as
// before -- only the definition's address changed, not its behaviour.
//
// Applies a (binary, {0,1}) shadow factor per SR-25: ambient survives
// untouched, the sun term is scaled. When `lit == 1.0f` (unshadowed, or no
// shadow map at all) this reduces to `sc.combined - sc.sun * 0.0f ==
// sc.combined` EXACTLY (IEEE 754: multiplying by exactly 0.0 and
// subtracting exactly 0.0 are both exact) -- so every unshadowed pixel,
// mesh or analytic ground alike, is bit-identical to what shade_vertex_
// color's own `combined` field would have given directly, which is what
// keeps the R6 SR-17 bit-identity seam intact through this fix too.
[[nodiscard]] glm::vec3 apply_shadow(const ShadedColor& sc, float lit) { return sc.combined - sc.sun * (1.0f - lit); }

[[nodiscard]] ViewContext build_view_context(const Camera& camera, uint32_t width, uint32_t height) {
    const double q[4] = {static_cast<double>(camera.orientation.w), static_cast<double>(camera.orientation.x),
                          static_cast<double>(camera.orientation.y), static_cast<double>(camera.orientation.z)};
    double qConj[4];
    quatConjugate(q, qConj);
    return ViewContext{
        {static_cast<double>(camera.position.x), static_cast<double>(camera.position.y),
         static_cast<double>(camera.position.z)},
        {qConj[0], qConj[1], qConj[2], qConj[3]},
        static_cast<double>(camera.fov_y_radians),
        static_cast<double>(camera.near_plane),
        static_cast<double>(camera.far_plane),
        width,
        height,
    };
}

// ---------------------------------------------------------------------------
// World-space draw passes. draw_world_segment is a DIRECT, UNCHANGED port
// (renamed to this file's snake_case convention) of the wireframe
// rasterizer's own drawWorldSegment -- same near/far clip on lines, same
// "no winding check" fill.
//
// draw_world_triangle originally matched it structurally (a direct,
// unchanged port of drawWorldTriangle's own whole-triangle near/far
// REJECTION), but Task R5b (SR-15) replaced that rejection with exact
// clipTriangleNearFar()-based clipping in both this function and
// draw_mesh_triangle_shaded below: real solid geometry (Task R5) makes a
// camera approaching a wall reject that wall's triangles one by one as they
// straddle the near plane, rather than rendering the part that is still in
// view. draw_mesh_triangle_shaded is otherwise genuinely NEW relative to
// draw_world_triangle: it adds the SR-13 back-face cull, kept as a separate
// function rather than a flag on draw_world_triangle because markers (drawn
// by draw_world_triangle) are never guaranteed a consistent winding and
// must never be culled, per SR-13's own text ("wireframe mode does not
// [cull] -- both sides draw") and the fact this project's own spawn/body
// marker triangles predate any winding convention at all. Clipping and
// culling are orthogonal: this task changed the former in both functions
// and left the latter exactly as it was in each.
// ---------------------------------------------------------------------------

// `depth_bias` (S7a Task R7, ruling SR-21 -- the R3-opened, R6-declined
// carried ticket): added ONLY to bias overlay draws toward the camera; see
// kOverlayDepthBias's own comment further below for the full story. Defaults
// to 0.0, so draw_mesh_item's WIREFRAME-mode mesh-edge calls to this
// function (real geometry, never an overlay) are BYTE-IDENTICAL to before
// this task -- only the four true overlay call sites (draw_ground_grid,
// draw_world_bounds, further below) opt in explicitly.
void draw_world_segment(FrameBuffers& fb, const ViewContext& vc, const Vec3& a, const Vec3& b, uint8_t r, uint8_t g,
                         uint8_t bC, double depth_bias = 0.0) {
    Vec3 ac = worldToCameraSpace(vc, a);
    Vec3 bc = worldToCameraSpace(vc, b);
    if (!clipSegmentToHalfSpace(ac, bc, -vc.nearP, /*keepLessEq=*/true)) {
        return;
    }
    if (!clipSegmentToHalfSpace(ac, bc, -vc.farP, /*keepLessEq=*/false)) {
        return;
    }
    ScreenPoint sa = projectCameraSpace(vc, ac);
    ScreenPoint sb = projectCameraSpace(vc, bc);
    sa.invDepth += depth_bias;
    sb.invDepth += depth_bias;
    rasterizeLine(fb, sa, sb, r, g, bC);
}

// Exact near/far clip (Task R5b, SR-15), fan-triangulated
// ((v0,v1,v2), (v0,v2,v3), ... over the clipped polygon) -- replaces the
// whole-triangle rejection this function used before this task. Never
// culls: used only by the overlay markers below, whose winding is not a
// guaranteed fact.
//
// `depth_bias` (S7a Task R7, ruling SR-21): same overlay-toward-camera bias
// as draw_world_segment's own identical parameter, added at every fan
// triangle's three projected points -- defaults to 0.0 (this function's own
// only callers, draw_spawn_markers/draw_body_markers further below, both
// opt in explicitly; there is no wireframe-mesh-edge caller of this
// function to stay byte-identical for, but the default keeps this
// function's own signature consistent with draw_world_segment's).
void draw_world_triangle(FrameBuffers& fb, const ViewContext& vc, const Vec3& a, const Vec3& b, const Vec3& c,
                          uint8_t r, uint8_t g, uint8_t bC, double depth_bias = 0.0) {
    const ClipVertex ac{worldToCameraSpace(vc, a)};
    const ClipVertex bc{worldToCameraSpace(vc, b)};
    const ClipVertex cc{worldToCameraSpace(vc, c)};
    ClipPoly poly;
    const size_t count = clipTriangleNearFar(vc, ac, bc, cc, poly);
    if (count < 3) {
        return;
    }
    // poly[0] is shared by every fan triangle -- project it once rather than
    // once per iteration (review nit, R5b round 1).
    ScreenPoint s0 = projectCameraSpace(vc, poly[0].pos);
    s0.invDepth += depth_bias;
    for (size_t i = 1; i + 1 < count; ++i) {
        ScreenPoint si = projectCameraSpace(vc, poly[i].pos);
        ScreenPoint sj = projectCameraSpace(vc, poly[i + 1].pos);
        si.invDepth += depth_bias;
        sj.invDepth += depth_bias;
        rasterizeTriangleFlat(fb, s0, si, sj, r, g, bC);
    }
}

// NEW (relative to draw_world_triangle): the SR-13 back-face cull for
// DrawMode::shaded mesh geometry, applied AFTER the same exact near/far clip
// draw_world_triangle now uses (Task R5b, SR-15) -- clipping and culling are
// independent steps, in that order: clip the camera-space triangle first,
// fan-triangulate, project each output triangle, THEN cull it, because
// edgeFn's front/back sign convention (below) is only defined post-
// projection. Fan triangulation preserves the source triangle's facing, so
// every output triangle inherits the same cull decision the original,
// unclipped triangle would have gotten.
//
// Sign derivation: camera space is right-handed with forward = -Z (a point
// in front of the camera has pc.z < 0; projectCameraSpace's invNegZ =
// 1/-pc.z is positive there). A front-facing triangle -- outward normal
// pointing back toward the camera, i.e. CCW as seen FROM the camera in a
// Y-up frame -- has positive signed area under the standard 2D cross-product
// formula edgeFn computes, evaluated in that Y-up frame. projectCameraSpace
// maps camera-space (x, y) to screen space with x UNFLIPPED but y FLIPPED
// (NDC +Y is up; screen +Y is down, "the wireframe rasterizer's own
// documented convention"). Flipping exactly one axis of a 2D signed-area
// computation negates its sign, so a front-facing triangle's screen-space
// edgeFn(v0, v1, v2) comes out NEGATIVE, and a backward-wound one -- the
// exact defect Task R2's review found in four of seven tessellated
// primitives -- comes out POSITIVE. Culling on `> 0.0` is therefore what
// makes that winding fix a pixel-level observable rather than only a
// vertex-order assertion (test_render_raster.cpp's
// RasterCpu.ShadedModeRendersOutwardFacingTriangleButCullsReversedOne is the
// test that pins this sign, independent of this comment's algebra).
//
// Gouraud-filled, depth-tested triangle (S7a Task R6, SR-18): barycentrically
// interpolates a per-vertex COLOUR (already shaded once at each vertex by
// the caller -- shade_vertex_color(), never re-shaded per pixel) the same
// way rasterizeTriangleFlat interpolates invDepth, converting to a byte
// triple once per covered pixel. A deliberate near-duplicate of
// rasterizeTriangleFlat's own bounding-box/edge-function walk (rather than a
// shared helper parameterized over "what to do per pixel") -- this file's
// own convention throughout is porting proven blocks unchanged rather than
// generalizing them, and this keeps rasterizeTriangleFlat itself untouched.
//
// EXACT equal-colour fast path (SR-17's own load-bearing seam,
// task-R6-brief.md): when all three vertex colours are BIT-IDENTICAL --
// always true for a constant-normal mesh (a plane, whose normal is the same
// at every vertex before or after any near/far-clip lerp, ClipVertex's own
// comment) -- this uses that single colour directly rather than the
// barycentric weighted sum below: b0+b1+b2 is not always EXACTLY 1.0 in
// floating point, so a weighted sum of three EQUAL inputs is not guaranteed
// to reproduce that exact input bit-for-bit, which is precisely what the
// analytic background ground pass's own single per-pixel evaluation needs
// to match. Converting this into a tolerance instead would silently give
// away the entire reason the hard-horizon design is safe (task-R6-brief.md's
// own words) -- so this is an exact `==`, not a "close enough".
//
// `shadow` (S7a Task R7, ruling SR-25 -- fix round 1): when non-null, this
// function ALWAYS runs its own per-pixel loop -- even in the equal-colour
// case above -- so the shadow term can be sampled PER PIXEL, never per
// vertex. The equal-colour optimisation survives in a WEAKENED form: the
// constant `combined0`/`sun0` are still used as-is (no barycentric
// recomputation, so the R6 seam above still holds for the COLOUR term), but
// each covered pixel still gets its own perspective-correct world position
// and its own sample_shadow() call, applied via apply_shadow() (SR-25:
// ambient untouched, only the sun term scaled) afterward. When a pixel's
// shadow factor is exactly 1.0f (unshadowed -- the common case, including
// every pixel outside the shadow map's own footprint, SR-17),
// `apply_shadow(sc, 1.0f) == sc.combined` bit-for-bit (IEEE 754: `x - y*0.0f
// == x` exactly), so the R6 seam's bit-identity with the analytic ground
// pass (which now ALSO samples the SAME shadow map at its own exact
// per-pixel hit point, draw_sky_and_ground_background below) survives
// through the shadow application too, not just through the colour term
// alone. `shadow == nullptr` (shadows off, or no static geometry to have
// built a map from) reproduces this function's own pre-Task-R7 behaviour
// exactly, byte for byte -- the reason none of this program's original
// three goldens moved from the shadow feature alone (see this task's own
// report).
// SR-17a's atmospheric term, distilled to EXACTLY what a fill needs -- the
// same house rule draw_sky_and_ground_background follows (a drawing function
// takes what it draws, never the whole RenderOptions). Four values that are
// meaningless apart travel as ONE thing so none can be passed without the
// others, and so a future third parameter does not become a fourth positional
// float next to two other floats of the same type.
//
// ⚠⚠ PER PIXEL, NEVER PER VERTEX, and this is a correctness requirement rather
// than a quality preference. The analytic ground applies this term per pixel
// (draw_sky_and_ground_background). A Gouraud fill shades per VERTEX (SR-18)
// and interpolates, so folding the term into shade_vertex_color would have the
// two sides of SR-17's own tessellated/analytic seam computing it at different
// RATES on the same ground -- a seam artifact that grows with triangle size and
// is invisible on the small triangles any fixture is likely to use.
struct AtmosphereContext {
    glm::vec3 eye{0.0f};                 // world-space camera position
    const Lighting* lighting = nullptr;  // for sky_gradient_color along THIS pixel's ray
    float strength = 0.0f;
    float onset = 0.0f;
    // strength 0 is the documented OFF state and horizon_blend() returns the
    // surface colour exactly there, so `active()` is an optimisation AND the
    // guard that keeps the equal-colour fast path below reachable.
    [[nodiscard]] bool active() const { return lighting != nullptr && strength > 0.0f && onset > 0.0f; }
};

// O168: what the fill needs to draw a material's pattern per pixel: the pattern, and the world size of one pixel at unit depth (the footprint at a pixel is that over its invDepth).
struct PatternShade {
    const SurfacePattern* pattern = nullptr;
    float footprint_per_depth = 0.0f;
    glm::vec3 eye{0.0f};                       // the camera, for the pixel's ray
    glm::vec3 step_x{0.0f}, step_y{0.0f};      // what a ray of planar depth 1 changes by one pixel right and one pixel down (surface_pattern.hpp's pattern_footprint)
};

// Realistic-materials slice B: a lambert material that carries PBR-lite is shaded PER PIXEL (render/pbr_lite.hpp's shade_pixel_pbr) from the perspective-correct world position and normal of the pixel, not per
// vertex; the three vertex normals of the fan triangle ride here. Opted-in materials only: every other triangle keeps the Gouraud fill untouched.
struct PbrShade {
    const PbrParams* params = nullptr;
    const Lighting* lighting = nullptr;
    glm::vec3 base{0.0f};  // the material's colour; a pattern, when the material has one, replaces it per pixel
    glm::vec3 eye{0.0f};
    glm::vec3 n0{0.0f}, n1{0.0f}, n2{0.0f};
};

void rasterizeTriangleGouraud(FrameBuffers& fb, const ScreenPoint& v0, const ScreenPoint& v1, const ScreenPoint& v2,
                               const glm::vec3& combined0, const glm::vec3& combined1, const glm::vec3& combined2,
                               const glm::vec3& sun0, const glm::vec3& sun1, const glm::vec3& sun2,
                               const glm::vec3& wpos0, const glm::vec3& wpos1, const glm::vec3& wpos2,
                               const glm::vec3& receiver_normal, const ShadowSet* shadow,
                               const AtmosphereContext& atmo, const PlanarTexture* texture = nullptr, const PatternShade* pattern = nullptr, const PbrShade* pbr = nullptr) {
    const bool equal_combined = (combined0 == combined1 && combined1 == combined2);
    // ⚠⚠ `!atmo.active()` IS LOAD-BEARING, NOT DEFENSIVE. The flat fast path
    // paints ONE colour over the whole triangle, and it is only equivalent to
    // the Gouraud path because shading had no position dependence -- the exact
    // assumption SR-17a breaks. With the term on, a distant vertex and a near
    // one no longer share a colour, so taking this path would silently drop the
    // term across every constant-normal triangle (which is most of them: a
    // plane, a box face, a wall). It would look like the feature simply did not
    // work on flat surfaces, with nothing red.
    if (equal_combined && shadow == nullptr && !atmo.active() && fb.blend_alpha < 0.0f && texture == nullptr && pattern == nullptr && pbr == nullptr) {
        rasterizeTriangleFlat(fb, v0, v1, v2, to_byte(combined0.r), to_byte(combined0.g), to_byte(combined0.b));
        return;
    }
    // ambient_color is a scene-wide constant that never depends on the
    // per-vertex normal (shade_vertex_color's own formula), so for a SINGLE
    // material/triangle `combined_i - sun_i` (== `base * ambient_color`) is
    // vertex-invariant even when `sun_i` itself varies with N.L -- meaning
    // `equal_combined` and "sun is vertex-invariant" are the SAME fact.
    // Checked independently anyway (rather than relying on that derivation)
    // so this code stays correct even if a future change ever makes ambient
    // vary per vertex.
    const bool equal_sun = (sun0 == sun1 && sun1 == sun2);
    const double area = edgeFn(v0, v1, v2);
    if (std::fabs(area) < 1e-9) {
        return;  // degenerate
    }
    const int x0 = std::max(0, static_cast<int>(std::floor(std::min({v0.x, v1.x, v2.x}))));
    const int x1 =
        std::min(static_cast<int>(fb.width) - 1, static_cast<int>(std::ceil(std::max({v0.x, v1.x, v2.x}))));
    const int y0 = std::max(0, static_cast<int>(std::floor(std::min({v0.y, v1.y, v2.y}))));
    const int y1 =
        std::min(static_cast<int>(fb.height) - 1, static_cast<int>(std::ceil(std::max({v0.y, v1.y, v2.y}))));
    // The edge a -> b is this triangle's to claim when, turned to the triangle's orientation, it points down the
    // screen, or along a row to the left: of the two triangles sharing an edge (it runs opposite ways in them) exactly
    // one owns it.
    const bool blending = fb.blend_alpha >= 0.0f;
    const double orient = area > 0.0 ? 1.0 : -1.0;
    const auto owns_edge = [orient](const ScreenPoint& a, const ScreenPoint& b) {
        const double dx = (b.x - a.x) * orient, dy = (b.y - a.y) * orient;
        return dy > 0.0 || (dy == 0.0 && dx < 0.0);
    };
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const ScreenPoint p{x + 0.5, y + 0.5, 0.0};
            const double w0 = edgeFn(v1, v2, p);
            const double w1 = edgeFn(v2, v0, p);
            const double w2 = edgeFn(v0, v1, p);
            bool inside = (w0 >= 0 && w1 >= 0 && w2 >= 0) || (w0 <= 0 && w1 <= 0 && w2 <= 0);
            if (inside && blending && (w0 == 0.0 || w1 == 0.0 || w2 == 0.0)) {
                // RND-11: a blended pixel centre ON an edge belongs to the triangle that owns that edge, so a mesh's
                // shared edge blends once, not once a side (an opaque pixel is claimed by the first writer's depth).
                inside = (w0 != 0.0 || owns_edge(v1, v2)) && (w1 != 0.0 || owns_edge(v2, v0)) &&
                         (w2 != 0.0 || owns_edge(v0, v1));
            }
            if (!inside) {
                continue;
            }
            const double b0 = w0 / area, b1 = w1 / area, b2 = w2 / area;
            const double invD = b0 * v0.invDepth + b1 * v1.invDepth + b2 * v2.invDepth;
            const glm::vec3 combined = equal_combined
                                            ? combined0
                                            : (combined0 * static_cast<float>(b0) + combined1 * static_cast<float>(b1) +
                                               combined2 * static_cast<float>(b2));
            glm::vec3 color = combined;
            // ONE perspective-correct world position, shared by the shadow
            // lookup (SR-24) and the atmospheric term (SR-17a). Computed once
            // when either needs it: two independent recoveries of the same
            // quantity is the shape SR-17 clause 4 exists to forbid, and it
            // would also double the per-pixel cost of the common case.
            glm::vec3 world(0.0f);
            if (shadow != nullptr || atmo.active() || texture != nullptr || pattern != nullptr || pbr != nullptr) {
                // SR-24: perspective-correct world position -- interpolate
                // world*invDepth AFFINELY (the SAME b0/b1/b2 screen-space
                // weights invD itself uses) and divide by the ALREADY
                // perspective-correct invD, rather than a plain barycentric
                // lerp of wpos0/wpos1/wpos2 (which would be screen-space
                // affine and visibly wrong across a large triangle -- this
                // task's own brief: "the ground grid is exactly that case").
                // invD > 0 always holds here: every one of v0/v1/v2.invDepth
                // is itself > 0 (both are post-near/far-clip camera-space
                // points, clipTriangleNearFar's own contract), and
                // b0+b1+b2 == 1 with each bi in [0, 1] inside the triangle,
                // so invD is a convex combination of positive numbers.
                const glm::vec3 world_over_depth = wpos0 * static_cast<float>(b0 * v0.invDepth) +
                                                    wpos1 * static_cast<float>(b1 * v1.invDepth) +
                                                    wpos2 * static_cast<float>(b2 * v2.invDepth);
                world = world_over_depth / static_cast<float>(invD);
            }
            if (pbr != nullptr) {
                // Slice B: PBR-lite per pixel. The normal is interpolated PERSPECTIVE-CORRECTLY, as the world position is (n * invDepth affinely, then normalised: the scale cancels), the albedo is the pattern's
                // at this world point when the material has one, the material's colour otherwise, and the shadow takes the sun's two terms (the diffuse sun and the lobe) and nothing else.
                const glm::vec3 n_over_depth = pbr->n0 * static_cast<float>(b0 * v0.invDepth) + pbr->n1 * static_cast<float>(b1 * v1.invDepth) + pbr->n2 * static_cast<float>(b2 * v2.invDepth);
                const float n_len = glm::length(n_over_depth);
                const glm::vec3 normal = n_len > 0.0f ? n_over_depth / n_len : receiver_normal;
                glm::vec3 base = pbr->base;
                if (pattern != nullptr) {
                    const float pattern_depth = 1.0f / static_cast<float>(invD);
                    base = pattern_albedo(*pattern->pattern, world, pattern_footprint(pattern_depth, (world - pattern->eye) * static_cast<float>(invD), pattern->step_x, pattern->step_y, receiver_normal));
                }
                const glm::vec3 to_eye_raw = pbr->eye - world;
                const float to_eye_len = glm::length(to_eye_raw);
                const glm::vec3 to_eye = to_eye_len > 0.0f ? to_eye_raw / to_eye_len : normal;
                const PbrShaded shaded = shade_pixel_pbr(base, *pbr->params, *pbr->lighting, normal, to_eye);
                const float lit = shadow != nullptr ? shadow->sample(world, receiver_normal) : 1.0f;
                color = shaded.combined() - shaded.sun() * (1.0f - lit);
            } else if (shadow != nullptr) {
                const float lit = shadow->sample(world, receiver_normal);
                const glm::vec3 sun = equal_sun ? sun0
                                                 : (sun0 * static_cast<float>(b0) + sun1 * static_cast<float>(b1) +
                                                    sun2 * static_cast<float>(b2));
                // SR-25: ambient (already folded into `combined`) is never
                // shadowed -- only the sun term is attenuated.
                color = apply_shadow(ShadedColor{combined, sun}, lit);
            }
            if (texture != nullptr && pbr == nullptr) {
                // SP-4: the surface's albedo at this pixel's own world point (perspective-correct by the same recovery as the shadow's), multiplying the lighting that
                // was computed for a white material -- after the shadow, before the haze, as a base colour would have.
                color *= sample_planar_texture(*texture, world.x, world.z);
            }
            if (pattern != nullptr && pbr == nullptr) {
                // O168: the material's pattern at this pixel's own world point, the same hook, with the pixel's world size here (depth is 1 / invD) as the footprint.
                const float pattern_depth = 1.0f / static_cast<float>(invD);
                color *= pattern_albedo(*pattern->pattern, world, pattern_footprint(pattern_depth, (world - pattern->eye) * static_cast<float>(invD), pattern->step_x, pattern->step_y, receiver_normal));
            }
            if (atmo.active()) {
                // SR-17a: LAST, after shadowing. The atmosphere sits between
                // the eye and the surface, so it acts on whatever colour the
                // surface finally has -- shadowed or lit. Doing it before the
                // shadow would attenuate the haze by the shadow term, which is
                // backwards: a shadow darkens a surface, not the air in front
                // of it.
                //
                // The SAME scene.hpp functions the background pass and raymarch
                // call, on the ray THIS pixel already determined. Note the ray
                // is `world - eye` rather than a reconstructed NDC direction:
                // sky_gradient_color normalises internally, and clause 4's
                // bit-identity seam is the NORMAL transform (scene.hpp:85), not
                // position -- the tree already tolerance-compares the two ways
                // of recovering a ground pixel's world position
                // (test_render_shadow.cpp's own 1% fringe allowance).
                const glm::vec3 eye_to_surface = world - atmo.eye;
                const float view_distance = std::sqrt(glm::dot(eye_to_surface, eye_to_surface));
                const glm::vec3 sky = sky_gradient_color(*atmo.lighting, eye_to_surface);
                color = horizon_blend(color, sky, view_distance, atmo.onset, atmo.strength);
            }
            if (fb.blend_alpha >= 0.0f) {
                blendPixelIfCloser(fb, x, y, invD, color, fb.blend_alpha);
            } else {
                setPixelIfCloser(fb, x, y, invD, to_byte(color.r), to_byte(color.g), to_byte(color.b));
            }
        }
    }
}

// `na`/`nb`/`nc` are the triangle's three WORLD-SPACE vertex normals
// (draw_mesh_item's own transform_normal() call, per vertex) -- shaded HERE,
// once per polygon vertex AFTER clipping (SR-18: "shade at the vertices" means
// the final clipped polygon's vertices, original or clip-synthesized alike,
// not only the original three), then handed to rasterizeTriangleGouraud to
// interpolate the resulting COLOUR across the fan triangle's pixels.
//
// `shadow` (S7a Task R7): forwarded to rasterizeTriangleGouraud unchanged --
// this function's own job is only to populate ClipVertex::world (from `a`/
// `b`/`c`, already WORLD-space -- draw_mesh_item's own call site passes
// vec3d(wa)/vec3d(wb)/vec3d(wc)) so the per-PIXEL shadow sampling downstream
// has real per-vertex world positions to interpolate, per SR-24. Null when
// shadows are off or there is no static shadow map to sample.
// A triangle's unit normal turned toward the eye, or 0 for a degenerate one
// (RND-8's offset direction; GL takes the same from screen derivatives).
[[nodiscard]] glm::vec3 face_normal_toward_eye(const ViewContext& vc, const glm::vec3& a, const glm::vec3& b,
                                               const glm::vec3& c) {
    const glm::vec3 n = glm::cross(b - a, c - a);
    const float len = glm::length(n);
    if (!(len > 0.0f)) return glm::vec3(0.0f);
    const glm::vec3 unit = n / len;
    const glm::vec3 eye(static_cast<float>(vc.camPos[0]), static_cast<float>(vc.camPos[1]),
                        static_cast<float>(vc.camPos[2]));
    return glm::dot(unit, eye - a) < 0.0f ? -unit : unit;
}

void draw_mesh_triangle_shaded(FrameBuffers& fb, const ViewContext& vc, const Vec3& a, const Vec3& b, const Vec3& c,
                                const glm::vec3& na, const glm::vec3& nb, const glm::vec3& nc,
                                const Material& material, const Lighting& lighting, const ShadowSet* shadow,
                                const AtmosphereContext& atmo, const PlanarTexture* texture = nullptr, const PatternShade* pattern = nullptr, const PbrShade* pbr = nullptr) {
    const ClipVertex ac{worldToCameraSpace(vc, a), na, vec3f(a)};
    const ClipVertex bc{worldToCameraSpace(vc, b), nb, vec3f(b)};
    const ClipVertex cc{worldToCameraSpace(vc, c), nc, vec3f(c)};
    ClipPoly poly;
    const size_t count = clipTriangleNearFar(vc, ac, bc, cc, poly);
    if (count < 3) {
        return;
    }
    // poly[0] is shared by every fan triangle -- project and shade it once
    // rather than once per iteration (review nit, R5b round 1, extended here
    // to the shaded colour too).
    const ScreenPoint sa = projectCameraSpace(vc, poly[0].pos);
    const ShadedColor sca = shade_vertex_color(material, lighting, poly[0].normal);
    for (size_t i = 1; i + 1 < count; ++i) {
        const ScreenPoint sb = projectCameraSpace(vc, poly[i].pos);
        const ScreenPoint sc = projectCameraSpace(vc, poly[i + 1].pos);
        if (edgeFn(sa, sb, sc) > 0.0) {
            continue;  // SR-13: back face, shaded mode culls it.
        }
        const ShadedColor scb = shade_vertex_color(material, lighting, poly[i].normal);
        const ShadedColor scc = shade_vertex_color(material, lighting, poly[i + 1].normal);
        if (fb.surfaces != nullptr) {
            fb.surface_now.normal = face_normal_toward_eye(vc, poly[0].world, poly[i].world, poly[i + 1].world);
        }
        // The shadow's receiver plane is this triangle's own, the one the
        // shadow map rasterised (sample_shadow()); either sign serves.
        const glm::vec3 across = glm::cross(poly[i].world - poly[0].world, poly[i + 1].world - poly[0].world);
        const float across_len = glm::length(across);
        const glm::vec3 receiver_normal = across_len > 0.0f ? across / across_len : glm::vec3(0.0f);
        PbrShade fan_pbr;
        if (pbr != nullptr) {
            fan_pbr = *pbr;
            fan_pbr.n0 = poly[0].normal;
            fan_pbr.n1 = poly[i].normal;
            fan_pbr.n2 = poly[i + 1].normal;
        }
        rasterizeTriangleGouraud(fb, sa, sb, sc, sca.combined, scb.combined, scc.combined, sca.sun, scb.sun, scc.sun,
                                  poly[0].world, poly[i].world, poly[i + 1].world, receiver_normal, shadow, atmo, texture, pattern, pbr != nullptr ? &fan_pbr : nullptr);
    }
}

// A sensor mode's triangle (DrawMode::depth, normals): its depth, and its
// world normal interpolated PERSPECTIVE-CORRECTLY -- n * invDepth affinely in
// screen space, divided by the pixel's own invDepth, as SR-24 recovers a world
// position -- so a large slanted triangle's normal is the surface's, not a
// screen-space blend. No colour here: colour_sensor_frame() colours the
// frame last, from the depth and normal each pixel kept.
void rasterizeTriangleSensor(FrameBuffers& fb, const ScreenPoint& v0, const ScreenPoint& v1, const ScreenPoint& v2,
                             const glm::vec3& n0, const glm::vec3& n1, const glm::vec3& n2) {
    const double area = edgeFn(v0, v1, v2);
    if (std::fabs(area) < 1e-9) {
        return;  // degenerate
    }
    const int x0 = std::max(0, static_cast<int>(std::floor(std::min({v0.x, v1.x, v2.x}))));
    const int x1 =
        std::min(static_cast<int>(fb.width) - 1, static_cast<int>(std::ceil(std::max({v0.x, v1.x, v2.x}))));
    const int y0 = std::max(0, static_cast<int>(std::floor(std::min({v0.y, v1.y, v2.y}))));
    const int y1 =
        std::min(static_cast<int>(fb.height) - 1, static_cast<int>(std::ceil(std::max({v0.y, v1.y, v2.y}))));
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const ScreenPoint p{x + 0.5, y + 0.5, 0.0};
            const double w0 = edgeFn(v1, v2, p);
            const double w1 = edgeFn(v2, v0, p);
            const double w2 = edgeFn(v0, v1, p);
            const bool inside = (w0 >= 0 && w1 >= 0 && w2 >= 0) || (w0 <= 0 && w1 <= 0 && w2 <= 0);
            if (!inside) {
                continue;
            }
            const double b0 = w0 / area, b1 = w1 / area, b2 = w2 / area;
            const double invD = b0 * v0.invDepth + b1 * v1.invDepth + b2 * v2.invDepth;
            if (fb.normals != nullptr) {
                fb.normal_now = (n0 * static_cast<float>(b0 * v0.invDepth) + n1 * static_cast<float>(b1 * v1.invDepth) +
                                 n2 * static_cast<float>(b2 * v2.invDepth)) /
                                static_cast<float>(invD);
            }
            setPixelIfCloser(fb, x, y, invD, fb.flat_now[0], fb.flat_now[1], fb.flat_now[2]);
        }
    }
}

// A mesh triangle in a sensor mode: clipped and culled as shaded, with the
// world normals at the clipped polygon's vertices.
void draw_mesh_triangle_sensor(FrameBuffers& fb, const ViewContext& vc, const Vec3& a, const Vec3& b, const Vec3& c,
                               const glm::vec3& na, const glm::vec3& nb, const glm::vec3& nc) {
    const ClipVertex ac{worldToCameraSpace(vc, a), na, vec3f(a)};
    const ClipVertex bc{worldToCameraSpace(vc, b), nb, vec3f(b)};
    const ClipVertex cc{worldToCameraSpace(vc, c), nc, vec3f(c)};
    ClipPoly poly;
    const size_t count = clipTriangleNearFar(vc, ac, bc, cc, poly);
    if (count < 3) {
        return;
    }
    const ScreenPoint sa = projectCameraSpace(vc, poly[0].pos);
    for (size_t i = 1; i + 1 < count; ++i) {
        const ScreenPoint sb = projectCameraSpace(vc, poly[i].pos);
        const ScreenPoint sc = projectCameraSpace(vc, poly[i + 1].pos);
        if (edgeFn(sa, sb, sc) > 0.0) {
            continue;  // SR-13: back face, culled as in shaded mode.
        }
        rasterizeTriangleSensor(fb, sa, sb, sc, poly[0].normal, poly[i].normal, poly[i + 1].normal);
    }
}

// ---------------------------------------------------------------------------
// draw_mesh_item -- NEW. Draws one DrawItem's MeshData, submesh by submesh
// (SR-11 contract: an empty submesh triple means exactly one implicit
// submesh spanning the whole index buffer at material index 0), honouring
// DrawItem::material_override when set (it replaces the submesh's own
// material for every submesh in the item, per task-R6-brief.md's own
// "material lookup per submesh with DrawItem::material_override" framing).
// DrawMode::shaded Gouraud-fills each triangle (SR-18: per-vertex normals,
// interpolated colour) via draw_mesh_triangle_shaded (culled); DrawMode::
// wireframe draws each triangle's three edges via draw_world_segment (not
// culled, per SR-13) using the submesh's flat, UNLIT base colour -- the "old
// look", deliberately left untouched by lighting (this renderer's debug/
// comparison view, raster_cpu.hpp's own header comment), now applied to real
// tessellated geometry instead of hand-built edge lists.
//
// MeshData::normals is read HERE now (S7a Task R6 -- this comment used to say
// "deliberately unread ... Task R6 is where normals start mattering"; this is
// that task): each triangle's three per-vertex LOCAL normals are transformed
// to WORLD space (transform_normal(), scene.hpp) and handed to
// draw_mesh_triangle_shaded for Gouraud shading in DrawMode::shaded. Missing
// or truncated normals (a malformed/truncated file -- this function trusts
// none of MeshData, per the review-finding note above) skip just that
// triangle in shaded mode, the same "some triangles silently skipped, never
// a crash" posture already applied to indices/submesh ranges; wireframe mode
// never needs a normal at all and is unaffected.
// ---------------------------------------------------------------------------

// DrawMode::velocity's ramp (SL9c): blue at rest, red at options.velocity_-
// scale_mps, CLAMPED above it rather than wrapped -- a fast outlier must read
// as "at least this fast", never loop back through the slow colours and look
// stationary. A display normalisation only; nothing here reaches physics.
[[nodiscard]] glm::vec3 velocity_ramp(float speed_mps, float scale_mps) noexcept {
    // A non-positive scale would divide by zero or invert the ramp; treat it as
    // "everything is at the top" rather than producing NaN colours.
    if (!(scale_mps > 0.0f)) return glm::vec3(1.0f, 0.0f, 0.0f);
    const float u = std::clamp(speed_mps / scale_mps, 0.0f, 1.0f);
    return glm::vec3(u, 0.0f, 1.0f - u);
}

// `blended`: the see-through pass (RND-11) -- each submesh blends over the frame with its resolved material's
// alpha, 0..1, instead of replacing it. Shaded frames only; the caller guards that.
void draw_mesh_item(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene, const DrawItem& item,
                     const RenderOptions& options, const ShadowSet* shadow, bool blended = false) {
    const DrawMode mode = options.mode;
    if (item.mesh_index >= scene.meshes.size()) {
        return;  // kNoMesh, or an out-of-range slot -- nothing to draw.
    }
    if (!layer_drawn(item.layer, options.layer_mask)) {
        return;  // the prop layer: a masked item is absent (no colour, depth or surface record)
    }
    // RND-8: this item's pixels record whether it is a wall in the flow;
    // draw_mesh_triangle_shaded() adds each triangle's normal.
    const SurfaceScope surface_scope(fb, SurfaceInfo{glm::vec3(0.0f), item.flow_wall, item.flow_gain});
    if (mode == DrawMode::segmentation) {
        fb.flat_now = item_segment_colour(scene, item, options.segment_by);
    }
    // SR-17a, distilled ONCE per item rather than per triangle or per pixel.
    // SHADED-ONLY, the same gate ruling SR-22 puts on the analytic ground and
    // the infinite grid: hazing a wireframe's edges would be a mode-contract
    // violation, and there is no surface there for atmosphere to sit in front
    // of. `mode` is read here, so a future mode inherits the gate rather than
    // the term.
    const AtmosphereContext atmo{
        .eye = glm::vec3(static_cast<float>(vc.camPos[0]), static_cast<float>(vc.camPos[1]),
                         static_cast<float>(vc.camPos[2])),
        .lighting = &scene.lighting,
        .strength = (mode == DrawMode::shaded) ? options.horizon_blend_strength : 0.0f,
        .onset = options.horizon_blend_onset,
    };
    const MeshData& mesh = scene.meshes[item.mesh_index];
    if (mesh.indices.empty()) {
        return;  // an allocated-but-not-yet-tessellated placeholder (SR-9), or a genuinely empty mesh.
    }
    if (scene.materials.empty()) {
        return;  // no material to shade with at all -- nothing safe to fall back to (review finding).
    }

    // Review finding: scene.hpp's own MESH INDEX SPACE note says resolving a
    // world visual reference to real geometry (a MeshData's positions/
    // indices/submesh_* arrays) is the CALLER's job -- e.g. Task R4's glTF
    // loader, reading a file this module never validated. SR-11 declares
    // submesh_first_index/submesh_index_count/submesh_material parallel and
    // partitioning, but nothing upstream of this function enforces it, so
    // this loop trusts none of it: `submesh_count` is the SHORTEST of the
    // three arrays (never first_index.size() alone, which could outrun the
    // other two), every submesh's [first, first+count) range is checked
    // against indices.size() before use, and every triangle's three indices
    // are checked against positions.size() before being dereferenced. A
    // malformed or truncated file degrades to "some triangles/submeshes
    // silently skipped" -- never an out-of-bounds read.
    const bool has_submeshes = !mesh.submesh_first_index.empty();
    const size_t submesh_count =
        has_submeshes ? std::min({mesh.submesh_first_index.size(), mesh.submesh_index_count.size(),
                                   mesh.submesh_material.size()})
                      : size_t{1};

    for (size_t s = 0; s < submesh_count; ++s) {
        const uint32_t first = has_submeshes ? mesh.submesh_first_index[s] : 0u;
        const uint32_t count = has_submeshes ? mesh.submesh_index_count[s] : static_cast<uint32_t>(mesh.indices.size());
        if (first > mesh.indices.size() || count > mesh.indices.size() - first) {
            continue;  // this submesh's range runs past the index buffer -- skip it, not the whole mesh.
        }
        const uint32_t submesh_material_index = has_submeshes ? mesh.submesh_material[s] : 0u;
        const uint32_t material_index =
            item.material_override != kNoMaterial ? item.material_override : submesh_material_index;
        // Fallback to the default material (index 0) only now that
        // scene.materials is known non-empty (checked above) -- an untrusted
        // index must never fall back onto an equally untrusted one (review
        // finding).
        const Material& resolved =
            material_index < scene.materials.size() ? scene.materials[material_index] : scene.materials[0];

        // DrawMode::velocity keeps the geometry and the lighting and replaces
        // only the base colour, so the frame still reads as a lit 3D scene
        // whose hue encodes speed -- rather than a flat silhouette that loses
        // the shape the speed belongs to. Everything else about the pipeline is
        // untouched, which is what keeps this mode from perturbing the others.
        Material velocity_tinted;
        if (mode == DrawMode::velocity) {
            velocity_tinted = resolved;
            velocity_tinted.base_color =
                glm::vec4(velocity_ramp(item.speed_mps, options.velocity_scale_mps), 1.0f);
        }
        const Material& material = (mode == DrawMode::velocity) ? velocity_tinted : resolved;
        // SP-4: an item that asks for the scene's planar texture is lit as a WHITE material and takes its albedo from the texture per pixel (shaded mode only; the others draw the material).
        const PlanarTexture* texture = (mode == DrawMode::shaded && item.planar_textured && scene.planar_texture) ? &*scene.planar_texture : nullptr;
        // O168: a lambert material that carries a pattern (and no planar texture: that wins) is lit as a white material too and takes its albedo from the pattern per pixel (shaded mode only).
        const bool patterned = mode == DrawMode::shaded && texture == nullptr && material.shading == 0u && material.pattern.has_value() && material.pattern->kind != PatternKind::none;
        PatternShade pattern_shade;
        if (patterned) {
            pattern_shade.pattern = &*material.pattern;
            pattern_shade.footprint_per_depth = static_cast<float>(2.0 * tan32(vc.fovY * 0.5) / static_cast<double>(vc.height));
            pattern_shade.eye = glm::vec3(static_cast<float>(vc.camPos[0]), static_cast<float>(vc.camPos[1]), static_cast<float>(vc.camPos[2]));
            {
                // the ray's change per pixel, in world space: the camera's right and up axes times 2 aspect / (f W) and -2 / (f H), where f = 1 / tan(fov / 2) (the terms the background ray is built from)
                double camQ[4];
                quatConjugate(vc.camOrientationConj, camQ);
                const Vec3 right_world = rotateByQuat(camQ, Vec3{1.0, 0.0, 0.0}), up_world = rotateByQuat(camQ, Vec3{0.0, 1.0, 0.0});
                const double f = 1.0 / tan32(vc.fovY * 0.5);
                const double aspect = static_cast<double>(vc.width) / static_cast<double>(vc.height);
                pattern_shade.step_x = vec3f(right_world * (2.0 * aspect / f / static_cast<double>(vc.width)));
                pattern_shade.step_y = vec3f(up_world * (-2.0 / f / static_cast<double>(vc.height)));
            }
        }
        // Slice B: a lambert material that carries PBR-lite (and no planar texture: that wins) is shaded per pixel (shaded mode only; unlit and emissive ignore it, the sensor modes and the wireframe never reach this).
        const bool pbr_shaded = mode == DrawMode::shaded && texture == nullptr && material.shading == 0u && material.pbr.has_value();
        PbrShade pbr_shade;
        if (pbr_shaded) {
            pbr_shade.params = &*material.pbr;
            pbr_shade.lighting = &scene.lighting;
            pbr_shade.base = glm::vec3(material.base_color);
            pbr_shade.eye = glm::vec3(static_cast<float>(vc.camPos[0]), static_cast<float>(vc.camPos[1]), static_cast<float>(vc.camPos[2]));
        }
        Material white_lit = material;
        if (texture != nullptr || patterned) white_lit.base_color = glm::vec4(1.0f, 1.0f, 1.0f, material.base_color.a);
        const Material& lit_material = (texture != nullptr || patterned) ? white_lit : material;

        // The see-through pass: this submesh's alpha, a NaN or negative one 0 (nothing to blend), above 1 clamped.
        // An alpha of 0 draws nothing at all.
        float alpha = 1.0f;
        if (blended) {
            alpha = resolved.base_color.a;
            alpha = !(alpha > 0.0f) ? 0.0f : std::min(alpha, 1.0f);
            if (alpha <= 0.0f) continue;
        }
        fb.blend_alpha = blended ? alpha : -1.0f;

        // Wireframe's flat colour -- the submesh's raw base_color, never
        // relit (this function's own header comment above).
        const uint8_t r = to_byte(material.base_color.r);
        const uint8_t g = to_byte(material.base_color.g);
        const uint8_t b = to_byte(material.base_color.b);

        for (uint32_t t = 0; t + 3 <= count; t += 3) {
            const uint32_t ia = mesh.indices[first + t];
            const uint32_t ib = mesh.indices[first + t + 1];
            const uint32_t ic = mesh.indices[first + t + 2];
            if (ia >= mesh.positions.size() || ib >= mesh.positions.size() || ic >= mesh.positions.size()) {
                continue;  // an index points past the vertex buffer -- skip this triangle, not the mesh.
            }

            const glm::vec3 wa(item.local_to_world * glm::vec4(mesh.positions[ia], 1.0f));
            const glm::vec3 wb(item.local_to_world * glm::vec4(mesh.positions[ib], 1.0f));
            const glm::vec3 wc(item.local_to_world * glm::vec4(mesh.positions[ic], 1.0f));

            if (mode == DrawMode::wireframe) {
                draw_world_segment(fb, vc, vec3d(wa), vec3d(wb), r, g, b);
                draw_world_segment(fb, vc, vec3d(wb), vec3d(wc), r, g, b);
                draw_world_segment(fb, vc, vec3d(wc), vec3d(wa), r, g, b);
            } else {
                const bool has_normals =
                    ia < mesh.normals.size() && ib < mesh.normals.size() && ic < mesh.normals.size();
                if (!has_normals) {
                    continue;  // malformed/truncated normals -- skip this triangle rather than shade it wrong.
                }
                const glm::vec3 na = transform_normal(item.local_to_world, mesh.normals[ia]);
                const glm::vec3 nb = transform_normal(item.local_to_world, mesh.normals[ib]);
                const glm::vec3 nc = transform_normal(item.local_to_world, mesh.normals[ic]);
                if (is_sensor_mode(mode)) {
                    draw_mesh_triangle_sensor(fb, vc, vec3d(wa), vec3d(wb), vec3d(wc), na, nb, nc);
                } else {
                    draw_mesh_triangle_shaded(fb, vc, vec3d(wa), vec3d(wb), vec3d(wc), na, nb, nc, lit_material,
                                               scene.lighting, shadow, atmo, texture, patterned ? &pattern_shade : nullptr, pbr_shaded ? &pbr_shade : nullptr);
                }
            }
        }
        fb.blend_alpha = -1.0f;
    }
}

// RND-11: where a see-through item is drawn. Shaded frames blend it after the opaque passes; velocity and the sensor
// modes leave it out; wireframe draws its edges like any item's (the flag is shaded's).
[[nodiscard]] bool see_through_left_out(const DrawItem& item, DrawMode mode) {
    return item.see_through && mode != DrawMode::wireframe;
}

// ---------------------------------------------------------------------------
// CSG subtrees, ray-marched per pixel within their boxes (RS3, replacement
// signed 2026-10-05; rendering/plans/2026-10-04-b2-raymarched-csg-plan.md).
// ---------------------------------------------------------------------------

struct PixelRect {
    int x0 = 0, y0 = 0, x1 = -1, y1 = -1;  // inclusive
};

// The pixels whose centres can see `box`: the bounding rectangle of its
// projected corners, or the whole frame when a corner is nearer than the
// near plane. False when no pixel can: the box is wholly nearer than the near
// plane, or projects off the frame.
[[nodiscard]] bool box_pixel_rect(const ViewContext& vc, const Aabb& box, PixelRect& rect) {
    double min_x = std::numeric_limits<double>::max(), min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest(), max_y = std::numeric_limits<double>::lowest();
    bool nearer_than_near = false;
    bool beyond_near = false;
    for (int i = 0; i < 8; ++i) {
        const Vec3 corner{static_cast<double>((i & 1) != 0 ? box.max.x : box.min.x),
                          static_cast<double>((i & 2) != 0 ? box.max.y : box.min.y),
                          static_cast<double>((i & 4) != 0 ? box.max.z : box.min.z)};
        const Vec3 pc = worldToCameraSpace(vc, corner);
        if (-pc.z < vc.nearP) {
            nearer_than_near = true;
            continue;
        }
        beyond_near = true;
        const ScreenPoint sp = projectCameraSpace(vc, pc);
        min_x = std::min(min_x, sp.x);
        max_x = std::max(max_x, sp.x);
        min_y = std::min(min_y, sp.y);
        max_y = std::max(max_y, sp.y);
    }
    const double last_x = static_cast<double>(vc.width) - 1.0;
    const double last_y = static_cast<double>(vc.height) - 1.0;
    if (!beyond_near) {
        return false;
    }
    if (nearer_than_near) {
        rect = PixelRect{0, 0, static_cast<int>(last_x), static_cast<int>(last_y)};
        return true;
    }
    if (max_x < 0.0 || max_y < 0.0 || min_x > last_x + 1.0 || min_y > last_y + 1.0) {
        return false;
    }
    // Clamped in double before the cast, so a far-off corner cannot overflow an int.
    rect.x0 = static_cast<int>(std::clamp(std::floor(min_x), 0.0, last_x));
    rect.x1 = static_cast<int>(std::clamp(std::ceil(max_x), 0.0, last_x));
    rect.y0 = static_cast<int>(std::clamp(std::floor(min_y), 0.0, last_y));
    rect.y1 = static_cast<int>(std::clamp(std::ceil(max_y), 0.0, last_y));
    return true;
}

// Clips the ray origin + dir * t to `box` (the slab test). False on a miss.
[[nodiscard]] bool clip_ray_to_box(const glm::vec3& origin, const glm::vec3& dir, const Aabb& box, float& t_enter,
                                   float& t_exit) {
    t_enter = std::numeric_limits<float>::lowest();
    t_exit = std::numeric_limits<float>::max();
    for (int a = 0; a < 3; ++a) {
        if (dir[a] == 0.0f) {
            if (origin[a] < box.min[a] || origin[a] > box.max[a]) {
                return false;  // parallel to this slab and outside it
            }
            continue;
        }
        const float inv = 1.0f / dir[a];
        float ta = (box.min[a] - origin[a]) * inv;
        float tb = (box.max[a] - origin[a]) * inv;
        if (ta > tb) {
            std::swap(ta, tb);
        }
        t_enter = std::max(t_enter, ta);
        t_exit = std::min(t_exit, tb);
    }
    return t_enter <= t_exit && t_exit >= 0.0f;
}

// Ray-marches each CSG subtree over the pixels its box covers, writing colour
// and depth as a mesh fill does. The rays and the march are the reference's
// own (render/raymarch.hpp), so a subtree draws to the reference's epsilon:
// a wall of any thickness, with nothing folded. Shading follows
// draw_mesh_item: the draw item's material (one per subtree, as its mesh
// had), shade_vertex_color() with the SDF gradient as the normal, the shadow
// lookup, and the SR-17a blend. Runs after every mesh, so the depth already
// in a pixel also ends that pixel's march early.
void draw_csg_subtrees(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene, const Camera& camera,
                       const RenderOptions& options, const ShadowSet* shadow) {
    if (scene.materials.empty()) {
        return;  // nothing to shade with, as draw_mesh_item
    }
    const DrawMode mode = options.mode;
    const AtmosphereContext atmo{
        .eye = camera.position,
        .lighting = &scene.lighting,
        .strength = (mode == DrawMode::shaded) ? options.horizon_blend_strength : 0.0f,
        .onset = options.horizon_blend_onset,
    };
    const RayGrid grid = ray_grid(camera, fb.width, fb.height);
    const SurfaceScope surface_scope(fb, SurfaceInfo{});  // set per pixel below

    for (const CsgSubtree& sub : scene.csg_subtrees) {
        // render() has refused an empty program and a draw item past the statics.
        const DrawItem& item = scene.statics[sub.draw_item];
        if (!layer_drawn(item.layer, options.layer_mask)) continue;  // the prop layer: a masked subtree is not marched
        const uint32_t material_index = item.material_override != kNoMaterial ? item.material_override : 0u;
        const Material& resolved =
            material_index < scene.materials.size() ? scene.materials[material_index] : scene.materials[0];
        Material velocity_tinted;
        if (mode == DrawMode::velocity) {
            velocity_tinted = resolved;
            velocity_tinted.base_color = glm::vec4(velocity_ramp(item.speed_mps, options.velocity_scale_mps), 1.0f);
        }
        const Material& material = (mode == DrawMode::velocity) ? velocity_tinted : resolved;
        const Rgb8 flat =
            mode == DrawMode::segmentation ? item_segment_colour(scene, item, options.segment_by) : Rgb8{0, 0, 0};

        PixelRect rect;
        if (!box_pixel_rect(vc, sub.bounds, rect)) {
            continue;
        }
        for (int y = rect.y0; y <= rect.y1; ++y) {
            for (int x = rect.x0; x <= rect.x1; ++x) {
                const CameraRay ray = camera_ray(grid, static_cast<uint32_t>(x), static_cast<uint32_t>(y));
                float t_enter = 0.0f, t_exit = 0.0f;
                if (!clip_ray_to_box(grid.origin, ray.dir_world, sub.bounds, t_enter, t_exit)) {
                    continue;
                }
                // Near and far bound camera-space depth, as in the reference.
                const float cos_theta = -ray.dir_cam.z;
                float t_end = std::min(camera.far_plane / cos_theta, t_exit);
                const double nearer = fb.depth[static_cast<size_t>(y) * fb.width + static_cast<size_t>(x)];
                if (nearer > 0.0) {
                    // A surface already drawn here hides anything beyond it.
                    t_end = std::min(t_end, static_cast<float>(1.0 / nearer) / cos_theta);
                }
                const float t_start = std::max(camera.near_plane / cos_theta, t_enter);
                if (!(t_start <= t_end)) {
                    continue;
                }
                const MarchHit march = sphere_trace(sub.program, grid.origin, ray.dir_world, t_start, t_end);
                if (!march.hit) {
                    continue;
                }
                const Vec3 pc = worldToCameraSpace(vc, vec3d(march.p));
                if (!(-pc.z > 0.0)) {
                    continue;
                }
                const glm::vec3 raw_normal = spade::gradient(sub.program, march.p);
                const float normal_len = glm::length(raw_normal);
                const glm::vec3 normal = normal_len > 0.0f ? raw_normal / normal_len : glm::vec3(0.0f, 1.0f, 0.0f);
                if (is_sensor_mode(mode)) {
                    fb.normal_now = normal;
                    setPixelIfCloser(fb, x, y, 1.0 / (-pc.z), flat[0], flat[1], flat[2]);
                    continue;
                }
                glm::vec3 color;
                if (mode == DrawMode::shaded && material.shading == 0u && material.pbr.has_value()) {
                    // Slice B on a marched CSG subtree: the same shade_pixel_pbr as a mesh pixel, at the march's hit and the eye ray; a shadow removes the sun's two terms only.
                    const glm::vec3 to_eye = -ray.dir_world;  // unit
                    const PbrShaded pbr = shade_pixel_pbr(glm::vec3(material.base_color), *material.pbr, scene.lighting, normal, to_eye);
                    color = pbr.combined();
                    if (shadow != nullptr) color = color - pbr.sun() * (1.0f - shadow->sample(march.p, normal));
                } else {
                    const ShadedColor shaded = shade_vertex_color(material, scene.lighting, normal);
                    color = shaded.combined;
                    if (shadow != nullptr) {
                        color = apply_shadow(shaded, shadow->sample(march.p, normal));
                    }
                }
                if (atmo.active()) {
                    const glm::vec3 eye_to_surface = march.p - atmo.eye;
                    const float view_distance = std::sqrt(glm::dot(eye_to_surface, eye_to_surface));
                    const glm::vec3 sky = sky_gradient_color(*atmo.lighting, eye_to_surface);
                    color = horizon_blend(color, sky, view_distance, atmo.onset, atmo.strength);
                }
                if (fb.surfaces != nullptr) {  // RND-8: the gradient, turned toward the eye
                    fb.surface_now = SurfaceInfo{glm::dot(normal, ray.dir_world) > 0.0f ? -normal : normal,
                                                 item.flow_wall, item.flow_gain};
                }
                setPixelIfCloser(fb, x, y, 1.0 / (-pc.z), to_byte(color.r), to_byte(color.g), to_byte(color.b));
            }
        }
    }
}

// Paints each opaque pixel inside the colouring volume's box with its
// quantity's colour at the pixel's surface point, rebuilt from depth along
// the camera ray (render/flow_field.hpp). Unlit; colour only. A no-data
// sample keeps the shaded colour and is counted in `report`.
void draw_flow_surface_colouring(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene,
                                 const Camera& camera, FlowFrameReport* report) {
    if (!scene.flow_surface_colouring) {
        return;
    }
    // render() has refused a malformed colouring.
    const FlowSurfaceColouring& colouring = *scene.flow_surface_colouring;
    const FlowVolumeHeader& h = colouring.volume->header;
    const PreparedTransfer prepared = prepare_transfer(colouring.colours, h);
    const FlowSampler sampler = make_flow_sampler(*colouring.volume);
    const glm::vec3 extent(static_cast<float>(h.nx), static_cast<float>(h.ny), static_cast<float>(h.nz));
    const Aabb box{h.origin, h.origin + extent * h.cell};
    PixelRect rect;
    if (!box_pixel_rect(vc, box, rect)) {
        return;
    }
    const RayGrid grid = ray_grid(camera, fb.width, fb.height);
    for (int y = rect.y0; y <= rect.y1; ++y) {
        for (int x = rect.x0; x <= rect.x1; ++x) {
            const size_t idx = static_cast<size_t>(y) * fb.width + static_cast<size_t>(x);
            if (!(fb.depth[idx] > 0.0)) {
                continue;  // no surface here
            }
            const CameraRay ray = camera_ray(grid, static_cast<uint32_t>(x), static_cast<uint32_t>(y));
            const float t = static_cast<float>(1.0 / fb.depth[idx]) / -ray.dir_cam.z;
            const glm::vec3 p = grid.origin + ray.dir_world * t;
            if (p.x < box.min.x || p.y < box.min.y || p.z < box.min.z || p.x > box.max.x || p.y > box.max.y ||
                p.z > box.max.z) {
                continue;
            }
            // RND-8: only walls in the flow, when asked; the value read off the
            // wall along the normal, when asked.
            const SurfaceInfo* surface = fb.surfaces != nullptr ? &(*fb.surfaces)[idx] : nullptr;
            if (colouring.walls_only && (surface == nullptr || !surface->flow_wall)) {
                continue;
            }
            glm::vec3 step(0.0f);
            float offset_m = 0.0f;
            if (colouring.offset_cells > 0.0f && surface != nullptr) {
                offset_m = colouring.offset_cells * h.cell;
                step = surface->normal * offset_m;
            }
            FlowValue v = sample_quantity(sampler, colouring.colours.quantity, p + step);
            float read_at = offset_m;  // how far from the wall the value was read
            if (v.no_data && colouring.search_cells > 0.0f && surface != nullptr) {
                // a solid at the offset: on outward along the normal to the first fluid sample, half a cell at a time (as the GL program steps)
                const float half_cell = 0.5f * h.cell;
                const float reach = colouring.search_cells * h.cell;
                for (float d = half_cell; v.no_data && d <= reach + 1e-6f * h.cell; d += half_cell) {
                    v = sample_quantity(sampler, colouring.colours.quantity, p + step + surface->normal * d);
                    if (!v.no_data) read_at = offset_m + d;
                }
            }
            if (colouring.extrapolate && !v.no_data) {
                // the line through the read at `read_at` and the one an offset further out, taken to the wall: 2 v(delta) - v(2 delta) when no search was needed
                const FlowValue far = sample_quantity(sampler, colouring.colours.quantity, p + (surface != nullptr ? surface->normal : glm::vec3(0.0f)) * (read_at + offset_m));
                if (far.no_data) {
                    v = far;
                } else if (read_at == offset_m) {
                    v = FlowValue{2.0f * v.value - far.value, false};
                } else {
                    v = FlowValue{v.value - (far.value - v.value) * (read_at / offset_m), false};
                }
            }
            if (v.no_data) {
                if (report != nullptr) ++report->surface_pixels_no_data;
                continue;
            }
            float value = v.value;
            if (surface != nullptr && surface->flow_wall && surface->flow_gain != 1.0f && prepared.inv_span > 0.0f) {  // this wall's own range: scaled about the map's centre
                const float centre = prepared.range.min + 0.5f / prepared.inv_span;
                value = centre + (value - centre) * surface->flow_gain;
            }
            glm::vec3 c = apply_transfer(prepared, value).colour;
            if (colouring.shade) {  // the hue, lit for shape: the floor plus N.L of the scene's sun
                const float n_dot_l = surface != nullptr ? std::max(glm::dot(surface->normal, scene.lighting.sun_direction), 0.0f) : 0.0f;
                c *= kSurfaceShadeFloor + (1.0f - kSurfaceShadeFloor) * n_dot_l;
            }
            uint8_t* px = &fb.pixels[idx * 4u];  // B, G, R, X
            px[0] = to_byte(c.b);
            px[1] = to_byte(c.g);
            px[2] = to_byte(c.r);
        }
    }
}

// Composites each flow layer over the frame (render/flow_render.hpp): per
// pixel of its box, the camera ray clipped to the box, the near and far
// planes and the opaque depth already drawn, marched by march_flow_ray(),
// then C + T C_behind. Colour only: a volume writes no depth. Fills
// `report`, when given, with each layer's ranges and no-data counts.
void draw_flow_layers(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene, const Camera& camera,
                      FlowFrameReport* report) {
    if (scene.flow_layers.empty()) {
        return;
    }
    const RayGrid grid = ray_grid(camera, fb.width, fb.height);
    for (const FlowLayer& layer : scene.flow_layers) {
        // render() has refused a malformed layer.
        const PreparedFlowLayer prepared = prepare_flow_layer(layer, &scene.lighting);
        FlowLayerReport layer_report;
        for (const PreparedTransfer& transfer : prepared.transfers) {
            layer_report.ranges.push_back(transfer.range);
        }
        layer_report.volume_no_data = layer.volume->header.no_data;
        PixelRect rect;
        if (box_pixel_rect(vc, prepared.box, rect)) {
            for (int y = rect.y0; y <= rect.y1; ++y) {
                for (int x = rect.x0; x <= rect.x1; ++x) {
                    const CameraRay ray = camera_ray(grid, static_cast<uint32_t>(x), static_cast<uint32_t>(y));
                    float t_enter = 0.0f, t_exit = 0.0f;
                    if (!clip_ray_to_box(grid.origin, ray.dir_world, prepared.box, t_enter, t_exit)) {
                        continue;
                    }
                    const size_t idx = static_cast<size_t>(y) * fb.width + static_cast<size_t>(x);
                    const float cos_theta = -ray.dir_cam.z;
                    float t_end = std::min(camera.far_plane / cos_theta, t_exit);
                    if (fb.depth[idx] > 0.0) {
                        // An opaque surface hides the air behind it.
                        t_end = std::min(t_end, static_cast<float>(1.0 / fb.depth[idx]) / cos_theta);
                    }
                    const float t_start = std::max(camera.near_plane / cos_theta, t_enter);
                    const FlowRayResult r = march_flow_ray(prepared, grid.origin, ray.dir_world, t_start, t_end);
                    if (r.crossed_no_data) {
                        ++layer_report.pixels_crossing_no_data;
                    }
                    if (r.transmittance == 1.0f && r.colour == glm::vec3(0.0f)) {
                        continue;  // nothing absorbed or emitted
                    }
                    if (std::isfinite(r.opaque_t)) {
                        // An opaque iso-surface is a surface: later layers and
                        // overlays are depth-tested against it.
                        fb.depth[idx] = std::max(fb.depth[idx], 1.0 / (static_cast<double>(r.opaque_t) * cos_theta));
                    }
                    uint8_t* px = &fb.pixels[idx * 4u];  // B, G, R, X
                    const glm::vec3 behind(static_cast<float>(px[2]) / 255.0f, static_cast<float>(px[1]) / 255.0f,
                                           static_cast<float>(px[0]) / 255.0f);
                    const glm::vec3 out = r.colour + r.transmittance * behind;
                    px[0] = to_byte(out.b);
                    px[1] = to_byte(out.g);
                    px[2] = to_byte(out.r);
                }
            }
        }
        if (report != nullptr) {
            report->layers.push_back(std::move(layer_report));
        }
    }
}

// STYLED LINES (FlowLineStyle): capsules of a width in pixels with coverage anti-aliasing and a glow, blended
// over what is behind, in two passes: the pixels with coverage under one half (the fringe and the glow), which
// write no depth, then those with one half or more, which do. GL's flow-line program computes the same numbers
// per fragment. float32 throughout; no libm (TD-3): sqrt and arithmetic only.
//
// D182 S1: three passes. 0 and 1 are the above for the polylines that depth-test; pass 2 draws the ones that do not (FlowPolyline::depth_test false)
// over the frame, in submission order, reading no depth and writing none. A polyline draws only in the slot its mask names (FlowPolyline::slots,
// RenderOptions::slot); `ui_scale` multiplies the width and the glow. Per segment: the colour and alpha by FlowPolyline::shading (as_before: the mean
// colour, the alpha interpolated; gradient: both interpolated; flat_mean: both channels' whole-byte means, (a + b + 1) / 2), a flat cap at the
// polyline's two ends (no pixel past the end point, half a pixel of coverage at it, no glow), aa false (coverage 1 at 0.5 or more, else 0, no glow).
void draw_styled_flow_lines(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene, uint32_t slot, uint32_t layer_mask, float ui_scale) {
    const FlowLineStyle& style = scene.flow_line_style;
    const float strength = style.glow_strength;
    for (int pass = 0; pass < 3; ++pass) {
        for (const FlowPolyline& line : scene.flow_polylines) {
            if (((line.slots >> slot) & 1u) == 0u || !layer_drawn(line.layer, layer_mask)) continue;
            if (line.depth_test == (pass == 2)) continue;           // the tested lines draw in passes 0 and 1, the untested in pass 2
            const float width = effective_width_px(line, style) * ui_scale;  // a polyline's own, else the scene's
            if (!(width > 0.0f)) continue;                                   // the one-pixel line, drawn after these
            const float half = 0.5f * width;
            const bool flat_cap = line.cap == LineCap::flat;
            const float glow = (line.aa && !flat_cap) ? style.glow_px * ui_scale : 0.0f;
            const bool has_alphas = !line.alphas.empty();
            const size_t n = line.points.size();
            const int pad = static_cast<int>(std::ceil(half + glow)) + 1;
            for (size_t i = 0; i + 1u < n; ++i) {
                const bool flat_a = flat_cap && i == 0u;
                const bool flat_b = flat_cap && i + 2u == n;
                const glm::vec3& col_a = line.colours[i];
                const glm::vec3& col_b = line.colours[i + 1u];
                const float alpha_a = has_alphas ? line.alphas[i] : 1.0f;
                const float alpha_b = has_alphas ? line.alphas[i + 1u] : 1.0f;
                float flat_src[3];   // the segment's one colour (as_before, flat_mean)
                float flat_alpha = 1.0f;
                if (line.shading == LineShading::flat_mean) {
                    flat_src[0] = static_cast<float>((static_cast<int>(to_byte(col_a.r)) + static_cast<int>(to_byte(col_b.r)) + 1) / 2) / 255.0f;
                    flat_src[1] = static_cast<float>((static_cast<int>(to_byte(col_a.g)) + static_cast<int>(to_byte(col_b.g)) + 1) / 2) / 255.0f;
                    flat_src[2] = static_cast<float>((static_cast<int>(to_byte(col_a.b)) + static_cast<int>(to_byte(col_b.b)) + 1) / 2) / 255.0f;
                    flat_alpha = static_cast<float>((static_cast<int>(to_byte(alpha_a)) + static_cast<int>(to_byte(alpha_b)) + 1) / 2) / 255.0f;
                } else {
                    const glm::vec3 c = 0.5f * (col_a + col_b);
                    flat_src[0] = static_cast<float>(to_byte(c.r)) / 255.0f;
                    flat_src[1] = static_cast<float>(to_byte(c.g)) / 255.0f;
                    flat_src[2] = static_cast<float>(to_byte(c.b)) / 255.0f;
                }
                Vec3 ac = worldToCameraSpace(vc, vec3d(line.points[i]));
                Vec3 bc = worldToCameraSpace(vc, vec3d(line.points[i + 1u]));
                if (!clipSegmentToHalfSpace(ac, bc, -vc.nearP, /*keepLessEq=*/true)) continue;
                if (!clipSegmentToHalfSpace(ac, bc, -vc.farP, /*keepLessEq=*/false)) continue;
                const ScreenPoint sa = projectCameraSpace(vc, ac);
                const ScreenPoint sb = projectCameraSpace(vc, bc);
                const float ax = static_cast<float>(sa.x), ay = static_cast<float>(sa.y);
                const float bx = static_cast<float>(sb.x), by = static_cast<float>(sb.y);
                const float abx = bx - ax, aby = by - ay;
                const float l2 = abx * abx + aby * aby;
                if ((flat_a || flat_b) && !(l2 > 1.0e-12f)) continue;  // a flat end of no length has no direction to be square to
                const float len = std::sqrt(l2);
                const int x0 = std::max(0, static_cast<int>(std::floor(std::min(ax, bx))) - pad);
                const int x1 = std::min(static_cast<int>(fb.width) - 1, static_cast<int>(std::floor(std::max(ax, bx))) + pad);
                const int y0 = std::max(0, static_cast<int>(std::floor(std::min(ay, by))) - pad);
                const int y1 = std::min(static_cast<int>(fb.height) - 1, static_cast<int>(std::floor(std::max(ay, by))) + pad);
                for (int y = y0; y <= y1; ++y) {
                    for (int x = x0; x <= x1; ++x) {
                        const float px = static_cast<float>(x) + 0.5f, py = static_cast<float>(y) + 0.5f;
                        const float tu = l2 > 1.0e-12f ? ((px - ax) * abx + (py - ay) * aby) / l2 : 0.0f;
                        const float t = std::min(1.0f, std::max(0.0f, tu));  // where along the segment, for the colour, the alpha and the depth
                        float td = t;                                        // where the distance is measured from: a flat end is a line, not a point
                        float end_cov = 1.0f;
                        if (flat_a) {
                            if (tu < 0.0f) td = tu;
                            end_cov = std::min(end_cov, std::min(1.0f, std::max(0.0f, 0.5f + tu * len)));
                        }
                        if (flat_b) {
                            if (tu > 1.0f) td = tu;
                            end_cov = std::min(end_cov, std::min(1.0f, std::max(0.0f, 0.5f + (1.0f - tu) * len)));
                        }
                        const float dx = px - (ax + abx * td), dy = py - (ay + aby * td);
                        const float dist = std::sqrt(dx * dx + dy * dy);
                        float cov = std::min(1.0f, std::max(0.0f, half + 0.5f - dist)) * end_cov;
                        if (!line.aa) cov = cov >= 0.5f ? 1.0f : 0.0f;
                        float g = 0.0f;
                        if (glow > 0.0f) {
                            const float u = std::min(1.0f, std::max(0.0f, 1.0f - std::max(dist - half, 0.0f) / glow));
                            g = strength * u * u;
                        }
                        float along_alpha = 1.0f;  // the polyline's per-point alphas along this segment
                        float src[3] = {flat_src[0], flat_src[1], flat_src[2]};
                        if (line.shading == LineShading::flat_mean) {
                            along_alpha = flat_alpha;
                        } else {
                            if (has_alphas) along_alpha = alpha_a + (alpha_b - alpha_a) * t;
                            if (line.shading == LineShading::gradient) {
                                src[0] = col_a.r + (col_b.r - col_a.r) * t;
                                src[1] = col_a.g + (col_b.g - col_a.g) * t;
                                src[2] = col_a.b + (col_b.b - col_a.b) * t;
                            }
                        }
                        const float alpha = (cov + (1.0f - cov) * g) * along_alpha;
                        const bool core = cov * along_alpha >= 0.5f;
                        if (alpha <= 0.0f || (pass < 2 && core != (pass == 1))) continue;
                        const size_t idx = static_cast<size_t>(y) * fb.width + static_cast<size_t>(x);
                        const double inv = sa.invDepth + (sb.invDepth - sa.invDepth) * static_cast<double>(t);
                        if (pass < 2 && inv <= fb.depth[idx]) continue;  // not nearer than what is there (an untested line has no such rule)
                        uint8_t* p = &fb.pixels[idx * 4u];  // B, G, R, X
                        const float behind[3] = {static_cast<float>(p[2]) / 255.0f, static_cast<float>(p[1]) / 255.0f,
                                                 static_cast<float>(p[0]) / 255.0f};
                        p[0] = to_byte(behind[2] * (1.0f - alpha) + src[2] * alpha);
                        p[1] = to_byte(behind[1] * (1.0f - alpha) + src[1] * alpha);
                        p[2] = to_byte(behind[0] * (1.0f - alpha) + src[0] * alpha);
                        p[3] = kBgrxOpaqueByte;
                        if (core && pass < 2) {
                            fb.depth[idx] = inv;
                            if (fb.surfaces != nullptr) (*fb.surfaces)[idx] = fb.surface_now;
                            if (fb.normals != nullptr) (*fb.normals)[idx] = fb.normal_now;
                        }
                    }
                }
            }
        }
    }
}

// Streamlines and tracers (render/flow_lines.hpp), depth-tested and unlit:
// each segment in the mean of its ends' colours (the one-pixel line, or a styled one when the scene's
// flow_line_style has a width), each point a square of size_px pixels about its projection. render() has
// refused malformed ones.
void draw_flow_lines(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene, uint32_t slot, uint32_t layer_mask, float ui_scale) {
    // The polylines wider than a pixel (their own width, else the scene's) first, as capsules; then the one-pixel
    // lines. GL draws them in the same order.
    const FlowLineStyle& style = scene.flow_line_style;
    bool any_styled = false;
    for (const FlowPolyline& line : scene.flow_polylines) any_styled = any_styled || effective_width_px(line, style) > 0.0f;
    if (any_styled) draw_styled_flow_lines(fb, vc, scene, slot, layer_mask, ui_scale);
    for (const FlowPolyline& line : scene.flow_polylines) {
        if (effective_width_px(line, style) > 0.0f) continue;
        if (((line.slots >> slot) & 1u) == 0u || !layer_drawn(line.layer, layer_mask)) continue;
        for (size_t i = 0; i + 1u < line.points.size(); ++i) {
            const glm::vec3 c = 0.5f * (line.colours[i] + line.colours[i + 1u]);
            draw_world_segment(fb, vc, vec3d(line.points[i]), vec3d(line.points[i + 1u]), to_byte(c.r), to_byte(c.g),
                               to_byte(c.b));
        }
    }
    const FlowPoints& points = scene.flow_points;
    const int size = static_cast<int>(points.size_px);
    for (size_t i = 0; i < points.positions.size(); ++i) {
        const Vec3 pc = worldToCameraSpace(vc, vec3d(points.positions[i]));
        if (!(-pc.z >= vc.nearP && -pc.z <= vc.farP)) {
            continue;
        }
        const ScreenPoint sp = projectCameraSpace(vc, pc);
        const int x0 = static_cast<int>(std::floor(sp.x - 0.5 * size));
        const int y0 = static_cast<int>(std::floor(sp.y - 0.5 * size));
        const glm::vec3& c = points.colours[i];
        for (int y = y0; y < y0 + size; ++y) {
            for (int x = x0; x < x0 + size; ++x) {
                setPixelIfCloser(fb, x, y, sp.invDepth, to_byte(c.r), to_byte(c.g), to_byte(c.b));
            }
        }
    }
}

// World-anchored constant-pixel sprites (render/sprites.hpp, D182 S3), after the flow polylines. An anchor is projected with the camera's own pinhole (not
// projected when its camera-space z >= -1e-9; no near or far cull), then visible_if, cull_outside_view and the slot mask decide, then the shapes are
// rasterised in px from that point. render() has refused malformed ones.
template <typename Draw>
void for_each_projected_sprite(const ViewContext& vc, const RenderScene& scene, uint32_t slot, uint32_t layer_mask, Draw&& draw) {
    for (const WorldSprite& sprite : scene.sprites) {
        if (((sprite.slots >> slot) & 1u) == 0u || !layer_drawn(sprite.layer, layer_mask)) continue;
        const Vec3 pc = worldToCameraSpace(vc, Vec3{sprite.anchor.x, sprite.anchor.y, sprite.anchor.z});
        if (!(pc.z < -1.0e-9)) continue;
        const ScreenPoint sp = projectCameraSpace(vc, pc);
        if (sprite.visible_max_span_px > 0.0f) {
            // the edge point: the anchor plus visible_half_m along the camera's right, which is +x in camera space
            const ScreenPoint edge = projectCameraSpace(vc, Vec3{pc.x + static_cast<double>(sprite.visible_half_m), pc.y, pc.z});
            const double dx = edge.x - sp.x, dy = edge.y - sp.y;
            const double span = 2.0 * std::sqrt(dx * dx + dy * dy);
            if (!(span < static_cast<double>(sprite.visible_max_span_px))) continue;
        }
        if (sprite.cull_outside_view) {
            const double rx = std::floor(sp.x + 0.5), ry = std::floor(sp.y + 0.5);
            if (!(rx >= 0.0 && rx < static_cast<double>(vc.width) && ry >= 0.0 && ry < static_cast<double>(vc.height))) continue;
        }
        draw(sp.x, sp.y, sprite.shapes);
    }
}

// H1: whether an element is drawn by this render: its slot is in the element's mask and its layer is in the options' layer mask.
[[nodiscard]] bool hud_element_drawn(const HudElement& e, const RenderOptions& options) {
    return ((e.slots >> options.slot) & 1u) != 0u && ((options.layer_mask >> e.layer) & 1u) != 0u;
}

// H3: an element's clip box as a frame-pixel rectangle: the box (x, y, w, h) times ui_scale from the anchor point `at` (which already holds the offset), a pixel in it when its
// CENTRE is inside [bx, bx + bw): the pixels ceil(bx - 0.5) up to, not including, ceil(bx + bw - 0.5). Bounded to +-2^24 first so the cast is safe for any finite box.
[[nodiscard]] SpriteRect hud_clip_rect(const HudClip& c, const glm::dvec2& at, float ui_scale) {
    const auto lim = [](double v) { return std::min(16777216.0, std::max(-16777216.0, v)); };
    const double k = static_cast<double>(ui_scale);
    const double bx = at.x + static_cast<double>(c.x) * k, by = at.y + static_cast<double>(c.y) * k;
    const double bw = static_cast<double>(c.w) * k, bh = static_cast<double>(c.h) * k;
    return SpriteRect{static_cast<int>(std::ceil(lim(bx - 0.5))), static_cast<int>(std::ceil(lim(by - 0.5))), static_cast<int>(std::ceil(lim(bx + bw - 0.5))),
                      static_cast<int>(std::ceil(lim(by + bh - 0.5)))};
}

void draw_hud(FrameBuffers& fb, const RenderScene& scene, const RenderOptions& options) {
    for (const HudElement& e : scene.hud) {
        if (!hud_element_drawn(e, options)) continue;
        const glm::dvec2 at = hud_anchor_point(e.anchor, e.offset, fb.width, fb.height, options.ui_scale);
        if (e.clip) {
            const SpriteRect clip = hud_clip_rect(*e.clip, at, options.ui_scale);
            draw_sprite_shapes(fb.pixels, fb.width, fb.height, at.x, at.y, options.ui_scale, e.shapes, SpriteTarget::frame_bgrx, &clip);
        } else {
            draw_sprite_shapes(fb.pixels, fb.width, fb.height, at.x, at.y, options.ui_scale, e.shapes);
        }
    }
}

void draw_sprites(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene, uint32_t slot, uint32_t layer_mask, float ui_scale) {
    for_each_projected_sprite(vc, scene, slot, layer_mask, [&](double x, double y, const std::vector<SpriteShape>& shapes) {
        draw_sprite_shapes(fb.pixels, fb.width, fb.height, x, y, ui_scale, shapes);
    });
}

// ---------------------------------------------------------------------------
// Overlay passes (RenderOptions::overlays, PA-4) -- ported from the
// wireframe rasterizer's drawGroundGrid/drawWorldBounds/drawSpawnMarkers/
// drawBodyMarkers, adapted to read already-computed RenderScene fields
// (ground_y/has_ground, bounds, spawn_positions/spawn_orientations) instead
// of re-deriving them: scene_from_world() (Task R1) already ported
// groundPlaneY()/computeWorldBounds() into scene.cpp, so this file does not
// duplicate that heuristic a second time.
// ---------------------------------------------------------------------------

constexpr double kGridHalfExtent = 10.0;
constexpr double kGridStep = 1.0;

// Overlay depth bias (S7a Task R7, ruling SR-21 -- the ticket carried since
// Task R3, re-affirmed at Task R6, landed here because R7 is the remaining
// Phase-2 task that edits depth handling in this file). Pulls every OVERLAY
// draw (ground grid, world bounds, spawn/body markers, all four below) this
// many invDepth units toward the camera before it reaches setPixelIfCloser's
// depth test, so a genuine near-tie against the tessellated surface an
// overlay annotates is decided by INTENT -- the overlay should always read
// as drawn ON TOP of the surface it marks -- rather than by
// setPixelIfCloser's own "first writer wins" tie rule. That rule previously
// meant the MESH always won: overlays draw LAST in render()'s fixed order
// (statics, dynamics, THEN overlays), so at an exact or near-exact tie the
// mesh (drawn first) kept its pixel and the overlay silently vanished --
// e.g. the ground-grid overlay's y=0 line disappearing wherever a box's
// bottom face rests exactly at y=0, the SAME scenario this ticket's own
// text describes. Since overlays draw last, this bias can only ever affect
// an overlay-vs-already-drawn-geometry comparison, never the reverse.
//
// TUNED (not derived), and a DIFFERENT constant from shadow.cpp's
// kShadowDepthBias -- different units (an invDepth epsilon here, a
// world-space light-axis distance there), different failure mode (an
// overlay disappearing behind the surface it annotates, vs shadow acne),
// different provenance (this ticket, ruling SR-21, vs Step 2's shadow
// acne/peter-panning tuning). Conflating the two would be a defect even if
// the numbers happened to coincide (this task's own controller amendment).
// Chosen large enough to clear the floating-point evaluation-order noise
// between two DIFFERENT interpolation paths computing the SAME world point
// (a Gouraud-shaded mesh vertex vs. a grid line's own per-endpoint DDA,
// test_render_raster.cpp's own OverlayDepthBias.* tests measure that noise
// at several orders of magnitude below this value) while staying far too
// small to visibly displace an overlay line that is NOT at a real tie.
//
// KNOWN, DOCUMENTED (not fixed) LIMITATION (M5, R7 fix round 1): this is an
// ABSOLUTE bias on invDepth (~1/distance), so the EQUIVALENT world-space
// displacement it can win a depth tie by GROWS WITH THE SQUARE of distance,
// not linearly. Deriving it: biased invDepth = 1/d + eps has an equivalent
// distance d' = d / (1 + eps*d), so the displacement is
// Delta(d) = d - d' = eps*d^2 / (1 + eps*d) ~= eps*d^2 for eps*d << 1.
// Recomputed directly (not assumed) at eps = 1e-4: Delta(20m) ~= 4.0 cm,
// Delta(100m) ~= 99 cm (~1 m), Delta(200m) ~= 3.9 m. Harmless for this
// program's own OverlayDepthBias.* regression fixture (a ground grid within
// a few metres of the camera), but the world-bounds box and the spawn/
// body markers all follow scene.bounds and CAN be meaningfully far from the
// camera in a large world -- at ~100+ m this bias could plausibly let an
// overlay win a depth tie against real geometry that is genuinely closer by
// up to about a metre, a real (if rare) mis-ordering, not merely a
// theoretical one. NOT fixed here: a distance-proportional (relative, e.g.
// `invDepth *= 1 + k`) bias would bound this linearly instead of
// quadratically and is the natural next step, but retuning it needs its own
// empirical verification pass (this file's own "recompute, don't assume"
// discipline) rather than a hasty substitution alongside this round's other
// changes -- flagged for a follow-up rather than guessed at here.
//
// kOverlayDepthBias itself is declared in raster_cpu.hpp, so GL applies the
// same value (render_gl/gl_renderer.cpp's overlay pass).
//
// The four builders below produce overlay_geometry()'s lists in draw order.
// They compute every point in double exactly as the old draw_* functions
// did, so the CPU's overlay pixels are unchanged.

[[nodiscard]] glm::dvec3 dvec(const Vec3& v) { return glm::dvec3(v.x, v.y, v.z); }
[[nodiscard]] Vec3 from_dvec(const glm::dvec3& v) { return Vec3{v.x, v.y, v.z}; }

void append_ground_grid(OverlayGeometry& out, const RenderScene& scene) {
    // value_or(0.0f) equivalent -- the wireframe rasterizer's own
    // drawGroundGrid always drew a grid, defaulting to y=0 with no ground
    // plane found; reproduced unchanged.
    const double y = scene.has_ground ? static_cast<double>(scene.ground_y) : 0.0;
    const std::array<uint8_t, 3> rgb{kGridR, kGridG, kGridB};
    for (double x = -kGridHalfExtent; x <= kGridHalfExtent + 1e-9; x += kGridStep) {
        out.lines.push_back(OverlayLine{.a = {x, y, -kGridHalfExtent}, .b = {x, y, kGridHalfExtent}, .rgb = rgb});
    }
    for (double z = -kGridHalfExtent; z <= kGridHalfExtent + 1e-9; z += kGridStep) {
        out.lines.push_back(OverlayLine{.a = {-kGridHalfExtent, y, z}, .b = {kGridHalfExtent, y, z}, .rgb = rgb});
    }
}

void append_world_bounds(OverlayGeometry& out, const RenderScene& scene) {
    const Aabb& box = scene.bounds;
    const Vec3 c[8] = {
        {static_cast<double>(box.min.x), static_cast<double>(box.min.y), static_cast<double>(box.min.z)},
        {static_cast<double>(box.max.x), static_cast<double>(box.min.y), static_cast<double>(box.min.z)},
        {static_cast<double>(box.max.x), static_cast<double>(box.max.y), static_cast<double>(box.min.z)},
        {static_cast<double>(box.min.x), static_cast<double>(box.max.y), static_cast<double>(box.min.z)},
        {static_cast<double>(box.min.x), static_cast<double>(box.min.y), static_cast<double>(box.max.z)},
        {static_cast<double>(box.max.x), static_cast<double>(box.min.y), static_cast<double>(box.max.z)},
        {static_cast<double>(box.max.x), static_cast<double>(box.max.y), static_cast<double>(box.max.z)},
        {static_cast<double>(box.min.x), static_cast<double>(box.max.y), static_cast<double>(box.max.z)},
    };
    static constexpr int kEdges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7},
    };
    for (const auto& e : kEdges) {
        out.lines.push_back(OverlayLine{.a = dvec(c[e[0]]), .b = dvec(c[e[1]]), .rgb = {kBoundsR, kBoundsG, kBoundsB}});
    }
}

constexpr double kSpawnMarkerRadius = 0.3;
constexpr double kSpawnMarkerYOffset = 0.02;  // lifted slightly off the grid plane

void append_spawn_markers(OverlayGeometry& out, const RenderScene& scene) {
    const std::array<uint8_t, 3> rgb{kSpawnR, kSpawnG, kSpawnB};
    for (size_t i = 0; i < scene.spawn_positions.size(); ++i) {
        const Vec3 base = vec3d(scene.spawn_positions[i]);
        const glm::quat& orient = scene.spawn_orientations[i];
        const double q[4] = {static_cast<double>(orient.w), static_cast<double>(orient.x),
                              static_cast<double>(orient.y), static_cast<double>(orient.z)};
        const Vec3 v0{kSpawnMarkerRadius, kSpawnMarkerYOffset, 0.0};
        const Vec3 v1{0.0, kSpawnMarkerYOffset, kSpawnMarkerRadius};
        const Vec3 v2{-kSpawnMarkerRadius, kSpawnMarkerYOffset, 0.0};
        const Vec3 v3{0.0, kSpawnMarkerYOffset, -kSpawnMarkerRadius};
        const auto place = [&](const Vec3& local) { return base + rotateByQuat(q, local); };
        out.triangles.push_back(
            OverlayTriangle{.a = dvec(place(v0)), .b = dvec(place(v1)), .c = dvec(place(v2)), .rgb = rgb});
        out.triangles.push_back(
            OverlayTriangle{.a = dvec(place(v0)), .b = dvec(place(v2)), .c = dvec(place(v3)), .rgb = rgb});
    }
}

// A body with no mesh is a small flat disc in its own horizontal plane (the body's local XZ plane) with a short tick at its nose (-Z): generic
// for any body, no airframe shape in it (L89, KAT D171: never a triangle icon). The tick's base lies inside the disc, so it shows only past the rim.
constexpr double kBodyDiscRadius = 0.15;
constexpr uint32_t kBodyDiscSegments = 24u;
constexpr double kBodyTickLength = 0.26;     // from the centre to the apex
constexpr double kBodyTickBase = 0.14;       // the base's distance from the centre, inside the rim
constexpr double kBodyTickHalfWidth = 0.02;

// scene.dynamics carries no separate BodyPose list of its own (RenderScene's
// own design, scene.hpp) -- each dynamic DrawItem's local_to_world already
// IS a body's pose (update_dynamics() builds it as rotation-then-translation
// from BodyPose, with no scale: bodies are rigid), so position/orientation
// are recovered from it directly rather than threading a second BodyPose
// span through render()'s own signature.
// F3: THE BODY MARKER IS A FALLBACK, NOT AN ANNOTATION. It is drawn only for
// a dynamic body that has NO MESH -- because for such a body nothing else
// marks the aircraft at all, which was exactly the state the user flew in:
// no shipped airframe declared a visual_ref, so every body resolved to
// kNoMesh, draw_mesh_item returned early, and the placeholder WAS the drone
// (then a ~0.4 m tetrahedron: "a triangle on a big circle", the circle being
// the spawn marker below). It is now a small flat disc with a heading tick
// (L89): the same fallback, no longer an icon.
//
// Drawn over a real airframe it is clutter and it dominates: 0.4 m of
// overlay across a 0.27 m aircraft, in an accent colour, biased toward the
// camera. So it now yields the moment a body has geometry of its own.
//
// A FALLBACK rather than a RenderOptions flag, deliberately: no new option
// means no consumer has to change and no realm has to coordinate; it
// degrades correctly, since the case where it still fires is precisely the
// case where nothing else would draw; and it retires itself as airframes
// gain meshes, without anyone having to remember to turn it off. A flag for
// "marker ON TOP of a mesh" can be added when someone can say why they want
// one -- adding it now would be speculative.
void append_body_markers(OverlayGeometry& out, const RenderScene& scene, uint32_t layer_mask) {
    const std::array<uint8_t, 3> rgb{kDroneR, kDroneG, kDroneB};
    for (const DrawItem& item : scene.dynamics) {
        if (item.mesh_index != kNoMesh) {
            continue;  // this body draws itself -- see this function's own comment.
        }
        if (!layer_drawn(item.layer, layer_mask)) continue;  // the prop layer: a masked body has no marker either
        const glm::vec3 position(item.local_to_world[3]);
        const glm::quat orientation = glm::quat_cast(glm::mat3(item.local_to_world));
        const Vec3 base = vec3d(position);
        const double q[4] = {static_cast<double>(orientation.w), static_cast<double>(orientation.x),
                              static_cast<double>(orientation.y), static_cast<double>(orientation.z)};
        const auto place = [&](const Vec3& local) { return base + rotateByQuat(q, local); };
        const auto tri = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
            out.triangles.push_back(
                OverlayTriangle{.a = dvec(place(a)), .b = dvec(place(b)), .c = dvec(place(c)), .rgb = rgb});
        };
        // The rim at 24 even steps, from the engine's own deterministic sine and cosine (no libm under engine/); the last point is the first.
        const Vec3 centre{0.0, 0.0, 0.0};
        const auto rim = [](uint32_t k) {
            const float a = 2.0f * 3.14159265358979323846f * static_cast<float>(k % kBodyDiscSegments) / static_cast<float>(kBodyDiscSegments);
            return Vec3{kBodyDiscRadius * static_cast<double>(spade::math::cos32(a)), 0.0, kBodyDiscRadius * static_cast<double>(spade::math::sin32(a))};
        };
        for (uint32_t k = 0; k < kBodyDiscSegments; ++k) tri(centre, rim(k), rim(k + 1u));
        tri(Vec3{-kBodyTickHalfWidth, 0.0, -kBodyTickBase}, Vec3{kBodyTickHalfWidth, 0.0, -kBodyTickBase}, Vec3{0.0, 0.0, -kBodyTickLength});
    }
}

// ---------------------------------------------------------------------------
// Background: vertical sky gradient + analytic ground (S7a Task R6, SR-17;
// gating below is SR-22). Runs FIRST, before any geometry (constraint 6's
// fixed operation order), filling literally every background pixel -- it is
// what MN-14's "every pixel written" now means, replacing the old flat clear
// entirely. Writes colour only, never depth (`depth` stays 0 = infinitely
// far everywhere it touches), so any real, depth-tested geometry drawn
// afterward -- including the OLDER, unrelated ground-grid overlay below --
// always wins the z-test over it, and it never reaches R7's scene.bounds-
// fitted shadow frustum.
//
// The sky gradient applies to EVERY draw mode; the analytic ground is
// DrawMode::shaded-only (ruling SR-22) -- see draw_sky_and_ground_background's
// own comment for why an unconditional ground is a mode-contract violation
// (a filled surface with no edges, drawn under DrawMode::wireframe) and a
// real SR-13 inversion risk (wireframe never culls, so a from-below view
// would show the tessellated grid's edges over nothing, or over a solid
// analytic fill an unconditional ground would incorrectly still withhold
// there anyway -- the mismatch is the bug, not any one frame of it).
// ---------------------------------------------------------------------------

// The per-pixel camera-space background ray through pixel center (px+0.5,
// py+0.5) is `Vec3{xNdc*aspect/f, yNdc/f, -1.0}` -- the exact inverse of
// projectCameraSpace's own perspective divide, evaluated at pc.z = -1 so
// the direction's scale is whatever falls out of that choice, and NEVER
// normalized: the analytic ground pass below only ever compares a t
// computed from this ray AGAINST ANOTHER t computed from the SAME ray
// (nearest hit among several standalone ground planes) or tests its SIGN
// (front/back) -- both scale-invariant, so normalizing here would only add
// a sqrt this pass does not need.
//
// `f`/`aspect` are precomputed by the caller (review IMPORTANT 3, fix round
// 1): both are per-VIEW constants (same for every one of a frame's pixels),
// so computing them per pixel -- one sin32+cos32+divide plus a divide --
// was pure, measured waste (2.5-4.4x slower at 1280x720; hoisting alone
// took a ground-bearing frame from 77.6ms to 31.3ms). The same species of
// defect R5b's own review caught in this file (allocation-per-triangle).
//
// S7a Task VQ-B (ruling SR-34/SR-37 -- the user's verdict, "standard
// resolution, just low detail and feature"; this task fixes resolution
// only, and this hoist recovers what Task VQ-A's elevation-based sky
// gradient cost by killing this pass's OLD "skip ray reconstruction for a
// ground-less world" gate -- see draw_sky_and_ground_background()'s own
// comment on that gate, unchanged below). WORLD-space background rays are
// no longer reconstructed per pixel via rotateByQuat(camQ, dirCam) (one
// quaternion rotation -- two cross products -- per pixel); instead this
// exploits that rotateByQuat(q, ·) is LINEAR in its second argument, so for
// FIXED camQ:
//   rotateByQuat(camQ, {xNdc*aspect/f, yNdc/f, -1.0})
//     == (xNdc*aspect/f) * rotateByQuat(camQ, {1,0,0})     [right_world]
//      + (yNdc/f)        * rotateByQuat(camQ, {0,1,0})     [up_world]
//      +                   rotateByQuat(camQ, {0,0,-1})    [forward_world]
// `xNdc` depends ONLY on the pixel's COLUMN, `yNdc` ONLY on its ROW, and the
// third term is IDENTICAL for every pixel in the frame (dirCam.z is always
// exactly -1.0) -- so `right_world`/`up_world`/`forward_world` are three
// rotations per FRAME (not width*height), the two scaled terms are one
// Vec3 per COLUMN and one per ROW (not one per pixel), and what remains at
// each actual pixel is a plain three-term Vec3 add. draw_sky_and_ground_
// background() below builds `col_ray`/`row_ray` from this struct and reads
// them in its own per-pixel loop.
//
// BYTE-EXACT, VERIFIED EMPIRICALLY, NOT ASSUMED FROM THE ALGEBRA ABOVE:
// linearity is a fact about REAL-number arithmetic; IEEE 754 rounding does
// not automatically inherit it, and this hoist is a genuine change in
// floating-point OPERATION ORDER (three separate rotateByQuat calls summed
// per pixel, instead of one rotateByQuat call on the fully-assembled
// per-pixel vector). Checked against all four RasterGolden frame hashes and
// all 30 AgreementMatrix cases (real orbit-camera quaternions, not merely
// axis-aligned ones) before being kept -- zero pixels moved on either; see
// task-VQ-B-report.md for the run. Had either moved by even one bit, this
// hoist would have been reverted, not tolerated: this task's own rule is
// "optimization, not a behaviour change."
struct BackgroundRayBasis {
    Vec3 right_world;    // rotateByQuat(camQ, {1,0,0})
    Vec3 up_world;       // rotateByQuat(camQ, {0,1,0})
    Vec3 forward_world;  // rotateByQuat(camQ, {0,0,-1}) -- dirCam.z is always exactly -1.0
};

[[nodiscard]] BackgroundRayBasis background_ray_basis(const double camQ[4]) {
    return BackgroundRayBasis{
        rotateByQuat(camQ, Vec3{1.0, 0.0, 0.0}),
        rotateByQuat(camQ, Vec3{0.0, 1.0, 0.0}),
        rotateByQuat(camQ, Vec3{0.0, 0.0, -1.0}),
    };
}

// The camera's ray through each pixel centre, as the background pass and the
// sensor modes' ground cast it: a per-column plus a per-row vector plus the
// per-frame forward term. Its z in camera space is -1, so a hit's t along it
// is the hit's view depth.
struct PixelRays {
    Vec3 cam;
    Vec3 forward;
    std::vector<Vec3> col, row;
    Vec3 step_x, step_y;  // what a ray changes by one pixel right and one pixel down (the analytic grid's footprint)
    [[nodiscard]] Vec3 dir(uint32_t x, uint32_t y) const { return (col[x] + row[y]) + forward; }
};

[[nodiscard]] PixelRays pixel_rays(const ViewContext& vc, uint32_t width, uint32_t height) {
    PixelRays rays;
    rays.cam = Vec3{vc.camPos[0], vc.camPos[1], vc.camPos[2]};
    double camQ[4];
    // Undoes ViewContext's own stored conjugate (world-to-camera rotation)
    // to recover the camera-to-world rotation a background ray needs --
    // quatConjugate is its own inverse, so this is exact, not an
    // approximation.
    quatConjugate(vc.camOrientationConj, camQ);
    const double f = 1.0 / tan32(vc.fovY * 0.5);
    const double aspect = static_cast<double>(vc.width) / static_cast<double>(vc.height);

    // S7a Task VQ-B: the three per-frame rotated basis vectors, and the
    // per-column/per-row vectors built from them -- see
    // background_ray_basis()'s own comment above for the linearity
    // argument this hoist relies on and its byte-exactness verification.
    const BackgroundRayBasis basis = background_ray_basis(camQ);
    rays.forward = basis.forward_world;
    rays.step_x = basis.right_world * (2.0 * aspect / f / static_cast<double>(vc.width));
    rays.step_y = basis.up_world * (-2.0 / f / static_cast<double>(vc.height));
    rays.col.resize(width);
    for (uint32_t x = 0; x < width; ++x) {
        const double x_ndc = 2.0 * (static_cast<double>(x) + 0.5) / static_cast<double>(vc.width) - 1.0;
        rays.col[x] = basis.right_world * (x_ndc * aspect / f);
    }
    rays.row.resize(height);
    for (uint32_t y = 0; y < height; ++y) {
        const double y_ndc = 1.0 - 2.0 * (static_cast<double>(y) + 0.5) / static_cast<double>(vc.height);
        rays.row[y] = basis.up_world * (y_ndc / f);
    }
    return rays;
}

// Which ground planes the camera is in front of. SR-13 parity, precomputed
// ONCE PER PLANE (a per-frame fact about the camera and that plane, not a
// per-pixel one): "shade only when the ray meets the plane's FRONT side"
// means the camera itself must be strictly on the side the normal points to
// -- dot(camPos, normal) > offset -- exactly the outward-normal convention
// SR-13's mesh back-face cull already uses (world/sdf.hpp's own "dot(p,n) <=
// offset is solid"). A plane the camera is at or below never contributes a
// hit, the same way the tessellated ground disappears when viewed from below.
//
// uint8_t, not vector<bool> (review MINOR 9): this file already removed one
// hidden-cost STL specialization (R5b's own per-triangle heap allocation
// finding); vector<bool>'s bit-packed proxy-reference specialization is the
// same species of surprise, avoided here even though this vector is at most
// `scene.ground_planes.size()` long.
[[nodiscard]] std::vector<uint8_t> ground_fronts(const RenderScene& scene, const Vec3& camPos) {
    std::vector<uint8_t> front(scene.ground_planes.size(), 0);
    for (size_t i = 0; i < scene.ground_planes.size(); ++i) {
        const GroundPlane& gp = scene.ground_planes[i];
        const double n_dot_cam = static_cast<double>(gp.normal.x) * camPos.x +
                                  static_cast<double>(gp.normal.y) * camPos.y +
                                  static_cast<double>(gp.normal.z) * camPos.z;
        front[i] = (n_dot_cam > static_cast<double>(gp.offset)) ? 1u : 0u;
    }
    return front;
}

// The nearest ground plane `dirWorld` meets from the front, its index, and t
// along `dirWorld` in `best_t`; -1 when it meets none.
[[nodiscard]] int64_t nearest_ground(const RenderScene& scene, const std::vector<uint8_t>& front, const Vec3& camPos,
                                     const Vec3& dirWorld, double& best_t) {
    int64_t best_plane = -1;
    for (size_t i = 0; i < scene.ground_planes.size(); ++i) {
        if (!front[i]) {
            continue;  // camera at or below this plane -- SR-13 parity, never a hit.
        }
        const GroundPlane& gp = scene.ground_planes[i];
        const double nx = static_cast<double>(gp.normal.x), ny = static_cast<double>(gp.normal.y),
                     nz = static_cast<double>(gp.normal.z);
        const double denom = nx * dirWorld.x + ny * dirWorld.y + nz * dirWorld.z;
        if (denom >= 0.0) {
            continue;  // ray moving away from (or parallel to) the plane's front -- no hit.
        }
        const double n_dot_cam = nx * camPos.x + ny * camPos.y + nz * camPos.z;
        const double t = (static_cast<double>(gp.offset) - n_dot_cam) / denom;
        // front[i] (n_dot_cam > offset) and denom < 0 together guarantee
        // t > 0 algebraically -- a negative-over-negative division -- so this
        // is a defensive restatement, not a live branch for any front-facing
        // plane.
        if (t > 0.0 && (best_plane < 0 || t < best_t)) {
            best_t = t;
            best_plane = static_cast<int64_t>(i);
        }
    }
    return best_plane;
}

// `draw_analytic_ground` gates the INFINITE analytic ground to
// DrawMode::shaded only (ruling SR-22, review IMPORTANT 4) -- the sky
// gradient still fills every draw mode's background. An analytic ground is
// a shaded-SURFACE device (a filled region with no edges), so it has no
// wireframe equivalent by construction; leaving it on unconditionally made
// DrawMode::wireframe show a solid, LIT ground fill behind its own
// unlit, edges-only geometry (a mode contract violation on its own), and
// -- worse -- from below the tessellated grid's wireframe edges still draw
// (SR-13: wireframe never culls) while the analytic ground correctly does
// not (front-facing-only), an inverted-seam shape exactly like the one
// SR-17 exists to prevent in shaded mode. Task R8's raymarch path needs no
// such device at all: a `plane` SDF primitive is already infinite, so
// sphere-tracing it directly gives an infinite ground for free, confirming
// this is a raster-only expedient, not a real scene feature R9 should ever
// see duplicated.
// `shadow` (S7a Task R7, ruling SR-24): when the ray hits a ground plane,
// the EXACT world-space hit point (`camPos + dirWorld * best_t`, already
// computed below with no interpolation at all -- a ray/plane intersection,
// not a barycentric lerp) is sampled directly. This is the SAME
// sample_shadow() the mesh path calls (draw_mesh_triangle_shaded via
// rasterizeTriangleGouraud) with a PERSPECTIVE-CORRECT world position of its
// own -- since this pass's hit point has no interpolation error to begin
// with, the two paths agree on a shadow boundary that crosses from a
// tessellated mesh onto the analytic ground exactly the way SR-17's own
// bit-identity seam (rasterizeTriangleGouraud's own comment) already
// requires them to agree on colour.
// `grid` is nullptr when no analytic grid is to be drawn, and `horizon_strength`
// is 0 when SR-17a is not in force. Both are DISTILLED AT THE CALL SITE rather
// than passed as a whole RenderOptions, following this file's own rule that a
// drawing function takes exactly what it draws (see the overlay gating in
// render()'s body, and its comment on why the policy stays visible in one
// place).
void draw_sky_and_ground_background(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene,
                                     bool draw_analytic_ground, const ShadowSet* shadow,
                                     const GroundGridParams* grid, float horizon_strength,
                                     float horizon_onset) {
    // Whether the analytic ground pass has anything at all to do -- still
    // gates the per-plane `front[]` precompute and the per-pixel ray/plane
    // loop below, exactly as before.
    const bool ground_possible = draw_analytic_ground && !scene.ground_planes.empty() && !scene.materials.empty();

    // Per-frame camera constants (review IMPORTANT 3's own discipline: never
    // per pixel). UNCONDITIONALLY computed now, not merely when a ground
    // plane exists (Task VQ-A, ruling SR-23): the elevation-based sky
    // gradient below needs the real per-pixel WORLD-SPACE ray direction to
    // know how far above or below the TRUE horizon that pixel looks, so
    // there is no longer a "nothing to do" case that lets a frame skip ray
    // reconstruction the way a groundless world used to. This gives up this
    // function's own previously-measured "skip it entirely for a groundless
    // world" saving (70.8ms -> 15.9ms at 1280x720) -- that saving assumed
    // the OLD row-only sky gradient, for which a screen row was the whole
    // input; a row alone is no longer enough to colour a pixel correctly
    // under camera pitch, only a real ray is. S7a Task VQ-B recovers PART of
    // this cost a different way, below: not by skipping ray reconstruction,
    // but by no longer doing it PER PIXEL (see background_ray_basis()'s own
    // comment above for the measured recovery and its byte-exactness proof).
    const PixelRays rays = pixel_rays(vc, fb.width, fb.height);
    const Vec3& camPos = rays.cam;
    std::vector<uint8_t> front;
    if (ground_possible) {
        front = ground_fronts(scene, camPos);
    }

    for (uint32_t y = 0; y < fb.height; ++y) {
        for (uint32_t x = 0; x < fb.width; ++x) {
            // The real per-pixel world-space background ray -- built for
            // EVERY pixel now (see the per-frame-constants comment above),
            // not merely when a ground plane exists, since the sky gradient
            // below needs it too. S7a Task VQ-B: a per-column vector plus a
            // per-row vector plus the per-frame forward term, added once
            // here -- replaces what used to be a fresh rotateByQuat(camQ,
            // dirCam) call at every pixel. See background_ray_basis()'s own
            // comment for why this is bit-exact, not merely fast.
            const Vec3 dirWorld = rays.dir(x, y);

            // Elevation-based sky gradient (ruling SR-23, Task VQ-A;
            // sky_gradient_color() lives in render/scene.hpp, shared
            // verbatim with render/raymarch.cpp's own sky-miss pixels on
            // the SAME per-pixel ray-direction convention, so the two
            // paths' sky agrees bit-for-bit rather than by two
            // independently-equal expressions). Replaces the old plain
            // fraction-of-SCREEN-ROW gradient, which anchored the horizon
            // COLOUR to the bottom screen row and so drifted from the
            // ray-cast horizon LINE the ground hit-test below actually
            // draws whenever the camera pitched. "Hard horizon, no fog"
            // (SR-17) is still enforced by the GROUND hit-test below, never
            // by this gradient.
            glm::vec3 color = sky_gradient_color(scene.lighting, vec3f(dirWorld));

            if (ground_possible) {
                double best_t = 0.0;
                const int64_t best_plane = nearest_ground(scene, front, camPos, dirWorld, best_t);
                if (best_plane >= 0) {
                    const GroundPlane& gp = scene.ground_planes[static_cast<size_t>(best_plane)];
                    const uint32_t material_index = gp.material < scene.materials.size() ? gp.material : 0u;
                    // O168 on the ground (realistic-materials slice A): a lambert ground whose material carries a pattern is lit as a WHITE material and takes its albedo from the pattern at the
                    // hit, after the shadow, exactly as a mesh does, with the same footprint (surface_pattern.hpp's pattern_footprint).
                    const Material& ground_material = scene.materials[material_index];
                    const bool patterned_ground = ground_material.shading == 0u && ground_material.pattern.has_value() && ground_material.pattern->kind != PatternKind::none;
                    Material white_ground;
                    if (patterned_ground) {
                        white_ground = ground_material;
                        white_ground.base_color = glm::vec4(1.0f, 1.0f, 1.0f, ground_material.base_color.a);
                    }
                    const ShadedColor sc = shade_vertex_color(patterned_ground ? white_ground : ground_material, scene.lighting, gp.normal);
                    color = sc.combined;
                    const Vec3 hit = camPos + dirWorld * best_t;
                    if (shadow != nullptr) {
                        // SR-25: ambient survives; only the sun term is
                        // attenuated -- see apply_shadow()'s own comment.
                        const float lit = shadow->sample(vec3f(hit), gp.normal);
                        color = apply_shadow(sc, lit);
                    }
                    if (ground_material.shading == 0u && ground_material.pbr.has_value()) {
                        // Slice B on the ground: the same shade_pixel_pbr as a mesh pixel, at this pixel's own hit and eye ray. The albedo is the pattern's at the hit (same footprint) or the material's colour; a shadow
                        // removes the sun's two terms only. This replaces the Lambert colour above, which was a white or the material's own; the grid and the haze below act on it as on any ground colour.
                        glm::vec3 base = glm::vec3(ground_material.base_color);
                        if (patterned_ground) {
                            base = pattern_albedo(*ground_material.pattern, vec3f(hit),
                                                  pattern_footprint(static_cast<float>(best_t), vec3f(dirWorld), vec3f(rays.step_x), vec3f(rays.step_y), gp.normal));
                        }
                        const glm::vec3 ray = vec3f(dirWorld);
                        const glm::vec3 to_eye = -ray / std::sqrt(glm::dot(ray, ray));
                        const PbrShaded shaded = shade_pixel_pbr(base, *ground_material.pbr, scene.lighting, gp.normal, to_eye);
                        const float lit = shadow != nullptr ? shadow->sample(vec3f(hit), gp.normal) : 1.0f;
                        color = shaded.combined() - shaded.sun() * (1.0f - lit);
                    } else if (patterned_ground) {
                        // t is the planar depth: dirWorld's component along the view axis is exactly 1 (forward + col + row, with col and row perpendicular to forward)
                        color *= pattern_albedo(*ground_material.pattern, vec3f(hit),
                                                pattern_footprint(static_cast<float>(best_t), vec3f(dirWorld), vec3f(rays.step_x), vec3f(rays.step_y), gp.normal));
                    }

                    // The infinite analytic grid and SR-17a's atmospheric
                    // term, in that order: the grid is part of the GROUND, so
                    // the horizon blend must act on the gridded colour rather
                    // than on the bare one -- otherwise the lines stay crisp
                    // through a haze that dims everything around them, which
                    // is the artifact that makes a faked horizon look faked.
                    //
                    // BOTH are the SHARED scene.hpp functions, called on the
                    // ray THIS pass already reconstructed. raymarch.cpp calls
                    // the same two on its own ray. That is what keeps the
                    // bit-identity seam (SR-17 clause 4) intact: one function,
                    // one ray, never two expressions that agree by luck.
                    const glm::vec3 hitf = vec3f(hit);
                    const float view_distance =
                        std::sqrt(static_cast<float>(glm::dot(vec3f(dirWorld), vec3f(dirWorld)))) *
                        static_cast<float>(best_t);

                    if (grid != nullptr) {
                        const float cov = ground_grid_coverage(hitf, gp.normal, vec3f(dirWorld), vec3f(rays.step_x), vec3f(rays.step_y),
                                                               static_cast<float>(best_t), view_distance, *grid);
                        // base + (line - base) * cov -- EXACT when cov is 0.
                        color = color + (grid->color - color) * cov;
                    }
                    if (horizon_strength > 0.0f) {
                        const glm::vec3 sky = sky_gradient_color(scene.lighting, vec3f(dirWorld));
                        color = horizon_blend(color, sky, view_distance, horizon_onset, horizon_strength);
                    }
                }
            }

            uint8_t* px = &fb.pixels[(static_cast<size_t>(y) * fb.width + x) * 4];
            px[0] = to_byte(color.b);
            px[1] = to_byte(color.g);
            px[2] = to_byte(color.r);
            px[3] = kBgrxOpaqueByte;
        }
    }
}

// Field layers (render/field_layer.hpp): each cell is two flat triangles in
// its bin's palette colour. A layer is data, so no lighting, shadow or
// atmospheric term touches it (SR-17a), and draw_world_triangle() culls
// nothing, so both sides draw. Corners come from the shared lattice, so
// neighbouring cells meet without cracks.
// A sensor mode's analytic ground (the lead, 2026-10-20: it is the world's
// surface, so the floor doesn't end at the ground mesh's edge): each pixel's
// nearest front-facing plane, the background pass's own ray and test, at its
// view depth and with its normal. Drawn first, it takes depth like any
// surface, so a nearer mesh or march wins over it.
void draw_sensor_ground(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene,
                        const RenderOptions& options) {
    if (scene.ground_planes.empty()) {
        return;
    }
    const PixelRays rays = pixel_rays(vc, fb.width, fb.height);
    const std::vector<uint8_t> front = ground_fronts(scene, rays.cam);
    for (uint32_t y = 0; y < fb.height; ++y) {
        for (uint32_t x = 0; x < fb.width; ++x) {
            double best_t = 0.0;
            const int64_t best = nearest_ground(scene, front, rays.cam, rays.dir(x, y), best_t);
            if (best < 0) {
                continue;
            }
            const GroundPlane& plane = scene.ground_planes[static_cast<size_t>(best)];
            fb.normal_now = plane.normal;
            Rgb8 flat{0, 0, 0};
            if (options.mode == DrawMode::segmentation) {
                flat = plane.label < scene.labels.size() ? segment_colour(scene.labels[plane.label]) : kUnlabelledColour;
            }
            setPixelIfCloser(fb, static_cast<int>(x), static_cast<int>(y), 1.0 / best_t, flat[0], flat[1], flat[2]);
        }
    }
}

// A sensor frame's colours, every pixel, from the depth and normal it kept:
// depth's view z through options.depth's map, clamped to its range; a normal n
// as (n + 1) / 2; black where no surface is (no unit normal's colour is black,
// and the depth colours are the map's).
void colour_sensor_frame(FrameBuffers& fb, const RenderOptions& options) {
    const DepthRange& range = options.depth;
    const float span = range.far_m - range.near_m;
    for (size_t idx = 0; idx < fb.depth.size(); ++idx) {
        if (options.mode == DrawMode::segmentation && fb.depth[idx] > 0.0) {
            continue;  // its surface's flat colour, written when it won the pixel
        }
        glm::vec3 colour(0.0f);
        if (fb.depth[idx] > 0.0) {
            if (options.mode == DrawMode::depth) {
                const float z = static_cast<float>(1.0 / fb.depth[idx]);
                colour = colour_map_at(range.colours, std::clamp((z - range.near_m) / span, 0.0f, 1.0f));
            } else if (fb.normals != nullptr) {
                const glm::vec3 n = (*fb.normals)[idx];
                const float len = glm::length(n);
                colour = len > 0.0f ? 0.5f * (n / len + 1.0f) : glm::vec3(0.0f);
            }
        }
        uint8_t* px = &fb.pixels[idx * 4];
        px[0] = to_byte(colour.b);
        px[1] = to_byte(colour.g);
        px[2] = to_byte(colour.r);
        px[3] = kBgrxOpaqueByte;
    }
}

void draw_field_layers(FrameBuffers& fb, const ViewContext& vc, const RenderScene& scene) {
    for (const FieldLayer& layer : scene.field_layers) {
        const float top = resolved_range_max(layer);
        for (uint32_t j = 0; j < layer.cells_v; ++j) {
            for (uint32_t i = 0; i < layer.cells_u; ++i) {
                const float value = layer.values[static_cast<size_t>(j) * layer.cells_u + i];
                const glm::vec3 c = field_cell_colour(layer.colour_map, value, top);
                const uint8_t r = to_byte(c.r), g = to_byte(c.g), b = to_byte(c.b);
                const Vec3 p00 = vec3d(field_cell_corner(layer, i, j));
                const Vec3 p10 = vec3d(field_cell_corner(layer, i + 1u, j));
                const Vec3 p11 = vec3d(field_cell_corner(layer, i + 1u, j + 1u));
                const Vec3 p01 = vec3d(field_cell_corner(layer, i, j + 1u));
                draw_world_triangle(fb, vc, p00, p10, p11, r, g, b);
                draw_world_triangle(fb, vc, p00, p11, p01, r, g, b);
            }
        }
    }
}

}  // namespace

OverlayGeometry overlay_geometry(const RenderScene& scene, const RenderOptions& options) {
    OverlayGeometry out;
    if (!options.overlays) {
        return out;
    }
    if ((options.layer_mask & 1u) != 0u) append_ground_grid(out, scene);  // H1: layer 0 is the ground grid
    append_world_bounds(out, scene);
    // F3: authoring-only -- see RenderOptions::spawn_markers. Gated HERE
    // rather than inside append_spawn_markers so the builder keeps taking
    // exactly what it builds, and the policy stays visible in the one place
    // that reads the whole overlay order.
    if (options.spawn_markers) {
        append_spawn_markers(out, scene);
    }
    append_body_markers(out, scene, options.layer_mask);
    return out;
}

namespace {

// Which statics a CSG subtree marches, so their meshes are not drawn as well.
[[nodiscard]] std::vector<bool> csg_marched_items(const RenderScene& scene) {
    std::vector<bool> marched(scene.statics.size(), false);
    for (const CsgSubtree& sub : scene.csg_subtrees) {
        if (sub.draw_item < marched.size()) {
            marched[sub.draw_item] = true;
        }
    }
    return marched;
}

}  // namespace

Result<void> sensor_mode_refusal(const RenderScene& scene, const RenderOptions& options) {
    const std::string mode(sensor_mode_name(options.mode));
    if (!scene.flow_layers.empty() || !scene.field_layers.empty() || !scene.flow_polylines.empty() ||
        !scene.flow_points.positions.empty() || scene.flow_surface_colouring.has_value() || !scene.sprites.empty() || !scene.hud.empty()) {
        return std::unexpected(Error{Code::invalid_argument, mode + " draws the geometry as data, so it takes no flow "
                                                                   "or field layers, lines, points, sprites, hud elements or surface colouring"});
    }
    if (options.mode == DrawMode::depth) {
        return validate_depth_range(options.depth);
    }
    if (options.mode == DrawMode::segmentation) {
        return validate_labels(scene);
    }
    return {};
}

namespace {

// One element's shapes at a frame-px anchor, rasterised into a tile appended to `out` (nothing when they are wholly outside the frame).
void append_sprite_tile(SpriteTiles& out, double x, double y, const std::vector<SpriteShape>& shapes, const RenderOptions& options, uint32_t width, uint32_t height,
                        const SpriteRect* clip = nullptr) {
    SpriteRect box;
    if (!sprite_pixel_box(shapes, x, y, options.ui_scale, width, height, box, clip)) return;
    SpriteTile tile;
    tile.x = box.x0;
    tile.y = box.y0;
    tile.w = static_cast<uint32_t>(box.x1 - box.x0);
    tile.h = static_cast<uint32_t>(box.y1 - box.y0);
    tile.offset = static_cast<uint32_t>(out.pixels.size() / 4u);
    const size_t bytes = static_cast<size_t>(tile.w) * tile.h * 4u;
    out.pixels.resize(out.pixels.size() + bytes, 0u);
    const std::span<uint8_t> dst(out.pixels.data() + static_cast<size_t>(tile.offset) * 4u, bytes);
    // the clip in the tile's own px (the tile is cut to it already; it matters where a shape's box is wider than what the clip leaves)
    SpriteRect local;
    if (clip != nullptr) local = SpriteRect{clip->x0 - tile.x, clip->y0 - tile.y, clip->x1 - tile.x, clip->y1 - tile.y};
    draw_sprite_shapes(dst, tile.w, tile.h, x - static_cast<double>(tile.x), y - static_cast<double>(tile.y), options.ui_scale, shapes, SpriteTarget::overlay_rgba,
                       clip != nullptr ? &local : nullptr);
    out.tiles.push_back(tile);
}

}  // namespace

size_t rasterize_sprite_tiles(const RenderScene& scene, const Camera& camera, const RenderOptions& options, uint32_t width, uint32_t height,
                              SpriteTiles& out) {
    out.tiles.clear();
    out.pixels.clear();
    if (scene.sprites.empty() || width == 0u || height == 0u) return 0u;
    const ViewContext vc = build_view_context(camera, width, height);
    for_each_projected_sprite(vc, scene, options.slot, options.layer_mask, [&](double x, double y, const std::vector<SpriteShape>& shapes) {
        append_sprite_tile(out, x, y, shapes, options, width, height);
    });
    return out.tiles.size();
}

size_t rasterize_hud_tiles(const RenderScene& scene, const RenderOptions& options, uint32_t width, uint32_t height, SpriteTiles& out) {
    out.tiles.clear();
    out.pixels.clear();
    if (scene.hud.empty() || width == 0u || height == 0u) return 0u;
    for (const HudElement& e : scene.hud) {
        if (!hud_element_drawn(e, options)) continue;
        const glm::dvec2 at = hud_anchor_point(e.anchor, e.offset, width, height, options.ui_scale);
        if (e.clip) {
            const SpriteRect clip = hud_clip_rect(*e.clip, at, options.ui_scale);
            append_sprite_tile(out, at.x, at.y, e.shapes, options, width, height, &clip);
        } else {
            append_sprite_tile(out, at.x, at.y, e.shapes, options, width, height);
        }
    }
    return out.tiles.size();
}

Result<void> render(const RenderScene& scene, const Camera& camera, const RenderOptions& options,
                     RenderTarget& target, std::vector<float>* shadow_scratch, FlowFrameReport* flow_report) {
    if (Result<void> valid = validate_target(target); !valid) {
        return valid;
    }
    if (Result<void> valid = validate_line_options(options); !valid) {
        return valid;
    }
    // A sensor mode draws the geometry as data (N13), so it takes no flow or
    // field content to draw over it, and depth needs a range it can colour.
    // Refused by name, before any pixel is written (L6).
    if (is_sensor_mode(options.mode)) {
        if (Result<void> valid = sensor_mode_refusal(scene, options); !valid) {
            return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
        }
    }
    // A malformed field layer is refused before any pixel is written (L6).
    for (const FieldLayer& layer : scene.field_layers) {
        if (Result<void> valid = validate_field_layer(layer); !valid) {
            return valid;
        }
    }
    // So is a malformed flow layer (render/flow_render.hpp).
    for (size_t i = 0; i < scene.flow_layers.size(); ++i) {
        if (Result<void> valid = validate_flow_layer(scene.flow_layers[i]); !valid) {
            return std::unexpected(
                Error{valid.error().code, "render: flow layer " + std::to_string(i) + ": " + valid.error().context});
        }
    }
    if (Result<void> valid = validate_flow_line_budget(scene.flow_polylines); !valid) {
        return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
    }
    if (Result<void> valid = validate_flow_polyline_layers(scene.flow_polylines); !valid) {
        return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
    }
    for (size_t i = 0; i < scene.flow_polylines.size(); ++i) {
        if (Result<void> valid = validate_flow_polyline(scene.flow_polylines[i]); !valid) {
            return std::unexpected(
                Error{valid.error().code, "render: flow polyline " + std::to_string(i) + ": " + valid.error().context});
        }
    }
    if (Result<void> valid = validate_flow_points(scene.flow_points); !valid) {
        return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
    }
    if (Result<void> valid = validate_flow_line_style(scene.flow_line_style); !valid) {
        return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
    }
    for (size_t i = 0; i < scene.flow_polylines.size(); ++i) {
        if (Result<void> valid = validate_flow_line_draw(scene.flow_polylines[i], scene.flow_line_style, options.ui_scale); !valid) {
            return std::unexpected(
                Error{valid.error().code, "render: flow polyline " + std::to_string(i) + ": " + valid.error().context});
        }
    }
    if (Result<void> valid = validate_sprite_budget(scene.sprites); !valid) {
        return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
    }
    if (Result<void> valid = validate_hud(scene.hud); !valid) {
        return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
    }
    if (const std::string why = flow_lines_gl_only_reason(scene.flow_polylines, scene.flow_line_style); !why.empty()) {
        return std::unexpected(Error{Code::invalid_argument, "render: " + why});
    }
    if (scene.planar_texture) {
        if (Result<void> valid = validate_planar_texture(*scene.planar_texture); !valid) {
            return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
        }
    }
    for (size_t i = 0; i < scene.materials.size(); ++i) {
        if (scene.materials[i].pattern) {
            if (Result<void> valid = validate_surface_pattern(*scene.materials[i].pattern); !valid) {
                return std::unexpected(Error{valid.error().code, "render: materials[" + std::to_string(i) + "].pattern: " + valid.error().context});
            }
        }
        if (scene.materials[i].pbr) {
            if (Result<void> valid = validate_pbr(*scene.materials[i].pbr); !valid) {
                return std::unexpected(Error{valid.error().code, "render: materials[" + std::to_string(i) + "]." + valid.error().context});
            }
        }
    }
    // The prop layer: a bad layer is refused by name before any pixel, whatever the mask (a hidden item with layer 0 is refused too).
    for (const std::vector<DrawItem>* items : {&scene.statics, &scene.dynamics}) {
        for (size_t i = 0; i < items->size(); ++i) {
            if (const std::string why = layer_refusal((*items)[i].layer); !why.empty()) {
                return std::unexpected(Error{Code::invalid_argument, std::string("render: ") + (items == &scene.statics ? "statics[" : "dynamics[") + std::to_string(i) + "].layer: " + why});
            }
        }
    }
    for (const std::vector<DrawItem>* items : {&scene.statics, &scene.dynamics}) {
        for (size_t i = 0; i < items->size(); ++i) {
            if ((*items)[i].planar_textured && !scene.planar_texture) {
                return std::unexpected(Error{Code::invalid_argument, std::string("render: ") + (items == &scene.statics ? "statics[" : "dynamics[") + std::to_string(i) +
                                                                         "] asks for the planar texture, which the scene does not have"});
            }
        }
    }
    if (scene.flow_surface_colouring) {
        if (Result<void> valid = validate_flow_surface_colouring(*scene.flow_surface_colouring); !valid) {
            return std::unexpected(Error{valid.error().code, "render: " + valid.error().context});
        }
        for (const std::vector<DrawItem>* items : {&scene.statics, &scene.dynamics}) {
            for (size_t i = 0; i < items->size(); ++i) {
                const float gain = (*items)[i].flow_gain;
                if (!std::isfinite(gain) || !(gain > 0.0f)) {
                    return std::unexpected(Error{Code::invalid_argument, std::string("render: ") + (items == &scene.statics ? "statics[" : "dynamics[") + std::to_string(i) +
                                                                             "]'s flow_gain must be finite and above 0"});
                }
            }
        }
    }
    if (flow_report != nullptr) {
        flow_report->layers.clear();  // the ray-march mode draws no flow layers, and reports none
        flow_report->surface_pixels_no_data = 0;
    }
    // So is a CSG subtree with no program, or one naming a draw item past the
    // statics: either would vanish from the frame in silence.
    for (size_t i = 0; i < scene.csg_subtrees.size(); ++i) {
        const CsgSubtree& sub = scene.csg_subtrees[i];
        if (sub.program.empty()) {
            return std::unexpected(
                Error{Code::invalid_argument, "render: CSG subtree " + std::to_string(i) + " has no program"});
        }
        if (sub.draw_item >= scene.statics.size()) {
            return std::unexpected(Error{Code::invalid_argument,
                                         "render: CSG subtree " + std::to_string(i) + " names draw item " +
                                             std::to_string(sub.draw_item) + ", past the " +
                                             std::to_string(scene.statics.size()) + " statics"});
        }
        if (scene.statics[sub.draw_item].see_through) {
            return std::unexpected(Error{Code::invalid_argument,
                                         "render: CSG subtree " + std::to_string(i) + " marches draw item " +
                                             std::to_string(sub.draw_item) +
                                             ", which is see-through (DrawItem::see_through): a marched surface "
                                             "cannot blend"});
        }
    }
    // S7a Task R8: raymarch is an exact SDF sphere-tracer, not a rasterizer
    // -- it shares this file's target-validation entry point (above) but
    // none of the ported camera/projection/clip pipeline below, so it is
    // implemented in its own TU (render/raymarch.cpp) and simply forwarded
    // to here, target already validated.
    if (options.mode == DrawMode::raymarch) {
        // SR-17a's two values are forwarded EXPLICITLY rather than by handing
        // over the whole RenderOptions. raymarch.hpp documents that it takes no
        // RenderOptions so that `overlays`/`shadows` are known silent no-ops
        // there; passing the struct would quietly make those two look supported.
        // The term is different in kind from those: it is not something raymarch
        // cannot do, it is something raymarch MUST do, or RS4's agreement band
        // widens systematically on every world with geometry at range.
        return render_raymarch(scene, camera, target, options.horizon_blend_strength,
                                options.horizon_blend_onset);
    }

    const uint32_t width = target.width;
    const uint32_t height = target.height;
    const size_t pixel_count = static_cast<size_t>(width) * static_cast<size_t>(height);

    std::vector<double> depth(pixel_count, 0.0);  // 0 = infinitely far (ported convention)
    FrameBuffers fb{target.pixels, depth, width, height};
    // RND-8: per-pixel surfaces, only when a colouring reads them.
    std::vector<SurfaceInfo> surfaces;
    if (scene.flow_surface_colouring &&
        (scene.flow_surface_colouring->walls_only || scene.flow_surface_colouring->offset_cells > 0.0f)) {
        surfaces.assign(static_cast<size_t>(width) * height, SurfaceInfo{});
        fb.surfaces = &surfaces;
    }
    const ViewContext vc = build_view_context(camera, width, height);

    // The sensor modes (N13): the ground, the meshes and the CSG marches,
    // each keeping its depth and normal; no light, shadow, sky or overlay;
    // then the frame's colours from what each pixel kept.
    if (is_sensor_mode(options.mode)) {
        std::vector<glm::vec3> normals;
        if (options.mode == DrawMode::normals) {
            normals.assign(pixel_count, glm::vec3(0.0f));
            fb.normals = &normals;
        }
        draw_sensor_ground(fb, vc, scene, options);
        const std::vector<bool> marched = csg_marched_items(scene);
        for (size_t i = 0; i < scene.statics.size(); ++i) {
            if (!marched[i] && !scene.statics[i].see_through) {
                draw_mesh_item(fb, vc, scene, scene.statics[i], options, nullptr);
            }
        }
        for (const DrawItem& item : scene.dynamics) {
            if (!item.see_through) draw_mesh_item(fb, vc, scene, item, options, nullptr);
        }
        draw_csg_subtrees(fb, vc, scene, camera, options, nullptr);
        colour_sensor_frame(fb, options);
        return {};
    }

    // S7a Task R7 (Step 3): the STATIC half of the shadow map is built once,
    // at scene-build time, and cached on `scene` -- render() never rebuilds
    // it. Only `scene.dynamics` is re-rasterised, once per render() call,
    // into a COPY of that cached map -- never `scene.statics` a second time.
    // Gated on DrawMode::shaded (like the analytic ground below, ruling
    // SR-22's own precedent): wireframe never shades (draw_mesh_item's
    // wireframe branch calls draw_world_segment, which never samples a
    // shadow map at all), so building a per-frame copy for it would be pure
    // waste. `shadow` stays null -- and every existing caller's output stays
    // byte-identical to before this task -- whenever shadows are off, there
    // is no cached static map (every hand-built RenderScene fixture in this
    // program's own test corpus, until one opts in), or the mode is not
    // shaded.
    //
    // I3 (review IMPORTANT, fix round 1, measured at 1443 microseconds/frame
    // for the unconditional-copy version at size=1024): the copy-plus-
    // re-rasterise below is only NEEDED when there is something to fold in.
    // `scene.dynamics.empty()` -- a loaded, disarmed editor session, the
    // common case the review named -- reads the cached map DIRECTLY, no
    // copy, no redundant re-rasterisation of `scene.statics` (which would
    // be a pure no-op on the depth VALUES anyway, since the same triangles
    // would recompute the same occluders, but is still wasted CPU to
    // recompute at all). Only the non-empty-dynamics path below allocates
    // (or, given `shadow_scratch`, reuses) a per-frame working copy.
    std::optional<ShadowMap> frame_shadow;  // the folded copy: the static map with the dynamics added
    std::optional<ShadowMap> frame_focus;   // the dynamic casters' own map (rendering/soft-shadows)
    std::optional<ShadowMap> masked_static; // the static map rebuilt without the casters a layer mask hides (the prop layer), when there are any
    ShadowSet shadow_set;
    const ShadowSet* shadow = nullptr;
    if (options.shadows && options.mode == DrawMode::shaded && scene.static_shadow.has_value()) {
        // The prop layer: a frame whose mask hides a static caster cannot read the cached map (it holds that caster's shadow), so it builds one
        // without it, the same size and the same light fit (scene.bounds); the cache itself is never touched, so the next frame that hides nothing reads it again.
        const ShadowMap* static_map = &*scene.static_shadow;
        for (const DrawItem& item : scene.statics) {
            if (item.layer.has_value() && item.casts_shadow && !item.see_through && !layer_drawn(item.layer, options.layer_mask)) {
                Result<ShadowMap> rebuilt = build_static_shadow_map(scene, scene.static_shadow->size, options.layer_mask);
                if (!rebuilt) return std::unexpected(Error{rebuilt.error().code, "render: " + rebuilt.error().context});
                masked_static = std::move(*rebuilt);
                static_map = &*masked_static;
                break;
            }
        }
        shadow_set.statics = static_map;
        shadow_set.filter_texels = options.shadow_filter_texels;
        shadow = &shadow_set;
        // The dynamic casters get a map fitted to themselves where that is finer than the world's (the sun is
        // orthographic, so their shadow lands on any receiver inside their light-space footprint); the static map
        // is then read as it is, never copied. Without one (dynamic_shadow_size 0, or bodies too spread out) they
        // fold into a per-frame copy of the static map, as before.
        if (!scene.dynamics.empty() && options.dynamic_shadow_size > 0u) {
            frame_focus = build_focus_shadow_map(scene, options.dynamic_shadow_size, options.shadow_filter_texels,
                                                 *static_map, shadow_scratch, options.layer_mask);
            if (frame_focus.has_value()) {
                shadow_set.focus = &*frame_focus;
            }
        }
        if (!scene.dynamics.empty() && !frame_focus.has_value()) {
            ShadowMap& built = frame_shadow.emplace();
            built.size = static_map->size;
            built.light_view_proj = static_map->light_view_proj;
            // `shadow_scratch` (I3's own second fix, raster_cpu.hpp's doc
            // comment): when the caller supplies a persistent buffer,
            // reclaim whatever capacity it already grew on a previous
            // frame before overwriting it -- `assign()` below only
            // reallocates if that capacity is insufficient, so a caller
            // reusing the SAME buffer at a STABLE shadow-map size pays the
            // ~4 MiB allocation once, not every frame.
            if (shadow_scratch != nullptr) {
                built.depth = std::move(*shadow_scratch);
            }
            built.depth.assign(static_map->depth.begin(), static_map->depth.end());
            rasterize_shadow_casters(scene.meshes, scene.dynamics, built, options.layer_mask);
            shadow_set.statics = &built;
        }
    }

    // MN-14 / constraint 2: every byte written every frame, X always 0xFF --
    // now the sky gradient + analytic ground background pass (S7a Task R6),
    // not a flat clear: it still writes every pixel unconditionally, just no
    // longer the same colour everywhere. Writes colour only, no depth, so it
    // never survives the z-test against any real geometry drawn afterward.
    // The analytic ground itself is gated to DrawMode::shaded (ruling SR-22,
    // review IMPORTANT 4) -- the sky gradient applies to every mode.
    // Grid and horizon term are SHADED-ONLY, distilled here beside the analytic
    // ground's own gate (ruling SR-22): a filled surface under wireframe is a
    // mode-contract violation, and a grid painted onto a surface that is not
    // drawn would be one too.
    const bool shaded = options.mode == DrawMode::shaded;
    const GroundGridParams* grid_params =
        (shaded && options.ground_grid) ? &options.ground_grid_params : nullptr;
    draw_sky_and_ground_background(fb, vc, scene, shaded, shadow, grid_params,
                                    shaded ? options.horizon_blend_strength : 0.0f,
                                    options.horizon_blend_onset);

    // Fixed operation order (constraint 4): background, then statics, then
    // dynamics, then CSG subtrees, then field layers, then overlays -- never
    // based on hashing, pointer identity, or anything else unordered.
    //
    // Shaded and velocity modes ray-march CSG subtrees instead of drawing
    // their meshes (RS3, replacement signed 2026-10-05). Wireframe has no
    // surface to outline in a march, so it keeps the mesh.
    const bool march_csg =
        (options.mode == DrawMode::shaded || options.mode == DrawMode::velocity) && !scene.csg_subtrees.empty();
    std::vector<bool> marched;
    if (march_csg) {
        marched = csg_marched_items(scene);
    }
    for (size_t i = 0; i < scene.statics.size(); ++i) {
        if ((!march_csg || !marched[i]) && !see_through_left_out(scene.statics[i], options.mode)) {
            draw_mesh_item(fb, vc, scene, scene.statics[i], options, shadow);
        }
    }
    for (const DrawItem& item : scene.dynamics) {
        if (!see_through_left_out(item, options.mode)) draw_mesh_item(fb, vc, scene, item, options, shadow);
    }
    if (march_csg) {
        draw_csg_subtrees(fb, vc, scene, camera, options, shadow);
    }
    draw_flow_surface_colouring(fb, vc, scene, camera, flow_report);
    draw_field_layers(fb, vc, scene);
    // RND-11: the see-through items, farther first, over everything opaque and before the flow layers.
    if (shaded) {
        const size_t statics = scene.statics.size();
        for (const uint32_t at : see_through_order(scene, camera)) {
            const DrawItem& item = at < statics ? scene.statics[at] : scene.dynamics[at - statics];
            draw_mesh_item(fb, vc, scene, item, options, shadow, /*blended=*/true);
        }
    }
    draw_flow_layers(fb, vc, scene, camera, flow_report);
    draw_flow_lines(fb, vc, scene, options.slot, options.layer_mask, options.ui_scale);
    draw_sprites(fb, vc, scene, options.slot, options.layer_mask, options.ui_scale);

    // Overlays: overlay_geometry() decides what draws and in what order; GL
    // draws the same lists.
    if (options.overlays) {
        const OverlayGeometry overlays = overlay_geometry(scene, options);
        for (const OverlayLine& line : overlays.lines) {
            draw_world_segment(fb, vc, from_dvec(line.a), from_dvec(line.b), line.rgb[0], line.rgb[1], line.rgb[2],
                               kOverlayDepthBias);
        }
        for (const OverlayTriangle& tri : overlays.triangles) {
            draw_world_triangle(fb, vc, from_dvec(tri.a), from_dvec(tri.b), from_dvec(tri.c), tri.rgb[0], tri.rgb[1],
                                tri.rgb[2], kOverlayDepthBias);
        }
    }

    // H1: the screen-space draw list, last: over the scene, the sprites and the world overlays, in list order.
    draw_hud(fb, scene, options);

    // Hands the (possibly newly-grown) depth buffer back to the caller for
    // reuse next frame (I3's own scratch-buffer mechanism) -- only reached
    // when the dynamics branch above actually built a per-frame copy AND
    // the caller opted in; every other combination leaves `shadow_scratch`
    // untouched. This is the LAST use of `frame_shadow`/`shadow` in this
    // function, so moving the buffer out here cannot affect anything drawn
    // above.
    if (shadow_scratch != nullptr && frame_focus.has_value()) {
        *shadow_scratch = std::move(frame_focus->depth);
    } else if (shadow_scratch != nullptr && frame_shadow.has_value()) {
        *shadow_scratch = std::move(frame_shadow->depth);
    }

    return {};
}

}  // namespace spade::render
