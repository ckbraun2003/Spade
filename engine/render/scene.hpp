#pragma once

// ---------------------------------------------------------------------------
// RenderScene -- the renderer's own view of a world (S7a Task R1). Built once
// per world load from a spade::WorldDesc plus a set of already-resolved
// visual meshes; refreshed once per frame from a tick-boundary copy of body
// poses. This is the seam between "what the SDF program/physics know" and
// "what a draw pass needs" -- everything downstream (the rasterizer, a
// headless renderer, a training harness's frame dump) reads only this
// struct, never the WorldDesc or the live simulation state directly.
//
// PURITY (binding global constraint): scene_from_world() and
// update_dynamics() are PURE functions of their explicit inputs -- no
// simulation state, no RNG, no wall clock, no static mutable state anywhere
// in this module. update_dynamics() takes `RenderScene&` because it writes
// into an existing container (no per-frame reallocation of the whole scene),
// not because its OUTPUT depends on the scene's prior contents: `dynamics`
// is rebuilt from scratch from `bodies` on every call, so the result never
// depends on anything the scene held before the call.
//
// SR-9 (controller ruling, task-R1-brief.md; REVISED at Task R5): one
// DrawItem per entry of render/csg_mesh.hpp's split_program() -- one per
// primitive leaf that sits under nothing but `union` (Task R2's
// tessellate_primitive() fills its mesh), and one per CSG root
// (subtract/intersect/smooth_union -- Task R5's mesh_csg_subtree() fills
// its mesh, the WHOLE subtree collapsed into a single draw item). The two
// output lists are merged back into the program's own left-to-right
// authoring order (ascending node index) before becoming `statics`, so a
// world's draw order is reproducible from the program alone and does not
// depend on which of the two populations a given piece of geometry happens
// to fall into.
//
// This SUPERSEDES Task R1's original one-non-op-node-one-EMPTY-item mapping:
// a CSG root's own node IS an operator node (op != SdfOp::none), yet it now
// gets exactly one draw item, while the primitive leaves consumed into its
// subtree get none of their own -- the node/item correspondence is
// split_program()'s, not "is this node a primitive leaf".
//
// MESH INDEX SPACE (this task's own design decision, driven by
// task-H1-brief.md's plan for how the eventual host wires a body to its
// visual mesh): `resolved_meshes` -- geometry the CALLER already produced by
// resolving each of a world's visual references to a file (see NamedMesh's
// own comment) -- is copied into `RenderScene::meshes` VERBATIM, IN SPAN
// ORDER, at the FRONT (indices [0, resolved_meshes.size())). The SDF-node-
// derived (currently empty) placeholder meshes follow immediately after, one
// per static DrawItem, in program order. This keeps a caller's own index
// into the `resolved_meshes` vector it built (e.g. "which loaded mesh does
// this body's model type reference") numerically identical to the matching
// index into `RenderScene::meshes` -- BodyPose::mesh_index is exactly that
// index, with no renumbering owed by either side of the seam.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "core/error.hpp"
#include "core/fp32_math.hpp"   // math::sin32/cos32 (S7a Task R8) -- tan32() below, SR-14
#include "render/field_layer.hpp"  // FieldLayer, RenderScene::field_layers
#include "render/flow_render.hpp"  // FlowLayer, RenderScene::flow_layers
#include "render/sprites.hpp"      // WorldSprite, RenderScene::sprites
#include "render/hud.hpp"          // HudElement, RenderScene::hud
#include "render/flow_lines.hpp"   // FlowPolyline, FlowPoints, RenderScene::flow_polylines
#include "render/flow_field.hpp"   // FlowSurfaceColouring, RenderScene::flow_surface_colouring
#include "render/surface_pattern.hpp"  // Material::pattern (O168)
#include "render/planar_texture.hpp"  // PlanarTexture, RenderScene::planar_texture
#include "render/shadow.hpp"   // ShadowMap (S7a Task R7) -- forward-declares RenderScene itself, no cycle
#include "render/target.hpp"   // Aabb, kNoMaterial, kNoMesh (Task 0) -- do not redeclare
#include "world/builder.hpp"   // WorldDesc
#include "world/sdf.hpp"       // SdfProgram

namespace spade::render {

// Transforms a LOCAL unit surface normal to WORLD space and re-normalizes
// (S7a Task R6). A normal transforms by the INVERSE-TRANSPOSE of
// local_to_world's linear part: under a non-uniform scale, mat3(local_to_world)
// tilts a normal off its surface and the lambert term goes wrong.
//
// Two branches, one answer:
//   * CONFORMAL (rotation times a uniform scale, mirrored or not; SdfTransform's
//     own contract, world/sdf.hpp): the inverse-transpose is parallel to
//     mat3(local_to_world), so that is used unchanged. Every rigid and uniformly
//     scaled frame, every frame golden among them, stays bit-identical to
//     before the inverse-transpose existed. The tolerance only absorbs the
//     rounding a quaternion-built rotation carries; skipping a correction that
//     small moves a normal by less than fp32 shading can see.
//   * ANYTHING ELSE (per-axis scale, shear): the cofactor matrix, which is
//     det * inverse-transpose. Multiplying by det's sign keeps the normal on
//     the outward side of a mirrored surface.
//
// Used IDENTICALLY by two call sites that must agree bit-for-bit (SR-17's
// load-bearing seam): the tessellated-mesh per-vertex normal transform
// (raster_cpu.cpp's draw_mesh_item, shading a real triangle) and the
// analytic background ground plane's precomputed world normal
// (scene_from_world()'s ground-plane extraction, scene.cpp) -- for a
// standalone ground-plane node, both call this SAME function with the SAME
// local_to_world and the SAME local normal, so the two paths' shading
// agrees exactly, not merely approximately.
[[nodiscard]] inline glm::vec3 transform_normal(const glm::mat4& local_to_world, const glm::vec3& local_normal) {
    const glm::mat3 m(local_to_world);
    const float k0 = glm::dot(m[0], m[0]);
    const float k1 = glm::dot(m[1], m[1]);
    const float k2 = glm::dot(m[2], m[2]);
    const float tol = 1e-5f * std::max({k0, k1, k2});
    const bool conformal = std::abs(k0 - k1) <= tol && std::abs(k1 - k2) <= tol &&
                           std::abs(glm::dot(m[0], m[1])) <= tol && std::abs(glm::dot(m[1], m[2])) <= tol &&
                           std::abs(glm::dot(m[0], m[2])) <= tol;
    if (conformal) {
        return glm::normalize(m * local_normal);
    }
    const glm::mat3 cofactor(glm::cross(m[1], m[2]), glm::cross(m[2], m[0]), glm::cross(m[0], m[1]));
    const float det_sign = glm::dot(m[0], cofactor[0]) < 0.0f ? -1.0f : 1.0f;
    return glm::normalize(cofactor * local_normal) * det_sign;
}

// PBR-lite (realistic-materials slice B, render/pbr_lite.hpp): a lambert material that carries one is shaded per pixel with a GGX lobe and a sky reflection instead of per vertex with Lambert alone; absent is
// today's Lambert, byte for byte. metallic 0..1, roughness 0.04..1 (validate_pbr refuses outside it, by name, before any pixel).
struct PbrParams {
    float metallic = 0.0f;   // 0 dielectric .. 1 metal
    float roughness = 1.0f;  // 0.04 .. 1
};

struct Material {
    glm::vec4 base_color{0.72f, 0.72f, 0.74f, 1.0f};
    uint32_t shading = 0;   // 0 = lambert, 1 = unlit, 2 = emissive
    // O168: a procedural pattern (render/surface_pattern.hpp). A LAMBERT material that carries one is lit as a white material and takes its albedo from the pattern at each pixel's world point;
    // unlit and emissive materials are left as they are. STUB until the rasters read it.
    std::optional<PbrParams> pbr{};            // slice B: PBR-lite, lambert materials only (unlit and emissive ignore it)
    std::optional<SurfacePattern> pattern{};  // a default member initializer, so a designated Material{.base_color = ..., .shading = ...} is not a gcc missing-initializer error
};

struct Lighting {
    // Normalised, world space, points TOWARD the sun (RND-1). The default is the world's own,
    // normalised by the expression scene_from_world() uses, so a hand-built scene and a default
    // world shade alike and the two defaults cannot drift (RND-5).
    glm::vec3 sun_direction = glm::normalize(LightingDesc{}.sun_direction);
    glm::vec3 sun_color{1.0f, 0.98f, 0.94f};
    float sun_intensity = 1.0f;
    glm::vec3 ambient_color{0.30f, 0.34f, 0.42f};
    glm::vec3 sky_zenith{0.28f, 0.42f, 0.62f}, sky_horizon{0.68f, 0.74f, 0.80f};
};

// ---------------------------------------------------------------------------
// Shading (S7a Task R6, ruling SR-18; relocated HERE at Task R8 -- see below)
// -- the pure function that turns a resolved Material, the scene's Lighting,
// and a WORLD-SPACE surface normal into a linear-light RGB colour. Originally
// a raster_cpu.cpp-private helper called from exactly two places (ONCE PER
// VERTEX by the Gouraud fill, SR-18, and ONCE PER BACKGROUND PIXEL by the
// analytic ground pass, SR-17 -- the SAME function both times, which is what
// makes that tessellated-grid/analytic-ground seam agree bit-for-bit whenever
// its three inputs do, transform_normal()'s own comment above). Task R8's
// exact SDF raymarcher is a THIRD call site with the identical requirement
// (its own brief: "shade with the same material/lighting model as R6 ...
// reuse this rather than reimplementing Lambert") -- moved to this shared
// header, unchanged, rather than duplicated a second time, so all three stay
// bit-for-bit identical by construction, not by two (or three) independent
// implementations happening to agree.
//
// unlit/emissive (MaterialShading 1/2, world/builder.hpp) both echo
// base_color verbatim -- "no lighting applied" and "treated as emitted
// radiance" amount to the same output today, since this renderer has no
// tonemap/bloom pass yet to tell emissive apart from unlit.
//
// lambert (0, the default, and the fallback for any other stored value):
// N.L clamped to >= 0 (Step 1's own "neither is pure black" ambient floor
// holds as long as ambient_color is nonzero -- a face pointing away from the
// sun still gets the ambient term, just never the sun term) times
// sun_color*sun_intensity, plus a flat ambient_color term. `n_world` need
// not be unit: a near/far-clip-interpolated normal (raster_cpu.cpp's
// ClipVertex) is a lerp of two unit vectors and is deliberately not
// re-normalized -- a slightly-non-unit vector here is a tiny cosine-law
// approximation right at a clipped triangle's edge, never something this
// function needs to correct. Task R8's raymarch caller passes an already-
// re-normalized SDF gradient instead (its own call site normalizes it, since
// gradient magnitude is only guaranteed 1 where the field is an exact metric
// and differentiable, world/sdf.hpp), so this function's "need not be unit"
// tolerance is exercised, never relied upon, from that side.
// Pins the magic 1u/2u literals below against world::MaterialShading's own
// values (world/builder.hpp) -- review MINOR 7 (Task R6): `unlit == 1` is
// already exercised end to end by
// RenderShading.UnlitMaterialIgnoresSunDirectionEntirely, but nothing
// previously pinned `emissive == 2` anywhere, so a future reordering of that
// enum would silently swap emissive's behaviour with lambert's and no test
// would catch it.
static_assert(static_cast<uint32_t>(spade::MaterialShading::unlit) == 1u,
              "shade_vertex_color's magic 1u must match MaterialShading::unlit");
static_assert(static_cast<uint32_t>(spade::MaterialShading::emissive) == 2u,
              "shade_vertex_color's magic 2u must match MaterialShading::emissive");

// Ruling SR-25 (S7a Task R7, fix round 1 -- corrects the original SR-24
// wording): a shadow attenuates the SUN term only. Ambient is never
// shadowed -- it models indirect/sky light, which a single-occluder sun
// shadow says nothing about. `combined` is the value this function has
// always returned (base * (sun_term + ambient_color)) -- every caller that
// never touches a shadow map (Task R8's raymarcher included -- shadows are
// deliberately out of that task's scope, see render/raymarch.hpp) uses
// `combined` alone. `sun` isolates the term a shadow is allowed to touch:
// `base * sun_term`, exactly zero for unlit/emissive (which have no sun term
// at all) -- so a shadow is a mathematical no-op on those materials by
// construction, not a branch anyone had to add for it.
struct ShadedColor {
    glm::vec3 combined;  // ambient + sun*N.L, base_color-scaled -- unshadowed value
    glm::vec3 sun;         // JUST the sun*N.L contribution -- the only thing a shadow may attenuate
};

[[nodiscard]] inline ShadedColor shade_vertex_color(const Material& material, const Lighting& lighting,
                                                     const glm::vec3& n_world) {
    const glm::vec3 base(material.base_color);
    if (material.shading == 1u || material.shading == 2u) {  // unlit, emissive: no sun term to shadow
        return ShadedColor{base, glm::vec3(0.0f)};
    }
    const float n_dot_l = std::max(glm::dot(n_world, lighting.sun_direction), 0.0f);
    const glm::vec3 sun_term = lighting.sun_color * (lighting.sun_intensity * n_dot_l);
    const glm::vec3 combined = base * (sun_term + lighting.ambient_color);
    return ShadedColor{combined, base * sun_term};
}

// The zenith-to-horizon sky gradient (S7a Task R6, ruling SR-23; relocated
// HERE at Task R8 for the identical reason shade_vertex_color() was above
// it; made ELEVATION-based at Task VQ-A, a fix round for the user's
// verdict). `ray_direction_world` is the WORLD-SPACE camera ray a
// background/sky-miss pixel casts -- need NOT be pre-normalized (only its
// direction matters; this function divides by its own length itself), so a
// caller that already has an un-normalized ray handy (raster_cpu.cpp's own
// background pass, which deliberately never normalizes its background ray --
// see draw_sky_and_ground_background()'s own comment, and S7a Task VQ-B's
// background_ray_basis() comment for how that ray is now built) does not
// need to spend an extra sqrt unit-normalizing it just to call this.
//
// `dir.y / |dir|` is exactly sin(elevation) -- the ray's angle above the
// horizontal (Y=0) plane -- which is monotone over the entire +/-90 degree
// range any camera ray can span, and needs exactly one std::sqrt (folded
// into the length below), IEEE-mandated (correctly rounded) and explicitly
// sanctioned by SR-14. No inverse-trig call (atan2/asin) is needed at all --
// an earlier version of this file's comment claimed one would be, which was
// established false and is the reason this ruling exists: the OLD gradient
// interpolated on a plain fraction of SCREEN ROW instead, which anchors the
// horizon COLOUR to the bottom screen row and drifts from the ray-cast
// horizon LINE the ground hit-test actually draws the moment the camera
// pitches (measured directly in the review book's own frames).
//
// `horizon_fraction` is 0 straight up (elevation == 1, pure zenith) and
// clamped to 1 AT and BELOW the true horizon (elevation <= 0) -- rather than
// letting the lerp overshoot past sky_horizon for a downward-pitched ray --
// so a pixel below the horizon with no ground plane to draw over it (or one
// the analytic/tessellated hit test does not cover) reads as flat horizon
// colour, never an out-of-gamut extrapolation. This is what keeps "hard
// horizon, no fog" (SR-17) true for the SKY half of the boundary; the GROUND
// half is still entirely the analytic-ground/tessellated-mesh hit test's own
// job, never this function's.
//
// Both render paths call this on the SAME per-pixel ray direction they
// already reconstruct for their own hit-testing (raster_cpu.cpp's
// draw_sky_and_ground_background, raymarch.cpp's per-pixel camera ray) --
// sharing this one function on that one shared input is what keeps the two
// paths' sky agreeing bit-for-bit rather than by two coincidentally-equal
// expressions (this task's own controller amendment: "share that code
// rather than writing a second gradient").
//
// LERP FORM MATTERS (found running Step 7's own re-measure): `zenith +
// (horizon - zenith) * horizon_fraction`, NOT `zenith*(1-t) + horizon*t`.
// Both are the same real-valued interpolation, but only the first is
// EXACT -- bit-for-bit, for every finite `horizon_fraction` -- when
// `sky_zenith == sky_horizon`. `horizon - zenith` is then exactly the zero
// vector (IEEE subtraction of two bit-identical values is exact), zero
// times any finite fraction is exactly zero, and `zenith + zero` is exactly
// `zenith` (adding zero never rounds). The `a*(1-t)+a*t` form has no such
// guarantee -- two separate roundings (each multiply) plus a third (the
// add) do not generally telescope back to bit-identical `a`, so two
// callers computing `t` along different floating-point paths (raster's
// background pass narrows a DOUBLE-precision ray to float;
// raymarch's is float throughout; a test oracle may use double
// throughout) could each round a per-pixel FLAT sky to a *different* byte
// whenever that byte sits exactly on a to_byte() rounding half-boundary --
// turning R9's "flatten the sky, then compare by exact colour" agreement
// strategy into a source of spurious per-pixel disagreement having nothing
// to do with geometry. The exact form removes the possibility entirely,
// independent of how `horizon_fraction` was computed or by whom.
[[nodiscard]] inline glm::vec3 sky_gradient_color(const Lighting& lighting, const glm::vec3& ray_direction_world) {
    const float len = std::sqrt(glm::dot(ray_direction_world, ray_direction_world));
    const float elevation = len > 0.0f ? ray_direction_world.y / len : 1.0f;
    const float horizon_fraction = std::clamp(1.0f - elevation, 0.0f, 1.0f);
    return lighting.sky_zenith + (lighting.sky_horizon - lighting.sky_zenith) * horizon_fraction;
}

// ---------------------------------------------------------------------------
// THE INFINITE GROUND GRID, and the horizon blend. Both are SHARED per-ray
// functions in exactly the sense sky_gradient_color is, and for the same
// reason: raster and raymarch must produce bit-identical background pixels,
// and the only way to guarantee that is ONE function called on the ONE ray
// each path already reconstructs -- never two expressions that happen to
// agree. (Task R9's controller amendment: "share that code rather than
// writing a second gradient.")
//
// ⚠ NO TRANSCENDENTALS. The rendered frame feeds a sha256 golden, so standing
// rule 1 applies here exactly as it does to physics: `+ - * / sqrt` only, plus
// the exactly-rounded floor/abs this file's callers already use. Every fade
// below is therefore RATIONAL, never exponential -- an exp() here would be a
// cross-libm coin flip on a byte a manifest pins across platforms.
//
// ⭐ AND EVERY BLEND USES THE `base + (other - base) * t` FORM, never
// `base*(1-t) + other*t`. sky_gradient_color's own comment explains why: only
// the first is EXACT when t is zero or when the two colours are equal --
// `other - base` is then exactly the zero vector, zero times a finite t is
// exactly zero, and adding zero never rounds. That makes "grid off" and
// "beyond the fade" bit-identical to the ungridded ground rather than
// approximately equal to it, which is what keeps the degenerate case a FREE,
// EXACT regression control instead of a tolerance.
// ---------------------------------------------------------------------------

// GroundGridParams lives in target.hpp, beside the RenderOptions that carries
// it -- target.hpp cannot include this header, and a parameter struct belongs
// with the options struct that holds one.

// An orthonormal basis for the plane, derived from its normal ALONE so it is
// deterministic and carries no Y-up assumption -- SR-17's own "no Y-up special
// case" clause applies to the grid exactly as it applies to the ground it sits
// on. The axis choice is by largest-component comparison, which is exact.
// NOT [[nodiscard]]: it returns void through out-params. MSVC accepts the
// attribute there silently; gcc-13 rejects it under -Werror=attributes, so
// this shipped as a WINDOWS-GREEN COMMIT THAT DOES NOT BUILD ON LINUX.
inline void ground_plane_basis(const glm::vec3& n, glm::vec3& u, glm::vec3& v) {
    const glm::vec3 a = (std::abs(n.x) <= std::abs(n.y) && std::abs(n.x) <= std::abs(n.z))
                            ? glm::vec3(1.0f, 0.0f, 0.0f)
                        : (std::abs(n.y) <= std::abs(n.z)) ? glm::vec3(0.0f, 1.0f, 0.0f)
                                                           : glm::vec3(0.0f, 0.0f, 1.0f);
    glm::vec3 t = glm::cross(n, a);
    const float tl = std::sqrt(glm::dot(t, t));
    u = tl > 0.0f ? t / tl : glm::vec3(1.0f, 0.0f, 0.0f);
    v = glm::cross(n, u);
}

// Distance from `c` to the nearest multiple of `spacing`. floor-based rather
// than round-based: floor is exactly rounded and its behaviour at .5 does not
// depend on the current rounding mode.
[[nodiscard]] inline float distance_to_nearest_line(float c, float spacing) {
    const float k = std::floor(c / spacing + 0.5f);
    return std::abs(c - k * spacing);
}

// The area of a line's tent profile (height 1 on the line, 0 at hw either side, total area hw) from -infinity to x.
[[nodiscard]] inline float ground_grid_tent_area(float x, float hw) {
    if (x <= -hw) return 0.0f;
    if (x >= hw) return hw;
    if (x <= 0.0f) return (x + hw) * (x + hw) / (2.0f * hw);
    return hw - (hw - x) * (hw - x) / (2.0f * hw);
}

// One family of grid lines, BOX-FILTERED over the pixel. `c` is the hit's coordinate across the lines, `hw` the line's half-width there, `fw` the pixel's footprint across them (all in metres). A line is a tent of half-width `hw`
// (area `hw`); the pixel is the average of that tent over the `fw` it spans, which is exact here (the tent's area function, below), so a line thinner than a pixel is a faint band the pixel's width that moves smoothly with the
// camera instead of a dotted line that flickers. When the lines are closer than the pixel resolves (the footprint reaches the spacing) the pixel sees their MEAN, hw / spacing: the filtered line fades into it between a half
// spacing and a whole one. With `fw` = 0 this is the plain tent, and a pixel that no line reaches stays an EXACT 0.
[[nodiscard]] inline float ground_grid_axis_coverage(float c, float spacing, float hw, float fw) {
    if (!(fw < 1.0e9f)) fw = 1.0e9f;  // a NaN or an infinite footprint (a ray along the plane) is "far wider than the spacing"
    const float k_line = std::floor(c / spacing + 0.5f);
    const float s = c - k_line * spacing;  // the signed offset from the nearest line
    float line;
    if (fw < 1.0e-5f) {
        const float d = std::abs(s);
        line = d < hw ? 1.0f - d / hw : 0.0f;
    } else {
        line = (ground_grid_tent_area(s + 0.5f * fw, hw) - ground_grid_tent_area(s - 0.5f * fw, hw)) / fw;
    }
    const float half_spacing = 0.5f * spacing;
    float k = (fw - half_spacing) / half_spacing;
    k = k < 0.0f ? 0.0f : (k > 1.0f ? 1.0f : k);
    const float mean = hw / spacing < 1.0f ? hw / spacing : 1.0f;
    return line + (mean - line) * k;
}

// Returns the grid's coverage at a ground hit, in [0,1]. 0 means "no line
// here", and a 0 must produce a bit-identical pixel to the ungridded ground.
//
// FOOTPRINT-AWARE (BLD-403): `ray` is the pixel's own ray (the hit is camera + ray * t), `ray_step_x` and
// `ray_step_y` what the ray changes by one pixel right and one pixel down, so the pixel's footprint on the
// plane follows from the differential of the ray-plane hit: d hit = t (d ray - ray (n . d ray) / (n . ray)).
// Its extent along each line family is |d hit_x . u| + |d hit_y . u| (and v): a box that holds the pixel's
// diamond. Every path that draws the analytic grid (this one, the GL fragment shader, the Vulkan background
// kernel) forms the same ray, steps and expression, so they agree to the last float operations.
[[nodiscard]] inline float ground_grid_coverage(const glm::vec3& hit_world, const glm::vec3& plane_normal, const glm::vec3& ray,
                                                 const glm::vec3& ray_step_x, const glm::vec3& ray_step_y, float t,
                                                 float view_distance, const GroundGridParams& p) {
    glm::vec3 u, v;
    ground_plane_basis(plane_normal, u, v);
    const float cu = glm::dot(hit_world, u);
    const float cv = glm::dot(hit_world, v);

    // Half-width grows linearly with distance so a line stays roughly one
    // pixel wide instead of collapsing into aliasing noise at range.
    const float hw = p.line_half_width * (1.0f + view_distance * p.width_growth);

    const float denom = glm::dot(plane_normal, ray);
    const float kx = glm::dot(plane_normal, ray_step_x) / denom;
    const float ky = glm::dot(plane_normal, ray_step_y) / denom;
    const glm::vec3 dx = (ray_step_x - ray * kx) * t;
    const glm::vec3 dy = (ray_step_y - ray * ky) * t;
    const float fu = std::abs(glm::dot(u, dx)) + std::abs(glm::dot(u, dy));
    const float fv = std::abs(glm::dot(v, dx)) + std::abs(glm::dot(v, dy));

    const float cov_u = ground_grid_axis_coverage(cu, p.spacing, hw, fu);
    const float cov_v = ground_grid_axis_coverage(cv, p.spacing, hw, fv);
    // The two families as independent coverage: a + b - a b is the plain max where one is 0, and 0 only when both are.
    const float edge = cov_u + cov_v - cov_u * cov_v;
    if (edge == 0.0f) return 0.0f;  // EXACT zero: the common case is bit-identical ground

    // RATIONAL fade, never exponential. 1/(1+r^2) is 1 at the camera and
    // falls off smoothly; at view_distance == fade_distance it is exactly 1/2.
    const float r = view_distance / p.fade_distance;
    const float fade = 1.0f / (1.0f + r * r);
    return edge * fade;
}

// SR-17a's atmospheric term: how much the sky colour bleeds into a ground
// pixel at range. ⛔ NOT a screen-space filter -- it reads THIS ray and no
// neighbouring pixel, which is what keeps it out of RS15's post-processing
// exclusion and what lets both render paths compute it independently and
// agree. A neighbourhood filter could do neither, because the two paths do
// not share a framebuffer.
//
// ✅ SR-17a IS IN FORCE (03-world-and-render.md section 16, amended to ALL
// GEOMETRY AT RANGE by user ruling 2026-09-17). This comment previously read
// "IN FORCE ONLY WHEN SR-17a IS ... until then callers pass a zero strength",
// which was true when written and became false the moment section 16 landed --
// the R5 mode-1 shape, in the one place a reader checks before calling.
//
// ⚠ IT APPLIES TO EVERY SHADED SURFACE, not just the sky/ground boundary. The
// three call sites are the raster background pass (analytic ground + sky), the
// raster mesh fill (per PIXEL, never per vertex -- see raster_cpu.cpp's
// AtmosphereContext for why per-vertex breaks the seam), and raymarch's own
// hit. ONE function, three call sites, exactly like shade_vertex_color.
//
// ⚠ THE ENGINE DEFAULT IS STRENGTH 0 and at 0 this returns the surface colour
// EXACTLY, by the blend form above -- which is what lets every pre-SR-17a
// golden stand unchanged as a control rather than being regenerated.
[[nodiscard]] inline glm::vec3 horizon_blend(const glm::vec3& ground_color, const glm::vec3& sky_color,
                                              float view_distance, float onset_distance, float strength) {
    if (strength <= 0.0f || onset_distance <= 0.0f) return ground_color;
    const float r = view_distance / onset_distance;
    const float t = (r * r) / (1.0f + r * r);  // rational, 0 at the camera, ->1 at range
    const float k = t * strength;
    return ground_color + (sky_color - ground_color) * k;
}

// The linear-to-byte quantizer (S7a Task R6; relocated HERE at Task R8 fix
// round 1, review Minor 3): every BGRX8 byte either render path ever writes
// goes through this SAME clamp-then-round-to-nearest formula. This one is
// NOT a rendering decision either path could legitimately disagree on the
// way a shading model or a gradient stencil could (raster_cpu.cpp's own
// comment on shade_vertex_color) -- but Task R9 compares BYTES, so the
// quantizer that decides those bytes still has to be the SAME function, not
// two copies that happen to compute the same formula today and could drift
// tomorrow.
[[nodiscard]] inline uint8_t to_byte(float channel) {
    const float clamped = std::clamp(channel, 0.0f, 1.0f);
    return static_cast<uint8_t>(std::lround(clamped * 255.0f));
}

// tan(half the vertical FOV), for a pinhole camera ray (S7a Task R6;
// relocated HERE at Task R8 fix round 1, review Minor 3). SR-14: built from
// math::sin32/math::cos32 (core/fp32_math.hpp), never std::tan -- half a
// camera's vertical FOV is always small, always well inside sin32/cos32's
// accurate domain.
//
// DOUBLE, not float (review Minor 3's own finding): raster_cpu.cpp's
// original private copy of this function took/returned double -- sin32/
// cos32 themselves still compute in float, but the DIVISION that turns them
// into a tangent happens at double precision, and only THAT double result is
// narrowed to float, once, by the caller. Narrowing a double to float is not
// "bit-identical to the double" (it is the double's own correctly-rounded
// float value, a real rounding step) -- the property this buys is narrower
// but still load-bearing: every caller that shares THIS one function and
// narrows its result the same way (both render/raster_cpu.cpp's background
// pass and render/raymarch.cpp's camera ray, after this relocation) narrows
// the SAME double bit pattern, so their two `f` values agree with EACH OTHER
// bit-for-bit. A caller that instead divided in float directly (raymarch.cpp's
// own pre-fix-round private copy) could disagree with raster_cpu.cpp's `f` by
// a ulp for the exact same `fov_y_radians` -- a real, if tiny, geometry
// difference between the two paths' camera rays that R9 has no business
// measuring.
[[nodiscard]] inline double tan32(double half_fov_rad) {
    const float x = static_cast<float>(half_fov_rad);
    return static_cast<double>(spade::math::sin32(x)) / static_cast<double>(spade::math::cos32(x));
}

// One loaded or generated mesh. Positions/normals/indices stay empty for a
// slot this task allocated but did not fill (SR-9) -- R2/R5 fill the
// SDF-derived slots; a resolved visual reference (NamedMesh, below) arrives
// already filled by the caller.
//
// SUBMESH CONTRACT (controller ruling SR-11, settled at Task R2's review --
// binding on every producer AND consumer of this struct, not just R2's own
// tessellate_primitive()): an EMPTY submesh triple (all three arrays size 0,
// including a mesh whose positions/normals/indices are otherwise fully
// populated -- Task R2's tessellate_primitive() is exactly such a producer)
// means EXACTLY ONE IMPLICIT SUBMESH spanning the whole index buffer, with
// material index 0. Index 0 is always a valid default material: every
// RenderScene's `materials` carries a defaulted entry there
// (scene_from_world()'s own guarantee, scene.cpp). When the three arrays are
// NON-empty, they are PARALLEL (equal length) and their
// (submesh_first_index[i], submesh_index_count[i]) ranges PARTITION
// `indices` -- every index belongs to exactly one submesh, in submesh order.
// A consumer therefore never special-cases "no submeshes were declared" as a
// draw failure: it is the one-submesh-at-material-0 case, spelled with empty
// arrays instead of a redundant single-entry ones.
struct MeshData {
    std::vector<glm::vec3> positions;
    std::vector<glm::vec3> normals;              // per-vertex; flat meshes duplicate vertices
    std::vector<uint32_t>  indices;              // triangle list
    std::vector<uint32_t>  submesh_first_index;  // parallel; size = submesh count
    std::vector<uint32_t>  submesh_index_count;
    std::vector<uint32_t>  submesh_material;

    // The mesh FILE's own material palette, when the producer read one.
    //
    // ⚠ IT CHANGES WHAT submesh_material MEANS, so read both together:
    //   * EMPTY (tessellate_primitive, csg_mesh, every pre-2026-09-09
    //     producer) -- submesh_material indexes the SCENE's palette
    //     directly. The original contract, unchanged.
    //   * NON-EMPTY -- submesh_material is FILE-LOCAL and indexes THIS
    //     array. scene_from_world() appends these to RenderScene::materials
    //     and rewrites the indices by the offset; nothing downstream of that
    //     merge ever sees a file-local index.
    //
    // WHY A SECOND ARRAY RATHER THAN PRE-RESOLVED COLOURS: a MeshData is
    // loaded once and may be instanced into any scene, and the scene owns the
    // palette. Baking colours into the geometry would make the same file
    // un-shareable between two scenes with different palettes, which is the
    // coupling this indirection exists to avoid.
    //
    // The gap this closes: gltf.hpp declared reading a file's `materials[]`
    // out of scope and passed the raw index through, while raster_cpu applied
    // that index to the WORLD's palette. A ten-submesh aircraft therefore drew
    // in ten of the world's colours -- all in range, so not even a visible
    // fallback -- and a mesh's authored colours could not reach the frame at
    // all. gltf.hpp said resolving it was "a later task's job"; this is it.
    std::vector<Material> source_materials;
};

// A world visual reference already resolved to its geometry. `ref` names the
// same string one of WorldDesc::visual_refs carries; resolving ref -> file ->
// MeshData is entirely the CALLER's job (glTF loading, asset lookup -- no
// consumer- or file-format-specific vocabulary belongs in this codebase).
struct NamedMesh {
    std::string ref;
    MeshData mesh;
    // resolve_meshes()' stand-in for a ref that did not resolve
    // (render/mesh_resolver.hpp): drawn in its own material, never in the
    // prop's, so it can't pass for the mesh it stands in for.
    bool stand_in = false;
};

// Aabb, kNoMaterial and kNoMesh come from target.hpp (Task 0) -- do not redeclare.

// An infinite analytic ground candidate (S7a Task R6, ruling SR-17): one per
// STANDALONE plane primitive -- a node split_program() (render/csg_mesh.hpp)
// classifies as a union-primitive leaf, never one buried inside a
// subtract/intersect/smooth_union subtree (that plane is a cutting
// half-space, not a floor). `normal`/`offset` are already WORLD-SPACE
// (scene_from_world() bakes the node's own SdfTransform in once, at scene-
// build time, via transform_normal() above) so the background pass
// (raster_cpu.cpp) never re-derives them per pixel: solid is
// dot(p, normal) <= offset, the SAME convention world/sdf.hpp's plane node
// uses, so `normal` points away from the solid (the side a camera normally
// stands on) exactly like a plane's outward mesh normal does. `material` is
// always a valid index into RenderScene::materials (resolved the same way
// DrawItem::material_override resolves for that node -- node_materials, or
// submesh material 0 when node_materials is empty).
struct GroundPlane {
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    float offset = 0.0f;
    uint32_t material = 0;
    uint32_t label = kNoLabel;  // its plane node's, as its mesh item's: "ground" by default
    // The index into RenderScene::statics of this plane's own bounded mesh item, or kNoMesh (a hand-built record). The
    // geo terrain (render/terrain.hpp) moves the item with the record when it lowers the render floor under a map.
    uint32_t item = kNoMesh;
};

struct DrawItem {
    uint32_t mesh_index = 0;   // index into RenderScene::meshes
    glm::mat4 local_to_world{1.0f};
    uint32_t material_override = kNoMaterial;

    // Metres per second, for DrawMode::velocity only (SL9c). 0 for a static,
    // which is exactly right: a static does not move. Every other draw mode
    // ignores it, so adding it moves no existing golden.
    float speed_mps = 0.0f;

    // A wall in the flow (RND-8): a FlowSurfaceColouring with walls_only
    // colours this item, and no item without it. A rotor drawn under an
    // actuator model is no wall: the solver never saw its surface.
    bool flow_wall = false;

    // A wall's own range (O128, the pressure film's blades): the value a surface colouring reads for this item's pixels is scaled about the colour map's centre by this
    // before the map, so one item reads on a different fixed range from the colouring's own (gain = the colouring's range over the item's). Read for flow walls only;
    // 1 changes nothing. Finite and above 0 (render() refuses another).
    float flow_gain = 1.0f;

    // Segmentation's identity (N13; render/segmentation.hpp): indices into
    // RenderScene::labels, or kNoLabel. The object this item belongs to, and
    // its part of it; segmentation by parts falls back to the object.
    uint32_t object_label = kNoLabel;
    uint32_t part_label = kNoLabel;

    // A see-through item (RND-11, L47; Kat's rotor discs and the like): drawn AFTER every opaque item, blended
    // over what is there by its material's alpha, farther items first (see_through_order()). False, the
    // default, is an opaque item: its alpha is ignored, as it always was, so no existing frame moves.
    //   * src-over with the resolved material's alpha (material_override first, else the submesh's), clamped to
    //     0..1; depth-tested against the opaque depth, never writing depth;
    //   * it RECEIVES shadows and never casts one (the shadow maps skip it), and takes the atmosphere as a shaded
    //     surface does;
    //   * shaded frames only: the sensor modes and velocity leave it out, wireframe draws its edges like any item's;
    //   * back faces cull, as for every shaded mesh (SR-13): a disc seen from both sides must be closed or carry both
    //     windings, since coincident faces cull to one and blend once;
    //   * an item a CSG subtree marches (CsgSubtree::draw_item) cannot be see-through: render() refuses it by name;
    //   * a flow volume composites over a see-through item even when the item is nearer (known limit).
    bool see_through = false;

    // SP-4: this item's colour is the scene's planar texture sampled at each pixel's world position (RenderScene::planar_texture), lit as a white material. False draws its material, as before.
    bool planar_textured = false;

    // Whether the sun's shadow maps take this item's triangles as occluders. True, the default, is every item there
    // was: no existing frame moves. The geo terrain (render/terrain.hpp) sets it false: it receives the drone's shadow
    // and casts none. A see-through item never casts, whatever this says (RND-11).
    bool casts_shadow = true;

    // The render layer (the prop layer slice; render/layer_gate.hpp's rule): unset, the default, is always drawn and always pickable, whatever RenderOptions::layer_mask says;
    // 1 to 31 draws iff that bit of the mask is set; 0 and 32 or more are refused by name ("statics[i].layer: ..."). A masked item is ABSENT: no colour, depth, shadow or pick.
    std::optional<uint8_t> layer{};
};

// A CSG subtree the raster ray-marches instead of drawing its mesh.
// RS3, replacement signed 2026-10-05. The subtree's mesh stays in
// `statics[draw_item]` for wireframe and shadow casting only; its material
// and speed are that draw item's.
struct CsgSubtree {
    SdfProgram program;      // the subtree alone (csg_mesh.hpp's csg_subtree_program())
    Aabb bounds;             // world space; the surface lies inside, so a march clips to it
    uint32_t draw_item = 0;  // index into RenderScene::statics
};

// A tick-boundary copy of one body's pose (position/orientation only -- no
// scale; bodies are rigid). `mesh_index` is an index into RenderScene::meshes
// -- normally one of the `resolved_meshes` slots the caller resolved at
// world-load time (see the MESH INDEX SPACE note above), or kNoMesh for a
// body with nothing to draw.
struct BodyPose {
    glm::vec3 position{0.0f};
    glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
    uint32_t mesh_index = kNoMesh;

    // World-frame velocity at the same tick boundary as the pose. Carried as a
    // VECTOR rather than a scalar speed so a future direction-coded mode needs
    // no second migration of this struct; update_dynamics() reduces it to the
    // magnitude DrawItem stores.
    glm::vec3 velocity{0.0f};

    // The body's object label (RenderScene::labels); kNoLabel names it
    // "body <i>", i its index in update_dynamics()' span.
    uint32_t object_label = kNoLabel;
};

struct RenderScene {
    std::vector<MeshData> meshes;
    std::vector<DrawItem> statics;    // built once at world load
    std::vector<DrawItem> dynamics;   // refreshed per frame from BodyPose
    std::vector<Material> materials;  // index 0 is always the default material
    Lighting               lighting;
    Aabb                   bounds;
    std::vector<glm::vec3> spawn_positions;   // overlay layer (PA-4)
    std::vector<glm::quat> spawn_orientations;
    const SdfProgram*      sdf = nullptr;     // non-owning; raymarch + agreement only
    float                  ground_y = 0.0f;
    bool                   has_ground = false;
    // Analytic background ground candidates (S7a Task R6, SR-17) -- empty for
    // a hand-built RenderScene (only scene_from_world() populates it) and
    // for a world with no standalone ground plane. Never consulted by
    // has_ground/ground_y's OLDER, unrelated purpose (the overlay grid's own
    // best-effort +Y-identity-plane heuristic, scene.cpp's ground_plane_y());
    // this is the raster background pass's own general, transform-aware list.
    std::vector<GroundPlane> ground_planes;
    // The names DrawItem::object_label/part_label and GroundPlane::label
    // index, each once (intern_label()). Segmentation colours by name.
    std::vector<std::string> labels;
    // The sun's own shadow map (S7a Task R7), built ONCE from `statics` alone
    // at scene-build time and reused every frame -- raster_cpu.cpp's render()
    // never rebuilds this; it only re-rasterises `dynamics` into a per-frame
    // COPY of it (Step 3). std::nullopt for a hand-built RenderScene that
    // never calls build_static_shadow_map() (every existing fixture in this
    // corpus, until a test opts in) and, per scene_from_world()'s own
    // contract below, for a world with no static geometry at all -- either
    // way, RenderOptions::shadows has nothing to sample against and render()
    // treats every pixel as unshadowed, identically to shadows being off.
    std::optional<ShadowMap> static_shadow;
    // Fields drawn as camera channels (render/field_layer.hpp). The caller
    // samples each field and fills these; the raster modes draw them, and the
    // ray-march mode does not. Empty unless a caller adds one.
    std::vector<FieldLayer> field_layers;
    // Published flow volumes and their transfer functions
    // (render/flow_render.hpp). The raster modes composite them after the
    // field layers and before the overlays; the ray-march mode does not, as
    // with field layers. GL marches one per frame and refuses a second, and
    // refuses one while its flow programs compile (flow_ready()). Empty
    // unless a caller adds one.
    std::vector<FlowLayer> flow_layers;
    // Streamlines and tracers, coloured by the caller (render/flow_lines.hpp).
    // The raster modes draw them after the flow layers, depth-tested and
    // unlit, and GL in its pass; the ray-march mode does not. Empty unless a
    // caller adds them.
    std::vector<FlowPolyline> flow_polylines;
    // World-anchored constant-pixel sprites (render/sprites.hpp; D182 S3): drawn after the flow polylines, in submission order, clipped to the
    // frame; the ray-march mode does not draw them. Empty unless a caller adds them.
    std::vector<WorldSprite> sprites;
    std::vector<HudElement> hud;  // H1: the screen-space draw list (hud.hpp), after the world overlays
    FlowPoints flow_points;
    // How the polylines are drawn: the one-pixel line unless a width is set (render/flow_lines.hpp's
    // FlowLineStyle). Off by default, so no pinned frame changes.
    FlowLineStyle flow_line_style;
    // Surface colouring by a flow quantity (render/flow_field.hpp): the
    // raster modes apply it after the meshes and CSG, and GL in their passes;
    // the ray-march mode does not. Unset unless a caller sets it.
    std::optional<FlowSurfaceColouring> flow_surface_colouring;
    // SP-4: the image the items with planar_textured draw (render/planar_texture.hpp). render() refuses a malformed one, and an item that asks for it when there is none.
    std::optional<PlanarTexture> planar_texture;
    // CSG subtrees, which shaded and velocity modes ray-march per pixel
    // within their bounds (RS3). Empty for a hand-built RenderScene; only
    // scene_from_world() fills it, one entry per CSG root.
    std::vector<CsgSubtree> csg_subtrees;
    // What scene_from_world() could not build faithfully, one sentence each,
    // for the caller to show (L6). Today: a CSG wall thinner than about two
    // mesh cells, whose mesh has holes there (render/csg_mesh.hpp). Shaded
    // frames march it whole; wireframe and its sun shadow show the holes.
    std::vector<std::string> warnings;
};

// Builds a RenderScene from a validated WorldDesc plus its already-resolved
// visual meshes.
//
// PRECONDITION: `world` has already passed validate_world_desc() -- true of
// anything WorldBuilder::build() or world_from_yaml() produced. This is a
// presentation-layer builder, not a second validator, and never fails on a
// well-formed WorldDesc; it returns Result<RenderScene> for the same reason
// validate_target() does (a stable seam for a future real failure mode),
// not because today's implementation has one.
//
// `sdf` in the result points at `world.sdf`: the returned RenderScene must
// not outlive `world`.
//
// `static_shadow` (S7a Task R7): populated via build_static_shadow_map()
// whenever `statics` ends up non-empty (props count too -- any real geometry
// the sun could cast a shadow FROM), left std::nullopt otherwise (an empty
// world has nothing to build a meaningful shadow map from).
[[nodiscard]] Result<RenderScene> scene_from_world(const WorldDesc& world,
                                                    std::span<const NamedMesh> resolved_meshes);

// Object names for scene_from_world()'s items (N13; Interface's request):
// `nodes` aligned with world.sdf.nodes, `props` with world.props. A
// union-primitive leaf's item takes its node's name, a CSG root's item its
// ROOT node's, a standalone plane's mesh item and analytic ground both its
// node's. Empty spans give the defaults: "sdf node <i>", "ground" for a
// plane, "prop <i>: <mesh_ref>". A span of the wrong length, or an empty
// name, is refused by name.
struct SceneLabels {
    std::span<const std::string> nodes;
    std::span<const std::string> props;
};
[[nodiscard]] Result<RenderScene> scene_from_world(const WorldDesc& world, std::span<const NamedMesh> resolved_meshes,
                                                    const SceneLabels& labels);

// The see-through items of `scene` in the order they are drawn, as indices into statics followed by dynamics (an
// index below statics.size() is statics[i], else dynamics[i - statics.size()]): FARTHER FIRST by the view depth of
// the centre of each item's mesh's local bounding box, taken through local_to_world, as dot(centre - eye, forward)
// in double; ties by that index. A centre behind the eye keeps its (negative) key, no special case. An item with no
// mesh to draw is left out. Both backends draw in this order. A pure function of its inputs.
[[nodiscard]] std::vector<uint32_t> see_through_order(const RenderScene& scene, const Camera& camera);

// `name`'s index in scene.labels, appended if it is not there yet.
[[nodiscard]] uint32_t intern_label(RenderScene& scene, std::string_view name);

// Rebuilds `scene.dynamics` from `bodies`, one DrawItem per pose, in order,
// each labelled by its pose's object_label or "body <i>" (interned into
// scene.labels). Never touches `scene.statics`, `scene.meshes`, or anything
// else in `scene`.
void update_dynamics(RenderScene& scene, std::span<const BodyPose> bodies);

}  // namespace spade::render
