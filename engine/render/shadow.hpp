#pragma once

// ---------------------------------------------------------------------------
// shadow -- a single-sun, depth-only shadow map (S7a Task R7). Adds the one
// missing depth cue in the renderer: materials, directional lighting, a sky
// gradient and an infinite analytic ground (Tasks R1-R6) all landed with
// nothing casting a shadow, so an object and its receiver read as
// unrelated -- floating -- rather than sitting in the same lit space.
//
// FORWARD DECLARATIONS, NOT AN INCLUDE OF scene.hpp: this header is included
// FROM scene.hpp (RenderScene::static_shadow, this task's own field), so it
// must not include scene.hpp back -- that would be a cycle. RenderScene,
// MeshData and DrawItem are only ever taken here by const reference/span,
// neither of which needs a complete type at a DECLARATION -- shadow.cpp,
// which actually reads their members, includes scene.hpp for the complete
// definitions.
//
// ORTHOGRAPHIC, FITTED TO scene.bounds (ruling SR-17): the sun is a
// directional (parallel-ray) light, so its shadow camera is an orthographic
// projection, not a perspective one -- no near/far clip, no perspective
// divide, and the world-to-shadow-space map below is a single AFFINE
// transform. Fitted to `scene.bounds` means the analytic background ground
// (SR-17's own infinite plane, drawn past scene.bounds) is UNSHADOWED beyond
// that box -- accepted and expected, not a bug: shadows fall near the
// objects casting them, which are inside bounds, and extending the shadow
// frustum to cover an infinite plane is explicitly out of this task's scope.
//
// SR-14 (no libm transcendental on an engine/golden-test-feeding path): the
// light-space basis below is built EXCLUSIVELY from cross/dot/normalize
// (IEEE-mandated arithmetic plus a correctly-rounded sqrt) -- zero
// trigonometry, deliberately, in exactly the place a stray trig call is
// tempting (an orthonormal basis from a direction vector).
// ---------------------------------------------------------------------------

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include "core/error.hpp"

namespace spade::render {

struct RenderScene;
struct MeshData;
struct DrawItem;

// Sentinel: a texel no caster's silhouette has ever covered. Chosen so ANY
// real light-space z (however far from the sun) reads as "an occluder closer
// than this was never found" -- sample_shadow()'s own check below, and GL's
// port of it, are the only places this value is compared against. Spelled as
// the IEEE-754 float32 bit pattern for -FLT_MAX so this header does not need
// <cfloat>/<limits> for a single constant.
inline constexpr float kNoOccluder = -3.402823466e+38f;

// sample_shadow()'s depth bias, in light-clip z (world metres along the sun).
// A point is shadowed when its surface's depth at the texel centre is below
// the occluder's by more than this. The slope a texel spans is taken by the
// receiver plane (sample_shadow()), so this only covers what that can't: a
// marched surface against its cruder shadow mesh, and rounding. Too large, a
// caster's shadow detaches from its own base (peter-panning). TUNED against
// tests/test_render_shadow.cpp's fixtures (casters and receivers a few world
// units apart, shadow-map texel footprints on that same scale) -- NOT the
// same constant as raster_cpu.hpp's kOverlayDepthBias, which biases a
// different quantity (a screen-space invDepth) to fix a different failure
// mode. Public so GL's port of sample_shadow() applies the same value.
inline constexpr float kShadowDepthBias = 0.05f;

// A depth-only, orthographic shadow map rasterised from the sun's own
// viewpoint. `depth` is `size*size` texels, row-major, each holding the
// LARGEST light-space distance-toward-the-sun (see `light_view_proj`'s own
// comment below) any rasterised caster triangle covered there -- i.e. the
// surface CLOSEST to the sun at that texel, which is exactly what a receiver
// farther from the sun at the SAME texel is occluded BY. A texel `depth`
// still holds kNoOccluder was never covered by any caster, and
// sample_shadow() reads that as unconditionally lit.
//
// `light_view_proj` maps a WORLD-space point p (as glm::vec4(p, 1.0f)) to
// (x_ndc, y_ndc, light_z, 1.0f): x_ndc/y_ndc in [-1, 1] index this map's
// texels (the SAME formula build_static_shadow_map/rasterize_shadow_casters
// use to RASTERISE into `depth` and sample_shadow() uses to QUERY it -- one
// shared matrix is what makes build and sample agree, the same "one function,
// two call sites, same inputs" discipline transform_normal() already
// established in scene.hpp for the R6 seam); light_z is the SAME light-space
// distance-toward-the-sun `depth` stores. Built once, from `scene.bounds` and
// `scene.lighting.sun_direction` alone -- STATIC in the sense that it never
// depends on scene.dynamics (Step 3: dynamics are folded into a per-frame
// COPY of this map, by a second rasterize_shadow_casters() call, never into
// this cached one).
struct ShadowMap {
    std::vector<float> depth;
    uint32_t size = 1024;
    glm::mat4 light_view_proj{1.0f};
    // What sample_shadow() takes off the receiver's depth before comparing: kShadowDepthBias for the world-fitted
    // map, kFocusShadowDepthBias for a focus map, whose texels are millimetres, not decimetres.
    float depth_bias = kShadowDepthBias;
};

// A focus map's depth bias: its texels are about a thousand times finer, so a tenth of a texel-slope's worth is left
// for a marched surface against its cruder shadow mesh and for rounding, and a caster's own parts still shadow each
// other (0.05 m would erase a 30 cm drone's). Tuned against a mesh drone render (rendering/soft-shadows).
inline constexpr float kFocusShadowDepthBias = 0.005f;

// The size of one texel of `map` in metres: the larger of its two axes' (the coarser, the one a shadow edge is
// limited by).
[[nodiscard]] float shadow_texel_metres(const ShadowMap& map);

// The extra bias, in metres, a filter tap away from the point's own texel carries on `map` (a texel's metres):
// a tap there may read a neighbouring face of the same body. sample_shadow() applies it; GL's port is given it.
[[nodiscard]] float shadow_tap_slack(const ShadowMap& map);

// The map the DYNAMIC casters get of their own. The sun is orthographic, so a receiver anywhere is shadowed by a
// dynamic body exactly when its light-space (x, y) falls inside that body's light-space footprint: this map is
// fitted to the union of the dynamic items' footprints (padded by what a filter of `filter_texels` reads) and
// holds nothing else. Its texels are the footprint over `size`, millimetres for a drone however large the world.
// Unlike the static map it is fitted to the bodies, not scene.bounds, so a body past the world's bounds still casts
// (ruling L42, closing M6); statics stay as SR-17 says. Rebuilt every frame by render(); `scene.statics` is never
// read. Returns nullopt when there is nothing to cast, or when the bodies are so spread out that this map's texels
// would be no finer than `statics`' (then the caller folds the dynamics into a copy of the static map, as before,
// and the result is never worse than that).
// `scratch`, when given, lends its capacity to the map's depth buffer (render() reclaims it after the frame).
// fit_focus_shadow_map() is the same map's frame without its depth: `size`, `light_view_proj` and `depth_bias`, with
// `depth` left empty and nothing rasterised, and the same answer for "no map". GL fits its focus map with it and
// draws the casters itself, so the two paths share one fit.
//
// The fit skips the bodies that cannot move the footprint (L74b): each item's light-space extent is bounded from its
// mesh's bounding box and ball (a margin 10x the rounding of the transform added), and only an item whose bound
// reaches past the extremes found so far has its vertices transformed. The answer is BYTE-IDENTICAL to
// fit_focus_shadow_map_exhaustive()'s, which transforms every vertex of every item: the extremes are a min and a max,
// so a skipped item's every vertex lies strictly inside what the others set. A non-finite pose, mesh or bound takes the
// exhaustive path. `stats`, when given, says how many vertices each way would transform and did.
struct FocusFitStats {
    uint64_t vertices_total = 0;        // the vertices of every item the fit considers (the exhaustive fit's count)
    uint64_t vertices_transformed = 0;  // the vertices this fit transformed
};
[[nodiscard]] std::optional<ShadowMap> fit_focus_shadow_map(const RenderScene& scene, uint32_t size,
                                                            float filter_texels, const ShadowMap& statics,
                                                            FocusFitStats* stats = nullptr, uint32_t layer_mask = 0xFFFFFFFFu);
// The original fit, every vertex of every item: the reference the skip fit is held to (tests), never faster.
[[nodiscard]] std::optional<ShadowMap> fit_focus_shadow_map_exhaustive(const RenderScene& scene, uint32_t size,
                                                                       float filter_texels, const ShadowMap& statics,
                                                                       uint32_t layer_mask = 0xFFFFFFFFu);
[[nodiscard]] std::optional<ShadowMap> build_focus_shadow_map(const RenderScene& scene, uint32_t size,
                                                              float filter_texels, const ShadowMap& statics,
                                                              std::vector<float>* scratch = nullptr,
                                                              uint32_t layer_mask = 0xFFFFFFFFu);

// What one pixel's sun term is tested against: the world-fitted map and, when the dynamic casters have a map of
// their own, that one. The occluders are independent, so a point is lit by the product of the two.
struct ShadowSet {
    const ShadowMap* statics = nullptr;  // the world-fitted map, or the folded copy of it (dynamics folded in)
    const ShadowMap* focus = nullptr;    // the dynamic casters' own map, or null
    float filter_texels = 0.0f;          // RenderOptions::shadow_filter_texels

    [[nodiscard]] float sample(const glm::vec3& world_pos, const glm::vec3& normal) const;
};

// Builds a shadow map fitted to `scene.bounds`, rasterising `scene.statics`
// ONLY (never scene.dynamics -- Step 3's own split: a SEPARATE
// rasterize_shadow_casters() call folds dynamics into a per-frame copy of
// this result). Deterministic: iterates scene.statics/each mesh's triangles
// in their own fixed, existing order, no RNG/wall clock/unordered iteration.
//
// Errors: none of this function's own steps can fail today for a validated
// scene (light-basis construction is total for any non-zero sun_direction,
// which scene_from_world()'s own glm::normalize() call already guarantees
// upstream) -- Result<...> is this program's own stable-seam convention
// (scene.hpp's identical note on scene_from_world()), not a real failure
// mode yet.
//
// `layer_mask` (the prop layer): a layered static whose layer the mask hides is not rasterised (the default, every bit, rasterises all, as before).
[[nodiscard]] Result<ShadowMap> build_static_shadow_map(const RenderScene& scene, uint32_t size = 1024, uint32_t layer_mask = 0xFFFFFFFFu);

// A diagnostic for tests (the prop layer slice, PL3c): how many static shadow maps this process has built, by build_static_shadow_map and by render()'s masked-frame rebuild. It
// changes no output. A frame that hides no static caster must not move it (it reads the cached map); one that hides a layered static caster moves it by one.
[[nodiscard]] uint64_t static_shadow_build_count() noexcept;

// Depth-only rasterises `items` (each entry's MeshData looked up via
// `item.mesh_index` into `meshes`, transformed by `item.local_to_world`, the
// SAME lookup/transform convention as raster_cpu.cpp's own draw_mesh_item)
// into `map.depth` IN PLACE, via `map.light_view_proj`. This is the exact
// mechanism build_static_shadow_map uses internally for scene.statics,
// exposed here so raster_cpu.cpp's render() can call it a SECOND time, once
// per frame, on a COPY of the cached static map, to fold in scene.dynamics
// (Step 3). Only ever RAISES a texel's stored occluder (the same "closer
// wins" comparison build_static_shadow_map's own triangle fill uses) --
// calling this on a map build_static_shadow_map already populated only ever
// adds occluders on top, never erases one the static pass found.
void rasterize_shadow_casters(std::span<const MeshData> meshes, std::span<const DrawItem> items, ShadowMap& map, uint32_t layer_mask = 0xFFFFFFFFu);

// SR-24: the per-pixel occlusion test. `world_pos` MUST already be the
// perspective-correct-interpolated world position at the point being shaded
// -- raster_cpu.cpp's own worldPos*invDepth-then-divide-by-invDepth, never a
// screen-space-affine barycentric lerp of a triangle's three vertex
// positions (see this task's own report for why that distinction is
// load-bearing at the scale of a single tessellated ground triangle).
//
// Returns 1.0f (unoccluded) when `world_pos` falls outside the map's own
// ortho footprint (ruling SR-17: unshadowed past scene.bounds, by design) or
// when no caster was ever rasterised at that texel; 0.0f when a closer-to-
// the-sun occluder was found there. With `filter_texels` 0, never a value in
// between: a single texel sample, no filtering. With a width above 0 it is the
// area-weighted box of that many texels about the point (bilinear at 1): each
// texel the box overlaps is tested on its own, against ITS OWN receiver plane
// (below), and weighted by its overlap, the taps visited rows first in a fixed
// order. A fraction in [0, 1]; away from an edge it is exactly 0 or 1.
//
// RECEIVER PLANE (Kat's sawtooth, 2026-10-28): the occluder a texel holds is
// the casters' depth at the texel's CENTRE. This point's surface -- the plane
// through `world_pos` with unit normal `normal`, either sign -- is carried to
// that centre too, and the depth it has there may LIFT the point toward the
// sun, never sink it. Comparing the point's own depth alone was off by up to
// 0.71 texel x tan(normal-to-sun angle): on a world as wide as VQ1's (~160 m,
// ~15 cm texels) a lit face steep to the sun shadowed itself in bands. So this
// is a slope-scaled bias exactly as large as each texel needs: on a planar
// receiver (a face, the ground) only the fixed kShadowDepthBias is left, as
// at a contact. Never sinking keeps a plane carried past a concave corner (a
// lit face's foot on lit ground) from going under the other surface and
// darkening a seam a texel wide. A mesh passes its triangle's own normal, a
// marched surface its gradient, the ground its plane's.
//
// Ruling SR-25 (fix round 1, correcting SR-24's own original wording): the
// caller applies this result to the SUN term only -- ambient is never
// shadowed (raster_cpu.cpp's own apply_shadow()). This function itself is
// unchanged by that ruling (it has always returned a pure occlusion fact,
// never a colour), but a reader following the trail from this function to
// its callers should not assume the returned factor multiplies a whole
// shaded colour the way an early version of this task did.
//
// KNOWN, ACCEPTED LIMITATION (M6, R7 fix round 1, deliberately NOT fixed
// here): this map is fitted to `scene.bounds` ONCE, from `scene.statics`
// plus that bounds box, at build time (Step 3's own split). A DYNAMIC body
// that flies outside `scene.bounds` silently stops casting a shadow at all
// (its shadow-casting triangles rasterise to texels outside the map's own
// [-1, 1] footprint and are simply never recorded, exactly like the
// "outside the footprint" case above) -- a normal, expected state for this
// product (a drone leaving the authored world bounds), not a crash or a
// wrong answer, but a real loss of shadow fidelity the caller has no way to
// detect from this call alone. Fitting the light frustum to the union of
// `scene.bounds` and live dynamics would fix it but would invalidate the
// static-map caching this task exists to establish (the frustum would then
// have to be rebuilt every frame the moment any dynamic left the box) --
// that trade is intentionally left for CK-② to weigh against real frames,
// not decided unilaterally in a fix round.
[[nodiscard]] float sample_shadow(const ShadowMap& map, const glm::vec3& world_pos, const glm::vec3& normal,
                                  float filter_texels = 0.0f);

// sample_shadow() without the filtered lookup's early-out ("no tap is nearer than the point": lit, without the plane
// arithmetic). The early-out is exact, so this returns the same float bit for bit; it exists so a test can hold it to
// that (tests/test_render_shadow_soft.cpp), and costs what the lookup cost before the early-out.
[[nodiscard]] float sample_shadow_without_early_out(const ShadowMap& map, const glm::vec3& world_pos,
                                                    const glm::vec3& normal, float filter_texels);

}  // namespace spade::render
