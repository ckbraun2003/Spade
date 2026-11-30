#pragma once
// ---------------------------------------------------------------------------
// pick.hpp -- pick_at: what is under a pixel of a view, answered with one CPU ray against the scene and no render (KAT editor item 1; the builder spec's picking row).
//
// A ray through the pixel (x, y) of a `width` x `height` view of `camera`, traced on the RayScene. The camera is the render::Camera the GL view and the CPU raster use:
// orientation local->world, forward = orientation * (0, 0, -1), +x right, +y up in camera space, fov_y vertical, aspect = width / height. The pixel is the raster's own:
// (x, y) is CONTINUOUS, framebuffer pixels, origin at the top-left CORNER, y DOWN, so (0.5, 0.5) is the top-left pixel's centre and an editor passes its viewport-relative
// mouse position straight through (framebuffer pixels, not logical points). The ray starts at the camera position and counts hits from camera.near_plane to
// camera.far_plane, so a pick agrees with what the picture shows. The ray is the CPU raster's own (tan32, no libm, SR-14).
//
// The answer is the RayHit unchanged: a MISS is `kind == RayHitKind::none`, which is what callers test; never read t for it (a hit has t >= near_plane > 0 anyway). `label`
// is an index into RenderScene::labels (names): the asset's scene name when the host passed it in scene_from_world's SceneLabels; `sdf_label` is the host label of the CSG
// leaf that owns the surface. The ground answers kind ground with item == kNoMesh.
//
// A pixel outside [0, width) x [0, height), a NaN or infinite pixel, a zero view size, and a camera that cannot be one (fov_y outside (0, pi), near_plane not above 0,
// far_plane not above near_plane, a non-finite position or orientation) are refused by name ("pick_at <field>: ..."), never a silent miss.
//
// `layer_mask` follows the layer rule of layer_gate.hpp for whatever carries a layer. At this slice NOTHING in a RayScene does: mesh draw items have no layer yet (the prop
// layer slice adds it), so every item is unlayered and always pickable, which is also what the draw does, so you pick what you see. The parameter is here so the call does not change when
// the layer lands. Deterministic: the same scene, camera, pixel and mask give the same bits; equal-distance hits break by the build's own order (RayScene's `id`).
// ---------------------------------------------------------------------------

#include <cstdint>

#include "core/error.hpp"
#include "render/ray_scene.hpp"
#include "render/target.hpp"

namespace spade::render {

[[nodiscard]] Result<RayHit> pick_at(const RayScene& rays, const Camera& camera, uint32_t width, uint32_t height, double x, double y, uint32_t layer_mask);

}  // namespace spade::render
