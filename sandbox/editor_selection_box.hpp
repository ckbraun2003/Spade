// The selection's wire box in the viewport (BLD-308 selection_box), display-free. The editor's OpenGL path does not draw the renderer's
// overlays (render_gap.hpp: "GL does not draw: shadows, overlays"), and the overlay box the CPU path draws is the scene's bounds, an
// axis-aligned box (a sphere's worth around a turned asset). This is the same box as the viewport's own lines, like the gizmo and the
// contact shape: the asset's collider extent at its scale, TURNED as the asset is turned, projected by Rendering's selection_box_lines
// (docs/design/rendering/plans/2026-12-01-world-mode-decor.md) into the view's pixels.
//
// An asset has a box; a vehicle's contact shape has its own wireframe (editor_shapes.hpp); a group's box (the union of its members)
// comes with the group editing (BLD-305), when Core's groups are on master.

#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

#include <glm/glm.hpp>

#include "editor_gizmo.hpp"
#include "editor_panels.hpp"
#include "editor_workspace.hpp"
#include "render/view_decor.hpp"
#include "scene/scene_file.hpp"

namespace spade::sandbox::editor {

// A GizmoLine's axis for the selection's box (ui_theme.hpp's axis_colour: 0-2 the gizmo's axes, 3 an airflow region's box, 4 a contact
// shape, 5 this): a warm yellow, so the selection reads against the cyan and grey boxes.
inline constexpr int kSelectionLine = 5;

// A side that is flat (a plate, a zero extent) gets this half extent, in metres, so the renderer is not asked for a zero-sized box.
inline constexpr float kMinSelectionHalf = 0.05f;

// The selected asset's box: its collider's half extents (a unit box when the collider is not one primitive), times its scale, at least
// kMinSelectionHalf on every side, at its position and turn. Nothing selected, a scene or world, a vehicle, or a name the scene lacks:
// no box.
[[nodiscard]] inline std::optional<render::ViewBox> selection_view_box(const scene::SceneDesc& scene, const Selection& selection) {
    if (selection.kind != Selection::Kind::object) return std::nullopt;
    const scene::SceneAsset* a = EditorWorkspace::find_asset(scene, selection.name);
    if (a == nullptr) return std::nullopt;
    glm::vec3 half = detail::asset_half_extents(*a) * a->pose.scale;
    half = glm::max(half, glm::vec3(kMinSelectionHalf));
    return render::ViewBox{a->pose.position, half, a->pose.rotation};
}

// The box's edges as the viewport draws them, in a view of `width` x `height` pixels: up to 12 lines, each cut at the camera's near
// plane. Empty when there is no box, or when the renderer refuses it (a non-finite pose: nothing is drawn rather than a wrong box).
[[nodiscard]] inline std::vector<GizmoLine> selection_box_lines(const scene::SceneDesc& scene, const Selection& selection,
                                                               const render::Camera& cam, uint32_t width, uint32_t height) {
    const std::optional<render::ViewBox> box = selection_view_box(scene, selection);
    if (!box) return {};
    const Result<std::vector<render::DecorLine>> edges = render::selection_box_lines(cam, width, height, *box);
    if (!edges) return {};
    std::vector<GizmoLine> lines;
    lines.reserve(edges->size());
    for (const render::DecorLine& e : *edges) lines.push_back(GizmoLine{e.a, e.b, kSelectionLine, false});
    return lines;
}

}  // namespace spade::sandbox::editor
