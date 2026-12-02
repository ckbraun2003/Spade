// The editor's gizmo: the shared header (engine/editing/gizmo.hpp, spade::editing, also KAT's) under the names the
// sandbox uses, and its four camera-taking calls over render::Camera. The camera is the only thing the shared header
// does not know of the renderer; gizmo_camera() carries it across.

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include <glm/glm.hpp>

#include "editing/gizmo.hpp"
#include "render/target.hpp"

namespace spade::sandbox::editor {

using editing::GizmoCamera;
using editing::GizmoDrag;
using editing::GizmoHandle;
using editing::GizmoLine;
using editing::GizmoPose;
using editing::GizmoTool;
using editing::Snap;
using editing::kEdgeOn;
using editing::kGizmoViewFraction;
using editing::kHandleTolerance;
using editing::kMinGizmoScale;

[[nodiscard]] inline GizmoCamera gizmo_camera(const render::Camera& cam) noexcept {
    return GizmoCamera{cam.position, cam.orientation, cam.fov_y_radians, cam.near_plane};
}

[[nodiscard]] inline std::optional<glm::vec2> project(const render::Camera& cam, glm::vec3 p, uint32_t width,
                                                      uint32_t height) noexcept {
    return editing::project(gizmo_camera(cam), p, width, height);
}

[[nodiscard]] inline float gizmo_size(const render::Camera& cam, glm::vec3 centre) noexcept {
    return editing::gizmo_size(gizmo_camera(cam), centre);
}

[[nodiscard]] inline GizmoHandle gizmo_hit(GizmoTool tool, const render::Camera& cam, glm::vec3 centre,
                                           glm::vec3 origin, glm::vec3 direction) noexcept {
    return editing::gizmo_hit(tool, gizmo_camera(cam), centre, origin, direction);
}

[[nodiscard]] inline std::vector<GizmoLine> gizmo_lines(GizmoTool tool, const render::Camera& cam, uint32_t width,
                                                        uint32_t height, glm::vec3 centre, GizmoHandle hot) {
    return editing::gizmo_lines(tool, gizmo_camera(cam), width, height, centre, hot);
}

}  // namespace spade::sandbox::editor
