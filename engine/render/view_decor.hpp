// view_decor.hpp -- the world-mode decor as screen-pixel segments: an XYZ compass and a selection box (BLD-403, BLD-308; docs/design/rendering/plans/2026-12-01-world-mode-decor.md).
// Pure functions of a camera and a view size, display-free, + - * / and sqrt (tan32 for the field of view, as pick_at): the editor draws what they return, in the convention of its gizmo_lines (GizmoLine: the
// view's pixels, +y down) and colours it by `axis`. Nothing here draws, picks or keeps state.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/target.hpp"

namespace spade::render {

// A segment in the view's pixels (+y down). `axis` is 0 to 2 for x, y, z (the numbering ui::axis_colour takes) and 3 for neutral (the selection box).
struct DecorLine {
    glm::vec2 a{0.0f};
    glm::vec2 b{0.0f};
    int axis = 0;
};

// Where the world point `p` falls in a `width` x `height` view of `camera`, in CONTINUOUS pixels (the left edge of the first pixel is 0, as pick_at takes them: project_to_view then pick_at's ray through
// the result passes through `p`); none when `p` is at or behind the camera plane. A zero view size is refused by name.
[[nodiscard]] Result<std::optional<glm::vec2>> project_to_view(const Camera& camera, const glm::vec3& p, uint32_t width, uint32_t height);

struct CompassStyle {
    float margin_px = 48.0f;  // the anchor's distance in from the view's left and bottom edges
    float length_px = 32.0f;  // an axis' full length on screen, when it lies in the view plane
    float ui_scale = 1.0f;    // the H3 rule: margin, length and the label's offset all scale by it
};

// One axis per entry, x then y then z. The compass shows the camera's ROTATION only (its position never enters): each world axis, turned into the camera frame, is drawn from the anchor as
// (right, up) of its camera-frame direction times `length_px * ui_scale`, so an axis along the line of sight collapses to a point (a == b). `label_at` is where the host puts the letter, just past the tip
// (10 px along the axis, or up and to the right of a collapsed axis).
struct Compass {
    std::array<DecorLine, 3> axes{};
    std::array<glm::vec2, 3> label_at{};
};
[[nodiscard]] Result<Compass> compass_lines(const Camera& camera, uint32_t width, uint32_t height, const CompassStyle& style = {});

// A box to surround: its centre, its half extents on each side, and its turn (an axis-aligned box is the identity turn).
struct ViewBox {
    glm::vec3 centre{0.0f};
    glm::vec3 half{0.5f};
    glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
};

// The box's 12 edges, projected, in a fixed order (the four edges along local x, then y, then z, each by the corner signs, low to high), each CUT at the camera's near plane where it crosses it (an edge wholly in
// front of the near plane is kept, wholly behind it is dropped), `axis` 3. The host clips to its view. A half extent that is not finite and above 0, a non-finite centre, a zero orientation and a zero view size are
// refused by name ("selection_box <field>: ...").
[[nodiscard]] Result<std::vector<DecorLine>> selection_box_lines(const Camera& camera, uint32_t width, uint32_t height, const ViewBox& box);

}  // namespace spade::render
