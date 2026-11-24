// ---------------------------------------------------------------------------
// hud.hpp -- H1 (the lead's plan, 2026-11-24; KAT's drawing spec P4): a screen-space draw list. A HudElement is a list of the sprite shapes (sprites.hpp) whose
// origin is one of the frame's six anchors plus an offset in logical px, so the CPU reference and the GL renderer draw it through the same machinery. It
// draws after the scene and the world overlays, in list order. Each element carries a layer 0 to 31 and a slot mask; RenderOptions::layer_mask (one render
// call is one camera slot) decides which layers draw, layer 0 being the ground grid. Nothing here knows a host's names.
// These are STUBS: the tests are written first and fail.
// ---------------------------------------------------------------------------
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include <glm/glm.hpp>

#include "core/error.hpp"
#include "render/sprites.hpp"

namespace spade::render {

enum class HudAnchor : uint8_t { top_left, top_centre, top_right, bottom_left, bottom_centre, bottom_right };

struct HudElement {
    HudAnchor anchor = HudAnchor::top_left;
    glm::vec2 offset{0.0f};         // logical px from the anchor, x right, y down, times RenderOptions::ui_scale
    uint32_t layer = 1u;            // 0 to 31; layer 0 is the ground grid's
    uint32_t slots = 1u;            // a mask of RenderOptions::slot values; slot 0 only by default
    std::vector<SpriteShape> shapes;  // 1 to kMaxSpriteShapes, drawn in this order, px offsets from the anchor point
};

inline constexpr size_t kMaxHudElements = 4096;

[[nodiscard]] inline Result<void> validate_hud(std::span<const HudElement>) { return {}; }

// The anchor's point in frame px for a width x height frame: the frame's corner or edge middle, plus offset x ui_scale.
[[nodiscard]] inline glm::dvec2 hud_anchor_point(HudAnchor, glm::vec2, uint32_t, uint32_t, float) { return glm::dvec2(0.0); }

// Tick marks, as line shapes. A segment's ticks: `count` marks (2 or more) evenly spaced from `from` to `to` inclusive, each `length_px` long, centred on the segment, perpendicular to it.
[[nodiscard]] inline std::vector<SpriteShape> make_hud_ticks(glm::vec2, glm::vec2, uint32_t, float, SpriteColour, float) { return {}; }
// A circle's ticks: `count` marks over `span_deg` from `start_deg` (0 = 3 o'clock, positive = counter-clockwise as the viewer sees it), each from radius to radius + length_px outward.
[[nodiscard]] inline std::vector<SpriteShape> make_hud_arc_ticks(glm::vec2, float, float, float, uint32_t, float, SpriteColour, float) { return {}; }
// A polyline as connected line shapes with round caps (one colour; per-point colour is the trails', H4).
[[nodiscard]] inline std::vector<SpriteShape> make_hud_polyline(std::span<const glm::vec2>, SpriteColour, float) { return {}; }

}  // namespace spade::render
