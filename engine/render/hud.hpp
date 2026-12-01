// ---------------------------------------------------------------------------
// hud.hpp -- H1 (the lead's plan, 2026-11-24; KAT's drawing spec P4): a screen-space draw list. A HudElement is a list of the sprite shapes (sprites.hpp) whose
// origin is one of the frame's six anchors plus an offset in logical px, so the CPU reference and the GL renderer draw it through the same machinery. It
// draws after the scene and the world overlays, in list order. Each element carries a layer 0 to 31 and a slot mask; RenderOptions::layer_mask (one render
// call is one camera slot) decides which layers draw, layer 0 being the ground grid. Nothing here knows a host's names.
// ---------------------------------------------------------------------------
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "core/error.hpp"
#include "core/fp32_math.hpp"
#include "render/sprites.hpp"

namespace spade::render {

enum class HudAnchor : uint8_t { top_left, top_centre, top_right, bottom_left, bottom_centre, bottom_right };

// H3: a clip box in the element's own px, x right, y down, from the anchor point plus the offset, times ui_scale (the same frame as its shapes). Every shape of the element,
// glyph runs included, draws only where the pixel's centre is inside [x, x + w) x [y, y + h); inside, a pixel is exactly the unclipped element's. Every field is finite,
// w and h are above 0 and at most kMaxHudClipPx (refused by name, a hidden element too).
struct HudClip {
    float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f;
};

inline constexpr float kMaxHudClipPx = 16384.0f;

struct HudElement {
    HudAnchor anchor = HudAnchor::top_left;
    glm::vec2 offset{0.0f};         // logical px from the anchor, x right, y down, times RenderOptions::ui_scale
    uint32_t layer = 1u;            // 0 to 31; layer 0 is the ground grid's
    uint32_t slots = 1u;            // a mask of RenderOptions::slot values; slot 0 only by default
    std::vector<SpriteShape> shapes;  // 1 to kMaxSpriteShapes, drawn in this order, px offsets from the anchor point
    std::optional<HudClip> clip{};    // H3: unset = clipped to the frame only, as H1 draws
};

inline constexpr size_t kMaxHudElements = 4096;

// An element that cannot be drawn is refused BY NAME before any pixel is written, the same on both renderers: "hud[i].layer: ...", "hud[i].shapes[j]: ...".
[[nodiscard]] inline Result<void> validate_hud(std::span<const HudElement> elements) {
    const auto refuse = [](std::string why) { return Result<void>(std::unexpected(Error{Code::invalid_argument, std::move(why)})); };
    if (elements.size() > kMaxHudElements) {
        return refuse("hud: " + std::to_string(elements.size()) + " elements exceed the " + std::to_string(kMaxHudElements) + " one frame draws; draw fewer");
    }
    for (size_t i = 0; i < elements.size(); ++i) {
        const HudElement& e = elements[i];
        const std::string at = "hud[" + std::to_string(i) + "].";
        if (e.layer > 31u) return refuse(at + "layer: " + std::to_string(e.layer) + "; a layer is 0 to 31");
        if (static_cast<uint8_t>(e.anchor) > static_cast<uint8_t>(HudAnchor::bottom_right)) return refuse(at + "anchor: not one of the six anchors");
        if (!std::isfinite(e.offset.x) || !std::isfinite(e.offset.y)) return refuse(at + "offset: not finite");
        if (e.clip) {
            const HudClip& c = *e.clip;
            if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.w) || !std::isfinite(c.h)) return refuse(at + "clip: x, y, w and h must be finite");
            if (!(c.w > 0.0f) || !(c.h > 0.0f)) return refuse(at + "clip: w and h must be above 0, got " + std::to_string(c.w) + " x " + std::to_string(c.h));
            if (c.w > kMaxHudClipPx || c.h > kMaxHudClipPx) {
                return refuse(at + "clip: w and h are at most " + std::to_string(static_cast<int>(kMaxHudClipPx)) + " px, got " + std::to_string(c.w) + " x " + std::to_string(c.h));
            }
        }
        WorldSprite as_sprite;  // the shapes are a sprite's: one validation for both
        as_sprite.shapes = e.shapes;
        if (Result<void> valid = validate_sprite(as_sprite); !valid) return refuse(at + valid.error().context);
    }
    return {};
}

// The anchor's point in frame px for a width x height frame: the frame's corner or edge middle, plus offset x ui_scale.
[[nodiscard]] inline glm::dvec2 hud_anchor_point(HudAnchor anchor, glm::vec2 offset, uint32_t width, uint32_t height, float ui_scale) {
    const double w = static_cast<double>(width), h = static_cast<double>(height);
    double x = 0.0, y = 0.0;
    switch (anchor) {
        case HudAnchor::top_left: x = 0.0, y = 0.0; break;
        case HudAnchor::top_centre: x = 0.5 * w, y = 0.0; break;
        case HudAnchor::top_right: x = w, y = 0.0; break;
        case HudAnchor::bottom_left: x = 0.0, y = h; break;
        case HudAnchor::bottom_centre: x = 0.5 * w, y = h; break;
        case HudAnchor::bottom_right: x = w, y = h; break;
    }
    return glm::dvec2(x + static_cast<double>(offset.x) * static_cast<double>(ui_scale), y + static_cast<double>(offset.y) * static_cast<double>(ui_scale));
}

namespace detail {
[[nodiscard]] inline SpriteShape hud_line(glm::vec2 a, glm::vec2 b, SpriteColour colour, float stroke_px, SpriteCap cap) {
    SpriteShape s;
    s.kind = SpriteShapeKind::line;
    s.x0 = a.x;
    s.y0 = a.y;
    s.x1 = b.x;
    s.y1 = b.y;
    s.stroke = colour;
    s.stroke_px = stroke_px;
    s.cap = cap;
    return s;
}
}  // namespace detail

// Tick marks, as line shapes. A segment's ticks: `count` marks (2 or more) evenly spaced from `from` to `to` inclusive, each `length_px` long, centred on the segment, perpendicular to it.
[[nodiscard]] inline std::vector<SpriteShape> make_hud_ticks(glm::vec2 from, glm::vec2 to, uint32_t count, float length_px, SpriteColour colour, float stroke_px) {
    std::vector<SpriteShape> out;
    if (count < 2u) return out;
    const glm::vec2 d = to - from;
    const float len = std::sqrt(d.x * d.x + d.y * d.y);
    const glm::vec2 n = len > 1.0e-6f ? glm::vec2(-d.y, d.x) / len : glm::vec2(0.0f, 1.0f);
    for (uint32_t i = 0; i < count; ++i) {
        const glm::vec2 p = from + d * (static_cast<float>(i) / static_cast<float>(count - 1u));
        out.push_back(detail::hud_line(p - n * (0.5f * length_px), p + n * (0.5f * length_px), colour, stroke_px, SpriteCap::flat));
    }
    return out;
}

// A circle's ticks: `count` marks over `span_deg` from `start_deg` (0 = 3 o'clock, positive = counter-clockwise as the viewer sees it), each from radius to radius + length_px outward.
[[nodiscard]] inline std::vector<SpriteShape> make_hud_arc_ticks(glm::vec2 centre, float radius, float start_deg, float span_deg, uint32_t count, float length_px, SpriteColour colour, float stroke_px) {
    std::vector<SpriteShape> out;
    if (count < 1u) return out;
    constexpr float kRad = 0.017453292f;
    for (uint32_t i = 0; i < count; ++i) {
        const float deg = count == 1u ? start_deg : start_deg + span_deg * (static_cast<float>(i) / static_cast<float>(count - 1u));
        const glm::vec2 dir(spade::math::cos32(deg * kRad), -spade::math::sin32(deg * kRad));  // the frame's y is down
        out.push_back(detail::hud_line(centre + dir * radius, centre + dir * (radius + length_px), colour, stroke_px, SpriteCap::flat));
    }
    return out;
}

// A polyline as connected line shapes with round caps (one colour; per-point colour is the trails', H4).
[[nodiscard]] inline std::vector<SpriteShape> make_hud_polyline(std::span<const glm::vec2> points, SpriteColour colour, float stroke_px) {
    std::vector<SpriteShape> out;
    for (size_t i = 1; i < points.size(); ++i) out.push_back(detail::hud_line(points[i - 1], points[i], colour, stroke_px, SpriteCap::round));
    return out;
}

}  // namespace spade::render
