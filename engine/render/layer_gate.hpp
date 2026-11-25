#pragma once
// ---------------------------------------------------------------------------
// layer_gate.hpp -- H4: the one layer rule for world polylines and sprites (FlowPolyline::layer, WorldSprite::layer), the same in the CPU and the GL renderer.
// Unset: always drawn, whatever RenderOptions::layer_mask is. Set (1 to 31): drawn iff bit `layer` of the mask is set. 0 is the ground grid's (H1) and 32 or more has no bit:
// both are refused by name, before any pixel is written, hidden or not. An item draws iff its slot bit AND this rule pass. One bit test an item, no allocation, no libm.
// ---------------------------------------------------------------------------

#include <cstdint>
#include <optional>
#include <string>

namespace spade::render {

inline constexpr uint8_t kMaxItemLayer = 31;

// The rule. A layer the refusal below would reject draws nothing (render() has refused it before this runs).
[[nodiscard]] inline bool layer_drawn(const std::optional<uint8_t>& layer, uint32_t layer_mask) noexcept {
    if (!layer.has_value()) return true;
    return *layer >= 1u && *layer <= kMaxItemLayer && ((layer_mask >> *layer) & 1u) != 0u;
}

// Empty when the layer is acceptable, else the refusal's words after "<what>[i].layer: ".
[[nodiscard]] inline std::string layer_refusal(const std::optional<uint8_t>& layer) {
    if (!layer.has_value() || (*layer >= 1u && *layer <= kMaxItemLayer)) return {};
    if (*layer == 0u) return "0 is the ground grid's; use 1 to 31 or leave it unset";
    return std::to_string(static_cast<unsigned>(*layer)) + " is above 31; use 1 to 31 or leave it unset";
}

}  // namespace spade::render
