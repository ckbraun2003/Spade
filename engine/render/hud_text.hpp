#pragma once
// ---------------------------------------------------------------------------
// hud_text.hpp -- H2: text on the HUD draw list (docs/design/rendering/plans/2026-11-24-h2-hud-text.md).
//
// A glyph run is one SpriteShape (kind glyphs) holding a HudFont (an 8-bit coverage atlas and a glyph table, built by the host or baked from host-supplied TrueType bytes) and one quad
// a glyph. It is rasterised on the CPU into the sprite tile like any other shape, so the GL renderer, which composites those tiles, draws it with no shader of its own. Spade ships no font.
//
// These are STUBS: the tests are written first and fail.
// ---------------------------------------------------------------------------

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string_view>
#include <vector>

#include "core/error.hpp"

namespace spade::render {

// One glyph of a font at the size it was baked: its rectangle in the atlas, where that rectangle sits against the pen (bearing_x to the right; bearing_y DOWN from the baseline, so a
// letter above the baseline has a negative one) and how far the pen moves. All in atlas px.
struct HudGlyph {
    uint32_t code = 0;  // a code point; ASCII 32 to 126 in H2
    uint32_t ax = 0, ay = 0, w = 0, h = 0;
    float bearing_x = 0.0f, bearing_y = 0.0f;
    float advance = 0.0f;
};

struct HudFont {
    std::vector<uint8_t> atlas;  // atlas_w * atlas_h coverage, 0 to 255, row-major from the top
    uint32_t atlas_w = 0, atlas_h = 0;
    std::vector<HudGlyph> glyphs;
    float pixel_height = 0.0f;  // the size it was baked at, atlas px
    float ascent = 0.0f;        // baseline below the top of a line, atlas px
    float line_height = 0.0f;   // from one baseline to the next, atlas px

    [[nodiscard]] const HudGlyph* find(uint32_t code) const noexcept;
};

// One glyph to draw: a destination rectangle in logical px from the run's origin and the atlas rectangle it copies.
struct GlyphQuad {
    float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f;
    uint32_t ax = 0, ay = 0, aw = 0, ah = 0;
};

struct GlyphRun {
    std::shared_ptr<const HudFont> font;
    std::vector<GlyphQuad> quads;
    float width = 0.0f, height = 0.0f;  // the run's extent in logical px, so a host can right-align or centre it from an anchor
};

inline constexpr size_t kMaxGlyphsPerRun = 1024;

struct HudTextOptions {
    // Logical px to an atlas px. A font baked at size x ui_scale is laid out at 1 / ui_scale and then draws exactly (no resampling).
    float scale = 1.0f;
    // The digits 0 to 9 take one advance, the widest digit's, each glyph centred in its cell, so a readout does not jitter as its digits change (Kat's P1c 5.1: tabular figures). stb_truetype has no OpenType
    // tnum, so this is layout, not a font feature. DEFAULT ON: it touches only the digits, a label with a number in it stays still too, and a readout is what the HUD is for; turn it off for prose.
    bool tabular_figures = true;
};

// Lays `text` (ASCII; a newline character starts a line; a code point the font lacks is skipped) out from its top-left corner. No kerning, no wrapping. WEIGHT is the host's: pass the bold font's bytes as a second HudFont.
[[nodiscard]] inline GlyphRun layout_hud_text(const std::shared_ptr<const HudFont>& font, std::string_view text, const HudTextOptions& options = {}) {
    (void)font;
    (void)text;
    (void)options;
    return {};
}

[[nodiscard]] inline const HudGlyph* HudFont::find(uint32_t code) const noexcept {
    (void)code;
    return nullptr;
}

}  // namespace spade::render
