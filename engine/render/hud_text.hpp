#pragma once
// ---------------------------------------------------------------------------
// hud_text.hpp -- H2: text on the HUD draw list (docs/design/rendering/plans/2026-11-24-h2-hud-text.md).
//
// A glyph run is one SpriteShape (kind glyphs) holding a HudFont (an 8-bit coverage atlas and a glyph table, built by the host or baked from host-supplied TrueType bytes) and one quad
// a glyph. It is rasterised on the CPU into the sprite tile like any other shape, so the GL renderer, which composites those tiles, draws it with no shader of its own. Spade ships no font.
//
// ---------------------------------------------------------------------------

#include <cstddef>
#include <algorithm>
#include <cstdint>
#include <memory>
#include <span>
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
    GlyphRun run;
    run.font = font;
    if (!font || text.empty()) return run;
    const float s = options.scale;
    float cell = 0.0f;  // the widest digit's advance
    if (options.tabular_figures) {
        for (uint32_t d = '0'; d <= '9'; ++d) {
            if (const HudGlyph* g = font->find(d)) cell = std::max(cell, g->advance);
        }
    }
    float pen = 0.0f, widest = 0.0f;
    uint32_t line = 0;
    for (const char c : text) {
        const auto code = static_cast<uint32_t>(static_cast<unsigned char>(c));
        if (code == '\n') {
            widest = std::max(widest, pen);
            pen = 0.0f;
            ++line;
            continue;
        }
        const HudGlyph* g = font->find(code);
        if (g == nullptr) continue;
        float advance = g->advance, shift = 0.0f;
        if (cell > 0.0f && code >= '0' && code <= '9') {
            shift = 0.5f * (cell - g->advance);
            advance = cell;
        }
        if (g->w > 0u && g->h > 0u && run.quads.size() < kMaxGlyphsPerRun) {
            GlyphQuad q;
            q.x = (pen + shift + g->bearing_x) * s;
            q.y = (static_cast<float>(line) * font->line_height + font->ascent + g->bearing_y) * s;
            q.w = static_cast<float>(g->w) * s;
            q.h = static_cast<float>(g->h) * s;
            q.ax = g->ax;
            q.ay = g->ay;
            q.aw = g->w;
            q.ah = g->h;
            run.quads.push_back(q);
        }
        pen += advance;
    }
    run.width = std::max(widest, pen) * s;
    run.height = static_cast<float>(line + 1u) * font->line_height * s;
    return run;
}

// Bakes ASCII 32 to 126 of the host-supplied TrueType bytes at `pixel_height` atlas px into a 512-wide coverage atlas (hud_text_stb.cpp, through the vendored stb_truetype). The result is a pure function of
// the bytes and the size. Refused by name (message starts "hud text"): no bytes, bytes that are not a TrueType font, a size outside 4 to 128 px (or not a number), or glyphs that do not fit 512 x 512.
[[nodiscard]] Result<std::shared_ptr<const HudFont>> bake_hud_font(std::span<const uint8_t> ttf, float pixel_height);

[[nodiscard]] inline const HudGlyph* HudFont::find(uint32_t code) const noexcept {
    for (const HudGlyph& g : glyphs) {
        if (g.code == code) return &g;
    }
    return nullptr;
}

}  // namespace spade::render
