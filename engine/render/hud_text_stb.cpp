// ---------------------------------------------------------------------------
// hud_text_stb.cpp -- H2 step 3: bake_hud_font, the vendored stb_truetype behind one translation unit (docs/design/rendering/plans/2026-11-24-h2-hud-text.md, "Determinism").
//
// stb_truetype reaches libm (floor, ceil, fabs, sqrt, pow, fmod, cos, acos) unless the includer replaces those calls. They are replaced here, before the header is included, so the baked atlas does not
// depend on a platform's C library:
//   floor and ceil   exact integer truncation, corrected for the sign (no library call);
//   fabs             a sign test;
//   sqrt             the C++ standard's sqrt, which IEEE 754 requires to be correctly rounded (the engine's own rule for a root);
//   cos              the engine's cos32 (the argument is narrowed to float; only the signed-distance-field path calls it);
//   pow, fmod, acos  have no engine counterpart and are reached only by stbtt_GetGlyphSDF and the point-in-shape test it uses, which this file never calls: they stop the program if one is ever reached.
// The bake uses stbtt_BakeFontBitmap only (outline rasteriser, no signed distance fields, no kerning).
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <span>
#include <utility>

#include "core/fp32_math.hpp"
#include "render/hud_text.hpp"

namespace {

[[nodiscard]] int hud_ifloor(double x) noexcept {
    const int i = static_cast<int>(x);  // truncates toward zero
    return static_cast<double>(i) > x ? i - 1 : i;
}
[[nodiscard]] int hud_iceil(double x) noexcept {
    const int i = static_cast<int>(x);
    return static_cast<double>(i) < x ? i + 1 : i;
}
[[nodiscard]] double hud_fabs(double x) noexcept { return x < 0.0 ? -x : x; }
[[nodiscard]] double hud_cos(double x) noexcept { return static_cast<double>(spade::math::cos32(static_cast<float>(x))); }
[[noreturn]] double hud_unreachable(double, double = 0.0) noexcept { std::abort(); }

}  // namespace

#define STBTT_ifloor(x) hud_ifloor(x)
#define STBTT_iceil(x) hud_iceil(x)
#define STBTT_sqrt(x) std::sqrt(x)
#define STBTT_fabs(x) hud_fabs(x)
#define STBTT_cos(x) hud_cos(x)
#define STBTT_pow(x, y) hud_unreachable((x), (y))
#define STBTT_fmod(x, y) hud_unreachable((x), (y))
#define STBTT_acos(x) hud_unreachable(x)
#define STBTT_assert(x) ((void)0)
#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION

// The vendored header is upstream's, untouched, and not written to this project's warning levels.
#if defined(_MSC_VER)
#pragma warning(push, 0)
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wold-style-cast"
#pragma GCC diagnostic ignored "-Wcast-qual"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wdouble-promotion"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wfloat-equal"
#pragma GCC diagnostic ignored "-Wuseless-cast"
#endif
#include "../../vendor/stb_truetype/stb_truetype.h"
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace spade::render {

namespace {

constexpr int kFirstChar = 32;
constexpr int kCharCount = 95;  // 32 to 126
constexpr int kAtlasWidth = 512;
constexpr int kAtlasHeight = 512;
constexpr float kMinPixelHeight = 4.0f;
constexpr float kMaxPixelHeight = 128.0f;

[[nodiscard]] Result<std::shared_ptr<const HudFont>> refuse(std::string why) { return std::unexpected(Error{Code::invalid_argument, "hud text: " + std::move(why)}); }

}  // namespace

Result<std::shared_ptr<const HudFont>> bake_hud_font(std::span<const uint8_t> ttf, float pixel_height) {
    if (ttf.empty()) return refuse("the font bytes are empty");
    if (!(pixel_height >= kMinPixelHeight && pixel_height <= kMaxPixelHeight)) return refuse("the size must be 4 to 128 px");
    if (ttf.size() < 12u) return refuse("the bytes are not a TrueType font stb_truetype can read");
    const unsigned char* data = ttf.data();
    const int offset = stbtt_GetFontOffsetForIndex(data, 0);
    stbtt_fontinfo info;
    if (offset < 0 || stbtt_InitFont(&info, data, offset) == 0) return refuse("the bytes are not a TrueType font stb_truetype can read");

    auto font = std::make_shared<HudFont>();
    std::vector<uint8_t> atlas(static_cast<std::size_t>(kAtlasWidth) * kAtlasHeight, 0u);
    stbtt_bakedchar baked[kCharCount];
    const int rows = stbtt_BakeFontBitmap(data, offset, pixel_height, atlas.data(), kAtlasWidth, kAtlasHeight, kFirstChar, kCharCount, baked);
    if (rows <= 0) return refuse("the glyphs at this size do not fit the 512 x 512 atlas");

    font->atlas_w = static_cast<uint32_t>(kAtlasWidth);
    font->atlas_h = static_cast<uint32_t>(rows);
    atlas.resize(static_cast<std::size_t>(kAtlasWidth) * static_cast<std::size_t>(rows));
    font->atlas = std::move(atlas);
    font->pixel_height = pixel_height;
    int ascent = 0, descent = 0, line_gap = 0;
    stbtt_GetFontVMetrics(&info, &ascent, &descent, &line_gap);
    const float scale = stbtt_ScaleForPixelHeight(&info, pixel_height);
    font->ascent = static_cast<float>(ascent) * scale;
    font->line_height = static_cast<float>(ascent - descent + line_gap) * scale;
    font->glyphs.reserve(kCharCount);
    for (int i = 0; i < kCharCount; ++i) {
        const stbtt_bakedchar& b = baked[i];
        HudGlyph g;
        g.code = static_cast<uint32_t>(kFirstChar + i);
        g.ax = b.x0;
        g.ay = b.y0;
        g.w = static_cast<uint32_t>(b.x1 - b.x0);
        g.h = static_cast<uint32_t>(b.y1 - b.y0);
        g.bearing_x = b.xoff;
        g.bearing_y = b.yoff;
        g.advance = b.xadvance;
        font->glyphs.push_back(g);
    }
    return std::shared_ptr<const HudFont>(std::move(font));
}

}  // namespace spade::render
