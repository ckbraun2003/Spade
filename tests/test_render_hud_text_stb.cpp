// ---------------------------------------------------------------------------
// test_render_hud_text_stb.cpp -- H2 step 3: bake_hud_font turns host-supplied TrueType bytes into a HudFont through the vendored stb_truetype (docs/design/rendering/plans/2026-11-24-h2-hud-text.md).
// Nothing here needs a shipped font: the test BUILDS a TrueType file (head, hhea, maxp, hmtx, cmap, loca, glyf; a square and a triangle on a 1000 unit em, ascent 800, descent -200) and proves the bake
// is wired -- the atlas holds the outline's coverage where the outline is, a glyph's box, bearing and advance are the font's at the baked size, the same bytes bake the same atlas, the refusals are
// named -- and pins the atlas's digest, which the Docker gcc leg must reproduce (the baked atlas is a pure function of the bytes and the size: the wrapper gives stb's libm calls to the engine).
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "render/hud_text.hpp"
#include "world/sha256.hpp"

namespace {

using Bytes = std::vector<uint8_t>;

void be16(Bytes& b, uint32_t v) {
    b.push_back(static_cast<uint8_t>(v >> 8));
    b.push_back(static_cast<uint8_t>(v));
}
void be32(Bytes& b, uint32_t v) {
    be16(b, v >> 16);
    be16(b, v & 0xFFFFu);
}
void be16s(Bytes& b, int v) { be16(b, static_cast<uint32_t>(v) & 0xFFFFu); }
void pad4(Bytes& b) {
    while (b.size() % 4u != 0u) b.push_back(0u);
}

// A simple glyph: one contour of on-curve points, 16-bit coordinate deltas, no instructions.
[[nodiscard]] Bytes simple_glyph(const std::vector<std::pair<int, int>>& points) {
    int x0 = points[0].first, x1 = x0, y0 = points[0].second, y1 = y0;
    for (const auto& [x, y] : points) {
        x0 = std::min(x0, x);
        x1 = std::max(x1, x);
        y0 = std::min(y0, y);
        y1 = std::max(y1, y);
    }
    Bytes g;
    be16(g, 1u);  // one contour
    be16s(g, x0);
    be16s(g, y0);
    be16s(g, x1);
    be16s(g, y1);
    be16(g, static_cast<uint32_t>(points.size() - 1u));  // end point of the contour
    be16(g, 0u);                                          // no instructions
    for (std::size_t i = 0; i < points.size(); ++i) g.push_back(0x01u);  // on curve, 16-bit deltas
    int previous = 0;
    for (const auto& p : points) {
        be16s(g, p.first - previous);
        previous = p.first;
    }
    previous = 0;
    for (const auto& p : points) {
        be16s(g, p.second - previous);
        previous = p.second;
    }
    pad4(g);
    return g;
}

// A font of three glyphs: 0 the empty .notdef (advance 500), 1 a square (100,0)-(700,600), 2 a triangle (100,0),(400,600),(700,0), both advancing 800. Code points 33 to 126 map to the square but B (66), which
// maps to the triangle; the space (32) maps to .notdef.
[[nodiscard]] Bytes test_font() {
    const Bytes square = simple_glyph({{100, 0}, {100, 600}, {700, 600}, {700, 0}});
    const Bytes triangle = simple_glyph({{100, 0}, {400, 600}, {700, 0}});
    Bytes glyf = square;
    glyf.insert(glyf.end(), triangle.begin(), triangle.end());

    Bytes head;
    be32(head, 0x00010000u);
    be32(head, 0u);
    be32(head, 0u);
    be32(head, 0x5F0F3CF5u);
    be16(head, 0u);
    be16(head, 1000u);  // units per em
    for (int i = 0; i < 4; ++i) be32(head, 0u);  // created, modified
    be16s(head, 0);
    be16s(head, 0);
    be16s(head, 700);
    be16s(head, 600);
    be16(head, 0u);
    be16(head, 8u);
    be16(head, 2u);
    be16(head, 1u);  // long loca offsets
    be16(head, 0u);

    Bytes hhea;
    be32(hhea, 0x00010000u);
    be16s(hhea, 800);   // ascent
    be16s(hhea, -200);  // descent
    be16s(hhea, 0);     // line gap
    be16(hhea, 800u);
    for (int i = 0; i < 11; ++i) be16(hhea, 0u);
    be16(hhea, 3u);  // three long metrics

    Bytes maxp;
    be32(maxp, 0x00010000u);
    be16(maxp, 3u);
    while (maxp.size() < 32u) maxp.push_back(0u);

    Bytes hmtx;
    for (const uint32_t advance : {500u, 800u, 800u}) {
        be16(hmtx, advance);
        be16(hmtx, 0u);
    }

    Bytes loca;
    be32(loca, 0u);
    be32(loca, 0u);
    be32(loca, static_cast<uint32_t>(square.size()));
    be32(loca, static_cast<uint32_t>(glyf.size()));

    Bytes cmap;
    be16(cmap, 0u);
    be16(cmap, 1u);
    be16(cmap, 0u);  // platform: Unicode
    be16(cmap, 3u);
    be32(cmap, 12u);
    be16(cmap, 6u);                    // format 6, a trimmed table
    be16(cmap, 10u + 2u * 95u);
    be16(cmap, 0u);
    be16(cmap, 32u);                   // first code
    be16(cmap, 95u);                   // 32 to 126
    for (uint32_t c = 32; c <= 126; ++c) be16(cmap, c == 32u ? 0u : (c == 66u ? 2u : 1u));

    struct Table {
        const char* tag;
        Bytes data;
    };
    std::vector<Table> tables = {{"cmap", cmap}, {"glyf", glyf}, {"head", head}, {"hhea", hhea}, {"hmtx", hmtx}, {"loca", loca}, {"maxp", maxp}};
    Bytes font;
    be32(font, 0x00010000u);
    be16(font, static_cast<uint32_t>(tables.size()));
    be16(font, 64u);  // search range, entry selector, range shift: stb does not read them
    be16(font, 2u);
    be16(font, 48u);
    std::size_t offset = 12u + 16u * tables.size();
    for (Table& t : tables) {
        pad4(t.data);
        for (int i = 0; i < 4; ++i) font.push_back(static_cast<uint8_t>(t.tag[i]));
        be32(font, 0u);  // checksum: stb does not check it
        be32(font, static_cast<uint32_t>(offset));
        be32(font, static_cast<uint32_t>(t.data.size()));
        offset += t.data.size();
    }
    for (const Table& t : tables) font.insert(font.end(), t.data.begin(), t.data.end());
    return font;
}

[[nodiscard]] const spade::render::HudGlyph& glyph(const spade::render::HudFont& font, char c) {
    const spade::render::HudGlyph* g = font.find(static_cast<uint32_t>(static_cast<unsigned char>(c)));
    EXPECT_NE(g, nullptr) << c;
    static const spade::render::HudGlyph none;
    return g != nullptr ? *g : none;
}

[[nodiscard]] unsigned coverage(const spade::render::HudFont& font, const spade::render::HudGlyph& g, uint32_t x, uint32_t y) {
    return font.atlas[std::size_t{g.ay + y} * font.atlas_w + g.ax + x];
}

// The atlas and the glyph table as one text, so the digest covers both.
[[nodiscard]] std::string digest_of(const spade::render::HudFont& font) {
    std::string text(font.atlas.begin(), font.atlas.end());
    char line[200];
    for (const spade::render::HudGlyph& g : font.glyphs) {
        std::snprintf(line, sizeof line, "|%u %u %u %u %u %.6f %.6f %.6f", g.code, g.ax, g.ay, g.w, g.h, static_cast<double>(g.bearing_x), static_cast<double>(g.bearing_y), static_cast<double>(g.advance));
        text += line;
    }
    std::snprintf(line, sizeof line, "|%u %u %.6f %.6f %.6f", font.atlas_w, font.atlas_h, static_cast<double>(font.pixel_height), static_cast<double>(font.ascent), static_cast<double>(font.line_height));
    return spade::sha256_hex(text + line);
}

}  // namespace

TEST(RenderHudTextStb, ABakedFontHasTheOutlinesCoverageAndTheFontsMetricsAtTheBakedSize) {
    const Bytes ttf = test_font();
    const auto baked = spade::render::bake_hud_font(ttf, 20.0f);
    ASSERT_TRUE(baked.has_value()) << baked.error().context;
    const spade::render::HudFont& font = **baked;
    EXPECT_EQ(font.glyphs.size(), 95u) << "ASCII 32 to 126, a glyph entry for each";
    EXPECT_FLOAT_EQ(font.pixel_height, 20.0f);
    EXPECT_NEAR(font.ascent, 16.0f, 0.01f) << "800 units at 20 px of a 1000 unit ascent-to-descent span: 0.02 px a unit";
    EXPECT_NEAR(font.line_height, 20.0f, 0.01f);
    EXPECT_LE(font.atlas_w, 512u);
    EXPECT_LE(font.atlas_h, 512u);
    ASSERT_EQ(font.atlas.size(), std::size_t{font.atlas_w} * font.atlas_h);

    const spade::render::HudGlyph& a = glyph(font, 'A');  // the square, 600 x 600 units: 12 x 12 px
    EXPECT_NEAR(static_cast<float>(a.w), 12.0f, 1.0f);
    EXPECT_NEAR(static_cast<float>(a.h), 12.0f, 1.0f);
    EXPECT_NEAR(a.advance, 16.0f, 0.01f);
    EXPECT_NEAR(a.bearing_x, 2.0f, 1.0f) << "100 units in";
    EXPECT_NEAR(a.bearing_y, -12.0f, 1.0f) << "its top 600 units above the baseline, DOWN positive";
    EXPECT_GE(coverage(font, a, a.w / 2, a.h / 2), 250u) << "the middle of the square is solid";
    unsigned total = 0;
    for (uint32_t y = 0; y < a.h; ++y) {
        for (uint32_t x = 0; x < a.w; ++x) total += coverage(font, a, x, y);
    }
    EXPECT_NEAR(static_cast<double>(total) / 255.0, 144.0, 8.0) << "the coverage adds up to the square's area in px";

    const spade::render::HudGlyph& b = glyph(font, 'B');  // the triangle: wide at the baseline, a point at the top
    unsigned top = 0, bottom = 0;
    for (uint32_t x = 0; x < b.w; ++x) {
        top += coverage(font, b, x, 0);
        bottom += coverage(font, b, x, b.h - 1u);
    }
    EXPECT_GT(bottom, 3u * top) << "the base row holds far more coverage than the apex row";

    const spade::render::HudGlyph& space = glyph(font, ' ');
    EXPECT_EQ(space.w, 0u) << "a code point the cmap maps to the empty .notdef has no pixels";
    EXPECT_EQ(space.h, 0u);
    EXPECT_NEAR(space.advance, 10.0f, 0.01f) << ".notdef's 500 units";
}

TEST(RenderHudTextStb, TheSameBytesAtTheSameSizeBakeTheSameAtlasAndAnotherSizeAnother) {
    const Bytes ttf = test_font();
    const auto one = spade::render::bake_hud_font(ttf, 20.0f);
    const auto two = spade::render::bake_hud_font(ttf, 20.0f);
    const auto big = spade::render::bake_hud_font(ttf, 30.0f);
    ASSERT_TRUE(one.has_value() && two.has_value() && big.has_value());
    EXPECT_EQ(digest_of(**one), digest_of(**two));
    EXPECT_NE(digest_of(**one), digest_of(**big));
    EXPECT_GT(glyph(**big, 'A').w, glyph(**one, 'A').w);
}

TEST(RenderHudTextStb, TheBakedAtlasOfTheBuiltInFontHasTheDigestEveryLegMustReproduce) {
    const auto baked = spade::render::bake_hud_font(test_font(), 20.0f);
    ASSERT_TRUE(baked.has_value()) << baked.error().context;
    // Recorded from the MSVC release build; the Docker gcc leg must give the same digest. A difference means the wrapper's libm replacement or the rasteriser's float arithmetic is not portable,
    // and the fallback is to bake once on the host and ship the atlas bytes (the design note's determinism section).
    EXPECT_EQ(digest_of(**baked), "5f0afc7700891030e0b659f2cbc006fa23415d7db221030c822b78155075f927");
}

TEST(RenderHudTextStb, ABakeIsRefusedByNameForBadBytesASizeOutOfRangeOrAnAtlasThatDoesNotFit) {
    const Bytes ttf = test_font();
    const auto expect_refused = [](const std::string& what, const spade::Result<std::shared_ptr<const spade::render::HudFont>>& r, const std::string& word) {
        ASSERT_FALSE(r.has_value()) << what;
        EXPECT_NE(r.error().context.find("hud text"), std::string::npos) << what << ": " << r.error().context;
        EXPECT_NE(r.error().context.find(word), std::string::npos) << what << ": " << r.error().context;
    };
    expect_refused("no bytes", spade::render::bake_hud_font(std::span<const uint8_t>{}, 20.0f), "empty");
    expect_refused("garbage", spade::render::bake_hud_font(Bytes(4096, 0x55u), 20.0f), "TrueType");
    expect_refused("too small", spade::render::bake_hud_font(ttf, 3.0f), "size");
    expect_refused("too large", spade::render::bake_hud_font(ttf, 129.0f), "size");
    expect_refused("not a number", spade::render::bake_hud_font(ttf, std::nanf("")), "size");
    expect_refused("does not fit", spade::render::bake_hud_font(ttf, 128.0f), "atlas");  // 95 squares of 77 x 77 px do not fit 512 x 512
}
