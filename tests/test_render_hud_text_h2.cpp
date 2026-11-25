// ---------------------------------------------------------------------------
// test_render_hud_text_h2.cpp -- H2 (docs/design/rendering/plans/2026-11-24-h2-hud-text.md): text on the HUD draw list on the CPU renderer, the reference the GL renderer is held to
// (tests/test_gpu_gl_renderer.cpp). A glyph run is one SpriteShape (kind glyphs): a HudFont (an 8-bit coverage atlas and a glyph table) and one quad a glyph, laid out by
// layout_hud_text and rasterised on the CPU into the sprite tile like any other shape. Nothing here needs a font file: the fonts are built in the test, solid blocks
// 4 x 6 px, so every pixel of every glyph is known. The frame is test_render_hud_h1.cpp's: 33 x 33.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "render/hud.hpp"
#include "render/hud_text.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/sprites.hpp"

namespace {

using spade::render::Camera;
using spade::render::GlyphRun;
using spade::render::HudAnchor;
using spade::render::HudElement;
using spade::render::HudFont;
using spade::render::HudGlyph;
using spade::render::HudTextOptions;
using spade::render::layout_hud_text;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render::RenderTarget;
using spade::render::SpriteColour;
using spade::render::SpriteShape;
using spade::render::SpriteShapeKind;

constexpr uint32_t kW = 33, kH = 33;
constexpr SpriteColour kWhite{255, 255, 255, 255};

// A font of solid blocks, size 8 (ascent 6, line 8). 'A': 4 x 6 solid, advance 5. 'B': 4 x 6, the left two columns solid and the right two empty, advance 5. 'C': 4 x 6 at coverage 128, advance 5.
// '1': 2 x 6 solid, advance 3. '8': 6 x 6 solid, advance 7. ' ': no pixels, advance 3. `scale` makes the same font at 2x its size (atlas, bearings and advances doubled).
[[nodiscard]] std::shared_ptr<const HudFont> test_font(uint32_t scale = 1u) {
    auto f = std::make_shared<HudFont>();
    f->atlas_w = 32u * scale;
    f->atlas_h = 8u * scale;
    f->atlas.assign(static_cast<size_t>(f->atlas_w) * f->atlas_h, 0u);
    const auto block = [&](uint32_t x, uint32_t w, uint32_t h, uint8_t coverage, uint32_t halfw = 0u) {
        for (uint32_t row = 0; row < h * scale; ++row) {
            for (uint32_t col = 0; col < w * scale; ++col) {
                const bool on = halfw == 0u || col < halfw * scale;
                f->atlas[static_cast<size_t>(row) * f->atlas_w + x * scale + col] = on ? coverage : 0u;
            }
        }
    };
    block(0, 4, 6, 255);      // A
    block(4, 4, 6, 255, 2);   // B
    block(8, 4, 6, 128);      // C
    block(12, 2, 6, 255);     // 1
    block(14, 6, 6, 255);     // 8
    const auto add = [&](uint32_t code, uint32_t ax, uint32_t w, uint32_t h, float adv) {
        HudGlyph g;
        g.code = code;
        g.ax = ax * scale;
        g.ay = 0;
        g.w = w * scale;
        g.h = h * scale;
        g.bearing_x = 0.0f;
        g.bearing_y = -6.0f * static_cast<float>(scale);
        g.advance = adv * static_cast<float>(scale);
        f->glyphs.push_back(g);
    };
    add('A', 0, 4, 6, 5);
    add('B', 4, 4, 6, 5);
    add('C', 8, 4, 6, 5);
    add('1', 12, 2, 6, 3);
    add('8', 14, 6, 6, 7);
    add(' ', 0, 0, 0, 3);
    f->pixel_height = 8.0f * static_cast<float>(scale);
    f->ascent = 6.0f * static_cast<float>(scale);
    f->line_height = 8.0f * static_cast<float>(scale);
    return f;
}

struct Frame {
    std::vector<uint8_t> px;
    [[nodiscard]] glm::ivec3 rgb(uint32_t x, uint32_t y) const {
        const size_t i = (static_cast<size_t>(y) * kW + x) * 4u;
        return glm::ivec3(px[i + 2], px[i + 1], px[i + 0]);
    }
    [[nodiscard]] bool black(uint32_t x, uint32_t y) const { return rgb(x, y) == glm::ivec3(0, 0, 0); }
    [[nodiscard]] int lit() const {
        int n = 0;
        for (uint32_t y = 0; y < kH; ++y) {
            for (uint32_t x = 0; x < kW; ++x) n += black(x, y) ? 0 : 1;
        }
        return n;
    }
};

[[nodiscard]] RenderScene black_scene() {
    RenderScene scene;
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    return scene;
}

[[nodiscard]] RenderOptions plain(float ui_scale = 1.0f) {
    RenderOptions o;
    o.overlays = false;
    o.ui_scale = ui_scale;
    return o;
}

[[nodiscard]] Frame draw(const RenderScene& scene, const RenderOptions& options, spade::Result<void>* result = nullptr) {
    Frame f;
    f.px.assign(static_cast<size_t>(kW) * kH * 4u, 0xABu);
    RenderTarget target{.pixels = std::span<uint8_t>(f.px), .width = kW, .height = kH, .stride = kW * 4u};
    Camera camera;
    camera.position = glm::vec3(0.0f, 0.0f, 5.0f);
    const spade::Result<void> r = spade::render::render(scene, camera, options, target);
    if (result != nullptr) {
        *result = r;
    } else {
        EXPECT_TRUE(r.has_value()) << r.error().context;
    }
    return f;
}

[[nodiscard]] SpriteShape text_shape(const GlyphRun& run, SpriteColour fill = kWhite) {
    SpriteShape s;
    s.kind = SpriteShapeKind::glyphs;
    s.fill = fill;
    s.run = std::make_shared<const GlyphRun>(run);
    return s;
}

[[nodiscard]] HudElement text_at(glm::vec2 offset, const GlyphRun& run, SpriteColour fill = kWhite, uint32_t layer = 1u) {
    HudElement e;
    e.anchor = HudAnchor::top_left;
    e.offset = offset;
    e.layer = layer;
    e.shapes = {text_shape(run, fill)};
    return e;
}

TEST(RenderHudText, AFontFindsItsGlyphsByCodePointAndNothingElse) {
    const auto font = test_font();
    const HudGlyph* a = font->find('A');
    ASSERT_NE(a, nullptr);
    EXPECT_EQ(a->w, 4u);
    EXPECT_EQ(a->h, 6u);
    EXPECT_FLOAT_EQ(a->advance, 5.0f);
    const HudGlyph* eight = font->find('8');
    ASSERT_NE(eight, nullptr);
    EXPECT_EQ(eight->w, 6u);
    EXPECT_EQ(font->find('Z'), nullptr) << "a code point the font lacks";
    EXPECT_EQ(font->find(0x4E2Du), nullptr);
}

TEST(RenderHudText, ALayoutPlacesOneQuadAGlyphWithTheFontsAdvancesAndTheRunsExtent) {
    HudTextOptions o;
    o.tabular_figures = false;
    const GlyphRun run = layout_hud_text(test_font(), "AB", o);
    ASSERT_EQ(run.quads.size(), 2u);
    EXPECT_FLOAT_EQ(run.quads[0].x, 0.0f);
    EXPECT_FLOAT_EQ(run.quads[0].y, 0.0f) << "a line's top is its first quad's top: ascent 6 above the baseline, bearing -6";
    EXPECT_FLOAT_EQ(run.quads[0].w, 4.0f);
    EXPECT_FLOAT_EQ(run.quads[0].h, 6.0f);
    EXPECT_EQ(run.quads[0].aw, 4u);
    EXPECT_EQ(run.quads[1].ax, 4u) << "'B' copies from its own atlas rectangle";
    EXPECT_FLOAT_EQ(run.quads[1].x, 5.0f) << "the pen moved 'A''s advance";
    EXPECT_FLOAT_EQ(run.width, 10.0f);
    EXPECT_FLOAT_EQ(run.height, 8.0f) << "one line: the font's line height";
    EXPECT_NE(run.font, nullptr);
}

TEST(RenderHudText, ASpaceMovesThePenAndMakesNoQuadAndAMissingGlyphIsSkippedWithoutMovingIt) {
    HudTextOptions o;
    o.tabular_figures = false;
    const GlyphRun spaced = layout_hud_text(test_font(), "A B", o);
    ASSERT_EQ(spaced.quads.size(), 2u);
    EXPECT_FLOAT_EQ(spaced.quads[1].x, 8.0f) << "5 for 'A' and 3 for the space";
    EXPECT_FLOAT_EQ(spaced.width, 13.0f);
    const GlyphRun skipped = layout_hud_text(test_font(), "A?B", o);
    ASSERT_EQ(skipped.quads.size(), 2u);
    EXPECT_FLOAT_EQ(skipped.quads[1].x, 5.0f) << "'?' is not in the font: no quad and no advance";
    EXPECT_TRUE(layout_hud_text(test_font(), "", o).quads.empty());
    EXPECT_FLOAT_EQ(layout_hud_text(test_font(), "", o).width, 0.0f);
}

TEST(RenderHudText, ANewlineStartsALineAtTheFontsLineHeight) {
    const GlyphRun run = layout_hud_text(test_font(), "A\nBA");
    ASSERT_EQ(run.quads.size(), 3u);
    EXPECT_FLOAT_EQ(run.quads[1].x, 0.0f);
    EXPECT_FLOAT_EQ(run.quads[1].y, 8.0f);
    EXPECT_FLOAT_EQ(run.quads[2].x, 5.0f);
    EXPECT_FLOAT_EQ(run.width, 10.0f) << "the widest line";
    EXPECT_FLOAT_EQ(run.height, 16.0f);
}

TEST(RenderHudText, TheScaleMapsAtlasPxToLogicalPx) {
    HudTextOptions o;
    o.scale = 0.5f;
    const GlyphRun run = layout_hud_text(test_font(), "AB", o);
    ASSERT_EQ(run.quads.size(), 2u);
    EXPECT_FLOAT_EQ(run.quads[0].w, 2.0f);
    EXPECT_FLOAT_EQ(run.quads[0].h, 3.0f);
    EXPECT_FLOAT_EQ(run.quads[1].x, 2.5f);
    EXPECT_FLOAT_EQ(run.width, 5.0f);
    EXPECT_EQ(run.quads[0].aw, 4u) << "the atlas rectangle is the atlas's, not scaled";
}

TEST(RenderHudText, TabularFiguresGiveEveryDigitTheWidestDigitsAdvanceAndCentreItInItsCell) {
    // DEFAULT ON: the options' tabular_figures is true unless the host says otherwise.
    ASSERT_TRUE(HudTextOptions{}.tabular_figures);
    const auto font = test_font();
    const GlyphRun ones = layout_hud_text(font, "1111");
    const GlyphRun eights = layout_hud_text(font, "8888");
    EXPECT_FLOAT_EQ(ones.width, eights.width) << "a readout does not jitter as its digits change";
    EXPECT_FLOAT_EQ(ones.width, 28.0f) << "four cells of the widest digit's advance, 7";
    ASSERT_EQ(ones.quads.size(), 4u);
    EXPECT_FLOAT_EQ(ones.quads[0].x, 2.0f) << "'1' (advance 3) centred in a 7 cell: (7 - 3) / 2";
    EXPECT_FLOAT_EQ(ones.quads[1].x, 9.0f);
    EXPECT_FLOAT_EQ(eights.quads[0].x, 0.0f);
    EXPECT_FLOAT_EQ(eights.quads[1].x, 7.0f);
    // off: the proportional widths differ
    HudTextOptions off;
    off.tabular_figures = false;
    EXPECT_FLOAT_EQ(layout_hud_text(font, "1111", off).width, 12.0f);
    EXPECT_FLOAT_EQ(layout_hud_text(font, "8888", off).width, 28.0f);
    // only the digits are touched
    EXPECT_FLOAT_EQ(layout_hud_text(font, "AB").width, 10.0f);
    EXPECT_FLOAT_EQ(layout_hud_text(font, "A1").quads[1].x, 5.0f + 2.0f) << "the digit's cell starts where the pen is: A's advance, then the centring";
}

TEST(RenderHudText, AGlyphRunDrawsItsAtlasPixelsExactlyAtItsAnchor) {
    RenderScene scene = black_scene();
    scene.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "A")));
    const Frame f = draw(scene, plain());
    EXPECT_EQ(f.lit(), 24) << "a 4 x 6 block and nothing else";
    for (uint32_t y = 4; y < 10; ++y) {
        for (uint32_t x = 4; x < 8; ++x) EXPECT_EQ(f.rgb(x, y), glm::ivec3(255, 255, 255)) << x << "," << y;
    }
    EXPECT_TRUE(f.black(3, 4));
    EXPECT_TRUE(f.black(8, 4));
    EXPECT_TRUE(f.black(4, 3));
    EXPECT_TRUE(f.black(4, 10));
    // 'B': its two left columns only
    RenderScene b = black_scene();
    b.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "B")));
    const Frame g = draw(b, plain());
    EXPECT_EQ(g.lit(), 12);
    EXPECT_FALSE(g.black(5, 9));
    EXPECT_TRUE(g.black(6, 9));
}

TEST(RenderHudText, TheTextColourAndItsAlphaMultiplyTheAtlasCoverage) {
    RenderScene scene = black_scene();
    scene.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "C"), kWhite));
    EXPECT_NEAR(draw(scene, plain()).rgb(5, 5).x, 128, 1) << "coverage 128 of white over black";
    RenderScene tinted = black_scene();
    tinted.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "A"), SpriteColour{200, 100, 50, 128}));
    const glm::ivec3 c = draw(tinted, plain()).rgb(5, 5);
    EXPECT_NEAR(c.x, 100, 2);
    EXPECT_NEAR(c.y, 50, 2);
    EXPECT_NEAR(c.z, 25, 2);
    RenderScene both = black_scene();
    both.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "C"), SpriteColour{200, 100, 50, 128}));
    EXPECT_NEAR(draw(both, plain()).rgb(5, 5).x, 50, 2) << "128/255 coverage x 128/255 alpha x 200";
}

TEST(RenderHudText, AFontBakedAtTheDeviceSizeDrawsExactAndOneBakedSmallerStillDraws) {
    // baked at 2x, laid out at scale 0.5, drawn at ui_scale 2: the device rectangle is the atlas rectangle, a copy
    HudTextOptions half;
    half.scale = 0.5f;
    RenderScene exact = black_scene();
    exact.hud.push_back(text_at(glm::vec2(2.0f, 2.0f), layout_hud_text(test_font(2u), "A", half)));
    const Frame e = draw(exact, plain(2.0f));
    EXPECT_EQ(e.lit(), 96) << "8 x 12 device px, every one of them white";
    EXPECT_EQ(e.rgb(4, 4), glm::ivec3(255, 255, 255));
    EXPECT_EQ(e.rgb(11, 15), glm::ivec3(255, 255, 255));
    EXPECT_TRUE(e.black(3, 4));
    EXPECT_TRUE(e.black(12, 4));
    // baked at 1x and drawn at ui_scale 2: bilinear, a little soft at the edge, solid inside
    RenderScene soft = black_scene();
    soft.hud.push_back(text_at(glm::vec2(2.0f, 2.0f), layout_hud_text(test_font(1u), "A")));
    const Frame s = draw(soft, plain(2.0f));
    EXPECT_EQ(s.rgb(7, 9), glm::ivec3(255, 255, 255)) << "inside the glyph";
    EXPECT_GE(s.lit(), 96);
    EXPECT_LE(s.lit(), 140);
}

TEST(RenderHudText, TextPartlyOutsideTheFrameIsClippedAndTextWhollyOutsideDrawsNothing) {
    RenderScene scene = black_scene();
    scene.hud.push_back(text_at(glm::vec2(-2.0f, -2.0f), layout_hud_text(test_font(), "A")));
    const Frame f = draw(scene, plain());
    EXPECT_EQ(f.lit(), 8) << "the quad is x -2 to 2 and y -2 to 4: columns 0 and 1, rows 0 to 3";
    RenderScene gone = black_scene();
    gone.hud.push_back(text_at(glm::vec2(100.0f, 100.0f), layout_hud_text(test_font(), "A")));
    EXPECT_EQ(draw(gone, plain()).lit(), 0);
}

TEST(RenderHudText, ALayerTheMaskClearsHidesTheTextAndAnEmptyRunDrawsNothingWithoutBeingRefused) {
    RenderScene scene = black_scene();
    scene.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "A"), kWhite, /*layer=*/3u));
    RenderOptions hidden = plain();
    hidden.layer_mask = 0xFFFFFFFFu & ~(1u << 3u);
    EXPECT_EQ(draw(scene, hidden).lit(), 0);
    EXPECT_EQ(draw(scene, plain()).lit(), 24);
    RenderScene empty = black_scene();
    empty.hud.push_back(text_at(glm::vec2(4.0f, 4.0f), layout_hud_text(test_font(), "")));
    EXPECT_EQ(draw(empty, plain()).lit(), 0) << "an empty readout is a valid run that shows nothing";
}

TEST(RenderHudText, ARunThatCannotBeDrawnIsRefusedByNameBeforeAnyPixelIsWritten) {
    const auto refusal = [](RenderScene scene) {
        spade::Result<void> r;
        const Frame f = draw(scene, plain(), &r);
        EXPECT_FALSE(r.has_value());
        if (r.has_value()) return std::string();
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
        for (const uint8_t b : f.px) EXPECT_EQ(b, 0xABu) << "no pixel was written";
        return r.error().context;
    };
    const auto with_shape = [](SpriteShape s) {
        RenderScene scene = black_scene();
        HudElement e;
        e.shapes = {std::move(s)};
        scene.hud.push_back(std::move(e));
        return scene;
    };
    {  // no run
        SpriteShape s;
        s.kind = SpriteShapeKind::glyphs;
        s.fill = kWhite;
        const std::string why = refusal(with_shape(s));
        EXPECT_NE(why.find("hud[0].shapes[0]"), std::string::npos) << why;
        EXPECT_NE(why.find("run"), std::string::npos) << why;
    }
    {  // no fill
        SpriteShape s = text_shape(layout_hud_text(test_font(), "A"));
        s.fill.reset();
        const std::string why = refusal(with_shape(s));
        EXPECT_NE(why.find("hud[0].shapes[0]"), std::string::npos) << why;
        EXPECT_NE(why.find("fill"), std::string::npos) << why;
    }
    {  // a run with no font
        GlyphRun run = layout_hud_text(test_font(), "A");
        run.font.reset();
        const std::string why = refusal(with_shape(text_shape(run)));
        EXPECT_NE(why.find("font"), std::string::npos) << why;
    }
    {  // a quad whose atlas rectangle lies outside the atlas
        GlyphRun run = layout_hud_text(test_font(), "A");
        run.quads[0].ax = 30u;
        const std::string why = refusal(with_shape(text_shape(run)));
        EXPECT_NE(why.find("atlas"), std::string::npos) << why;
    }
    {  // an atlas whose size is not its width x height
        auto bad = std::make_shared<HudFont>(*test_font());
        bad->atlas.pop_back();
        GlyphRun run = layout_hud_text(test_font(), "A");
        run.font = bad;
        const std::string why = refusal(with_shape(text_shape(run)));
        EXPECT_NE(why.find("atlas"), std::string::npos) << why;
    }
    {  // too many glyphs
        GlyphRun run = layout_hud_text(test_font(), "A");
        const spade::render::GlyphQuad one = run.quads[0];  // a copy: assign(n, run.quads[0]) would hand the vector a reference into itself, which the standard leaves undefined and MSVC's debug checks stop on
        run.quads.assign(spade::render::kMaxGlyphsPerRun + 1u, one);
        const std::string why = refusal(with_shape(text_shape(run)));
        EXPECT_NE(why.find("glyph"), std::string::npos) << why;
    }
    {  // a value that is not finite
        GlyphRun run = layout_hud_text(test_font(), "A");
        run.quads[0].x = std::numeric_limits<float>::quiet_NaN();
        const std::string why = refusal(with_shape(text_shape(run)));
        EXPECT_NE(why.find("finite"), std::string::npos) << why;
    }
}

}  // namespace
