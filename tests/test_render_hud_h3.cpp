// ---------------------------------------------------------------------------
// test_render_hud_h3.cpp -- H3 (the lead's plan, approved 2026-11-25; docs/design/rendering/plans/2026-11-25-h3-hud-minimap.md): the per-element clip box on the
// screen-space draw list, on the CPU renderer, the reference the GL renderer is held to (tests/test_gpu_gl_renderer.cpp). HudElement::clip is a box in the element's
// own px (x right, y down, from the anchor point plus offset), times RenderOptions::ui_scale; every shape of the element, glyph runs included, is drawn only where the
// pixel's centre is inside [x, x + w) x [y, y + h) and inside the frame, and a pixel inside is exactly the unclipped element's. Unset: H1 as it was. A clip that cannot be
// drawn is refused by name before any pixel is written, hidden elements too. The frame is test_render_hud_h1.cpp's: 33 x 33.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <cmath>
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
using spade::render::HudAnchor;
using spade::render::HudClip;
using spade::render::HudElement;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render::RenderTarget;
using spade::render::SpriteCap;
using spade::render::SpriteColour;
using spade::render::SpriteShape;
using spade::render::SpriteShapeKind;

constexpr uint32_t kW = 33, kH = 33;
constexpr SpriteColour kWhite{255, 255, 255, 255};
constexpr SpriteColour kRed{230, 40, 40, 255};

struct Frame {
    std::vector<uint8_t> px;
    [[nodiscard]] bool black(uint32_t x, uint32_t y) const {
        const size_t i = (static_cast<size_t>(y) * kW + x) * 4u;
        return px[i] == 0u && px[i + 1u] == 0u && px[i + 2u] == 0u;
    }
    [[nodiscard]] bool same_pixel(const Frame& o, uint32_t x, uint32_t y) const {
        const size_t i = (static_cast<size_t>(y) * kW + x) * 4u;
        return px[i] == o.px[i] && px[i + 1u] == o.px[i + 1u] && px[i + 2u] == o.px[i + 2u];
    }
    [[nodiscard]] bool operator==(const Frame& o) const { return px == o.px; }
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

[[nodiscard]] Frame draw(const RenderScene& scene, RenderOptions options = plain(), spade::Result<void>* result = nullptr) {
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

// A font of one solid 4 x 6 block, 'A', advance 5, drawn from a 8 x 8 atlas.
[[nodiscard]] std::shared_ptr<const spade::render::HudFont> block_font() {
    auto f = std::make_shared<spade::render::HudFont>();
    f->atlas_w = 8u;
    f->atlas_h = 8u;
    f->atlas.assign(64u, 0u);
    for (uint32_t row = 0; row < 6u; ++row) {
        for (uint32_t col = 0; col < 4u; ++col) f->atlas[row * 8u + col] = 255u;
    }
    spade::render::HudGlyph g;
    g.code = 'A';
    g.ax = 0;
    g.ay = 0;
    g.w = 4;
    g.h = 6;
    g.bearing_x = 0.0f;
    g.bearing_y = -6.0f;
    g.advance = 5.0f;
    f->glyphs.push_back(g);
    f->pixel_height = 8.0f;
    f->ascent = 6.0f;
    f->line_height = 8.0f;
    return f;
}

// One shape of every kind, each drawn across the box (8, 8, 10, 10) (frame px with the element at the top-left corner and no offset), so each is cut by it.
[[nodiscard]] std::vector<std::pair<const char*, SpriteShape>> shapes_across_the_box() {
    std::vector<std::pair<const char*, SpriteShape>> out;
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::circle;
        s.x0 = 13.0f;
        s.y0 = 13.0f;
        s.r = 9.0f;
        s.fill = kWhite;
        out.emplace_back("circle", s);
    }
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::rect;
        s.x0 = 3.0f;
        s.y0 = 4.0f;
        s.x1 = 20.0f;
        s.y1 = 18.0f;
        s.fill = kRed;
        s.aa = false;
        out.emplace_back("rect", s);
    }
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::rrect;
        s.x0 = 4.0f;
        s.y0 = 5.0f;
        s.x1 = 22.0f;
        s.y1 = 16.0f;
        s.r = 4.0f;
        s.fill = kWhite;
        s.stroke = kRed;
        s.stroke_px = 2.0f;
        out.emplace_back("rrect", s);
    }
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::line;
        s.x0 = 2.0f;
        s.y0 = 22.0f;
        s.x1 = 26.0f;
        s.y1 = 3.0f;
        s.stroke = kWhite;
        s.stroke_px = 3.0f;
        s.cap = SpriteCap::round;
        out.emplace_back("line", s);
    }
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::polygon;
        s.points = {glm::vec2(4.0f, 24.0f), glm::vec2(14.0f, 3.0f), glm::vec2(26.0f, 24.0f)};
        s.fill = kRed;
        out.emplace_back("polygon", s);
    }
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::arc;
        s.x0 = 13.0f;
        s.y0 = 13.0f;
        s.r = 8.0f;
        s.start_deg = 20.0f;
        s.span_deg = 300.0f;
        s.stroke = kWhite;
        s.stroke_px = 3.0f;
        s.cap = SpriteCap::round;
        out.emplace_back("arc", s);
    }
    {
        SpriteShape s;
        s.kind = SpriteShapeKind::glyphs;
        s.fill = kWhite;
        s.x0 = 0.0f;
        s.y0 = 10.0f;  // the four blocks span x 0..19, y 10..16: across the box's left and right edges (x 8, 18), inside its rows (8..18)
        s.run = std::make_shared<const spade::render::GlyphRun>(spade::render::layout_hud_text(block_font(), "AAAA"));
        out.emplace_back("glyphs", s);
    }
    return out;
}

[[nodiscard]] HudElement element(std::vector<SpriteShape> shapes, std::optional<HudClip> clip = std::nullopt, HudAnchor anchor = HudAnchor::top_left, glm::vec2 offset = glm::vec2(0.0f),
                                 uint32_t layer = 1u, uint32_t slots = 1u) {
    HudElement e;
    e.anchor = anchor;
    e.offset = offset;
    e.layer = layer;
    e.slots = slots;
    e.shapes = std::move(shapes);
    e.clip = clip;
    return e;
}

[[nodiscard]] RenderScene with(HudElement e) {
    RenderScene scene = black_scene();
    scene.hud.push_back(std::move(e));
    return scene;
}

// Every pixel outside [x0, x1) x [y0, y1) is black, every pixel inside is the unclipped frame's; and the unclipped frame has lit pixels on both sides (the test means something).
void expect_cut_at(const Frame& clipped, const Frame& unclipped, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1, const std::string& what) {
    int lit_inside = 0, lit_outside = 0;
    for (uint32_t y = 0; y < kH; ++y) {
        for (uint32_t x = 0; x < kW; ++x) {
            const bool inside = x >= x0 && x < x1 && y >= y0 && y < y1;
            if (inside) {
                EXPECT_TRUE(clipped.same_pixel(unclipped, x, y)) << what << ": inside the box, pixel (" << x << ", " << y << ") is the unclipped one";
                lit_inside += unclipped.black(x, y) ? 0 : 1;
            } else {
                EXPECT_TRUE(clipped.black(x, y)) << what << ": outside the box, pixel (" << x << ", " << y << ") is black";
                lit_outside += unclipped.black(x, y) ? 0 : 1;
            }
        }
    }
    EXPECT_GT(lit_inside, 3) << what << ": the shape reaches the inside of the box";
    EXPECT_GT(lit_outside, 3) << what << ": and the unclipped shape reaches outside it";
}

TEST(RenderHudH3, EveryShapeKindIsCutAtTheBoxAndEqualToTheUnclippedElementInsideIt) {
    for (const auto& [name, shape] : shapes_across_the_box()) {
        const Frame unclipped = draw(with(element({shape})));
        const Frame clipped = draw(with(element({shape}, HudClip{8.0f, 8.0f, 10.0f, 10.0f})));
        expect_cut_at(clipped, unclipped, 8u, 8u, 18u, 18u, name);
    }
}

TEST(RenderHudH3, ABoxThatHoldsNoneOfTheElementsShapesDrawsNothing) {
    SpriteShape far_disc;
    far_disc.kind = SpriteShapeKind::circle;
    far_disc.x0 = 26.0f;
    far_disc.y0 = 26.0f;
    far_disc.r = 3.0f;
    far_disc.fill = kWhite;
    const Frame without = draw(black_scene());
    const Frame unclipped = draw(with(element({far_disc})));
    ASSERT_FALSE(unclipped == without);
    EXPECT_TRUE(draw(with(element({far_disc}, HudClip{0.0f, 0.0f, 6.0f, 6.0f}))) == without);
}

TEST(RenderHudH3, TheBoxScalesWithUiScaleAndIsMeasuredFromTheAnchorPointPlusTheOffset) {
    SpriteShape disc;
    disc.kind = SpriteShapeKind::circle;
    disc.x0 = 6.0f;
    disc.y0 = 6.0f;
    disc.r = 6.0f;
    disc.fill = kWhite;
    {  // ui_scale 2, top-left, offset (3, 3): the origin is (6, 6), the box (4, 4, 6, 6) is frame px [14, 26)
        const RenderOptions options = plain(2.0f);
        const Frame unclipped = draw(with(element({disc}, std::nullopt, HudAnchor::top_left, glm::vec2(3.0f, 3.0f))), options);
        const Frame clipped = draw(with(element({disc}, HudClip{4.0f, 4.0f, 6.0f, 6.0f}, HudAnchor::top_left, glm::vec2(3.0f, 3.0f))), options);
        expect_cut_at(clipped, unclipped, 14u, 14u, 26u, 26u, "ui_scale 2");
    }
    {  // bottom-right with a negative offset: the origin is (33 - 20, 33 - 20) = (13, 13), the box (2, 2, 10, 10) is frame px [15, 25)
        SpriteShape big = disc;
        big.x0 = 5.0f;
        big.y0 = 5.0f;
        big.r = 9.0f;
        const Frame unclipped = draw(with(element({big}, std::nullopt, HudAnchor::bottom_right, glm::vec2(-20.0f, -20.0f))));
        const Frame clipped = draw(with(element({big}, HudClip{2.0f, 2.0f, 10.0f, 10.0f}, HudAnchor::bottom_right, glm::vec2(-20.0f, -20.0f))));
        expect_cut_at(clipped, unclipped, 15u, 15u, 25u, 25u, "bottom_right");
    }
}

TEST(RenderHudH3, AnUnsetClipIsTheH1FrameAndABoxBiggerThanTheFrameChangesNothing) {
    for (const auto& [name, shape] : shapes_across_the_box()) {
        const Frame unset = draw(with(element({shape})));
        const Frame huge = draw(with(element({shape}, HudClip{-1000.0f, -1000.0f, 2000.0f, 2000.0f})));
        EXPECT_TRUE(unset == huge) << name << ": a box that holds the whole frame is no clip";
    }
}

TEST(RenderHudH3, AClipThatCannotBeDrawnIsRefusedByNameAndAHiddenOneToo) {
    const auto refusal = [](HudClip clip, uint32_t layer_mask) {
        SpriteShape disc;
        disc.kind = SpriteShapeKind::circle;
        disc.r = 3.0f;
        disc.fill = kWhite;
        RenderOptions options = plain();
        options.layer_mask = layer_mask;
        spade::Result<void> r;
        const Frame f = draw(with(element({disc}, clip)), options, &r);
        EXPECT_FALSE(r.has_value());
        if (r.has_value()) return std::string();
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
        for (const uint8_t b : f.px) EXPECT_EQ(b, 0xABu) << "no pixel was written";
        return r.error().context;
    };
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float inf = std::numeric_limits<float>::infinity();
    for (const uint32_t mask : {0xFFFFFFFFu, 0u}) {  // drawn or hidden by the layer mask: the same refusal
        const std::string zero_w = refusal(HudClip{0.0f, 0.0f, 0.0f, 5.0f}, mask);
        EXPECT_NE(zero_w.find("hud[0].clip"), std::string::npos) << zero_w;
        EXPECT_NE(zero_w.find("above 0"), std::string::npos) << zero_w;
        EXPECT_NE(refusal(HudClip{0.0f, 0.0f, 5.0f, -1.0f}, mask).find("above 0"), std::string::npos);
        EXPECT_NE(refusal(HudClip{nan, 0.0f, 5.0f, 5.0f}, mask).find("finite"), std::string::npos);
        EXPECT_NE(refusal(HudClip{0.0f, inf, 5.0f, 5.0f}, mask).find("finite"), std::string::npos);
        EXPECT_NE(refusal(HudClip{0.0f, 0.0f, nan, 5.0f}, mask).find("finite"), std::string::npos);
        const std::string over = refusal(HudClip{0.0f, 0.0f, 20000.0f, 5.0f}, mask);
        EXPECT_NE(over.find("16384"), std::string::npos) << over;
    }
}

TEST(RenderHudH3, ATwoSlotInsetKeepsItsClipAndTheLayerMaskStillHidesIt) {
    SpriteShape disc;
    disc.kind = SpriteShapeKind::circle;
    disc.x0 = 13.0f;
    disc.y0 = 13.0f;
    disc.r = 9.0f;
    disc.fill = kWhite;
    RenderScene scene = black_scene();
    scene.hud.push_back(element({disc}, HudClip{8.0f, 8.0f, 10.0f, 10.0f}, HudAnchor::top_left, glm::vec2(0.0f), 3u, 0b10u));  // the inset: layer 3, slot 1
    const Frame without = draw(black_scene());
    RenderOptions main_view = plain();  // slot 0
    EXPECT_TRUE(draw(scene, main_view) == without) << "the main view's slot does not draw the inset";
    RenderOptions inset_view = plain();
    inset_view.slot = 1u;
    const Frame shown = draw(scene, inset_view);
    EXPECT_FALSE(shown == without);
    RenderScene unclipped_scene = black_scene();
    unclipped_scene.hud.push_back(element({disc}, std::nullopt, HudAnchor::top_left, glm::vec2(0.0f), 3u, 0b10u));
    expect_cut_at(shown, draw(unclipped_scene, inset_view), 8u, 8u, 18u, 18u, "the inset");
    inset_view.layer_mask = 0xFFFFFFFFu & ~(1u << 3u);
    EXPECT_TRUE(draw(scene, inset_view) == without) << "layer 3 hidden: the clipped inset is not drawn";
}

}  // namespace
