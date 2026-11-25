// ---------------------------------------------------------------------------
// test_render_hud_h1.cpp -- H1 (the lead's plan, 2026-11-24; the screen-space half of KAT's drawing spec, P4): the screen-space draw list on the CPU renderer, the
// reference the GL renderer is held to (tests/test_gpu_gl_renderer.cpp). A HudElement is sprite shapes from one of the frame's six anchors plus an offset; it
// draws after the scene and the world overlays, in list order; its layer (0 to 31) and slots decide whether it draws, RenderOptions::layer_mask being the
// host's per-call visibility mask, layer 0 the ground grid's. The frame is test_render_sprites_s3.cpp's: 33 x 33, camera 5 m back on the axis.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "render/hud.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/sprites.hpp"

namespace {

using spade::render::Camera;
using spade::render::HudAnchor;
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

[[nodiscard]] Frame draw(const RenderScene& scene, RenderOptions options = {}, spade::Result<void>* result = nullptr, glm::vec3 camera_at = glm::vec3(0.0f, 0.0f, 5.0f)) {
    Frame f;
    f.px.assign(static_cast<size_t>(kW) * kH * 4u, 0xABu);
    RenderTarget target{.pixels = std::span<uint8_t>(f.px), .width = kW, .height = kH, .stride = kW * 4u};
    Camera camera;
    camera.position = camera_at;
    const spade::Result<void> r = spade::render::render(scene, camera, options, target);
    if (result != nullptr) {
        *result = r;
    } else {
        EXPECT_TRUE(r.has_value()) << r.error().context;
    }
    return f;
}

[[nodiscard]] SpriteShape disc(float r, SpriteColour fill, float x = 0.0f, float y = 0.0f) {
    SpriteShape s;
    s.kind = SpriteShapeKind::circle;
    s.x0 = x;
    s.y0 = y;
    s.r = r;
    s.fill = fill;
    s.aa = false;
    return s;
}

[[nodiscard]] HudElement element(HudAnchor anchor, glm::vec2 offset, std::vector<SpriteShape> shapes, uint32_t layer = 1u, uint32_t slots = 1u) {
    HudElement e;
    e.anchor = anchor;
    e.offset = offset;
    e.layer = layer;
    e.slots = slots;
    e.shapes = std::move(shapes);
    return e;
}

[[nodiscard]] RenderOptions no_overlays() {
    RenderOptions o;
    o.overlays = false;
    return o;
}

TEST(RenderHud, TheSixAnchorsAreTheFramesCornersAndEdgeMiddlesPlusTheOffsetTimesUiScale) {
    using spade::render::hud_anchor_point;
    const glm::vec2 none(0.0f);
    EXPECT_EQ(hud_anchor_point(HudAnchor::top_left, none, 100, 60, 1.0f), glm::dvec2(0.0, 0.0));
    EXPECT_EQ(hud_anchor_point(HudAnchor::top_centre, none, 100, 60, 1.0f), glm::dvec2(50.0, 0.0));
    EXPECT_EQ(hud_anchor_point(HudAnchor::top_right, none, 100, 60, 1.0f), glm::dvec2(100.0, 0.0));
    EXPECT_EQ(hud_anchor_point(HudAnchor::bottom_left, none, 100, 60, 1.0f), glm::dvec2(0.0, 60.0));
    EXPECT_EQ(hud_anchor_point(HudAnchor::bottom_centre, none, 100, 60, 1.0f), glm::dvec2(50.0, 60.0));
    EXPECT_EQ(hud_anchor_point(HudAnchor::bottom_right, none, 100, 60, 1.0f), glm::dvec2(100.0, 60.0));
    EXPECT_EQ(hud_anchor_point(HudAnchor::bottom_right, glm::vec2(-8.0f, -5.0f), 100, 60, 1.0f), glm::dvec2(92.0, 55.0)) << "x right, y down: a negative offset moves inward from the bottom right";
    EXPECT_EQ(hud_anchor_point(HudAnchor::top_left, glm::vec2(8.0f, 5.0f), 100, 60, 2.0f), glm::dvec2(16.0, 10.0)) << "the offset is logical px: ui_scale multiplies it";
    EXPECT_EQ(hud_anchor_point(HudAnchor::top_centre, glm::vec2(0.0f), 101, 60, 1.0f), glm::dvec2(50.5, 0.0)) << "an odd width's middle is a half pixel";
}

TEST(RenderHud, AnElementDrawsAtItsAnchorAndNowhereElse) {
    RenderScene scene = black_scene();
    scene.hud.push_back(element(HudAnchor::bottom_right, glm::vec2(-6.0f, -6.0f), {disc(2.0f, kWhite)}));
    const Frame f = draw(scene, no_overlays());
    EXPECT_FALSE(f.black(27, 27)) << "the circle's centre is (27, 27)";
    EXPECT_TRUE(f.black(5, 5));
    EXPECT_TRUE(f.black(16, 16)) << "the scene's own centre stays black";
    int outside = 0;
    for (uint32_t y = 0; y < kH; ++y) {
        for (uint32_t x = 0; x < kW; ++x) {
            if (!f.black(x, y) && (x < 24u || y < 24u || x > 30u || y > 30u)) ++outside;
        }
    }
    EXPECT_EQ(outside, 0);
    EXPECT_GT(f.lit(), 8);
}

TEST(RenderHud, AllSixAnchorsDrawTheirOwnCorner) {
    for (const HudAnchor a : {HudAnchor::top_left, HudAnchor::top_centre, HudAnchor::top_right, HudAnchor::bottom_left, HudAnchor::bottom_centre, HudAnchor::bottom_right}) {
        RenderScene scene = black_scene();
        scene.hud.push_back(element(a, glm::vec2(0.0f), {disc(3.0f, kWhite)}));
        const Frame f = draw(scene, no_overlays());
        const bool right = a == HudAnchor::top_right || a == HudAnchor::bottom_right, centre = a == HudAnchor::top_centre || a == HudAnchor::bottom_centre;
        const bool bottom = a == HudAnchor::bottom_left || a == HudAnchor::bottom_centre || a == HudAnchor::bottom_right;
        const uint32_t x = right ? kW - 2u : (centre ? kW / 2u : 1u), y = bottom ? kH - 2u : 1u;
        EXPECT_FALSE(f.black(x, y)) << "anchor " << static_cast<int>(a);
        EXPECT_GT(f.lit(), 4) << "anchor " << static_cast<int>(a);
    }
}

TEST(RenderHud, ALaterElementDrawsOverAnEarlierOneAndHudDrawsOverTheSceneOverlays) {
    RenderScene scene = black_scene();
    scene.hud.push_back(element(HudAnchor::top_left, glm::vec2(10.0f, 10.0f), {disc(4.0f, kRed)}));
    scene.hud.push_back(element(HudAnchor::top_left, glm::vec2(12.0f, 10.0f), {disc(3.0f, kWhite)}));
    const Frame f = draw(scene, no_overlays());
    EXPECT_EQ(f.rgb(12, 10), glm::ivec3(255, 255, 255)) << "list order is z: the second is on top";
    EXPECT_EQ(f.rgb(7, 10), glm::ivec3(230, 40, 40)) << "and the first still shows where the second is not";
    // The ground grid (overlay, layer 0) is under a HUD element drawn where the grid is.
    RenderScene with_grid = black_scene();
    with_grid.hud.push_back(element(HudAnchor::bottom_left, glm::vec2(0.0f, 0.0f), {[] {
                                       SpriteShape s;
                                       s.kind = SpriteShapeKind::rect;
                                       s.x0 = 0.0f;
                                       s.y0 = -33.0f;
                                       s.x1 = 33.0f;
                                       s.y1 = 33.0f;
                                       s.fill = SpriteColour{10, 200, 10, 255};
                                       s.aa = false;
                                       return s;
                                   }()}));
    RenderOptions grid_on;
    grid_on.overlays = true;
    const Frame g = draw(with_grid, grid_on, nullptr, glm::vec3(0.0f, 3.0f, 5.0f));
    for (uint32_t y = 0; y < kH; ++y) {
        for (uint32_t x = 0; x < kW; ++x) EXPECT_EQ(g.rgb(x, y), glm::ivec3(10, 200, 10)) << x << "," << y << ": the full-frame HUD plate is on top of everything";
    }
}

TEST(RenderHud, AHiddenLayerDrawsNothingAndShowingItAgainRestoresIdenticalPixels) {
    RenderScene scene = black_scene();
    scene.hud.push_back(element(HudAnchor::top_left, glm::vec2(8.0f, 8.0f), {disc(3.0f, kWhite)}, /*layer=*/1u));
    scene.hud.push_back(element(HudAnchor::bottom_right, glm::vec2(-8.0f, -8.0f), {disc(3.0f, kRed)}, /*layer=*/2u));
    RenderOptions all = no_overlays();
    const Frame shown = draw(scene, all);
    ASSERT_GT(shown.lit(), 8);
    RenderOptions hide1 = no_overlays();
    hide1.layer_mask = 0xFFFFFFFFu & ~(1u << 1u);
    const Frame no1 = draw(scene, hide1);
    EXPECT_TRUE(no1.black(8, 8)) << "layer 1 is hidden";
    EXPECT_FALSE(no1.black(25, 25)) << "layer 2 still shows";
    RenderOptions hide_both = no_overlays();
    hide_both.layer_mask = 0xFFFFFFFFu & ~(1u << 1u) & ~(1u << 2u);
    EXPECT_EQ(draw(scene, hide_both).lit(), 0) << "both hidden: a black frame";
    const Frame again = draw(scene, all);
    EXPECT_EQ(again.px, shown.px) << "showing it again restores the same pixels, byte for byte";
    RenderOptions only_layer5 = no_overlays();
    only_layer5.layer_mask = 1u << 5u;
    EXPECT_EQ(draw(scene, only_layer5).lit(), 0) << "a mask without the elements' layers draws neither";
}

TEST(RenderHud, LayerZeroIsTheGroundGrid) {
    const RenderScene scene = black_scene();
    RenderOptions on;
    on.overlays = true;
    const Frame with_grid = draw(scene, on, nullptr, glm::vec3(0.0f, 3.0f, 5.0f));
    ASSERT_GT(with_grid.lit(), 20) << "the grid is drawn when every layer is";
    RenderOptions off = on;
    off.layer_mask = 0xFFFFFFFFu & ~1u;
    const Frame without = draw(scene, off, nullptr, glm::vec3(0.0f, 3.0f, 5.0f));
    EXPECT_EQ(without.lit(), 0) << "bit 0 cleared: no grid, and nothing else in this scene";
    RenderOptions only0 = on;
    only0.layer_mask = 1u;
    EXPECT_EQ(draw(scene, only0, nullptr, glm::vec3(0.0f, 3.0f, 5.0f)).px, with_grid.px) << "bit 0 alone is the grid";
}

TEST(RenderHud, TheSlotMaskDecidesWhichCameraDrawsAnElement) {
    RenderScene scene = black_scene();
    scene.hud.push_back(element(HudAnchor::top_left, glm::vec2(8.0f, 8.0f), {disc(3.0f, kWhite)}, 1u, /*slots=*/0b10u));
    RenderOptions slot0 = no_overlays();
    slot0.slot = 0;
    EXPECT_EQ(draw(scene, slot0).lit(), 0) << "slot 0 is not in the mask";
    RenderOptions slot1 = no_overlays();
    slot1.slot = 1;
    EXPECT_GT(draw(scene, slot1).lit(), 8);
    RenderScene both = black_scene();
    both.hud.push_back(element(HudAnchor::top_left, glm::vec2(8.0f, 8.0f), {disc(3.0f, kWhite)}));
    EXPECT_GT(draw(both, slot0).lit(), 8) << "the default is slot 0 only";
    EXPECT_EQ(draw(both, slot1).lit(), 0);
}

TEST(RenderHud, ARoundedPlateKeepsItsCornersOffAndItsEdgesOnAndTheHairlineIsItsOwnColour) {
    SpriteShape plate;
    plate.kind = SpriteShapeKind::rrect;
    plate.x0 = 0.0f;
    plate.y0 = 0.0f;
    plate.x1 = 20.0f;
    plate.y1 = 12.0f;
    plate.r = 5.0f;
    plate.fill = SpriteColour{30, 40, 60, 255};
    plate.stroke = SpriteColour{200, 210, 220, 255};
    plate.stroke_px = 1.0f;
    plate.aa = false;
    RenderScene scene = black_scene();
    scene.hud.push_back(element(HudAnchor::top_left, glm::vec2(4.0f, 8.0f), {plate}));
    const Frame f = draw(scene, no_overlays());
    EXPECT_TRUE(f.black(4, 8)) << "the top-left corner pixel is outside the radius-5 rounding";
    EXPECT_TRUE(f.black(23, 8)) << "and the top-right";
    EXPECT_TRUE(f.black(4, 19)) << "and the bottom-left";
    EXPECT_FALSE(f.black(14, 14)) << "the middle is filled";
    EXPECT_EQ(f.rgb(14, 14), glm::ivec3(30, 40, 60));
    EXPECT_NE(f.rgb(14, 8), glm::ivec3(30, 40, 60)) << "the top edge row carries the hairline colour, not the fill";
    EXPECT_GT(f.rgb(14, 8).x, 100);
    EXPECT_FALSE(f.black(14, 8));
    EXPECT_FALSE(f.black(4, 14)) << "the left edge's middle is on";
    // alpha: a translucent plate over the red element under it
    RenderScene over = black_scene();
    over.hud.push_back(element(HudAnchor::top_left, glm::vec2(4.0f, 8.0f), {[] {
                                   SpriteShape s;
                                   s.kind = SpriteShapeKind::rect;
                                   s.x1 = 20.0f;
                                   s.y1 = 12.0f;
                                   s.fill = SpriteColour{200, 0, 0, 255};
                                   s.aa = false;
                                   return s;
                               }()}));
    SpriteShape glass = plate;
    glass.fill = SpriteColour{0, 0, 200, 128};
    glass.stroke.reset();
    over.hud.push_back(element(HudAnchor::top_left, glm::vec2(4.0f, 8.0f), {glass}));
    const glm::ivec3 mixed = draw(over, no_overlays()).rgb(14, 14);
    EXPECT_NEAR(mixed.x, 100, 2) << "source-over at half alpha: 200 * 0.5";
    EXPECT_NEAR(mixed.z, 100, 2);
}

TEST(RenderHud, TicksAreEvenlySpacedPerpendicularMarksAlongASegmentAndAroundAnArc) {
    using spade::render::make_hud_arc_ticks;
    using spade::render::make_hud_polyline;
    using spade::render::make_hud_ticks;
    const std::vector<SpriteShape> t = make_hud_ticks(glm::vec2(0.0f, 0.0f), glm::vec2(40.0f, 0.0f), 5u, 6.0f, kWhite, 1.0f);
    ASSERT_EQ(t.size(), 5u);
    for (size_t i = 0; i < t.size(); ++i) {
        EXPECT_EQ(t[i].kind, SpriteShapeKind::line);
        EXPECT_NEAR(t[i].x0, 10.0f * static_cast<float>(i), 1.0e-4f) << "evenly spaced, both ends included";
        EXPECT_NEAR(t[i].x1, t[i].x0, 1.0e-4f) << "perpendicular to a horizontal segment";
        EXPECT_NEAR(std::fabs(t[i].y1 - t[i].y0), 6.0f, 1.0e-4f);
        EXPECT_NEAR(t[i].y0 + t[i].y1, 0.0f, 1.0e-4f) << "centred on the segment";
        EXPECT_EQ(t[i].stroke->r, 255);
        EXPECT_EQ(t[i].cap, SpriteCap::flat);
    }
    EXPECT_TRUE(make_hud_ticks(glm::vec2(0.0f), glm::vec2(10.0f, 0.0f), 1u, 4.0f, kWhite, 1.0f).empty()) << "fewer than two marks make no ticks";
    const std::vector<SpriteShape> a = make_hud_arc_ticks(glm::vec2(10.0f, 10.0f), 8.0f, 0.0f, 90.0f, 4u, 3.0f, kWhite, 1.0f);
    ASSERT_EQ(a.size(), 4u);
    EXPECT_NEAR(a.front().x0, 18.0f, 1.0e-3f) << "0 degrees is 3 o'clock: the mark starts at radius 8 to the right of the centre";
    EXPECT_NEAR(a.front().x1, 21.0f, 1.0e-3f) << "and runs 3 px outward";
    EXPECT_NEAR(a.back().y0, 10.0f - 8.0f, 1.0e-3f) << "90 degrees counter-clockwise as the viewer sees it is straight UP the frame (y down)";
    const std::vector<glm::vec2> pts = {glm::vec2(0, 0), glm::vec2(5, 0), glm::vec2(5, 5), glm::vec2(9, 9)};
    const std::vector<SpriteShape> p = make_hud_polyline(pts, kRed, 2.0f);
    ASSERT_EQ(p.size(), 3u) << "n points, n - 1 segments";
    EXPECT_EQ(p[1].cap, SpriteCap::round);
    EXPECT_NEAR(p[2].x1, 9.0f, 1.0e-4f);
    EXPECT_TRUE(make_hud_polyline(std::span<const glm::vec2>(pts).first(1), kRed, 2.0f).empty());
}

TEST(RenderHud, AnElementThatCannotBeDrawnIsRefusedByNameBeforeAnyPixelIsWritten) {
    const auto refusal = [](RenderScene scene) {
        spade::Result<void> r;
        const Frame f = draw(scene, no_overlays(), &r);
        EXPECT_FALSE(r.has_value());
        if (r.has_value()) return std::string();
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
        for (const uint8_t b : f.px) EXPECT_EQ(b, 0xABu) << "no pixel was written";
        return r.error().context;
    };
    {
        RenderScene s = black_scene();
        s.hud.push_back(element(HudAnchor::top_left, glm::vec2(0.0f), {disc(2.0f, kWhite)}, /*layer=*/32u));
        const std::string why = refusal(s);
        EXPECT_NE(why.find("hud[0]"), std::string::npos) << why;
        EXPECT_NE(why.find("layer"), std::string::npos) << why;
    }
    {
        RenderScene s = black_scene();
        s.hud.push_back(element(HudAnchor::top_left, glm::vec2(0.0f), {disc(2.0f, kWhite)}));
        s.hud.push_back(element(HudAnchor::top_left, glm::vec2(0.0f), {}));
        const std::string why = refusal(s);
        EXPECT_NE(why.find("hud[1]"), std::string::npos) << why;
        EXPECT_NE(why.find("shapes"), std::string::npos) << why;
    }
    {
        RenderScene s = black_scene();
        SpriteShape bad;
        bad.kind = SpriteShapeKind::rrect;
        bad.x1 = 10.0f;
        bad.y1 = 6.0f;
        bad.r = -1.0f;
        bad.fill = kWhite;
        s.hud.push_back(element(HudAnchor::top_left, glm::vec2(0.0f), {bad}));
        const std::string why = refusal(s);
        EXPECT_NE(why.find("hud[0].shapes[0]"), std::string::npos) << why;
    }
    {
        RenderScene s = black_scene();
        HudElement e = element(HudAnchor::top_left, glm::vec2(0.0f), {disc(2.0f, kWhite)});
        e.anchor = static_cast<HudAnchor>(9);
        s.hud.push_back(e);
        const std::string why = refusal(s);
        EXPECT_NE(why.find("hud[0]"), std::string::npos) << why;
        EXPECT_NE(why.find("anchor"), std::string::npos) << why;
    }
    {
        RenderScene s = black_scene();
        s.hud.assign(spade::render::kMaxHudElements + 1u, element(HudAnchor::top_left, glm::vec2(0.0f), {disc(1.0f, kWhite)}));
        EXPECT_NE(refusal(s).find("hud"), std::string::npos);
    }
}

TEST(RenderHud, ASensorModeTakesNoHudElementsAndSaysSo) {
    RenderScene s = black_scene();
    s.hud.push_back(element(HudAnchor::top_left, glm::vec2(0.0f), {disc(2.0f, kWhite)}));
    RenderOptions o = no_overlays();
    o.mode = spade::render::DrawMode::depth;
    o.depth.near_m = 0.1f;
    o.depth.far_m = 20.0f;
    spade::Result<void> r;
    (void)draw(s, o, &r);
    ASSERT_FALSE(r.has_value());
    EXPECT_NE(r.error().context.find("hud"), std::string::npos) << r.error().context;
}

}  // namespace
