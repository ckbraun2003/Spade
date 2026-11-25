// ---------------------------------------------------------------------------
// test_render_layers_h4.cpp -- H4 (the lead's plan, 2026-11-24; docs/design/rendering/plans/2026-11-24-h4-trails-markers-layers.md): the layer gate on world-anchored
// polylines and sprites, on the CPU renderer, the reference the GL renderer is held to (tests/test_gpu_gl_renderer.cpp). FlowPolyline::layer and WorldSprite::layer are
// std::optional<uint8_t>: unset is always drawn whatever the mask; a set value 1 to 31 is drawn iff bit `layer` of RenderOptions::layer_mask is set (bit 0 is the ground
// grid's, so a layer of 0 is refused, and so is 32 or more). An item draws iff its slot bit AND its layer rule pass. Hidden items are still validated and still count in
// the budgets: a mask changes what draws, never what is accepted. The frame is test_render_hud_h1.cpp's: 33 x 33, camera 5 m back on the axis.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "render/flow_lines.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/sprites.hpp"

namespace {

using spade::render::Camera;
using spade::render::FlowPolyline;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render::RenderTarget;
using spade::render::SpriteColour;
using spade::render::SpriteShape;
using spade::render::SpriteShapeKind;
using spade::render::WorldSprite;

constexpr uint32_t kW = 33, kH = 33;
constexpr uint32_t kAll = 0xFFFFFFFFu;

struct Frame {
    std::vector<uint8_t> px;
    [[nodiscard]] int lit() const {
        int n = 0;
        for (size_t i = 0; i + 3u < px.size(); i += 4u) n += (px[i] != 0u || px[i + 1u] != 0u || px[i + 2u] != 0u) ? 1 : 0;
        return n;
    }
    [[nodiscard]] bool operator==(const Frame& o) const { return px == o.px; }
};

[[nodiscard]] RenderScene black_scene() {
    RenderScene scene;
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    return scene;
}

[[nodiscard]] Frame draw(const RenderScene& scene, RenderOptions options = {}, spade::Result<void>* result = nullptr) {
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

// The world overlays are off unless a test asks for them: the ground grid (layer 0) draws on the horizon row of this camera and would cover a line at height 0.
[[nodiscard]] RenderOptions with_mask(uint32_t mask, uint32_t slot = 0u, bool overlays = false) {
    RenderOptions o;
    o.layer_mask = mask;
    o.slot = slot;
    o.overlays = overlays;
    return o;
}

// A white line along x through the middle of the frame, at height `y` (metres).
[[nodiscard]] FlowPolyline line_at(float y, std::optional<uint8_t> layer = std::nullopt, uint32_t slots = kAll) {
    FlowPolyline p;
    p.points = {glm::vec3(-1.0f, y, 0.0f), glm::vec3(1.0f, y, 0.0f)};
    p.colours = {glm::vec3(1.0f), glm::vec3(1.0f)};
    p.layer = layer;
    p.slots = slots;
    return p;
}

[[nodiscard]] WorldSprite disc_at(float x, std::optional<uint8_t> layer = std::nullopt, uint32_t slots = 1u) {
    SpriteShape s;
    s.kind = SpriteShapeKind::circle;
    s.r = 2.0f;
    s.fill = SpriteColour{255, 255, 255, 255};
    s.aa = false;
    WorldSprite w;
    w.anchor = glm::dvec3(x, 0.0, 0.0);
    w.shapes = {s};
    w.layer = layer;
    w.slots = slots;
    return w;
}

[[nodiscard]] RenderScene with_line(FlowPolyline p) {
    RenderScene scene = black_scene();
    scene.flow_polylines.push_back(std::move(p));
    return scene;
}

[[nodiscard]] RenderScene with_sprite(WorldSprite w) {
    RenderScene scene = black_scene();
    scene.sprites.push_back(std::move(w));
    return scene;
}

constexpr uint32_t bit(uint32_t layer) { return 1u << layer; }

TEST(RenderLayersH4, ALayeredPolylineWithItsBitClearIsTheFrameWithoutItAndWithItSetIsTheUnlayeredFrame) {
    const Frame without = draw(black_scene(), with_mask(kAll));
    const Frame unlayered = draw(with_line(line_at(0.4f)), with_mask(kAll));
    ASSERT_GT(unlayered.lit(), 4) << "the line is in the frame";
    ASSERT_FALSE(unlayered == without);
    const RenderScene layered = with_line(line_at(0.4f, uint8_t{3}));
    EXPECT_TRUE(draw(layered, with_mask(kAll & ~bit(3))) == without) << "bit 3 clear: the frame is the scene's without the line, byte for byte";
    EXPECT_TRUE(draw(layered, with_mask(bit(3))) == unlayered) << "bit 3 set: the unlayered frame, byte for byte";
    EXPECT_TRUE(draw(layered, with_mask(kAll & ~bit(4))) == unlayered) << "another layer's bit clear does not hide it";
}

TEST(RenderLayersH4, ALayeredSpriteWithItsBitClearIsTheFrameWithoutItAndWithItSetIsTheUnlayeredFrame) {
    const Frame without = draw(black_scene(), with_mask(kAll));
    const Frame unlayered = draw(with_sprite(disc_at(0.0f)), with_mask(kAll));
    ASSERT_GT(unlayered.lit(), 4) << "the disc is in the frame";
    ASSERT_FALSE(unlayered == without);
    const RenderScene layered = with_sprite(disc_at(0.0f, uint8_t{7}));
    EXPECT_TRUE(draw(layered, with_mask(kAll & ~bit(7))) == without);
    EXPECT_TRUE(draw(layered, with_mask(bit(7))) == unlayered);
    EXPECT_TRUE(draw(layered, with_mask(kAll & ~bit(1))) == unlayered);
}

TEST(RenderLayersH4, AnUnsetLayerAlwaysDrawsWhateverTheMaskAndTheGroundGridHidingDoesNotHideIt) {
    const Frame line_default = draw(with_line(line_at(0.4f)), with_mask(kAll));
    const Frame sprite_default = draw(with_sprite(disc_at(0.0f)), with_mask(kAll));
    ASSERT_FALSE(line_default == draw(black_scene(), with_mask(kAll)));
    ASSERT_FALSE(sprite_default == draw(black_scene(), with_mask(kAll)));
    for (const uint32_t mask : {0u, kAll & ~1u, 1u, bit(5)}) {
        EXPECT_TRUE(draw(with_line(line_at(0.4f)), with_mask(mask)) == line_default) << "an unset polyline, mask " << mask;
        EXPECT_TRUE(draw(with_sprite(disc_at(0.0f)), with_mask(mask)) == sprite_default) << "an unset sprite, mask " << mask;
    }
    // the ground grid hidden (bit 0 clear), world overlays on: the grid is gone and the unset items are still drawn, over what the mask leaves
    for (const uint32_t mask : {kAll & ~1u, 0u}) {
        EXPECT_FALSE(draw(with_line(line_at(0.4f)), with_mask(mask, 0u, true)) == draw(black_scene(), with_mask(mask, 0u, true))) << "an unset polyline with the grid hidden, mask " << mask;
        EXPECT_FALSE(draw(with_sprite(disc_at(0.0f)), with_mask(mask, 0u, true)) == draw(black_scene(), with_mask(mask, 0u, true))) << "an unset sprite with the grid hidden, mask " << mask;
    }
}

TEST(RenderLayersH4, ALayerOfZeroOrAboveThirtyOneIsRefusedByNameAndAHiddenBadOneIsStillRefused) {
    const auto refusal = [](RenderScene scene, uint32_t mask) {
        spade::Result<void> r;
        const Frame f = draw(scene, with_mask(mask), &r);
        EXPECT_FALSE(r.has_value());
        if (r.has_value()) return std::string();
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
        for (const uint8_t b : f.px) EXPECT_EQ(b, 0xABu) << "no pixel was written";
        return r.error().context;
    };
    for (const uint32_t mask : {kAll, 0u}) {  // visible or hidden by the mask, the same refusal
        const std::string zero_line = refusal(with_line(line_at(0.4f, uint8_t{0})), mask);
        EXPECT_NE(zero_line.find("flow_polylines[0].layer"), std::string::npos) << zero_line;
        EXPECT_NE(zero_line.find("0 is the ground grid's"), std::string::npos) << zero_line;
        const std::string high_line = refusal(with_line(line_at(0.4f, uint8_t{32})), mask);
        EXPECT_NE(high_line.find("flow_polylines[0].layer"), std::string::npos) << high_line;
        EXPECT_NE(high_line.find("32 is above 31"), std::string::npos) << high_line;
        const std::string zero_sprite = refusal(with_sprite(disc_at(0.0f, uint8_t{0})), mask);
        EXPECT_NE(zero_sprite.find("sprites[0].layer"), std::string::npos) << zero_sprite;
        EXPECT_NE(zero_sprite.find("0 is the ground grid's"), std::string::npos) << zero_sprite;
        const std::string high_sprite = refusal(with_sprite(disc_at(0.0f, uint8_t{200})), mask);
        EXPECT_NE(high_sprite.find("sprites[0].layer"), std::string::npos) << high_sprite;
        EXPECT_NE(high_sprite.find("200 is above 31"), std::string::npos) << high_sprite;
    }
    // the first bad item is named by its index, after good ones
    RenderScene scene = black_scene();
    scene.flow_polylines = {line_at(0.4f), line_at(0.5f, uint8_t{2}), line_at(-0.5f, uint8_t{40})};
    const std::string third = refusal(scene, 0u);
    EXPECT_NE(third.find("flow_polylines[2].layer"), std::string::npos) << third;
}

TEST(RenderLayersH4, ASlotAndALayerBothHaveToPassForAPolyline) {
    const Frame without = draw(black_scene(), with_mask(kAll));
    const Frame unlayered_slot1 = draw(with_line(line_at(0.4f, std::nullopt, bit(1))), with_mask(kAll, 1u));
    ASSERT_FALSE(unlayered_slot1 == without);
    const RenderScene scene = with_line(line_at(0.4f, uint8_t{4}, bit(1)));
    EXPECT_TRUE(draw(scene, with_mask(kAll & ~bit(4), 0u)) == without) << "layer clear, slot 0: neither";
    EXPECT_TRUE(draw(scene, with_mask(kAll & ~bit(4), 1u)) == without) << "layer clear, slot 1: neither";
    EXPECT_TRUE(draw(scene, with_mask(bit(4), 0u)) == without) << "layer set, but the polyline is for slot 1 only";
    EXPECT_TRUE(draw(scene, with_mask(bit(4), 1u)) == unlayered_slot1) << "layer set, slot 1: drawn";
}

TEST(RenderLayersH4, ASlotAndALayerBothHaveToPassForASprite) {
    const Frame without = draw(black_scene(), with_mask(kAll));
    const Frame unlayered_slot1 = draw(with_sprite(disc_at(0.0f, std::nullopt, bit(1))), with_mask(kAll, 1u));
    ASSERT_FALSE(unlayered_slot1 == without);
    const RenderScene scene = with_sprite(disc_at(0.0f, uint8_t{9}, bit(1)));
    EXPECT_TRUE(draw(scene, with_mask(kAll & ~bit(9), 0u)) == without);
    EXPECT_TRUE(draw(scene, with_mask(kAll & ~bit(9), 1u)) == without);
    EXPECT_TRUE(draw(scene, with_mask(bit(9), 0u)) == without);
    EXPECT_TRUE(draw(scene, with_mask(bit(9), 1u)) == unlayered_slot1);
}

TEST(RenderLayersH4, TenThousandLayeredPolylinesWithEveryBitSetAreTheUnlayeredFrameByteForByte) {
    RenderScene layered = black_scene();
    RenderScene plain = black_scene();
    for (uint32_t i = 0; i < 10000u; ++i) {
        const float y = -0.8f + 1.6f * static_cast<float>(i % 100u) / 99.0f;
        layered.flow_polylines.push_back(line_at(y, static_cast<uint8_t>(1u + i % 31u)));
        plain.flow_polylines.push_back(line_at(y));
    }
    EXPECT_TRUE(draw(layered, with_mask(kAll)) == draw(plain, with_mask(kAll)));
}

}  // namespace
