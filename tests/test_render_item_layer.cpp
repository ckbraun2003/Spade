// test_render_item_layer.cpp -- DrawItem::layer on the CPU renderer (the prop layer slice; Test/Docs' bars PL1, PL2, PL3, PL3b, PL3c, PL3d, kat-bars/bars-1-3-draft.md section 2b; the plan is
// docs/design/rendering/plans/2026-12-01-prop-layer.md). The rule is render/layer_gate.hpp's: an UNSET layer always draws; a layer of 1 to 31 draws iff that bit of RenderOptions::layer_mask is set;
// 0 and 32 or more are refused by name before any pixel. HIDDEN MEANS ABSENT: a masked item leaves no colour, depth or shadow, so its frame EQUALS, byte for byte, the frame of the scene built without
// it. Each test names its bar ids on its first line. The scenes are flat unlit quads on a black sky (33 x 33, the camera 5 m back on the axis), so the bytes are exact.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "render/camera_frame.hpp"
#include "render/ray_scene.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/shadow.hpp"
#include "world/sdf.hpp"

namespace {

using spade::render::Camera;
using spade::render::DrawItem;
using spade::render::DrawMode;
using spade::render::Material;
using spade::render::MeshData;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render::RenderTarget;

constexpr uint32_t kW = 33, kH = 33;
constexpr uint32_t kAll = 0xFFFFFFFFu;
constexpr uint32_t kBit3 = 1u << 3u;

struct Frame {
    std::vector<uint8_t> px;
    [[nodiscard]] glm::ivec3 rgb(uint32_t x, uint32_t y) const {
        const size_t i = (static_cast<size_t>(y) * kW + x) * 4u;
        return glm::ivec3(px[i + 2], px[i + 1], px[i + 0]);
    }
    [[nodiscard]] bool operator==(const Frame& o) const { return px == o.px; }
};

[[nodiscard]] Camera camera_at(const glm::vec3& p) {
    Camera c;
    c.position = p;
    return c;
}

[[nodiscard]] Frame draw(const RenderScene& scene, RenderOptions options, const Camera& camera = camera_at(glm::vec3(0.0f, 0.0f, 5.0f)), spade::Result<void>* result = nullptr) {
    Frame f;
    f.px.assign(static_cast<size_t>(kW) * kH * 4u, 0xABu);
    RenderTarget target{.pixels = std::span<uint8_t>(f.px), .width = kW, .height = kH, .stride = kW * 4u};
    options.overlays = false;
    const spade::Result<void> r = spade::render::render(scene, camera, options, target);
    if (result != nullptr) {
        *result = r;
    } else {
        EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    }
    return f;
}

[[nodiscard]] RenderOptions mask(uint32_t layer_mask, DrawMode mode = DrawMode::shaded) {
    RenderOptions o;
    o.mode = mode;
    o.layer_mask = layer_mask;
    o.shadows = false;
    o.depth = spade::render::DepthRange{.near_m = 0.5f, .far_m = 12.0f};
    return o;
}

// A quad of half-width 2 facing +Z, one submesh on material 0.
[[nodiscard]] MeshData quad_mesh(float h = 2.0f) {
    MeshData m;
    m.positions = {{h, -h, 0.0f}, {h, h, 0.0f}, {-h, h, 0.0f}, {-h, -h, 0.0f}};
    m.normals.assign(4, glm::vec3(0.0f, 0.0f, 1.0f));
    m.indices = {0, 1, 2, 0, 2, 3};
    m.submesh_first_index = {0};
    m.submesh_index_count = {6};
    m.submesh_material = {0};
    return m;
}

struct Piece {
    glm::vec4 colour;
    float z = 0.0f;
    float x = 0.0f;
    std::optional<uint8_t> layer{};
    bool dynamic = false;
    bool see_through = false;
};

constexpr glm::vec4 kRed{1.0f, 0.0f, 0.0f, 1.0f};
constexpr glm::vec4 kBlue{0.0f, 0.0f, 1.0f, 1.0f};
constexpr glm::vec4 kGreenGlass{0.0f, 1.0f, 0.0f, 0.5f};

// One shared quad mesh, one unlit material a piece, black sky; each piece is labelled by its index.
[[nodiscard]] RenderScene scene_of(const std::vector<Piece>& pieces) {
    RenderScene scene;
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    scene.meshes.push_back(quad_mesh());
    scene.materials.push_back(Material{});
    for (size_t i = 0; i < pieces.size(); ++i) {
        const Piece& p = pieces[i];
        scene.materials.push_back(Material{.base_color = p.colour, .shading = 1});
        DrawItem item;
        item.mesh_index = 0;
        item.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(p.x, 0.0f, p.z));
        item.material_override = static_cast<uint32_t>(scene.materials.size() - 1u);
        item.see_through = p.see_through;
        item.layer = p.layer;
        item.object_label = spade::render::intern_label(scene, "piece " + std::to_string(i));
        (p.dynamic ? scene.dynamics : scene.statics).push_back(item);
    }
    return scene;
}

// The same pieces without those on a layer in the hidden set: what "built WITHOUT the masked item" means.
[[nodiscard]] std::vector<Piece> without_hidden(std::vector<Piece> pieces, uint32_t layer_mask) {
    pieces.erase(std::remove_if(pieces.begin(), pieces.end(),
                                [&](const Piece& p) { return p.layer.has_value() && ((layer_mask >> *p.layer) & 1u) == 0u; }),
                 pieces.end());
    return pieces;
}

}  // namespace

// PL1 (the field; unset is always drawn). A scene with no layered item renders the same under any mask (including 0), and an item whose layer is in the mask draws as an unlayered one does.
TEST(RenderItemLayer, PL1AnUnlayeredSceneIgnoresEveryMaskAndALayeredItemInTheMaskDrawsAsBefore) {
    const std::vector<Piece> plain = {{kBlue, -3.0f}, {kRed, 0.0f}};
    const Frame all = draw(scene_of(plain), mask(kAll));
    EXPECT_NE(all.rgb(16, 16), glm::ivec3(0, 0, 0));
    for (const uint32_t m : {0u, 1u, 0x2u, 0xFFFFFFFEu}) EXPECT_TRUE(all == draw(scene_of(plain), mask(m))) << "mask " << m;
    std::vector<Piece> layered = plain;
    layered[1].layer = 3;
    EXPECT_TRUE(all == draw(scene_of(layered), mask(kBit3))) << "layer 3 in the mask: drawn as an unlayered item";
    EXPECT_TRUE(all == draw(scene_of(layered), mask(kAll)));
}

// PL2 (refusal by name, before any pixel, whatever the mask). A layer of 0 or 32 and more is refused with H4's words, named statics[i].layer / dynamics[i].layer, drawn or hidden, and the target is
// untouched (every byte still the fill).
TEST(RenderItemLayer, PL2ABadLayerIsRefusedByNameBeforeAnyPixelWhateverTheMask) {
    const auto refusal = [](std::vector<Piece> pieces, uint32_t m) {
        spade::Result<void> r;
        const Frame f = draw(scene_of(pieces), mask(m), camera_at(glm::vec3(0.0f, 0.0f, 5.0f)), &r);
        EXPECT_FALSE(r.has_value()) << "accepted";
        if (r.has_value()) return std::string();
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
        for (const uint8_t b : f.px) {
            if (b != 0xABu) {
                ADD_FAILURE() << "a pixel was written on a refusal";
                break;
            }
        }
        return r.error().context;
    };
    for (const uint32_t m : {kAll, 0u, 1u}) {  // drawn or hidden by the mask: the same refusal
        std::vector<Piece> zero = {{kBlue, -3.0f}, {kRed, 0.0f}};
        zero[1].layer = 0;
        const std::string a = refusal(zero, m);
        EXPECT_NE(a.find("statics[1].layer"), std::string::npos) << a;
        EXPECT_NE(a.find("0 is the ground grid's; use 1 to 31 or leave it unset"), std::string::npos) << a;
        std::vector<Piece> big = {{kRed, 0.0f}};
        big[0].dynamic = true;
        big[0].layer = 32;
        const std::string b = refusal(big, m);
        EXPECT_NE(b.find("dynamics[0].layer"), std::string::npos) << b;
        EXPECT_NE(b.find("32 is above 31; use 1 to 31 or leave it unset"), std::string::npos) << b;
    }
}

// PL3 (draw gate; hidden means absent), the opaque static. Near box on layer 3: the mask without bit 3 gives the frame of the scene built without it (the far box shows), the mask with it gives both.
TEST(RenderItemLayer, PL3AMaskedStaticIsAbsentPixelForPixel) {
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
    pieces[1].layer = 3;
    const Frame hidden = draw(scene_of(pieces), mask(~kBit3));
    EXPECT_TRUE(hidden == draw(scene_of(without_hidden(pieces, ~kBit3)), mask(~kBit3))) << "the masked frame is the frame without the item";
    EXPECT_EQ(hidden.rgb(16, 16), glm::ivec3(0, 0, 255)) << "the far box shows";
    const Frame shown = draw(scene_of(pieces), mask(kBit3));
    EXPECT_EQ(shown.rgb(16, 16), glm::ivec3(255, 0, 0));
    EXPECT_FALSE(shown == hidden);
    EXPECT_TRUE(draw(scene_of(pieces), mask(0u)) == hidden) << "mask 0 hides every layered item";
}

// PL3, a dynamic item.
TEST(RenderItemLayer, PL3AMaskedDynamicItemIsAbsentPixelForPixel) {
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
    pieces[1].layer = 3;
    pieces[1].dynamic = true;
    const Frame hidden = draw(scene_of(pieces), mask(~kBit3));
    EXPECT_TRUE(hidden == draw(scene_of(without_hidden(pieces, ~kBit3)), mask(~kBit3)));
    EXPECT_EQ(hidden.rgb(16, 16), glm::ivec3(0, 0, 255));
    EXPECT_EQ(draw(scene_of(pieces), mask(kBit3)).rgb(16, 16), glm::ivec3(255, 0, 0));
}

// PL3, the see-through pass: a see-through item on layer 3 over an opaque one.
TEST(RenderItemLayer, PL3AMaskedSeeThroughItemIsAbsentPixelForPixel) {
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kGreenGlass, 0.0f}};
    pieces[1].layer = 3;
    pieces[1].see_through = true;
    const Frame hidden = draw(scene_of(pieces), mask(~kBit3));
    EXPECT_TRUE(hidden == draw(scene_of(without_hidden(pieces, ~kBit3)), mask(~kBit3)));
    EXPECT_EQ(hidden.rgb(16, 16), glm::ivec3(0, 0, 255)) << "no green over the blue";
    EXPECT_NE(draw(scene_of(pieces), mask(kBit3)).rgb(16, 16), glm::ivec3(0, 0, 255)) << "with the bit the glass tints it";
}

// PL3, a CSG-marched subtree through its draw item: a box marched at the origin, its static (an empty mesh) on layer 3. Masked: the frame of the scene with no subtree at all.
TEST(RenderItemLayer, PL3AMaskedCsgSubtreeIsAbsentPixelForPixel) {
    const auto make = [](bool with_subtree, std::optional<uint8_t> layer) {
        RenderScene scene;
        scene.lighting.sky_zenith = glm::vec3(0.0f);
        scene.lighting.sky_horizon = glm::vec3(0.0f);
        scene.bounds = spade::render::Aabb{.min = glm::vec3(-50.0f), .max = glm::vec3(50.0f)};
        scene.materials = {Material{}};
        scene.meshes.push_back(MeshData{});
        DrawItem item;
        item.mesh_index = 0;
        item.layer = layer;
        scene.statics.push_back(item);
        if (with_subtree) {
            spade::SdfProgram box;
            spade::SdfTransform at;
            at.world_to_local = glm::mat4(1.0f);
            box.transforms.push_back(at);
            spade::SdfNode node{};
            node.kind = static_cast<uint32_t>(spade::SdfPrim::box);
            node.params = glm::vec4(0.8f, 0.8f, 0.8f, 0.0f);
            box.nodes.push_back(node);
            scene.csg_subtrees.push_back(spade::render::CsgSubtree{
                .program = box, .bounds = spade::render::Aabb{.min = glm::vec3(-0.9f), .max = glm::vec3(0.9f)}, .draw_item = 0});
        }
        return scene;
    };
    const Frame hidden = draw(make(true, 3), mask(~kBit3));
    const Frame none = draw(make(false, std::nullopt), mask(~kBit3));
    EXPECT_TRUE(hidden == none) << "the masked march is absent";
    const Frame shown = draw(make(true, 3), mask(kBit3));
    EXPECT_FALSE(shown == none) << "with the bit the box is marched";
    EXPECT_TRUE(shown == draw(make(true, std::nullopt), mask(~kBit3))) << "and equals the unlayered subtree";
}

// PL3, every mode of render(): wireframe, depth, normals and segmentation drop a masked item as shaded does.
TEST(RenderItemLayer, PL3TheWireframeAndSensorModesDropAMaskedItemToo) {
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
    pieces[1].layer = 3;
    for (const DrawMode mode : {DrawMode::wireframe, DrawMode::depth, DrawMode::normals, DrawMode::segmentation}) {
        const Frame hidden = draw(scene_of(pieces), mask(~kBit3, mode));
        EXPECT_TRUE(hidden == draw(scene_of(without_hidden(pieces, ~kBit3)), mask(~kBit3, mode))) << "mode " << static_cast<int>(mode);
        EXPECT_FALSE(hidden == draw(scene_of(pieces), mask(kBit3, mode))) << "mode " << static_cast<int>(mode) << ": the bit shows the item";
    }
}

// ---- shadows ----

namespace {

// A ground plane at y = 0, a sun from the upper left, and a horizontal 2 x 2 caster 1.5 m up on `layer` (static, or dynamic), seen from above at 45 degrees. The map is built from THIS scene's bounds, which
// the reference scene (no caster) shares, so a hidden caster must give the reference's frame exactly.
[[nodiscard]] RenderScene shadow_scene(bool with_caster, bool dynamic, std::optional<uint8_t> layer) {
    RenderScene scene;
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-6.0f), .max = glm::vec3(6.0f)};
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    scene.lighting.sun_direction = glm::normalize(glm::vec3(0.5f, 1.0f, 0.35f));
    scene.materials = {Material{.base_color = glm::vec4(0.8f, 0.8f, 0.8f, 1.0f), .shading = 0}};
    scene.meshes.push_back(quad_mesh(1.0f));
    spade::render::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    g.offset = 0.0f;
    g.material = 0;
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    if (with_caster) {
        DrawItem item;
        item.mesh_index = 0;
        item.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.5f, 0.0f)) * glm::mat4_cast(glm::angleAxis(-1.5707964f, glm::vec3(1.0f, 0.0f, 0.0f)));
        item.layer = layer;
        (dynamic ? scene.dynamics : scene.statics).push_back(item);
    }
    const spade::Result<spade::render::ShadowMap> map = spade::render::build_static_shadow_map(scene, 256);
    EXPECT_TRUE(map.has_value());
    if (map) scene.static_shadow = *map;
    return scene;
}

[[nodiscard]] Camera shadow_camera() {
    Camera c;
    c.position = glm::vec3(0.0f, 7.0f, 7.0f);
    c.orientation = glm::angleAxis(-0.7853982f, glm::vec3(1.0f, 0.0f, 0.0f));
    return c;
}

[[nodiscard]] RenderOptions shadow_options(uint32_t layer_mask) {
    RenderOptions o;
    o.layer_mask = layer_mask;
    o.shadows = true;
    o.overlays = false;
    return o;
}

}  // namespace

// PL3b (no shadow from a hidden item). A static caster on layer 3 over the ground: with bit 3 masked the frame equals the frame of the scene without the caster (no shadow, no caster), with the bit the
// shadow is there; the same for a dynamic caster.
TEST(RenderItemLayer, PL3bAHiddenCasterLeavesNoShadow) {
    for (const bool dynamic : {false, true}) {
        const RenderScene with = shadow_scene(true, dynamic, 3);
        const RenderScene without = shadow_scene(false, false, std::nullopt);
        const Frame hidden = draw(with, shadow_options(~kBit3), shadow_camera());
        const Frame reference = draw(without, shadow_options(~kBit3), shadow_camera());
        EXPECT_TRUE(hidden == reference) << (dynamic ? "dynamic" : "static") << ": a hidden caster leaves no shadow and no body";
        EXPECT_FALSE(draw(with, shadow_options(kAll), shadow_camera()) == reference) << (dynamic ? "dynamic" : "static") << ": the visible caster shades the ground";
    }
}

// PL3c (the cached static shadow map). The observable is spade::render::static_shadow_build_count(): a frame that hides no static caster reads the cached map (no build); one that hides a layered static
// caster builds the map without it (+1); the next unmasked frame equals the first byte for byte and builds nothing (the cache did not keep the masked map).
TEST(RenderItemLayer, PL3cTheCachedStaticShadowMapIsUsedUnlessAStaticCasterIsHiddenAndIsNeverPolluted) {
    const RenderScene scene = shadow_scene(true, false, 3);
    const uint64_t base = spade::render::static_shadow_build_count();
    const Frame first = draw(scene, shadow_options(kAll), shadow_camera());
    EXPECT_EQ(spade::render::static_shadow_build_count(), base) << "(a) an unmasked frame reads the cache: no build";
    const Frame hidden = draw(scene, shadow_options(~kBit3), shadow_camera());
    EXPECT_EQ(spade::render::static_shadow_build_count(), base + 1u) << "(b) a frame that hides a static caster builds the map without it";
    EXPECT_FALSE(hidden == first);
    const Frame again = draw(scene, shadow_options(kAll), shadow_camera());
    EXPECT_TRUE(again == first) << "(c) the next unmasked frame equals the first, byte for byte";
    EXPECT_EQ(spade::render::static_shadow_build_count(), base + 1u) << "(c) and used the cache again: no build";
    (void)draw(scene, shadow_options(0xFFFFFFFFu & ~(1u << 5u)), shadow_camera());
    EXPECT_EQ(spade::render::static_shadow_build_count(), base + 1u) << "a mask that hides nothing here (layer 5) builds nothing";
}

// PL3d (the sensors see every item). render_camera_frame takes no mask: a layered item that a mask hides in render() is still in the camera frame's instance-id channel (the camera frame has no depth channel; the Ray's t is the depth a sensor reads), and a Ray with no mask
// hits it. (This passes before the gate lands and must keep passing: the camera frame is ground truth.)
TEST(RenderItemLayer, PL3dTheCameraFrameAndAMasklessRaySeeAMaskedItem) {
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
    pieces[1].layer = 3;
    const RenderScene scene = scene_of(pieces);
    const spade::Result<spade::render::RayScene> rs = spade::render::RayScene::build(scene);
    ASSERT_TRUE(rs.has_value()) << (rs ? "" : rs.error().context);

    spade::render::CameraFrameDesc d;
    d.lens.kind = spade::render::kLensPinhole;
    d.lens.width = kW;
    d.lens.height = kH;
    d.lens.fx = d.lens.fy = 28.0;
    d.lens.cx = 16.5;
    d.lens.cy = 16.5;
    d.position = glm::dvec3(0.0, 0.0, 5.0);
    d.camera_to_world = glm::dmat3(glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, -1.0, 0.0), glm::dvec3(0.0, 0.0, -1.0));
    d.channels = spade::render::kChannelInstanceId;
    for (std::size_t i = 0; i < scene.labels.size(); ++i) d.label_ids.push_back(static_cast<uint16_t>(i + 1u));
    const spade::Result<spade::render::CameraFrame> frame = spade::render::render_camera_frame(scene, *rs, d);
    ASSERT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
    const std::size_t centre = static_cast<std::size_t>(16u) * kW + 16u;
    EXPECT_EQ(frame->instance_id[centre], 2u) << "the layered near box (label 'piece 1', host id 2) is in the instance channel";

    spade::render::Ray ray;
    ray.origin = glm::dvec3(0.0, 0.0, 5.0);
    ray.direction = glm::dvec3(0.0, 0.0, -1.0);
    const spade::render::RayHit hit = rs->trace(ray);
    EXPECT_EQ(hit.kind, spade::render::RayHitKind::triangle);
    EXPECT_NEAR(hit.t, 5.0, 1e-9) << "a Ray with the default mask hits the layered box (the depth a sensor reads)";
    EXPECT_EQ(ray.layer_mask, 0xFFFFFFFFu) << "the default mask is every bit";
}
