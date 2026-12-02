// test_render_world_layer.cpp -- scene_from_world carries a world's render layer and a material's pattern to the renderer (the prop layer slice; Test/Docs' bars PL7 and PL9,
// kat-bars/bars-1-3-draft.md section 2b). PL7: a prop's `layer` (0 = unset) becomes DrawItem::layer, and `sdf.node_layers` puts a node's whole subtree on its layer (the innermost wins), including a
// marched CSG subtree's draw item; the key left out is an unset layer, drawn under every mask. PL9: MaterialDesc::pattern arrives on the render material field for field (the four kinds), a material
// without one yields none, and a patterned world shows its pattern on the CPU raster, byte-equal across two renders. The world file's hash/digest half of PL7 is Core's (WorldFileV5): the layer is render-only.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "render/raster_cpu.hpp"
#include "render/pbr_lite.hpp"
#include "render/scene.hpp"
#include "render/surface_pattern.hpp"
#include "world/builder.hpp"
#include "world/sdf.hpp"

namespace rd = spade::render;

namespace {

using spade::MaterialDesc;
using spade::SdfPose;
using spade::SurfacePatternDesc;
using spade::SurfacePatternKind;
using spade::WorldBuilder;
using spade::WorldDesc;

[[nodiscard]] spade::Capacities caps() {
    spade::Capacities c;
    c.bodies = 2;
    c.force_elements = 4;
    c.sensors = 2;
    c.contacts = 1;
    return c;
}

[[nodiscard]] WorldBuilder base_builder() {
    WorldBuilder b;
    b.name("world-layer").capacities(caps());
    return b;
}

[[nodiscard]] WorldDesc build_ok(const WorldBuilder& b) {
    spade::Result<WorldDesc> w = b.build();
    EXPECT_TRUE(w.has_value()) << (w ? "" : w.error().context);
    return w ? *w : WorldDesc{};
}

[[nodiscard]] rd::MeshData quad_mesh() {
    rd::MeshData m;
    m.positions = {{1, -1, 0}, {1, 1, 0}, {-1, 1, 0}, {-1, -1, 0}};
    m.normals.assign(4, glm::vec3(0.0f, 0.0f, 1.0f));
    m.indices = {0, 1, 2, 0, 2, 3};
    return m;
}

[[nodiscard]] rd::RenderScene scene_ok(const WorldDesc& w, const std::vector<rd::NamedMesh>& meshes = {}) {
    spade::Result<rd::RenderScene> s = rd::scene_from_world(w, meshes);
    EXPECT_TRUE(s.has_value()) << (s ? "" : s.error().context);
    return s ? std::move(*s) : rd::RenderScene{};
}

[[nodiscard]] std::vector<std::optional<uint8_t>> layers_of(const rd::RenderScene& scene) {
    std::vector<std::optional<uint8_t>> out;
    for (const rd::DrawItem& d : scene.statics) out.push_back(d.layer);
    return out;
}

using Layers = std::vector<std::optional<uint8_t>>;

}  // namespace

// PL7, a prop. `layer: 5` yields a draw item with layer 5; the key left out (0) yields an UNSET layer; 31 is kept.
TEST(RenderWorldLayer, PL7APropLayerReachesItsDrawItemAndUnsetStaysUnset) {
    WorldBuilder b = base_builder();
    b.prop("gate", SdfPose{}, 0).prop("gate", SdfPose{}, 0).prop("gate", SdfPose{}, 0);
    WorldDesc w = build_ok(b);
    w.props[0].layer = 5;
    w.props[1].layer = 0;
    w.props[2].layer = 31;
    const rd::RenderScene scene = scene_ok(w, {rd::NamedMesh{.ref = "gate", .mesh = quad_mesh()}});
    ASSERT_EQ(scene.statics.size(), 3u);
    EXPECT_EQ(layers_of(scene), (Layers{5, std::nullopt, 31}));
}

// PL7, node_layers. A layered node puts its WHOLE subtree on that layer: box (0), sphere (1), union (2), box (3), union (4). Layer 3 on the first union puts both its leaves on 3 and leaves the last box
// unset; a layer on the root union puts the last box on it too, and an inner node's own layer wins.
TEST(RenderWorldLayer, PL7ALayeredNodeMarksItsWholeSubtreeAndTheInnermostWins) {
    const auto world = [](const std::vector<uint8_t>& node_layers) {
        WorldBuilder b = base_builder();
        b.box(glm::vec3(1.0f), SdfPose{}).sphere(0.5f, SdfPose{}).union_().box(glm::vec3(0.5f), SdfPose{}).union_();
        WorldDesc w = build_ok(b);
        w.sdf.node_layers = node_layers;
        return w;
    };
    EXPECT_EQ(layers_of(scene_ok(world({}))), (Layers{std::nullopt, std::nullopt, std::nullopt})) << "no node_layers: every item unset";
    EXPECT_EQ(layers_of(scene_ok(world({0, 0, 3, 0, 0}))), (Layers{3, 3, std::nullopt}));
    EXPECT_EQ(layers_of(scene_ok(world({0, 0, 3, 0, 7}))), (Layers{3, 3, 7})) << "an inner layered node keeps its own; the root's covers the rest";
    EXPECT_EQ(layers_of(scene_ok(world({0, 0, 0, 0, 9}))), (Layers{9, 9, 9}));
    EXPECT_EQ(layers_of(scene_ok(world({0, 6, 0, 0, 0}))), (Layers{std::nullopt, 6, std::nullopt})) << "a leaf is its own subtree";
}

// PL7, a CSG subtree. A subtracted subtree whose root node is layered gives its draw item that layer, and the subtree is masked by it in the draw gate.
TEST(RenderWorldLayer, PL7ALayeredCsgRootPutsItsDrawItemOnTheLayerAndTheMaskHidesTheMarch) {
    WorldBuilder b = base_builder();
    b.sphere(1.0f).box(glm::vec3(0.2f), SdfPose{}).subtract();
    WorldDesc w = build_ok(b);
    w.sdf.node_layers = {0, 0, 4};
    const rd::RenderScene scene = scene_ok(w);
    ASSERT_EQ(scene.csg_subtrees.size(), 1u);
    EXPECT_EQ(scene.statics[scene.csg_subtrees[0].draw_item].layer, std::optional<uint8_t>(4));

    std::vector<uint8_t> shown(64u * 64u * 4u, 0xABu), hidden(64u * 64u * 4u, 0xABu);
    rd::Camera cam;
    cam.position = glm::vec3(0.0f, 0.0f, 5.0f);
    rd::RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.layer_mask = 1u << 4u;
    rd::RenderTarget shown_target{.pixels = std::span<uint8_t>(shown), .width = 64, .height = 64, .stride = 256};
    const auto first = rd::render(scene, cam, o, shown_target);
    ASSERT_TRUE(first.has_value()) << (first ? "" : first.error().context);
    o.layer_mask = ~(1u << 4u);
    rd::RenderTarget hidden_target{.pixels = std::span<uint8_t>(hidden), .width = 64, .height = 64, .stride = 256};
    const auto second = rd::render(scene, cam, o, hidden_target);
    ASSERT_TRUE(second.has_value()) << (second ? "" : second.error().context);
    EXPECT_NE(shown, hidden) << "the layered subtree is drawn with its bit and absent without it";
}

// ---- PL9 ----

namespace {

[[nodiscard]] SurfacePatternDesc pattern_of(SurfacePatternKind kind) {
    SurfacePatternDesc p;
    p.kind = kind;
    p.colour_a = glm::vec3(0.25f, 0.5f, 0.75f);
    p.colour_b = glm::vec3(0.125f, 0.0f, 1.0f);
    p.scale_m = 2.5f;
    if (kind == SurfacePatternKind::asphalt || kind == SurfacePatternKind::grass) {  // the world refuses a field its kind does not use
        p.contrast = 0.5f;
        p.seed = 4'294'967'295u;
    }
    if (kind == SurfacePatternKind::stripes || kind == SurfacePatternKind::grass) p.axis = 2;
    return p;
}

[[nodiscard]] WorldDesc world_with_material(const std::optional<SurfacePatternDesc>& pattern) {
    MaterialDesc m;
    m.name = "road";
    m.base_color = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
    m.pattern = pattern;
    WorldBuilder b = base_builder();
    b.material(m).box(glm::vec3(2.0f, 2.0f, 0.1f), SdfPose{});
    return build_ok(b);
}

}  // namespace

// PL9, the copy. For each of the five kinds every field arrives equal on the render material, the kind mapped to the render enum; a material without a pattern yields none (the absent state).
TEST(RenderWorldLayer, PL9AMaterialsPatternArrivesFieldForFieldAndAbsentStaysAbsent) {
    const std::pair<SurfacePatternKind, rd::PatternKind> kinds[] = {{SurfacePatternKind::checker, rd::PatternKind::checker},
                                                                     {SurfacePatternKind::stripes, rd::PatternKind::stripes},
                                                                     {SurfacePatternKind::asphalt, rd::PatternKind::asphalt},
                                                                     {SurfacePatternKind::grass, rd::PatternKind::grass},
                                                                     {SurfacePatternKind::carbon, rd::PatternKind::carbon}};
    for (const auto& [world_kind, render_kind] : kinds) {
        const SurfacePatternDesc want = pattern_of(world_kind);
        const rd::RenderScene scene = scene_ok(world_with_material(want));
        ASSERT_FALSE(scene.materials.empty());
        ASSERT_TRUE(scene.materials[0].pattern.has_value()) << static_cast<int>(world_kind);
        const rd::SurfacePattern& got = *scene.materials[0].pattern;
        EXPECT_EQ(got.kind, render_kind);
        EXPECT_EQ(got.colour_a, want.colour_a);
        EXPECT_EQ(got.colour_b, want.colour_b);
        EXPECT_EQ(got.scale_m, want.scale_m);
        EXPECT_EQ(got.contrast, want.contrast);
        EXPECT_EQ(got.seed, want.seed);
        EXPECT_EQ(static_cast<uint32_t>(got.axis), want.axis);
    }
    const rd::RenderScene plain = scene_ok(world_with_material(std::nullopt));
    ASSERT_FALSE(plain.materials.empty());
    EXPECT_FALSE(plain.materials[0].pattern.has_value()) << "no pattern is none, not a default pattern";
}

// PL9, on the CPU raster. A checker of 1 m seen square-on shows both its colours (red and blue), the unpatterned frame shows neither, and two renders of the patterned world are byte-equal.
TEST(RenderWorldLayer, PL9APatternedWorldShowsItsCheckerOnTheCpuRasterAndIsDeterministic) {
    SurfacePatternDesc checker;
    checker.kind = SurfacePatternKind::checker;
    checker.colour_a = glm::vec3(1.0f, 0.0f, 0.0f);
    checker.colour_b = glm::vec3(0.0f, 0.0f, 1.0f);
    checker.scale_m = 1.0f;
    constexpr uint32_t kSide = 64;
    const auto frame = [&](const std::optional<SurfacePatternDesc>& pattern) {
        rd::RenderScene scene = scene_ok(world_with_material(pattern));
        scene.lighting.sky_zenith = glm::vec3(0.0f);  // a black sky, so the frame's reds and blues are the box's
        scene.lighting.sky_horizon = glm::vec3(0.0f);
        std::vector<uint8_t> px(static_cast<size_t>(kSide) * kSide * 4u, 0xABu);
        rd::Camera cam;
        cam.position = glm::vec3(0.0f, 0.0f, 5.0f);
        rd::RenderOptions o;
        o.overlays = false;
        o.shadows = false;
        rd::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = kSide, .height = kSide, .stride = kSide * 4u};
        const auto drew = rd::render(scene, cam, o, target);
        EXPECT_TRUE(drew.has_value()) << (drew ? "" : drew.error().context);
        return px;
    };
    const std::vector<uint8_t> patterned = frame(checker);
    const std::vector<uint8_t> plain = frame(std::nullopt);
    EXPECT_EQ(patterned, frame(checker)) << "determinism: two renders are byte-equal";
    const auto count = [](const std::vector<uint8_t>& px, bool red) {
        size_t n = 0;
        for (size_t p = 0; p < px.size() / 4u; ++p) {
            const int b = px[p * 4u], r = px[p * 4u + 2u];  // BGRX
            if (red ? (r > b + 60) : (b > r + 60)) ++n;
        }
        return n;
    };
    // WHICH cells carry which colour: the face is at z = +0.1 (cell 0 in z), so a cell's parity is (floor(x) + floor(y)) & 1 over the 1 m lattice, 0 = colour_a (red) and 1 = colour_b (blue). The camera is 5 m up the
    // z axis at the default lens, the square-on face 4.9 m away: the centre of each of the 16 visible 1 m cells maps to a pixel, which must carry that cell's colour.
    const float tan_half = std::tan(rd::Camera{}.fov_y_radians * 0.5f);
    const auto pixel_of = [&](float wx, float wy) {  // the square 64 x 64 view, the face at depth 4.9
        const float ndc_x = wx / (4.9f * tan_half), ndc_y = wy / (4.9f * tan_half);
        return glm::ivec2(static_cast<int>(std::floor((ndc_x + 1.0f) * 0.5f * kSide)), static_cast<int>(std::floor((1.0f - ndc_y) * 0.5f * kSide)));
    };
    for (const float cx : {-1.5f, -0.5f, 0.5f, 1.5f}) {
        for (const float cy : {-1.5f, -0.5f, 0.5f, 1.5f}) {
            const bool blue = ((static_cast<int>(std::floor(cx)) + static_cast<int>(std::floor(cy))) & 1) != 0;
            const glm::ivec2 px = pixel_of(cx, cy);
            const size_t i = (static_cast<size_t>(px.y) * kSide + static_cast<size_t>(px.x)) * 4u;
            const int b = patterned[i], r = patterned[i + 2u];  // BGRX
            if (blue) {
                EXPECT_GT(b, r + 60) << "the cell centred (" << cx << ", " << cy << ") is colour_b (blue)";
            } else {
                EXPECT_GT(r, b + 60) << "the cell centred (" << cx << ", " << cy << ") is colour_a (red)";
            }
        }
    }
    EXPECT_GT(count(patterned, true), 100u) << "the checker's red cells show";
    EXPECT_GT(count(patterned, false), 100u) << "and its blue cells";
    EXPECT_EQ(count(plain, true), 0u) << "the unpatterned frame shows neither";
    EXPECT_EQ(count(plain, false), 0u);
    EXPECT_NE(patterned, plain);
}

// ---- realistic-materials slice B: MK7 (the world material's pbr reaches the renderer) and the carbon pin ----

namespace {

[[nodiscard]] WorldDesc world_with_pbr(const std::optional<spade::PbrDesc>& pbr, const std::optional<SurfacePatternDesc>& pattern = std::nullopt) {
    MaterialDesc m;
    m.name = "metal";
    m.base_color = glm::vec4(0.6f, 0.5f, 0.4f, 1.0f);
    m.pbr = pbr;
    m.pattern = pattern;
    WorldBuilder b = base_builder();
    b.material(m).box(glm::vec3(2.0f, 2.0f, 0.1f), SdfPose{});
    return build_ok(b);
}

}  // namespace

// MK7 -- scene_from_world copies a material's pbr {metallic, roughness} field for field, and absent stays absent (no default PBR: today's Lambert).
TEST(RenderWorldLayer, MK7AMaterialsPbrArrivesFieldForFieldAndAbsentStaysAbsent) {
    for (const spade::PbrDesc want : {spade::PbrDesc{0.0f, 1.0f}, spade::PbrDesc{1.0f, 0.04f}, spade::PbrDesc{0.3f, 0.5f}}) {
        const rd::RenderScene scene = scene_ok(world_with_pbr(want));
        ASSERT_FALSE(scene.materials.empty());
        ASSERT_TRUE(scene.materials[0].pbr.has_value()) << want.metallic << " " << want.roughness;
        EXPECT_EQ(scene.materials[0].pbr->metallic, want.metallic);
        EXPECT_EQ(scene.materials[0].pbr->roughness, want.roughness);
    }
    const rd::RenderScene plain = scene_ok(world_with_pbr(std::nullopt));
    ASSERT_FALSE(plain.materials.empty());
    EXPECT_FALSE(plain.materials[0].pbr.has_value()) << "no pbr is none, not a default one";
    // a material may carry a pattern and a pbr together: both arrive
    const rd::RenderScene both = scene_ok(world_with_pbr(spade::PbrDesc{0.2f, 0.6f}, pattern_of(SurfacePatternKind::checker)));
    ASSERT_FALSE(both.materials.empty());
    EXPECT_TRUE(both.materials[0].pbr.has_value());
    EXPECT_TRUE(both.materials[0].pattern.has_value());
}

// The renderer refuses a hand-built scene's bad pbr by name before any pixel (a metallic outside 0..1, a roughness outside 0.04..1, a NaN), as it does a bad pattern; a good one draws.
TEST(RenderWorldLayer, APbrTheRendererCannotUseIsRefusedByNameBeforeAnyPixel) {
    const auto render_with = [&](const rd::PbrParams& pbr) {
        rd::RenderScene scene = scene_ok(world_with_pbr(std::nullopt));
        scene.materials[0].pbr = pbr;
        std::vector<uint8_t> px(32u * 32u * 4u, 0xABu);
        rd::Camera cam;
        cam.position = glm::vec3(0.0f, 0.0f, 5.0f);
        rd::RenderOptions o;
        o.overlays = false;
        rd::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = 32, .height = 32, .stride = 32u * 4u};
        auto r = rd::render(scene, cam, o, target);
        if (!r) {
            for (const uint8_t b : px) EXPECT_EQ(b, 0xABu) << "refused before any pixel is written";
        }
        return r;
    };
    EXPECT_TRUE(render_with(rd::PbrParams{0.5f, 0.5f}).has_value());
    for (const rd::PbrParams bad : {rd::PbrParams{-0.1f, 0.5f}, rd::PbrParams{1.1f, 0.5f}, rd::PbrParams{0.5f, 0.039f}, rd::PbrParams{0.5f, 1.001f}, rd::PbrParams{std::nanf(""), 0.5f}, rd::PbrParams{0.5f, std::nanf("")}}) {
        const auto r = render_with(bad);
        ASSERT_FALSE(r.has_value()) << bad.metallic << " " << bad.roughness;
        EXPECT_NE(r.error().context.find("materials[0].pbr"), std::string::npos) << r.error().context;
    }
}

// CARBON (slice D): a world carbon material arrives as the render's carbon kind, field for field, and draws its two tones on the CPU raster (a 0.5 m tow on the box's front face, seen square-on: both tones in
// share, byte-equal on a second render); a kind one past carbon, built by hand, is refused by name before any pixel (the refusal that stood for carbon until the weave existed).
TEST(RenderWorldLayer, ACarbonMaterialArrivesAsTheCarbonKindAndDrawsItsTwoTones) {
    SurfacePatternDesc carbon;
    carbon.kind = SurfacePatternKind::carbon;
    carbon.colour_a = glm::vec3(1.0f, 0.0f, 0.0f);
    carbon.colour_b = glm::vec3(0.0f, 0.0f, 1.0f);
    carbon.scale_m = 0.5f;
    rd::RenderScene scene = scene_ok(world_with_pbr(std::nullopt, carbon));
    ASSERT_TRUE(scene.materials[0].pattern.has_value());
    EXPECT_EQ(scene.materials[0].pattern->kind, rd::PatternKind::carbon);
    EXPECT_EQ(scene.materials[0].pattern->colour_a, carbon.colour_a);
    EXPECT_EQ(scene.materials[0].pattern->colour_b, carbon.colour_b);
    EXPECT_EQ(scene.materials[0].pattern->scale_m, carbon.scale_m);
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    constexpr uint32_t kSide = 64;
    const auto frame = [&]() {
        std::vector<uint8_t> px(static_cast<size_t>(kSide) * kSide * 4u, 0xABu);
        rd::Camera cam;
        cam.position = glm::vec3(0.0f, 0.0f, 5.0f);
        rd::RenderOptions o;
        o.overlays = false;
        o.shadows = false;
        rd::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = kSide, .height = kSide, .stride = kSide * 4u};
        const auto drew = rd::render(scene, cam, o, target);
        EXPECT_TRUE(drew.has_value()) << (drew ? "" : drew.error().context);
        return px;
    };
    const std::vector<uint8_t> first = frame();
    EXPECT_EQ(first, frame()) << "two renders are byte-equal";
    size_t red = 0, blue = 0;
    for (size_t p = 0; p < first.size() / 4u; ++p) {
        const int b = first[p * 4u], r = first[p * 4u + 2u];  // BGRX
        if (r > 2 * b + 40) ++red;
        if (b > 2 * r + 40) ++blue;
    }
    EXPECT_GT(red, 250u) << "the weave's colour_a tows show";
    EXPECT_GT(blue, 250u) << "the weave's colour_b tows show";
}

TEST(RenderWorldLayer, AKindPastCarbonIsRefusedByNameBeforeAnyPixel) {
    rd::RenderScene scene = scene_ok(world_with_pbr(std::nullopt, std::nullopt));
    rd::SurfacePattern past;
    past.kind = static_cast<rd::PatternKind>(6);
    scene.materials[0].pattern = past;
    std::vector<uint8_t> px(32u * 32u * 4u, 0xABu);
    rd::Camera cam;
    cam.position = glm::vec3(0.0f, 0.0f, 5.0f);
    rd::RenderOptions o;
    o.overlays = false;
    rd::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = 32, .height = 32, .stride = 32u * 4u};
    const auto r = rd::render(scene, cam, o, target);
    ASSERT_FALSE(r.has_value()) << "a kind the renderers do not have is refused, not drawn";
    EXPECT_NE(r.error().context.find("materials[0].pattern"), std::string::npos) << r.error().context;
    EXPECT_NE(r.error().context.find("kind 6"), std::string::npos) << r.error().context;
    for (const uint8_t b : px) EXPECT_EQ(b, 0xABu) << "refused before any pixel is written";
}
