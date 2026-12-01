// test_render_pick_layer.cpp -- pick_at and the RayScene follow the layer mask (the prop layer slice; Test/Docs' bars PL5, PL5b, PL6, kat-bars/bars-1-3-draft.md section 2b). A masked item is ABSENT: pick_at
// skips it and the ray reaches the next surface (the ground included); an unlayered item is pickable under every mask, mask 0 included. Ray::layer_mask defaults to every bit and pick_at sets it from its
// `layer_mask` argument and from nothing else. THIS FILE uses libm on purpose (angleAxis, a seeded draw), as an independent check.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/camera_frame.hpp"
#include "render/camera_lens.hpp"
#include "render/pick.hpp"
#include "render/ray_scene.hpp"
#include "render/scene.hpp"
#include "world/sdf.hpp"

namespace rd = spade::render;

namespace {

constexpr uint32_t kW = 64, kH = 48;
constexpr uint32_t kAll = 0xFFFFFFFFu;
constexpr uint32_t kBit3 = 1u << 3u;
constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] rd::Camera camera_at(const glm::vec3& p) {
    rd::Camera c;
    c.position = p;
    c.fov_y_radians = static_cast<float>(kPi / 2.0);
    c.near_plane = 0.1f;
    c.far_plane = 1000.0f;
    return c;
}

[[nodiscard]] rd::MeshData rect_mesh(float hx, float hy) {
    rd::MeshData m;
    m.positions = {{-hx, -hy, 0.0f}, {hx, -hy, 0.0f}, {hx, hy, 0.0f}, {-hx, hy, 0.0f}};
    m.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    m.indices = {0, 1, 2, 0, 2, 3};
    m.submesh_first_index = {0};
    m.submesh_index_count = {6};
    m.submesh_material = {0};
    return m;
}

void add_rect(rd::RenderScene& scene, float cx, float cy, float z, float hx, float hy, const std::string& label, std::optional<uint8_t> layer = std::nullopt, bool dynamic = false) {
    const uint32_t mesh = static_cast<uint32_t>(scene.meshes.size());
    scene.meshes.push_back(rect_mesh(hx, hy));
    rd::DrawItem d;
    d.mesh_index = mesh;
    d.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy, z));
    d.object_label = rd::intern_label(scene, label);
    d.layer = layer;
    (dynamic ? scene.dynamics : scene.statics).push_back(d);
}

[[nodiscard]] rd::RenderScene empty_scene() {
    rd::RenderScene s;
    s.materials.resize(2);
    return s;
}

[[nodiscard]] rd::RayScene built(const rd::RenderScene& scene) {
    spade::Result<rd::RayScene> rs = rd::RayScene::build(scene);
    EXPECT_TRUE(rs.has_value()) << (rs ? "" : rs.error().context);
    return rs ? std::move(*rs) : rd::RayScene{};
}

[[nodiscard]] rd::RayHit pick(const rd::RayScene& rs, const rd::Camera& cam, double x, double y, uint32_t m) {
    const spade::Result<rd::RayHit> h = rd::pick_at(rs, cam, kW, kH, x, y, m);
    EXPECT_TRUE(h.has_value()) << (h ? "" : h.error().context);
    return h ? *h : rd::RayHit{};
}

[[nodiscard]] std::string name_of(const rd::RenderScene& scene, const rd::RayHit& h) { return h.kind == rd::RayHitKind::none || h.label >= scene.labels.size() ? std::string() : scene.labels[h.label]; }

}  // namespace

// PL5 (RayScene copies the layer; pick follows the mask). Near box on layer 3 in front of a far box: the mask without bit 3 picks the FAR box (not a miss, not the near one); with the bit, the near one; mask 0
// makes every layered item unpickable and an unlayered one still pickable.
TEST(RenderPickLayer, PL5APickFollowsTheMaskAndSkipsAMaskedItem) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -3.0f, 1.0f, 1.0f, "near", 3);
    add_rect(scene, 0.0f, 0.0f, -8.0f, 4.0f, 4.0f, "far");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at(glm::vec3(0.0f));
    EXPECT_EQ(name_of(scene, pick(rs, cam, 32.0, 24.0, kAll)), "near");
    EXPECT_EQ(name_of(scene, pick(rs, cam, 32.0, 24.0, kBit3)), "near");
    const rd::RayHit far_hit = pick(rs, cam, 32.0, 24.0, ~kBit3);
    ASSERT_EQ(far_hit.kind, rd::RayHitKind::triangle) << "not a miss";
    EXPECT_EQ(name_of(scene, far_hit), "far") << "the masked near box is skipped";
    EXPECT_NEAR(far_hit.t, 8.0, 1e-9);
    const rd::RayHit zero = pick(rs, cam, 32.0, 24.0, 0u);
    EXPECT_EQ(name_of(scene, zero), "far") << "mask 0: the layered box is unpickable, the unlayered one is not";
    EXPECT_EQ(name_of(scene, pick(rs, cam, 32.0, 24.0, 0xFFFFFFFEu)), "near") << "bit 0 is not bit 3";
}

// PL5, a dynamic item and a CSG subtree through its draw item follow the same rule.
TEST(RenderPickLayer, PL5ADynamicItemAndACsgSubtreeFollowTheMaskToo) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -3.0f, 1.0f, 1.0f, "dyn", 3, /*dynamic=*/true);
    add_rect(scene, 0.0f, 0.0f, -8.0f, 4.0f, 4.0f, "far");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at(glm::vec3(0.0f));
    EXPECT_EQ(name_of(scene, pick(rs, cam, 32.0, 24.0, kAll)), "dyn");
    EXPECT_EQ(name_of(scene, pick(rs, cam, 32.0, 24.0, ~kBit3)), "far");

    rd::RenderScene csg = empty_scene();
    csg.meshes.push_back(rd::MeshData{});
    rd::DrawItem item;
    item.mesh_index = 0;
    item.layer = 3;
    item.object_label = rd::intern_label(csg, "ball");
    csg.statics.push_back(item);
    spade::SdfProgram box;
    spade::SdfTransform at;
    at.world_to_local = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 3.0f));  // centred at z = -3
    box.transforms.push_back(at);
    spade::SdfNode node{};
    node.kind = static_cast<uint32_t>(spade::SdfPrim::box);
    node.params = glm::vec4(0.5f, 0.5f, 0.5f, 0.0f);
    box.nodes.push_back(node);
    csg.csg_subtrees.push_back(rd::CsgSubtree{.program = box, .bounds = rd::Aabb{.min = glm::vec3(-0.6f, -0.6f, -3.6f), .max = glm::vec3(0.6f, 0.6f, -2.4f)}, .draw_item = 0});
    const rd::RayScene crs = built(csg);
    EXPECT_EQ(pick(crs, cam, 32.0, 24.0, kBit3).kind, rd::RayHitKind::sdf);
    EXPECT_EQ(pick(crs, cam, 32.0, 24.0, ~kBit3).kind, rd::RayHitKind::none) << "the masked subtree is absent: nothing behind it";
}

// PL5b (Ray::layer_mask). It defaults to every bit; a masked item is skipped by trace, so a ray behind it reaches the next surface, the ground included; pick_at sets the mask from its argument only.
TEST(RenderPickLayer, PL5bTheRayMaskDefaultsToAllAndASkippedItemLetsTheRayReachTheGround) {
    rd::RenderScene scene = empty_scene();
    rd::GroundPlane g;
    g.normal = {0.0f, 1.0f, 0.0f};
    g.offset = 0.0f;
    g.material = 1;
    g.label = rd::intern_label(scene, "ground");
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    // a horizontal plate at y = 1, layer 3, over the ground; a ray straight down through it
    const uint32_t mesh = static_cast<uint32_t>(scene.meshes.size());
    scene.meshes.push_back(rect_mesh(2.0f, 2.0f));
    rd::DrawItem d;
    d.mesh_index = mesh;
    d.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.0f, 0.0f)) * glm::mat4_cast(glm::angleAxis(-1.5707964f, glm::vec3(1.0f, 0.0f, 0.0f)));
    d.object_label = rd::intern_label(scene, "plate");
    d.layer = 3;
    scene.statics.push_back(d);
    const rd::RayScene rs = built(scene);

    rd::Ray ray;
    ray.origin = glm::dvec3(0.0, 5.0, 0.0);
    ray.direction = glm::dvec3(0.0, -1.0, 0.0);
    EXPECT_EQ(ray.layer_mask, 0xFFFFFFFFu) << "a ray built without a mask hits every item";
    const rd::RayHit plate = rs.trace(ray);
    EXPECT_EQ(plate.kind, rd::RayHitKind::triangle);
    EXPECT_NEAR(plate.t, 4.0, 1e-9);
    ray.layer_mask = ~kBit3;
    const rd::RayHit ground = rs.trace(ray);
    EXPECT_EQ(ground.kind, rd::RayHitKind::ground) << "the masked plate is skipped and the ray reaches the ground";
    EXPECT_NEAR(ground.t, 5.0, 1e-9);
    ray.layer_mask = 0u;
    EXPECT_EQ(rs.trace(ray).kind, rd::RayHitKind::ground);

    // pick_at passes its argument: a camera above the plate looking down sees the plate under `kAll`, the ground under `~kBit3`
    rd::Camera down = camera_at(glm::vec3(0.0f, 5.0f, 0.0f));
    down.orientation = glm::angleAxis(-1.5707964f, glm::vec3(1.0f, 0.0f, 0.0f));
    EXPECT_EQ(pick(rs, down, 32.0, 24.0, kAll).kind, rd::RayHitKind::triangle);
    EXPECT_EQ(pick(rs, down, 32.0, 24.0, ~kBit3).kind, rd::RayHitKind::ground);
}

// PL6 (pick agrees with the picture, with masks). Twenty seeded interior pixels: pick_at under a mask equals the instance-id channel of render_camera_frame of the scene BUILT WITHOUT the masked item;
// under 'all' it equals the full scene's channel.
TEST(RenderPickLayer, PL6PickAgreesWithTheCameraFrameOfTheSceneWithoutTheMaskedItem) {
    const auto make = [](bool with_masked) {
        rd::RenderScene scene = empty_scene();
        if (with_masked) add_rect(scene, 0.0f, 0.0f, -5.0f, 1.5f, 1.2f, "near-gate", 3);
        add_rect(scene, -2.5f, 0.5f, -9.0f, 2.5f, 3.0f, "left-wall");
        add_rect(scene, 3.0f, -1.0f, -12.0f, 4.0f, 2.0f, "right-wall");
        return scene;
    };
    const rd::Camera cam = camera_at(glm::vec3(0.0f));
    const auto frame_of = [](const rd::RenderScene& scene, const rd::RayScene& rs) {
        rd::CameraFrameDesc d;
        d.lens.kind = rd::kLensPinhole;
        d.lens.width = kW;
        d.lens.height = kH;
        d.lens.fx = d.lens.fy = 24.0;
        d.lens.cx = 32.0;
        d.lens.cy = 24.0;
        d.position = glm::dvec3(0.0);
        d.camera_to_world = glm::dmat3(glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, -1.0, 0.0), glm::dvec3(0.0, 0.0, -1.0));
        d.channels = rd::kChannelInstanceId;
        // the host ids are by NAME so the two scenes agree: near-gate 1, left-wall 2, right-wall 3
        for (const std::string& n : scene.labels) d.label_ids.push_back(n == "near-gate" ? 1u : n == "left-wall" ? 2u : 3u);
        const spade::Result<rd::CameraFrame> f = rd::render_camera_frame(scene, rs, d);
        EXPECT_TRUE(f.has_value()) << (f ? "" : f.error().context);
        return f ? *f : rd::CameraFrame{};
    };
    const rd::RenderScene full = make(true), without = make(false);
    const rd::RayScene full_rs = built(full), without_rs = built(without);
    const rd::CameraFrame full_frame = frame_of(full, full_rs), without_frame = frame_of(without, without_rs);
    ASSERT_EQ(full_frame.instance_id.size(), static_cast<std::size_t>(kW) * kH);
    ASSERT_EQ(without_frame.instance_id.size(), static_cast<std::size_t>(kW) * kH);

    const auto id_of = [&](const rd::RenderScene& scene, uint32_t m, double x, double y) -> uint16_t {
        const rd::RayHit h = pick(full_rs, cam, x, y, m);
        if (h.kind == rd::RayHitKind::none) return 0u;
        const std::string n = name_of(scene, h);
        return n == "near-gate" ? 1u : n == "left-wall" ? 2u : 3u;
    };
    uint32_t seed = 20260201u;
    const auto next = [&seed]() { seed = seed * 1664525u + 1013904223u; return seed >> 8; };
    uint32_t checked = 0, tries = 0;
    while (checked < 20 && tries < 20000) {
        ++tries;
        const uint32_t i = 2u + next() % (kW - 4u), j = 2u + next() % (kH - 4u);
        const std::size_t at = static_cast<std::size_t>(j) * kW + i;
        const uint16_t here = id_of(full, kAll, i + 0.5, j + 0.5);
        if (id_of(full, kAll, i - 1.5, j + 0.5) != here || id_of(full, kAll, i + 2.5, j + 0.5) != here || id_of(full, kAll, i + 0.5, j - 1.5) != here || id_of(full, kAll, i + 0.5, j + 2.5) != here) continue;
        EXPECT_EQ(here, full_frame.instance_id[at]) << "mask all, pixel (" << i << ", " << j << ")";
        EXPECT_EQ(id_of(full, ~kBit3, i + 0.5, j + 0.5), without_frame.instance_id[at]) << "mask without the near layer, pixel (" << i << ", " << j << ")";
        ++checked;
    }
    EXPECT_EQ(checked, 20u) << "found 20 interior pixels";
}
