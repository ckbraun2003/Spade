// test_render_pick_at.cpp -- pick_at: the CPU ray under a pixel (render/pick.hpp; KAT editor item 1; Test/Docs bars P1 to P10, kat-bars/bars-1-3-draft.md section 2).
//
// WHAT IS PINNED. pick_at(RayScene, Camera, width, height, x, y, layer_mask) returns Result<RayHit>: the RayHit unchanged, a miss is `kind == RayHitKind::none`. The
// pixel is continuous framebuffer pixels, origin the top-left corner, y down ((0.5, 0.5) = the top-left pixel's centre); the camera is the GL view's and the CPU raster's
// (forward = orientation * (0, 0, -1), fov_y vertical, aspect = width / height); the ray counts hits from near_plane to far_plane. A bad pixel, a zero size or a bad
// camera is refused by name. layer_mask applies to layered items only, and no mesh item carries a layer at this slice, so the mask changes nothing (P5, until the prop layer).
// Each test's comment names the bars it covers. THIS FILE uses libm on purpose (angleAxis, a seeded draw), as an independent check.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/camera_frame.hpp"
#include "render/camera_lens.hpp"
#include "render/pick.hpp"
#include "render/ray_scene.hpp"
#include "render/scene.hpp"
#include "world/builder.hpp"

namespace rd = spade::render;

namespace {

constexpr uint32_t kW = 64, kH = 48;
constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] rd::Camera camera_at(const glm::vec3& p, const glm::quat& q = glm::quat(1.0f, 0.0f, 0.0f, 0.0f)) {
    rd::Camera c;
    c.position = p;
    c.orientation = q;
    c.fov_y_radians = static_cast<float>(kPi / 2.0);  // tan(half) = 1, so f = 1 and the maths below is plain
    c.near_plane = 0.1f;
    c.far_plane = 1000.0f;
    return c;
}

// A rectangle in the plane z = `z`, |x| <= hx, |y| <= hy, two triangles, one submesh on material 0.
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

// One static item: the rectangle at (cx, cy, z), labelled `label` (interned into the scene's names).
void add_rect(rd::RenderScene& scene, float cx, float cy, float z, float hx, float hy, const std::string& label) {
    const uint32_t mesh = static_cast<uint32_t>(scene.meshes.size());
    scene.meshes.push_back(rect_mesh(hx, hy));
    rd::DrawItem d;
    d.mesh_index = mesh;
    d.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy, z));
    d.object_label = rd::intern_label(scene, label);
    scene.statics.push_back(d);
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

[[nodiscard]] rd::RayHit pick_ok(const rd::RayScene& rs, const rd::Camera& cam, double x, double y, uint32_t mask = 0xFFFFFFFFu) {
    const spade::Result<rd::RayHit> h = rd::pick_at(rs, cam, kW, kH, x, y, mask);
    EXPECT_TRUE(h.has_value()) << (h ? "" : h.error().context);
    return h ? *h : rd::RayHit{};
}

[[nodiscard]] bool same_hit(const rd::RayHit& a, const rd::RayHit& b) {
    return a.kind == b.kind && a.t == b.t && a.point == b.point && a.normal == b.normal && a.front_face == b.front_face && a.item == b.item &&
           a.triangle == b.triangle && a.material == b.material && a.label == b.label && a.sdf_label == b.sdf_label;
}

}  // namespace

// P1 (hit) and P2 (a pixel just outside the silhouette misses, explicitly). A 2 x 2 wall 5 m in front: the optical axis (32, 24) hits its centre at t = 5; (35, 24)
// is inside (the wall spans about 4.8 pixels either side of the axis), (45, 24) is outside.
TEST(RenderPickAt, AWallInFrontIsHitAtItsDistanceWithItsNormalAndNameAndAPixelBesideItMisses) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -5.0f, 1.0f, 1.0f, "gate");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});

    const rd::RayHit centre = pick_ok(rs, cam, 32.0, 24.0);
    ASSERT_EQ(centre.kind, rd::RayHitKind::triangle);
    EXPECT_NEAR(centre.t, 5.0, 1e-9);
    EXPECT_NEAR(centre.point.z, -5.0, 1e-9);
    EXPECT_NEAR(centre.point.x, 0.0, 1e-9);
    EXPECT_NEAR(centre.normal.z, 1.0f, 1e-6f) << "the face normal, facing the camera";
    ASSERT_LT(centre.label, scene.labels.size());
    EXPECT_EQ(scene.labels[centre.label], "gate");
    EXPECT_EQ(centre.item, 0u);
    EXPECT_GE(centre.t, 0.1) << "a hit is never nearer than the near plane";

    EXPECT_EQ(pick_ok(rs, cam, 35.0, 24.0).kind, rd::RayHitKind::triangle) << "inside the silhouette";
    EXPECT_EQ(pick_ok(rs, cam, 45.0, 24.0).kind, rd::RayHitKind::none) << "just outside it";
}

// P2 (miss). Nothing in the scene and no ground: kind none, no refusal, and the whole RayHit is a default one (t 0.0 is incidental; callers test the kind).
TEST(RenderPickAt, AMissIsAnExplicitNoneHitNotARefusal) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 20.0f, 0.0f, -5.0f, 1.0f, 1.0f, "far-off");
    const rd::RayScene rs = built(scene);
    const rd::RayHit h = pick_ok(rs, camera_at({0.0f, 0.0f, 0.0f}), 10.5, 30.5);
    EXPECT_EQ(h.kind, rd::RayHitKind::none);
    EXPECT_TRUE(same_hit(h, rd::RayHit{}));
    EXPECT_EQ(h.item, rd::kNoMesh);
    EXPECT_EQ(h.triangle, rd::kNoMesh);
    EXPECT_EQ(h.label, rd::kNoLabel);
    EXPECT_EQ(h.sdf_label, 0u);
}

// P3 (sky above the horizon, ground below) and P4 (the nearer surface wins). A ground plane at y = 0, the camera 2 m up looking along -z: a pixel above the centre line
// sees sky (none), one below it sees the ground at height 0 with the plane's label and no draw item; a box top below the camera is hit instead of the ground behind it.
TEST(RenderPickAt, TheSkyIsAMissTheGroundIsHitWithItsLabelAndANearerBoxWins) {
    rd::RenderScene scene = empty_scene();
    rd::GroundPlane g;
    g.normal = {0.0f, 1.0f, 0.0f};
    g.offset = 0.0f;
    g.material = 1;
    g.label = rd::intern_label(scene, "ground");
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    // a quad lying flat at y = 1 under the camera's line of sight: x in [-1, 1], z in [-8, -6]
    {
        const uint32_t mesh = static_cast<uint32_t>(scene.meshes.size());
        scene.meshes.push_back(rect_mesh(1.0f, 1.0f));
        rd::DrawItem d;
        d.mesh_index = mesh;
        d.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.0f, -7.0f)) * glm::mat4_cast(glm::angleAxis(-1.5707964f, glm::vec3(1.0f, 0.0f, 0.0f)));
        d.object_label = rd::intern_label(scene, "box-top");
        scene.statics.push_back(d);
    }
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 2.0f, 0.0f});

    EXPECT_EQ(pick_ok(rs, cam, 32.0, 10.0).kind, rd::RayHitKind::none) << "above the horizon: sky";
    const rd::RayHit below = pick_ok(rs, cam, 8.0, 40.0);
    ASSERT_EQ(below.kind, rd::RayHitKind::ground);
    EXPECT_NEAR(below.point.y, 0.0, 1e-9);
    EXPECT_EQ(below.item, rd::kNoMesh);
    ASSERT_LT(below.label, scene.labels.size());
    EXPECT_EQ(scene.labels[below.label], "ground");
    EXPECT_GT(below.t, 0.1);

    // the ray through (32, 33) meets y = 1 at z = -(1 / tan) ... a pixel whose ray crosses the quad at height 1 before the ground
    const rd::RayHit top = pick_ok(rs, cam, 32.0, 24.0 + 24.0 / 7.0);
    ASSERT_EQ(top.kind, rd::RayHitKind::triangle) << "the quad at height 1 is nearer than the ground under it";
    EXPECT_NEAR(top.point.y, 1.0, 1e-6);
    EXPECT_EQ(scene.labels[top.label], "box-top");
}

// P8 part 1 (the pixel maths). A wall 4 m in front, big enough to hold the whole view: at fov_y 90 degrees the point under pixel (x, y) is
// X = (2x/w - 1) * aspect * 4, Y = (1 - 2y/h) * 4 (aspect = 4/3), so (16, 12) is (-2.6667, +2.0) and (0, 0), the top-left CORNER, is (-5.3333, +4.0), not the
// first pixel's centre. A continuous pixel is used as given: no rounding to the pixel index.
TEST(RenderPickAt, ThePixelIsContinuousFromTheTopLeftCornerWithYDown) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -4.0f, 20.0f, 20.0f, "wall");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});

    const rd::RayHit a = pick_ok(rs, cam, 16.0, 12.0);
    ASSERT_EQ(a.kind, rd::RayHitKind::triangle);
    EXPECT_NEAR(a.point.x, -2.0 * 4.0 / 3.0, 1e-5);
    EXPECT_NEAR(a.point.y, 2.0, 1e-5);
    EXPECT_NEAR(a.point.z, -4.0, 1e-9);

    const rd::RayHit corner = pick_ok(rs, cam, 0.0, 0.0);
    ASSERT_EQ(corner.kind, rd::RayHitKind::triangle);
    EXPECT_NEAR(corner.point.x, -4.0 * 4.0 / 3.0, 1e-5);
    EXPECT_NEAR(corner.point.y, 4.0, 1e-5);

    const rd::RayHit first_centre = pick_ok(rs, cam, 0.5, 0.5);
    EXPECT_NEAR(first_centre.point.x, (2.0 * 0.5 / 64.0 - 1.0) * 4.0 / 3.0 * 4.0, 1e-5);
    EXPECT_NEAR(first_centre.point.y, (1.0 - 2.0 * 0.5 / 48.0) * 4.0, 1e-5);

    const rd::RayHit last = pick_ok(rs, cam, 63.999, 47.999);
    ASSERT_EQ(last.kind, rd::RayHitKind::triangle) << "the bottom-right edge of the last pixel is still inside the view";
    EXPECT_GT(last.point.x, 5.3);
    EXPECT_LT(last.point.y, -3.99);
}

// P8 part 2 (the camera pose). Turned a quarter turn left about +y, the camera looks along -x: the optical axis hits a wall at x = -5 at t = 5, and a pixel to the
// right of the axis sees toward -z.
TEST(RenderPickAt, TheCameraOrientationTurnsTheRay) {
    rd::RenderScene scene = empty_scene();
    {
        const uint32_t mesh = static_cast<uint32_t>(scene.meshes.size());
        scene.meshes.push_back(rect_mesh(20.0f, 20.0f));
        rd::DrawItem d;
        d.mesh_index = mesh;
        d.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(-5.0f, 0.0f, 0.0f)) * glm::mat4_cast(glm::angleAxis(1.5707964f, glm::vec3(0.0f, 1.0f, 0.0f)));
        d.object_label = rd::intern_label(scene, "west-wall");
        scene.statics.push_back(d);
    }
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f}, glm::angleAxis(1.5707964f, glm::vec3(0.0f, 1.0f, 0.0f)));
    const rd::RayHit axis = pick_ok(rs, cam, 32.0, 24.0);
    ASSERT_EQ(axis.kind, rd::RayHitKind::triangle);
    EXPECT_NEAR(axis.t, 5.0, 1e-5);
    EXPECT_NEAR(axis.point.x, -5.0, 1e-5);
    const rd::RayHit right = pick_ok(rs, cam, 48.0, 24.0);
    ASSERT_EQ(right.kind, rd::RayHitKind::triangle);
    EXPECT_LT(right.point.z, -1.0) << "right of the axis, looking along -x, is toward -z";
}

// The near and far planes bound the pick as they bound the picture: a wall nearer than near_plane is looked through, one beyond far_plane is not there.
TEST(RenderPickAt, HitsCountOnlyBetweenTheNearAndFarPlanes) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -0.05f, 5.0f, 5.0f, "too-near");
    add_rect(scene, 0.0f, 0.0f, -3.0f, 5.0f, 5.0f, "behind-it");
    add_rect(scene, 0.0f, 0.0f, -50.0f, 5.0f, 5.0f, "too-far");
    const rd::RayScene rs = built(scene);
    rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});
    const rd::RayHit h = pick_ok(rs, cam, 32.0, 24.0);
    ASSERT_EQ(h.kind, rd::RayHitKind::triangle);
    EXPECT_EQ(scene.labels[h.label], "behind-it");
    EXPECT_NEAR(h.t, 3.0, 1e-9);

    cam.far_plane = 10.0f;
    rd::RenderScene far_only = empty_scene();
    add_rect(far_only, 0.0f, 0.0f, -50.0f, 5.0f, 5.0f, "too-far");
    EXPECT_EQ(pick_ok(built(far_only), cam, 32.0, 24.0).kind, rd::RayHitKind::none);
}

// P8 part 3 (refusals by name). A pixel outside [0, w) x [0, h), NaN or infinity, a zero size and an impossible camera are refused naming the field; the corners just
// inside (0, 0) and (w - 0.001, h - 0.001) are accepted; no refusal is a miss.
TEST(RenderPickAt, ABadPixelSizeOrCameraIsRefusedByName) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -4.0f, 20.0f, 20.0f, "wall");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double kInf = std::numeric_limits<double>::infinity();

    const auto refused = [&](const rd::Camera& c, uint32_t w, uint32_t h, double x, double y, const std::string& field) {
        const spade::Result<rd::RayHit> r = rd::pick_at(rs, c, w, h, x, y, 0xFFFFFFFFu);
        if (r.has_value()) {
            ADD_FAILURE() << "accepted: " << field << " (x " << x << ", y " << y << ", " << w << "x" << h << ")";
            return;
        }
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument) << field;
        EXPECT_NE(r.error().context.find("pick_at " + field), std::string::npos) << "refusal should name 'pick_at " << field << "': " << r.error().context;
    };
    refused(cam, kW, kH, -0.001, 10.0, "x");
    refused(cam, kW, kH, 64.0, 10.0, "x");
    refused(cam, kW, kH, kNaN, 10.0, "x");
    refused(cam, kW, kH, kInf, 10.0, "x");
    refused(cam, kW, kH, 10.0, -0.001, "y");
    refused(cam, kW, kH, 10.0, 48.0, "y");
    refused(cam, kW, kH, 10.0, kNaN, "y");
    refused(cam, 0, kH, 0.0, 0.0, "width");
    refused(cam, kW, 0, 0.0, 0.0, "height");
    rd::Camera bad = cam;
    bad.fov_y_radians = 0.0f;
    refused(bad, kW, kH, 10.0, 10.0, "camera");
    bad = cam;
    bad.fov_y_radians = static_cast<float>(kPi);
    refused(bad, kW, kH, 10.0, 10.0, "camera");
    bad = cam;
    bad.near_plane = 0.0f;
    refused(bad, kW, kH, 10.0, 10.0, "camera");
    bad = cam;
    bad.far_plane = bad.near_plane;
    refused(bad, kW, kH, 10.0, 10.0, "camera");
    bad = cam;
    bad.position.x = std::numeric_limits<float>::quiet_NaN();
    refused(bad, kW, kH, 10.0, 10.0, "camera");

    EXPECT_EQ(pick_ok(rs, cam, 0.0, 0.0).kind, rd::RayHitKind::triangle);
    EXPECT_EQ(pick_ok(rs, cam, 63.999, 47.999).kind, rd::RayHitKind::triangle);
}

// P5 (layer mask, the d2 rule). No mesh item carries a layer yet, so every mask gives the same RayHit: you pick what you see. The prop-layer slice changes this on
// purpose (PL bars).
TEST(RenderPickAt, TheLayerMaskChangesNothingWhileNoItemCarriesALayer) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -5.0f, 1.0f, 1.0f, "gate");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});
    const rd::RayHit all = pick_ok(rs, cam, 32.0, 24.0, 0xFFFFFFFFu);
    ASSERT_EQ(all.kind, rd::RayHitKind::triangle);
    for (const uint32_t mask : {0x1u, 0u, 0xFFFFFFFEu}) EXPECT_TRUE(same_hit(all, pick_ok(rs, cam, 32.0, 24.0, mask))) << "mask " << mask;
}

// P6 (SDF leaf label). A sphere with a box cut from it, the box's nodes labelled 8 and the sphere's 7, seen from +x along the optical axis: the cut face reads the box's
// label, the ball above the notch the sphere's; kind sdf; nodes with no label read 0.
TEST(RenderPickAt, ASdfHitReadsTheLabelOfTheLeafThatOwnsTheSurface) {
    spade::WorldBuilder b;
    b.name("pick-at-sdf").capacities(spade::Capacities{.bodies = 1, .force_elements = 1, .sensors = 1, .contacts = 1});
    b.sphere(1.0f).label_for_last_node(7);
    b.box(glm::vec3(0.5f, 0.3f, 0.3f), spade::SdfPose{.position = glm::vec3(0.9f, 0.0f, 0.0f)}).label_for_last_node(8);
    b.subtract();
    const spade::Result<spade::WorldDesc> world = b.build();
    ASSERT_TRUE(world.has_value()) << (world ? "" : world.error().context);
    spade::Result<rd::RenderScene> scene = rd::scene_from_world(*world, {});
    ASSERT_TRUE(scene.has_value()) << (scene ? "" : scene.error().context);
    const rd::RayScene rs = built(*scene);
    const glm::quat look_west = glm::angleAxis(1.5707964f, glm::vec3(0.0f, 1.0f, 0.0f));  // forward -z -> -x

    const rd::RayHit notch = pick_ok(rs, camera_at({5.0f, 0.1f, 0.1f}, look_west), 32.0, 24.0);
    ASSERT_EQ(notch.kind, rd::RayHitKind::sdf);
    EXPECT_EQ(notch.sdf_label, 8u) << "the cut face is the box's surface";
    const rd::RayHit ball = pick_ok(rs, camera_at({5.0f, 0.6f, 0.0f}, look_west), 32.0, 24.0);
    ASSERT_EQ(ball.kind, rd::RayHitKind::sdf);
    EXPECT_EQ(ball.sdf_label, 7u) << "above the notch the surface is the ball's";

    spade::WorldBuilder plain;
    plain.name("pick-at-sdf-plain").capacities(spade::Capacities{.bodies = 1, .force_elements = 1, .sensors = 1, .contacts = 1});
    plain.sphere(1.0f).box(glm::vec3(0.2f, 0.2f, 0.2f)).subtract();
    const spade::Result<spade::WorldDesc> unlabelled = plain.build();
    ASSERT_TRUE(unlabelled.has_value());
    spade::Result<rd::RenderScene> scene2 = rd::scene_from_world(*unlabelled, {});
    ASSERT_TRUE(scene2.has_value());
    const rd::RayHit h = pick_ok(built(*scene2), camera_at({5.0f, 0.5f, 0.4f}, look_west), 32.0, 24.0);
    ASSERT_EQ(h.kind, rd::RayHitKind::sdf);
    EXPECT_EQ(h.sdf_label, 0u);
}

// P7 (the label of a prop, the name route). Two props with no collider, named by the host in SceneLabels::props, one a group member: the pick returns the label whose name
// IS the host's: scene.labels[hit.label] == "crate" and "fleet/alpha". scene_from_world interns the host's names, so no source-id field is added.
TEST(RenderPickAt, APropIsPickedByTheNameTheHostGaveIt) {
    spade::WorldBuilder b;
    b.name("pick-at-props").capacities(spade::Capacities{.bodies = 1, .force_elements = 1, .sensors = 1, .contacts = 1});
    b.material(spade::MaterialDesc{.name = "default"});
    b.prop("props/crate", spade::SdfPose{.position = glm::vec3(0.0f, 0.0f, -5.0f)}, 0);
    b.prop("props/drone", spade::SdfPose{.position = glm::vec3(3.0f, 0.0f, -5.0f)}, 0);
    const spade::Result<spade::WorldDesc> world = b.build();
    ASSERT_TRUE(world.has_value()) << (world ? "" : world.error().context);
    std::vector<rd::NamedMesh> resolved(2);
    resolved[0].ref = "props/crate";
    resolved[0].mesh = rect_mesh(1.0f, 1.0f);
    resolved[1].ref = "props/drone";
    resolved[1].mesh = rect_mesh(1.0f, 1.0f);
    const std::vector<std::string> prop_names = {"crate", "fleet/alpha"};
    rd::SceneLabels labels;
    labels.props = prop_names;
    spade::Result<rd::RenderScene> scene = rd::scene_from_world(*world, resolved, labels);
    ASSERT_TRUE(scene.has_value()) << (scene ? "" : scene.error().context);
    const rd::RayScene rs = built(*scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});

    const rd::RayHit crate = pick_ok(rs, cam, 32.0, 24.0);
    ASSERT_EQ(crate.kind, rd::RayHitKind::triangle);
    ASSERT_LT(crate.label, scene->labels.size());
    EXPECT_EQ(scene->labels[crate.label], "crate");
    const rd::RayHit member = pick_ok(rs, cam, 46.4, 24.0);  // x = 3 m at 5 m depth: 32 + 3 / (4/3 * 5) * 32 = 46.4
    ASSERT_EQ(member.kind, rd::RayHitKind::triangle);
    ASSERT_LT(member.label, scene->labels.size());
    EXPECT_EQ(scene->labels[member.label], "fleet/alpha");
}

// P9 (deterministic). The same scene, camera, pixel and mask give the same bits twice and after a RayScene rebuilt from the same RenderScene; two coincident walls tie on
// distance and the build's own order decides (the first item), on both builds.
TEST(RenderPickAt, TheSameInputsGiveTheSameBitsAndATieGoesToTheFirstItem) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -5.0f, 2.0f, 2.0f, "first");
    add_rect(scene, 0.0f, 0.0f, -5.0f, 2.0f, 2.0f, "second");
    const rd::RayScene one = built(scene);
    const rd::RayScene two = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});
    const rd::RayHit a = pick_ok(one, cam, 33.3, 25.7);
    const rd::RayHit b = pick_ok(one, cam, 33.3, 25.7);
    const rd::RayHit c = pick_ok(two, cam, 33.3, 25.7);
    ASSERT_EQ(a.kind, rd::RayHitKind::triangle);
    EXPECT_TRUE(same_hit(a, b));
    EXPECT_TRUE(same_hit(a, c));
    EXPECT_EQ(a.item, 0u) << "the tie goes to the build's own order";
    EXPECT_EQ(scene.labels[a.label], "first");
}

// P10 (agrees with the picture). The instance-id channel of a pinhole camera frame of the same view (fx = fy = (h / 2) / tan(fov / 2) = 24, the centre at (32, 24), the
// camera frame's z forward and y down mapped from this camera's -z forward and y up) is pinned first at the optical axis, then 20 pixels drawn by a fixed seed at least 2 px inside
// a region (the four pixels 2 px away on each axis read the same label) agree with pick_at's label through the host label table.
TEST(RenderPickAt, WhatYouClickIsWhatTheInstanceIdChannelSees) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -5.0f, 1.5f, 1.2f, "near-gate");
    add_rect(scene, -2.5f, 0.5f, -9.0f, 2.5f, 3.0f, "left-wall");
    add_rect(scene, 3.0f, -1.0f, -12.0f, 4.0f, 2.0f, "right-wall");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});

    rd::CameraFrameDesc d;
    d.lens.kind = rd::kLensPinhole;
    d.lens.width = kW;
    d.lens.height = kH;
    d.lens.fx = d.lens.fy = 24.0;
    d.lens.cx = 32.0;
    d.lens.cy = 24.0;
    d.position = glm::dvec3(0.0);
    d.camera_to_world = glm::dmat3(glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, -1.0, 0.0), glm::dvec3(0.0, 0.0, -1.0));  // right, down, forward
    d.channels = rd::kChannelInstanceId;
    for (std::size_t i = 0; i < scene.labels.size(); ++i) d.label_ids.push_back(static_cast<uint16_t>(i + 1u));
    const spade::Result<rd::CameraFrame> frame = rd::render_camera_frame(scene, rs, d);
    ASSERT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
    ASSERT_EQ(frame->instance_id.size(), static_cast<std::size_t>(kW) * kH);

    const auto id_of = [&](double x, double y) -> uint16_t {
        const rd::RayHit h = pick_ok(rs, cam, x, y);
        return h.kind == rd::RayHitKind::none ? uint16_t{0} : d.label_ids[h.label];
    };
    // pinned first: the optical axis is the corner shared by pixels 31/32 and 23/24: both read the near gate, as the lens's own centre ray does
    const glm::dvec3 axis = rd::lens_ray(d.lens, 32.0, 24.0);
    EXPECT_NEAR(axis.x, 0.0, 1e-12);
    EXPECT_NEAR(axis.y, 0.0, 1e-12);
    EXPECT_NEAR(axis.z, 1.0, 1e-12);
    EXPECT_EQ(id_of(32.0, 24.0), 1u) << "label 0 is 'near-gate', host id 1";
    EXPECT_EQ(frame->instance_id[24u * kW + 32u], 1u);

    uint32_t seed = 20260130u;
    const auto next = [&seed]() { seed = seed * 1664525u + 1013904223u; return seed >> 8; };
    uint32_t checked = 0, tries = 0;
    while (checked < 20 && tries < 20000) {
        ++tries;
        const uint32_t i = 2u + next() % (kW - 4u), j = 2u + next() % (kH - 4u);
        const uint16_t here = id_of(i + 0.5, j + 0.5);
        if (id_of(i - 1.5, j + 0.5) != here || id_of(i + 2.5, j + 0.5) != here || id_of(i + 0.5, j - 1.5) != here || id_of(i + 0.5, j + 2.5) != here) continue;
        EXPECT_EQ(here, frame->instance_id[static_cast<std::size_t>(j) * kW + i]) << "pixel (" << i << ", " << j << ")";
        ++checked;
    }
    EXPECT_EQ(checked, 20u) << "found 20 interior pixels";
}

// ---- the follow-up (Test/Docs' check of P1-P10, small gaps) -------------------------------------------------------------------------------------------------------

// A scaled framebuffer: KAT's high-DPI window hands FRAMEBUFFER pixels, so the same view at twice the width and height with every pixel doubled picks the same bits (the
// ndc maths is exact for a power of two). Checked on the gate's centre, a pixel just inside its edge, a pixel just outside it, and the ground below the horizon.
TEST(RenderPickAt, ADoubledFramebufferWithDoubledPixelsPicksTheSameThing) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 2.0f, -5.0f, 1.0f, 1.0f, "gate");  // level with the camera (2 m up), the ground at y = 0 below it
    rd::GroundPlane g;
    g.normal = {0.0f, 1.0f, 0.0f};
    g.offset = 0.0f;
    g.material = 1;
    g.label = rd::intern_label(scene, "ground");
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 2.0f, 0.0f});
    for (const std::pair<double, double>& p : {std::pair{32.0, 24.0}, {35.0, 24.0}, {45.0, 24.0}, {8.5, 40.25}, {0.0, 0.0}, {63.999, 47.999}}) {
        const spade::Result<rd::RayHit> small = rd::pick_at(rs, cam, kW, kH, p.first, p.second, 0xFFFFFFFFu);
        const spade::Result<rd::RayHit> big = rd::pick_at(rs, cam, 2 * kW, 2 * kH, 2.0 * p.first, 2.0 * p.second, 0xFFFFFFFFu);
        ASSERT_TRUE(small.has_value() && big.has_value()) << p.first << ", " << p.second;
        EXPECT_TRUE(same_hit(*small, *big)) << "pixel (" << p.first << ", " << p.second << ") and its doubled twin give different hits";
    }
    EXPECT_EQ(pick_ok(rs, cam, 32.0, 24.0).kind, rd::RayHitKind::triangle) << "the gate";
    EXPECT_EQ(pick_ok(rs, cam, 8.5, 40.25).kind, rd::RayHitKind::ground) << "the ground";
    EXPECT_EQ(pick_ok(rs, cam, 45.0, 24.0).kind, rd::RayHitKind::none) << "beside the gate: sky";
    // the doubled view's own edge: (127.999, 95.999) is inside, (128, 96) is refused for the doubled size.
    EXPECT_TRUE(rd::pick_at(rs, cam, 2 * kW, 2 * kH, 127.999, 95.999, 0xFFFFFFFFu).has_value());
    EXPECT_FALSE(rd::pick_at(rs, cam, 2 * kW, 2 * kH, 128.0, 96.0, 0xFFFFFFFFu).has_value());
}

// Near and far are PLANE depths (as the raster clips them), not ray distances. At the view's corner the ray is longer than the plane depth by |cam_dir| = sqrt(34) / 3
// (1.9437). A wall 0.5 deep is nearer than near_plane 0.6 on the axis AND at the corner (a ray-distance rule would find the corner at t = 0.97 and hit it); a wall 9.9 deep is
// inside far_plane 10 on the axis AND at the corner, where its ray distance is 19.2, beyond 10 (a ray-distance rule would drop it). A wall 10.1 deep is out everywhere.
TEST(RenderPickAt, NearAndFarArePlaneDepthsSoAnOffAxisPixelAgreesWithTheCentre) {
    const double len = std::sqrt(34.0) / 3.0;  // |(-4/3, 1, -1)|, the corner pixel's unnormalised direction at fov 90 degrees, aspect 4/3
    rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});
    cam.near_plane = 0.6f;
    cam.far_plane = 10.0f;

    rd::RenderScene near_scene = empty_scene();
    add_rect(near_scene, 0.0f, 0.0f, -0.5f, 20.0f, 20.0f, "too-near-wall");
    const rd::RayScene near_rs = built(near_scene);
    EXPECT_EQ(pick_ok(near_rs, cam, 32.0, 24.0).kind, rd::RayHitKind::none) << "depth 0.5 is before the near plane on the axis";
    EXPECT_EQ(pick_ok(near_rs, cam, 0.0, 0.0).kind, rd::RayHitKind::none) << "and at the corner, where the ray distance (0.97) is past 0.6 but the plane depth is not";

    rd::RenderScene in_scene = empty_scene();
    add_rect(in_scene, 0.0f, 0.0f, -9.9f, 20.0f, 20.0f, "inside-wall");
    const rd::RayScene in_rs = built(in_scene);
    const rd::RayHit axis = pick_ok(in_rs, cam, 32.0, 24.0);
    ASSERT_EQ(axis.kind, rd::RayHitKind::triangle);
    EXPECT_NEAR(axis.t, 9.9, 1e-5);
    const rd::RayHit corner = pick_ok(in_rs, cam, 0.0, 0.0);
    ASSERT_EQ(corner.kind, rd::RayHitKind::triangle) << "depth 9.9 is inside the far plane at the corner too, though the ray distance is past 10";
    EXPECT_NEAR(corner.t, 9.9 * len, 1e-4) << "t stays the RAY distance";
    EXPECT_GT(corner.t, 10.0);

    rd::RenderScene out_scene = empty_scene();
    add_rect(out_scene, 0.0f, 0.0f, -10.1f, 20.0f, 20.0f, "beyond-wall");
    const rd::RayScene out_rs = built(out_scene);
    EXPECT_EQ(pick_ok(out_rs, cam, 32.0, 24.0).kind, rd::RayHitKind::none);
    EXPECT_EQ(pick_ok(out_rs, cam, 0.0, 0.0).kind, rd::RayHitKind::none);
}

// The ground under a pixel, exactly. Camera 2 m up at fov 90 degrees, no turn: pixel (8, 40) has the direction (-1, -2/3, -1), which meets y = 0 after 3 of its y-steps,
// at the point (-3, 0, -3), a ray distance of sqrt(22). Pins the number, not only t > 0.1.
TEST(RenderPickAt, TheGroundUnderAPixelIsHitAtItsExactDistanceAndPoint) {
    rd::RenderScene scene = empty_scene();
    rd::GroundPlane g;
    g.normal = {0.0f, 1.0f, 0.0f};
    g.offset = 0.0f;
    g.material = 1;
    g.label = rd::intern_label(scene, "ground");
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    const rd::RayHit h = pick_ok(built(scene), camera_at({0.0f, 2.0f, 0.0f}), 8.0, 40.0);
    ASSERT_EQ(h.kind, rd::RayHitKind::ground);
    // 1e-6, not 1e-9: the camera's fov is a float, float(pi / 2) is 4.4e-8 above pi / 2, so tan(fov / 2) is 1 + 4.4e-8 and every number here moves by about 1e-7 (the picture does the same).
    EXPECT_NEAR(h.t, std::sqrt(22.0), 1e-6);
    EXPECT_NEAR(h.point.x, -3.0, 1e-6);
    EXPECT_NEAR(h.point.y, 0.0, 1e-9);
    EXPECT_NEAR(h.point.z, -3.0, 1e-6);
}

// A prop the host gave no name (empty SceneLabels): it still has a name, never an empty one -- scene_from_world's default "prop <i>: <mesh_ref>".
TEST(RenderPickAt, APropTheHostDidNotNameIsPickedByTheDefaultNameNeverAnEmptyOne) {
    spade::WorldBuilder b;
    b.name("pick-at-unnamed").capacities(spade::Capacities{.bodies = 1, .force_elements = 1, .sensors = 1, .contacts = 1});
    b.material(spade::MaterialDesc{.name = "default"});
    b.prop("props/crate", spade::SdfPose{.position = glm::vec3(0.0f, 0.0f, -5.0f)}, 0);
    const spade::Result<spade::WorldDesc> world = b.build();
    ASSERT_TRUE(world.has_value()) << (world ? "" : world.error().context);
    std::vector<rd::NamedMesh> resolved(1);
    resolved[0].ref = "props/crate";
    resolved[0].mesh = rect_mesh(1.0f, 1.0f);
    spade::Result<rd::RenderScene> scene = rd::scene_from_world(*world, resolved);
    ASSERT_TRUE(scene.has_value()) << (scene ? "" : scene.error().context);
    const rd::RayHit h = pick_ok(built(*scene), camera_at({0.0f, 0.0f, 0.0f}), 32.0, 24.0);
    ASSERT_EQ(h.kind, rd::RayHitKind::triangle);
    ASSERT_NE(h.label, rd::kNoLabel);
    ASSERT_LT(h.label, scene->labels.size());
    EXPECT_FALSE(scene->labels[h.label].empty());
    EXPECT_EQ(scene->labels[h.label], "prop 0: props/crate");
}

// Infinities are refused in either sign on either axis (the earlier test pins x = +inf and the NaNs; y = +inf was missing).
TEST(RenderPickAt, InfinityOnEitherAxisInEitherSignIsRefusedByName) {
    rd::RenderScene scene = empty_scene();
    add_rect(scene, 0.0f, 0.0f, -4.0f, 20.0f, 20.0f, "wall");
    const rd::RayScene rs = built(scene);
    const rd::Camera cam = camera_at({0.0f, 0.0f, 0.0f});
    constexpr double kInf = std::numeric_limits<double>::infinity();
    const auto refused = [&](double x, double y, const std::string& field) {
        const spade::Result<rd::RayHit> r = rd::pick_at(rs, cam, kW, kH, x, y, 0xFFFFFFFFu);
        ASSERT_FALSE(r.has_value()) << "accepted (" << x << ", " << y << ")";
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
        EXPECT_NE(r.error().context.find("pick_at " + field), std::string::npos) << r.error().context;
    };
    refused(10.0, kInf, "y");
    refused(10.0, -kInf, "y");
    refused(kInf, 10.0, "x");
    refused(-kInf, 10.0, "x");
}
