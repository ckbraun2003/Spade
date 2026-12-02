// The transform gizmo (the lead's ask after editor Task 12; Unity's and
// Unreal's basic): where it is drawn, what a ray hits, and what a drag along
// an axis, in a plane or about an axis makes of the pose, with snapping.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "editing/gizmo.hpp"           // the shared header, reached through spade::editing
#include "../sandbox/screen_ray.hpp"  // ray_from_screen()
#include "../sandbox/editor_gizmo.hpp"
#include "../sandbox/orbit_camera.hpp"
#include "render/pick.hpp"
#include "render/ray_scene.hpp"
#include "render/scene.hpp"

namespace {

namespace ed = spade::sandbox::editor;
using ed::GizmoHandle;
using ed::GizmoTool;
using Kind = ed::GizmoHandle::Kind;

constexpr uint32_t kW = 800;
constexpr uint32_t kH = 600;
const glm::vec3 kCentre(1.0f, 0.5f, -0.5f);

// The editor's camera, orbiting the centre from 5 m, turned so that no handle
// is seen edge-on (an edge-on plane or ring is not drawn, as in Unity).
[[nodiscard]] spade::render::Camera camera() {
    spade::sandbox::OrbitCamera c;
    c.target = kCentre;
    c.distance = 5.0f;
    c.yaw = 0.6f;
    return c.to_render_camera();
}

struct Ray {
    glm::vec3 origin;
    glm::vec3 direction;
};

// The view's ray through the pixel where `p` is drawn: what a click there gives.
[[nodiscard]] Ray ray_at(const spade::render::Camera& cam, glm::vec3 p) {
    const std::optional<glm::vec2> px = ed::project(cam, p, kW, kH);
    EXPECT_TRUE(px.has_value());
    const glm::vec2 at = px.value_or(glm::vec2(0.0f));
    const spade::sandbox::Ray r = spade::sandbox::ray_from_screen(cam, at.x, at.y, kW, kH);
    return Ray{r.origin, r.direction};
}

[[nodiscard]] glm::vec3 unit(int axis) {
    glm::vec3 e(0.0f);
    e[axis] = 1.0f;
    return e;
}

[[nodiscard]] GizmoHandle hit_at(GizmoTool tool, glm::vec3 p) {
    const spade::render::Camera cam = camera();
    const Ray r = ray_at(cam, p);
    return ed::gizmo_hit(tool, cam, kCentre, r.origin, r.direction);
}

[[nodiscard]] ed::GizmoPose start_pose() {
    return ed::GizmoPose{kCentre, glm::angleAxis(0.4f, glm::normalize(glm::vec3(1.0f, 2.0f, 0.5f)))};
}

// Equal rotations, either sign of the quaternion.
[[nodiscard]] bool same_rotation(glm::quat a, glm::quat b) { return std::abs(glm::dot(a, b)) > 1.0f - 1e-5f; }

}  // namespace

TEST(EditorGizmo, TheProjectionInvertsTheViewsRay) {
    const spade::render::Camera cam = camera();
    for (const glm::vec2 px : {glm::vec2(10.0f, 20.0f), glm::vec2(400.0f, 300.0f), glm::vec2(790.0f, 590.0f)}) {
        const spade::sandbox::Ray r = spade::sandbox::ray_from_screen(cam, px.x, px.y, kW, kH);
        const std::optional<glm::vec2> back = ed::project(cam, r.origin + 3.0f * r.direction, kW, kH);
        ASSERT_TRUE(back.has_value());
        EXPECT_NEAR(back->x, px.x, 1e-2f);
        EXPECT_NEAR(back->y, px.y, 1e-2f);
    }
    // Behind the camera is not drawn.
    const spade::sandbox::Ray r = spade::sandbox::ray_from_screen(cam, 400.0f, 300.0f, kW, kH);
    EXPECT_FALSE(ed::project(cam, r.origin - r.direction, kW, kH).has_value());
}

// The gizmo keeps its size on screen: its arms grow with its distance.
TEST(EditorGizmo, ItsSizeFollowsItsDistance) {
    spade::sandbox::OrbitCamera c;
    c.target = kCentre;
    c.distance = 5.0f;
    const float near = ed::gizmo_size(c.to_render_camera(), kCentre);
    c.distance = 10.0f;
    const float far = ed::gizmo_size(c.to_render_camera(), kCentre);
    EXPECT_GT(near, 0.0f);
    EXPECT_NEAR(far / near, 2.0f, 1e-3f);
}

TEST(EditorGizmo, EachMoveHandleIsHitWhereItIsDrawn) {
    const float l = ed::gizmo_size(camera(), kCentre);
    for (int a = 0; a < 3; ++a) {
        EXPECT_EQ(hit_at(GizmoTool::move, kCentre + 0.7f * l * unit(a)), (GizmoHandle{Kind::axis, a})) << a;
        const glm::vec3 in_plane = unit((a + 1) % 3) + unit((a + 2) % 3);
        EXPECT_EQ(hit_at(GizmoTool::move, kCentre + 0.3f * l * in_plane), (GizmoHandle{Kind::plane, a})) << a;
    }
    EXPECT_EQ(hit_at(GizmoTool::move, kCentre + 3.0f * l * glm::vec3(1.0f, 1.0f, 0.0f)), GizmoHandle{});
}

TEST(EditorGizmo, EachRingIsHitOnItsCircle) {
    const float l = ed::gizmo_size(camera(), kCentre);
    for (int a = 0; a < 3; ++a) {
        const glm::vec3 on_ring = l * glm::normalize(unit((a + 1) % 3) + unit((a + 2) % 3));
        EXPECT_EQ(hit_at(GizmoTool::rotate, kCentre + on_ring), (GizmoHandle{Kind::ring, a})) << a;
    }
    EXPECT_EQ(hit_at(GizmoTool::rotate, kCentre + 3.0f * l * glm::vec3(1.0f, 1.0f, 0.0f)), GizmoHandle{});
}

TEST(EditorGizmo, AnAxisDragMovesAlongItsAxisOnly) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    const Ray press = ray_at(cam, kCentre + 0.6f * l * unit(0));
    const std::optional<ed::GizmoDrag> drag =
        ed::GizmoDrag::begin(GizmoHandle{Kind::axis, 0}, start_pose(), press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    const Ray now = ray_at(cam, kCentre + (0.6f * l + 0.8f) * unit(0));
    const ed::GizmoPose moved = drag->update(now.origin, now.direction, ed::Snap{});
    EXPECT_NEAR(moved.position.x, kCentre.x + 0.8f, 1e-3f);
    EXPECT_EQ(moved.position.y, kCentre.y);
    EXPECT_EQ(moved.position.z, kCentre.z);
    EXPECT_TRUE(same_rotation(moved.rotation, start_pose().rotation));
}

TEST(EditorGizmo, APlaneDragStaysInItsPlane) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    const glm::vec3 handle = kCentre + 0.3f * l * glm::vec3(1.0f, 0.0f, 1.0f);  // the ground plane's
    const Ray press = ray_at(cam, handle);
    const std::optional<ed::GizmoDrag> drag =
        ed::GizmoDrag::begin(GizmoHandle{Kind::plane, 1}, start_pose(), press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    const Ray now = ray_at(cam, handle + glm::vec3(0.5f, 0.0f, -0.7f));
    const ed::GizmoPose moved = drag->update(now.origin, now.direction, ed::Snap{});
    EXPECT_EQ(moved.position.y, kCentre.y);
    EXPECT_NEAR(moved.position.x, kCentre.x + 0.5f, 1e-3f);
    EXPECT_NEAR(moved.position.z, kCentre.z - 0.7f, 1e-3f);
}

// Snapping puts the moved axes on the grid; the others keep their values.
TEST(EditorGizmo, SnappingPutsTheMovedAxisOnTheGrid) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    const Ray press = ray_at(cam, kCentre + 0.6f * l * unit(0));
    const std::optional<ed::GizmoDrag> drag =
        ed::GizmoDrag::begin(GizmoHandle{Kind::axis, 0}, start_pose(), press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    const Ray now = ray_at(cam, kCentre + (0.6f * l + 0.8f) * unit(0));
    ed::Snap snap;
    snap.on = true;
    snap.move = 0.25f;
    const ed::GizmoPose moved = drag->update(now.origin, now.direction, snap);
    EXPECT_EQ(moved.position.x, 1.75f);  // 1.0 + 0.8, to the nearest 0.25
    EXPECT_EQ(moved.position.y, kCentre.y);
    EXPECT_EQ(moved.position.z, kCentre.z);
}

// BLD-304 gizmo_scale. Spade's assets take ONE scale, so the scale tool is three arms ending in boxes, every one of which scales the
// whole object; a drag is the ratio of where the ray now meets the arm to where it first did, and it moves and turns nothing.
TEST(EditorGizmo, EachScaleArmIsHitAndTheScaleToolHasNoPlanesOrRings) {
    const float l = ed::gizmo_size(camera(), kCentre);
    for (int a = 0; a < 3; ++a) {
        EXPECT_EQ(hit_at(GizmoTool::scale, kCentre + 0.7f * l * unit(a)), (GizmoHandle{Kind::scale, a})) << a;
        const glm::vec3 in_plane = unit((a + 1) % 3) + unit((a + 2) % 3);
        EXPECT_EQ(hit_at(GizmoTool::scale, kCentre + 0.3f * l * in_plane), GizmoHandle{}) << "no plane handle, axis " << a;
        const glm::vec3 on_ring = l * glm::normalize(in_plane);
        EXPECT_NE(hit_at(GizmoTool::scale, kCentre + on_ring).kind, Kind::ring) << "no ring handle, axis " << a;
    }
    EXPECT_EQ(hit_at(GizmoTool::scale, kCentre + 3.0f * l * glm::vec3(1.0f, 1.0f, 0.0f)), GizmoHandle{});
}

TEST(EditorGizmo, AScaleDragScalesByTheRatioAlongTheArmAndMovesAndTurnsNothing) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    ed::GizmoPose start = start_pose();
    start.scale = 1.5f;
    const Ray press = ray_at(cam, kCentre + 0.5f * l * unit(1));
    const std::optional<ed::GizmoDrag> drag = ed::GizmoDrag::begin(GizmoHandle{Kind::scale, 1}, start, press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    const auto at = [&](float along_l) {
        const Ray now = ray_at(cam, kCentre + along_l * l * unit(1));
        return drag->update(now.origin, now.direction, ed::Snap{});
    };
    const ed::GizmoPose doubled = at(1.0f);
    EXPECT_NEAR(doubled.scale, 3.0f, 2e-3f) << "twice as far along the arm, twice the size";
    EXPECT_EQ(doubled.position, start.position);
    EXPECT_TRUE(same_rotation(doubled.rotation, start.rotation));
    EXPECT_NEAR(at(0.25f).scale, 0.75f, 2e-3f) << "half as far, half the size";
    EXPECT_NEAR(at(0.5f).scale, 1.5f, 2e-3f) << "back where it began, the size it began";
    EXPECT_GT(at(-0.8f).scale, 0.0f) << "dragged through the centre it stays above 0 (a scale is > 0)";
    EXPECT_EQ(at(-0.8f).scale, ed::kMinGizmoScale);
}

TEST(EditorGizmo, TheOtherToolsLeaveTheScaleAlone) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    ed::GizmoPose start = start_pose();
    start.scale = 2.5f;
    const Ray press = ray_at(cam, kCentre + 0.6f * l * unit(0));
    const std::optional<ed::GizmoDrag> drag = ed::GizmoDrag::begin(GizmoHandle{Kind::axis, 0}, start, press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    const Ray now = ray_at(cam, kCentre + (0.6f * l + 0.8f) * unit(0));
    EXPECT_EQ(drag->update(now.origin, now.direction, ed::Snap{}).scale, 2.5f);
}

TEST(EditorGizmo, ScaleSnapsToTheStepAndNeverToZero) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    const Ray press = ray_at(cam, kCentre + 0.5f * l * unit(2));
    const std::optional<ed::GizmoDrag> drag =
        ed::GizmoDrag::begin(GizmoHandle{Kind::scale, 2}, start_pose(), press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    ed::Snap snap;
    snap.on = true;
    snap.scale = 0.1f;
    const Ray a = ray_at(cam, kCentre + 0.685f * l * unit(2));  // x1.37
    EXPECT_NEAR(drag->update(a.origin, a.direction, snap).scale, 1.4f, 1e-4f);
    const Ray b = ray_at(cam, kCentre + 0.01f * l * unit(2));  // almost nothing
    EXPECT_NEAR(drag->update(b.origin, b.direction, snap).scale, 0.1f, 1e-4f) << "the smallest step, not 0";
}

TEST(EditorGizmo, APressAtTheCentreCannotHoldAScaleHandle) {
    const spade::render::Camera cam = camera();
    const Ray press = ray_at(cam, kCentre);
    EXPECT_FALSE(ed::GizmoDrag::begin(GizmoHandle{Kind::scale, 0}, start_pose(), press.origin, press.direction).has_value())
        << "a ratio to a point at the centre is not a ratio";
}

TEST(EditorGizmo, TheScaleToolDrawsThreeArmsWithBoxesAndMarksTheHotOne) {
    const spade::render::Camera cam = camera();
    const std::vector<ed::GizmoLine> lines = ed::gizmo_lines(GizmoTool::scale, cam, kW, kH, kCentre, GizmoHandle{Kind::scale, 2});
    std::size_t per_axis[3] = {0, 0, 0};
    for (const ed::GizmoLine& line : lines) {
        ASSERT_GE(line.axis, 0);
        ASSERT_LT(line.axis, 3);
        ++per_axis[line.axis];
        EXPECT_EQ(line.hot, line.axis == 2) << "only the hot arm is lit";
    }
    for (int a = 0; a < 3; ++a) EXPECT_EQ(per_axis[a], 5u) << "an arm and the four sides of its box, axis " << a;
}

TEST(EditorGizmo, ARingDragTurnsAboutItsAxisAndSnapsTheTurn) {
    const spade::render::Camera cam = camera();
    const float l = ed::gizmo_size(cam, kCentre);
    // Around +Y, in a basis with u x v = +Y.
    const glm::vec3 u(0.0f, 0.0f, 1.0f);
    const glm::vec3 v(1.0f, 0.0f, 0.0f);
    const auto on_ring = [&](float phi) { return kCentre + l * (u * std::cos(phi) + v * std::sin(phi)); };
    const Ray press = ray_at(cam, on_ring(0.6f));
    const std::optional<ed::GizmoDrag> drag =
        ed::GizmoDrag::begin(GizmoHandle{Kind::ring, 1}, start_pose(), press.origin, press.direction);
    ASSERT_TRUE(drag.has_value());
    const Ray now = ray_at(cam, on_ring(1.1f));
    const ed::GizmoPose turned = drag->update(now.origin, now.direction, ed::Snap{});
    EXPECT_TRUE(same_rotation(turned.rotation, glm::angleAxis(0.5f, glm::vec3(0.0f, 1.0f, 0.0f)) * start_pose().rotation));
    EXPECT_EQ(turned.position, kCentre);

    ed::Snap snap;
    snap.on = true;
    snap.rotate_deg = 15.0f;
    const ed::GizmoPose snapped = drag->update(now.origin, now.direction, snap);  // 28.6 deg -> 30
    EXPECT_TRUE(same_rotation(snapped.rotation,
                              glm::angleAxis(glm::radians(30.0f), glm::vec3(0.0f, 1.0f, 0.0f)) * start_pose().rotation));
}

// The lines the view draws: inside it, and the hot handle marked.
TEST(EditorGizmo, ItsLinesAreInTheViewAndMarkTheHotHandle) {
    for (const GizmoTool tool : {GizmoTool::move, GizmoTool::rotate}) {
        const GizmoHandle hot = tool == GizmoTool::move ? GizmoHandle{Kind::axis, 2} : GizmoHandle{Kind::ring, 2};
        const std::vector<ed::GizmoLine> lines = ed::gizmo_lines(tool, camera(), kW, kH, kCentre, hot);
        ASSERT_FALSE(lines.empty());
        bool marked = false;
        for (const ed::GizmoLine& g : lines) {
            for (const glm::vec2 p : {g.a, g.b}) {
                EXPECT_TRUE(p.x >= 0.0f && p.x <= static_cast<float>(kW) && p.y >= 0.0f && p.y <= static_cast<float>(kH));
            }
            if (g.hot) {
                EXPECT_EQ(g.axis, 2);
                marked = true;
            }
        }
        EXPECT_TRUE(marked);
    }
}

// The shared header (editing/gizmo.hpp, KAT's too) and the sandbox's adapter agree: one camera gives one pixel, one
// size, one hit and the same lines whichever door they are asked through.
TEST(EditorGizmo, TheSharedHeaderAndTheSandboxAdapterAgree) {
    const spade::render::Camera cam = camera();
    const spade::editing::GizmoCamera shared = ed::gizmo_camera(cam);
    const std::optional<glm::vec2> a = ed::project(cam, kCentre, kW, kH);
    const std::optional<glm::vec2> b = spade::editing::project(shared, kCentre, kW, kH);
    ASSERT_TRUE(a.has_value());
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(*a, *b);
    EXPECT_EQ(ed::gizmo_size(cam, kCentre), spade::editing::gizmo_size(shared, kCentre));
    const std::vector<ed::GizmoLine> via_sandbox = ed::gizmo_lines(GizmoTool::move, cam, kW, kH, kCentre, GizmoHandle{});
    const std::vector<spade::editing::GizmoLine> via_shared =
        spade::editing::gizmo_lines(GizmoTool::move, shared, kW, kH, kCentre, GizmoHandle{});
    ASSERT_FALSE(via_shared.empty());
    ASSERT_EQ(via_sandbox.size(), via_shared.size());
    for (std::size_t i = 0; i < via_shared.size(); ++i) {
        EXPECT_EQ(via_sandbox[i].a, via_shared[i].a);
        EXPECT_EQ(via_sandbox[i].b, via_shared[i].b);
        EXPECT_EQ(via_sandbox[i].axis, via_shared[i].axis);
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// ONE PIXEL CONVENTION (TD's WP1 ruling, the lead 2026-12-01): pick_at's. A pixel (x, y) is CONTINUOUS framebuffer pixels, the origin the top-left
// CORNER, y down, so (0.5, 0.5) is the first pixel's centre and (width / 2, height / 2) is the frame's centre. The gizmo's project() and the
// editor's ray_from_screen() use it too, so a drawn handle, a mouse ray and a pick all agree to the pixel.
// ---------------------------------------------------------------------------------------------------------------------
namespace {

// A thin square in the plane z = `z` about (cx, cy), half-size `half` m, one submesh on material 0: a target the size of a fifth of a pixel.
[[nodiscard]] spade::render::RenderScene thin_target(float cx, float cy, float z, float half) {
    spade::render::RenderScene scene;
    scene.materials.resize(2);
    spade::render::MeshData m;
    m.positions = {{-half, -half, 0.0f}, {half, -half, 0.0f}, {half, half, 0.0f}, {-half, half, 0.0f}};
    m.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    m.indices = {0, 1, 2, 0, 2, 3};
    m.submesh_first_index = {0};
    m.submesh_index_count = {6};
    m.submesh_material = {0};
    scene.meshes.push_back(m);
    spade::render::DrawItem d;
    d.mesh_index = 0;
    d.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(cx, cy, z));
    d.object_label = spade::render::intern_label(scene, "target");
    scene.statics.push_back(d);
    return scene;
}

[[nodiscard]] spade::render::RayScene ray_scene_of(const spade::render::RenderScene& scene) {
    spade::Result<spade::render::RayScene> rs = spade::render::RayScene::build(scene);
    EXPECT_TRUE(rs.has_value()) << (rs ? "" : rs.error().context);
    return rs ? std::move(*rs) : spade::render::RayScene{};
}

}  // namespace

// The frame's centre is (width / 2, height / 2), the first pixel's centre is (0.5, 0.5): the gizmo's projection, the editor's ray and pick_at say the same.
TEST(EditorGizmo, ThePixelIsPickAts) {
    const spade::render::Camera cam;  // at the origin, looking down -z, 60 degrees
    const std::optional<glm::vec2> centre = ed::project(cam, glm::vec3(0.0f, 0.0f, -5.0f), kW, kH);
    ASSERT_TRUE(centre.has_value());
    EXPECT_NEAR(centre->x, 0.5f * static_cast<float>(kW), 1e-3f) << "straight ahead is the frame's centre, w / 2";
    EXPECT_NEAR(centre->y, 0.5f * static_cast<float>(kH), 1e-3f);

    const spade::sandbox::Ray mid = spade::sandbox::ray_from_screen(cam, 0.5f * kW, 0.5f * kH, kW, kH);
    EXPECT_NEAR(mid.direction.x, 0.0f, 1e-6f) << "the ray through (w / 2, h / 2) is the optical axis";
    EXPECT_NEAR(mid.direction.y, 0.0f, 1e-6f);
    EXPECT_NEAR(mid.direction.z, -1.0f, 1e-6f);

    // (0.5, 0.5) is the top-left pixel's centre: NDC (2 * 0.5 / w - 1, 1 - 2 * 0.5 / h), scaled by tan(fov / 2) and the aspect.
    const float tan_half = std::tan(cam.fov_y_radians * 0.5f);
    const float aspect = static_cast<float>(kW) / static_cast<float>(kH);
    const glm::vec3 want = glm::normalize(glm::vec3((2.0f * 0.5f / kW - 1.0f) * aspect * tan_half, (1.0f - 2.0f * 0.5f / kH) * tan_half, -1.0f));
    const spade::sandbox::Ray first = spade::sandbox::ray_from_screen(cam, 0.5f, 0.5f, kW, kH);
    EXPECT_NEAR(first.direction.x, want.x, 1e-6f);
    EXPECT_NEAR(first.direction.y, want.y, 1e-6f);
    EXPECT_NEAR(first.direction.z, want.z, 1e-6f);
    const std::optional<glm::vec2> back = ed::project(cam, 7.0f * first.direction, kW, kH);
    ASSERT_TRUE(back.has_value());
    EXPECT_NEAR(back->x, 0.5f, 1e-3f) << "and the projection of a point on that ray is (0.5, 0.5)";
    EXPECT_NEAR(back->y, 0.5f, 1e-3f);
}

// pick_at(project(p)) hits p: a target a fifth of a pixel across, centred on p, is hit through the pixel the gizmo draws p at, from the editor's own camera and from
// a plain one, and the pixel a whole pixel away misses it (so the test is not satisfied by a fat target).
TEST(EditorGizmo, APointPickedAtItsProjectedPixelIsHit) {
    struct Case {
        spade::render::Camera cam;
        glm::vec3 p;
    };
    spade::render::Camera plain;
    plain.position = glm::vec3(0.0f, 0.0f, 3.0f);
    const std::vector<Case> cases = {{plain, glm::vec3(0.7f, -0.4f, -2.0f)}, {camera(), kCentre}};
    for (const Case& c : cases) {
        const std::optional<glm::vec2> px = ed::project(c.cam, c.p, kW, kH);
        ASSERT_TRUE(px.has_value());
        const float pixel_m = 2.0f * std::tan(c.cam.fov_y_radians * 0.5f) * glm::length(c.p - c.cam.position) / static_cast<float>(kH);
        const spade::render::RayScene rs = ray_scene_of(thin_target(c.p.x, c.p.y, c.p.z, 0.2f * pixel_m));
        const spade::Result<spade::render::RayHit> hit =
            spade::render::pick_at(rs, c.cam, kW, kH, static_cast<double>(px->x), static_cast<double>(px->y), 0xFFFFFFFFu);
        ASSERT_TRUE(hit.has_value()) << hit.error().context;
        EXPECT_EQ(hit->kind, spade::render::RayHitKind::triangle) << "the pixel the gizmo draws p at picks p";
        const spade::Result<spade::render::RayHit> beside =
            spade::render::pick_at(rs, c.cam, kW, kH, static_cast<double>(px->x) + 1.0, static_cast<double>(px->y), 0xFFFFFFFFu);
        ASSERT_TRUE(beside.has_value()) << beside.error().context;
        EXPECT_EQ(beside->kind, spade::render::RayHitKind::none) << "a whole pixel away misses";
    }
}

// The editor's mouse ray and pick_at are the same ray: over a spread of pixels the point pick_at hits lies on ray_from_screen's line (1e-4 m at 3 m).
TEST(EditorGizmo, TheMouseRayAndPickAtAreTheSameRay) {
    spade::render::Camera cam;
    cam.position = glm::vec3(0.5f, 0.2f, 0.0f);
    cam.orientation = glm::angleAxis(0.3f, glm::vec3(0.0f, 1.0f, 0.0f));
    // A wall the whole view sees, 100 m by 100 m, 3 m in front of the camera along its own axis (the plane z = -3 + position, seen obliquely).
    const spade::render::RayScene rs = ray_scene_of(thin_target(0.5f, 0.2f, -3.0f, 50.0f));
    for (const glm::vec2 px : {glm::vec2(0.5f, 0.5f), glm::vec2(400.0f, 300.0f), glm::vec2(123.25f, 456.75f), glm::vec2(799.5f, 599.5f)}) {
        const spade::Result<spade::render::RayHit> hit =
            spade::render::pick_at(rs, cam, kW, kH, static_cast<double>(px.x), static_cast<double>(px.y), 0xFFFFFFFFu);
        ASSERT_TRUE(hit.has_value()) << hit.error().context;
        ASSERT_EQ(hit->kind, spade::render::RayHitKind::triangle) << px.x << ", " << px.y;
        const spade::sandbox::Ray r = spade::sandbox::ray_from_screen(cam, px.x, px.y, kW, kH);
        const glm::vec3 to_hit = glm::vec3(hit->point) - r.origin;
        const glm::vec3 off_line = to_hit - glm::dot(to_hit, r.direction) * r.direction;
        EXPECT_LT(glm::length(off_line), 1e-4f) << "pixel " << px.x << ", " << px.y;
    }
}
