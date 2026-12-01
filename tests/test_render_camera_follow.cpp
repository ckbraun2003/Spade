// test_render_camera_follow.cpp -- the bound camera and the smoothed chase (render/camera_follow.hpp; BLD-405, journey J5; Test/Docs' bars BC1-BC5 and CH1-CH9, kat-bars/bars-1-3-draft.md
// section 3b). Each test names its bar ids on its first line. THIS FILE uses libm on purpose (atan2, sin, cos), as an independent check of a header that may not.
//
// FRAMES. World y up. The body is the DESIGN frame: +X forward, +Y up, +Z right. The camera looks along its local -z, +x right, +y up (pick_at's convention).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/camera_follow.hpp"
#include "render/camera_frame.hpp"
#include "render/pick.hpp"
#include "render/ray_scene.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/target.hpp"
#include "sim/design_frame.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "vehicles/quadrotor.hpp"
#include "world/builder.hpp"
#include "world/medium.hpp"

namespace rd = spade::render;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 1.0 / 60.0;
constexpr uint32_t kW = 64, kH = 48;

// ---- the test's own maths (not the header's) ----
[[nodiscard]] glm::dvec3 rot(const glm::dquat& q, const glm::dvec3& v) {  // v + 2 w (u x v) + 2 u x (u x v), q taken as unit
    const glm::dquat n = glm::normalize(q);
    const glm::dvec3 u(n.x, n.y, n.z);
    const glm::dvec3 t = 2.0 * glm::cross(u, v);
    return v + n.w * t + glm::cross(u, t);
}
[[nodiscard]] glm::dquat about(const glm::dvec3& axis, double angle) { return glm::angleAxis(angle, glm::normalize(axis)); }
[[nodiscard]] glm::dvec3 horizontal(glm::dvec3 v) { return glm::dvec3(v.x, 0.0, v.z); }

[[nodiscard]] rd::Camera lens() {
    rd::Camera c;
    c.fov_y_radians = static_cast<float>(kPi / 2.0);
    c.near_plane = 0.1f;
    c.far_plane = 500.0f;
    return c;
}

[[nodiscard]] rd::FollowBody body_at(const glm::dvec3& p, const glm::dvec3& v = glm::dvec3(0.0), const glm::dquat& q = glm::dquat(1.0, 0.0, 0.0, 0.0)) {
    rd::FollowBody b;
    b.position = p;
    b.orientation = q;
    b.velocity = v;
    return b;
}

[[nodiscard]] rd::ChaseParams params() {
    rd::ChaseParams p;
    p.distance_m = 4.0;
    p.height_m = 1.5;
    p.position_tau_s = 0.25;
    p.heading_tau_s = 0.5;
    p.min_speed_mps = 0.5;
    return p;
}

[[nodiscard]] rd::ChaseState step_ok(const rd::ChaseState& prev, const rd::FollowBody& b, double dt, const rd::ChaseParams& p) {
    const spade::Result<rd::ChaseState> r = rd::chase_step(prev, b, dt, p);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return r ? *r : rd::ChaseState{};
}

[[nodiscard]] bool same_bits(const rd::ChaseState& a, const rd::ChaseState& b) { return a.valid == b.valid && a.position == b.position && a.heading == b.heading && a.focus == b.focus; }
[[nodiscard]] bool same_cam(const rd::Camera& a, const rd::Camera& b) {
    return a.position == b.position && a.orientation == b.orientation && a.fov_y_radians == b.fov_y_radians && a.near_plane == b.near_plane && a.far_plane == b.far_plane;
}
[[nodiscard]] glm::dvec3 fwd(const rd::Camera& c) { return rot(glm::dquat(c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z), glm::dvec3(0.0, 0.0, -1.0)); }
[[nodiscard]] glm::dvec3 right_of(const rd::Camera& c) { return rot(glm::dquat(c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z), glm::dvec3(1.0, 0.0, 0.0)); }
[[nodiscard]] glm::dvec3 pos_of(const rd::Camera& c) { return glm::dvec3(c.position); }
[[nodiscard]] double signed_angle_y(const glm::dvec3& from, const glm::dvec3& to) {  // about +y, positive = counter-clockwise seen from above (x toward -z)
    return std::atan2(-(from.x * to.z - from.z * to.x), from.x * to.x + from.z * to.z);
}

// ---- a scene to look at: one box 10 m ahead of the origin on +x, a floor of boxes ----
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
void add_plate(rd::RenderScene& scene, const glm::vec3& centre, float yaw_rad, float h, const std::string& label) {
    const uint32_t mesh = static_cast<uint32_t>(scene.meshes.size());
    scene.meshes.push_back(rect_mesh(h, h));
    rd::DrawItem d;
    d.mesh_index = mesh;
    d.local_to_world = glm::translate(glm::mat4(1.0f), centre) * glm::mat4_cast(glm::angleAxis(yaw_rad, glm::vec3(0.0f, 1.0f, 0.0f)));
    d.object_label = rd::intern_label(scene, label);
    scene.statics.push_back(d);
}
[[nodiscard]] rd::RenderScene plate_scene() {
    rd::RenderScene s;
    s.materials.resize(2);
    add_plate(s, glm::vec3(10.0f, 1.5f, 0.0f), -1.5707964f, 1.0f, "box");  // faces -x (toward a camera behind it), normal (sin(-90), 0, cos(-90)) = (-1, 0, 0)
    return s;
}

// ---- BC1 / CH helpers: the 600-step trajectory of CH1 (a circle of 20 m with a speed change and a climb) ----
[[nodiscard]] rd::FollowBody trajectory(int k) {
    const double t = k * kDt, R = 20.0, v0 = 8.0, a = 0.4;
    const double theta = (v0 * t + 0.5 * a * t * t) / R;
    const double thetad = (v0 + a * t) / R;
    rd::FollowBody b;
    b.position = glm::dvec3(R * std::cos(theta), 2.0 + 0.3 * t, R * std::sin(theta));
    b.velocity = glm::dvec3(-R * std::sin(theta) * thetad, 0.3, R * std::cos(theta) * thetad);
    b.orientation = about(glm::dvec3(0.0, 1.0, 0.0), -theta - kPi / 2.0);
    return b;
}

[[nodiscard]] uint64_t fnv_cameras(const std::vector<rd::Camera>& cams) {
    uint64_t h = 1469598103934665603ull;
    const auto eat = [&h](float f) {
        uint32_t u;
        std::memcpy(&u, &f, 4);
        for (int i = 0; i < 4; ++i) {
            h ^= (u >> (8 * i)) & 0xFFu;
            h *= 1099511628211ull;
        }
    };
    for (const rd::Camera& c : cams) {
        eat(c.position.x), eat(c.position.y), eat(c.position.z);
        eat(c.orientation.w), eat(c.orientation.x), eat(c.orientation.y), eat(c.orientation.z);
        eat(c.fov_y_radians), eat(c.near_plane), eat(c.far_plane);
    }
    return h;
}

}  // namespace

// ---------------------------------------------------------------- the bound camera

// BC1 (pose maths, the pinned case). Body at the origin, identity attitude; offset (-4, 1.5, 0) and a yaw of -90 degrees about +y: the camera sits 4 m behind and 1.5 m above the body and
// looks along the body's +x, so the box 10 m ahead (at y 1.5) is hit at the image centre at t = 14. An identity offset is the body's pose; a body yawed 90 degrees carries the offset round; the
// fov, near and far are the lens's.
TEST(RenderCameraFollow, BC1TheCameraIsTheOffsetInTheBodyFrameAndTheBoxAheadIsInTheCentre) {
    rd::FollowOffset off;
    off.position = glm::dvec3(-4.0, 1.5, 0.0);
    off.orientation = about(glm::dvec3(0.0, 1.0, 0.0), -kPi / 2.0);
    rd::Camera l = lens();
    l.fov_y_radians = 1.2f;
    l.near_plane = 0.25f;
    l.far_plane = 321.0f;
    const spade::Result<rd::Camera> cam = rd::bound_camera(body_at(glm::dvec3(0.0)), off, l);
    ASSERT_TRUE(cam.has_value()) << (cam ? "" : cam.error().context);
    EXPECT_NEAR(cam->position.x, -4.0f, 1e-6f);
    EXPECT_NEAR(cam->position.y, 1.5f, 1e-6f);
    EXPECT_NEAR(cam->position.z, 0.0f, 1e-6f);
    const glm::dvec3 f = fwd(*cam);
    EXPECT_NEAR(f.x, 1.0, 1e-6);
    EXPECT_NEAR(f.y, 0.0, 1e-6);
    EXPECT_NEAR(f.z, 0.0, 1e-6);
    EXPECT_EQ(cam->fov_y_radians, 1.2f);
    EXPECT_EQ(cam->near_plane, 0.25f);
    EXPECT_EQ(cam->far_plane, 321.0f);

    const rd::RenderScene scene = plate_scene();
    const spade::Result<rd::RayScene> rs = rd::RayScene::build(scene);
    ASSERT_TRUE(rs.has_value());
    const spade::Result<rd::RayHit> hit = rd::pick_at(*rs, *cam, kW, kH, 32.0, 24.0, 0xFFFFFFFFu);
    ASSERT_TRUE(hit.has_value()) << (hit ? "" : hit.error().context);
    ASSERT_EQ(hit->kind, rd::RayHitKind::triangle) << "the box ahead is picked at the image centre";
    EXPECT_NEAR(hit->t, 14.0, 1e-4);
    EXPECT_EQ(scene.labels[hit->label], "box");

    // identity offset: the camera is the body's pose
    const rd::FollowBody turned = body_at(glm::dvec3(3.0, -2.0, 7.0), glm::dvec3(0.0), about(glm::dvec3(0.3, 1.0, -0.2), 0.8));
    const spade::Result<rd::Camera> same = rd::bound_camera(turned, rd::FollowOffset{}, lens());
    ASSERT_TRUE(same.has_value());
    EXPECT_NEAR(same->position.x, 3.0f, 1e-6f);
    EXPECT_NEAR(same->position.z, 7.0f, 1e-6f);
    const glm::dquat q = glm::normalize(turned.orientation);
    EXPECT_NEAR(std::abs(static_cast<double>(same->orientation.w) * q.w + static_cast<double>(same->orientation.x) * q.x + static_cast<double>(same->orientation.y) * q.y +
                         static_cast<double>(same->orientation.z) * q.z),
                1.0, 1e-6);

    // a body yawed 90 degrees about +y (its +x now points to world -z) carries the offset round: (-4, 1.5, 0) -> (0, 1.5, +4) from the body
    const rd::FollowBody yawed = body_at(glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0), about(glm::dvec3(0.0, 1.0, 0.0), kPi / 2.0));
    const spade::Result<rd::Camera> c2 = rd::bound_camera(yawed, off, lens());
    ASSERT_TRUE(c2.has_value());
    EXPECT_NEAR(c2->position.x, 1.0f, 1e-6f);
    EXPECT_NEAR(c2->position.y, 1.5f, 1e-6f);
    EXPECT_NEAR(c2->position.z, 4.0f, 1e-6f);
    const glm::dvec3 f2 = fwd(*c2);
    EXPECT_NEAR(f2.z, -1.0, 1e-6) << "still looking along the body's +x, which is now world -z";
}

// BC2 (it tracks for 10 s). 600 steps of a turning, climbing, rolling body: at every step the camera's pose seen from the body's frame is the offset, built from THAT step's body (no lag),
// through a body roll of 180 degrees.
TEST(RenderCameraFollow, BC2TheCameraStaysAtTheOffsetInTheBodyFrameForTenSeconds) {
    rd::FollowOffset off;
    off.position = glm::dvec3(-4.0, 1.5, 0.5);
    off.orientation = about(glm::dvec3(0.0, 1.0, 0.0), -kPi / 2.0) * about(glm::dvec3(1.0, 0.0, 0.0), 0.1);
    double worst_p = 0.0, worst_q = 0.0;
    for (int k = 0; k < 600; ++k) {
        rd::FollowBody b = trajectory(k);
        b.orientation = b.orientation * about(glm::dvec3(1.0, 0.0, 0.0), kPi * k / 599.0) * about(glm::dvec3(0.0, 0.0, 1.0), 0.2 * std::sin(k * 0.05));  // rolls through 180 degrees
        const spade::Result<rd::Camera> c = rd::bound_camera(b, off, lens());
        ASSERT_TRUE(c.has_value()) << k;
        const glm::dquat inv = glm::inverse(glm::normalize(b.orientation));
        const glm::dvec3 in_body = rot(inv, pos_of(*c) - b.position);
        worst_p = std::max(worst_p, glm::length(in_body - off.position));
        const glm::dquat cq = glm::normalize(glm::dquat(c->orientation.w, c->orientation.x, c->orientation.y, c->orientation.z));
        const glm::dquat rel = inv * cq;
        const glm::dquat want = glm::normalize(off.orientation);
        worst_q = std::max(worst_q, 1.0 - std::abs(rel.w * want.w + rel.x * want.x + rel.y * want.y + rel.z * want.z));
    }
    EXPECT_LT(worst_p, 1e-5) << "position in the body frame";
    EXPECT_LT(worst_q, 1e-6) << "orientation in the body frame (1 - |dot|)";
}

// BC3 (refusals by name, nothing in part). A non-finite body position, orientation or velocity, a non-finite offset, a zero quaternion and a bad lens are each refused naming
// "bound_camera <field>"; a near-unit quaternion (1.00005) is NORMALISED, not refused, and gives the camera of the exact unit one (the header: any finite non-zero quaternion is normalised).
TEST(RenderCameraFollow, BC3BadInputsAreRefusedByNameAndANearUnitQuaternionIsNormalised) {
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double kInf = std::numeric_limits<double>::infinity();
    const auto refused = [](const rd::FollowBody& b, const rd::FollowOffset& o, const rd::Camera& l, const std::string& field) {
        const spade::Result<rd::Camera> r = rd::bound_camera(b, o, l);
        ASSERT_FALSE(r.has_value()) << "accepted: " << field;
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument) << field;
        EXPECT_NE(r.error().context.find("bound_camera " + field), std::string::npos) << field << ": " << r.error().context;
    };
    const rd::FollowBody ok = body_at(glm::dvec3(1.0, 2.0, 3.0));
    rd::FollowBody b = ok;
    b.position.y = kNaN;
    refused(b, {}, lens(), "body.position");
    b = ok;
    b.orientation = glm::dquat(1.0, kInf, 0.0, 0.0);
    refused(b, {}, lens(), "body.orientation");
    b = ok;
    b.orientation = glm::dquat(0.0, 0.0, 0.0, 0.0);
    refused(b, {}, lens(), "body.orientation");
    b = ok;
    b.velocity.x = kInf;
    refused(b, {}, lens(), "body.velocity");
    rd::FollowOffset o;
    o.position.z = kNaN;
    refused(ok, o, lens(), "offset.position");
    o = rd::FollowOffset{};
    o.orientation = glm::dquat(kNaN, 0.0, 0.0, 0.0);
    refused(ok, o, lens(), "offset.orientation");
    o.orientation = glm::dquat(0.0, 0.0, 0.0, 0.0);
    refused(ok, o, lens(), "offset.orientation");
    rd::Camera l = lens();
    l.fov_y_radians = 0.0f;
    refused(ok, {}, l, "lens");
    l = lens();
    l.fov_y_radians = static_cast<float>(kPi);
    refused(ok, {}, l, "lens");
    l = lens();
    l.near_plane = 0.0f;
    refused(ok, {}, l, "lens");
    l = lens();
    l.far_plane = l.near_plane;
    refused(ok, {}, l, "lens");

    rd::FollowBody exact = body_at(glm::dvec3(1.0, 2.0, 3.0), glm::dvec3(0.0), about(glm::dvec3(0.2, 1.0, 0.1), 0.9));
    rd::FollowBody drift = exact;
    drift.orientation = exact.orientation * 1.00005;
    const spade::Result<rd::Camera> a = rd::bound_camera(exact, {}, lens());
    const spade::Result<rd::Camera> c = rd::bound_camera(drift, {}, lens());
    ASSERT_TRUE(a.has_value() && c.has_value());
    EXPECT_NEAR(a->position.x, c->position.x, 1e-6f);
    EXPECT_NEAR(a->orientation.w, c->orientation.w, 1e-6f);
    EXPECT_NEAR(a->orientation.x, c->orientation.x, 1e-6f);
    EXPECT_NEAR(a->orientation.y, c->orientation.y, 1e-6f);
    EXPECT_NEAR(a->orientation.z, c->orientation.z, 1e-6f);
}

// BC4 (pure, deterministic). The same inputs give the same bits twice. (The no-libm scan is BitPortability's, which reads this header's .cpp.)
TEST(RenderCameraFollow, BC4TheSameInputsGiveTheSameBits) {
    rd::FollowOffset off;
    off.position = glm::dvec3(-4.0, 1.5, 0.0);
    off.orientation = about(glm::dvec3(0.0, 1.0, 0.0), -kPi / 2.0);
    const rd::FollowBody b = trajectory(321);
    const spade::Result<rd::Camera> one = rd::bound_camera(b, off, lens());
    const spade::Result<rd::Camera> two = rd::bound_camera(b, off, lens());
    ASSERT_TRUE(one.has_value() && two.has_value());
    EXPECT_TRUE(same_cam(*one, *two));
}

// BC5 (the same view as the picture and the pick). The camera is accepted by pick_at, and the CPU camera frame of the scene from it has the box at the image centre, with pick_at's label
// for the centre pixel equal to the instance-id channel's.
TEST(RenderCameraFollow, BC5TheBoundCameraIsTheViewThePickAndThePictureShare) {
    rd::FollowOffset off;
    off.position = glm::dvec3(-4.0, 1.5, 0.0);
    off.orientation = about(glm::dvec3(0.0, 1.0, 0.0), -kPi / 2.0);
    const spade::Result<rd::Camera> cam = rd::bound_camera(body_at(glm::dvec3(0.0)), off, lens());
    ASSERT_TRUE(cam.has_value());
    const rd::RenderScene scene = plate_scene();
    const spade::Result<rd::RayScene> rs = rd::RayScene::build(scene);
    ASSERT_TRUE(rs.has_value());
    const spade::Result<rd::RayHit> hit = rd::pick_at(*rs, *cam, kW, kH, 32.0, 24.0, 0xFFFFFFFFu);
    ASSERT_TRUE(hit.has_value());
    ASSERT_EQ(hit->kind, rd::RayHitKind::triangle);

    rd::CameraFrameDesc d;
    d.lens.kind = rd::kLensPinhole;
    d.lens.width = kW;
    d.lens.height = kH;
    d.lens.fx = d.lens.fy = 24.0;
    d.lens.cx = 32.0;
    d.lens.cy = 24.0;
    d.position = pos_of(*cam);
    const glm::dquat q(cam->orientation.w, cam->orientation.x, cam->orientation.y, cam->orientation.z);
    d.camera_to_world = glm::dmat3(rot(q, glm::dvec3(1.0, 0.0, 0.0)), -rot(q, glm::dvec3(0.0, 1.0, 0.0)), rot(q, glm::dvec3(0.0, 0.0, -1.0)));  // right, down, forward
    d.channels = rd::kChannelInstanceId;
    for (std::size_t i = 0; i < scene.labels.size(); ++i) d.label_ids.push_back(static_cast<uint16_t>(i + 1u));
    const spade::Result<rd::CameraFrame> frame = rd::render_camera_frame(scene, *rs, d);
    ASSERT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
    EXPECT_EQ(frame->instance_id[24u * kW + 32u], d.label_ids[hit->label]) << "the picture and the pick name the same thing at the centre";
    EXPECT_EQ(frame->instance_id[24u * kW + 32u], 1u);
}

// ---------------------------------------------------------------- the chase

// CH1 (pure, replayable). The 600-step circle run twice gives identical states and cameras; a run resumed from a COPY of the state at step 300 continues bit-equal; two states with equal fields
// give equal outputs.
TEST(RenderCameraFollow, CH1TheChaseIsAPureFunctionOfItsState) {
    const rd::ChaseParams p = params();
    const auto run = [&](std::vector<rd::ChaseState>& states, std::vector<rd::Camera>& cams, int from, rd::ChaseState start) {
        rd::ChaseState s = start;
        for (int k = from; k < 600; ++k) {
            s = step_ok(s, trajectory(k), kDt, p);
            states.push_back(s);
            cams.push_back(rd::chase_camera(s, lens()));
        }
    };
    std::vector<rd::ChaseState> s1, s2, s3;
    std::vector<rd::Camera> c1, c2, c3;
    run(s1, c1, 0, rd::ChaseState{});
    run(s2, c2, 0, rd::ChaseState{});
    ASSERT_EQ(s1.size(), 600u);
    for (std::size_t i = 0; i < 600; ++i) {
        EXPECT_TRUE(same_bits(s1[i], s2[i])) << i;
        EXPECT_TRUE(same_cam(c1[i], c2[i])) << i;
    }
    const rd::ChaseState saved = s1[299];  // a copy, not shared
    run(s3, c3, 300, saved);
    for (std::size_t i = 0; i < s3.size(); ++i) {
        EXPECT_TRUE(same_bits(s3[i], s1[300 + i])) << "resumed at " << 300 + i;
        EXPECT_TRUE(same_cam(c3[i], c1[300 + i])) << "resumed at " << 300 + i;
    }
}

// CH2 (the ease is exactly alpha = dt / (tau + dt), no overshoot). One step against the closed form at 1e-12 relative; a static body: the gap to the target after n steps is
// (tau / (tau + dt))^n of the first gap (1e-9 relative), strictly decreasing, never changing sign; below 1e-6 of the first gap after 20 tau; tau 0 snaps; an invalid prev snaps whatever tau.
TEST(RenderCameraFollow, CH2ThePositionEasesByExactlyAlphaWithoutOvershoot) {
    rd::ChaseParams p = params();
    const rd::FollowBody start = body_at(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(5.0, 0.0, 0.0));
    const rd::ChaseState s0 = step_ok(rd::ChaseState{}, start, kDt, p);
    const glm::dvec3 target0 = start.position - glm::dvec3(1.0, 0.0, 0.0) * p.distance_m + glm::dvec3(0.0, p.height_m, 0.0);
    EXPECT_NEAR(s0.position.x, target0.x, 1e-12) << "the first step snaps";
    EXPECT_NEAR(s0.position.y, target0.y, 1e-12);
    EXPECT_NEAR(s0.heading.x, 1.0, 1e-12);

    // one step in double: the body jumps 1 m in z (velocity unchanged, heading holds)
    rd::FollowBody moved = start;
    moved.position.z = 1.0;
    const rd::ChaseState s1 = step_ok(s0, moved, kDt, p);
    const double alpha = kDt / (p.position_tau_s + kDt);
    const glm::dvec3 target1 = moved.position - glm::dvec3(1.0, 0.0, 0.0) * p.distance_m + glm::dvec3(0.0, p.height_m, 0.0);
    const glm::dvec3 want = s0.position + alpha * (target1 - s0.position);
    EXPECT_NEAR(s1.position.z, want.z, 1e-12 * std::abs(want.z));
    EXPECT_NEAR(s1.position.x, want.x, 1e-12 * std::max(1.0, std::abs(want.x)));
    EXPECT_NEAR(s1.position.y, want.y, 1e-12 * std::max(1.0, std::abs(want.y)));

    // a static body: the z gap shrinks by tau / (tau + dt) a step, strictly, without changing sign
    rd::ChaseState s = s1;
    double gap = target1.z - s.position.z, prev_gap = gap;
    const double first = gap;
    const double ratio = p.position_tau_s / (p.position_tau_s + kDt);
    const int n_tau20 = static_cast<int>(20.0 * p.position_tau_s / kDt);
    for (int n = 1; n <= n_tau20; ++n) {
        s = step_ok(s, moved, kDt, p);
        gap = target1.z - s.position.z;
        EXPECT_GT(gap, 0.0) << "no overshoot at " << n;
        EXPECT_LT(gap, prev_gap) << "strictly decreasing at " << n;
        if (n == 10) {
            EXPECT_NEAR(gap, first * std::pow(ratio, 10), 1e-9 * first);
        }
        prev_gap = gap;
    }
    EXPECT_LT(gap, 1e-6 * first) << "after 20 tau";

    p.position_tau_s = 0.0;
    p.heading_tau_s = 0.0;
    const rd::ChaseState snapped = step_ok(s0, moved, kDt, p);
    EXPECT_NEAR(snapped.position.z, target1.z, 1e-12) << "tau 0 snaps";
    p = params();
    p.position_tau_s = 5.0;
    rd::ChaseState invalid;
    invalid.valid = false;
    invalid.position = glm::dvec3(99.0);
    const rd::ChaseState first_step = step_ok(invalid, moved, kDt, p);
    EXPECT_NEAR(first_step.position.z, target1.z, 1e-12) << "an invalid prev snaps whatever tau";
    EXPECT_TRUE(first_step.valid);
}

// CH3 (it faces the direction of travel). The body holds still (the velocity is the input) while its velocity points along +x, then +z, then (1, 0, 1) / sqrt 2: after settling, the camera is
// BEHIND the body on the line of travel at `distance` (dot = -distance at 1e-6) and `height` above it, looks AT the body (the centre ray passes within 1e-6 of it), and its horizontal forward is
// the heading. A body flying sideways (its attitude turned away from the velocity) is followed by its VELOCITY.
TEST(RenderCameraFollow, CH3TheCameraSitsBehindTheDirectionOfTravelAndLooksAtTheBody) {
    const rd::ChaseParams p = params();
    const glm::dvec3 body_pos(5.0, 3.0, -2.0);
    rd::ChaseState s;
    for (const glm::dvec3& dir : {glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), glm::normalize(glm::dvec3(1.0, 0.0, 1.0))}) {
        rd::FollowBody b = body_at(body_pos, dir * 6.0, about(glm::dvec3(0.0, 1.0, 0.0), 2.0));  // the attitude points elsewhere: the velocity decides
        for (int k = 0; k < 900; ++k) s = step_ok(s, b, kDt, p);
        const rd::Camera cam = rd::chase_camera(s, lens());
        const glm::dvec3 rel = pos_of(cam) - body_pos;
        EXPECT_NEAR(glm::dot(rel, dir), -p.distance_m, 1e-6) << dir.x << ", " << dir.z;
        EXPECT_NEAR(rel.y, p.height_m, 1e-6);
        EXPECT_NEAR(glm::length(horizontal(rel) - (-dir * p.distance_m)), 0.0, 1e-6) << "on the line of travel";
        const glm::dvec3 f = fwd(cam);
        const glm::dvec3 to_body = glm::normalize(body_pos - pos_of(cam));
        EXPECT_NEAR(glm::length(f - to_body), 0.0, 1e-6) << "looks at the body";
        EXPECT_NEAR(glm::length(glm::normalize(horizontal(f)) - dir), 0.0, 1e-6) << "its horizontal forward is the heading";
    }
}

// CH4 (the steady lag is exactly v * tau). A straight line at constant speed: after many tau the camera a step returns is behind THAT step's own target by v * position_tau_s along the line
// (1e-9 relative).
TEST(RenderCameraFollow, CH4TheSteadyLagIsExactlySpeedTimesTau) {
    const rd::ChaseParams p = params();
    const double v = 10.0;
    rd::ChaseState s;
    rd::FollowBody b;
    for (int k = 0; k < 900; ++k) {
        b = body_at(glm::dvec3(v * kDt * k, 2.0, 0.0), glm::dvec3(v, 0.0, 0.0));
        s = step_ok(s, b, kDt, p);
    }
    const glm::dvec3 target = b.position - glm::dvec3(1.0, 0.0, 0.0) * p.distance_m + glm::dvec3(0.0, p.height_m, 0.0);
    const double lag = target.x - s.position.x;
    EXPECT_NEAR(lag, v * p.position_tau_s, 1e-9 * v * p.position_tau_s);
}

// CH5 (a held heading, a start at rest). Below min_speed the heading is the previous state's, bit for bit; the speed pinned at 0.99x and 1.01x of min_speed: 0.99x holds, 1.01x turns. With no velocity
// at the first step the heading is the body's forward axis (design +X) on the horizontal plane (a body yawed 90 degrees about +y points at world -z); a body pitched straight up has no horizontal
// forward and the heading is the world +x axis (the header), finite and deterministic.
TEST(RenderCameraFollow, CH5BelowTheMinimumSpeedTheHeadingHoldsAndAtRestItIsTheBodysForward) {
    const rd::ChaseParams p = params();
    rd::ChaseState s = step_ok(rd::ChaseState{}, body_at(glm::dvec3(0.0), glm::dvec3(6.0, 0.0, 0.0)), kDt, p);  // heading +x
    const rd::ChaseState held = step_ok(s, body_at(glm::dvec3(0.0), glm::dvec3(0.0, 0.0, 0.99 * p.min_speed_mps)), kDt, p);
    EXPECT_EQ(held.heading, s.heading) << "0.99 x min_speed holds, bit for bit";
    const rd::ChaseState turned = step_ok(s, body_at(glm::dvec3(0.0), glm::dvec3(0.0, 0.0, 1.01 * p.min_speed_mps)), kDt, p);
    EXPECT_NE(turned.heading, s.heading) << "1.01 x min_speed turns";
    EXPECT_GT(turned.heading.z, 0.0);
    const rd::ChaseState vertical_speed = step_ok(s, body_at(glm::dvec3(0.0), glm::dvec3(0.0, 9.0, 0.0)), kDt, p);
    EXPECT_EQ(vertical_speed.heading, s.heading) << "the vertical speed does not count: the horizontal speed is zero";

    const rd::ChaseState rest = step_ok(rd::ChaseState{}, body_at(glm::dvec3(0.0, 1.0, 0.0), glm::dvec3(0.0), about(glm::dvec3(0.0, 1.0, 0.0), kPi / 2.0)), kDt, p);
    EXPECT_NEAR(rest.heading.x, 0.0, 1e-12);
    EXPECT_NEAR(rest.heading.z, -1.0, 1e-12);
    EXPECT_NEAR(rest.position.z, 0.0 + p.distance_m, 1e-12) << "the camera starts behind the body";

    const rd::FollowBody up = body_at(glm::dvec3(0.0), glm::dvec3(0.0), about(glm::dvec3(0.0, 0.0, 1.0), kPi / 2.0));  // the body's +x is now the world +y
    const rd::ChaseState a = step_ok(rd::ChaseState{}, up, kDt, p);
    const rd::ChaseState b = step_ok(rd::ChaseState{}, up, kDt, p);
    EXPECT_TRUE(std::isfinite(a.heading.x) && std::isfinite(a.heading.z) && std::isfinite(a.position.x));
    EXPECT_NEAR(a.heading.x, 1.0, 1e-12) << "the vertical-forward fallback is the world +x axis";
    EXPECT_NEAR(a.heading.z, 0.0, 1e-12);
    EXPECT_TRUE(same_bits(a, b));
}

// CH6 (a turn is eased, the short way, never a spin). Each step the heading turns by at most alpha x the angle still to go (+1e-9); a target through -x (170 degrees to -170) goes the short way
// (20 degrees, not 340); an exact 180-degree reversal gives a unit, finite heading every step, deterministic, turning through the RIGHT of the old heading (+z for a heading of +x), by alpha x pi
// on the first step.
TEST(RenderCameraFollow, CH6ATurnIsEasedTheShortWayAndAReversalGoesRight) {
    rd::ChaseParams p = params();
    const double alpha = kDt / (p.heading_tau_s + kDt);
    const auto heading_dir = [](double deg) { return glm::dvec3(std::cos(deg * kPi / 180.0), 0.0, -std::sin(deg * kPi / 180.0)); };  // deg about +y, counter-clockwise from above
    {
        rd::ChaseState s = step_ok(rd::ChaseState{}, body_at(glm::dvec3(0.0), heading_dir(170.0) * 6.0), kDt, p);
        const glm::dvec3 target = heading_dir(-170.0);
        double turned_total = 0.0;
        for (int k = 0; k < 60; ++k) {
            const glm::dvec3 before = s.heading;
            const double to_go = signed_angle_y(before, target);
            s = step_ok(s, body_at(glm::dvec3(0.0), target * 6.0), kDt, p);
            const double turned = signed_angle_y(before, s.heading);
            EXPECT_LE(std::abs(turned), alpha * std::abs(to_go) + 1e-9) << "step " << k;
            EXPECT_GE(turned * to_go, -1e-12) << "never against the short way";
            EXPECT_NEAR(glm::length(s.heading), 1.0, 1e-9);
            EXPECT_NEAR(s.heading.y, 0.0, 1e-12);
            turned_total += turned;
        }
        EXPECT_GT(turned_total, 0.0);
        EXPECT_LT(turned_total, 20.0 * kPi / 180.0 + 1e-9) << "the short way: at most the 20 degrees, never a spin";
    }
    {
        rd::ChaseState s = step_ok(rd::ChaseState{}, body_at(glm::dvec3(0.0), glm::dvec3(6.0, 0.0, 0.0)), kDt, p);
        const glm::dvec3 away = glm::dvec3(-6.0, 0.0, 0.0);
        const rd::ChaseState first = step_ok(s, body_at(glm::dvec3(0.0), away), kDt, p);
        EXPECT_NEAR(std::abs(signed_angle_y(s.heading, first.heading)), alpha * kPi, 1e-9);
        EXPECT_GT(first.heading.z, 0.0) << "through the right of +x, which is +z";
        rd::ChaseState again = step_ok(s, body_at(glm::dvec3(0.0), away), kDt, p);
        EXPECT_TRUE(same_bits(first, again)) << "deterministic";
        for (int k = 0; k < 400; ++k) {
            s = step_ok(s, body_at(glm::dvec3(0.0), away), kDt, p);
            ASSERT_TRUE(std::isfinite(s.heading.x) && std::isfinite(s.heading.z)) << k;
            ASSERT_NEAR(glm::length(s.heading), 1.0, 1e-9) << k;
            ASSERT_GE(s.heading.z, -1e-9) << "stays on the right-hand side all the way round " << k;
        }
        EXPECT_NEAR(s.heading.x, -1.0, 1e-6) << "arrives";
    }
}

// CH7 (roll-free, finite). Whatever the body's roll and pitch, the chase camera's right vector is horizontal; a camera directly above the body, and one directly below it, are finite with a
// horizontal right vector (the heading's own right).
TEST(RenderCameraFollow, CH7TheChaseCameraIsRollFreeAndFiniteDirectlyAboveTheBody) {
    const rd::ChaseParams p = params();
    rd::ChaseState s;
    for (int k = 0; k < 120; ++k) {
        rd::FollowBody b = trajectory(k);
        b.orientation = about(glm::dvec3(1.0, 0.3, -0.4), 0.05 * k);  // rolls and pitches wildly; the chase ignores the attitude after the first step
        s = step_ok(s, b, kDt, p);
        const rd::Camera cam = rd::chase_camera(s, lens());
        EXPECT_NEAR(right_of(cam).y, 0.0, 1e-6) << k;  // the camera's orientation is a float: the right vector is horizontal to about 1e-7
        EXPECT_NEAR(glm::length(right_of(cam)), 1.0, 1e-6);
    }
    for (const double y : {5.0, -5.0}) {
        rd::ChaseState above;
        above.valid = true;
        above.position = glm::dvec3(0.0, y, 0.0);
        above.heading = glm::dvec3(1.0, 0.0, 0.0);
        above.focus = glm::dvec3(0.0, 0.0, 0.0);
        const rd::Camera cam = rd::chase_camera(above, lens());
        EXPECT_TRUE(std::isfinite(cam.orientation.w) && std::isfinite(cam.orientation.x) && std::isfinite(cam.orientation.y) && std::isfinite(cam.orientation.z));
        EXPECT_NEAR(right_of(cam).y, 0.0, 1e-6);
        EXPECT_NEAR(right_of(cam).z, 1.0, 1e-6) << "the heading's own right (+x heading: +z)";
        EXPECT_NEAR(fwd(cam).y, y > 0.0 ? -1.0 : 1.0, 1e-6);
    }
}

// CH8 (refusals by name, nothing in part). Each of these is invalid_argument naming "chase_step <field>:".
TEST(RenderCameraFollow, CH8BadInputsAreRefusedByName) {
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    const rd::ChaseState prev = step_ok(rd::ChaseState{}, body_at(glm::dvec3(0.0), glm::dvec3(5.0, 0.0, 0.0)), kDt, params());
    const rd::ChaseState copy = prev;
    const auto refused = [&](const rd::FollowBody& b, double dt, const rd::ChaseParams& p, const std::string& field) {
        const spade::Result<rd::ChaseState> r = rd::chase_step(prev, b, dt, p);
        ASSERT_FALSE(r.has_value()) << "accepted: " << field;
        EXPECT_EQ(r.error().code, spade::Code::invalid_argument) << field;
        EXPECT_NE(r.error().context.find("chase_step " + field), std::string::npos) << field << ": " << r.error().context;
    };
    const rd::FollowBody ok = body_at(glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(5.0, 0.0, 0.0));
    refused(ok, 0.0, params(), "dt");
    refused(ok, -kDt, params(), "dt");
    refused(ok, kNaN, params(), "dt");
    refused(ok, std::numeric_limits<double>::infinity(), params(), "dt");
    rd::FollowBody b = ok;
    b.position.x = kNaN;
    refused(b, kDt, params(), "body.position");
    b = ok;
    b.velocity.z = kNaN;
    refused(b, kDt, params(), "body.velocity");
    b = ok;
    b.orientation = glm::dquat(0.0, 0.0, 0.0, 0.0);
    refused(b, kDt, params(), "body.orientation");
    rd::ChaseParams p = params();
    p.distance_m = 0.0;
    refused(ok, kDt, p, "params.distance_m");
    p = params();
    p.distance_m = kNaN;
    refused(ok, kDt, p, "params.distance_m");
    p = params();
    p.height_m = kNaN;
    refused(ok, kDt, p, "params.height_m");
    p = params();
    p.position_tau_s = -0.1;
    refused(ok, kDt, p, "params.position_tau_s");
    p = params();
    p.heading_tau_s = kNaN;
    refused(ok, kDt, p, "params.heading_tau_s");
    p = params();
    p.min_speed_mps = -1.0;
    refused(ok, kDt, p, "params.min_speed_mps");
    p = params();
    p.body_forward = glm::dvec3(0.0);
    refused(ok, kDt, p, "params.body_forward");
    EXPECT_TRUE(same_bits(prev, copy)) << "prev is the unchanged value";
}

// CH9 (the same inputs give the same frames). The CPU render of one fixed scene from chase_camera at steps 100, 300 and 599 of the CH1 trajectory, twice in one process, is byte-equal; the 600
// cameras are hashed (FNV-1a over their float bits) and the hash is a literal below, and three of the cameras are written out as plain numbers so the hash is not the only pin. THE LITERALS ARE
// RECORDED AT THE GREEN (Test/Docs reviews the values).
namespace {
constexpr uint64_t kTrajectoryHash = 9785215342297595860ull;  // recorded at the GREEN (2026-12-01, MSVC release); Test/Docs reviews it; a moved value needs the lead's word
}  // namespace

TEST(RenderCameraFollow, CH9TheSameInputsGiveTheSameFrames) {
    const rd::ChaseParams p = params();
    std::vector<rd::Camera> cams;
    rd::ChaseState s;
    for (int k = 0; k < 600; ++k) {
        s = step_ok(s, trajectory(k), kDt, p);
        cams.push_back(rd::chase_camera(s, lens()));
    }
    ASSERT_EQ(cams.size(), 600u);

    rd::RenderScene scene;
    scene.materials.resize(2);
    scene.lighting.sky_zenith = glm::vec3(0.2f, 0.3f, 0.6f);
    scene.lighting.sky_horizon = glm::vec3(0.7f, 0.8f, 0.9f);
    for (int i = 0; i < 12; ++i) add_plate(scene, glm::vec3(20.0f * std::cos(i * 0.52f), 2.0f + 0.2f * i, 20.0f * std::sin(i * 0.52f)), static_cast<float>(-i * 0.52f), 2.0f, "plate " + std::to_string(i));
    for (const int step : {100, 300, 599}) {
        std::vector<uint8_t> one(static_cast<size_t>(kW) * kH * 4u, 0u), two(one.size(), 0u);
        rd::RenderOptions o;
        o.overlays = false;
        rd::RenderTarget t1{.pixels = std::span<uint8_t>(one), .width = kW, .height = kH, .stride = kW * 4u};
        rd::RenderTarget t2{.pixels = std::span<uint8_t>(two), .width = kW, .height = kH, .stride = kW * 4u};
        ASSERT_TRUE(rd::render(scene, cams[static_cast<size_t>(step)], o, t1).has_value());
        ASSERT_TRUE(rd::render(scene, cams[static_cast<size_t>(step)], o, t2).has_value());
        EXPECT_TRUE(one == two) << "step " << step << ": byte-equal frames";
        EXPECT_TRUE(std::any_of(one.begin(), one.end(), [&](uint8_t b) { return b != one[0]; })) << "step " << step << ": the frame is not blank";
    }
    // Three cameras as plain numbers (recorded at the GREEN, 12-01; float values, so 1e-5), so the hash is not the only pin.
    const auto near_cam = [&](int step, float px, float py, float pz, float qw, float qx, float qy, float qz) {
        const rd::Camera& c = cams[static_cast<size_t>(step)];
        EXPECT_NEAR(c.position.x, px, 1e-5f) << "step " << step;
        EXPECT_NEAR(c.position.y, py, 1e-5f) << "step " << step;
        EXPECT_NEAR(c.position.z, pz, 1e-5f) << "step " << step;
        EXPECT_NEAR(c.orientation.w, qw, 1e-6f) << "step " << step;
        EXPECT_NEAR(c.orientation.x, qx, 1e-6f) << "step " << step;
        EXPECT_NEAR(c.orientation.y, qy, 1e-6f) << "step " << step;
        EXPECT_NEAR(c.orientation.z, qz, 1e-6f) << "step " << step;
    };
    near_cam(0, 20.0f, 3.5f, -4.0f, 0.0f, 0.0f, 0.983953536f, 0.178424805f);
    near_cam(299, -6.54982948f, 4.92000008f, 18.1320534f, 0.827629507f, -0.091307357f, 0.550458312f, 0.0607287362f);
    near_cam(599, -1.33851361f, 6.42000008f, -18.9661522f, 0.717046559f, -0.0740578622f, -0.689412594f, -0.0712037757f);
    EXPECT_EQ(fnv_cameras(cams), kTrajectoryHash) << "FNV-1a over the 600 cameras' float bits";
}

// ---------------------------------------------------------------- the host feed, the defaults, the first step (Test/Docs' follow-up)

namespace {

[[nodiscard]] spade::vehicles::QuadrotorParams quad_params() {  // bench_sim.cpp's 1 kg airframe, as tests/test_design_frame.cpp builds it
    spade::vehicles::QuadrotorParams p;
    p.name = "camera_follow_quad";
    p.mass = 1.0f;
    p.inertia_diag = glm::vec3(0.018f, 0.032f, 0.024f);
    p.arm_length = 0.19f;
    p.rotor_height = 0.02f;
    p.proxy_radius = 0.2f;
    for (spade::vehicles::RotorParams& rotor : p.rotors) {
        rotor.tau = 0.02f;
        rotor.radius = 0.13f;
        rotor.thrust_coeff = 1.2e-5f;
        rotor.torque_coeff = 1.9e-7f;
    }
    p.drag.mode = spade::physics::drag_mode::quadratic;
    p.drag.area = 0.05f;
    p.drag.coeffs = glm::vec3(1.6f, 0.0f, 0.0f);
    p.imu.rate_divider = 1;
    return p;
}

[[nodiscard]] spade::Simulation one_world() {
    const spade::WorldDesc world = spade::WorldBuilder().name("follow").environment(spade::Environment{}).capacities(spade::Capacities{2, 16, 4, 1}).build().value();
    spade::WorldInstanceDesc inst;
    inst.world = world;
    inst.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
    return spade::Simulation::create(spade::WorldSetDesc{{inst}}, 2'000'000, 2).value();
}

}  // namespace

// BC6 (the host feed: a real simulated vehicle, through Simulation::vehicle_state). The model's design frame is NOT its principal frame (design_to_principal tilted about 33 degrees,
// the centre of mass 0.2 m off the design origin). The BodyState the host builds from vehicle_state(ref) gives a camera at the DESIGN origin + design attitude * offset; two negative
// controls, a camera from the raw principal attitude and one from the centre of mass's position, each differ by far more than the float noise.
TEST(RenderCameraFollow, BC6ARealVehicleIsFollowedByItsDesignOriginAndDesignAttitude) {
    auto sim = one_world();
    spade::vehicles::ModelType model = spade::vehicles::make_quadrotor(quad_params()).value();
    model.design_to_principal = glm::normalize(glm::quat(0.96f, 0.10f, 0.20f, -0.15f));
    model.com_offset = glm::vec3(0.2f, -0.1f, 0.05f);
    const auto id = sim.register_model(model);
    ASSERT_TRUE(id.has_value()) << id.error().context;
    spade::VehicleSpawn start;
    start.pos = glm::vec3(1.0f, 10.0f, -2.0f);
    start.orient = glm::normalize(glm::quat(0.9f, 0.05f, -0.3f, 0.2f));
    start.vel = glm::vec3(0.5f, -0.25f, 1.0f);
    const auto vehicle = sim.spawn(0, *id, start);
    ASSERT_TRUE(vehicle.has_value()) << vehicle.error().context;
    ASSERT_TRUE(sim.flush_structural().has_value());
    if (!sim.resident_current()) {
        ASSERT_TRUE(sim.sync_resident().has_value());
    }
    const auto design = sim.vehicle_state(*vehicle);
    ASSERT_TRUE(design.has_value()) << design.error().context;
    const auto raw = sim.body(vehicle->body);
    ASSERT_TRUE(raw.has_value());

    const auto from_state = [](const glm::vec3& pos, const glm::quat& orient, const glm::vec3& vel) {
        rd::FollowBody b;
        b.position = glm::dvec3(pos);
        b.orientation = glm::dquat(orient.w, orient.x, orient.y, orient.z);
        b.velocity = glm::dvec3(vel);
        return b;
    };
    rd::FollowOffset off;
    off.position = glm::dvec3(-4.0, 1.5, 0.0);
    off.orientation = about(glm::dvec3(0.0, 1.0, 0.0), -kPi / 2.0);

    const spade::Result<rd::Camera> cam = rd::bound_camera(from_state(design->pos, design->orient, design->vel), off, lens());
    ASSERT_TRUE(cam.has_value()) << (cam ? "" : cam.error().context);
    const glm::dquat q_design = glm::normalize(glm::dquat(start.orient.w, start.orient.x, start.orient.y, start.orient.z));
    const glm::dvec3 want = glm::dvec3(start.pos) + rot(q_design, off.position);
    EXPECT_NEAR(cam->position.x, want.x, 2e-5);
    EXPECT_NEAR(cam->position.y, want.y, 2e-5);
    EXPECT_NEAR(cam->position.z, want.z, 2e-5);
    const glm::dvec3 f = fwd(*cam);
    const glm::dvec3 want_f = rot(q_design, glm::dvec3(1.0, 0.0, 0.0));  // the camera looks along the design +X
    EXPECT_NEAR(glm::length(f - want_f), 0.0, 2e-5);

    const spade::Result<rd::Camera> raw_attitude = rd::bound_camera(from_state(design->pos, (*raw)->orient, design->vel), off, lens());
    ASSERT_TRUE(raw_attitude.has_value());
    EXPECT_GT(glm::length(pos_of(*raw_attitude) - pos_of(*cam)), 0.5) << "the principal attitude is not the design attitude";
    const spade::Result<rd::Camera> com_position = rd::bound_camera(from_state((*raw)->pos, design->orient, design->vel), off, lens());
    ASSERT_TRUE(com_position.has_value());
    EXPECT_GT(glm::length(pos_of(*com_position) - pos_of(*cam)), 0.1) << "the centre of mass is not the design origin";
}

// The defaults a host that takes them depends on (Test/Docs gap a). min_speed 0.5 is Rendering's proposal, pending the lead's word; a change is a bar change on purpose.
TEST(RenderCameraFollow, TheShippedChaseDefaultsAreTheseNumbers) {
    const rd::ChaseParams d;
    EXPECT_EQ(d.distance_m, 4.0);
    EXPECT_EQ(d.height_m, 1.5);
    EXPECT_EQ(d.position_tau_s, 0.25);
    EXPECT_EQ(d.heading_tau_s, 0.5);
    EXPECT_EQ(d.min_speed_mps, 0.5);
    EXPECT_EQ(d.body_forward, glm::dvec3(1.0, 0.0, 0.0));
    const rd::ChaseState s;
    EXPECT_FALSE(s.valid);
}

// CH5 (first step, Test/Docs gap b). The first step at a speed above the threshold uses the VELOCITY, not the nose: a body yawed to point at world -z (design +X) with a velocity along +z
// starts with heading +z and the camera behind it, at -z of the body.
TEST(RenderCameraFollow, CH5TheFirstStepAtSpeedFollowsTheVelocityNotTheNose) {
    const rd::ChaseParams p = params();
    const rd::FollowBody b = body_at(glm::dvec3(0.0, 1.0, 0.0), glm::dvec3(0.0, 0.0, 6.0), about(glm::dvec3(0.0, 1.0, 0.0), kPi / 2.0));  // the nose points at -z
    const rd::ChaseState s = step_ok(rd::ChaseState{}, b, kDt, p);
    EXPECT_NEAR(s.heading.x, 0.0, 1e-12);
    EXPECT_NEAR(s.heading.z, 1.0, 1e-12);
    EXPECT_NEAR(s.position.z, -p.distance_m, 1e-12) << "behind the direction of travel, not behind the nose";
}
