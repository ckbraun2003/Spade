// test_view_decor.cpp -- the world-mode decor: project_to_view, the XYZ compass and the selection box (BLD-403, BLD-308; Test/Docs' bars WP1-WP4, WC1-WC8, WB1-WB5 in kat-bars/bars-1-3-draft.md section 3c; the plan is
// docs/design/rendering/plans/2026-12-01-world-mode-decor.md). Each test names its bar ids first. The expected numbers are worked by hand or by independent double maths here (libm is allowed in this file as the independent check),
// from the camera convention: the camera maps camera-local to world by `orientation`; +x right, +y up, -z forward; pixels are CONTINUOUS with the origin at the view's top-left CORNER (pick_at's: (0.5, 0.5) is the first pixel's centre), +y down.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "render/pick.hpp"
#include "render/ray_scene.hpp"
#include "render/scene.hpp"
#include "render/view_decor.hpp"

namespace rd = spade::render;

namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] rd::Camera camera_with(const glm::vec3& p, const glm::quat& q, float fov_deg, float near_m = 0.1f) {
    rd::Camera c;
    c.position = p;
    c.orientation = q;
    c.fov_y_radians = static_cast<float>(fov_deg * kPi / 180.0);
    c.near_plane = near_m;
    c.far_plane = 10000.0f;
    return c;
}

const glm::quat kIdentity{1.0f, 0.0f, 0.0f, 0.0f};

struct Lcg {
    uint32_t s;
    [[nodiscard]] double next() {
        s = s * 1664525u + 1013904223u;
        return static_cast<double>(s >> 8) / 16777216.0;
    }
    [[nodiscard]] glm::quat rotation() {
        const glm::vec3 axis = glm::normalize(glm::vec3(static_cast<float>(next() - 0.5), static_cast<float>(next() - 0.5), static_cast<float>(next() - 0.5)) + glm::vec3(1e-3f));
        return glm::angleAxis(static_cast<float>(next() * 2.0 * kPi), axis);
    }
};

// The ray pick_at documents, in double: through the continuous pixel (x, y) of a w x h view, as (origin, direction in world, planar-depth scale len).
struct DocRay {
    glm::dvec3 origin, dir;
};
[[nodiscard]] DocRay doc_ray(const rd::Camera& c, uint32_t w, uint32_t h, double x, double y) {
    const double f = 1.0 / std::tan(static_cast<double>(c.fov_y_radians) * 0.5);
    const double aspect = static_cast<double>(w) / static_cast<double>(h);
    const glm::dvec3 cam_dir((2.0 * x / w - 1.0) * aspect / f, (1.0 - 2.0 * y / h) / f, -1.0);
    const glm::dquat q = glm::normalize(glm::dquat(c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z));
    return DocRay{glm::dvec3(c.position), glm::normalize(q * cam_dir)};
}

[[nodiscard]] std::optional<glm::vec2> project(const rd::Camera& c, const glm::vec3& p, uint32_t w, uint32_t h) {
    const auto r = rd::project_to_view(c, p, w, h);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return r ? *r : std::nullopt;
}

[[nodiscard]] bool near_px(const glm::vec2& a, const glm::vec2& b, float tol) { return std::abs(a.x - b.x) <= tol && std::abs(a.y - b.y) <= tol; }

[[nodiscard]] std::string refusal_of(const spade::Error& e) { return e.context; }

// The camera again, in the test's own double maths with libm's tan (the code under test uses tan32): world to the camera frame (+x right, +y up, -z forward) and the pinhole to a continuous pixel.
struct Cam64 {
    glm::dquat to_camera;
    glm::dvec3 position;
    double f = 1.0, w = 1.0, h = 1.0, near_m = 0.1;
};
[[nodiscard]] Cam64 cam64(const rd::Camera& c, uint32_t w, uint32_t h) {
    Cam64 k;
    k.to_camera = glm::conjugate(glm::normalize(glm::dquat(c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z)));
    k.position = glm::dvec3(c.position);
    k.f = 1.0 / std::tan(static_cast<double>(c.fov_y_radians) * 0.5);
    k.w = w;
    k.h = h;
    k.near_m = c.near_plane;
    return k;
}
[[nodiscard]] glm::dvec3 to_camera_frame(const Cam64& k, const glm::dvec3& world) { return k.to_camera * (world - k.position); }
[[nodiscard]] std::optional<glm::dvec2> pixel64(const Cam64& k, const glm::dvec3& c) {
    const double depth = -c.z;
    if (!(depth > 0.0)) return std::nullopt;
    return glm::dvec2((c.x / depth * k.f / (k.w / k.h) + 1.0) * 0.5 * k.w, (1.0 - c.y / depth * k.f) * 0.5 * k.h);
}
// How far (in pixels) the pixel `p` lies from the screen line of the 3D segment a to b (camera frame): the plane through the camera and the segment has normal n = a x b, a pixel's ray d lies in it when n . d = 0, and a pixel
// step perpendicular to the line changes n^ . d by 2 |n^_xy| / (f h). Infinite for a segment that projects to a point (n^_xy ~ 0).
[[nodiscard]] double pixel_distance_to_line(const Cam64& k, const glm::dvec3& a, const glm::dvec3& b, const glm::dvec2& p) {
    const glm::dvec3 n = glm::cross(a, b);
    const double len = glm::length(n);
    if (!(len > 0.0)) return std::numeric_limits<double>::infinity();
    const glm::dvec3 nh = n / len;
    const double nxy = std::sqrt(nh.x * nh.x + nh.y * nh.y);
    if (nxy < 1e-9) return std::numeric_limits<double>::infinity();
    const double aspect = k.w / k.h;
    const glm::dvec3 d((2.0 * p.x / k.w - 1.0) * aspect / k.f, (1.0 - 2.0 * p.y / k.h) / k.f, -1.0);
    return std::abs(glm::dot(nh, d)) * k.f * k.h / (2.0 * nxy);
}
// The box's 8 corners as the code under test forms them (double maths, rounded once to float: corner i has bit 0 = x sign, 1 = y, 2 = z), then in the camera frame in double.
[[nodiscard]] std::array<glm::dvec3, 8> box_corners_in_camera(const Cam64& k, const rd::ViewBox& b) {
    std::array<glm::dvec3, 8> out{};
    const glm::dquat q = glm::normalize(glm::dquat(b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z));
    for (int i = 0; i < 8; ++i) {
        const glm::dvec3 local(((i & 1) != 0 ? 1.0 : -1.0) * b.half.x, ((i & 2) != 0 ? 1.0 : -1.0) * b.half.y, ((i & 4) != 0 ? 1.0 : -1.0) * b.half.z);
        const glm::dvec3 w = glm::dvec3(b.centre) + q * local;
        out[static_cast<size_t>(i)] = to_camera_frame(k, glm::dvec3(glm::vec3(w)));
    }
    return out;
}

}  // namespace

// WP1 (the same pixel as pick_at, to 1e-3 px). Twenty seeded pixels, three view sizes, fov 35 to 100 degrees, turned cameras: the points at 2 x near, 10 and 100 m along the documented ray project back to the pixel; five
// pixels also through pick_at's own ground hit at about 30 m. The pinned literals: the centre ray is (W/2, H/2), the first pixel's centre ray (0.5, 0.5), the view's corner direction (0, 0).
TEST(ViewDecor, WP1ProjectToViewIsTheExactInverseOfPickAtsRay) {
    Lcg rng{20261201u};
    const std::array<std::pair<uint32_t, uint32_t>, 3> sizes = {{{1280, 720}, {641, 333}, {97, 401}}};
    for (int i = 0; i < 20; ++i) {
        const auto [w, h] = sizes[static_cast<size_t>(i) % 3u];
        const float fov = static_cast<float>(35.0 + rng.next() * 65.0);
        const rd::Camera cam = camera_with(glm::vec3(static_cast<float>(rng.next() * 20.0 - 10.0), static_cast<float>(rng.next() * 20.0), static_cast<float>(rng.next() * 20.0 - 10.0)), rng.rotation(), fov);
        const double x = 0.5 + rng.next() * (w - 1.0), y = 0.5 + rng.next() * (h - 1.0);
        const DocRay ray = doc_ray(cam, w, h, x, y);
        // the point is a FLOAT: its rounding (about 1e-6 m a long way from the origin) is the input's own error, and it is seen as 1 / t of an angle, so the near point gets a wider band: 1e-3 px at 10 m, 3e-3 at 100 m (the ray's own
        // double error grows with t), 1e-3 * 5 / t (0.025 at 0.2 m) near the camera
        const auto tol_at = [](double t) { return 1e-3f * (t > 50.0 ? 3.0f : (t < 5.0 ? static_cast<float>(5.0 / t) : 1.0f)); };
        for (const double t : {2.0 * cam.near_plane, 10.0, 100.0}) {
            const glm::dvec3 p = ray.origin + ray.dir * t;
            const auto got = project(cam, glm::vec3(p), w, h);
            ASSERT_TRUE(got.has_value()) << "pixel " << i << " t " << t;
            // the widened band is a measured INPUT error: the SAME float point, projected in the test's own double maths, agrees with project_to_view to 1e-3 px at every t
            const Cam64 k = cam64(cam, w, h);
            const auto same_point = pixel64(k, to_camera_frame(k, glm::dvec3(glm::vec3(p))));
            ASSERT_TRUE(same_point.has_value());
            EXPECT_LE(std::abs(static_cast<double>(got->x) - same_point->x), 1e-3) << "pixel " << i << " t " << t;
            EXPECT_LE(std::abs(static_cast<double>(got->y) - same_point->y), 1e-3) << "pixel " << i << " t " << t;
            EXPECT_TRUE(near_px(*got, glm::vec2(static_cast<float>(x), static_cast<float>(y)), tol_at(t))) << "pixel (" << x << ", " << y << ") t " << t << " came back (" << got->x << ", " << got->y << ")";
        }
    }
    // through pick_at's own ground hit
    rd::RenderScene scene;
    scene.materials.resize(1);
    rd::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    const auto rays = rd::RayScene::build(scene);
    ASSERT_TRUE(rays.has_value());
    const rd::Camera down = camera_with(glm::vec3(0.0f, 30.0f, 0.0f), glm::angleAxis(0.2f, glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(-1.2f, glm::vec3(1.0f, 0.0f, 0.0f)), 60.0f);
    for (int i = 0; i < 5; ++i) {
        const double x = 0.5 + rng.next() * 639.0, y = 0.5 + rng.next() * 359.0;
        const auto hit = rd::pick_at(*rays, down, 640, 360, x, y, 0xFFFFFFFFu);
        ASSERT_TRUE(hit.has_value());
        ASSERT_EQ(hit->kind, rd::RayHitKind::ground);
        const auto got = project(down, glm::vec3(hit->point), 640, 360);
        ASSERT_TRUE(got.has_value());
        EXPECT_TRUE(near_px(*got, glm::vec2(static_cast<float>(x), static_cast<float>(y)), 1e-3f * 3.0f)) << "ground hit " << i;
    }
    // the pinned literals
    const rd::Camera ident = camera_with(glm::vec3(0.0f), kIdentity, 90.0f);
    const auto centre = project(ident, glm::vec3(0.0f, 0.0f, -7.0f), 100, 100);
    ASSERT_TRUE(centre.has_value());
    EXPECT_TRUE(near_px(*centre, glm::vec2(50.0f, 50.0f), 1e-4f)) << "the centre ray is (W/2, H/2)";
    const auto corner = project(ident, glm::vec3(-1.0f, 1.0f, -1.0f), 100, 100);  // the view's top-left corner direction at fov 90
    ASSERT_TRUE(corner.has_value());
    EXPECT_TRUE(near_px(*corner, glm::vec2(0.0f, 0.0f), 1e-3f)) << "the corner direction is (0, 0)";
    // the first pixel's centre ray: ndc (-0.99, 0.99) at fov 90 square: direction (-0.99, 0.99, -1)
    const auto first = project(ident, glm::vec3(-0.99f, 0.99f, -1.0f), 100, 100);
    ASSERT_TRUE(first.has_value());
    EXPECT_TRUE(near_px(*first, glm::vec2(0.5f, 0.5f), 1e-3f)) << "the first pixel's centre is (0.5, 0.5)";
}

// WP1b (the lead's ruling: pick_at's pixel convention is the only one in Spade). The round trip the other way: a point p on the ground, project_to_view to a pixel, pick_at at that pixel: the hit is p (to 1 mm over 50 m of
// view), 40 seeded points over two cameras and two view sizes. A -0.5 px slip in either would put the hit about 3 mm to 4 cm off the point at these distances, so the 1e-3 m band tells the conventions apart.
TEST(ViewDecor, WP1bPickAtAtTheProjectedPixelHitsThePoint) {
    rd::RenderScene scene;
    scene.materials.resize(1);
    rd::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    const auto rays = rd::RayScene::build(scene);
    ASSERT_TRUE(rays.has_value());
    Lcg rng{20261202u};
    const std::array<rd::Camera, 2> cams = {camera_with(glm::vec3(0.0f, 30.0f, 0.0f), glm::angleAxis(0.2f, glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(-1.2f, glm::vec3(1.0f, 0.0f, 0.0f)), 60.0f),
                                             camera_with(glm::vec3(3.0f, 8.0f, -2.0f), glm::angleAxis(-0.5f, glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(-0.7f, glm::vec3(1.0f, 0.0f, 0.0f)), 75.0f)};
    const std::array<std::pair<uint32_t, uint32_t>, 2> sizes = {{{640, 360}, {301, 517}}};
    size_t checked = 0;
    for (size_t k = 0; k < cams.size(); ++k) {
        const auto [w, h] = sizes[k];
        for (int i = 0; i < 400 && checked < 20u * (k + 1u); ++i) {
            const glm::vec3 p(static_cast<float>(rng.next() * 60.0 - 30.0), 0.0f, static_cast<float>(rng.next() * 60.0 - 30.0));
            const auto px = project(cams[k], p, w, h);
            if (!px.has_value() || px->x < 0.5f || px->y < 0.5f || px->x > static_cast<float>(w) - 0.5f || px->y > static_cast<float>(h) - 0.5f) continue;
            const auto hit = rd::pick_at(*rays, cams[k], w, h, static_cast<double>(px->x), static_cast<double>(px->y), 0xFFFFFFFFu);
            ASSERT_TRUE(hit.has_value());
            ASSERT_EQ(hit->kind, rd::RayHitKind::ground);
            EXPECT_LT(glm::length(glm::dvec3(hit->point) - glm::dvec3(p)), 1e-3) << "camera " << k << " point (" << p.x << ", " << p.z << ") hit (" << hit->point.x << ", " << hit->point.z << ")";
            ++checked;
        }
    }
    EXPECT_EQ(checked, 40u) << "40 on-screen points found";
}

// WP2 (behind and on the camera plane is none; in front is a pixel). The depth must be above 0 (strictly): a point at depth below 0, exactly 0 and the camera's own position give none; 1e-3 and 1e-6 in front give
// a finite pixel. project_to_view does NOT clip to the near plane (the selection box does).
TEST(ViewDecor, WP2BehindAndOnTheCameraPlaneIsNoneAndInFrontIsAPixel) {
    const rd::Camera cam = camera_with(glm::vec3(1.0f, 2.0f, 3.0f), kIdentity, 90.0f);
    for (const glm::vec3 p : {glm::vec3(1.0f, 2.0f, 4.0f), glm::vec3(1.0f, 2.0f, 3.0f), glm::vec3(4.0f, 9.0f, 3.0f), glm::vec3(0.0f, 0.0f, 100.0f)}) {
        EXPECT_FALSE(project(cam, p, 100, 100).has_value()) << p.x << " " << p.y << " " << p.z;
    }
    for (const float d : {1e-3f, 1e-6f}) {
        const auto r = project(cam, glm::vec3(1.0f, 2.0f, 3.0f - d), 100, 100);
        ASSERT_TRUE(r.has_value()) << d;
        EXPECT_TRUE(std::isfinite(r->x) && std::isfinite(r->y)) << d;
    }
}

// WP3 (never a NaN pixel). A non-finite point, a zero-size view, a non-finite or zero orientation and an invalid lens are REFUSED by name ("project_to_view <field>"), never a non-finite pixel.
TEST(ViewDecor, WP3NeverANanPixelAndRefusalsNameTheField) {
    const rd::Camera ok = camera_with(glm::vec3(0.0f), kIdentity, 90.0f);
    const glm::vec3 ahead(0.0f, 0.0f, -5.0f);
    const auto why = [&](const rd::Camera& c, const glm::vec3& p, uint32_t w, uint32_t h) {
        const auto r = rd::project_to_view(c, p, w, h);
        EXPECT_FALSE(r.has_value());
        return r.has_value() ? std::string() : refusal_of(r.error());
    };
    EXPECT_NE(why(ok, glm::vec3(NAN, 0.0f, -5.0f), 100, 100).find("project_to_view p"), std::string::npos);
    EXPECT_NE(why(ok, glm::vec3(0.0f, INFINITY, -5.0f), 100, 100).find("project_to_view p"), std::string::npos);
    EXPECT_NE(why(ok, ahead, 0, 100).find("project_to_view width"), std::string::npos);
    EXPECT_NE(why(ok, ahead, 100, 0).find("project_to_view height"), std::string::npos);
    rd::Camera bad = ok;
    bad.orientation = glm::quat(0.0f, 0.0f, 0.0f, 0.0f);
    EXPECT_NE(why(bad, ahead, 100, 100).find("project_to_view camera"), std::string::npos);
    bad = ok;
    bad.orientation.x = NAN;
    EXPECT_NE(why(bad, ahead, 100, 100).find("project_to_view camera"), std::string::npos);
    for (const float fov : {0.0f, 3.2f, NAN, -1.0f}) {
        bad = ok;
        bad.fov_y_radians = fov;
        EXPECT_NE(why(bad, ahead, 100, 100).find("project_to_view camera"), std::string::npos) << fov;
    }
}

// WP4 (deterministic). The same inputs give the same bits twice.
TEST(ViewDecor, WP4TheSameInputsGiveTheSameBits) {
    Lcg rng{7u};
    for (int i = 0; i < 20; ++i) {
        const rd::Camera cam = camera_with(glm::vec3(static_cast<float>(rng.next()), 1.0f, 2.0f), rng.rotation(), 70.0f);
        const glm::vec3 p(static_cast<float>(rng.next() * 10.0 - 5.0), static_cast<float>(rng.next() * 10.0 - 5.0), static_cast<float>(rng.next() * -10.0));
        const auto a = project(cam, p, 640, 360), b = project(cam, p, 640, 360);
        ASSERT_EQ(a.has_value(), b.has_value());
        if (a) {
            EXPECT_EQ(std::bit_cast<uint32_t>(a->x), std::bit_cast<uint32_t>(b->x));
            EXPECT_EQ(std::bit_cast<uint32_t>(a->y), std::bit_cast<uint32_t>(b->y));
        }
    }
}

namespace {

constexpr uint32_t kW = 640, kH = 360;

[[nodiscard]] rd::Compass compass_ok(const glm::quat& q, uint32_t w = kW, uint32_t h = kH, const rd::CompassStyle& s = {}, const glm::vec3& pos = glm::vec3(0.0f)) {
    const auto r = rd::compass_lines(camera_with(pos, q, 60.0f), w, h, s);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return r ? *r : rd::Compass{};
}

[[nodiscard]] glm::vec2 arm_of(const rd::Compass& c, int i) { return c.axes[static_cast<size_t>(i)].b - c.axes[static_cast<size_t>(i)].a; }
[[nodiscard]] glm::vec2 anchor_of(uint32_t h, float scale = 1.0f) { return glm::vec2(48.0f * scale, static_cast<float>(h) - 48.0f * scale); }

}  // namespace

// WC1 (identity camera). X right (arm (+L, 0)), Y up the screen (arm (0, -L)), Z a dot (c.z = +1, toward the viewer); L = 32. Each axis starts at the anchor and carries its own axis number.
TEST(ViewDecor, WC1TheIdentityCompassShowsXRightYUpAndZADot) {
    const rd::Compass c = compass_ok(kIdentity);
    for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(c.axes[static_cast<size_t>(i)].axis, i);
        EXPECT_TRUE(near_px(c.axes[static_cast<size_t>(i)].a, anchor_of(kH), 1e-4f)) << i;
    }
    EXPECT_TRUE(near_px(arm_of(c, 0), glm::vec2(32.0f, 0.0f), 1e-4f));
    EXPECT_TRUE(near_px(arm_of(c, 1), glm::vec2(0.0f, -32.0f), 1e-4f));
    EXPECT_TRUE(near_px(arm_of(c, 2), glm::vec2(0.0f, 0.0f), 1e-4f));
}

// WC2 (90 degrees of yaw about +y, the camera looks along -x). X is toward the viewer (a dot), Z points LEFT, Y still up; the opposite yaw gives X a dot and Z RIGHT.
TEST(ViewDecor, WC2AYawOfNinetyDegreesTurnsZAcrossAndXIntoADot) {
    const rd::Compass left = compass_ok(glm::angleAxis(static_cast<float>(kPi / 2.0), glm::vec3(0.0f, 1.0f, 0.0f)));
    EXPECT_TRUE(near_px(arm_of(left, 0), glm::vec2(0.0f, 0.0f), 1e-3f));
    EXPECT_TRUE(near_px(arm_of(left, 1), glm::vec2(0.0f, -32.0f), 1e-3f));
    EXPECT_TRUE(near_px(arm_of(left, 2), glm::vec2(-32.0f, 0.0f), 1e-3f));
    const rd::Compass right = compass_ok(glm::angleAxis(static_cast<float>(-kPi / 2.0), glm::vec3(0.0f, 1.0f, 0.0f)));
    EXPECT_TRUE(near_px(arm_of(right, 0), glm::vec2(0.0f, 0.0f), 1e-3f));
    EXPECT_TRUE(near_px(arm_of(right, 2), glm::vec2(32.0f, 0.0f), 1e-3f));
}

// WC3 (90 degrees of pitch up about +x, the top-down view). X right, Z UP the screen (arm (0, -L)), Y a dot.
TEST(ViewDecor, WC3ATopDownCameraShowsXRightZUpAndYADot) {
    const rd::Compass c = compass_ok(glm::angleAxis(static_cast<float>(kPi / 2.0), glm::vec3(1.0f, 0.0f, 0.0f)));
    EXPECT_TRUE(near_px(arm_of(c, 0), glm::vec2(32.0f, 0.0f), 1e-3f));
    EXPECT_TRUE(near_px(arm_of(c, 1), glm::vec2(0.0f, 0.0f), 1e-3f));
    EXPECT_TRUE(near_px(arm_of(c, 2), glm::vec2(0.0f, -32.0f), 1e-3f));
}

// WC4 (rotation only). The same orientation at five positions is bit-identical, including a position of 1e6 and one inside a box; a non-finite POSITION is ignored (the compass never reads it).
TEST(ViewDecor, WC4TheCompassNeverReadsThePosition) {
    const glm::quat q = glm::angleAxis(0.7f, glm::normalize(glm::vec3(1.0f, 2.0f, 3.0f)));
    const rd::Compass base = compass_ok(q);
    for (const glm::vec3 p : {glm::vec3(0.0f), glm::vec3(1e6f, -3.0f, 7.0f), glm::vec3(0.25f, 0.5f, 0.1f), glm::vec3(-120.0f, 40.0f, 9.0f), glm::vec3(NAN, INFINITY, 0.0f)}) {
        const rd::Compass c = compass_ok(q, kW, kH, {}, p);
        for (size_t i = 0; i < 3u; ++i) {
            EXPECT_EQ(std::bit_cast<uint32_t>(c.axes[i].b.x), std::bit_cast<uint32_t>(base.axes[i].b.x));
            EXPECT_EQ(std::bit_cast<uint32_t>(c.axes[i].b.y), std::bit_cast<uint32_t>(base.axes[i].b.y));
            EXPECT_EQ(std::bit_cast<uint32_t>(c.label_at[i].x), std::bit_cast<uint32_t>(base.label_at[i].x));
        }
    }
}

// WC5 (invariants for any rotation). 200 seeded orientations: the three arms are the first two rows of the rotation, so the sum of squared lengths is 2 L^2, the sum of x^2 is L^2 and of y^2 is L^2, the sum of
// x * y is 0 (1e-4 relative); each arm is at most L long; a half turn about +y negates the X and Z arms.
TEST(ViewDecor, WC5TheArmsAreTheFirstTwoRowsOfTheRotationForAnyOrientation) {
    Lcg rng{424242u};
    constexpr double L = 32.0;
    for (int i = 0; i < 200; ++i) {
        const rd::Compass c = compass_ok(rng.rotation());
        double sq = 0.0, sx = 0.0, sy = 0.0, sxy = 0.0;
        for (int a = 0; a < 3; ++a) {
            const glm::vec2 arm = arm_of(c, a);
            sq += static_cast<double>(arm.x) * arm.x + static_cast<double>(arm.y) * arm.y;
            sx += static_cast<double>(arm.x) * arm.x;
            sy += static_cast<double>(arm.y) * arm.y;
            sxy += static_cast<double>(arm.x) * arm.y;
            EXPECT_LE(std::hypot(arm.x, arm.y), L * (1.0 + 1e-5));
        }
        EXPECT_NEAR(sq, 2.0 * L * L, 2.0 * L * L * 1e-4) << i;
        EXPECT_NEAR(sx, L * L, L * L * 1e-4) << i;
        EXPECT_NEAR(sy, L * L, L * L * 1e-4) << i;
        EXPECT_NEAR(sxy, 0.0, L * L * 1e-4) << i;
    }
    const glm::quat base = glm::angleAxis(0.4f, glm::normalize(glm::vec3(1.0f, 0.3f, 0.1f)));
    const rd::Compass a = compass_ok(base), b = compass_ok(glm::angleAxis(static_cast<float>(kPi), glm::vec3(0.0f, 1.0f, 0.0f)) * base);
    EXPECT_TRUE(near_px(arm_of(b, 0), -arm_of(a, 0), 1e-3f)) << "X negates under a half turn about +y";
    EXPECT_TRUE(near_px(arm_of(b, 2), -arm_of(a, 2), 1e-3f)) << "and so does Z";
}

// WC6 (anchor and ui_scale). The anchor is margin_px * ui_scale in from the left and from the bottom whatever the width; a taller view moves its y by exactly the added height; ui_scale 2 doubles every offset from the corner.
TEST(ViewDecor, WC6TheAnchorIsFromTheLeftAndBottomAndUiScaleDoublesEveryOffset) {
    const rd::Compass a = compass_ok(kIdentity, 640, 360), wide = compass_ok(kIdentity, 1920, 360), tall = compass_ok(kIdentity, 640, 600);
    EXPECT_TRUE(near_px(a.axes[0].a, glm::vec2(48.0f, 312.0f), 1e-4f));
    EXPECT_TRUE(near_px(wide.axes[0].a, a.axes[0].a, 1e-4f)) << "the width does not move the anchor";
    EXPECT_NEAR(tall.axes[0].a.y - a.axes[0].a.y, 240.0f, 1e-3f) << "a taller view moves the anchor by the added height";
    rd::CompassStyle two;
    two.ui_scale = 2.0f;
    const rd::Compass d = compass_ok(kIdentity, 640, 360, two);
    EXPECT_TRUE(near_px(d.axes[0].a, glm::vec2(96.0f, 360.0f - 96.0f), 1e-4f));
    EXPECT_TRUE(near_px(arm_of(d, 0), 2.0f * arm_of(a, 0), 1e-4f));
    EXPECT_TRUE(near_px(arm_of(d, 1), 2.0f * arm_of(a, 1), 1e-4f));
}

// WC7 (labels). Each label is finite; for an arm over half a pixel long it lies on the arm's line past the tip, at the named gap times ui_scale (kCompassLabelGap, 10 px); for a dot axis it sits at the named fallback
// offset from the anchor (kCompassDotLabelOffset, (8, -8) px times ui_scale). The labels of one compass are pairwise distinct in the pinned cases.
TEST(ViewDecor, WC7LabelsSitPastTheTipOrAtTheNamedFallbackForADot) {
    const std::array<glm::quat, 3> cases = {kIdentity, glm::angleAxis(static_cast<float>(kPi / 2.0), glm::vec3(0.0f, 1.0f, 0.0f)), glm::angleAxis(static_cast<float>(kPi / 2.0), glm::vec3(1.0f, 0.0f, 0.0f))};
    for (const float scale : {1.0f, 2.0f}) {
        rd::CompassStyle s;
        s.ui_scale = scale;
        std::vector<glm::vec2> labels;
        for (const glm::quat& q : cases) {
            const rd::Compass c = compass_ok(q, kW, kH, s);
            for (int i = 0; i < 3; ++i) {
                const glm::vec2 arm = arm_of(c, i), label = c.label_at[static_cast<size_t>(i)];
                ASSERT_TRUE(std::isfinite(label.x) && std::isfinite(label.y));
                if (std::hypot(arm.x, arm.y) > 0.5f) {
                    const glm::vec2 past = label - c.axes[static_cast<size_t>(i)].b;
                    const glm::vec2 unit = arm / std::hypot(arm.x, arm.y);
                    EXPECT_GT(past.x * arm.x + past.y * arm.y, 0.0f) << "past the tip";
                    EXPECT_TRUE(near_px(past, unit * (10.0f * scale), 1e-3f)) << "at the named gap";
                } else {
                    EXPECT_TRUE(near_px(label, anchor_of(kH, scale) + glm::vec2(8.0f, -8.0f) * scale, 1e-3f)) << "a dot takes the fallback";
                }
            }
            for (int i = 0; i < 3; ++i)
                for (int j = i + 1; j < 3; ++j) EXPECT_FALSE(near_px(c.label_at[static_cast<size_t>(i)], c.label_at[static_cast<size_t>(j)], 1e-3f)) << "labels " << i << " and " << j << " are distinct";
        }
    }
}

// WC8 (refusals by name). A zero-size view, a non-finite or zero orientation, and a margin_px, length_px or ui_scale that is not finite and above 0 are refused ("compass_lines <field>"); a quaternion within 1e-4
// of unit is normalised (equal to the exact unit one within 1e-6).
TEST(ViewDecor, WC8TheCompassRefusesBadInputsByNameAndNormalisesANearUnitQuaternion) {
    const auto why = [&](const rd::Camera& cam, uint32_t w, uint32_t h, const rd::CompassStyle& s) {
        const auto r = rd::compass_lines(cam, w, h, s);
        EXPECT_FALSE(r.has_value());
        return r.has_value() ? std::string() : refusal_of(r.error());
    };
    const rd::Camera ok = camera_with(glm::vec3(0.0f), kIdentity, 60.0f);
    EXPECT_NE(why(ok, 0, kH, {}).find("compass_lines width"), std::string::npos);
    EXPECT_NE(why(ok, kW, 0, {}).find("compass_lines height"), std::string::npos);
    rd::Camera bad = ok;
    bad.orientation = glm::quat(0.0f, 0.0f, 0.0f, 0.0f);
    EXPECT_NE(why(bad, kW, kH, {}).find("compass_lines orientation"), std::string::npos);
    bad.orientation = glm::quat(1.0f, NAN, 0.0f, 0.0f);
    EXPECT_NE(why(bad, kW, kH, {}).find("compass_lines orientation"), std::string::npos);
    for (const float v : {0.0f, -1.0f, static_cast<float>(NAN), static_cast<float>(INFINITY)}) {
        rd::CompassStyle s;
        s.margin_px = v;
        EXPECT_NE(why(ok, kW, kH, s).find("compass_lines margin_px"), std::string::npos) << v;
        s = {};
        s.length_px = v;
        EXPECT_NE(why(ok, kW, kH, s).find("compass_lines length_px"), std::string::npos) << v;
        s = {};
        s.ui_scale = v;
        EXPECT_NE(why(ok, kW, kH, s).find("compass_lines ui_scale"), std::string::npos) << v;
    }
    const glm::quat unit = glm::angleAxis(0.9f, glm::normalize(glm::vec3(0.2f, 1.0f, 0.4f)));
    const rd::Compass exact = compass_ok(unit), loose = compass_ok(unit * 1.00005f);
    for (size_t i = 0; i < 3u; ++i) EXPECT_TRUE(near_px(loose.axes[i].b, exact.axes[i].b, 1e-4f)) << i;
}

namespace {

using Edge = std::pair<glm::vec2, glm::vec2>;

[[nodiscard]] std::vector<rd::DecorLine> box_ok(const rd::Camera& cam, uint32_t w, uint32_t h, const rd::ViewBox& box) {
    const auto r = rd::selection_box_lines(cam, w, h, box);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return r ? *r : std::vector<rd::DecorLine>{};
}

[[nodiscard]] bool same_edge(const rd::DecorLine& l, const Edge& e, float tol) { return (near_px(l.a, e.first, tol) && near_px(l.b, e.second, tol)) || (near_px(l.a, e.second, tol) && near_px(l.b, e.first, tol)); }

// the box's 8 corners (index bit 0 = x sign, 1 = y, 2 = z) and its 12 edges as corner pairs differing in one bit
[[nodiscard]] std::array<glm::vec3, 8> corners_of(const rd::ViewBox& b) {
    std::array<glm::vec3, 8> out{};
    for (int i = 0; i < 8; ++i) {
        const glm::vec3 s((i & 1) != 0 ? 1.0f : -1.0f, (i & 2) != 0 ? 1.0f : -1.0f, (i & 4) != 0 ? 1.0f : -1.0f);
        out[static_cast<size_t>(i)] = b.centre + b.orientation * (s * b.half);
    }
    return out;
}
[[nodiscard]] std::vector<std::pair<int, int>> edge_pairs() {
    std::vector<std::pair<int, int>> e;
    for (const int bit : {1, 2, 4})
        for (int i = 0; i < 8; ++i)
            if ((i & bit) == 0) e.push_back({i, i | bit});
    return e;
}

}  // namespace

// WB1 (12 edges, the projected corners; pinned numbers). fov 90, 100 x 100, camera at the origin, identity, box centre (0, 0, -10), half 1: the near face's corners (depth 9) are at 50 +- 5.5556 and the far face's
// (depth 11) at 50 +- 4.5455 in x and y; all 12 lines are the projected corner pairs, axis 3. A box turned 90 degrees about y with half (2, 1, 1) gives the same edge set as the unturned one with half (1, 1, 2).
TEST(ViewDecor, WB1TwelveEdgesBetweenTheProjectedCornersWithPinnedNumbers) {
    const rd::Camera cam = camera_with(glm::vec3(0.0f), kIdentity, 90.0f);
    const rd::ViewBox box{.centre = glm::vec3(0.0f, 0.0f, -10.0f), .half = glm::vec3(1.0f), .orientation = kIdentity};
    const auto lines = box_ok(cam, 100, 100, box);
    ASSERT_EQ(lines.size(), 12u);
    for (const rd::DecorLine& l : lines) EXPECT_EQ(l.axis, 3);
    const auto corners = corners_of(box);
    for (const auto& [i, j] : edge_pairs()) {
        const auto a = project(cam, corners[static_cast<size_t>(i)], 100, 100), b = project(cam, corners[static_cast<size_t>(j)], 100, 100);
        ASSERT_TRUE(a && b);
        EXPECT_EQ(std::count_if(lines.begin(), lines.end(), [&](const rd::DecorLine& l) { return same_edge(l, Edge{*a, *b}, 1e-3f); }), 1) << "edge " << i << "-" << j;
    }
    // pinned: the near face (depth 9) and the far face (depth 11) as nested squares
    const float near_o = 5.5556f, far_o = 4.5455f;
    const auto has = [&](glm::vec2 a, glm::vec2 b) { return std::any_of(lines.begin(), lines.end(), [&](const rd::DecorLine& l) { return same_edge(l, Edge{a, b}, 2e-3f); }); };
    EXPECT_TRUE(has({50.0f - near_o, 50.0f - near_o}, {50.0f + near_o, 50.0f - near_o})) << "near face top edge";
    EXPECT_TRUE(has({50.0f - far_o, 50.0f + far_o}, {50.0f + far_o, 50.0f + far_o})) << "far face bottom edge";
    EXPECT_TRUE(has({50.0f - near_o, 50.0f - near_o}, {50.0f - far_o, 50.0f - far_o})) << "a connecting edge";
    // a turned box
    const rd::ViewBox turned{.centre = box.centre, .half = glm::vec3(2.0f, 1.0f, 1.0f), .orientation = glm::angleAxis(static_cast<float>(kPi / 2.0), glm::vec3(0.0f, 1.0f, 0.0f))};
    const rd::ViewBox plain{.centre = box.centre, .half = glm::vec3(1.0f, 1.0f, 2.0f), .orientation = kIdentity};
    const auto t = box_ok(cam, 100, 100, turned), p = box_ok(cam, 100, 100, plain);
    ASSERT_EQ(t.size(), 12u);
    ASSERT_EQ(p.size(), 12u);
    for (const rd::DecorLine& l : p) EXPECT_EQ(std::count_if(t.begin(), t.end(), [&](const rd::DecorLine& m) { return same_edge(m, Edge{l.a, l.b}, 1e-3f); }), 1);
}

// WB2 (behind gives none, not a refusal). A valid box wholly behind the camera, or wholly behind the near plane, is an empty result, ok.
TEST(ViewDecor, WB2ABoxBehindTheCameraOrTheNearPlaneIsEmptyNotARefusal) {
    const rd::Camera cam = camera_with(glm::vec3(0.0f), kIdentity, 90.0f, 0.1f);
    EXPECT_TRUE(box_ok(cam, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f, 0.0f, 5.0f), .half = glm::vec3(1.0f), .orientation = kIdentity}).empty());
    EXPECT_TRUE(box_ok(cam, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f, 0.0f, 0.5f), .half = glm::vec3(0.3f), .orientation = kIdentity}).empty()) << "wholly behind the camera plane too";
    // in front of the camera plane but wholly behind the near plane: depth in (0, 0.1)
    EXPECT_TRUE(box_ok(cam, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f, 0.0f, -0.05f), .half = glm::vec3(0.01f), .orientation = kIdentity}).empty());
}

// WB3 (clipped exactly on the near plane; pinned). Identity camera, near 0.1, fov 90, 100 x 100, a box of half 1 around the camera: 8 lines, the 4 front-face edges (corners at depth 1: pixels (0 or 100, 0 or 100)) and the 4
// edges that cross the plane, each cut at depth 0.1 (its far end at (+-1, +-1, -0.1), pixel 50 -+ 500 on x and 50 +- 500 on y); the 4 back-face edges are dropped. A corner exactly on the plane with its edges going behind
// it gives no zero-length line. The header names the coordinate bound: every coordinate lies within 8 view sizes of the view (a guard-band clip), so 5.5 view sizes are kept and 1e5 px is cut.
TEST(ViewDecor, WB3AStraddlingBoxIsCutExactlyOnTheNearPlaneAndStaysInTheGuardBand) {
    const rd::Camera cam = camera_with(glm::vec3(0.0f), kIdentity, 90.0f, 0.1f);
    const auto lines = box_ok(cam, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f), .half = glm::vec3(1.0f), .orientation = kIdentity});
    ASSERT_EQ(lines.size(), 8u);
    size_t front = 0, cut = 0;
    for (const rd::DecorLine& l : lines) {
        const bool a_corner = (std::abs(l.a.x) < 1e-2f || std::abs(l.a.x - 100.0f) < 1e-2f) && (std::abs(l.a.y) < 1e-2f || std::abs(l.a.y - 100.0f) < 1e-2f);
        const bool b_corner = (std::abs(l.b.x) < 1e-2f || std::abs(l.b.x - 100.0f) < 1e-2f) && (std::abs(l.b.y) < 1e-2f || std::abs(l.b.y - 100.0f) < 1e-2f);
        if (a_corner && b_corner) ++front;
        const auto far_end = [&](glm::vec2 p) { return std::abs(std::abs(p.x - 50.0f) - 500.0f) < 0.5f && std::abs(std::abs(p.y - 50.0f) - 500.0f) < 0.5f; };
        if ((a_corner && far_end(l.b)) || (b_corner && far_end(l.a))) ++cut;
        for (const float v : {l.a.x, l.a.y, l.b.x, l.b.y}) EXPECT_TRUE(std::isfinite(v));
    }
    EXPECT_EQ(front, 4u) << "the front face's four edges";
    EXPECT_EQ(cut, 4u) << "the four crossing edges, each ending at depth 0.1 (pixel 50 +- 500)";
    // the cut point's camera-frame depth is the near plane: unproject the far end along its ray
    for (const rd::DecorLine& l : lines) {
        for (const glm::vec2 p : {l.a, l.b}) {
            if (std::abs(std::abs(p.x - 50.0f) - 500.0f) > 0.5f) continue;
            const double ndc_x = 2.0 * p.x / 100.0 - 1.0;  // the cut point is (+-1, +-1, -0.1): x / depth = ndc * tan(45) -> depth = 1 / |ndc|
            EXPECT_NEAR(1.0 / std::abs(ndc_x), 0.1, 1e-5) << "depth of the cut";
        }
    }
    // a big box with its front face 0.5 mm past the near plane would reach ~5e5 px: the guard band keeps every coordinate within 8 view sizes of the view ([-800, 900] on a 100 px view)
    const auto huge = box_ok(cam, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f, 0.0f, 0.0f), .half = glm::vec3(1000.0f, 1000.0f, 0.1005f), .orientation = kIdentity});
    for (const rd::DecorLine& l : huge)
        for (const float v : {l.a.x, l.a.y, l.b.x, l.b.y}) EXPECT_TRUE(v >= -800.0f - 1e-2f && v <= 900.0f + 1e-2f) << "inside the guard band: " << v;
    // a corner exactly on the near plane (0.125 is exact in binary): the front face lies ON it and is kept (4 lines), the 4 edges going behind it are cut to nothing and give no zero-length line
    const rd::Camera exact = camera_with(glm::vec3(0.0f), kIdentity, 90.0f, 0.125f);
    const auto on_plane = box_ok(exact, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f, 0.0f, 0.875f), .half = glm::vec3(1.0f), .orientation = kIdentity});
    EXPECT_EQ(on_plane.size(), 4u);
    for (const rd::DecorLine& l : on_plane) EXPECT_FALSE(l.a == l.b) << "no zero-length line";
}

// WB3b (the guard band and the near cut as literals). The band is [-8W, 9W] x [-8H, 9H] (kBandLo = -8 and kBandHi = 9 view sizes) and the near cut is at depth >= near, inclusive; both are written here as literals. A line that
// crosses the band is cut ON the band, collinear with the uncut line to 1e-3 px with both ends inside; a line wholly outside on one side is dropped; a line already inside comes back bit for bit as the projection of its corners;
// a zero-length line (a == b) is dropped.
TEST(ViewDecor, WB3bTheGuardBandCutsDropsAndLeavesInsideLinesBitForBit) {
    constexpr float kBandLo = -8.0f * 100.0f, kBandHi = 9.0f * 100.0f;  // a 100 x 100 view
    const rd::Camera cam = camera_with(glm::vec3(0.0f), kIdentity, 90.0f, 0.1f);
    // half (1000, 1, 1) about (0, 0, -2): the near face (depth 1) and far face (depth 3) are 2000 m wide. The four edges along x run off both sides of the band at y = 0 and 100 (near face) and 50 -+ 16.67 (far face); the
    // eight edges along y and z sit at x = +-1000 (|x| ~ 5e4 or 1.7e4 px), wholly outside on one side, and are dropped.
    const auto lines = box_ok(cam, 100, 100, rd::ViewBox{.centre = glm::vec3(0.0f, 0.0f, -2.0f), .half = glm::vec3(1000.0f, 1.0f, 1.0f), .orientation = kIdentity});
    ASSERT_EQ(lines.size(), 4u) << "only the four edges along x reach the band";
    const std::array<float, 4> ys = {0.0f, 100.0f, 50.0f - 100.0f / 6.0f, 50.0f + 100.0f / 6.0f};
    for (const rd::DecorLine& l : lines) {
        EXPECT_NEAR(l.a.x, kBandLo, 1e-3f) << "cut ON the band's left";
        EXPECT_NEAR(l.b.x, kBandHi, 1e-3f) << "cut ON the band's right";
        EXPECT_NEAR(l.a.y, l.b.y, 1e-3f) << "collinear with the uncut horizontal line";
        EXPECT_EQ(std::count_if(ys.begin(), ys.end(), [&](float y) { return std::abs(y - l.a.y) < 1e-2f; }), 1) << l.a.y;
    }
    // inside, bit for bit: an in-view box is the projection of its corners, exactly
    const rd::ViewBox box{.centre = glm::vec3(0.0f, 0.0f, -10.0f), .half = glm::vec3(1.0f), .orientation = kIdentity};
    const auto inside = box_ok(cam, 100, 100, box);
    ASSERT_EQ(inside.size(), 12u);
    const auto corners = corners_of(box);
    size_t matched = 0;
    for (const auto& [i, j] : edge_pairs()) {
        const auto a = project(cam, corners[static_cast<size_t>(i)], 100, 100), b = project(cam, corners[static_cast<size_t>(j)], 100, 100);
        ASSERT_TRUE(a && b);
        for (const rd::DecorLine& l : inside) {
            if (std::bit_cast<uint32_t>(l.a.x) == std::bit_cast<uint32_t>(a->x) && std::bit_cast<uint32_t>(l.a.y) == std::bit_cast<uint32_t>(a->y) && std::bit_cast<uint32_t>(l.b.x) == std::bit_cast<uint32_t>(b->x) &&
                std::bit_cast<uint32_t>(l.b.y) == std::bit_cast<uint32_t>(b->y)) {
                ++matched;
                break;
            }
        }
    }
    EXPECT_EQ(matched, 12u) << "every in-band line is bit for bit the projection of its corners (a to b in the corner order)";

    // SLANTED: the same long box rolled 0.35 rad about the line of sight, so its long edges run at about 20 degrees to the view's x axis and cross the band on its sides AND its top or bottom. Each returned line has both ends ON
    // the band's boundary, runs across it (a.y != b.y by tens of pixels), and is collinear with the uncut line (through the edge's corners, in the test's own double maths) to 1e-3 px.
    const rd::ViewBox rolled{.centre = glm::vec3(0.0f, 0.0f, -2.0f), .half = glm::vec3(1000.0f, 1.0f, 1.0f), .orientation = glm::angleAxis(0.35f, glm::vec3(0.0f, 0.0f, 1.0f))};
    const auto slanted = box_ok(cam, 100, 100, rolled);
    ASSERT_FALSE(slanted.empty()) << "a rolled long box still crosses the band";
    const Cam64 k = cam64(cam, 100, 100);
    const auto cc = box_corners_in_camera(k, rolled);
    const auto on_boundary = [&](const glm::vec2& p) {
        const bool in = p.x >= kBandLo - 1e-3f && p.x <= kBandHi + 1e-3f && p.y >= kBandLo - 1e-3f && p.y <= kBandHi + 1e-3f;
        const bool edge = std::abs(p.x - kBandLo) < 1e-3f || std::abs(p.x - kBandHi) < 1e-3f || std::abs(p.y - kBandLo) < 1e-3f || std::abs(p.y - kBandHi) < 1e-3f;
        return in && edge;
    };
    for (const rd::DecorLine& l : slanted) {
        EXPECT_TRUE(on_boundary(l.a)) << "a (" << l.a.x << ", " << l.a.y << ")";
        EXPECT_TRUE(on_boundary(l.b)) << "b (" << l.b.x << ", " << l.b.y << ")";
        EXPECT_GT(std::abs(l.a.y - l.b.y), 50.0f) << "a slanted line, not a horizontal one";
        bool collinear = false;
        for (const auto& [i, j] : edge_pairs()) {
            const glm::dvec3 a = cc[static_cast<size_t>(i)], b = cc[static_cast<size_t>(j)];
            if (pixel_distance_to_line(k, a, b, glm::dvec2(l.a)) <= 1e-3 && pixel_distance_to_line(k, a, b, glm::dvec2(l.b)) <= 1e-3) collinear = true;
        }
        EXPECT_TRUE(collinear) << "collinear with an uncut edge to 1e-3 px: (" << l.a.x << ", " << l.a.y << ") to (" << l.b.x << ", " << l.b.y << ")";
    }
}

// WB4 (same inputs, same bytes). Fifty seeded (camera, box) cases: FNV-1a over the float bits of every line (a, b, axis) is the literal below, recorded when the GREEN landed (reviewed by Test/Docs), the same twice in
// one process; the three hand cases of WB1 to WB3 are also plain numbers, so this hash is not the only pin.
TEST(ViewDecor, WB4FiftySeededCasesHashToThePinnedLiteral) {
    constexpr uint64_t kExpected = 3805686394145166984ull;  // recorded at GREEN, for the Test/Docs review
    // The independent half of every case (the property, not the hash): the lines the test expects, counted and checked with its own double maths, a different clip (the segment against the rectangle by a separating line) from the code's.
    const auto check_case = [](const rd::Camera& cam, const rd::ViewBox& box, const std::vector<rd::DecorLine>& lines, int index) {
        const Cam64 k = cam64(cam, 640, 360);
        const auto cc = box_corners_in_camera(k, box);
        const double lo_x = -8.0 * 640.0, hi_x = 9.0 * 640.0, lo_y = -8.0 * 360.0, hi_y = 9.0 * 360.0;
        size_t expected = 0;
        for (const auto& [i, j] : edge_pairs()) {
            glm::dvec3 a = cc[static_cast<size_t>(i)], b = cc[static_cast<size_t>(j)];
            const double da = -a.z, db = -b.z;
            if (da < k.near_m && db < k.near_m) continue;  // wholly behind the near plane
            if (da < k.near_m) a = a + (b - a) * ((k.near_m - da) / (db - da));
            if (db < k.near_m) b = b + (a - b) * ((k.near_m - db) / (da - db));
            const auto pa = pixel64(k, a), pb = pixel64(k, b);
            if (!pa || !pb) continue;
            const double min_x = std::min(pa->x, pb->x), max_x = std::max(pa->x, pb->x), min_y = std::min(pa->y, pb->y), max_y = std::max(pa->y, pb->y);
            if (max_x < lo_x || min_x > hi_x || max_y < lo_y || min_y > hi_y) continue;  // wholly outside on one side
            // the rectangle's four corners are all on one side of the segment's line: no crossing
            const glm::dvec2 d = *pb - *pa;
            int above = 0, below = 0;
            for (const glm::dvec2 c : {glm::dvec2(lo_x, lo_y), glm::dvec2(hi_x, lo_y), glm::dvec2(hi_x, hi_y), glm::dvec2(lo_x, hi_y)}) {
                const double side = d.x * (c.y - pa->y) - d.y * (c.x - pa->x);
                if (side > 0.0) ++above;
                else ++below;
            }
            if (above == 4 || below == 4) continue;
            ++expected;
        }
        EXPECT_EQ(lines.size(), expected) << "case " << index << ": the line count is the number of edges not wholly clipped";
        const auto in_band = [](const glm::vec2& p) { return p.x >= -8.0f * 640.0f - 1e-3f && p.x <= 9.0f * 640.0f + 1e-3f && p.y >= -8.0f * 360.0f - 1e-3f && p.y <= 9.0f * 360.0f + 1e-3f; };
        for (const rd::DecorLine& l : lines) {
            EXPECT_TRUE(in_band(l.a) && in_band(l.b)) << "case " << index << " both ends inside the band";
            bool collinear = false;
            for (const auto& [i, j] : edge_pairs()) {
                const glm::dvec3 a = cc[static_cast<size_t>(i)], b = cc[static_cast<size_t>(j)];
                if (pixel_distance_to_line(k, a, b, glm::dvec2(l.a)) <= 1e-3 && pixel_distance_to_line(k, a, b, glm::dvec2(l.b)) <= 1e-3) collinear = true;
            }
            EXPECT_TRUE(collinear) << "case " << index << ": (" << l.a.x << ", " << l.a.y << ") to (" << l.b.x << ", " << l.b.y << ") lies on a projected corner-pair edge to 1e-3 px";
        }
    };
    const auto run = [&check_case](bool check) {
        Lcg rng{20261201u};
        uint64_t h = 1469598103934665603ull;
        const auto mix = [&](uint32_t v) {
            for (int b = 0; b < 4; ++b) {
                h ^= (v >> (8 * b)) & 0xFFu;
                h *= 1099511628211ull;
            }
        };
        for (int i = 0; i < 50; ++i) {
            const rd::Camera cam = camera_with(glm::vec3(static_cast<float>(rng.next() * 10.0 - 5.0), static_cast<float>(rng.next() * 10.0 - 5.0), static_cast<float>(rng.next() * 10.0 - 5.0)), rng.rotation(), static_cast<float>(35.0 + rng.next() * 65.0));
            const rd::ViewBox box{.centre = glm::vec3(static_cast<float>(rng.next() * 12.0 - 6.0), static_cast<float>(rng.next() * 12.0 - 6.0), static_cast<float>(rng.next() * 12.0 - 6.0)),
                                  .half = glm::vec3(static_cast<float>(0.1 + rng.next() * 2.0), static_cast<float>(0.1 + rng.next() * 2.0), static_cast<float>(0.1 + rng.next() * 2.0)),
                                  .orientation = rng.rotation()};
            const auto lines = rd::selection_box_lines(cam, 640, 360, box);
            if (!lines) {
                mix(0xFFFFFFFFu);
                continue;
            }
            if (check) check_case(cam, box, *lines, i);
            mix(static_cast<uint32_t>(lines->size()));
            for (const rd::DecorLine& l : *lines) {
                mix(std::bit_cast<uint32_t>(l.a.x));
                mix(std::bit_cast<uint32_t>(l.a.y));
                mix(std::bit_cast<uint32_t>(l.b.x));
                mix(std::bit_cast<uint32_t>(l.b.y));
                mix(static_cast<uint32_t>(l.axis));
            }
        }
        return h;
    };
    const uint64_t first = run(true), second = run(false);
    EXPECT_EQ(first, second) << "twice in one process";
    EXPECT_EQ(first, kExpected) << "the recorded hash";
}

// WB5 (refusals by name). Any half not finite and above 0, a non-finite centre, a non-finite or zero orientation, a zero-size view and an invalid camera are refused ("selection_box_lines <field>"); nothing is returned in part.
TEST(ViewDecor, WB5TheBoxRefusesADegenerateInputByName) {
    const rd::Camera cam = camera_with(glm::vec3(1.0f, 2.0f, 3.0f), kIdentity, 70.0f);
    const rd::ViewBox good{.centre = glm::vec3(0.0f, 1.0f, -6.0f), .half = glm::vec3(1.0f, 2.0f, 0.5f), .orientation = glm::angleAxis(0.3f, glm::vec3(0.0f, 0.0f, 1.0f))};
    const auto why = [&](const rd::Camera& c, uint32_t w, uint32_t h, const rd::ViewBox& b) {
        const auto r = rd::selection_box_lines(c, w, h, b);
        EXPECT_FALSE(r.has_value());
        return r.has_value() ? std::string() : refusal_of(r.error());
    };
    for (const float v : {0.0f, -1.0f, static_cast<float>(NAN), static_cast<float>(INFINITY)}) {
        rd::ViewBox b = good;
        b.half.y = v;
        EXPECT_NE(why(cam, kW, kH, b).find("selection_box_lines half"), std::string::npos) << v;
    }
    rd::ViewBox b = good;
    b.centre.z = static_cast<float>(INFINITY);
    EXPECT_NE(why(cam, kW, kH, b).find("selection_box_lines centre"), std::string::npos);
    b = good;
    b.orientation = glm::quat(0.0f, 0.0f, 0.0f, 0.0f);
    EXPECT_NE(why(cam, kW, kH, b).find("selection_box_lines orientation"), std::string::npos);
    b = good;
    b.orientation = glm::quat(1.0f, 0.0f, static_cast<float>(NAN), 0.0f);
    EXPECT_NE(why(cam, kW, kH, b).find("selection_box_lines orientation"), std::string::npos);
    EXPECT_NE(why(cam, 0, kH, good).find("selection_box_lines width"), std::string::npos);
    EXPECT_NE(why(cam, kW, 0, good).find("selection_box_lines height"), std::string::npos);
    rd::Camera bad = cam;
    bad.fov_y_radians = 0.0f;
    EXPECT_NE(why(bad, kW, kH, good).find("selection_box_lines camera"), std::string::npos);
}
