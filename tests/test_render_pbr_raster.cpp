// test_render_pbr_raster.cpp -- realistic-materials slice B on the CPU raster (Test/Docs bars MB1, MB7, MB9; kat-bars/bars-1-3-draft.md section 3e): a lambert material that carries PBR-lite is shaded PER PIXEL
// from the pixel's own world position and normal (render/pbr_lite.hpp's shade_pixel_pbr), and nothing else moves. MB1: a material without pbr, and an unlit or an emissive material WITH one, draw the bytes they draw
// without it. MB7: the same surface point seen from two eyes differs for a pbr material (the lobe moves) and is the same, bit for bit, for a non-pbr one. MB9: a coarse UV sphere shows ONE smooth highlight where
// an analytic sphere (a ray-sphere reference shaded with the same function) puts it, within 1.5 px, with no facet edges.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/camera_frame.hpp"
#include "render/camera_lens.hpp"
#include "render/camera_shade.hpp"
#include "render/pbr_lite.hpp"
#include "render/shadow.hpp"
#include "render/ray_scene.hpp"
#include "core/srgb.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/target.hpp"
#include "world/builder.hpp"
#include "world/sdf.hpp"

namespace {

using spade::render::Camera;
using spade::render::Material;
using spade::render::PbrParams;
using spade::render::RenderOptions;
using spade::render::RenderScene;

constexpr uint32_t kSide = 96;

struct Rgb {
    int r, g, b;
};

[[nodiscard]] Rgb at(const std::vector<uint8_t>& f, int x, int y) {
    const size_t i = (static_cast<size_t>(y) * kSide + static_cast<size_t>(x)) * 4u;
    return Rgb{f[i + 2], f[i + 1], f[i]};
}

[[nodiscard]] double luma_of(const Rgb& c) { return 0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b; }

// A black-sky scene with one sun and a dim ambient, no shadows, no haze.
[[nodiscard]] RenderScene base_scene(const Material& material, const glm::vec3& toward_sun) {
    RenderScene scene;
    scene.materials = {material};
    scene.lighting.sun_direction = glm::normalize(toward_sun);
    scene.lighting.sun_color = glm::vec3(1.0f);
    scene.lighting.sun_intensity = 1.0f;
    scene.lighting.ambient_color = glm::vec3(0.1f);
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-20.0f), .max = glm::vec3(20.0f)};
    return scene;
}

void add_quad(RenderScene& scene, float half) {  // in the plane z = 0 facing +z
    spade::render::MeshData m;
    m.positions = {{-half, -half, 0.0f}, {half, -half, 0.0f}, {half, half, 0.0f}, {-half, half, 0.0f}};
    m.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    m.indices = {0, 1, 2, 0, 2, 3};
    m.submesh_first_index = {0};
    m.submesh_index_count = {6};
    m.submesh_material = {0};
    scene.meshes.push_back(std::move(m));
    spade::render::DrawItem d;
    d.mesh_index = static_cast<uint32_t>(scene.meshes.size() - 1);
    scene.statics.push_back(d);
}

// A UV sphere of radius 1 at the origin, `segments` x `rings`, with its exact (smooth) vertex normals: the mesh is coarse, the normals are the sphere's.
void add_uv_sphere(RenderScene& scene, int segments, int rings) {
    spade::render::MeshData m;
    constexpr double kPi = 3.14159265358979323846;
    for (int r = 0; r <= rings; ++r) {
        const double theta = kPi * r / rings;
        for (int s = 0; s <= segments; ++s) {
            const double phi = 2.0 * kPi * s / segments;
            const glm::vec3 p(static_cast<float>(std::sin(theta) * std::cos(phi)), static_cast<float>(std::cos(theta)), static_cast<float>(std::sin(theta) * std::sin(phi)));
            m.positions.push_back(p);
            m.normals.push_back(p);
        }
    }
    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < segments; ++s) {
            const uint32_t a = static_cast<uint32_t>(r * (segments + 1) + s), b = a + static_cast<uint32_t>(segments + 1);
            // counter-clockwise seen from outside
            m.indices.insert(m.indices.end(), {a, a + 1, b});
            m.indices.insert(m.indices.end(), {a + 1, b + 1, b});
        }
    }
    m.submesh_first_index = {0};
    m.submesh_index_count = {static_cast<uint32_t>(m.indices.size())};
    m.submesh_material = {0};
    scene.meshes.push_back(std::move(m));
    spade::render::DrawItem d;
    d.mesh_index = static_cast<uint32_t>(scene.meshes.size() - 1);
    scene.statics.push_back(d);
}

[[nodiscard]] std::vector<uint8_t> draw(const RenderScene& scene, const Camera& cam) {
    std::vector<uint8_t> px(static_cast<size_t>(kSide) * kSide * 4u, 0u);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = kSide, .height = kSide, .stride = kSide * 4u};
    RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.horizon_blend_strength = 0.0f;
    const auto r = spade::render::render(scene, cam, o, target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return px;
}

[[nodiscard]] Camera camera_at(const glm::vec3& position) {
    Camera c;
    c.position = position;  // identity orientation: looks along -z, +y up
    return c;
}

}  // namespace

// MB1 (the mesh raster's half) -- the opt-in guard. An unlit and an emissive material that carry a pbr draw EXACTLY the bytes they draw without it; a pbr material is no longer the Lambert one (the frame changes);
// and the same pbr material twice is byte-equal (deterministic).
TEST(RenderPbrRaster, MB1UnlitAndEmissiveIgnorePbrAndALambertOneChanges) {
    const glm::vec3 sun(0.3f, 0.4f, 1.0f);
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 4.0f));
    for (const uint32_t shading : {1u, 2u}) {
        Material plain{glm::vec4(0.6f, 0.5f, 0.4f, 1.0f), shading};
        Material with_pbr = plain;
        with_pbr.pbr = PbrParams{0.8f, 0.3f};
        RenderScene a = base_scene(plain, sun), b = base_scene(with_pbr, sun);
        add_uv_sphere(a, 12, 8);
        add_uv_sphere(b, 12, 8);
        EXPECT_EQ(draw(a, cam), draw(b, cam)) << "shading " << shading << " ignores pbr";
    }
    Material lambert{glm::vec4(0.6f, 0.5f, 0.4f, 1.0f), 0u};
    Material shiny = lambert;
    shiny.pbr = PbrParams{0.8f, 0.3f};
    RenderScene a = base_scene(lambert, sun), b = base_scene(shiny, sun);
    add_uv_sphere(a, 12, 8);
    add_uv_sphere(b, 12, 8);
    const auto fa = draw(a, cam), fb = draw(b, cam);
    EXPECT_NE(fa, fb) << "a lambert material with pbr is shaded another way";
    EXPECT_EQ(fb, draw(b, cam)) << "deterministic";
}

// MB7 -- view dependence. A big quad facing +z, a sun a little off the axis; the point P = (1, 0, 0) seen from two eyes (the same orientation, 3 m apart sideways, 6 m back). The pbr material's colour at P
// differs between the eyes (the lobe moves); the non-pbr material's is the same, to the byte.
TEST(RenderPbrRaster, MB7ASurfacePointLooksDifferentFromTwoEyesOnlyWithPbr) {
    const glm::vec3 sun(0.2f, 0.0f, 1.0f);
    const glm::vec3 p(1.0f, 0.0f, 0.0f);
    const auto colour_at_p = [&](const Material& m, const glm::vec3& eye) {
        RenderScene scene = base_scene(m, sun);
        add_quad(scene, 10.0f);
        const Camera cam = camera_at(eye);
        const auto f = draw(scene, cam);
        // P in the camera frame: +x right, +y up, -z forward; the default fov is 60 degrees, the target square
        const glm::vec3 c = p - eye;
        const double t = std::tan(static_cast<double>(cam.fov_y_radians) * 0.5), depth = -c.z;
        const int px = static_cast<int>((c.x / (depth * t) + 1.0) * 0.5 * kSide), py = static_cast<int>((1.0 - c.y / (depth * t)) * 0.5 * kSide);
        return at(f, px, py);
    };
    const glm::vec3 eye_a(1.0f + 0.0f, 0.0f, 6.0f), eye_b(1.0f + 3.0f, 0.0f, 6.0f);
    Material lambert{glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), 0u};
    const Rgb la = colour_at_p(lambert, eye_a), lb = colour_at_p(lambert, eye_b);
    EXPECT_EQ(la.r, lb.r);
    EXPECT_EQ(la.g, lb.g);
    EXPECT_EQ(la.b, lb.b);
    Material shiny = lambert;
    shiny.pbr = PbrParams{1.0f, 0.2f};
    const Rgb sa = colour_at_p(shiny, eye_a), sb = colour_at_p(shiny, eye_b);
    EXPECT_GT(std::abs(luma_of(sa) - luma_of(sb)), 10.0) << "the lobe moves with the eye: " << sa.r << " vs " << sb.r;
}

// MB9 -- the per-pixel normal. A 12 x 8 UV sphere (a faceted mesh with smooth vertex normals) with a glossy pbr material: its highlight sits where an ANALYTIC sphere puts it (each pixel's ray against the exact unit
// sphere, shaded with the same shade_pixel_pbr), the centroids of the bright core within 1.5 px; the bright core is ONE blob (the highlight region above 90% of the peak is one connected component), where the
// vertex-lit Gouraud fill of the same mesh has no such thing as a lobe.
TEST(RenderPbrRaster, MB9ACoarseSphereShowsOneSmoothHighlightWhereTheAnalyticSphereHasIt) {
    const glm::vec3 sun = glm::normalize(glm::vec3(0.5f, 0.4f, 0.8f));
    const glm::vec3 eye(0.0f, 0.0f, 4.0f);
    Material m{glm::vec4(0.8f, 0.8f, 0.8f, 1.0f), 0u};
    m.pbr = PbrParams{0.0f, 0.25f};
    RenderScene scene = base_scene(m, sun);
    add_uv_sphere(scene, 12, 8);
    const Camera cam = camera_at(eye);
    const auto mesh = draw(scene, cam);

    // the analytic frame, in luma on the same byte scale
    std::vector<double> ref(static_cast<size_t>(kSide) * kSide, 0.0), got(ref.size(), 0.0);
    const double t = std::tan(static_cast<double>(cam.fov_y_radians) * 0.5);
    for (uint32_t y = 0; y < kSide; ++y) {
        for (uint32_t x = 0; x < kSide; ++x) {
            const glm::dvec3 dir = glm::normalize(glm::dvec3((2.0 * (x + 0.5) / kSide - 1.0) * t, (1.0 - 2.0 * (y + 0.5) / kSide) * t, -1.0));
            const glm::dvec3 o(eye);
            const double b = glm::dot(o, dir), c = glm::dot(o, o) - 1.0, disc = b * b - c;
            got[y * kSide + x] = luma_of(at(mesh, static_cast<int>(x), static_cast<int>(y)));
            if (disc < 0.0) {
                got[y * kSide + x] = -1.0;  // the sky (the maxima count below reads it as lower than any surface)
                continue;
            }
            const double s = -b - std::sqrt(disc);
            const glm::dvec3 hit = o + dir * s;
            const spade::render::PbrShaded px = spade::render::shade_pixel_pbr(glm::vec3(0.8f), PbrParams{0.0f, 0.25f}, scene.lighting, glm::vec3(hit), glm::vec3(glm::normalize(o - hit)));
            const glm::vec3 col = glm::clamp(px.combined(), 0.0f, 1.0f) * 255.0f;
            ref[y * kSide + x] = 0.2126 * col.x + 0.7152 * col.y + 0.0722 * col.z;
        }
    }
    const auto core = [&](const std::vector<double>& f, double& cx, double& cy, int& blobs) {
        double peak = 0.0;
        for (const double v : f) peak = std::max(peak, v);
        const double threshold = 0.9 * peak;
        double sw = 0.0;
        cx = cy = 0.0;
        std::vector<int> label(f.size(), 0);
        blobs = 0;
        for (uint32_t y = 0; y < kSide; ++y) {
            for (uint32_t x = 0; x < kSide; ++x) {
                if (f[y * kSide + x] < threshold) continue;
                const double w = f[y * kSide + x] - threshold + 1.0;
                cx += w * (x + 0.5);
                cy += w * (y + 0.5);
                sw += w;
                if (label[y * kSide + x] != 0) continue;
                ++blobs;
                std::vector<std::pair<int, int>> stack{{static_cast<int>(x), static_cast<int>(y)}};
                label[y * kSide + x] = blobs;
                while (!stack.empty()) {
                    const auto [px, py] = stack.back();
                    stack.pop_back();
                    for (const auto& [dx, dy] : {std::pair<int, int>{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
                        const int nx = px + dx, ny = py + dy;
                        if (nx < 0 || ny < 0 || nx >= static_cast<int>(kSide) || ny >= static_cast<int>(kSide)) continue;
                        if (f[static_cast<size_t>(ny) * kSide + static_cast<size_t>(nx)] < threshold || label[static_cast<size_t>(ny) * kSide + static_cast<size_t>(nx)] != 0) continue;
                        label[static_cast<size_t>(ny) * kSide + static_cast<size_t>(nx)] = blobs;
                        stack.push_back({nx, ny});
                    }
                }
            }
        }
        if (sw > 0.0) {
            cx /= sw;
            cy /= sw;
        }
    };
    double rx, ry, gx, gy;
    int ref_blobs, got_blobs;
    core(ref, rx, ry, ref_blobs);
    core(got, gx, gy, got_blobs);
    EXPECT_EQ(ref_blobs, 1) << "the analytic sphere has one highlight";
    EXPECT_EQ(got_blobs, 1) << "the coarse mesh shows ONE smooth highlight, not one per facet";
    {
        // The local maxima of the sphere's luma, by plateau: a region of equal-valued pixels (8-connected) no neighbour of which is brighter. The sky is below everything. One: the highlight.
        std::vector<int> region(got.size(), -1);
        const auto value = [&](int x, int y) { return (x < 0 || y < 0 || x >= static_cast<int>(kSide) || y >= static_cast<int>(kSide)) ? -1.0 : got[static_cast<size_t>(y) * kSide + static_cast<size_t>(x)]; };
        int maxima = 0, regions = 0;
        for (int y = 0; y < static_cast<int>(kSide); ++y) {
            for (int x = 0; x < static_cast<int>(kSide); ++x) {
                const size_t i = static_cast<size_t>(y) * kSide + static_cast<size_t>(x);
                if (got[i] < 0.0 || region[i] >= 0) continue;
                const double v = got[i];
                std::vector<std::pair<int, int>> stack{{x, y}};
                region[i] = regions;
                bool is_max = true;
                while (!stack.empty()) {
                    const auto [px, py] = stack.back();
                    stack.pop_back();
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dx = -1; dx <= 1; ++dx) {
                            if (dx == 0 && dy == 0) continue;
                            const double n = value(px + dx, py + dy);
                            if (n > v) is_max = false;
                            if (n == v) {
                                const size_t j = static_cast<size_t>(py + dy) * kSide + static_cast<size_t>(px + dx);
                                if (region[j] < 0) {
                                    region[j] = regions;
                                    stack.push_back({px + dx, py + dy});
                                }
                            }
                        }
                    }
                }
                ++regions;
                if (is_max) ++maxima;
            }
        }
        EXPECT_EQ(maxima, 1) << "the sphere's luma has exactly one local maximum: the highlight";
    }
    EXPECT_NEAR(gx, rx, 1.5) << "the highlight's centroid, x";
    EXPECT_NEAR(gy, ry, 1.5) << "the highlight's centroid, y";
}

// MB10 (the analytic ground's half) -- the ground takes the same shade_pixel_pbr as a mesh pixel. A glossy dielectric ground (y = 0, facing up), the eye 3 m up looking 35 degrees down, a low sun behind the
// view's centre so its mirror image sits in the frame: every pixel agrees with a reference that casts the pixel's own ray at the plane and shades the hit with the same function (mean absolute luma error under
// 1.5 levels over the ground's pixels), and the highlight's centroid is within 1.5 px of the reference's.
TEST(RenderPbrRaster, MB10TheAnalyticGroundShadesLikeAMeshPixelWithTheSameFunction) {
    constexpr double kPi = 3.14159265358979323846;
    const double tilt = 35.0 * kPi / 180.0;
    Material m{glm::vec4(0.6f, 0.6f, 0.6f, 1.0f), 0u};
    m.pbr = PbrParams{0.0f, 0.3f};
    RenderScene scene = base_scene(m, glm::vec3(0.1f, static_cast<float>(std::sin(tilt)), static_cast<float>(-std::cos(tilt))));
    spade::render::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    g.offset = 0.0f;
    g.material = 0;
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    Camera cam;
    cam.position = glm::vec3(0.0f, 3.0f, 0.0f);
    cam.orientation = glm::angleAxis(static_cast<float>(-tilt), glm::vec3(1.0f, 0.0f, 0.0f));
    const auto frame = draw(scene, cam);

    const glm::dquat q(static_cast<double>(cam.orientation.w), static_cast<double>(cam.orientation.x), static_cast<double>(cam.orientation.y), static_cast<double>(cam.orientation.z));
    const double t = std::tan(static_cast<double>(cam.fov_y_radians) * 0.5);
    std::vector<double> ref(static_cast<size_t>(kSide) * kSide, -1.0), got(ref.size(), -1.0);
    double err = 0.0;
    int count = 0;
    for (uint32_t y = 0; y < kSide; ++y) {
        for (uint32_t x = 0; x < kSide; ++x) {
            const glm::dvec3 dir = glm::normalize(q * glm::dvec3((2.0 * (x + 0.5) / kSide - 1.0) * t, (1.0 - 2.0 * (y + 0.5) / kSide) * t, -1.0));
            if (dir.y > -0.05) continue;  // the sky and the far horizon
            const glm::dvec3 hit = glm::dvec3(cam.position) + dir * (3.0 / -dir.y);
            const spade::render::PbrShaded px = spade::render::shade_pixel_pbr(glm::vec3(0.6f), PbrParams{0.0f, 0.3f}, scene.lighting, glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(-dir));
            const glm::vec3 col = glm::clamp(px.combined(), 0.0f, 1.0f) * 255.0f;
            ref[y * kSide + x] = 0.2126 * col.x + 0.7152 * col.y + 0.0722 * col.z;
            got[y * kSide + x] = luma_of(at(frame, static_cast<int>(x), static_cast<int>(y)));
            err += std::abs(ref[y * kSide + x] - got[y * kSide + x]);
            ++count;
            (void)hit;
        }
    }
    ASSERT_GT(count, 1000);
    EXPECT_LT(err / count, 1.5) << "mean absolute luma error against the per-pixel reference";
    const auto centroid = [&](const std::vector<double>& f, double& cx, double& cy) {
        double peak = 0.0;
        for (const double v : f) peak = std::max(peak, v);
        double sw = 0.0;
        cx = cy = 0.0;
        for (uint32_t y = 0; y < kSide; ++y) {
            for (uint32_t x = 0; x < kSide; ++x) {
                const double v = f[y * kSide + x];
                if (v < 0.9 * peak) continue;
                const double w = v - 0.9 * peak + 1.0;
                cx += w * (x + 0.5);
                cy += w * (y + 0.5);
                sw += w;
            }
        }
        cx /= sw;
        cy /= sw;
    };
    double rx, ry, gx, gy;
    centroid(ref, rx, ry);
    centroid(got, gx, gy);
    EXPECT_NEAR(gx, rx, 1.5);
    EXPECT_NEAR(gy, ry, 1.5);
}

// MB10 (the marcher's half) -- a ray-marched CSG subtree takes the same shade_pixel_pbr. A unit sphere (a subtree: a sphere less a sphere far off to the side), its mesh emptied so only the march draws, glossy
// dielectric: every pixel the analytic unit sphere covers agrees with the analytic reference shaded by the same function (mean absolute luma error under 2 levels), the highlight's centroid within 1.5 px, and
// the same subtree with the pbr removed draws another frame.
TEST(RenderPbrRaster, MB10ARayMarchedSubtreeShadesLikeTheAnalyticSphere) {
    spade::WorldBuilder b;
    b.name("pbr-march").capacities(spade::Capacities{.bodies = 1, .force_elements = 1, .sensors = 1, .contacts = 1});
    b.sphere(1.0f).sphere(0.5f, spade::SdfPose{.position = {8.0f, 0.0f, 0.0f}}).subtract();
    const auto world = b.build();
    ASSERT_TRUE(world) << (world ? "" : world.error().context);
    auto made = spade::render::scene_from_world(*world, {});
    ASSERT_TRUE(made) << (made ? "" : made.error().context);
    RenderScene scene = std::move(*made);
    ASSERT_EQ(scene.csg_subtrees.size(), 1u);
    scene.meshes[scene.statics[0].mesh_index].indices.clear();
    scene.materials[0].base_color = glm::vec4(0.8f, 0.8f, 0.8f, 1.0f);
    scene.materials[0].shading = 0u;
    scene.materials[0].pbr = PbrParams{0.0f, 0.25f};
    scene.lighting = base_scene(scene.materials[0], glm::vec3(0.5f, 0.4f, 0.8f)).lighting;
    const glm::vec3 eye(0.0f, 0.0f, 4.0f);
    const Camera cam = camera_at(eye);
    const auto frame = draw(scene, cam);

    std::vector<double> ref(static_cast<size_t>(kSide) * kSide, -1.0), got(ref.size(), -1.0);
    const double t = std::tan(static_cast<double>(cam.fov_y_radians) * 0.5);
    double err = 0.0;
    int count = 0;
    for (uint32_t y = 0; y < kSide; ++y) {
        for (uint32_t x = 0; x < kSide; ++x) {
            const glm::dvec3 dir = glm::normalize(glm::dvec3((2.0 * (x + 0.5) / kSide - 1.0) * t, (1.0 - 2.0 * (y + 0.5) / kSide) * t, -1.0));
            const glm::dvec3 o(eye);
            const double bq = glm::dot(o, dir), disc = bq * bq - (glm::dot(o, o) - 1.0);
            if (disc < 0.04) continue;  // leave the silhouette's rim out: a march stops within its tolerance of the surface
            const glm::dvec3 hit = o + dir * (-bq - std::sqrt(disc));
            const spade::render::PbrShaded px = spade::render::shade_pixel_pbr(glm::vec3(0.8f), PbrParams{0.0f, 0.25f}, scene.lighting, glm::vec3(hit), glm::vec3(glm::normalize(o - hit)));
            const glm::vec3 col = glm::clamp(px.combined(), 0.0f, 1.0f) * 255.0f;
            ref[y * kSide + x] = 0.2126 * col.x + 0.7152 * col.y + 0.0722 * col.z;
            got[y * kSide + x] = luma_of(at(frame, static_cast<int>(x), static_cast<int>(y)));
            err += std::abs(ref[y * kSide + x] - got[y * kSide + x]);
            ++count;
        }
    }
    ASSERT_GT(count, 500);
    EXPECT_LT(err / count, 2.0) << "mean absolute luma error against the analytic sphere";
    const auto centroid = [&](const std::vector<double>& f, double& cx, double& cy) {
        double peak = 0.0;
        for (const double v : f) peak = std::max(peak, v);
        double sw = 0.0;
        cx = cy = 0.0;
        for (uint32_t y = 0; y < kSide; ++y) {
            for (uint32_t x = 0; x < kSide; ++x) {
                const double v = f[y * kSide + x];
                if (v < 0.9 * peak) continue;
                const double w = v - 0.9 * peak + 1.0;
                cx += w * (x + 0.5);
                cy += w * (y + 0.5);
                sw += w;
            }
        }
        cx /= sw;
        cy /= sw;
    };
    double rx, ry, gx, gy;
    centroid(ref, rx, ry);
    centroid(got, gx, gy);
    EXPECT_NEAR(gx, rx, 1.5);
    EXPECT_NEAR(gy, ry, 1.5);
    RenderScene plain = scene;
    plain.materials[0].pbr.reset();
    EXPECT_NE(draw(plain, cam), frame) << "the subtree without its pbr is the Lambert one";
}

// MB13 -- the camera sensor shares the shading. A wall facing the camera, a metal of roughness 0.3 under a sun tilted off the view axis: the image channel's colour bytes are within 1 level of the
// sRGB encoding of shade_pixel_pbr at the pixel's own ray (the same function, one input apart from the quantiser), the sky pixel and the instance-id channel are what they are without the pbr, and
// the wall's image differs from its Lambert one. CameraFrameDesc and RenderOptions gain nothing: the material carries the pbr.
TEST(RenderPbrRaster, MB13TheCameraSensorShadesAPbrMaterialWithTheSameFunction) {
    spade::render::RenderScene scene;
    scene.materials.resize(1);
    scene.materials[0].base_color = glm::vec4(0.8f, 0.7f, 0.5f, 1.0f);
    scene.lighting.sun_direction = glm::normalize(glm::vec3(0.3f, 0.2f, -1.0f));  // toward the sun: out of the wall's face, to the camera's side
    scene.lighting.sun_color = glm::vec3(1.0f);
    scene.lighting.sun_intensity = 0.6f;
    scene.lighting.ambient_color = glm::vec3(0.1f);
    {
        spade::render::MeshData m;
        m.positions = {{-3.0f, -3.0f, 5.0f}, {3.0f, -3.0f, 5.0f}, {3.0f, 3.0f, 5.0f}, {-3.0f, 3.0f, 5.0f}};
        m.normals = {{0, 0, -1}, {0, 0, -1}, {0, 0, -1}, {0, 0, -1}};
        m.indices = {0, 2, 1, 0, 3, 2};
        m.submesh_first_index = {0};
        m.submesh_index_count = {6};
        m.submesh_material = {0};
        scene.meshes.push_back(m);
        spade::render::DrawItem d;
        d.mesh_index = 0;
        scene.statics.push_back(d);
    }
    spade::render::RenderScene shiny = scene;
    shiny.materials[0].pbr = PbrParams{1.0f, 0.3f};

    spade::render::LensSpec lens;
    lens.kind = spade::render::kLensPinhole;
    lens.width = 16;
    lens.height = 12;
    lens.fx = lens.fy = 12.0;
    lens.cx = 8.0;
    lens.cy = 6.0;
    spade::render::CameraFrameDesc d;
    d.lens = lens;
    d.position = glm::dvec3(0.0);
    d.camera_to_world = glm::dmat3(1.0);
    d.channels = spade::render::kChannelImage | spade::render::kChannelInstanceId;
    const auto frame_of = [&](const spade::render::RenderScene& sc) {
        auto rays = spade::render::RayScene::build(sc);
        EXPECT_TRUE(rays.has_value());
        auto frame = spade::render::render_camera_frame(sc, *rays, d);
        EXPECT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
        return std::move(*frame);
    };
    const auto shiny_frame = frame_of(shiny), plain_frame = frame_of(scene);
    EXPECT_NE(shiny_frame.image, plain_frame.image) << "the wall's image is not the Lambert one";
    EXPECT_EQ(shiny_frame.instance_id, plain_frame.instance_id) << "the instance-id channel is unchanged";
    const uint32_t w = lens.width, h = lens.height;
    for (uint32_t c = 0; c < 3; ++c) {  // the sky corner (0, 0) is outside the wall at 12 px focal length, 5 m away, half 3 m
        EXPECT_EQ(shiny_frame.image[(c * h + 0) * w + 0], plain_frame.image[(c * h + 0) * w + 0]) << "the sky pixel, channel " << c;
    }
    int checked = 0;
    for (const auto& [i, j] : {std::pair<uint32_t, uint32_t>{8, 6}, {6, 5}, {10, 7}, {7, 8}, {9, 4}}) {
        const glm::dvec3 cam = spade::render::lens_ray(lens, i + 0.5, j + 0.5);
        const glm::dvec3 dir = glm::normalize(d.camera_to_world * cam);
        const glm::dvec3 hit = dir * (5.0 / dir.z);
        if (std::abs(hit.x) > 3.0 || std::abs(hit.y) > 3.0) continue;
        const spade::render::PbrShaded want = spade::render::shade_pixel_pbr(glm::vec3(0.8f, 0.7f, 0.5f), PbrParams{1.0f, 0.3f}, scene.lighting, glm::vec3(0.0f, 0.0f, -1.0f), glm::vec3(-dir));
        const glm::vec3 lin = want.combined();
        const int ref[3] = {spade::srgb_from_linear(static_cast<double>(lin.x)), spade::srgb_from_linear(static_cast<double>(lin.y)), spade::srgb_from_linear(static_cast<double>(lin.z))};
        for (uint32_t c = 0; c < 3; ++c) {
            EXPECT_LE(std::abs(static_cast<int>(shiny_frame.image[(c * h + j) * w + i]) - ref[c]), 1) << "pixel " << i << "," << j << " channel " << c;
        }
        ++checked;
    }
    EXPECT_GE(checked, 4);
}

namespace {

// An environment variable set and non-empty (MSVC's getenv is the 4996 warning /W4 /WX refuses: the pragma, as test_render_pattern_aa.cpp).
[[nodiscard]] bool env_set(const char* name) {
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
    const char* v = std::getenv(name);
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
    return v != nullptr && v[0] != '\0';
}

[[nodiscard]] std::vector<uint8_t> draw_n(const RenderScene& scene, const Camera& cam, uint32_t side) {
    std::vector<uint8_t> px(static_cast<size_t>(side) * side * 4u, 0u);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = side, .height = side, .stride = side * 4u};
    RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.horizon_blend_strength = 0.0f;
    const auto r = spade::render::render(scene, cam, o, target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return px;
}

struct AliasNumbers {
    double mean_err = 0.0;   // mean |1x luma - 4x4 box luma| over the sphere's pixels
    double share_16 = 0.0;   // share of those pixels off by 16 levels or more
    double worst = 0.0;      // the largest error
    int pixels = 0;
};

// The 1x frame against the 4x4 supersample of the same view (render at 4x the side, box-average 4 x 4), over the pixels whose 4x4 block lies wholly on the sphere (the silhouette's coverage is not the highlight's).
[[nodiscard]] AliasNumbers alias_of(const RenderScene& scene, const Camera& cam, uint32_t side) {
    const auto one = draw_n(scene, cam, side);
    const auto big = draw_n(scene, cam, side * 4u);
    const auto luma = [](const std::vector<uint8_t>& f, uint32_t w, uint32_t x, uint32_t y) {
        const size_t i = (static_cast<size_t>(y) * w + x) * 4u;
        return 0.2126 * f[i + 2] + 0.7152 * f[i + 1] + 0.0722 * f[i];
    };
    AliasNumbers out;
    const uint32_t w1 = side, w4 = side * 4u;
    for (uint32_t y = 0; y < side; ++y) {
        for (uint32_t x = 0; x < side; ++x) {
            bool all_sphere = true;
            double sum = 0.0;
            for (uint32_t dy = 0; dy < 4; ++dy) {
                for (uint32_t dx = 0; dx < 4; ++dx) {
                    const size_t i = (static_cast<size_t>(y * 4u + dy) * w4 + (x * 4u + dx)) * 4u;
                    if (big[i] == 0 && big[i + 1] == 0 && big[i + 2] == 0) all_sphere = false;  // the black sky
                    sum += luma(big, w4, x * 4u + dx, y * 4u + dy);
                }
            }
            if (!all_sphere) continue;
            const double err = std::abs(luma(one, w1, x, y) - sum / 16.0);
            out.mean_err += err;
            out.worst = std::max(out.worst, err);
            if (err >= 16.0) out.share_16 += 1.0;
            ++out.pixels;
        }
    }
    if (out.pixels > 0) {
        out.mean_err /= out.pixels;
        out.share_16 /= out.pixels;
    }
    return out;
}

[[nodiscard]] RenderScene shiny_sphere_scene(float roughness, bool pbr, const glm::vec3& toward_sun = glm::vec3(0.5f, 0.4f, 0.8f)) {
    Material m{glm::vec4(0.8f, 0.8f, 0.8f, 1.0f), 0u};
    if (pbr) m.pbr = PbrParams{0.0f, roughness};
    RenderScene scene = base_scene(m, toward_sun);
    add_uv_sphere(scene, 64, 32);
    return scene;
}

}  // namespace

// MB11 -- highlight aliasing, MEASURED (Test/Docs set the literal from this). A per-pixel lobe is point-sampled once a pixel; the tighter the lobe the more it shimmers. The sphere at 64 px against its 4x4
// supersample, for roughness 0.04 (the floor), 0.1, 0.3 and 1.0, and the same sphere without pbr (Gouraud) as the baseline. SPADE_PBR_ALIAS=1 prints the numbers; the assertions are the limits this tree
// measured, with their margin named in the comment beside each.
TEST(RenderPbrRaster, MB11MeasureTheHighlightsAliasingAgainstA4x4Supersample) {
    const bool print = env_set("SPADE_PBR_ALIAS");
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 2.6f));
    constexpr uint32_t kS = 64;
    // three suns, so the highlight lands in three places on the sphere (the centre, off to the upper right, near the rim)
    for (const glm::vec3 sun : {glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.5f, 0.4f, 0.8f), glm::vec3(0.9f, 0.2f, 0.4f)}) {
        const AliasNumbers base = alias_of(shiny_sphere_scene(1.0f, false, sun), cam, kS);
        if (print) std::printf("PBR alias sun (%.1f %.1f %.1f) gouraud baseline: pixels %d mean %.2f share16 %.4f worst %.1f\n", sun.x, sun.y, sun.z, base.pixels, base.mean_err, base.share_16, base.worst);
        for (const float r : {0.04f, 0.1f, 0.3f, 1.0f}) {
            const AliasNumbers a = alias_of(shiny_sphere_scene(r, true, sun), cam, kS);
            if (print) std::printf("PBR alias sun (%.1f %.1f %.1f) roughness %.2f: pixels %d mean %.2f share16 %.4f worst %.1f\n", sun.x, sun.y, sun.z, r, a.pixels, a.mean_err, a.share_16, a.worst);
            EXPECT_GT(a.pixels, 1000);
            // measured on this tree (release, 64 px sphere, 3 suns x 4 roughnesses): mean error at most 0.33 levels, no pixel off by 16 or more, worst 11.9 (roughness 0.04, sun 0.5 0.4 0.8); Gouraud baseline worst 3.7.
            // The literals are Test/Docs' (MB11): mean under 0.5, none at 16, worst under 14.
            EXPECT_LT(a.mean_err, 0.5);
            EXPECT_EQ(a.share_16, 0.0);
            EXPECT_LT(a.worst, 14.0);
        }
    }
}

// MB11, the rest: the roughness-0.04 frame rendered twice is byte-equal, and the shading's float output is finite and non-negative at every pixel of the sphere's frame (the lobe at the floor is the sharpest thing
// the model makes).
TEST(RenderPbrRaster, MB11TheSharpestLobeRendersTwiceToTheSameBytesAndTheShadingIsFiniteOverTheFrame) {
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 2.6f));
    const RenderScene scene = shiny_sphere_scene(0.04f, true);
    EXPECT_EQ(draw_n(scene, cam, 64), draw_n(scene, cam, 64));
    const glm::vec3 eye(0.0f, 0.0f, 2.6f);
    const double t = std::tan(static_cast<double>(cam.fov_y_radians) * 0.5);
    int covered = 0;
    for (uint32_t y = 0; y < 64; ++y) {
        for (uint32_t x = 0; x < 64; ++x) {
            const glm::dvec3 dir = glm::normalize(glm::dvec3((2.0 * (x + 0.5) / 64.0 - 1.0) * t, (1.0 - 2.0 * (y + 0.5) / 64.0) * t, -1.0));
            const glm::dvec3 o(eye);
            const double bq = glm::dot(o, dir), disc = bq * bq - (glm::dot(o, o) - 1.0);
            if (disc < 0.0) continue;
            const glm::dvec3 hit = o + dir * (-bq - std::sqrt(disc));
            const spade::render::PbrShaded px = spade::render::shade_pixel_pbr(glm::vec3(0.8f), PbrParams{0.0f, 0.04f}, scene.lighting, glm::vec3(hit), glm::vec3(glm::normalize(o - hit)));
            const glm::vec3 c = px.combined();
            for (int k = 0; k < 3; ++k) {
                EXPECT_TRUE(std::isfinite(c[k]) && c[k] >= 0.0f) << "pixel " << x << "," << y << " channel " << k;
                EXPECT_TRUE(std::isfinite(px.specular_sun[k]) && px.specular_sun[k] >= 0.0f);
            }
            ++covered;
        }
    }
    EXPECT_GT(covered, 1000);
}

// MB12 -- the cost, NAMED. The same 512 px sphere frame with and without pbr, median of 5 renders each; SPADE_PBR_COST=1 prints both and the ratio. Nothing is asserted (a wall-clock limit is a flaky test);
// the number goes in the status record with the machine.
TEST(RenderPbrRaster, MB12NameThePerPixelCostOfPbrAgainstGouraud) {
    if (!env_set("SPADE_PBR_COST")) GTEST_SKIP() << "set SPADE_PBR_COST=1 to print the cost";
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 3.0f));
    const auto median_ms = [&](const RenderScene& scene) {
        std::vector<double> t;
        for (int i = 0; i < 5; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto f = draw_n(scene, cam, 512);
            const auto t1 = std::chrono::steady_clock::now();
            (void)f;
            t.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        }
        std::sort(t.begin(), t.end());
        return t[2];
    };
    const double plain = median_ms(shiny_sphere_scene(0.3f, false)), pbr = median_ms(shiny_sphere_scene(0.3f, true));
    std::printf("PBR cost: gouraud %.2f ms, pbr %.2f ms, ratio %.2f\n", plain, pbr, pbr / plain);
}


// ===========================================================================================================================================================================================
// Test/Docs' read of 8e25b74f (the lead's items 1, 3, 4, 5): the sensor refuses what the raster refuses; the shadow on the raster; grid and haze after the shading; one function through three paths.
// ===========================================================================================================================================================================================

namespace {

[[nodiscard]] RenderScene sensor_wall_scene() {
    RenderScene scene;
    scene.materials.resize(1);
    scene.materials[0].base_color = glm::vec4(0.8f, 0.7f, 0.5f, 1.0f);
    scene.lighting.sun_direction = glm::normalize(glm::vec3(0.3f, 0.2f, -1.0f));
    scene.lighting.sun_color = glm::vec3(1.0f);
    scene.lighting.sun_intensity = 0.6f;
    scene.lighting.ambient_color = glm::vec3(0.1f);
    spade::render::MeshData m;
    m.positions = {{-3.0f, -3.0f, 5.0f}, {3.0f, -3.0f, 5.0f}, {3.0f, 3.0f, 5.0f}, {-3.0f, 3.0f, 5.0f}};
    m.normals = {{0, 0, -1}, {0, 0, -1}, {0, 0, -1}, {0, 0, -1}};
    m.indices = {0, 2, 1, 0, 3, 2};
    m.submesh_first_index = {0};
    m.submesh_index_count = {6};
    m.submesh_material = {0};
    scene.meshes.push_back(m);
    spade::render::DrawItem d;
    d.mesh_index = 0;
    scene.statics.push_back(d);
    return scene;
}

[[nodiscard]] spade::render::CameraFrameDesc sensor_desc() {
    spade::render::LensSpec lens;
    lens.kind = spade::render::kLensPinhole;
    lens.width = 16;
    lens.height = 12;
    lens.fx = lens.fy = 12.0;
    lens.cx = 8.0;
    lens.cy = 6.0;
    spade::render::CameraFrameDesc d;
    d.lens = lens;
    d.position = glm::dvec3(0.0);
    d.camera_to_world = glm::dmat3(1.0);
    d.channels = spade::render::kChannelImage | spade::render::kChannelInstanceId;
    return d;
}

[[nodiscard]] spade::Result<spade::render::CameraFrame> sensor_frame(const RenderScene& scene) {
    auto rays = spade::render::RayScene::build(scene);
    EXPECT_TRUE(rays.has_value()) << (rays ? "" : rays.error().context);
    if (!rays) return std::unexpected(rays.error());
    return spade::render::render_camera_frame(scene, *rays, sensor_desc());
}

}  // namespace

// The sensor refuses a pattern kind the renderers do not have by name, as render() does (a kind past carbon here; before slice D the same test held carbon, kind 5), naming the material and the kind, and writes no
// frame. (It passed before the sensor validated: the sensor drew such a material as if it had no pattern.)
TEST(RenderPbrRaster, TheCameraSensorRefusesAKindPastCarbonByNameAndWritesNoFrame) {
    RenderScene scene = sensor_wall_scene();
    spade::render::SurfacePattern past;
    past.kind = static_cast<spade::render::PatternKind>(6);
    scene.materials[0].pattern = past;
    const auto frame = sensor_frame(scene);
    ASSERT_FALSE(frame.has_value()) << "a kind past carbon is refused by the sensor, not drawn";
    EXPECT_NE(frame.error().context.find("materials[0].pattern"), std::string::npos) << frame.error().context;
    EXPECT_NE(frame.error().context.find("kind 6"), std::string::npos) << frame.error().context;
}

// A camera frame draws a carbon material: the wall's image shows both tones (a 0.5 m tow, point sampled) and equals the same wall with the pattern set to the one function pattern_albedo at each pixel's hit.
TEST(RenderPbrRaster, TheCameraSensorDrawsACarbonMaterialsTwoTones) {
    RenderScene scene = sensor_wall_scene();
    spade::render::SurfacePattern carbon;
    carbon.kind = spade::render::PatternKind::carbon;
    carbon.colour_a = glm::vec3(1.0f, 0.0f, 0.0f);
    carbon.colour_b = glm::vec3(0.0f, 0.0f, 1.0f);
    carbon.scale_m = 0.5f;
    scene.materials[0].pattern = carbon;
    scene.materials[0].base_color = glm::vec4(1.0f);
    const auto frame = sensor_frame(scene);
    ASSERT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
    const uint32_t w = sensor_desc().lens.width, h = sensor_desc().lens.height;
    int red = 0, blue = 0;
    for (uint32_t j = 0; j < h; ++j) {
        for (uint32_t i = 0; i < w; ++i) {
            const int r = frame->image[(0 * h + j) * w + i], b = frame->image[(2 * h + j) * w + i];
            if (r > 2 * b + 40) ++red;
            if (b > 2 * r + 40) ++blue;
        }
    }
    EXPECT_GT(red, 10) << "colour_a tows show in the camera frame";
    EXPECT_GT(blue, 10) << "colour_b tows show in the camera frame";
}

// A pbr the renderers cannot use is refused by the sensor by name too, as render() refuses it (the sensor took *material.pbr as it was).
TEST(RenderPbrRaster, TheCameraSensorRefusesAPbrOutOfRangeByName) {
    for (const PbrParams bad : {PbrParams{-0.1f, 0.5f}, PbrParams{1.1f, 0.5f}, PbrParams{0.5f, 0.039f}, PbrParams{0.5f, 1.001f}, PbrParams{std::nanf(""), 0.5f}, PbrParams{0.5f, std::nanf("")}}) {
        RenderScene scene = sensor_wall_scene();
        scene.materials[0].pbr = bad;
        const auto frame = sensor_frame(scene);
        ASSERT_FALSE(frame.has_value()) << bad.metallic << " " << bad.roughness;
        EXPECT_NE(frame.error().context.find("materials[0].pbr"), std::string::npos) << frame.error().context;
    }
    RenderScene good = sensor_wall_scene();
    good.materials[0].pbr = PbrParams{0.5f, 0.5f};
    EXPECT_TRUE(sensor_frame(good).has_value()) << "an in-range pbr draws";
}

namespace {

[[nodiscard]] std::vector<uint8_t> draw_with(const RenderScene& scene, const Camera& cam, bool shadows, bool grid, float haze) {
    std::vector<uint8_t> px(static_cast<size_t>(kSide) * kSide * 4u, 0u);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = kSide, .height = kSide, .stride = kSide * 4u};
    RenderOptions o;
    o.overlays = false;
    o.shadows = shadows;
    o.ground_grid = grid;
    o.horizon_blend_strength = haze;
    const auto r = spade::render::render(scene, cam, o, target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return px;
}

// The ray of pixel (x, y) of a kSide x kSide frame, in the camera's world frame, in double.
[[nodiscard]] glm::dvec3 pixel_ray(const Camera& cam, uint32_t x, uint32_t y) {
    const glm::dquat q(static_cast<double>(cam.orientation.w), static_cast<double>(cam.orientation.x), static_cast<double>(cam.orientation.y), static_cast<double>(cam.orientation.z));
    const double t = std::tan(static_cast<double>(cam.fov_y_radians) * 0.5);
    return glm::normalize(q * glm::dvec3((2.0 * (x + 0.5) / kSide - 1.0) * t, (1.0 - 2.0 * (y + 0.5) / kSide) * t, -1.0));
}

[[nodiscard]] int channel_of(const std::vector<uint8_t>& f, uint32_t x, uint32_t y, int c) {  // c 0 = r, 1 = g, 2 = b
    return f[(static_cast<size_t>(y) * kSide + x) * 4u + static_cast<size_t>(2 - c)];
}

[[nodiscard]] spade::render::PbrShaded ground_shade(const RenderScene& scene, const PbrParams& params, const glm::vec3& base, const glm::dvec3& dir) {
    return spade::render::shade_pixel_pbr(base, params, scene.lighting, glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(-dir));
}

[[nodiscard]] spade::render::MeshData box_mesh(float h) {
    spade::render::MeshData m;
    for (int a = 0; a < 3; ++a) {
        for (const float s : {1.0f, -1.0f}) {
            glm::vec3 n(0.0f), u(0.0f), v(0.0f);
            n[a] = s;
            u[(a + 1) % 3] = 1.0f;
            v[(a + 2) % 3] = 1.0f;
            const uint32_t base = static_cast<uint32_t>(m.positions.size());
            for (const glm::vec3& p : {n * h + (-u - v) * h, n * h + (u - v) * h, n * h + (u + v) * h, n * h + (-u + v) * h}) {
                m.positions.push_back(p);
                m.normals.push_back(n);
            }
            if (s > 0.0f) m.indices.insert(m.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
            else m.indices.insert(m.indices.end(), {base, base + 2, base + 1, base, base + 3, base + 2});
        }
    }
    m.submesh_first_index = {0};
    m.submesh_index_count = {static_cast<uint32_t>(m.indices.size())};
    m.submesh_material = {0};
    return m;
}

[[nodiscard]] Camera ground_camera(float height, float pitch_rad) {
    Camera cam;
    cam.position = glm::vec3(0.0f, height, 0.0f);
    cam.orientation = glm::angleAxis(-pitch_rad, glm::vec3(1.0f, 0.0f, 0.0f));
    return cam;
}

}  // namespace

// MB8 -- the shadow on the RASTER, shadows ON. A glossy dielectric ground, a low sun placed so the mirror lobe falls in the frame, a box floating above it casting a shadow. The pixels the shadow does not touch are
// byte-equal to the shadows-off frame and equal the model's whole shading. Every pixel it changes lies between the whole shading and the shadow's floor (the map's edge is soft, so a penumbra pixel is part way), and a
// FULLY shadowed pixel (the shadow's floor, within 1 level) is the unshadowed pixel's ambient diffuse plus its sky reflection and nothing else: the sun's diffuse and the sun's specular both gone. At least 20 pixels
// are fully shadowed, and at least one of them had real specular (over 10 levels) that the shadow removed.
TEST(RenderPbrRaster, MB8AShadowRemovesTheSunsDiffuseAndSpecularAndKeepsTheAmbientAndTheReflection) {
    const PbrParams params{0.0f, 0.3f};
    const glm::vec3 base(0.6f);
    Material m{glm::vec4(base, 1.0f), 0u};
    m.pbr = params;
    RenderScene scene = base_scene(m, glm::vec3(0.1f, 0.6f, -0.8f));
    scene.lighting.ambient_color = glm::vec3(0.2f);
    scene.lighting.sky_zenith = glm::vec3(0.2f, 0.3f, 0.6f);
    scene.lighting.sky_horizon = glm::vec3(0.6f, 0.7f, 0.9f);
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-8.0f, -1.0f, -16.0f), .max = glm::vec3(8.0f, 6.0f, 6.0f)};
    scene.ground_planes.push_back(spade::render::GroundPlane{.normal = glm::vec3(0.0f, 1.0f, 0.0f), .offset = 0.0f, .material = 0});
    scene.has_ground = true;
    scene.meshes.push_back(box_mesh(1.5f));
    spade::render::DrawItem box;
    box.mesh_index = 0;
    // The camera looks down -z; the sun is behind the scene (so the mirror lobe is in view), which throws a box's shadow toward the camera: a box at z = -12, 3 m up, shades the ground around z = -8.
    box.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(0.5f, 3.0f, -12.0f));
    scene.statics.push_back(box);
    const auto map = spade::render::build_static_shadow_map(scene);
    ASSERT_TRUE(map.has_value()) << (map ? "" : map.error().context);
    scene.static_shadow = *map;

    const Camera cam = ground_camera(6.0f, 0.6435f);  // eye 6 m up, looking down toward 8 m ahead
    const auto lit = draw_with(scene, cam, false, false, 0.0f), shadowed = draw_with(scene, cam, true, false, 0.0f);
    int changed = 0, fully = 0, strong_specular = 0;
    for (uint32_t y = 0; y < kSide; ++y) {
        for (uint32_t x = 0; x < kSide; ++x) {
            const glm::dvec3 dir = pixel_ray(cam, x, y);
            if (dir.y > -0.05) continue;
            const glm::dvec3 hit = glm::dvec3(cam.position) + dir * (6.0 / -dir.y);
            if (std::abs(hit.x) > 7.0 || hit.z < -15.0 || hit.z > 5.0) continue;
            {
                // a pixel the box covers shows the box, not the ground: the ray against the box's slabs (centre 0.5, 3, -12, half 1.5) before it reaches the ground
                const glm::dvec3 lo(-1.0, 1.5, -13.5), hi(2.0, 4.5, -10.5), o(cam.position);
                double t0 = 0.0, t1 = 6.0 / -dir.y;
                bool covered = true;
                for (int a = 0; a < 3 && covered; ++a) {
                    if (std::abs(dir[a]) < 1.0e-12) {
                        covered = o[a] >= lo[a] && o[a] <= hi[a];
                        continue;
                    }
                    double ta = (lo[a] - o[a]) / dir[a], tb = (hi[a] - o[a]) / dir[a];
                    if (ta > tb) std::swap(ta, tb);
                    t0 = std::max(t0, ta);
                    t1 = std::min(t1, tb);
                    covered = t0 <= t1;
                }
                if (covered) continue;
            }
            // the box itself is also drawn: only pixels the box does not cover (the ground ray's own hit is below the box's underside) are compared
            bool differs = false;
            for (int c = 0; c < 3; ++c) differs = differs || channel_of(lit, x, y, c) != channel_of(shadowed, x, y, c);
            const spade::render::PbrShaded shaded = ground_shade(scene, params, base, dir);
            const glm::vec3 want_lit = glm::clamp(shaded.combined(), 0.0f, 1.0f) * 255.0f;
            const glm::vec3 want_shadow = glm::clamp(shaded.diffuse - shaded.diffuse_sun + shaded.reflection, 0.0f, 1.0f) * 255.0f;  // the ambient diffuse and the reflection: no sun
            bool full = true;
            for (int c = 0; c < 3; ++c) {
                const int got_lit = channel_of(lit, x, y, c), got_sh = channel_of(shadowed, x, y, c);
                const int ws = static_cast<int>(std::lround(want_shadow[c])), wl = static_cast<int>(std::lround(want_lit[c]));
                if (!differs) {
                    EXPECT_EQ(got_lit, got_sh) << "outside the shadow the frames are the same, pixel " << x << "," << y;
                    EXPECT_LE(std::abs(got_sh - wl), 1) << "outside the shadow the pixel " << x << "," << y << " channel " << c << " is the model's whole shading, within 1 level";
                } else {
                    EXPECT_GE(got_sh, std::min(ws, wl) - 1) << "pixel " << x << "," << y << " channel " << c << ": a shadow only darkens, never below the shadow's floor";
                    EXPECT_LE(got_sh, std::max(ws, wl) + 1) << "pixel " << x << "," << y << " channel " << c;
                    EXPECT_LE(std::abs(got_lit - wl), 1) << "the lit pixel " << x << "," << y << " channel " << c << " is the whole shading";
                    if (std::abs(got_sh - ws) > 1) full = false;
                }
            }
            if (differs) {
                ++changed;
                if (full) {
                    ++fully;
                    if (shaded.specular_sun.x * 255.0f > 10.0f) ++strong_specular;
                }
            }
        }
    }
    EXPECT_GT(changed, 20) << "the box's shadow must reach the frame";
    EXPECT_GT(fully, 20) << "at least 20 pixels are fully shadowed (the shadow's floor within 1 level), of " << changed << " changed";
    EXPECT_GT(strong_specular, 0) << "at least one fully shadowed pixel lost a real specular highlight";
}

// MB10 (grid and haze) -- they act AFTER the shading. A pbr ground under a bright sky, the horizon in view: with the grid alone, every pixel it changes moves toward the grid colour (between the plain pixel and 90 within
// 1 level) and some do change; with the haze alone, every ground channel lies between the plain pixel and the sky behind it, and the farthest ground row has closed at least half its gap to the sky; with both, the
// near rows still show the grid lines (they differ from the haze-only frame).
TEST(RenderPbrRaster, MB10TheGridAndTheHazeActAfterThePbrShading) {
    const PbrParams params{0.0f, 0.4f};
    Material m{glm::vec4(0.6f, 0.6f, 0.6f, 1.0f), 0u};
    m.pbr = params;
    RenderScene scene = base_scene(m, glm::vec3(0.1f, 0.6f, -0.8f));
    scene.lighting.sky_zenith = glm::vec3(0.2f, 0.3f, 0.6f);
    scene.lighting.sky_horizon = glm::vec3(0.6f, 0.7f, 0.9f);
    scene.ground_planes.push_back(spade::render::GroundPlane{.normal = glm::vec3(0.0f, 1.0f, 0.0f), .offset = 0.0f, .material = 0});
    scene.has_ground = true;
    const Camera cam = ground_camera(3.0f, 0.35f);
    const auto plain = draw_with(scene, cam, false, false, 0.0f);
    const auto grid = draw_with(scene, cam, false, true, 0.0f);
    const auto haze = draw_with(scene, cam, false, false, 1.0f);
    const auto both = draw_with(scene, cam, false, true, 1.0f);
    const int grid_byte = static_cast<int>(spade::render::to_byte(0.353f));
    const auto between = [](int v, int a, int b) { return v >= std::min(a, b) - 1 && v <= std::max(a, b) + 1; };
    int grid_changed = 0, near_rows_grid_in_both = 0;
    uint32_t far_row = kSide;
    for (uint32_t y = 0; y < kSide; ++y) {
        for (uint32_t x = 0; x < kSide; ++x) {
            const glm::dvec3 dir = pixel_ray(cam, x, y);
            if (dir.y > -0.002) continue;
            far_row = std::min(far_row, y);
            const glm::vec3 sky = glm::clamp(spade::render::sky_gradient_color(scene.lighting, glm::vec3(dir)), 0.0f, 1.0f) * 255.0f;
            for (int c = 0; c < 3; ++c) {
                const int p = channel_of(plain, x, y, c);
                EXPECT_TRUE(between(channel_of(grid, x, y, c), p, grid_byte)) << "grid pixel " << x << "," << y << " channel " << c;
                EXPECT_TRUE(between(channel_of(haze, x, y, c), p, static_cast<int>(std::lround(sky[c])))) << "haze pixel " << x << "," << y << " channel " << c;
                if (channel_of(grid, x, y, c) != p) ++grid_changed;
                if (y > kSide - 12 && channel_of(both, x, y, c) != channel_of(haze, x, y, c)) ++near_rows_grid_in_both;
            }
        }
    }
    EXPECT_GT(grid_changed, 30) << "the grid draws lines on the pbr ground";
    EXPECT_GT(near_rows_grid_in_both, 10) << "with the haze on, the near rows still show the grid";
    ASSERT_LT(far_row, kSide);
    // the farthest ground row: the haze has closed at least half of the gap to the sky
    const uint32_t xm = kSide / 2;
    const glm::dvec3 dir = pixel_ray(cam, xm, far_row);
    const glm::vec3 sky = glm::clamp(spade::render::sky_gradient_color(scene.lighting, glm::vec3(dir)), 0.0f, 1.0f) * 255.0f;
    double gap_plain = 0.0, gap_haze = 0.0;
    for (int c = 0; c < 3; ++c) {
        gap_plain += std::abs(channel_of(plain, xm, far_row, c) - sky[c]);
        gap_haze += std::abs(channel_of(haze, xm, far_row, c) - sky[c]);
    }
    EXPECT_LT(gap_haze, 0.5 * gap_plain) << "far pixels converge to the haze colour: the gap to the sky " << gap_plain << " -> " << gap_haze;
}

// MB14 -- one function through three paths. One material, one eye, one sun, one flat floor at y = 0 drawn three ways: as a mesh quad, as the analytic ground, as the top face of a marched slab. Every sampled pixel of
// each equals shade_pixel_pbr at that pixel's own ray (within 1 level), so the three paths are equal to the function and so to each other.
TEST(RenderPbrRaster, MB14TheMeshTheAnalyticGroundAndAMarchedSlabAreAllTheOneFunction) {
    const PbrParams params{0.3f, 0.35f};
    const glm::vec3 base(0.7f, 0.5f, 0.3f);
    Material m{glm::vec4(base, 1.0f), 0u};
    m.pbr = params;
    const glm::vec3 toward_sun(0.1f, 0.6f, -0.8f);
    const Camera cam = ground_camera(3.0f, 0.6f);

    RenderScene mesh = base_scene(m, toward_sun);
    mesh.lighting.sky_zenith = glm::vec3(0.2f, 0.3f, 0.6f);
    mesh.lighting.sky_horizon = glm::vec3(0.6f, 0.7f, 0.9f);
    {
        spade::render::MeshData q;
        constexpr float h = 30.0f;
        q.positions = {{-h, 0.0f, -h}, {-h, 0.0f, h}, {h, 0.0f, h}, {h, 0.0f, -h}};
        q.normals = {{0, 1, 0}, {0, 1, 0}, {0, 1, 0}, {0, 1, 0}};
        q.indices = {0, 1, 2, 0, 2, 3};
        q.submesh_first_index = {0};
        q.submesh_index_count = {6};
        q.submesh_material = {0};
        mesh.meshes.push_back(q);
        spade::render::DrawItem d;
        d.mesh_index = 0;
        mesh.statics.push_back(d);
    }
    RenderScene ground = base_scene(m, toward_sun);
    ground.lighting = mesh.lighting;
    ground.ground_planes.push_back(spade::render::GroundPlane{.normal = glm::vec3(0.0f, 1.0f, 0.0f), .offset = 0.0f, .material = 0});
    ground.has_ground = true;

    spade::WorldBuilder b;
    b.name("pbr-slab").capacities(spade::Capacities{.bodies = 1, .force_elements = 1, .sensors = 1, .contacts = 1});
    b.box(glm::vec3(30.0f, 1.0f, 30.0f), spade::SdfPose{.position = {0.0f, -1.0f, 0.0f}}).box(glm::vec3(0.1f), spade::SdfPose{.position = {80.0f, 0.0f, 0.0f}}).subtract();
    const auto world = b.build();
    ASSERT_TRUE(world) << (world ? "" : world.error().context);
    auto made = spade::render::scene_from_world(*world, {});
    ASSERT_TRUE(made) << (made ? "" : made.error().context);
    RenderScene slab = std::move(*made);
    ASSERT_EQ(slab.csg_subtrees.size(), 1u);
    slab.meshes[slab.statics[0].mesh_index].indices.clear();
    slab.materials[0] = m;
    slab.lighting = mesh.lighting;
    slab.bounds = mesh.bounds;

    int checked = 0;
    for (const auto& [name, scene] : {std::pair<const char*, const RenderScene*>{"mesh", &mesh}, {"ground", &ground}, {"slab", &slab}}) {
        const auto f = draw_with(*scene, cam, false, false, 0.0f);
        for (const auto& [px, py] : {std::pair<uint32_t, uint32_t>{48, 60}, {30, 70}, {70, 80}, {48, 90}, {20, 85}, {80, 66}}) {
            const glm::dvec3 dir = pixel_ray(cam, px, py);
            ASSERT_LT(dir.y, -0.2) << "the sample is on the floor";
            const spade::render::PbrShaded shaded = ground_shade(*scene, params, base, dir);
            const glm::vec3 want = glm::clamp(shaded.combined(), 0.0f, 1.0f) * 255.0f;
            for (int c = 0; c < 3; ++c) {
                EXPECT_LE(std::abs(channel_of(f, px, py, c) - static_cast<int>(std::lround(want[c]))), 1) << name << " pixel " << px << "," << py << " channel " << c;
            }
            ++checked;
        }
    }
    EXPECT_EQ(checked, 18);
}

// MD4 -- a PATTERNED PBR material (pbr + a checker of 2 m cells in red and blue) on the raster and the sensor: every pixel well inside a cell takes that cell's colour as the albedo of shade_pixel_pbr, on the
// analytic ground, on a mesh floor and in a camera frame. The reference is the model's own function at the cell's colour (pixels within 0.4 m of a cell edge, or farther than 12 m, are left out: the pixel's
// footprint smooths the edge there).
TEST(RenderPbrRaster, MD4APatternedPbrMaterialTakesThePatternAsItsAlbedoOnTheGroundTheMeshAndTheSensor) {
    spade::render::SurfacePattern checker;
    checker.kind = spade::render::PatternKind::checker;
    checker.colour_a = glm::vec3(0.9f, 0.1f, 0.1f);
    checker.colour_b = glm::vec3(0.1f, 0.2f, 0.9f);
    checker.scale_m = 2.0f;
    const PbrParams params{0.0f, 0.4f};
    Material m{glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), 0u};
    m.pbr = params;
    m.pattern = checker;
    const glm::vec3 toward_sun(0.1f, 0.6f, -0.8f);
    const Camera cam = ground_camera(3.0f, 0.6f);
    const auto cell_colour = [&](double x, double z) {  // the hard checker at y = 0: the x and z waves' product picks the tone
        const int cx = static_cast<int>(std::floor(x / 2.0 + 1.0e-3)), cz = static_cast<int>(std::floor(z / 2.0 + 1.0e-3));
        return ((cx + cz) & 1) == 0 ? checker.colour_a : checker.colour_b;
    };
    const auto near_edge = [&](double x, double z) {
        const double fx = x / 2.0 - std::floor(x / 2.0), fz = z / 2.0 - std::floor(z / 2.0);
        return fx * 2.0 < 0.4 || (1.0 - fx) * 2.0 < 0.4 || fz * 2.0 < 0.4 || (1.0 - fz) * 2.0 < 0.4;
    };

    RenderScene ground = base_scene(m, toward_sun);
    ground.lighting.sky_zenith = glm::vec3(0.2f, 0.3f, 0.6f);
    ground.lighting.sky_horizon = glm::vec3(0.6f, 0.7f, 0.9f);
    ground.ground_planes.push_back(spade::render::GroundPlane{.normal = glm::vec3(0.0f, 1.0f, 0.0f), .offset = 0.0f, .material = 0});
    ground.has_ground = true;
    RenderScene mesh = base_scene(m, toward_sun);
    mesh.lighting = ground.lighting;
    {
        spade::render::MeshData q;
        constexpr float h = 30.0f;
        q.positions = {{-h, 0.0f, -h}, {-h, 0.0f, h}, {h, 0.0f, h}, {h, 0.0f, -h}};
        q.normals = {{0, 1, 0}, {0, 1, 0}, {0, 1, 0}, {0, 1, 0}};
        q.indices = {0, 1, 2, 0, 2, 3};
        q.submesh_first_index = {0};
        q.submesh_index_count = {6};
        q.submesh_material = {0};
        mesh.meshes.push_back(q);
        spade::render::DrawItem d;
        d.mesh_index = 0;
        mesh.statics.push_back(d);
    }
    int checked = 0;
    for (const auto& [name, scene] : {std::pair<const char*, const RenderScene*>{"ground", &ground}, {"mesh", &mesh}}) {
        const auto f = draw_with(*scene, cam, false, false, 0.0f);
        int seen_a = 0, seen_b = 0;
        for (uint32_t y = 0; y < kSide; ++y) {
            for (uint32_t x = 0; x < kSide; ++x) {
                const glm::dvec3 dir = pixel_ray(cam, x, y);
                if (dir.y > -0.2) continue;
                const glm::dvec3 hit = glm::dvec3(cam.position) + dir * (3.0 / -dir.y);
                if (glm::length(hit - glm::dvec3(cam.position)) > 12.0 || near_edge(hit.x, hit.z)) continue;
                const glm::vec3 colour = cell_colour(hit.x, hit.z);
                const spade::render::PbrShaded shaded = spade::render::shade_pixel_pbr(colour, params, scene->lighting, glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(-dir));
                const glm::vec3 want = glm::clamp(shaded.combined(), 0.0f, 1.0f) * 255.0f;
                for (int c = 0; c < 3; ++c) EXPECT_LE(std::abs(channel_of(f, x, y, c) - static_cast<int>(std::lround(want[c]))), 1) << name << " pixel " << x << "," << y << " channel " << c;
                (colour == checker.colour_a ? seen_a : seen_b)++;
                ++checked;
            }
        }
        EXPECT_GT(seen_a, 30) << name << ": the first tone's cells were checked";
        EXPECT_GT(seen_b, 30) << name << ": the second tone's cells were checked";
    }
    EXPECT_GT(checked, 400);

    // the sensor: a wall at z = 5.5 facing the camera (cells of 2 m, x and y varying), pbr + the checker, a point sample, within 1 level of the same function at the cell's colour
    RenderScene wall = sensor_wall_scene();
    for (glm::vec3& v : wall.meshes[0].positions) v.z = 5.5f;
    wall.materials[0] = m;
    wall.lighting = ground.lighting;
    wall.lighting.sun_direction = glm::normalize(glm::vec3(0.3f, 0.2f, -1.0f));
    const auto frame = sensor_frame(wall);
    ASSERT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
    const spade::render::CameraFrameDesc d = sensor_desc();
    int sensor_checked = 0;
    for (uint32_t j = 0; j < d.lens.height; ++j) {
        for (uint32_t i = 0; i < d.lens.width; ++i) {
            const glm::dvec3 dir = glm::normalize(d.camera_to_world * spade::render::lens_ray(d.lens, i + 0.5, j + 0.5));
            const glm::dvec3 hit = dir * (5.5 / dir.z);
            if (std::abs(hit.x) > 2.8 || std::abs(hit.y) > 2.8) continue;
            const auto frac_ok = [](double v) { const double f = v / 2.0 - std::floor(v / 2.0); return f * 2.0 > 0.3 && (1.0 - f) * 2.0 > 0.3; };
            if (!frac_ok(hit.x) || !frac_ok(hit.y)) continue;
            const int cx = static_cast<int>(std::floor(hit.x / 2.0)), cy = static_cast<int>(std::floor(hit.y / 2.0)), cz = static_cast<int>(std::floor(5.5 / 2.0));
            const glm::vec3 colour = ((cx + cy + cz) & 1) == 0 ? checker.colour_a : checker.colour_b;  // the 3D checker: the product of three square waves
            const spade::render::PbrShaded shaded = spade::render::shade_pixel_pbr(colour, params, wall.lighting, glm::vec3(0.0f, 0.0f, -1.0f), glm::vec3(-dir));
            const glm::vec3 lin = glm::clamp(shaded.combined(), 0.0f, 1.0f);
            const int ref[3] = {spade::srgb_from_linear(static_cast<double>(lin.x)), spade::srgb_from_linear(static_cast<double>(lin.y)), spade::srgb_from_linear(static_cast<double>(lin.z))};
            for (uint32_t c = 0; c < 3; ++c) EXPECT_LE(std::abs(static_cast<int>(frame->image[(c * d.lens.height + j) * d.lens.width + i]) - ref[c]), 1) << "sensor pixel " << i << "," << j << " channel " << c;
            ++sensor_checked;
        }
    }
    EXPECT_GT(sensor_checked, 20);
}
