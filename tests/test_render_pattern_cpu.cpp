// ---------------------------------------------------------------------------
// test_render_pattern_cpu.cpp -- O168 stage 2: a material's procedural pattern (render/surface_pattern.hpp) drawn by the CPU raster. A lambert material that carries a pattern is lit as a
// white material and takes its albedo from pattern_albedo at each pixel's own WORLD point (perspective-correct, the planar texture's hook, SP-4), with the pixel's world size as the
// footprint that fades a feature smaller than a pixel to the mean. An unlit or emissive material, a material with no pattern or a kind none, and any mode but shaded, draw as before.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/raster_cpu.hpp"
#include "render/raymarch.hpp"
#include "render/scene.hpp"
#include "render/surface_pattern.hpp"
#include "render/target.hpp"

namespace {

using spade::render::Camera;
using spade::render::DrawItem;
using spade::render::Material;
using spade::render::MeshData;
using spade::render::PatternKind;
using spade::render::PixelFormat;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render::RenderTarget;
using spade::render::SurfacePattern;

constexpr uint32_t kW = 160;
constexpr uint32_t kH = 120;

struct Rgb {
    int r, g, b;
};

[[nodiscard]] SurfacePattern checker_of(float scale) {
    SurfacePattern p;
    p.kind = PatternKind::checker;
    p.colour_a = glm::vec3(0.9f, 0.1f, 0.1f);
    p.colour_b = glm::vec3(0.1f, 0.2f, 0.9f);
    p.scale_m = scale;
    return p;
}

// One quad at y = 0 over x, z in [-half, half], facing up, in a lambert (shading 0) material of the given base colour that carries `pattern`.
[[nodiscard]] RenderScene quad_scene(float half, glm::vec4 base, std::optional<SurfacePattern> pattern, uint32_t shading = 0u) {
    RenderScene scene;
    Material m{base, shading};
    m.pattern = pattern;
    scene.materials = {m};
    scene.bounds = {glm::vec3(-500.0f, -5.0f, -500.0f), glm::vec3(500.0f, 50.0f, 500.0f)};
    MeshData mesh;
    mesh.positions = {glm::vec3(-half, 0.0f, -half), glm::vec3(-half, 0.0f, half), glm::vec3(half, 0.0f, -half), glm::vec3(half, 0.0f, half)};
    mesh.normals.assign(4, glm::vec3(0.0f, 1.0f, 0.0f));
    mesh.indices = {0, 1, 2, 2, 1, 3};
    scene.meshes.push_back(std::move(mesh));
    scene.statics.push_back(DrawItem{.mesh_index = 0, .local_to_world = glm::mat4(1.0f)});
    return scene;
}

[[nodiscard]] Camera camera_over(float height) {
    Camera camera;
    camera.position = glm::vec3(0.0f, height, 0.0f);
    camera.orientation = glm::angleAxis(-1.5707963267948966f, glm::vec3(1.0f, 0.0f, 0.0f));  // straight down, north (z = -north) up the frame
    return camera;
}

[[nodiscard]] std::vector<Rgb> frame_of(const RenderScene& scene, const Camera& camera, spade::Result<void>* result = nullptr) {
    std::vector<uint8_t> storage(static_cast<size_t>(kW) * kH * 4u, 0u);
    RenderTarget target{.pixels = std::span<uint8_t>(storage), .width = kW, .height = kH, .stride = kW * 4u, .format = PixelFormat::bgrx8};
    RenderOptions options;
    options.overlays = false;
    options.horizon_blend_strength = 0.0f;  // the haze is position dependent and acts after the colour; these frames compare colours
    const spade::Result<void> drew = spade::render::render(scene, camera, options, target);
    if (result != nullptr) {
        *result = drew;
    } else if (!drew) {
        ADD_FAILURE() << "render() failed: " << drew.error().context;
        return {};
    }
    std::vector<Rgb> out(static_cast<size_t>(kW) * kH);
    for (size_t p = 0; p < out.size(); ++p) out[p] = Rgb{storage[p * 4u + 2u], storage[p * 4u + 1u], storage[p * 4u]};
    return out;
}

[[nodiscard]] int worst_diff(const std::vector<Rgb>& a, const std::vector<Rgb>& b) {
    int worst = 0;
    for (size_t p = 0; p < a.size() && p < b.size(); ++p) worst = std::max({worst, std::abs(a[p].r - b[p].r), std::abs(a[p].g - b[p].g), std::abs(a[p].b - b[p].b)});
    return worst;
}

TEST(RenderPatternCpu, ACheckerOnAQuadPutsEachSquaresAlbedoUnderTheLightingAtItsOwnWorldPoint) {
    // Straight down from 20 m, about 5.196 px a metre round the centre (80, 60), north (-z) up the frame; squares of 5 m: the quadrant centres (+-2.5, +-2.5) are 13 px off the centre.
    const SurfacePattern checker = checker_of(5.0f);
    const RenderScene scene = quad_scene(10.0f, glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), checker);
    const RenderScene grey = quad_scene(10.0f, glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), std::nullopt);
    const Camera camera = camera_over(20.0f);
    const std::vector<Rgb> frame = frame_of(scene, camera);
    const std::vector<Rgb> light = frame_of(grey, camera);  // 0.5 x the lighting: the patterned pixel is albedo x lighting = albedo x 2 x this
    ASSERT_EQ(frame.size(), static_cast<size_t>(kW) * kH);
    int seen_a = 0, seen_b = 0;
    for (const int dx : {-13, 13}) {
        for (const int dy : {-13, 13}) {
            const int x = 80 + dx, y = 60 + dy;
            const glm::vec3 world(static_cast<float>(dx) / 5.196f, 0.0f, static_cast<float>(dy) / 5.196f);
            const glm::vec3 albedo = spade::render::pattern_albedo(checker, world, 0.0f);
            const size_t i = static_cast<size_t>(y) * kW + static_cast<size_t>(x);
            const auto want = [&](float a, int lit) { return std::min(255, static_cast<int>(std::lround(a * 2.0f * static_cast<float>(lit)))); };
            EXPECT_NEAR(frame[i].r, want(albedo.x, light[i].r), 4.0f) << dx << "," << dy;
            EXPECT_NEAR(frame[i].g, want(albedo.y, light[i].g), 4.0f) << dx << "," << dy;
            EXPECT_NEAR(frame[i].b, want(albedo.z, light[i].b), 4.0f) << dx << "," << dy;
            (albedo.x > 0.5f ? seen_a : seen_b) += 1;
        }
    }
    EXPECT_EQ(seen_a, 2) << "two of the four squares are colour_a";
    EXPECT_EQ(seen_b, 2);
}

TEST(RenderPatternCpu, AnObliqueViewTakesThePatternAtEachPixelsOwnWorldPointNotAnAffineBlend) {
    const float half = 100.0f;
    const SurfacePattern checker = checker_of(8.0f);
    const RenderScene scene = quad_scene(half, glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), checker);
    const RenderScene grey = quad_scene(half, glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), std::nullopt);
    Camera camera;
    camera.position = glm::vec3(0.0f, 3.0f, 60.0f);
    camera.orientation = glm::angleAxis(-0.18f, glm::vec3(1.0f, 0.0f, 0.0f));  // looking a little down, along -z
    const std::vector<Rgb> frame = frame_of(scene, camera);
    const std::vector<Rgb> light = frame_of(grey, camera);
    const spade::render::RayGrid grid = spade::render::ray_grid(camera, kW, kH);
    int checked = 0, bad = 0;
    for (uint32_t y = 48; y < kH; y += 4) {
        for (uint32_t x = 5; x < kW; x += 15) {
            const spade::render::CameraRay ray = spade::render::camera_ray(grid, x, y);
            if (!(ray.dir_world.y < -1e-4f)) continue;
            const float t = -grid.origin.y / ray.dir_world.y;
            const glm::vec3 hit = grid.origin + ray.dir_world * t;
            if (std::fabs(hit.x) > half - 1.0f || std::fabs(hit.z) > half - 1.0f) continue;
            // not within a margin of a square's edge: the raster recovers a pixel's world point a little differently from this ray (about 1% of the distance, the shadow tests' own allowance),
            // so a pixel near an edge may be in the next square on one side and not the other
            const float fx = hit.x / 8.0f - std::floor(hit.x / 8.0f), fz = hit.z / 8.0f - std::floor(hit.z / 8.0f);
            const float margin = 0.04f + 0.02f * t / 8.0f;
            if (fx < margin || fx > 1.0f - margin || fz < margin || fz > 1.0f - margin) continue;
            const glm::vec3 albedo = spade::render::pattern_albedo(checker, hit, 0.0f);
            const size_t i = static_cast<size_t>(y) * kW + x;
            ++checked;
            const auto want = [&](float a, int lit) { return std::min(255, static_cast<int>(std::lround(a * 2.0f * static_cast<float>(lit)))); };
            if (std::abs(frame[i].r - want(albedo.x, light[i].r)) > 6 || std::abs(frame[i].g - want(albedo.y, light[i].g)) > 6 || std::abs(frame[i].b - want(albedo.z, light[i].b)) > 6) { ++bad; ADD_FAILURE() << "px " << x << "," << y << " t=" << t << " hit=" << hit.x << "," << hit.z << " got " << frame[i].r << "," << frame[i].g << "," << frame[i].b << " want " << want(albedo.x, light[i].r) << "," << want(albedo.y, light[i].g) << "," << want(albedo.z, light[i].b); }
        }
    }
    EXPECT_GT(checked, 30);
    EXPECT_EQ(bad, 0) << bad << " of " << checked << " pixels took the pattern at the wrong world point";
}

TEST(RenderPatternCpu, AFineCheckerFadesTowardTheMeanWhereASquareIsSmallerThanAPixel) {
    // Squares of 0.2 m seen from 60 m along the ground: near the frame's foot a pixel is a few cm and the checker is whole; toward the horizon a pixel is metres and the squares are far smaller.
    const SurfacePattern checker = checker_of(0.2f);
    const RenderScene scene = quad_scene(400.0f, glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), checker);
    Camera camera;
    camera.position = glm::vec3(0.0f, 2.0f, 30.0f);
    camera.orientation = glm::angleAxis(-0.30f, glm::vec3(1.0f, 0.0f, 0.0f));
    const std::vector<Rgb> frame = frame_of(scene, camera);
    ASSERT_EQ(frame.size(), static_cast<size_t>(kW) * kH);
    const auto row_spread = [&](uint32_t y) {  // the red channel's standard deviation across the row
        double mean = 0.0;
        for (uint32_t x = 0; x < kW; ++x) mean += frame[static_cast<size_t>(y) * kW + x].r;
        mean /= kW;
        double var = 0.0;
        for (uint32_t x = 0; x < kW; ++x) {
            const double d = frame[static_cast<size_t>(y) * kW + x].r - mean;
            var += d * d;
        }
        return std::sqrt(var / kW);
    };
    // the lowest rows are the nearest ground; a row above the horizon line is sky (skip), the rows just under it are the farthest ground
    double near_spread = 0.0, far_spread = 0.0;
    for (uint32_t y = kH - 6; y < kH; ++y) near_spread += row_spread(y);
    near_spread /= 6.0;
    uint32_t far_row = 0;
    for (uint32_t y = 0; y < kH; ++y) {  // the first row that is ground: its colour differs from the sky's at the left edge
        if (frame[static_cast<size_t>(y) * kW].r != frame[0].r || frame[static_cast<size_t>(y) * kW].b != frame[0].b) {
            far_row = y;
            break;
        }
    }
    ASSERT_GT(far_row, 0u);
    for (uint32_t y = far_row + 2; y < far_row + 8; ++y) far_spread += row_spread(y);
    far_spread /= 6.0;
    EXPECT_GT(near_spread, 20.0) << "close up the checker is whole: its two colours differ by a lot in a row";
    EXPECT_LT(far_spread, 0.25 * near_spread) << "toward the horizon a square is under a pixel: the row is nearly the mean";
}

TEST(RenderPatternCpu, ANoPatternAKindNoneAnUnlitMaterialAndAPatternlessItemDrawAsBefore) {
    const Camera camera = camera_over(20.0f);
    const RenderScene plain = quad_scene(10.0f, glm::vec4(0.8f, 0.5f, 0.2f, 1.0f), std::nullopt);
    const std::vector<Rgb> base = frame_of(plain, camera);
    SurfacePattern none;
    none.kind = PatternKind::none;
    EXPECT_EQ(worst_diff(base, frame_of(quad_scene(10.0f, glm::vec4(0.8f, 0.5f, 0.2f, 1.0f), none), camera)), 0) << "a kind none draws the material's own colour";
    const RenderScene unlit_plain = quad_scene(10.0f, glm::vec4(0.8f, 0.5f, 0.2f, 1.0f), std::nullopt, /*shading=*/1u);
    const RenderScene unlit_pattern = quad_scene(10.0f, glm::vec4(0.8f, 0.5f, 0.2f, 1.0f), checker_of(5.0f), /*shading=*/1u);
    EXPECT_EQ(worst_diff(frame_of(unlit_plain, camera), frame_of(unlit_pattern, camera)), 0) << "an unlit material is left as it is";
    const RenderScene patterned = quad_scene(10.0f, glm::vec4(0.8f, 0.5f, 0.2f, 1.0f), checker_of(5.0f));
    EXPECT_GT(worst_diff(base, frame_of(patterned, camera)), 40) << "the pattern changes a lambert material's frame";
}

TEST(RenderPatternCpu, APatternThatCannotBeDrawnIsRefusedByNameBeforeAnyPixelIsWritten) {
    SurfacePattern bad = checker_of(5.0f);
    bad.scale_m = 0.0f;
    spade::Result<void> r;
    std::vector<uint8_t> storage(static_cast<size_t>(kW) * kH * 4u, 0xABu);
    RenderTarget target{.pixels = std::span<uint8_t>(storage), .width = kW, .height = kH, .stride = kW * 4u, .format = PixelFormat::bgrx8};
    RenderOptions options;
    options.overlays = false;
    r = spade::render::render(quad_scene(10.0f, glm::vec4(0.5f, 0.5f, 0.5f, 1.0f), bad), camera_over(20.0f), options, target);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error().code, spade::Code::invalid_argument);
    EXPECT_NE(r.error().context.find("materials[0]"), std::string::npos) << r.error().context;
    EXPECT_NE(r.error().context.find("scale_m"), std::string::npos) << r.error().context;
    for (const uint8_t b : storage) ASSERT_EQ(b, 0xABu) << "no pixel was written";
}

}  // namespace
