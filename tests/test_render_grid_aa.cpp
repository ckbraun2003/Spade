// test_render_grid_aa.cpp -- a MEASUREMENT of the infinite analytic ground grid's aliasing (BLD-403 "weirdly pixelated"; the world-mode decor plan, section 3). Set SPADE_GRID_AA=1 to run it; it asserts nothing, it prints
// numbers and, with SPADE_GRID_STILLS=<an existing folder>, writes the frames as PPM. Per camera (height over the ground, pitch below the horizon): the pixels the grid touches, the MEAN ABSOLUTE ERROR of the 1x frame
// against a 4 x 4 supersampled reference of the same function (the aliasing, in bytes), the share of pixels off by 16 bytes or more, and the SHIMMER: the mean absolute change when the camera yaws by a quarter of a pixel.
// Without the gate it skips by name, like the other measurements. The bars come from these numbers, not before.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/target.hpp"

namespace {

using spade::render::Camera;
using spade::render::RenderOptions;
using spade::render::RenderScene;

[[nodiscard]] std::string env_text(const char* name) {
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
    const char* v = std::getenv(name);
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
    return v != nullptr ? std::string(v) : std::string();
}

[[nodiscard]] RenderScene ground_scene() {
    RenderScene scene;
    scene.materials = {spade::render::Material{.base_color = glm::vec4(0.75f, 0.75f, 0.75f, 1.0f), .shading = 1u}};
    scene.lighting.sky_zenith = glm::vec3(0.35f, 0.5f, 0.8f);
    scene.lighting.sky_horizon = glm::vec3(0.35f, 0.5f, 0.8f);
    spade::render::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    g.offset = 0.0f;
    g.material = 0;
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-500.0f), .max = glm::vec3(500.0f)};
    return scene;
}

struct Frame {
    uint32_t w = 0, h = 0;
    std::vector<uint8_t> bgrx;
    [[nodiscard]] float luma(uint32_t x, uint32_t y) const {
        const size_t i = (static_cast<size_t>(y) * w + x) * 4u;
        return 0.114f * bgrx[i] + 0.587f * bgrx[i + 1] + 0.299f * bgrx[i + 2];
    }
};

[[nodiscard]] Frame render(const RenderScene& scene, const Camera& cam, uint32_t w, uint32_t h, bool grid) {
    Frame f;
    f.w = w;
    f.h = h;
    f.bgrx.assign(static_cast<size_t>(w) * h * 4u, 0u);
    RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.ground_grid = grid;
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(f.bgrx), .width = w, .height = h, .stride = w * 4u};
    const auto r = spade::render::render(scene, cam, o, target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return f;
}

[[nodiscard]] Camera camera_of(float height_m, float pitch_deg, float yaw_deg) {
    Camera c;
    c.position = glm::vec3(0.0f, height_m, 0.0f);
    const glm::quat yaw = glm::angleAxis(glm::radians(yaw_deg), glm::vec3(0.0f, 1.0f, 0.0f));
    const glm::quat pitch = glm::angleAxis(glm::radians(-pitch_deg), glm::vec3(1.0f, 0.0f, 0.0f));
    c.orientation = yaw * pitch;
    return c;
}

void write_ppm(const std::string& path, const Frame& f) {
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << f.w << " " << f.h << "\n255\n";
    for (size_t p = 0; p < static_cast<size_t>(f.w) * f.h; ++p) {
        const char rgb[3] = {static_cast<char>(f.bgrx[p * 4u + 2u]), static_cast<char>(f.bgrx[p * 4u + 1u]), static_cast<char>(f.bgrx[p * 4u])};
        out.write(rgb, 3);
    }
}

}  // namespace

TEST(RenderGridAa, MeasureTheGroundGridsAliasingAtStills) {
    if (env_text("SPADE_GRID_AA").empty()) GTEST_SKIP() << "a measurement: set SPADE_GRID_AA=1 to run it (SPADE_GRID_STILLS=<folder> also writes the frames)";
    constexpr uint32_t kW = 320, kH = 180, kS = 4;
    const RenderScene scene = ground_scene();
    const float pixel_deg = glm::degrees(Camera{}.fov_y_radians) / static_cast<float>(kH);
    const std::string stills = env_text("SPADE_GRID_STILLS");
    std::printf("[ grid aa ] frame %ux%u, supersample %ux%u, fov_y %.1f deg, one pixel %.4f deg\n", kW, kH, kS, kS, glm::degrees(Camera{}.fov_y_radians), pixel_deg);
    std::printf("[ grid aa ] %8s %6s | %9s %9s %9s %9s\n", "height_m", "pitch", "grid_px", "mae_vs_ss", "off>=16", "shimmer");
    for (const float height : {1.7f, 10.0f, 30.0f, 100.0f, 300.0f}) {
        for (const float pitch : {10.0f, 35.0f, 70.0f}) {
            const Camera cam = camera_of(height, pitch, 0.0f);
            const Frame plain = render(scene, cam, kW, kH, false);
            const Frame gridded = render(scene, cam, kW, kH, true);
            const Frame big = render(scene, cam, kW * kS, kH * kS, true);
            const Frame shifted = render(scene, camera_of(height, pitch, 0.25f * pixel_deg), kW, kH, true);
            double err = 0.0, shimmer = 0.0;
            size_t grid_px = 0, off16 = 0;
            for (uint32_t y = 0; y < kH; ++y) {
                for (uint32_t x = 0; x < kW; ++x) {
                    float ref = 0.0f;
                    for (uint32_t sy = 0; sy < kS; ++sy)
                        for (uint32_t sx = 0; sx < kS; ++sx) ref += big.luma(x * kS + sx, y * kS + sy);
                    ref /= static_cast<float>(kS * kS);
                    const float d = std::abs(gridded.luma(x, y) - ref);
                    err += d;
                    if (d >= 16.0f) ++off16;
                    shimmer += std::abs(gridded.luma(x, y) - shifted.luma(x, y));
                    if (std::abs(gridded.luma(x, y) - plain.luma(x, y)) > 0.5f) ++grid_px;
                }
            }
            const double n = static_cast<double>(kW) * kH;
            std::printf("[ grid aa ] %8.1f %5.0f* | %9zu %9.3f %8.2f%% %9.3f\n", height, pitch, grid_px, err / n, 100.0 * static_cast<double>(off16) / n, shimmer / n);
            if (!stills.empty()) {
                const std::string tag = stills + "/grid_h" + std::to_string(static_cast<int>(height)) + "_p" + std::to_string(static_cast<int>(pitch));
                write_ppm(tag + ".ppm", gridded);
                Frame ss = gridded;  // the supersampled reference, box-filtered to the 1x size
                for (uint32_t y = 0; y < kH; ++y) {
                    for (uint32_t x = 0; x < kW; ++x) {
                        float acc[3] = {0.0f, 0.0f, 0.0f};
                        for (uint32_t sy = 0; sy < kS; ++sy)
                            for (uint32_t sx = 0; sx < kS; ++sx)
                                for (size_t c = 0; c < 3u; ++c) acc[c] += big.bgrx[((static_cast<size_t>(y * kS + sy)) * big.w + x * kS + sx) * 4u + c];
                        for (size_t c = 0; c < 3u; ++c) ss.bgrx[(static_cast<size_t>(y) * kW + x) * 4u + c] = static_cast<uint8_t>(acc[c] / static_cast<float>(kS * kS) + 0.5f);
                    }
                }
                write_ppm(tag + "_ss.ppm", ss);
            }
        }
    }
    SUCCEED();
}
