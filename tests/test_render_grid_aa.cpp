// test_render_grid_aa.cpp -- the infinite analytic ground grid's anti-aliasing (BLD-403 "weirdly pixelated"; the world-mode decor plan, section 3; Test/Docs' bars WG0-WG3 in kat-bars/bars-1-3-draft.md section 3c).
// Per camera (height over the ground x pitch below the horizon, the 15 views below): the pixels the grid touches, the MEAN ABSOLUTE ERROR of the 1x frame against a supersampled reference of the same function (the aliasing, in
// levels of luma), the share of pixels off by 16 levels or more, and the SHIMMER: the mean absolute change when the camera yaws by a quarter of a pixel. The gating tests use a 4 x 4 reference; the measurement (SPADE_GRID_AA=1)
// takes SPADE_GRID_SS (default 4) and, with SPADE_GRID_STILLS=<an existing folder>, writes the frames as PPM.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <span>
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

constexpr uint32_t kW = 320, kH = 180;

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

struct View {
    float height_m, pitch_deg;
};
// The 15 views of the bars (WG0): five heights over the ground (a person, a drone near the ground, a low flight, a high one, a very high one) at three pitches below the horizon.
constexpr std::array<View, 15> kViews = {{{1.7f, 10.0f},  {1.7f, 35.0f},  {1.7f, 70.0f},  {10.0f, 10.0f}, {10.0f, 35.0f}, {10.0f, 70.0f}, {30.0f, 10.0f}, {30.0f, 35.0f},
                                          {30.0f, 70.0f}, {100.0f, 10.0f}, {100.0f, 35.0f}, {100.0f, 70.0f}, {300.0f, 10.0f}, {300.0f, 35.0f}, {300.0f, 70.0f}}};

struct Metrics {
    size_t grid_px = 0;
    double mae = 0.0;        // mean absolute error in levels of luma against the supersampled reference
    double off16_pct = 0.0;  // the share of pixels off by 16 levels or more, in percent
    // The same, WITHOUT the pixels where the ungridded ground itself is 16 off its own supersample (the hard horizon row and the like: an edge's coverage, not the grid's aliasing).
    double off16_grid_pct = 0.0;
    double shimmer = 0.0;    // the mean absolute change under a quarter-pixel yaw
    Frame gridded, reference;
};

[[nodiscard]] Metrics measure_view(const RenderScene& scene, const View& v, uint32_t ss) {
    const float pixel_deg = glm::degrees(Camera{}.fov_y_radians) / static_cast<float>(kH);
    const Camera cam = camera_of(v.height_m, v.pitch_deg, 0.0f);
    Metrics m;
    const Frame plain = render(scene, cam, kW, kH, false);
    m.gridded = render(scene, cam, kW, kH, true);
    const Frame big = render(scene, cam, kW * ss, kH * ss, true);
    const Frame big_plain = render(scene, cam, kW * ss, kH * ss, false);
    const Frame shifted = render(scene, camera_of(v.height_m, v.pitch_deg, 0.25f * pixel_deg), kW, kH, true);
    m.reference = m.gridded;  // the box-filtered reference, in the 1x layout
    double err = 0.0, shimmer = 0.0;
    size_t off16 = 0, off16_grid = 0;
    for (uint32_t y = 0; y < kH; ++y) {
        for (uint32_t x = 0; x < kW; ++x) {
            float ref = 0.0f, ref_plain = 0.0f;
            float acc[3] = {0.0f, 0.0f, 0.0f};
            for (uint32_t sy = 0; sy < ss; ++sy)
                for (uint32_t sx = 0; sx < ss; ++sx) {
                    ref += big.luma(x * ss + sx, y * ss + sy);
                    ref_plain += big_plain.luma(x * ss + sx, y * ss + sy);
                    for (size_t c = 0; c < 3u; ++c) acc[c] += big.bgrx[(static_cast<size_t>(y * ss + sy) * big.w + x * ss + sx) * 4u + c];
                }
            ref /= static_cast<float>(ss * ss);
            ref_plain /= static_cast<float>(ss * ss);
            for (size_t c = 0; c < 3u; ++c) m.reference.bgrx[(static_cast<size_t>(y) * kW + x) * 4u + c] = static_cast<uint8_t>(acc[c] / static_cast<float>(ss * ss) + 0.5f);
            const float d = std::abs(m.gridded.luma(x, y) - ref);
            err += d;
            if (d >= 16.0f) {
                ++off16;
                if (std::abs(plain.luma(x, y) - ref_plain) < 16.0f) ++off16_grid;
            }
            shimmer += std::abs(m.gridded.luma(x, y) - shifted.luma(x, y));
            if (std::abs(m.gridded.luma(x, y) - plain.luma(x, y)) > 0.5f) ++m.grid_px;
        }
    }
    const double n = static_cast<double>(kW) * kH;
    m.mae = err / n;
    m.off16_pct = 100.0 * static_cast<double>(off16) / n;
    m.off16_grid_pct = 100.0 * static_cast<double>(off16_grid) / n;
    m.shimmer = shimmer / n;
    return m;
}

// The gating tests' numbers (the 4 x 4 reference), each with the index of its view in kViews. A release run takes all 15 views; a debug run (an unoptimised render of 15 supersampled frames is over half of ctest's
// 60 s) takes every third (indices 0, 3, 6, 9, 12), which still spans every height and the three pitches.
struct GatedView {
    size_t index;
    Metrics metrics;
};
[[nodiscard]] const std::vector<GatedView>& gated_metrics() {
    static const std::vector<GatedView> all = [] {
        const RenderScene scene = ground_scene();
        std::vector<GatedView> out;
#if defined(NDEBUG)
        constexpr size_t kStride = 1;
#else
        constexpr size_t kStride = 3;
#endif
        for (size_t i = 0; i < kViews.size(); i += kStride) out.push_back(GatedView{i, measure_view(scene, kViews[i], 4u)});
        return out;
    }();
    return all;
}

}  // namespace

// WG0 -- the ratchet. The numbers the renderer had before the fix (measured 2026-12-01 at 4d18c0cd's measurement, the 4 x 4 reference, 320 x 180, the default lens; the GL path measured the same to 0.1 level): no view may be
// WORSE than its row in any of the three numbers, whatever else changes. The rows are literals; a tolerance of one last printed digit absorbs the printing.
TEST(RenderGridAa, WG0NoViewIsWorseThanTheMeasuredBaseline) {
    struct Row {
        double mae, off16_pct, shimmer;
    };
    constexpr std::array<Row, 15> baseline = {{{1.957, 4.54, 1.176}, {1.763, 4.83, 1.230}, {0.373, 0.15, 0.554}, {3.848, 6.06, 3.410}, {5.914, 12.69, 4.470}, {3.072, 8.52, 1.861}, {3.333, 4.98, 2.758}, {4.935, 6.78, 4.362},
                                               {5.617, 8.27, 3.545}, {1.002, 0.56, 0.834}, {2.046, 0.33, 2.037}, {3.648, 2.43, 2.674}, {0.258, 0.56, 0.075}, {0.326, 0.00, 0.365}, {0.818, 0.00, 0.723}}};
    for (const GatedView& g : gated_metrics()) {
        const size_t i = g.index;
        const Metrics& got = g.metrics;
        const std::string name = "height " + std::to_string(kViews[i].height_m) + " m, pitch " + std::to_string(kViews[i].pitch_deg) + " deg";
        EXPECT_LE(got.mae, baseline[i].mae + 0.0015) << name;
        EXPECT_LE(got.off16_pct, baseline[i].off16_pct + 0.005) << name;
        EXPECT_LE(got.shimmer, baseline[i].shimmer + 0.0015) << name;
    }
}

// WG1-WG3 -- the fixed renderer, at EVERY one of the 15 views. Measured after the fix (the 8 x 8 reference; the 4 x 4 one is within 0.05 of it): the worst view's mean error 0.77 levels, its share of grid-aliased pixels off by 16
// or more 0.09%, its shimmer under a quarter-pixel yaw 0.86 levels. The thresholds are those numbers with a margin (about 30%): mean error at most 1.0 level, at most 0.15% of the pixels off by 16 levels or more (the
// horizon's own edge row excluded: it is the ground's hard edge, 0.56% of a frame, not the grid's), shimmer at most 1.1 levels. Test/Docs sets the literals.
TEST(RenderGridAa, WG1ToWG3EveryViewIsCloseToTheSupersampledReferenceAndSteadyUnderASubpixelYaw) {
    for (const GatedView& g : gated_metrics()) {
        const size_t i = g.index;
        const Metrics& got = g.metrics;
        const std::string name = "height " + std::to_string(kViews[i].height_m) + " m, pitch " + std::to_string(kViews[i].pitch_deg) + " deg";
        // The grid is in the frame, except at 300 m and 10 degrees: every ground pixel there is over 460 m away, where the grid has faded to under half a level by design. There the check is the other way round: the gridded
        // frame differs from the ungridded one by at most 1 level in any byte, so the fade is bounded, not assumed.
        if (!(kViews[i].height_m == 300.0f && kViews[i].pitch_deg == 10.0f)) {
            EXPECT_GT(got.grid_px, 0u) << name << ": the grid is in the frame";
        } else {
            const RenderScene scene = ground_scene();
            const Camera cam = camera_of(kViews[i].height_m, kViews[i].pitch_deg, 0.0f);
            const Frame with_grid = render(scene, cam, kW, kH, true), without = render(scene, cam, kW, kH, false);
            ASSERT_EQ(with_grid.bgrx.size(), without.bgrx.size());
            int worst = 0;
            for (size_t b = 0; b < with_grid.bgrx.size(); ++b) worst = std::max(worst, std::abs(static_cast<int>(with_grid.bgrx[b]) - static_cast<int>(without.bgrx[b])));
            EXPECT_LE(worst, 1) << name << ": the faded grid changes no byte by more than 1 level";
        }
        EXPECT_LE(got.mae, 1.0) << name << ": WG1 mean error in levels";
        EXPECT_LE(got.off16_grid_pct, 0.15) << name << ": WG2 share of pixels off by 16 or more (the horizon's own edge row excluded), in percent";
        EXPECT_LE(got.shimmer, 1.1) << name << ": WG3 shimmer in levels at 0.25 px";
    }
}

// WG0b -- the RAW ratchet at the fixed renderer's numbers. WG2 leaves the horizon's own edge row out of its count, so on its own it could hide a grid regression that lands on that row; this pins, per view, the RAW numbers
// (mean error, the share off by 16 or more WITH the horizon row, shimmer) at what the fixed renderer measures (the 4 x 4 reference) plus 0.10 of margin in each, so no view can get worse without a test failing.
TEST(RenderGridAa, WG0bTheRawNumbersOfEveryViewHoldAtTheFixedRenderersMeasurementPlusAMargin) {
    struct Row {
        double mae, off16_raw_pct, shimmer;
    };
    // after (4 x 4) + 0.10: mean error, share off by 16 or more (the horizon row included: 0.56% at the views that see it), shimmer
    constexpr std::array<Row, 15> limit = {{{0.591, 0.70, 0.371}, {0.474, 0.17, 0.620}, {0.173, 0.10, 0.514}, {0.758, 0.66, 0.370}, {0.836, 0.10, 0.665}, {0.445, 0.10, 0.907}, {0.624, 0.66, 0.250}, {0.771, 0.10, 0.616},
                                            {0.600, 0.10, 0.964}, {0.367, 0.66, 0.100}, {0.354, 0.10, 0.134}, {0.578, 0.10, 0.277}, {0.284, 0.66, 0.100}, {0.210, 0.10, 0.100}, {0.370, 0.10, 0.100}}};
    for (const GatedView& g : gated_metrics()) {
        const size_t i = g.index;
        const Metrics& got = g.metrics;
        const std::string name = "height " + std::to_string(kViews[i].height_m) + " m, pitch " + std::to_string(kViews[i].pitch_deg) + " deg";
        EXPECT_LE(got.mae, limit[i].mae) << name << ": raw mean error";
        EXPECT_LE(got.off16_pct, limit[i].off16_raw_pct) << name << ": raw share off by 16 or more, the horizon row included";
        EXPECT_LE(got.shimmer, limit[i].shimmer) << name << ": raw shimmer";
    }
}

// Determinism: two renders of the same scene and camera are byte-equal, grid on, at every one of the 15 views.
TEST(RenderGridAa, TwoRendersOfTheSameViewAreByteEqual) {
    const RenderScene scene = ground_scene();
    for (const View& v : kViews) {
        const Camera cam = camera_of(v.height_m, v.pitch_deg, 0.0f);
        EXPECT_EQ(render(scene, cam, kW, kH, true).bgrx, render(scene, cam, kW, kH, true).bgrx) << v.height_m << " m, " << v.pitch_deg << " deg";
    }
}

// A MEASUREMENT: set SPADE_GRID_AA=1 to print every view's numbers (SPADE_GRID_SS the reference's factor, default 4; SPADE_GRID_STILLS=<folder> also writes the frames). It asserts nothing.
TEST(RenderGridAa, MeasureTheGroundGridsAliasingAtStills) {
    if (env_text("SPADE_GRID_AA").empty()) GTEST_SKIP() << "a measurement: set SPADE_GRID_AA=1 to run it (SPADE_GRID_SS and SPADE_GRID_STILLS=<folder> are optional)";
    const std::string ss_text = env_text("SPADE_GRID_SS");
    const uint32_t ss = ss_text.empty() ? 4u : static_cast<uint32_t>(std::max(1, std::atoi(ss_text.c_str())));
    const RenderScene scene = ground_scene();
    const std::string stills = env_text("SPADE_GRID_STILLS");
    std::printf("[ grid aa ] frame %ux%u, supersample %ux%u, fov_y %.1f deg\n", kW, kH, ss, ss, glm::degrees(Camera{}.fov_y_radians));
    std::printf("[ grid aa ] %8s %6s | %9s %9s %9s %9s %9s\n", "height_m", "pitch", "grid_px", "mae_vs_ss", "off>=16", "off_grid", "shimmer");
    for (const View& v : kViews) {
        const Metrics m = measure_view(scene, v, ss);
        std::printf("[ grid aa ] %8.1f %5.0f* | %9zu %9.3f %8.2f%% %8.2f%% %9.3f\n", v.height_m, v.pitch_deg, m.grid_px, m.mae, m.off16_pct, m.off16_grid_pct, m.shimmer);
        if (!stills.empty()) {
            const std::string tag = stills + "/grid_h" + std::to_string(static_cast<int>(v.height_m)) + "_p" + std::to_string(static_cast<int>(v.pitch_deg));
            write_ppm(tag + ".ppm", m.gridded);
            write_ppm(tag + "_ss.ppm", m.reference);
        }
    }
    SUCCEED();
}
