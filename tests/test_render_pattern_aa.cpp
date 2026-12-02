// test_render_pattern_aa.cpp -- the realistic-materials plan, slice A, decision B (O167: fix, do not caption): a fine procedural pattern on a surface seen at a grazing angle must not shimmer. The mesh pattern fill filters with a
// footprint of pixel size x depth, which is right square-on and a factor 1 / sin(angle) too small along the view direction on a ground seen near the horizon; the fix gives the shared footprint its obliqueness. Per camera
// (height over the ground x pitch below the horizon) and pattern kind, on the tessellated ground (a quad of 800 m, the mesh fill) AND on the analytic ground (the ground pass), against a 4 x 4 supersampled reference of
// the same scene: the MEAN ABSOLUTE ERROR in levels of luma, the share of pixels off by 16 or more, and the SHIMMER: how much more the frame changes under a quarter-pixel yaw than the reference does. Pixels where the flat (unpatterned) frame is itself off its own supersample
// by 16 or more (the horizon's hard edge, the quad's far edge) are left out of the counts. SPADE_PATTERN_AA=1 prints all 15 views for every kind and writes PPM stills with SPADE_PATTERN_STILLS=<folder>.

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

#include "core/error.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/surface_pattern.hpp"
#include "render/target.hpp"

namespace {

using spade::render::Camera;
using spade::render::Material;
using spade::render::PatternKind;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render::SurfacePattern;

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

enum class Surface { mesh, analytic_ground };

[[nodiscard]] SurfacePattern pattern_of(PatternKind kind) {
    SurfacePattern p;
    p.kind = kind;
    p.colour_a = glm::vec3(0.15f, 0.15f, 0.17f);
    p.colour_b = glm::vec3(0.85f, 0.85f, 0.80f);
    p.axis = 0;
    if (kind == PatternKind::checker || kind == PatternKind::carbon) {  // carbon: the same tones and a 0.25 m tow, so its edges are as hard as the checker's (the worst case for the filter)
        p.scale_m = 0.25f;
    } else if (kind == PatternKind::asphalt) {
        p.scale_m = 0.15f;
        p.contrast = 0.8f;
        p.seed = 7u;
    } else {
        p.scale_m = 0.30f;
        p.contrast = 0.8f;
        p.seed = 3u;
    }
    return p;
}

[[nodiscard]] RenderScene scene_of(Surface surface, std::optional<SurfacePattern> pattern) {
    RenderScene scene;
    Material m{glm::vec4(0.6f, 0.6f, 0.6f, 1.0f), 0u};
    m.pattern = pattern;
    scene.materials = {m};
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-500.0f), .max = glm::vec3(500.0f)};
    if (surface == Surface::analytic_ground) {
        spade::render::GroundPlane g;
        g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
        g.offset = 0.0f;
        g.material = 0;
        scene.ground_planes.push_back(g);
        scene.has_ground = true;
    } else {
        spade::render::MeshData quad;
        const float h = 400.0f;
        quad.positions = {glm::vec3(-h, 0.0f, -h), glm::vec3(-h, 0.0f, h), glm::vec3(h, 0.0f, -h), glm::vec3(h, 0.0f, h)};
        quad.normals.assign(4, glm::vec3(0.0f, 1.0f, 0.0f));
        quad.indices = {0, 1, 2, 2, 1, 3};
        scene.meshes.push_back(std::move(quad));
        scene.statics.push_back(spade::render::DrawItem{.mesh_index = 0, .local_to_world = glm::mat4(1.0f)});
    }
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

[[nodiscard]] Frame render(RenderScene scene, const Camera& cam, uint32_t w, uint32_t h) {
    Frame f;
    f.w = w;
    f.h = h;
    f.bgrx.assign(static_cast<size_t>(w) * h * 4u, 0u);
    RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.horizon_blend_strength = 0.0f;
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(f.bgrx), .width = w, .height = h, .stride = w * 4u};
    const auto r = spade::render::render(scene, cam, o, target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return f;
}

[[nodiscard]] Camera camera_of(float height_m, float pitch_deg, float yaw_deg) {
    Camera c;
    c.position = glm::vec3(0.0f, height_m, 0.0f);
    c.orientation = glm::angleAxis(glm::radians(yaw_deg), glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(glm::radians(-pitch_deg), glm::vec3(1.0f, 0.0f, 0.0f));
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
constexpr std::array<View, 15> kAllViews = {{{1.7f, 10.0f},  {1.7f, 35.0f},  {1.7f, 70.0f},  {10.0f, 10.0f}, {10.0f, 35.0f}, {10.0f, 70.0f}, {30.0f, 10.0f}, {30.0f, 35.0f},
                                             {30.0f, 70.0f}, {100.0f, 10.0f}, {100.0f, 35.0f}, {100.0f, 70.0f}, {300.0f, 10.0f}, {300.0f, 35.0f}, {300.0f, 70.0f}}};
// The gating views: grazing near the ground, mid, steep, high and grazing, high and mid.
constexpr std::array<View, 6> kGateViews = {{{1.7f, 10.0f}, {10.0f, 35.0f}, {30.0f, 70.0f}, {30.0f, 10.0f}, {100.0f, 10.0f}, {300.0f, 35.0f}}};

struct Metrics {
    double mae = 0.0, off16_pct = 0.0, shimmer = 0.0;
    Frame frame, reference;
};

[[nodiscard]] Frame box_filtered(const Frame& big, uint32_t ss) {
    Frame out;
    out.w = kW;
    out.h = kH;
    out.bgrx.assign(static_cast<size_t>(kW) * kH * 4u, 0u);
    for (uint32_t y = 0; y < kH; ++y)
        for (uint32_t x = 0; x < kW; ++x) {
            float acc[3] = {0.0f, 0.0f, 0.0f};
            for (uint32_t sy = 0; sy < ss; ++sy)
                for (uint32_t sx = 0; sx < ss; ++sx)
                    for (size_t c = 0; c < 3u; ++c) acc[c] += big.bgrx[(static_cast<size_t>(y * ss + sy) * big.w + x * ss + sx) * 4u + c];
            for (size_t c = 0; c < 3u; ++c) out.bgrx[(static_cast<size_t>(y) * kW + x) * 4u + c] = static_cast<uint8_t>(acc[c] / static_cast<float>(ss * ss) + 0.5f);
        }
    return out;
}

[[nodiscard]] Metrics measure(Surface surface, PatternKind kind, const View& v, uint32_t ss) {
    const float pixel_deg = glm::degrees(Camera{}.fov_y_radians) / static_cast<float>(kH);
    const Camera cam = camera_of(v.height_m, v.pitch_deg, 0.0f);
    const RenderScene patterned = scene_of(surface, pattern_of(kind)), flat = scene_of(surface, std::nullopt);
    Metrics m;
    m.frame = render(patterned, cam, kW, kH);
    const Camera cam_shifted = camera_of(v.height_m, v.pitch_deg, 0.25f * pixel_deg);
    const Frame shifted = render(patterned, cam_shifted, kW, kH);
    m.reference = box_filtered(render(patterned, cam, kW * ss, kH * ss), ss);
    const Frame reference_shifted = box_filtered(render(patterned, cam_shifted, kW * ss, kH * ss), ss);
    const Frame flat_1x = render(flat, cam, kW, kH);
    const Frame flat_ref = box_filtered(render(flat, cam, kW * ss, kH * ss), ss);
    double err = 0.0, shimmer = 0.0;
    size_t off16 = 0, counted = 0;
    for (uint32_t y = 0; y < kH; ++y) {
        for (uint32_t x = 0; x < kW; ++x) {
            if (std::abs(flat_1x.luma(x, y) - flat_ref.luma(x, y)) >= 16.0f) continue;  // an edge of the surface, not the pattern's aliasing
            ++counted;
            const float d = std::abs(m.frame.luma(x, y) - m.reference.luma(x, y));
            err += d;
            if (d >= 16.0f) ++off16;
            // the pattern really moves 0.25 px, so the image changes by its own gradient: the shimmer is what the frame changes BEYOND the reference's own change
            shimmer += std::abs((m.frame.luma(x, y) - shifted.luma(x, y)) - (m.reference.luma(x, y) - reference_shifted.luma(x, y)));
        }
    }
    const double n = static_cast<double>(counted > 0 ? counted : 1);
    m.mae = err / n;
    m.off16_pct = 100.0 * static_cast<double>(off16) / n;
    m.shimmer = shimmer / n;
    return m;
}

[[nodiscard]] const char* name_of(PatternKind k) { return k == PatternKind::checker ? "checker" : (k == PatternKind::carbon ? "carbon" : (k == PatternKind::asphalt ? "asphalt" : "grass")); }
[[nodiscard]] const char* name_of(Surface s) { return s == Surface::mesh ? "mesh" : "ground"; }

}  // namespace

// The numbers of the gating views, for every kind, on both surfaces, measured once and shared.
// PA1 -- close to the reference at every gating view: the mean error and the share off by 16 or more. PA2 -- steady under a quarter-pixel yaw. The thresholds are the fixed renderer's measurement plus a margin
// (set by Test/Docs); the RED was the old renderer failing them on the mesh (and, for the analytic ground, drawing no pattern at all).
namespace {

void expect_gating_views_close_and_steady(Surface surface, PatternKind kind) {
    struct Limit {
        double mae, off16_pct, shimmer;
    };
    // SET by Test/Docs (2026-12-01) from the fixed renderer's measurement (exact box filter on the pixel's footprint, slice A), worst gating view: mean error 9.65 (grass, 30 m / 70 deg), share off by 16 21.4%
    // (checker, 10 m / 35 deg), shimmer 6.8 (checker, 30 m / 35 deg); the shared ceiling is those plus 13-19%. Today's renderer measured 61, 87% and 26 (checker 0.25 m, mesh).
    constexpr Limit kLimit{11.0, 25.0, 8.0};
    // SET by Test/Docs (2026-12-02) for the carbon weave (slice D), its own limits so a carbon regression cannot hide under the checker's looser ceiling, from the exact-filtered renderer's measurement (release, 320x180, 4x4
    // reference, kGateViews, colours (0.15,0.15,0.17) and (0.85,0.85,0.80), scale_m 0.25, mesh and analytic ground within 0.003), worst gating view: mean error 8.66 (30 m / 35 deg), share off by 16 or more 18.62% (10 m /
    // 35 deg), shimmer 6.11 (30 m / 35 deg); the ceiling is those plus 13-16%.
    constexpr Limit kCarbonLimit{10.0, 21.5, 7.0};
    // The noise kinds hold still far better than the checker's edges (worst shimmer asphalt 2.3, grass 2.1): their own ceiling, so a regression from 2 to 7 levels cannot hide under the checker's 8.
    constexpr double kNoiseShimmer = 3.0;
#if !defined(NDEBUG)
    size_t combination = 0;
#endif
    for (const View& v : kGateViews) {
#if !defined(NDEBUG)
        // debug runs under ctest's 60 s: every third view of the kind (the release run takes them all), which still spans the heights and the pitches
        if (combination++ % 3 != 0) continue;
#endif
        const Metrics m = measure(surface, kind, v, 4u);
        const std::string name = std::string(name_of(surface)) + " " + name_of(kind) + ", " + std::to_string(v.height_m) + " m, " + std::to_string(v.pitch_deg) + " deg";
        const Limit& limit = kind == PatternKind::carbon ? kCarbonLimit : kLimit;
        const double shimmer_limit = kind == PatternKind::checker ? kLimit.shimmer : (kind == PatternKind::carbon ? kCarbonLimit.shimmer : kNoiseShimmer);
        EXPECT_LE(m.mae, limit.mae) << name << ": PA1 mean error in levels";
        EXPECT_LE(m.off16_pct, limit.off16_pct) << name << ": PA1 share off by 16 or more, in percent";
        EXPECT_LE(m.shimmer, shimmer_limit) << name << ": PA2 shimmer in levels at 0.25 px";
    }
}

}  // namespace

// One test per (surface, kind): eight short tests, each far under ctest's 60 s limit even on a loaded box (the two-surface version took 16 and 21 s alone and timed out at 63 s under load once a fourth kind joined).
#define SPADE_PA_TEST(SurfaceName, SurfaceValue, KindName, KindValue)                                                                                                                                    \
    TEST(RenderPatternAa, PA1PA2The##SurfaceName##KindName##GatingViewsAreCloseToTheSupersampleAndSteadyUnderASubpixelYaw) { expect_gating_views_close_and_steady(SurfaceValue, KindValue); }
SPADE_PA_TEST(Mesh, Surface::mesh, Checker, PatternKind::checker)
SPADE_PA_TEST(Mesh, Surface::mesh, Asphalt, PatternKind::asphalt)
SPADE_PA_TEST(Mesh, Surface::mesh, Grass, PatternKind::grass)
SPADE_PA_TEST(Mesh, Surface::mesh, Carbon, PatternKind::carbon)
SPADE_PA_TEST(Ground, Surface::analytic_ground, Checker, PatternKind::checker)
SPADE_PA_TEST(Ground, Surface::analytic_ground, Asphalt, PatternKind::asphalt)
SPADE_PA_TEST(Ground, Surface::analytic_ground, Grass, PatternKind::grass)
SPADE_PA_TEST(Ground, Surface::analytic_ground, Carbon, PatternKind::carbon)
#undef SPADE_PA_TEST

// A MEASUREMENT: SPADE_PATTERN_AA=1 prints every view for every kind and surface (SPADE_PATTERN_SS the reference's factor, default 4; SPADE_PATTERN_STILLS=<folder> writes the frames). It asserts nothing.
TEST(RenderPatternAa, MeasureThePatternsAliasingAtStills) {
    if (env_text("SPADE_PATTERN_AA").empty()) GTEST_SKIP() << "a measurement: set SPADE_PATTERN_AA=1 to run it";
    const std::string ss_text = env_text("SPADE_PATTERN_SS");
    const uint32_t ss = ss_text.empty() ? 4u : static_cast<uint32_t>(std::max(1, std::atoi(ss_text.c_str())));
    const std::string stills = env_text("SPADE_PATTERN_STILLS");
    std::printf("[ pattern aa ] frame %ux%u, supersample %ux%u\n", kW, kH, ss, ss);
    std::printf("[ pattern aa ] %-6s %-8s %8s %6s | %9s %9s %9s\n", "surf", "kind", "height_m", "pitch", "mae_vs_ss", "off>=16", "shimmer");
    for (const Surface surface : {Surface::mesh, Surface::analytic_ground}) {
        for (const PatternKind kind : {PatternKind::checker, PatternKind::asphalt, PatternKind::grass, PatternKind::carbon}) {
            for (const View& v : kAllViews) {
                const Metrics m = measure(surface, kind, v, ss);
                std::printf("[ pattern aa ] %-6s %-8s %8.1f %5.0f* | %9.3f %8.2f%% %9.3f\n", name_of(surface), name_of(kind), v.height_m, v.pitch_deg, m.mae, m.off16_pct, m.shimmer);
                if (!stills.empty()) {
                    const std::string tag = stills + "/pat_" + name_of(surface) + "_" + name_of(kind) + "_h" + std::to_string(static_cast<int>(v.height_m)) + "_p" + std::to_string(static_cast<int>(v.pitch_deg));
                    write_ppm(tag + ".ppm", m.frame);
                    write_ppm(tag + "_ss.ppm", m.reference);
                }
            }
        }
    }
    SUCCEED();
}
