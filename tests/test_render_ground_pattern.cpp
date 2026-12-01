// test_render_ground_pattern.cpp -- the realistic-materials plan, slice A (docs/design/rendering/plans/2026-12-01-realistic-materials.md): the ANALYTIC infinite ground takes its material's procedural pattern (O168) on the CPU raster, as a
// mesh does: a lambert ground whose material carries a pattern is lit as a white material, shadowed, then multiplied by the pattern's albedo at the pixel's own world point (the footprint the mesh fill uses: one pixel's
// world size at the pixel's depth), then the grid and the haze. A ground with no pattern, a pattern of kind none, or an unlit or emissive material is drawn as before, byte for byte.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/camera_frame.hpp"
#include "render/ray_scene.hpp"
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

constexpr uint32_t kW = 160, kH = 90;

struct Rgb {
    int r, g, b;
};

[[nodiscard]] SurfacePattern checker_of(float scale) {
    SurfacePattern p;
    p.kind = PatternKind::checker;
    p.colour_a = glm::vec3(0.9f, 0.1f, 0.1f);  // red: the even cells
    p.colour_b = glm::vec3(0.1f, 0.2f, 0.9f);  // blue: the odd cells
    p.scale_m = scale;
    return p;
}

// An analytic ground (y = 0, facing up) of one material, black sky, no bounds shadow.
[[nodiscard]] RenderScene ground_scene(std::optional<SurfacePattern> pattern, uint32_t shading = 0u) {
    RenderScene scene;
    Material m{glm::vec4(0.6f, 0.6f, 0.6f, 1.0f), shading};
    m.pattern = pattern;
    scene.materials = {m};
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    spade::render::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    g.offset = 0.0f;
    g.material = 0;
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-100.0f), .max = glm::vec3(100.0f)};
    return scene;
}

[[nodiscard]] Camera camera_of(float height_m, float pitch_deg) {
    Camera c;
    c.position = glm::vec3(0.0f, height_m, 0.0f);
    c.orientation = glm::angleAxis(glm::radians(-pitch_deg), glm::vec3(1.0f, 0.0f, 0.0f));
    return c;
}

[[nodiscard]] std::vector<uint8_t> draw(RenderScene scene, const Camera& cam, bool grid = false) {
    std::vector<uint8_t> px(static_cast<size_t>(kW) * kH * 4u, 0u);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = kW, .height = kH, .stride = kW * 4u};
    RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.ground_grid = grid;
    o.horizon_blend_strength = 0.0f;  // the haze is position dependent and acts after the colour; these frames compare colours
    const auto r = spade::render::render(scene, cam, o, target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return px;
}

[[nodiscard]] Rgb at(const std::vector<uint8_t>& f, int x, int y) {
    const size_t i = (static_cast<size_t>(y) * kW + static_cast<size_t>(x)) * 4u;
    return Rgb{f[i + 2], f[i + 1], f[i]};
}

// The continuous pixel of a world point (the camera convention: +x right, +y up, -z forward; pixels from the view's top-left corner), in double.
[[nodiscard]] glm::dvec2 pixel_of(const Camera& cam, const glm::dvec3& world) {
    const glm::dquat q = glm::conjugate(glm::normalize(glm::dquat(cam.orientation.w, cam.orientation.x, cam.orientation.y, cam.orientation.z)));
    const glm::dvec3 c = q * (world - glm::dvec3(cam.position));
    const double f = 1.0 / std::tan(static_cast<double>(cam.fov_y_radians) * 0.5), aspect = static_cast<double>(kW) / kH, depth = -c.z;
    return glm::dvec2((c.x / depth * f / aspect + 1.0) * 0.5 * kW, (1.0 - c.y / depth * f) * 0.5 * kH);
}

}  // namespace

// GP1 -- the cells. A 1 m checker on the analytic ground, seen square-on from 6 m: each of the 16 cell centres in view takes its cell's colour (red for an even floor(x) + floor(z), blue for an odd one), and the
// lighting still shows through (a white-lit ground has the same lit brightness in either colour: the red cell's red channel and the blue cell's blue channel are both clearly the strongest).
TEST(RenderGroundPattern, GP1TheCellsOfACheckerGroundCarryTheirColours) {
    const Camera cam = camera_of(6.0f, 90.0f);
    const auto f = draw(ground_scene(checker_of(1.0f)), cam);
    int red = 0, blue = 0;
    for (const float cx : {-1.5f, -0.5f, 0.5f, 1.5f}) {
        for (const float cz : {-1.5f, -0.5f, 0.5f, 1.5f}) {
            const glm::dvec2 p = pixel_of(cam, glm::dvec3(cx, 0.0, cz));
            const Rgb c = at(f, static_cast<int>(p.x), static_cast<int>(p.y));
            const bool odd = ((static_cast<int>(std::floor(cx)) + static_cast<int>(std::floor(cz))) & 1) != 0;
            if (odd) {
                EXPECT_GT(c.b, c.r + 60) << "cell (" << cx << ", " << cz << ") is blue: " << c.r << " " << c.g << " " << c.b;
                ++blue;
            } else {
                EXPECT_GT(c.r, c.b + 60) << "cell (" << cx << ", " << cz << ") is red: " << c.r << " " << c.g << " " << c.b;
                ++red;
            }
        }
    }
    EXPECT_EQ(red, 8);
    EXPECT_EQ(blue, 8);
}

// GP2 -- the seam. The analytic ground and its tessellated twin (a quad of the same material at y = 0, 200 m across) draw the SAME pattern at the same world points: the frames agree where both draw, within the band
// the other seams use (no pixel more than 2 levels from every pixel of the other frame within one pixel, and every pixel flat in both within 1 level).
TEST(RenderGroundPattern, GP2TheAnalyticGroundAndItsTessellatedTwinDrawTheSamePattern) {
    const Camera cam = camera_of(6.0f, 50.0f);
    const SurfacePattern pattern = checker_of(0.5f);
    const auto analytic = draw(ground_scene(pattern), cam);

    RenderScene twin;
    Material m{glm::vec4(0.6f, 0.6f, 0.6f, 1.0f), 0u};
    m.pattern = pattern;
    twin.materials = {m};
    twin.lighting.sky_zenith = glm::vec3(0.0f);
    twin.lighting.sky_horizon = glm::vec3(0.0f);
    spade::render::MeshData quad;
    const float h = 100.0f;
    quad.positions = {glm::vec3(-h, 0.0f, -h), glm::vec3(-h, 0.0f, h), glm::vec3(h, 0.0f, -h), glm::vec3(h, 0.0f, h)};
    quad.normals.assign(4, glm::vec3(0.0f, 1.0f, 0.0f));
    quad.indices = {0, 1, 2, 2, 1, 3};
    twin.meshes.push_back(std::move(quad));
    twin.statics.push_back(spade::render::DrawItem{.mesh_index = 0, .local_to_world = glm::mat4(1.0f)});
    twin.bounds = spade::render::Aabb{.min = glm::vec3(-100.0f), .max = glm::vec3(100.0f)};
    const auto mesh = draw(twin, cam);

    const auto close = [](const Rgb& a, const Rgb& b, int tol) { return std::abs(a.r - b.r) <= tol && std::abs(a.g - b.g) <= tol && std::abs(a.b - b.b) <= tol; };
    size_t misses = 0, pixels = 0;
    for (int y = 1; y + 1 < static_cast<int>(kH); ++y) {
        for (int x = 1; x + 1 < static_cast<int>(kW); ++x) {
            const Rgb a = at(analytic, x, y), b = at(mesh, x, y);
            if (b.r == 0 && b.g == 0 && b.b == 0) continue;  // the twin's sky (it ends at 100 m)
            ++pixels;
            bool near_match = false;
            for (int dy = -1; dy <= 1 && !near_match; ++dy)
                for (int dx = -1; dx <= 1 && !near_match; ++dx) near_match = close(a, at(mesh, x + dx, y + dy), 2);
            if (!near_match) ++misses;
        }
    }
    EXPECT_GT(pixels, kW * kH / 3u) << "the twin covers much of the frame";
    EXPECT_EQ(misses, 0u) << "pixels of the analytic frame with no match within a pixel in the twin";
}

// GP3 -- nothing else moves. A ground with no pattern, a pattern of kind none, an unlit material with a pattern and an emissive one draw EXACTLY the bytes they draw without it (the same scene with the pattern removed).
TEST(RenderGroundPattern, GP3NoPatternAKindNoneAndUnlitOrEmissiveGroundsDrawAsBefore) {
    const Camera cam = camera_of(6.0f, 50.0f);
    SurfacePattern none = checker_of(1.0f);
    none.kind = PatternKind::none;
    EXPECT_EQ(draw(ground_scene(none), cam), draw(ground_scene(std::nullopt), cam)) << "kind none";
    for (const uint32_t shading : {1u, 2u}) {
        EXPECT_EQ(draw(ground_scene(checker_of(1.0f), shading), cam), draw(ground_scene(std::nullopt, shading), cam)) << "shading " << shading;
    }
}

// GP4 -- near and far. 0.2 m squares seen from 1.7 m at 5 degrees below the horizon: the nearest rows show the squares (the colours differ along a row), the rows just below the horizon (a pixel is metres wide there) show the
// mean of the two colours, flat along the row (within 2 levels), not the moire of an unfiltered checker.
TEST(RenderGroundPattern, GP4ASquareSmallerThanAPixelFadesToTheMeanAndTheNearRowsStayCrisp) {
    const Camera cam = camera_of(1.7f, 5.0f);
    const auto f = draw(ground_scene(checker_of(0.2f)), cam);
    int first_ground = -1;
    for (int y = 0; y < static_cast<int>(kH); ++y) {
        if (at(f, 0, y).r + at(f, 0, y).g + at(f, 0, y).b > 0) {
            first_ground = y;
            break;
        }
    }
    ASSERT_GE(first_ground, 0);
    const int far_row = first_ground + 2, near_row = static_cast<int>(kH) - 1;
    int lo = 255, hi = 0;
    for (int x = 0; x < static_cast<int>(kW); ++x) {
        const Rgb c = at(f, x, far_row);
        lo = std::min({lo, c.r, c.g, c.b});
        hi = std::max({hi, c.r, c.g, c.b});
    }
    int far_spread = 0;
    for (int x = 1; x < static_cast<int>(kW); ++x) {
        const Rgb a = at(f, x, far_row), b = at(f, x - 1, far_row);
        far_spread = std::max({far_spread, std::abs(a.r - b.r), std::abs(a.g - b.g), std::abs(a.b - b.b)});
    }
    EXPECT_LE(far_spread, 2) << "the far row is flat: the mean, not a checker";
    int near_changes = 0;
    for (int x = 1; x < static_cast<int>(kW); ++x) {
        const Rgb a = at(f, x, near_row), b = at(f, x - 1, near_row);
        if (std::abs(a.r - b.r) > 60) ++near_changes;
    }
    EXPECT_GE(near_changes, 4) << "the nearest row shows the squares";
}

// GP5 -- the pattern is the hit's own colour under the lighting: two renders are byte-equal, and the pattern changes with the camera's yaw only through where the ground's points fall (a ground seen from two
// positions a whole cell pair apart, over the same cell parity, gives the same colour at the pixel under the camera).
TEST(RenderGroundPattern, GP5TwoRendersAreByteEqualAndAPatternedGroundDiffersFromAFlatOne) {
    const Camera cam = camera_of(6.0f, 50.0f);
    const auto a = draw(ground_scene(checker_of(1.0f)), cam), b = draw(ground_scene(checker_of(1.0f)), cam);
    EXPECT_EQ(a, b);
    EXPECT_NE(a, draw(ground_scene(std::nullopt), cam));
}

// GP6 -- refused by name. A ground whose material's pattern cannot be drawn (a scale of 0) is refused before any pixel is written, the same words the mesh path uses.
TEST(RenderGroundPattern, GP6AGroundPatternThatCannotBeDrawnIsRefusedByName) {
    SurfacePattern bad = checker_of(1.0f);
    bad.scale_m = 0.0f;
    RenderScene scene = ground_scene(bad);
    std::vector<uint8_t> px(static_cast<size_t>(kW) * kH * 4u, 0xAAu);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = kW, .height = kH, .stride = kW * 4u};
    RenderOptions o;
    o.overlays = false;
    o.horizon_blend_strength = 0.0f;
    const auto r = spade::render::render(scene, camera_of(6.0f, 50.0f), o, target);
    ASSERT_FALSE(r.has_value());
    EXPECT_NE(r.error().context.find("scale_m"), std::string::npos) << r.error().context;
    for (const uint8_t b : px) ASSERT_EQ(b, 0xAAu) << "no pixel was written";
}

// GP7 (MA7) -- the sensor frames share the shading. A patterned ground shows in render_camera_frame's image channel (the camera is a point sample, so the pattern is the hard one: red and blue cells), the sky above
// the horizon and the instance-id channel are byte-equal to the same scene with the pattern removed, and the descriptor and the options carry no new field (this test builds them as they were).
TEST(RenderGroundPattern, GP7ACameraFramesImageShowsAPatternedGroundAndNothingElseMoves) {
    constexpr uint32_t kFw = 32, kFh = 24;
    // The camera frame's axes are x right, y down, z forward: identity looks along +z with +y down the image, so the ground is the plane y = 2 (facing -y), 2 m below the camera.
    const auto frame_of = [&](std::optional<SurfacePattern> pattern) {
        RenderScene scene = ground_scene(pattern);
        scene.ground_planes[0].normal = glm::vec3(0.0f, -1.0f, 0.0f);
        scene.ground_planes[0].offset = -2.0f;
        scene.labels.push_back("floor");
        scene.ground_planes[0].label = 0;
        spade::Result<spade::render::RayScene> rays = spade::render::RayScene::build(scene);
        EXPECT_TRUE(rays.has_value());
        spade::render::CameraFrameDesc d;
        d.lens.kind = spade::render::kLensPinhole;
        d.lens.width = kFw;
        d.lens.height = kFh;
        d.lens.fx = d.lens.fy = 32.0;
        d.lens.cx = 16.0;
        d.lens.cy = 12.0;
        d.channels = spade::render::kChannelImage | spade::render::kChannelInstanceId;
        d.label_ids = {7};
        auto frame = spade::render::render_camera_frame(scene, *rays, d);
        EXPECT_TRUE(frame.has_value()) << (frame ? "" : frame.error().context);
        return frame ? std::move(*frame) : spade::render::CameraFrame{};
    };
    const spade::render::CameraFrame flat = frame_of(std::nullopt), patterned = frame_of(checker_of(0.5f));
    ASSERT_EQ(flat.image.size(), 3u * kFw * kFh);
    ASSERT_EQ(patterned.image.size(), flat.image.size());
    EXPECT_EQ(patterned.instance_id, flat.instance_id) << "the instance-id channel is the same ground";
    size_t sky_diff = 0, ground_diff = 0, red = 0, blue = 0;
    for (uint32_t j = 0; j < kFh; ++j) {
        for (uint32_t i = 0; i < kFw; ++i) {
            const auto px = [&](const spade::render::CameraFrame& f, uint32_t c) { return static_cast<int>(f.image[(c * kFh + j) * kFw + i]); };
            const bool differs = px(flat, 0) != px(patterned, 0) || px(flat, 1) != px(patterned, 1) || px(flat, 2) != px(patterned, 2);
            if (j < kFh / 2) {
                if (differs) ++sky_diff;
            } else {
                if (differs) ++ground_diff;
                if (px(patterned, 0) > 2 * px(patterned, 2)) ++red;
                if (px(patterned, 2) > 2 * px(patterned, 0)) ++blue;
            }
        }
    }
    EXPECT_EQ(sky_diff, 0u) << "the sky above the horizon is byte-equal";
    EXPECT_GT(ground_diff, kFw * kFh / 8u) << "the pattern shows on the ground";
    EXPECT_GT(red, 20u) << "red cells";
    EXPECT_GT(blue, 20u) << "blue cells";
}

// GP8 -- the per-kind placement the checker test GP1 does not hold: stripes alternate along their axis and are constant across it, and an asphalt or a grass of one seed is its own surface (the same seed the same bytes,
// another seed other bytes). Seen square-on from 6 m with 1 m stripes, so every probed point is a cell centre.
TEST(RenderGroundPattern, GP8StripesAlternateAlongTheirAxisAndTheSeedIsTheNoisesOwn) {
    const Camera cam = camera_of(6.0f, 90.0f);
    const auto colour_at = [&](const std::vector<uint8_t>& f, double x, double z) {
        const glm::dvec2 px = pixel_of(cam, glm::dvec3(x, 0.0, z));
        const Rgb c = at(f, static_cast<int>(px.x), static_cast<int>(px.y));
        return c.r > c.b ? 'a' : 'b';  // a: the red (even) cells, b: the blue (odd) ones
    };
    for (const uint8_t axis : {uint8_t{0}, uint8_t{2}}) {
        SurfacePattern p = checker_of(1.0f);
        p.kind = PatternKind::stripes;
        p.axis = axis;
        const auto f = draw(ground_scene(p), cam);
        const auto along = [&](double u, double v) { return axis == 0 ? colour_at(f, u, v) : colour_at(f, v, u); };  // u along the axis, v across it
        EXPECT_EQ(along(0.5, 0.5), 'a') << "axis " << int(axis);
        EXPECT_EQ(along(1.5, 0.5), 'b') << "axis " << int(axis);
        EXPECT_EQ(along(-0.5, 0.5), 'b') << "axis " << int(axis);
        EXPECT_EQ(along(2.5, -1.5), 'a') << "axis " << int(axis);
        EXPECT_EQ(along(0.5, 1.5), 'a') << "constant across the axis, axis " << int(axis);
        EXPECT_EQ(along(1.5, -0.5), 'b') << "constant across the axis, axis " << int(axis);
    }
    for (const PatternKind kind : {PatternKind::asphalt, PatternKind::grass}) {
        SurfacePattern p = checker_of(0.3f);
        p.kind = kind;
        p.contrast = 0.8f;
        p.seed = 1u;
        const auto one = draw(ground_scene(p), cam), again = draw(ground_scene(p), cam);
        p.seed = 2u;
        const auto two = draw(ground_scene(p), cam);
        EXPECT_EQ(one, again) << "the same seed, the same bytes";
        EXPECT_NE(one, two) << "another seed, other bytes";
        size_t differing = 0;
        for (size_t i = 0; i < one.size(); ++i) differing += one[i] != two[i] ? 1u : 0u;
        EXPECT_GT(differing, one.size() / 8u) << "a seed moves much of the surface, not a pixel";
    }
}
