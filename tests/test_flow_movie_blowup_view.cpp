// ---------------------------------------------------------------------------
// test_flow_movie_blowup_view.cpp -- O271 (Cameron via Oversight): the blow-up film orbits ONCE about the swirl's axis across its footage, eased at both ends, with the axis at the frame's centre and the
// readout panel clear of the strands at every angle; the colour map's high end is a saturated orange and its last third stays rich on the one fixed log scale; a colour key (a log bar, low to high)
// sits inside the panel and its colours are the map's.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "../tools/blowup_viz/blowup_viz.hpp"
#include "../tools/flow_movie/blowup_captions.hpp"
#include "../tools/flow_movie/blowup_frames.hpp"
#include "../tools/flow_movie/blowup_paths.hpp"
#include "../tools/flow_movie/blowup_view.hpp"

namespace {

[[nodiscard]] float saturation(const glm::vec3& c) {  // HSV saturation
    const float hi = std::max({c.r, c.g, c.b}), lo = std::min({c.r, c.g, c.b});
    return hi > 0.0f ? (hi - lo) / hi : 0.0f;
}
[[nodiscard]] float value(const glm::vec3& c) { return std::max({c.r, c.g, c.b}); }

}  // namespace

TEST(FlowMovieBlowupView, TheOrbitIsOneTurnEasedAtBothEndsAndNeverGoesBack) {
    constexpr uint32_t frames = 600;
    EXPECT_NEAR(flow_movie::blowup_orbit_azimuth(0, frames), 0.0, 1.0e-9) << "the first frame is angle 0";
    EXPECT_NEAR(flow_movie::blowup_orbit_azimuth(frames - 1, frames), 360.0, 1.0e-9) << "the last frame is one whole turn";
    double previous = flow_movie::blowup_orbit_azimuth(0, frames);
    for (uint32_t k = 1; k < frames; ++k) {
        const double a = flow_movie::blowup_orbit_azimuth(k, frames);
        EXPECT_GE(a, previous) << "frame " << k << ": monotone, never back";
        previous = a;
    }
    const double start_rate = flow_movie::blowup_orbit_azimuth(1, frames) - flow_movie::blowup_orbit_azimuth(0, frames);
    const double end_rate = flow_movie::blowup_orbit_azimuth(frames - 1, frames) - flow_movie::blowup_orbit_azimuth(frames - 2, frames);
    const double mid_rate = flow_movie::blowup_orbit_azimuth(300, frames) - flow_movie::blowup_orbit_azimuth(299, frames);
    EXPECT_LT(start_rate, 0.01) << "degrees a frame at the start: eased, not a jerk (a straight orbit would be 0.6)";
    EXPECT_LT(end_rate, 0.01) << "degrees a frame at the end";
    EXPECT_GT(mid_rate, 0.8) << "faster in the middle (the smoothstep's 1.5 times the straight rate of 0.6 a frame)";
}

TEST(FlowMovieBlowupView, TheCameraKeepsItsElevationAndDistanceAndTheAxisStaysAtTheFramesCentreAtEveryAngle) {
    constexpr uint32_t w = 1920, rows = 940;
    const float fov = spade::render::Camera{}.fov_y_radians;
    const float elevation = 18.0f;
    for (int i = 0; i < 12; ++i) {
        const float azimuth = 30.0f * static_cast<float>(i) + 7.0f;
        const spade::render::Camera camera = flow_movie::blowup_camera(2.5f, azimuth, elevation);
        EXPECT_NEAR(glm::length(camera.position), 2.5f, 1.0e-4f) << "the distance is fixed";
        EXPECT_NEAR(camera.position.y, 2.5f * std::sin(elevation * 3.14159265f / 180.0f), 1.0e-4f) << "the elevation is fixed";
        for (const float y : {-0.8f, 0.0f, 0.9f}) {
            const flow_movie::PixelPoint p = flow_movie::project_to_pixel(camera, glm::vec3(0.0f, y, 0.0f), fov, w, rows);
            ASSERT_TRUE(p.ok);
            EXPECT_NEAR(p.x, 0.5f * static_cast<float>(w), 1.0f) << "the axis (y = " << y << ") at azimuth " << azimuth << " projects to the frame's centre column";
        }
        EXPECT_NEAR(flow_movie::project_to_pixel(camera, glm::vec3(0.0f), fov, w, rows).y, 0.5f * static_cast<float>(rows), 1.0f) << "the swirl's centre is the frame's centre row";
    }
}

TEST(FlowMovieBlowupView, NoStrandPixelIsInsideTheReadoutPanelAtEightAnglesOnTheFirstMiddleAndLastFrames) {
    flow_movie::BlowupFilm film;
    film.params.u_amp = 1.0;
    film.params.x_v = 3.9;
    film.clock.frames = 600;
    const spade::blowup_viz::Field field{film.params};
    flow_movie::PathOptions options = flow_movie::jitter_options(film.params.x_v, 1.5, 0.25, 0.0);
    options.seeds = 90;
    constexpr uint32_t w = 1920;
    const uint32_t rows = flow_movie::picture_height(1080u, film.params.h);
    const float fov = spade::render::Camera{}.fov_y_radians;
    const float tube_half_px = 15.0f * static_cast<float>(rows) / 1080.0f;
    const flow_movie::PixelRect panel = flow_movie::kBlowupReadoutPanel;
    for (const uint32_t k : {0u, 300u, 599u}) {
        const double tau = film.clock.tau_at(k);
        const double zoom = film.clock.zoom_at(tau);
        std::vector<glm::vec3> points;
        for (const flow_movie::Path& path : flow_movie::blowup_paths(field, tau, options)) {
            for (const glm::dvec3& p : path.points) points.push_back(flow_movie::blowup_world_point(p, zoom));
        }
        ASSERT_FALSE(points.empty()) << "frame " << k;
        const float distance = flow_movie::blowup_view_distance(points, 18.0f, fov, w, rows, tube_half_px, 1.0f);
        for (int i = 0; i < 8; ++i) {
            const float azimuth = 22.5f + 45.0f * static_cast<float>(i);  // between the fit's own angles
            const spade::render::Camera camera = flow_movie::blowup_camera(distance, azimuth, 18.0f);
            int inside_panel = 0, outside_frame = 0;
            for (const glm::vec3& p : points) {
                const flow_movie::PixelPoint px = flow_movie::project_to_pixel(camera, p, fov, w, rows);
                ASSERT_TRUE(px.ok);
                if (px.x + tube_half_px > static_cast<float>(panel.x0) && px.x - tube_half_px < static_cast<float>(panel.x1) && px.y + tube_half_px > static_cast<float>(panel.y0) && px.y - tube_half_px < static_cast<float>(panel.y1)) ++inside_panel;
                if (px.x - tube_half_px < 0.0f || px.x + tube_half_px > static_cast<float>(w) || px.y - tube_half_px < 0.0f || px.y + tube_half_px > static_cast<float>(rows)) ++outside_frame;
            }
            EXPECT_EQ(inside_panel, 0) << "frame " << k << " azimuth " << azimuth << ": strand points under the readout panel";
            EXPECT_EQ(outside_frame, 0) << "frame " << k << " azimuth " << azimuth << ": strand points outside the picture";
        }
    }
}

TEST(FlowMovieBlowupView, TheMapsHighEndIsASaturatedOrangeAndItsLastThirdStaysRichOnTheOneFixedLogScale) {
    const glm::vec3 top = flow_movie::omega_colour_unit(1.0);
    EXPECT_GE(saturation(top), 0.95f) << "the top of the map is a saturated orange, not a pale tan";
    EXPECT_GE(value(top), 0.95f);
    EXPECT_GT(top.r, top.g) << "orange: red above green above blue";
    EXPECT_GT(top.g, top.b);
    for (int i = 0; i <= 100; ++i) {
        const double t = 2.0 / 3.0 + (1.0 / 3.0) * static_cast<double>(i) / 100.0;
        const glm::vec3 c = flow_movie::omega_colour_unit(t);
        EXPECT_GE(saturation(c), 0.6f) << "t " << t << ": the last third is never grey-lavender";
        EXPECT_GE(value(c), 0.6f) << "t " << t << ": nor dark";
    }
    EXPECT_EQ(flow_movie::omega_colour_unit(0.0), flow_movie::kBlowupTeal) << "the low end is as it was";
    flow_movie::OmegaScale scale;
    scale.lo = 2.0;
    scale.hi = 2.0e4;
    EXPECT_EQ(flow_movie::omega_colour(std::sqrt(scale.lo * scale.hi), scale), flow_movie::omega_colour_unit(0.5)) << "still one log scale: the geometric mean is the middle";
    EXPECT_EQ(flow_movie::omega_colour(scale.hi * 10.0, scale), flow_movie::omega_colour_unit(1.0));
}

TEST(FlowMovieBlowupView, TheKeyIsALogBarOfTheMapsOwnColoursInsideThePanelLabelledWithTheScalesEnds) {
    flow_movie::OmegaScale scale;
    scale.lo = 1.904;
    scale.hi = 4.647e4;
    const flow_movie::PixelRect key = flow_movie::kBlowupColourKey, panel = flow_movie::kBlowupReadoutPanel;
    EXPECT_GE(key.x0, panel.x0);
    EXPECT_LE(key.x1, panel.x1);
    EXPECT_GE(key.y0, 212u) << "below the four readout rows";
    EXPECT_LE(key.y1, panel.y1);
    EXPECT_GE(key.x1 - key.x0, 400u) << "wide enough to read";
    constexpr uint32_t w = 1920, h = 1080;
    std::vector<uint8_t> frame(std::size_t{w} * h * 4u, 77u);
    const std::vector<uint8_t> before = frame;
    ASSERT_TRUE(flow_movie::draw_colour_key(frame, w, h, key));
    for (uint32_t y = key.y0; y < key.y1; ++y) {
        for (uint32_t x = key.x0; x < key.x1; ++x) {
            const double t = (static_cast<double>(x - key.x0) + 0.5) / static_cast<double>(key.x1 - key.x0);
            const glm::vec3 want = flow_movie::omega_colour_unit(t);
            const uint8_t* px = &frame[(std::size_t{y} * w + x) * 4u];
            for (int c = 0; c < 3; ++c) ASSERT_NEAR(static_cast<float>(px[c]), 255.0f * want[c], 1.0f) << "x " << x << " y " << y << ": the key's colour is the map's at that place";
        }
    }
    std::size_t changed_outside = 0;
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            const bool in_key = x >= key.x0 && x < key.x1 && y >= key.y0 && y < key.y1;
            const std::size_t at = (std::size_t{y} * w + x) * 4u;
            if (!in_key && !std::equal(&frame[at], &frame[at] + 4, &before[at])) ++changed_outside;
        }
    }
    EXPECT_EQ(changed_outside, 0u) << "only the bar is painted";
    std::vector<uint8_t> wrong(10, 0u);
    EXPECT_FALSE(flow_movie::draw_colour_key(wrong, w, h, key)) << "a frame of the wrong size is refused";
    const std::string label = flow_movie::colour_key_label(scale);
    EXPECT_NE(label.find("1.9"), std::string::npos) << label;
    EXPECT_NE(label.find("4.65e+04"), std::string::npos) << label;
    EXPECT_NE(label.find("log"), std::string::npos) << "it says the bar is logarithmic: " << label;
    EXPECT_NE(label.find("u_theta / r"), std::string::npos) << "and what the colour is, in the construction's units: " << label;
    EXPECT_LE(static_cast<double>(label.size()) * 10.5, static_cast<double>(panel.x1 - 40u)) << "the text fits the panel";
    const flow_movie::Caption caption = flow_movie::colour_key_caption(scale);
    EXPECT_EQ(caption.row, 5) << "row 5 from the top, below the bar";
    EXPECT_EQ(caption.text, label);
}
