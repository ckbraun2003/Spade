// ---------------------------------------------------------------------------
// test_flow_movie_web.cpp -- tools/flow_movie/web_masters.hpp, the pure parts of
// the website clips (Cameron's render brief, relayed by the lead 2026-11-08):
//
//   FlowMovieWeb  the camera maths (a loop orbit repeats no frame, the fit leaves
//                 the margin, a push-in eases, a slice window fills the frame);
//                 the window's frame-to-step map; the table of the eight clips
//                 (names, frames, one colour range within a scene); the encode's
//                 arguments (libx264 CRF 15, yuv420p, faststart, no audio, no
//                 captions); the file name and MANIFEST line; the delivery guard
//                 (only raw/spade and MANIFEST.md); the caption's standing
//                 caveats; and a blackened scene drawing pure black on the CPU
//                 renderer, the GL views' reference.
//   the perf stopwatch (L74): the median of a run's frames, the `PERF <name> <value> <unit>` line, the lines one web run
//                 prints (the frame's median and each phase's) and the cache's `PERF-NOTE`.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "../tools/flow_movie/look.hpp"
#include "../tools/flow_movie/q_look.hpp"
#include "../tools/flow_movie/sgs_note.hpp"
#include "../tools/flow_movie/web_masters.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/target.hpp"
#include "../tools/flow_movie/lines.hpp"

namespace {

namespace web = flow_movie::web;
namespace fs = std::filesystem;

constexpr float kFov = 1.0471975511965976f;  // render::Camera's default, 60 degrees
constexpr float kAspect = 16.0f / 9.0f;

[[nodiscard]] bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// The fraction of the half-frame a sphere of `radius` at `distance` covers along an axis whose half-angle has
// tangent `tan_half`.
[[nodiscard]] double covered(double radius, double distance, double tan_half) {
    return (radius / std::sqrt(distance * distance - radius * radius)) / tan_half;
}

TEST(FlowMovieWeb, ALoopOrbitRepeatsNoFrameAndTheNextFrameClosesIt) {
    const uint32_t n = 450;
    EXPECT_FLOAT_EQ(web::loop_azimuth(30.0f, 360.0f, 0, n), 30.0f);
    EXPECT_NEAR(web::loop_azimuth(30.0f, 360.0f, n, n), 30.0f + 360.0f, 1e-3f);  // frame n would be frame 0
    for (uint32_t k = 1; k < n; ++k) {
        const float step = web::loop_azimuth(0.0f, 360.0f, k, n) - web::loop_azimuth(0.0f, 360.0f, k - 1, n);
        ASSERT_NEAR(step, 360.0f / static_cast<float>(n), 1e-3f) << "frame " << k;
        ASSERT_LT(web::loop_azimuth(0.0f, 360.0f, k, n), 360.0f) << "frame " << k << " must not close the loop";
    }
}

TEST(FlowMovieWeb, TheFitLeavesTheMarginOnTheLimitingAxisAndMoreOnTheOther) {
    const float radius = 0.6f;
    const double tan_y = std::tan(0.5 * kFov);
    {
        const float d = web::fit_distance(radius, kFov, kAspect, web::kMargin);
        EXPECT_NEAR(covered(radius, d, tan_y), 1.0 - 2.0 * web::kMargin, 1e-4);  // landscape: height limits
        EXPECT_LT(covered(radius, d, tan_y * kAspect), 1.0 - 2.0 * web::kMargin);
    }
    {
        const float d = web::fit_distance(radius, kFov, 9.0f / 16.0f, web::kMargin);  // portrait: width limits
        EXPECT_NEAR(covered(radius, d, tan_y * 9.0 / 16.0), 1.0 - 2.0 * web::kMargin, 1e-4);
        EXPECT_LT(covered(radius, d, tan_y), 1.0 - 2.0 * web::kMargin);
    }
}

TEST(FlowMovieWeb, AnObjectFillsItsFractionOfTheFrameHeight) {
    const float d = web::fill_distance(0.37f, 0.6f, kFov);
    const double visible = 2.0 * d * std::tan(0.5 * kFov);
    EXPECT_NEAR(0.37 / visible, 0.6, 1e-5);
}

TEST(FlowMovieWeb, ASliceWindowIsTheFramesShapeAndFillsItEdgeToEdge) {
    EXPECT_NEAR(web::plane_window_height(0.8f, kAspect), 0.45f, 1e-6f);
    const float h = web::plane_window_height(0.8f, kAspect);
    const float d = web::fit_plane_distance(h, kFov);
    EXPECT_NEAR(2.0 * d * std::tan(0.5 * kFov), h, 1e-5);
}

TEST(FlowMovieWeb, APushInStartsWideEndsCloseAndEasesAtBothEnds) {
    const uint32_t n = 360;
    EXPECT_FLOAT_EQ(web::push_in_distance(2.0f, 0.5f, 0, n), 2.0f);
    EXPECT_NEAR(web::push_in_distance(2.0f, 0.5f, n - 1, n), 0.5f, 1e-5f);
    float last = 3.0f;
    for (uint32_t k = 0; k < n; ++k) {
        const float d = web::push_in_distance(2.0f, 0.5f, k, n);
        ASSERT_LE(d, last) << "frame " << k;
        last = d;
    }
    const float linear = 1.5f / static_cast<float>(n - 1);
    EXPECT_LT(web::push_in_distance(2.0f, 0.5f, 0, n) - web::push_in_distance(2.0f, 0.5f, 1, n), linear);
    EXPECT_LT(web::push_in_distance(2.0f, 0.5f, n - 2, n) - web::push_in_distance(2.0f, 0.5f, n - 1, n), linear);
}

TEST(FlowMovieWeb, TheWindowsFrameToStepMapIsMonotoneAndEndsOnTheWindowsEnd) {
    const uint32_t n = 450;
    const double h = 0.0005;
    uint64_t last = 0;
    for (uint32_t k = 0; k < n; ++k) {
        const uint64_t s = web::frame_end_step(k, n, 0.9, 1.5, h);
        ASSERT_GE(s, last) << "frame " << k;
        ASSERT_GT(s, uint64_t{1800}) << "frame " << k << " is inside the window, after t = 0.9 s";
        last = s;
    }
    EXPECT_EQ(web::frame_end_step(n - 1, n, 0.9, 1.5, h), uint64_t{3000});
    EXPECT_EQ(web::frame_end_step(0, 1, 0.0, 0.6, 0.0005), uint64_t{1200});
}

// The one jitter the render path owns (the lead, 2026-11-10): frames spread evenly over a window land on
// round(t / h) steps, which for 2.67 steps a frame is 3, 3, 2, so a structure advances 25 % less every third
// frame. In a group every frame is the same whole number of steps after the one before, from the window's start,
// at every step the groups use and for every frame the group holds.
TEST(FlowMovieWeb, EveryFrameOfEveryGroupIsTheSameWholeNumberOfStepsAfterTheOneBefore) {
    for (const web::Group& g : web::web_groups()) {
        const double h = g.step_s;
        const uint64_t from_step = static_cast<uint64_t>(std::llround(g.from_s / h));
        uint64_t last = from_step;
        for (uint32_t k = 0; k < g.frames; ++k) {
            const uint64_t s = web::whole_frame_end_step(k, from_step, g.steps_per_frame);
            ASSERT_EQ(s - last, uint64_t{g.steps_per_frame}) << g.name << " frame " << k;
            last = s;
        }
        // The window the table names ends where its last frame does.
        const double end = web::window_end_s(g.from_s, g.frames, g.steps_per_frame, h);
        EXPECT_EQ(static_cast<uint64_t>(std::llround(end / h)), last) << g.name;
    }
    // The even spread this replaces: 450 frames over 0.9 to 1.5 s at 0.5 ms are 2.67 steps a frame, and the step
    // counts it gives are not all equal. This is the beat the groups no longer have.
    uint64_t lo = ~uint64_t{0}, hi = 0, prev = web::frame_end_step(0, 450, 0.9, 1.5, 0.0005);
    for (uint32_t k = 1; k < 450; ++k) {
        const uint64_t s = web::frame_end_step(k, 450, 0.9, 1.5, 0.0005);
        lo = std::min(lo, s - prev);
        hi = std::max(hi, s - prev);
        prev = s;
    }
    EXPECT_EQ(lo, uint64_t{2});
    EXPECT_EQ(hi, uint64_t{3});
    // The quad's developed wake stays inside the 1.5 s Physics measured: 1800 + 450 * 2 steps is 1.35 s.
    EXPECT_LE(web::window_end_s(0.9, 450, 2, web::kLiveStepS), 1.5);
}

TEST(FlowMovieWeb, TheTableHasTheSevenClipsAtThirtyFramesASecondAndOneRangeAScene) {
    const auto& clips = web::web_clips();
    ASSERT_EQ(clips.size(), std::size_t{7}) << "S7, the Taylor-Green clip, was dropped (L53)";
    const char* ids[] = {"S1", "S2", "S3", "S4", "S5", "S6", "S8"};
    const uint32_t frames[] = {450, 360, 360, 300, 300, 300, 300};
    for (std::size_t i = 0; i < clips.size(); ++i) {
        EXPECT_EQ(std::string(clips[i].id), ids[i]);
        EXPECT_EQ(clips[i].frames(), frames[i]) << ids[i];
        EXPECT_FALSE(std::string(clips[i].short_name).empty()) << ids[i];
    }
    for (const web::Clip& a : clips) {
        for (const web::Clip& b : clips) {
            if (a.scene == b.scene && a.quantity == b.quantity) {
                EXPECT_EQ(a.range_lo, b.range_lo) << a.id << " and " << b.id << " share a colour range";
                EXPECT_EQ(a.range_hi, b.range_hi) << a.id << " and " << b.id << " share a colour range";
            }
        }
    }
    const char* with_still[] = {"S1", "S3", "S4"};
    for (const web::Clip& c : clips) {
        bool want = false;
        for (const char* s : with_still) want = want || std::string(c.id) == s;
        EXPECT_EQ(c.still, want) << c.id;
    }
    EXPECT_NE(web::find_clip("S4"), nullptr);
    EXPECT_EQ(web::find_clip("S7"), nullptr);
    EXPECT_EQ(web::find_clip("S9"), nullptr);
}

TEST(FlowMovieWeb, EveryClipDrawsFromAGroupThatHoldsItsFramesAndTheGroupsAreTheWindows) {
    for (const web::Clip& c : web::web_clips()) {
        const web::Group* g = web::find_group(c.group);
        ASSERT_NE(g, nullptr) << c.id << " names a group that is not in the table";
        EXPECT_GE(g->frames, c.frames()) << c.id << ": its group's cache holds all its frames";
        EXPECT_GT(g->steps_per_frame, 0u) << c.id;
    }
    // One run a group: S5 and S6 share the quad's developed wake; S1, S2 and S8 the D1 still-air run from rest (S2
    // from its frame 0, S1 and S8 from frame 150); S3 and S4 the D1 side-wind run.
    EXPECT_EQ(web::find_clip("S5")->group, web::find_clip("S6")->group);
    EXPECT_EQ(web::find_clip("S1")->group, web::find_clip("S8")->group);
    EXPECT_EQ(web::find_clip("S1")->group, web::find_clip("S2")->group);
    EXPECT_EQ(web::find_clip("S3")->group, web::find_clip("S4")->group);
    EXPECT_NE(web::find_clip("S1")->group, web::find_clip("S3")->group);
    // S2 starts at frame 30 (the lead, 2026-11-17): the first 30 ms show the airframe alone, the wake not yet off the discs.
    EXPECT_EQ(web::find_clip("S2")->first_frame, 30u);
    EXPECT_EQ(web::find_clip("S1")->first_frame, 150u);
    EXPECT_EQ(web::find_clip("S8")->first_frame, 150u);
    // Each clip's frames end inside its group's cache, and S1 and S8 end at its last frame.
    for (const web::Clip& c : web::web_clips()) {
        EXPECT_LE(c.first_frame + c.frames(), web::find_group(c.group)->frames) << c.id;
    }
    EXPECT_EQ(web::find_clip("S1")->first_frame + web::find_clip("S1")->frames(), web::find_group("d1-still")->frames);
    EXPECT_EQ(web::find_group("quad-developed")->frames, 450u);
    EXPECT_DOUBLE_EQ(web::find_group("quad-developed")->from_s, 0.9);
    EXPECT_EQ(web::find_group("d1-crosswind")->steps_per_frame, 7u);
    EXPECT_EQ(web::find_group("d1-still")->steps_per_frame, 5u);
    EXPECT_DOUBLE_EQ(web::find_group("d1-still")->from_s, 0.0) << "from rest: S2's start-up is its frame 0";
    EXPECT_EQ(web::find_group("d1-still")->frames, 600u);
    EXPECT_EQ(web::find_group("nothing"), nullptr);
}

// The hero clips run on D1 at the film's step with the Smagorinsky term (the lead, 2026-11-10, L54): S1 and S8 in
// still air, S2 in the side wind; a frame is about a millisecond of simulated time, as the quad's were.
TEST(FlowMovieWeb, TheHeroClipsRunOnD1AtZeroPointTwoMillisecondsWithCsZeroPointOneSeven) {
    EXPECT_DOUBLE_EQ(web::kD1WebStepS, 0.0002);
    EXPECT_FLOAT_EQ(web::kD1WebSgsCs, 0.17f);
    for (const char* id : {"S1", "S2", "S8"}) EXPECT_TRUE(web::find_clip(id)->scene == web::Scene::d1_still) << id;
    for (const char* id : {"S3", "S4"}) EXPECT_TRUE(web::find_clip(id)->scene == web::Scene::d1) << id;
    for (const char* name : {"d1-still", "d1-crosswind"}) {
        const web::Group& g = *web::find_group(name);
        EXPECT_DOUBLE_EQ(g.step_s, web::kD1WebStepS) << name;
        const double ms_a_frame = static_cast<double>(g.steps_per_frame) * g.step_s * 1000.0;
        EXPECT_GE(ms_a_frame, 1.0) << name;
        EXPECT_LE(ms_a_frame, 1.5) << name;
    }
    EXPECT_DOUBLE_EQ(web::find_group("quad-developed")->step_s, 0.0005) << "the quad's film is as it was";
    // The windows end at 0.60 s (still air) and 0.504 s (side wind).
    const web::Group& still = *web::find_group("d1-still");
    const web::Group& wind = *web::find_group("d1-crosswind");
    EXPECT_NEAR(web::window_end_s(still.from_s, still.frames, still.steps_per_frame, still.step_s), 0.60, 1e-9);
    // S1 and S8 start at 0.15 s of it, S2 at 0, and S2 ends at 0.36 s.
    const double frame_s = static_cast<double>(still.steps_per_frame) * still.step_s;
    EXPECT_NEAR(web::find_clip("S1")->first_frame * frame_s, 0.15, 1e-9);
    EXPECT_NEAR(web::find_clip("S2")->frames() * frame_s, 0.36, 1e-9);
    EXPECT_NEAR(web::window_end_s(wind.from_s, wind.frames, wind.steps_per_frame, wind.step_s), 0.504, 1e-9);
}

// L59: a live film says its subgrid viscosity: LiveRun's line when something bound, else the peak nu_t on its own (a
// Cs 0.17 run where nothing bound would otherwise print nothing), and nothing at Cs 0.
TEST(FlowMovieWeb, ALiveFilmSaysItsPeakEddyViscosityEvenWhenNothingBound) {
    spade::analysis::LiveSgs none;
    EXPECT_EQ(flow_movie::sgs_note(none), "") << "Cs 0: nothing was met";
    spade::analysis::LiveSgs quiet;
    quiet.nu_t_max = 0.0031f;
    const std::string said = flow_movie::sgs_note(quiet);
    EXPECT_NE(said.find("nu_t up to 0.0031 m2/s"), std::string::npos) << said;
    EXPECT_NE(said.find("nothing held at the cap"), std::string::npos) << said;
    spade::analysis::LiveSgs bound = quiet;
    bound.capped_steps = 12;
    bound.capped_cell_steps = 40;
    const std::string line = flow_movie::sgs_note(bound);
    EXPECT_EQ(line, spade::analysis::sgs_health_line(bound)) << "LiveRun's own line when something bound";
    EXPECT_NE(line.find("held at the cap on 12 steps"), std::string::npos) << line;
}

// L60: the D1 cameras aim at the drone's COM, not the box's centre. The old box is symmetric about the drone, so the
// aim is where it was; in the deeper box (the drone 0.354 m below the top face, the floor 1.214 m below it) the box's
// centre is 0.43 m off the drone and the aim must not follow it.
TEST(FlowMovieWeb, TheD1CamerasAimAtTheDronesCentreOfMassNotTheBoxCentre) {
    const auto centre = [](glm::vec3 origin, float cell, uint32_t nx, uint32_t ny, uint32_t nz) {
        return origin + 0.5f * cell * glm::vec3(static_cast<float>(nx), static_cast<float>(ny), static_cast<float>(nz));
    };
    // kD1Grid: 240 x 177 x 168 at 4 mm, the drone 0.354 m above the floor and 0.48 m / 0.336 m from the x / z faces.
    const glm::vec3 old_centre = centre(glm::vec3(-0.48f, -0.354f, -0.336f), 0.004f, 240u, 177u, 168u);
    const glm::vec3 old_aim = web::subject_point(0.08f);
    EXPECT_NEAR(old_aim.x, old_centre.x, 1e-3f) << "the old box's centre was the drone's x";
    EXPECT_NEAR(old_aim.y, old_centre.y - 0.08f, 1e-3f) << "the old aim: the box centre, 0.08 m down";
    EXPECT_NEAR(old_aim.z, old_centre.z, 1e-3f);
    // L60's box: 240 x 392 x 168, the top face 0.354 m above the COM, the floor 1.214 m below it.
    const glm::vec3 deep_centre = centre(glm::vec3(-0.48f, -1.214f, -0.336f), 0.004f, 240u, 392u, 168u);
    EXPECT_NEAR(deep_centre.y, -0.43f, 1e-3f) << "the deeper box's centre is 0.43 m below the drone";
    EXPECT_FLOAT_EQ(web::subject_point(0.08f).y, -0.08f) << "the aim is the same point in either box";
    EXPECT_EQ(web::subject_point(), glm::vec3(0.0f)) << "no offset: the COM itself (S4)";
}

// L63: S1, S8 and S2 look down only 8 degrees from close in, so the deeper box's 1.214 m floor face (open: whatever the
// solve shows there is an artifact) stays below the bottom edge of every frame, with the subject at the 10% margin.
TEST(FlowMovieWeb, TheStillAirFramingKeepsTheFloorFaceBelowEveryFrame) {
    const glm::vec3 aim = web::subject_point(web::kD1StillAimBelowM);
    const auto still = [&](float radius, float azimuth) {
        return web::floor_top_ndc(aim, web::fit_distance(radius, kFov, kAspect, web::kMargin), azimuth,
                                  web::kD1StillElevationDeg, kFov);
    };
    // The subject: a sphere of kD1StillSubjectM at its fitted distance reaches 0.8 of the frame's half-height.
    const float d = web::fit_distance(web::kD1StillSubjectM, kFov, kAspect, web::kMargin);
    EXPECT_NEAR(web::kD1StillSubjectM / std::sqrt(d * d - web::kD1StillSubjectM * web::kD1StillSubjectM) /
                    std::tan(0.5f * kFov),
                1.0f - 2.0f * web::kMargin, 1e-3f);
    // S1: one orbit, the frames' own azimuths (450 frames).
    float worst_s1 = -9.0f;
    for (uint32_t k = 0; k < 450u; ++k) {
        worst_s1 = std::max(worst_s1, still(web::kD1StillSubjectM, web::loop_azimuth(web::kD1StillAzimuthDeg, 360.0f, k, 450u)));
    }
    EXPECT_LE(worst_s1, -1.06f) << "S1's floor top, NDC y (-1 is the bottom edge)";
    // S8: the swing out and back (a 60 degree sweep, 300 frames).
    float worst_s8 = -9.0f;
    for (uint32_t k = 0; k < 300u; ++k) {
        worst_s8 = std::max(worst_s8, still(web::kD1StillSubjectM, web::there_and_back_azimuth(web::kD1StillAzimuthDeg, 60.0f, k, 300u)));
    }
    EXPECT_LE(worst_s8, -1.06f) << "S8's floor top";
    // S2: the push-in from 0.45 m to 0.30 m, 360 frames, at a fixed azimuth.
    const float wide = web::fit_distance(web::kD1PushWideM, kFov, kAspect, web::kMargin);
    const float close = web::fit_distance(web::kD1PushCloseM, kFov, kAspect, web::kMargin);
    float worst_s2 = -9.0f;
    for (uint32_t k = 0; k < 360u; ++k) {
        worst_s2 = std::max(worst_s2, web::floor_top_ndc(aim, web::push_in_distance(wide, close, k, 360u),
                                                         web::kD1StillAzimuthDeg, web::kD1StillElevationDeg, kFov));
    }
    EXPECT_LE(worst_s2, -1.04f) << "S2's floor top";
    EXPECT_NEAR(wide, 1.073f, 1e-3f);
    EXPECT_NEAR(close, 0.715f, 1e-3f);
    // The test discriminates: the quad's old framing (0.55 m subject, 20 degrees) leaves the floor in frame.
    const float old_d = web::fit_distance(0.55f, kFov, kAspect, web::kMargin);
    EXPECT_GT(web::floor_top_ndc(aim, old_d, 25.0f, 20.0f, kFov), -0.8f);
    // A corner behind the camera's plane is not known to be out of frame.
    EXPECT_GT(web::floor_top_ndc(glm::vec3(0.0f, -2.0f, 0.0f), 0.1f, 0.0f, 80.0f, kFov), 1e9f);
}

TEST(FlowMovieWeb, ASwingOutAndBackStartsAndEndsAtRestAndLoops) {
    const uint32_t n = 300;
    EXPECT_FLOAT_EQ(web::there_and_back_azimuth(25.0f, 60.0f, 0, n), 25.0f);
    EXPECT_NEAR(web::there_and_back_azimuth(25.0f, 60.0f, n, n), 25.0f, 1e-4f);  // frame n would be frame 0
    EXPECT_NEAR(web::there_and_back_azimuth(25.0f, 60.0f, n / 2, n), 85.0f, 1e-3f);
    float peak_step = 0.0f;
    for (uint32_t k = 1; k < n; ++k) {
        const float s = std::abs(web::there_and_back_azimuth(0.0f, 60.0f, k, n) - web::there_and_back_azimuth(0.0f, 60.0f, k - 1, n));
        peak_step = std::max(peak_step, s);
        ASSERT_LE(web::there_and_back_azimuth(0.0f, 60.0f, k, n), 60.0f + 1e-4f);
    }
    EXPECT_LT(peak_step, 0.7f);  // never a fast turn: under 21 degrees a second at 30 fps
    EXPECT_LT(web::there_and_back_azimuth(0.0f, 60.0f, 1, n), 0.01f);  // it eases in
}

// The volume shows speed (the lead, 2026-11-10): |w| is a derivative and non-negative, so grid-scale ripple in the
// field rectifies into a fog; the colour rule is viridis and the caption says "speed".
TEST(FlowMovieWeb, TheVolumeClipShowsSpeedOverTheQuadsOneRangeAndItsCaptionSaysSpeed) {
    const web::Clip& s8 = *web::find_clip("S8");
    EXPECT_EQ(s8.quantity, web::Quantity::speed);
    EXPECT_EQ(s8.range_lo, 0.0f);
    EXPECT_EQ(s8.range_hi, 12.0f);
    EXPECT_EQ(s8.range_hi, web::find_clip("S1")->range_hi) << "one colour range a scene and quantity";
    EXPECT_TRUE(has(std::string(s8.shows), "speed"));
    EXPECT_FALSE(has(std::string(s8.shows), "ortic")) << "no vorticity claim in the caption";
}

TEST(FlowMovieWeb, OnlyAFullOrbitOrASwingBackLoopsTheCamera) {
    EXPECT_TRUE(web::find_clip("S1")->camera_loops());
    EXPECT_TRUE(web::find_clip("S8")->camera_loops());
    EXPECT_TRUE(has(web::loop_line(*web::find_clip("S8")), "swings out and back and loops"));
    for (const char* id : {"S2", "S3", "S4", "S5", "S6"}) {
        EXPECT_FALSE(web::find_clip(id)->camera_loops()) << id;
    }
    EXPECT_TRUE(has(web::loop_line(*web::find_clip("S1")), "completes one full orbit and loops"));
    EXPECT_TRUE(has(web::loop_line(*web::find_clip("S5")), "the camera is still"));
    EXPECT_TRUE(has(web::loop_line(*web::find_clip("S3")), "sweeps 180 degrees and does not return"));
    for (const web::Clip& c : web::web_clips()) {
        EXPECT_TRUE(has(web::loop_line(c), "flow does not")) << c.id << ": the flow is never claimed to loop";
    }
}

TEST(FlowMovieWeb, TheEncodeIsOneLibx264PassAtCrf15WithNoCaptionsAndNoAudio) {
    const std::vector<std::string> args = web::ffmpeg_web_args("ffmpeg", web::kWidth, web::kHeight, "out.mp4");
    const auto at = [&](const std::string& flag) -> std::string {
        for (std::size_t i = 0; i + 1 < args.size(); ++i) {
            if (args[i] == flag) return args[i + 1];
        }
        return "";
    };
    EXPECT_EQ(args.front(), "ffmpeg");
    EXPECT_EQ(args.back(), "out.mp4");
    EXPECT_EQ(at("-c:v"), "libx264");
    EXPECT_EQ(at("-crf"), "15");
    bool yuv = false;
    for (std::size_t i = 0; i + 1 < args.size(); ++i) yuv = yuv || (args[i] == "-pix_fmt" && args[i + 1] == "yuv420p");
    EXPECT_TRUE(yuv);
    EXPECT_EQ(at("-movflags"), "+faststart");
    EXPECT_EQ(at("-s"), "3840x2160");
    EXPECT_EQ(at("-r"), "30");
    bool no_audio = false;
    for (const std::string& a : args) {
        no_audio = no_audio || a == "-an";
        EXPECT_NE(a, "-vf") << "no caption filter";
    }
    EXPECT_TRUE(no_audio);
}

TEST(FlowMovieWeb, TheFileNameAndTheManifestLineAreTheBriefs) {
    EXPECT_EQ(web::web_file_name("S1", "rotor-wake-streamlines", "sim", "mp4"), "S1_rotor-wake-streamlines_sim.mp4");
    EXPECT_EQ(web::manifest_line("S1_rotor-wake-streamlines_sim.mp4", 3840, 2160, 15.0, "sim", "streamlines of a rotor wake"),
              "- S1_rotor-wake-streamlines_sim.mp4 | 3840x2160 | 15 | sim | streamlines of a rotor wake");
}

TEST(FlowMovieWeb, OnlyRawSpadeAndTheManifestMayBeWritten) {
    const fs::path raw = fs::path("C:/site/media/raw");
    const web::DeliveryGuard guard{raw};
    EXPECT_TRUE(guard.may_write(raw / "spade" / "S1_x_sim.mp4"));
    EXPECT_TRUE(guard.may_write(raw / "spade" / "S1_x_sim.md"));
    EXPECT_TRUE(guard.may_write(raw / "MANIFEST.md"));
    EXPECT_FALSE(guard.may_write(raw / "OTHER.md"));
    EXPECT_FALSE(guard.may_write(raw / "kat" / "K1.mp4"));
    EXPECT_FALSE(guard.may_write(raw / "spade" / ".." / "kat" / "K1.mp4"));
    EXPECT_FALSE(guard.may_write(raw / ".." / "page.html"));
    EXPECT_FALSE(guard.may_write(fs::path("C:/site/index.html")));
    EXPECT_FALSE(guard.may_write(raw / "spade"));  // the folder itself is not a file
}

TEST(FlowMovieWeb, TheCaptionNamesWhatItMustAndClaimsNothingElse) {
    const web::Clip* s3 = web::find_clip("S3");
    ASSERT_NE(s3, nullptr);
    web::CaptionInput in;
    in.clip = s3;
    in.commit = "abc123def456";
    in.date_utc = "2026-11-09 03:00 UTC";
    in.command = "flow_movie --web S3";
    in.ticket = "web-spade-S3";
    in.sim_seconds = 0.567;
    in.screen_seconds = 12.0;
    const std::string text = web::caption_text(in);
    EXPECT_TRUE(has(text, "abc123def456"));
    EXPECT_TRUE(has(text, "2026-11-09 03:00 UTC"));
    EXPECT_TRUE(has(text, "web-spade-S3"));
    EXPECT_TRUE(has(text, "job ticket web-spade-S3")) << "the ticket is the jobs service's (O25)";
    EXPECT_FALSE(has(text, "jobrun")) << "the old runner's name is gone from the caption";
    EXPECT_TRUE(has(text, "flow_movie --web S3"));
    EXPECT_TRUE(has(text, "Slow motion"));
    EXPECT_TRUE(has(text, "times slower than real time"));
    EXPECT_TRUE(has(text, "the camera sweeps 180 degrees and does not return to its start; the flow does not loop"));
    EXPECT_TRUE(has(text, "Colour shows relative speed, not validated speed"));
    EXPECT_TRUE(has(text, "crosswind setting supported but not validated"));
    EXPECT_TRUE(has(text, "the rotors do not respond to it"));
    EXPECT_TRUE(has(text, "the rotor model's push does not respond to the side wind, and the grid carries the wake downwind"));
    EXPECT_TRUE(has(text, "not a prediction of the thrust, power or attitude a real quad would need"));
    EXPECT_TRUE(has(text, "at 0.2 ms with a Smagorinsky subgrid viscosity (Cs 0.17)"));
    EXPECT_FALSE(has(text, "bit-equal")) << "the term is new on the device: no equality with the CPU is claimed";
    EXPECT_TRUE(has(text, "a single run on the device of record"));
    EXPECT_FALSE(has(text, "identical to the CPU"));
    const std::string standing = web::standing_caveats(*s3);
    EXPECT_FALSE(has(standing, "m/s")) << "no speed figures in the standing caveats";
    EXPECT_TRUE(has(web::standing_caveats(*web::find_clip("S5")), "inviscid")) << "the quad's CPU film";
    EXPECT_TRUE(has(web::standing_caveats(*web::find_clip("S3")), "steady wind from the side"));
    EXPECT_FALSE(has(web::standing_caveats(*web::find_clip("S2")), "wind from the side")) << "S2 is in still air";
    const std::string s1_caveats = web::standing_caveats(*web::find_clip("S1"));
    EXPECT_TRUE(has(s1_caveats, "rigid parts as solids in the flow at 4 mm"));
    EXPECT_TRUE(has(s1_caveats, "hover throttle in still air"));
    EXPECT_TRUE(has(s1_caveats, "Smagorinsky subgrid viscosity (Cs 0.17)"));
    EXPECT_FALSE(has(s1_caveats, "wind from the side")) << "S1 and S8 are in still air";
    EXPECT_FALSE(has(s1_caveats, "bit-equal"));
    EXPECT_TRUE(has(web::standing_caveats(*web::find_clip("S4")), "sign on the arms' tops has not been measured"));
    for (const web::Clip& c : web::web_clips()) {
        EXPECT_FALSE(has(web::standing_caveats(c), "m/s")) << c.id << ": no speed figures";
        EXPECT_TRUE(has(web::standing_caveats(c), "relative speed, not validated")) << c.id;
    }
    EXPECT_EQ(web::slow_motion_line(0.6, 12.0),
              "Slow motion: 0.0500 simulated seconds in each screen second (20.0 times slower than real time).");
}

TEST(FlowMovieWeb, ABlackenedSceneDrawsPureBlackOnTheCpuRenderer) {
    namespace render = spade::render;
    render::RenderScene scene;
    web::blacken(scene);
    EXPECT_EQ(scene.lighting.sky_zenith, glm::vec3(0.0f));
    EXPECT_EQ(scene.lighting.sky_horizon, glm::vec3(0.0f));
    constexpr uint32_t w = 64, h = 36;
    std::vector<uint8_t> bgrx(static_cast<std::size_t>(w) * h * 4u, 0xFFu);
    render::RenderTarget target{.pixels = std::span<uint8_t>(bgrx), .width = w, .height = h, .stride = w * 4u};
    render::RenderOptions options;
    options.shadows = false;
    options.overlays = false;
    render::Camera camera;
    ASSERT_TRUE(render::render(scene, camera, options, target).has_value());
    std::size_t lit = 0;
    for (std::size_t p = 0; p < bgrx.size(); p += 4u) lit += (bgrx[p] | bgrx[p + 1u] | bgrx[p + 2u]) != 0u ? 1u : 0u;
    EXPECT_EQ(lit, std::size_t{0}) << "every pixel's B, G and R are 0";
}

// --- the perf stopwatch (L74, Test/Docs' PERF.md) --------------------------------------------------------------

TEST(FlowMovieWeb, ThePerfMedianIsTheMiddleFrameAndOneSlowFrameDoesNotMoveIt) {
    EXPECT_EQ(web::median_of({}), 0.0);
    EXPECT_EQ(web::median_of({0.5}), 0.5);
    EXPECT_EQ(web::median_of({3.0, 1.0, 2.0}), 2.0);
    EXPECT_EQ(web::median_of({4.0, 1.0, 2.0, 3.0}), 2.5);  // an even count: the mean of the middle two
    EXPECT_EQ(web::median_of({0.6, 0.6, 0.6, 0.6, 9.0}), 0.6);  // the first frame's one-off cost is not the frame's cost
}

TEST(FlowMovieWeb, APerfLineIsTheNameTheValueAndTheUnit) {
    EXPECT_EQ(web::perf_line("rendering.web_frame_4k", 0.67149, "s"), "PERF rendering.web_frame_4k 0.6715 s");
    EXPECT_EQ(web::perf_line("rendering.diag_web_box_down", 0.032, "s"), "PERF rendering.diag_web_box_down 0.0320 s");
    EXPECT_EQ(web::web_cache_note("C:/v/cache/d1-still", 180, 123456789u),
              "PERF-NOTE web_cache C:/v/cache/d1-still 180 frames 123456789 bytes");
}

TEST(FlowMovieWeb, AWebRunPrintsTheFramesMedianAndEachPhaseUnderTheLedgersNames) {
    std::vector<web::FrameTimes> frames(3);
    const double frame[3] = {0.9, 0.6, 0.7};  // the whole loop body of each frame
    for (int i = 0; i < 3; ++i) {
        frames[i].frame = frame[i];
        frames[i].cache_read = 0.010 * (i + 1);
        frames[i].streamline_shot = 0.100;
        frames[i].gl_upload = 0.020;
        frames[i].render = 0.050;
        frames[i].readback = 0.080;
        frames[i].flip = 0.030;
        frames[i].box_down = 0.150;
        frames[i].pipe = 0.200;
    }
    const std::vector<std::string> lines = web::web_perf_lines(frames, 3.0);
    ASSERT_FALSE(lines.empty());
    EXPECT_EQ(lines.front(), "PERF rendering.web_frame_4k 0.7000 s");  // the median of 0.9, 0.6, 0.7, first
    const auto line_of = [&](const std::string& name) {
        for (const std::string& line : lines) {
            if (line.rfind("PERF rendering." + name + " ", 0) == 0) return line;
        }
        return std::string("(missing ") + name + ")";
    };
    EXPECT_EQ(line_of("diag_web_cache_read"), "PERF rendering.diag_web_cache_read 0.0200 s");
    EXPECT_EQ(line_of("diag_web_streamline_shot"), "PERF rendering.diag_web_streamline_shot 0.1000 s");
    EXPECT_EQ(line_of("diag_web_gl_upload"), "PERF rendering.diag_web_gl_upload 0.0200 s");
    EXPECT_EQ(line_of("diag_web_render"), "PERF rendering.diag_web_render 0.0500 s");
    EXPECT_EQ(line_of("diag_web_readback"), "PERF rendering.diag_web_readback 0.0800 s");
    EXPECT_EQ(line_of("diag_web_flip"), "PERF rendering.diag_web_flip 0.0300 s");
    EXPECT_EQ(line_of("diag_web_box_down"), "PERF rendering.diag_web_box_down 0.1500 s");
    EXPECT_EQ(line_of("diag_web_pipe"), "PERF rendering.diag_web_pipe 0.2000 s");
    // The encode's tail after the last frame, shared over the clip's frames: 3.0 s over 3 frames.
    EXPECT_EQ(line_of("diag_web_encode_tail"), "PERF rendering.diag_web_encode_tail 1.0000 s");
    EXPECT_TRUE(web::web_perf_lines({}, 1.0).empty());  // no frames, no figures
}

// --sgs-cs X (Physics' ask, L86): a diagnostic run of a D1 clip at another Smagorinsky Cs (0 turns the term off), so a
// still pair at one developed time shows Cameron what the term does. The default stays kD1WebSgsCs, and a run at any
// other Cs keeps its frames in a folder of its own: it can never be mistaken for, or overwrite, the master's cache.
TEST(FlowMovieWeb, TheSgsCsOptionIsParsedStrictlyAndNamesItsOwnCacheFolder) {
    ASSERT_TRUE(web::parse_sgs_cs("0").has_value());
    EXPECT_FLOAT_EQ(*web::parse_sgs_cs("0"), 0.0f);
    EXPECT_FLOAT_EQ(*web::parse_sgs_cs("0.17"), 0.17f);
    EXPECT_FLOAT_EQ(*web::parse_sgs_cs("0.25"), 0.25f);
    EXPECT_FLOAT_EQ(*web::parse_sgs_cs("1"), 1.0f);
    // Anything that is not one finite number from 0 to 1 is refused, whole: no trailing text, no blanks, no sign.
    for (const char* bad : {"", " ", "-0.1", "-0", "+0.1", "nan", "inf", "1.5", "0.17x", " 0.2", "0.2 ", "1e-1", "abc", "0,17"}) {
        EXPECT_FALSE(web::parse_sgs_cs(bad).has_value()) << "'" << bad << "'";
    }
    // The master's Cs names no folder suffix; any other Cs names its own.
    EXPECT_EQ(web::sgs_cs_suffix(web::kD1WebSgsCs), "");
    EXPECT_EQ(web::sgs_cs_suffix(0.0f), "-cs0");
    EXPECT_EQ(web::sgs_cs_suffix(0.25f), "-cs0.25");
    EXPECT_EQ(web::sgs_cs_suffix(0.1f), "-cs0.1");
    EXPECT_NE(web::sgs_cs_suffix(0.0f), web::sgs_cs_suffix(0.1f));
    // The option is for the D1 clips: S5 and S6 run the quad's CPU film, which has no subgrid term.
    for (const char* id : {"S1", "S2", "S3", "S4", "S8"}) EXPECT_TRUE(web::sgs_cs_applies(*web::find_clip(id))) << id;
    for (const char* id : {"S5", "S6"}) EXPECT_FALSE(web::sgs_cs_applies(*web::find_clip(id))) << id;
}

// L106c (the lead, 2026-11-19): the website film at the L106 config. --cell-mm X is the D1 box's cell size (only 2.5, the X500's box, with
// --drone x500 on a still-air clip); --step-us N is the solver step in whole microseconds (50 is L106's 0.05 ms), for a --window run, whose frames
// are spread over the window and so do not fix a step count. Both parse strictly, name their own cache folder, and change nothing when absent.
TEST(FlowMovieWeb, TheCellAndStepOptionsAreParsedStrictlyAndRefusedWhereTheyDoNotApply) {
    ASSERT_TRUE(web::parse_cell_mm("2.5").has_value());
    EXPECT_FLOAT_EQ(*web::parse_cell_mm("2.5"), 2.5f);
    EXPECT_FLOAT_EQ(*web::parse_cell_mm("4"), 4.0f);
    for (const char* bad : {"", " ", "0", "0.0", "-2.5", "+2.5", "nan", "inf", "2.5x", " 2.5", "2.5 ", "1e1", "2,5", "abc", "11", "100"}) {
        EXPECT_FALSE(web::parse_cell_mm(bad).has_value()) << "'" << bad << "'";
    }
    ASSERT_TRUE(web::parse_step_us("50").has_value());
    EXPECT_EQ(*web::parse_step_us("50"), 50u);
    EXPECT_EQ(*web::parse_step_us("1"), 1u);
    EXPECT_EQ(*web::parse_step_us("1000"), 1000u);
    for (const char* bad : {"", " ", "0", "-50", "+50", "50.5", "50us", "5e1", " 50", "50 ", "1001", "abc", "99999999999"}) {
        EXPECT_FALSE(web::parse_step_us(bad).has_value()) << "'" << bad << "'";
    }
    // The cell option: 2.5 with the X500 on a still-air clip, and nothing else, each refusal naming what is supported.
    EXPECT_EQ(web::cell_mm_refusal(2.5f, "x500", true), "");
    for (const std::string& why : {web::cell_mm_refusal(4.0f, "x500", true), web::cell_mm_refusal(2.5f, "reference_quad", true),
                                   web::cell_mm_refusal(2.5f, "x500", false)}) {
        EXPECT_NE(why.find("--cell-mm"), std::string::npos) << why;
        EXPECT_NE(why.find("2.5"), std::string::npos) << why;
        EXPECT_NE(why.find("x500"), std::string::npos) << why;
    }
    // The box comes from the drone entry: the X500 declares its 2.5 mm box (its hold is the harness's own, so no hub height), the other drones declare none, and the
    // refusal for a drone without one says so.
    ASSERT_NE(web::find_drone("x500"), nullptr);
    EXPECT_FLOAT_EQ(web::find_drone("x500")->fine_cell_mm, 2.5f);
    EXPECT_FLOAT_EQ(web::find_drone("x500")->hub_above_origin_m, 0.0f);
    for (const char* none : {"reference_quad", "phantom3_class"}) {
        ASSERT_NE(web::find_drone(none), nullptr) << none;
        EXPECT_FLOAT_EQ(web::find_drone(none)->fine_cell_mm, 0.0f) << none << " declares no fine box";
        const std::string why = web::cell_mm_refusal(2.5f, none, true);
        EXPECT_NE(why.find("no fine box"), std::string::npos) << why;
    }
    // The step option is for a --window run: the group's frames are 5 whole steps at 0.2 ms.
    EXPECT_EQ(web::step_us_refusal(50u, true), "");
    EXPECT_NE(web::step_us_refusal(50u, false).find("--window"), std::string::npos);
    // A run at another cell or step keeps its frames in a folder of its own, as another Cs does.
    EXPECT_EQ(web::cell_step_stem_suffix(std::nullopt, std::nullopt), "");
    EXPECT_EQ(web::cell_step_stem_suffix(2.5f, 50u), "-cell2.5-step50us");
    EXPECT_EQ(web::cell_step_stem_suffix(2.5f, std::nullopt), "-cell2.5");
    EXPECT_EQ(web::cell_step_stem_suffix(std::nullopt, 50u), "-step50us");
    EXPECT_NE(web::cell_step_stem_suffix(2.5f, 50u), web::cell_step_stem_suffix(2.5f, 100u));
}

// The film's caption says what it is (L106h, Oversight O101): the X500's rotors are 10 inch, not 13; a --lines film's rotors are actuator LINES with the fitted
// blade polar, never "discs of fixed thrust and swirl"; a --particles film SHOWS air points (and the speed volume only when --volume put it there); and
// the command line carries no user path (--out and --cache-dir show from build-ninja/ on, else the folder's own name).
TEST(FlowMovieWeb, TheCaptionSaysTenInchLinesAndPointsAndNamesNoUserPath) {
    const web::Drone& x500 = *web::find_drone("x500");
    EXPECT_NE(std::string(x500.description).find("10 inch"), std::string::npos) << x500.description;
    EXPECT_EQ(std::string(x500.description).find("13 inch"), std::string::npos) << x500.description;

    const web::Clip& s8 = *web::find_clip("S8");
    const std::string discs = web::standing_caveats(s8, 2.5f, 50u);
    EXPECT_NE(discs.find("actuator discs"), std::string::npos) << "no --lines: the discs' words, as they were";
    const std::string lines = web::standing_caveats(s8, 2.5f, 50u, true);
    EXPECT_NE(lines.find("actuator lines"), std::string::npos) << lines;
    EXPECT_EQ(lines.find("actuator discs"), std::string::npos) << lines;
    EXPECT_EQ(lines.find("fixed thrust and swirl"), std::string::npos) << lines;
    EXPECT_NE(lines.find("fitted blade polar"), std::string::npos) << lines;
    EXPECT_NE(lines.find("a visualisation of the air, not a prediction of the thrust"), std::string::npos) << "the stand-in sentence stays: " << lines;

    web::CaptionInput in;
    in.clip = &s8;
    in.drone = &x500;
    in.lines = true;
    in.particles = true;
    in.command = "flow_movie --web S8 --drone x500 --out C:/Users/Someone/Projects/spade-wt/rendering-film/build-ninja/film-l106c-film --cache-dir D:/work/cache/one --particles";
    const std::string points = web::caption_text(in);
    EXPECT_NE(points.find("- Shows: Air points"), std::string::npos) << points;
    EXPECT_EQ(points.find("speed volume"), std::string::npos) << "no --volume: the volume is not claimed: " << points;
    EXPECT_EQ(points.find("actuator discs"), std::string::npos) << points;
    EXPECT_NE(points.find("--out build-ninja/film-l106c-film"), std::string::npos) << points;
    EXPECT_NE(points.find("--cache-dir one"), std::string::npos) << points;
    EXPECT_EQ(points.find("Someone"), std::string::npos) << points;
    EXPECT_EQ(points.find("D:/work"), std::string::npos) << points;
    in.volume = true;
    EXPECT_NE(web::caption_text(in).find("over the relative-speed volume"), std::string::npos) << "--volume: the volume is claimed";
    web::CaptionInput old;
    old.clip = &s8;
    old.command = "flow_movie --web S8";
    EXPECT_NE(web::caption_text(old).find("Relative speed of the wake of four actuator discs"), std::string::npos) << "an old film's Shows line is as it was";
}

// --volume (L106h): the S8 particle look draws the points ALONE (its view has no flow layer), so a "volume plus particles" film needs the speed volume under
// the points. --volume adds that layer to the --particles and --particles-preview views; alone it has nothing to add it to, and a film with it keeps a folder of
// its own as every other look does.
TEST(FlowMovieWeb, VolumeIsForTheParticleViewsAndHasAFolderOfItsOwn) {
    EXPECT_TRUE(web::volume_with_particles_refusal(false, false, false).empty()) << "no --volume: nothing to say";
    EXPECT_TRUE(web::volume_with_particles_refusal(true, true, false).empty());
    EXPECT_TRUE(web::volume_with_particles_refusal(true, false, true).empty());
    const std::string alone = web::volume_with_particles_refusal(true, false, false);
    EXPECT_NE(alone.find("--volume"), std::string::npos) << alone;
    EXPECT_NE(alone.find("--particles"), std::string::npos) << alone;
    EXPECT_EQ(web::volume_stem_suffix(false), "");
    EXPECT_EQ(web::volume_stem_suffix(true), "-volume");
}

// --vorticity-cloud under a streamed --window run (L106i, Oversight O113): the X500 film's main layer is the purple-blue vorticity cloud (no particles). The cloud
// is allowed with a --window run that streams, as --particles is; the Q SURFACES keep their old rules (S2 and S8, a redraw of kept frames, no particle look),
// and the particle looks stay a different look from --q-surfaces and --vorticity-cloud.
TEST(FlowMovieWeb, TheVorticityCloudStreamsAWindow) {
    // nasa_refusal(s2_or_s8, window, still_redraw, stream, particles, particles_preview, cloud)
    EXPECT_EQ(web::nasa_refusal(true, false, false, false, false, false, false), "") << "--q-surfaces on its own: the group's own run, as before";
    EXPECT_EQ(web::nasa_refusal(true, true, true, false, false, false, false), "") << "a window redraw of kept frames, as before";
    EXPECT_EQ(web::nasa_refusal(true, true, true, false, false, false, true), "") << "a redraw of the cloud";
    EXPECT_EQ(web::nasa_refusal(true, true, false, true, false, false, true), "") << "the streamed cloud film: window, stream, cloud";
    EXPECT_EQ(web::nasa_refusal(true, false, false, true, false, false, true), "") << "a streamed run of the group's own window";

    const std::string not_clip = web::nasa_refusal(false, false, false, false, false, false, false);
    EXPECT_NE(not_clip.find("S2 and S8"), std::string::npos) << not_clip;
    const std::string no_stream = web::nasa_refusal(true, true, false, false, false, false, true);
    EXPECT_NE(no_stream.find("--window"), std::string::npos) << no_stream;
    EXPECT_NE(no_stream.find("--stream"), std::string::npos) << no_stream;
    const std::string surfaces = web::nasa_refusal(true, true, false, true, false, false, false);
    EXPECT_NE(surfaces.find("--vorticity-cloud"), std::string::npos) << "the Q surfaces do not stream a window: " << surfaces;
    const std::string points = web::nasa_refusal(true, true, false, true, true, false, true);
    EXPECT_NE(points.find("particle"), std::string::npos) << "the cloud and the points are different looks: " << points;
    const std::string preview = web::nasa_refusal(true, false, false, false, false, true, true);
    EXPECT_NE(preview.find("particle"), std::string::npos) << preview;
}

// O158: the FPV tubes film is a --window run (the window 0.200 to 0.235 s) that streams, and its main layer is the --q-surfaces tubes in the pressure colour (--pressure-colour), not the
// cloud. nasa_refusal let a streamed --window run through for the cloud only, so the film as planned was refused ('--q-surfaces is not for a --window run'). The tubes stream a window too;
// the Q surfaces on their own still do not.
TEST(FlowMovieWeb, ThePressureColouredTubesStreamAWindowAsTheCloudDoes) {
    // nasa_refusal(s2_or_s8, window, still_redraw, stream, particles, particles_preview, cloud, tubes)
    EXPECT_EQ(web::nasa_refusal(true, true, false, true, false, false, false, /*tubes=*/true), "") << "the streamed tubes film: window, stream, tubes";
    EXPECT_EQ(web::nasa_refusal(true, false, false, true, false, false, false, true), "") << "a streamed run of the group's own window";
    const std::string no_stream = web::nasa_refusal(true, true, false, false, false, false, false, true);
    EXPECT_NE(no_stream.find("--window"), std::string::npos) << "a window needs the stream for the tubes too: " << no_stream;
    EXPECT_NE(no_stream.find("--stream"), std::string::npos) << no_stream;
    const std::string plain = web::nasa_refusal(true, true, false, true, false, false, false, false);
    EXPECT_NE(plain.find("--vorticity-cloud"), std::string::npos) << "the Q surfaces without --pressure-colour still do not stream a window: " << plain;
    const std::string points = web::nasa_refusal(true, true, false, true, true, false, false, true);
    EXPECT_NE(points.find("particle"), std::string::npos) << "the tubes and the points are different looks: " << points;
}

// The caption of a vorticity-cloud film says what the colour is: vorticity (the local spin of the air), blue low to magenta high, never "relative speed" or the
// speed film's "Relative speed of the wake"; the stand-in sentence stays; and a film without --vorticity-cloud keeps its words.
TEST(FlowMovieWeb, TheCloudFilmsCaptionSaysVorticityNotSpeed) {
    const web::Clip& s8 = *web::find_clip("S8");
    const std::string speed = web::standing_caveats(s8, 2.5f, 50u, true);
    EXPECT_NE(speed.find("Colour shows relative speed"), std::string::npos) << "no cloud: the words as they were: " << speed;
    const std::string cloud = web::standing_caveats(s8, 2.5f, 50u, true, true);
    EXPECT_EQ(cloud.find("relative speed"), std::string::npos) << cloud;
    EXPECT_NE(cloud.find("Colour shows vorticity"), std::string::npos) << cloud;
    EXPECT_NE(cloud.find("blue low to magenta high"), std::string::npos) << cloud;
    EXPECT_NE(cloud.find("a visualisation of the air, not a prediction of the thrust"), std::string::npos) << "the stand-in sentence stays: " << cloud;
    EXPECT_NE(cloud.find("fitted blade polar"), std::string::npos) << cloud;

    web::CaptionInput in;
    in.clip = &s8;
    in.drone = web::find_drone("x500");
    in.lines = true;
    in.cloud = true;
    in.command = "flow_movie --web S8 --drone x500 --vorticity-cloud";
    const std::string text = web::caption_text(in);
    EXPECT_NE(text.find("- Shows: The vorticity of the air"), std::string::npos) << text;
    EXPECT_NE(text.find("four actuator lines"), std::string::npos) << text;
    EXPECT_EQ(text.find("elative speed"), std::string::npos) << text;
    EXPECT_EQ(text.find("actuator discs"), std::string::npos) << text;
    web::CaptionInput old;
    old.clip = &s8;
    old.command = "flow_movie --web S8";
    EXPECT_NE(web::caption_text(old).find("Relative speed of the wake of four actuator discs"), std::string::npos) << "a film without the cloud keeps its words";
}

// --surface-pressure (O124): the third X500 website clip, the air pressure on the airframe's surfaces. An S8 look only; like the cloud it streams a --window run
// (or redraws kept frames), and it is a different look from --q-surfaces, --vorticity-cloud and the particle looks.
TEST(FlowMovieWeb, ThePressureFilmIsAnS8LookThatStreamsAWindow) {
    // surface_pressure_refusal(s8, window, still_redraw, stream, particles, particles_preview, nasa)
    EXPECT_EQ(web::surface_pressure_refusal(true, false, false, false, false, false, false), "") << "the group's own run";
    EXPECT_EQ(web::surface_pressure_refusal(true, true, false, true, false, false, false), "") << "the streamed film: window and stream";
    EXPECT_EQ(web::surface_pressure_refusal(true, true, true, false, false, false, false), "") << "a window redraw of kept frames";

    const std::string not_s8 = web::surface_pressure_refusal(false, false, false, false, false, false, false);
    EXPECT_NE(not_s8.find("S8"), std::string::npos) << not_s8;
    const std::string no_stream = web::surface_pressure_refusal(true, true, false, false, false, false, false);
    EXPECT_NE(no_stream.find("--window"), std::string::npos) << no_stream;
    EXPECT_NE(no_stream.find("--stream"), std::string::npos) << no_stream;
    EXPECT_NE(web::surface_pressure_refusal(true, true, false, true, true, false, false).find("particle"), std::string::npos);
    EXPECT_NE(web::surface_pressure_refusal(true, true, false, true, false, true, false).find("particle"), std::string::npos);
    EXPECT_NE(web::surface_pressure_refusal(true, true, false, true, false, false, true).find("--q-surfaces"), std::string::npos);
}

// --surface-shade (O124): the pressure colour lit for shape; it is a way of drawing --surface-pressure, so it needs it.
TEST(FlowMovieWeb, TheShadedPressureLookNeedsThePressureFilm) {
    EXPECT_EQ(web::surface_shade_refusal(false, false), "");
    EXPECT_EQ(web::surface_shade_refusal(false, true), "");
    EXPECT_EQ(web::surface_shade_refusal(true, true), "");
    const std::string alone = web::surface_shade_refusal(true, false);
    EXPECT_NE(alone.find("--surface-shade"), std::string::npos) << alone;
    EXPECT_NE(alone.find("--surface-pressure"), std::string::npos) << alone;
}

// The pressure film draws surfaces only: no wake is drawn, so the wake fade (the soft edge that hides the box's cut) does not apply.
TEST(FlowMovieWeb, ThePressureFilmDrawsNoWakeFade) {
    EXPECT_TRUE(web::web_fade_applies("S8", false, false, false, false)) << "the speed volume keeps its fade";
    EXPECT_FALSE(web::web_fade_applies("S8", false, false, false, false, true)) << "the pressure film has no wake to fade";
}

// The caption of a pressure film says what the colour is: the air's pressure on the surfaces, blue below ambient to red above, no figures; first order in the cell
// size, so where the push and the suction are and not validated magnitudes; never "relative speed" or vorticity. The stand-in sentence stays.
TEST(FlowMovieWeb, ThePressureFilmsCaptionSaysPressureOnTheSurfaces) {
    const web::Clip& s8 = *web::find_clip("S8");
    const std::string pressure = web::standing_caveats(s8, 2.5f, 50u, true, false, true);
    EXPECT_EQ(pressure.find("relative speed"), std::string::npos) << pressure;
    EXPECT_EQ(pressure.find("vorticity"), std::string::npos) << pressure;
    EXPECT_NE(pressure.find("Colour shows pressure on the surfaces"), std::string::npos) << pressure;
    EXPECT_NE(pressure.find("blue below the air's ambient pressure to red above"), std::string::npos) << pressure;
    EXPECT_NE(pressure.find("no pressure or speed figures"), std::string::npos) << pressure;
    EXPECT_NE(pressure.find("not validated magnitudes"), std::string::npos) << pressure;
    EXPECT_NE(pressure.find("inside the airframe's body, with no air nearby in the simulation, are drawn in their material colour"), std::string::npos)
        << "the parts the flow has no air beside keep their colour, and the caption says so: " << pressure;
    EXPECT_NE(pressure.find("a visualisation of the air, not a prediction of the thrust"), std::string::npos) << "the stand-in sentence stays: " << pressure;
    EXPECT_NE(pressure.find("fitted blade polar"), std::string::npos) << pressure;
    EXPECT_NE(web::standing_caveats(s8, 2.5f, 50u, true).find("Colour shows relative speed"), std::string::npos) << "no pressure: the words as they were";
    // the range is fixed and symmetric about the still air's pressure, in the disc loading's units (Oversight, O124); the shaded look says it is lit for shape
    EXPECT_NE(pressure.find("The colour range is fixed at +-"), std::string::npos) << pressure;
    EXPECT_NE(pressure.find("of the disc loading, symmetric about the still air's pressure"), std::string::npos) << pressure;
    EXPECT_EQ(pressure.find("lit for shape"), std::string::npos) << "unshaded: flat colour, no claim of light: " << pressure;
    const std::string shaded = web::standing_caveats(s8, 2.5f, 50u, true, false, true, true);
    EXPECT_NE(shaded.find("lit for shape; the colour is the pressure"), std::string::npos) << shaded;

    web::CaptionInput in;
    in.clip = &s8;
    in.drone = web::find_drone("x500");
    in.lines = true;
    in.pressure = true;
    in.command = "flow_movie --web S8 --drone x500 --surface-pressure";
    const std::string text = web::caption_text(in);
    EXPECT_NE(text.find("- Shows: The air pressure on the surfaces"), std::string::npos) << text;
    EXPECT_NE(text.find("four actuator lines"), std::string::npos) << text;
    EXPECT_EQ(text.find("elative speed"), std::string::npos) << text;
    EXPECT_EQ(text.find("vorticity"), std::string::npos) << text;
    EXPECT_EQ(text.find("actuator discs"), std::string::npos) << text;
}

// The .md's title follows the look (the lead, O124: the pressure film's master was titled by the S8 clip's fallback, "a volume render of the rotor wake"). A
// --surface-pressure S8 names the pressure on the airframe and never says "volume render"; a --vorticity-cloud S8 names the vorticity cloud; the plain S8, and every
// other clip, keeps its clip's title.
// A blades film's title says the pressure is BESIDE the rotor blades, not on them (the colour is the air pressure the rotor model makes beside them, Oversight's approved claim).
TEST(FlowMovieWeb, ABladesFilmsTitleSaysBesideTheRotorBlades) {
    const web::Clip& s8 = *web::find_clip("S8");
    const web::Drone& x500 = *web::find_drone("x500");
    EXPECT_EQ(web::look_title(s8, x500, false, false, true, true), "Open-source quadcopter in hover: the air pressure on the airframe and beside the rotor blades");
    EXPECT_EQ(web::look_title(s8, x500, false, false, true, false), "Open-source quadcopter in hover: the air pressure on the airframe in the rotor wake") << "blades off: as it was";
    web::CaptionInput in;
    in.clip = &s8;
    in.drone = &x500;
    in.lines = true;
    in.pressure = true;
    in.blades = true;
    in.command = "flow_movie --web S8 --drone x500";
    const std::string text = web::caption_text(in);
    EXPECT_EQ(text.substr(0, text.find('\n')), "# Open-source quadcopter in hover: the air pressure on the airframe and beside the rotor blades") << text;
}

// What is the drone's own in a blades film's words comes from its entry: the blades' range (and the gain that reads it), what the blades are called, what the pressure is on,
// and any card lines of its own; the X500's entry holds the words and +-6 it had, so its captions do not change.
TEST(FlowMovieWeb, ABladesFilmsDroneSpecificWordsAndRangeComeFromTheDroneEntry) {
    const web::Clip& s8 = *web::find_clip("S8");
    const web::Drone& x500 = *web::find_drone("x500");
    EXPECT_FLOAT_EQ(x500.blade_cp_range, web::kBladePressureCpRange);
    EXPECT_FLOAT_EQ(web::blade_flow_gain(x500.blade_cp_range), web::blade_flow_gain());
    EXPECT_FLOAT_EQ(web::blade_flow_gain(3.5f), web::kSurfacePressureCpRange / 3.5f);

    web::CaptionInput in;
    in.clip = &s8;
    in.drone = &x500;
    in.lines = true;
    in.pressure = true;
    in.shaded = true;
    in.blades = true;
    in.command = "flow_movie --web S8 --drone x500";
    const std::string plain = web::caption_text(in);
    EXPECT_NE(plain.find("of the disc loading on the parts and at +-6 of the disc loading on the blades"), std::string::npos) << plain;
    EXPECT_NE(plain.find("their blades are the kit's real blades"), std::string::npos) << plain;
    EXPECT_NE(plain.find("(the frame, arms, legs, boards and motors)"), std::string::npos) << plain;

    web::Drone other = x500;
    other.blade_cp_range = 3.5f;
    other.blade_words = "generated three-blade stand-in blades";
    other.parts_words = "the frame, stack, motors and battery";
    other.card_extra = "Propellers: a stand-in for the kit's own.";
    in.drone = &other;
    const std::string own = web::caption_text(in);
    EXPECT_NE(own.find("+-3.5 of the disc loading on the blades"), std::string::npos) << own;
    EXPECT_NE(own.find("their blades are generated three-blade stand-in blades"), std::string::npos) << own;
    EXPECT_NE(own.find("(the frame, stack, motors and battery)"), std::string::npos) << own;
    EXPECT_NE(own.find("\n- Propellers: a stand-in for the kit's own.\n"), std::string::npos) << own;
    EXPECT_EQ(plain.find("Propellers:"), std::string::npos) << "the X500 has no card line of its own";
}

TEST(FlowMovieWeb, TheCaptionsTitleFollowsTheLook) {
    const web::Clip& s8 = *web::find_clip("S8");
    auto first_line = [](const std::string& text) { return text.substr(0, text.find('\n')); };
    web::CaptionInput in;
    in.clip = &s8;
    in.drone = web::find_drone("x500");
    in.lines = true;
    in.command = "flow_movie --web S8 --drone x500";

    in.pressure = true;
    const std::string pressure = web::caption_text(in);
    EXPECT_EQ(first_line(pressure), "# Open-source quadcopter in hover: the air pressure on the airframe in the rotor wake") << pressure;
    EXPECT_EQ(pressure.find("volume render"), std::string::npos) << "a pressure film is not a volume render: " << pressure;
    in.pressure = false;

    in.cloud = true;
    const std::string cloud = web::caption_text(in);
    EXPECT_EQ(first_line(cloud), "# Open-source quadcopter in hover: the vorticity cloud of the rotor wake") << cloud;
    EXPECT_EQ(cloud.find("volume render"), std::string::npos) << cloud;
    in.cloud = false;

    EXPECT_EQ(first_line(web::caption_text(in)), "# Open-source quadcopter in hover: a volume render of the rotor wake") << "the plain S8: the clip's own title";

    // a look flag on another clip changes nothing: the title is that clip's
    const web::Clip& s4 = *web::find_clip("S4");
    web::CaptionInput other;
    other.clip = &s4;
    other.pressure = true;
    other.command = "flow_movie --web S4";
    EXPECT_EQ(first_line(web::caption_text(other)), "# " + web::clip_title(s4, web::default_drone()));
}

// THE PRESSURE FILM WITH REAL BLADES (O128, O129). The parts' range is +-0.4 of the disc loading (the stronger colours: the developed film's arm strips saturate and
// the blue tail turns clearly blue). The blades read the air beside them on their OWN fixed range, so the colouring's range over the blades' is a gain on the blade
// items (DrawItem::flow_gain): blade_flow_gain() = kSurfacePressureCpRange / kBladePressureCpRange.
TEST(FlowMovieWeb, ThePartsRangeIsPointFourAndTheBladesOwnRangeIsAGainOnTheBladeItems) {
    EXPECT_FLOAT_EQ(web::kSurfacePressureCpRange, 0.4f) << "the stronger colours, O129";
    // measured from the blades' own test stills (steps 600 and 655, a quarter turn apart, the 70 degree start camera, 38,534 blade pixels over the background): the blade colour is the
    // air pressure beside the blade on its seen (upper) face, all suction: C_p p1 -7.06, p5 -6.37, p25 -4.11, p50 -1.98, p95 -0.28, min -7.4, max -0.03. +-6 clips 8.3% of those pixels
    // (the blade roots, at the blue end) and uses the map's whole blue half; +-7 would clip 1.1%, +-9.75 (the arms' 1.5 x p95 rule) none and waste the ramp (the stronger colours, O129).
    EXPECT_FLOAT_EQ(web::kBladePressureCpRange, 6.0f);
    EXPECT_FLOAT_EQ(web::blade_flow_gain(), web::kSurfacePressureCpRange / web::kBladePressureCpRange);
    const web::Clip& s8 = *web::find_clip("S8");
    EXPECT_NE(web::standing_caveats(s8, 2.5f, 50u, true, false, true, true).find("The colour range is fixed at +-0.4 of the disc loading"), std::string::npos);
}

// The caption of a blades-mode pressure film says plainly what the blade colour is and is not, the rotor angle, and both ranges; the blades-off caption is as it was.
TEST(FlowMovieWeb, TheBladesFilmsCaptionSaysWhatTheBladeColourIsAndBothRanges) {
    const web::Clip& s8 = *web::find_clip("S8");
    const std::string blades = web::standing_caveats(s8, 2.5f, 50u, true, false, true, true, true);
    EXPECT_NE(blades.find("drawn at the simulation's rotor angle"), std::string::npos) << blades;
    EXPECT_NE(blades.find("the air pressure the rotor model makes beside the blades, spread over about 5 mm"), std::string::npos) << blades;
    EXPECT_NE(blades.find("not a pressure resolved on the blade surface"), std::string::npos) << blades;
    EXPECT_NE(blades.find("+-0.4 of the disc loading on the parts"), std::string::npos) << blades;
    EXPECT_NE(blades.find("of the disc loading on the blades"), std::string::npos) << blades;
    EXPECT_NE(blades.find("each fixed, symmetric about the still air's pressure"), std::string::npos) << blades;
    EXPECT_NE(blades.find("a visualisation of the air, not a prediction of the thrust"), std::string::npos) << "the stand-in sentence stays: " << blades;
    EXPECT_NE(blades.find("inside the airframe's body, with no air nearby in the simulation, are drawn in their material colour"), std::string::npos) << blades;
    EXPECT_EQ(blades.find("which have no surface"), std::string::npos) << "the blades are drawn and coloured: " << blades;
    EXPECT_EQ(blades.find("no pressure colour"), std::string::npos) << blades;
    EXPECT_EQ(blades.find("relative speed"), std::string::npos) << blades;

    const std::string arms_only = web::standing_caveats(s8, 2.5f, 50u, true, false, true, true, false);
    EXPECT_NE(arms_only.find("which have no surface, so they carry no pressure colour"), std::string::npos) << "blades off: the words as they were";
    EXPECT_EQ(arms_only.find("on the blades"), std::string::npos) << arms_only;

    web::CaptionInput in;
    in.clip = &s8;
    in.drone = web::find_drone("x500");
    in.lines = true;
    in.pressure = true;
    in.shaded = true;
    in.blades = true;
    in.command = "flow_movie --web S8 --drone x500 --surface-pressure --prop-blur mode=blades";
    const std::string text = web::caption_text(in);
    EXPECT_NE(text.find("- Shows: The air pressure on the surfaces of the open-source quadcopter's rigid parts and on its rotor blades, drawn at the simulation's rotor angle"), std::string::npos) << text;
    EXPECT_EQ(text.find("volume render"), std::string::npos) << text;
    EXPECT_EQ(web::shows_line(s8, true, false, false, false, true, false).find("rotor blades"), std::string::npos) << "blades off: as it was";
}

// The caption's standing caveats say the cell and the step the film ran at: today's are 4 mm and 0.2 ms, and a --cell-mm 2.5 --step-us 50 film says
// 2.5 mm and 0.05 ms, in the same words, so a caption never states another run's numbers. Defaults leave the words as they were.
TEST(FlowMovieWeb, TheCaptionStatesTheCellAndStepTheFilmRanAt) {
    const web::Clip& s8 = *web::find_clip("S8");
    const std::string today = web::standing_caveats(s8);
    EXPECT_NE(today.find("in the flow at 4 mm"), std::string::npos) << today;
    EXPECT_NE(today.find("at 0.2 ms with a Smagorinsky"), std::string::npos) << today;
    EXPECT_NE(today.find("the 4 mm cells cannot hold"), std::string::npos) << today;
    const std::string film = web::standing_caveats(s8, 2.5f, 50u);
    EXPECT_NE(film.find("in the flow at 2.5 mm"), std::string::npos) << film;
    EXPECT_NE(film.find("at 0.05 ms with a Smagorinsky"), std::string::npos) << film;
    EXPECT_NE(film.find("the 2.5 mm cells cannot hold"), std::string::npos) << film;
    EXPECT_EQ(film.find("4 mm"), std::string::npos) << "no other run's number: " << film;
    EXPECT_EQ(film.find("0.2 ms"), std::string::npos) << film;
    EXPECT_NE(film.find("a visualisation of the air, not a prediction of the thrust"), std::string::npos) << film;
    web::CaptionInput in;
    in.clip = &s8;
    in.cell_mm = 2.5f;
    in.step_us = 50u;
    EXPECT_NE(web::caption_text(in).find("at 0.05 ms"), std::string::npos);
    web::CaptionInput plain;
    plain.clip = &s8;
    EXPECT_NE(web::caption_text(plain).find("at 0.2 ms"), std::string::npos) << "a caption with no knobs says today's numbers";
}

// --particles with --window: the points are carried frame to frame, so a --window run that solves (--stream) feeds them in order, and a --web-still
// redraw from kept frames carries them through the files (L106b). A --window run that neither streams nor redraws has no frames to carry them through.
TEST(FlowMovieWeb, ParticlesWithAWindowNeedAStreamOrARedrawFromKeptFrames) {
    EXPECT_EQ(web::particles_window_refusal(false, false, false), "") << "no window: the group's own run";
    EXPECT_EQ(web::particles_window_refusal(false, false, true), "");
    EXPECT_EQ(web::particles_window_refusal(true, true, false), "") << "a window redraw of kept frames";
    EXPECT_EQ(web::particles_window_refusal(true, false, true), "") << "a streamed window run (L106c)";
    const std::string why = web::particles_window_refusal(true, false, false);
    EXPECT_NE(why.find("--window"), std::string::npos) << why;
    EXPECT_NE(why.find("--stream"), std::string::npos) << why;
}

// S1's caption says where the streamlines start, and says what the code does: seeded 6 cm BELOW each disc's hub (in two rings
// of eight round the axis) and traced both ways. It once said "above each of four actuator discs", which the picture contradicts.
TEST(FlowMovieWeb, S1sCaptionSaysWhereTheStreamlinesAreSeededAndHowTheyAreTraced) {
    const std::string shows(web::find_clip("S1")->shows);
    EXPECT_NE(shows.find("6 cm below"), std::string::npos) << shows;
    EXPECT_NE(shows.find("both ways"), std::string::npos) << shows;
    EXPECT_EQ(shows.find("above"), std::string::npos) << shows;
    EXPECT_NE(shows.find("fade out toward their ends"), std::string::npos) << "the soft look is declared: " << shows;
    EXPECT_LE(web::kSoftLineWidthPx, 2.0f) << "thin, not a tube";
    EXPECT_GT(web::kSoftLineGlowPx, web::kSoftLineWidthPx);
    EXPECT_GT(web::kSoftLineFadeM, 0.0f);
    EXPECT_FLOAT_EQ(web::kWebSeedBelowHubM, 0.06f) << "the sentence and the seeds share one number";
}

// S2 is a soft volume of the wake's speed, in a push-in from the start-up (Cameron, 2026-11-17: the vortex surfaces "look like
// playdoh"; S8's volume is the direction), so its caption and its file name say a volume, not vortex surfaces.
TEST(FlowMovieWeb, S2IsAVolumeOfTheWakesSpeedNotVortexSurfaces) {
    const web::Clip& s2 = *web::find_clip("S2");
    const std::string shows(s2.shows);
    EXPECT_NE(shows.find("volume"), std::string::npos) << shows;
    EXPECT_EQ(shows.find("ortex surfaces"), std::string::npos) << shows;
    EXPECT_EQ(shows.find("lambda2"), std::string::npos) << shows;
    EXPECT_EQ(std::string(s2.short_name), "rotor-wake-start-up-volume");
    EXPECT_EQ(std::string(s2.title).find("ortex"), std::string::npos) << s2.title;
}

// A drone's description states its mass, and the figure is the one the flow model flies: the body mass in the model file (the X500's is the summed parts'
// 1.63259995 kg, not the old 2 kg), to two decimals. Every drone with a figure is held to it (Spade lead, 2026-11-20).
TEST(FlowMovieWeb, ADroneDescriptionsMassIsTheModelFilesBodyMass) {
    std::size_t with_figure = 0;
    for (const web::Drone& d : web::drones()) {
        const std::string description(d.description);
        const std::size_t kg = description.find(" kg ");
        if (kg == std::string::npos) continue;  // the reference quad's description is empty
        ++with_figure;
        const double said = std::stod(description.substr(description.find(' ') + 1u));  // "a 1.63 kg ..."
        std::ifstream file(std::filesystem::path(SPADE_ASSETS_DIR) / d.model_file);
        ASSERT_TRUE(file.good()) << d.model_file;
        std::stringstream all;
        all << file.rdbuf();
        const std::string text = all.str();
        const std::size_t at = text.find("body: {mass: ");
        ASSERT_NE(at, std::string::npos) << d.model_file << " has no body mass";
        const double flown = std::stod(text.substr(at + 13u));
        EXPECT_NEAR(said, flown, 0.005) << "'" << description << "' says " << said << " kg; the model file flies " << flown << " kg";
    }
    EXPECT_GE(with_figure, 2u) << "the camera quadcopter and the X500 both state a mass";
}

// --drone takes a library drone by its internal name, and no caption, title or file name carries that name or a brand: the
// clip says "a 1.28 kg camera quadcopter (generated from published dimensions)" (the lead, 2026-11-17; the mass as the model file has it, 2026-11-20). The default is the
// reference quad, with today's words and today's cache names.
TEST(FlowMovieWeb, ALibraryDroneIsNamedOnTheCommandLineAndNeverInACaption) {
    const web::Drone* drone = web::find_drone("phantom3_class");
    ASSERT_NE(drone, nullptr);
    EXPECT_EQ(web::find_drone("no_such_drone"), nullptr);
    EXPECT_EQ(web::find_drone("camera-quadcopter"), drone) << "the caption's alias names the same drone";
    EXPECT_EQ(std::string(web::default_drone().library), "reference_quad");
    EXPECT_EQ(web::drone_stem_suffix(web::default_drone()), "") << "today's caches keep their names";
    EXPECT_EQ(web::drone_stem_suffix(*drone), "-phantom3_class");
    for (const char* id : {"S1", "S2", "S3", "S4", "S8"}) {
        const web::Clip* clip = web::find_clip(id);
        ASSERT_NE(clip, nullptr) << id;
        web::CaptionInput in;
        in.clip = clip;
        in.drone = drone;
        in.commit = "abc123def456";
        in.date_utc = "2026-11-17 03:00 UTC";
        in.command = std::string("flow_movie --web ") + id + " --drone phantom3_class";
        in.ticket = "web-spade-test";
        in.sim_seconds = 0.3;
        in.screen_seconds = 10.0;
        std::string text = web::caption_text(in);
        std::string title(web::clip_title(*clip, *drone));
        std::string lower = text + " " + title;
        for (char& ch : lower) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        EXPECT_EQ(lower.find("phantom"), std::string::npos) << id;
        EXPECT_EQ(lower.find("dji"), std::string::npos) << id;
        EXPECT_EQ(lower.find("reference quad"), std::string::npos) << id << ": " << text;
        EXPECT_NE(text.find("a 1.28 kg camera quadcopter (generated from published dimensions)"), std::string::npos) << id;
        EXPECT_NE(title.find("amera quadcopter"), std::string::npos) << title;
    }
    web::CaptionInput plain;
    plain.clip = web::find_clip("S8");
    plain.commit = "c";
    plain.date_utc = "d";
    plain.command = "x";
    plain.ticket = "t";
    plain.sim_seconds = 0.3;
    plain.screen_seconds = 10.0;
    EXPECT_NE(web::caption_text(plain).find("reference quad"), std::string::npos) << "no drone: today's caption";
    EXPECT_EQ(web::clip_title(*plain.clip, web::default_drone()), std::string(plain.clip->title));
}

// A drone has its own framing (the lead, 2026-11-17): the reference quad's is today's constants and no fade, so its frames do not
// move; the library quadcopter is larger, in the upper third of the frame, with its wake fading out before the frame's bottom.
TEST(FlowMovieWeb, EachDroneHasItsOwnFramingAndTheDefaultsIsTodays) {
    const web::Framing& d = web::default_drone().framing;
    EXPECT_FLOAT_EQ(d.subject_m, web::kD1StillSubjectM);
    EXPECT_FLOAT_EQ(d.aim_below_m, web::kD1StillAimBelowM);
    EXPECT_FLOAT_EQ(d.push_wide_m, web::kD1PushWideM);
    EXPECT_FLOAT_EQ(d.push_close_m, web::kD1PushCloseM);
    EXPECT_FLOAT_EQ(d.elevation_deg, web::kD1StillElevationDeg);
    EXPECT_FALSE(d.fade().on()) << "the reference quad's frames are today's";
    const web::Framing& p = web::find_drone("phantom3_class")->framing;
    EXPECT_LT(p.subject_m, d.subject_m) << "a tighter shot: the drone is bigger in the frame";
    EXPECT_GT(p.elevation_deg, d.elevation_deg) << "looking down on it: the body is not hidden behind the wake of its near rotors";
    EXPECT_LE(p.elevation_deg, 45.0f);
    EXPECT_GT(p.aim_below_m, d.aim_below_m) << "aimed below the drone, so it sits in the upper third";
    EXPECT_GT(p.wake_fade_to_below_m, p.wake_fade_from_below_m) << "the wake fades going down";
    EXPECT_NEAR(p.wake_fade_to_below_m - p.wake_fade_from_below_m, 0.2f, 0.05f) << "over about the last 0.2 m";
    EXPECT_TRUE(p.fade().on());
    EXPECT_LT(p.fade().floor_to_y, p.fade().floor_from_y) << "world y: the floor height is below the start";
    EXPECT_GT(p.side_fade_m, 0.0f) << "the box's side faces are not drawn as a cut";
    EXPECT_GT(p.wake_fade_top_to_above_m, p.wake_fade_top_from_above_m) << "the inflow haze above the rotors fades going up";
    EXPECT_GT(p.fade().ceiling_to_y, p.fade().ceiling_from_y);
    EXPECT_FALSE(web::default_drone().framing.fade().ceiling_to_y > web::default_drone().framing.fade().ceiling_from_y);
}

}  // namespace

// A DIAGNOSTIC CLIP SIZE (--clip-size WxH; the lead, 2026-11-17, a 3 s 1080p motion test of the particles): the web clips are
// 3840x2160 masters, and a clip at another size is a diagnostic that must never pass for one. It is 16:9 (the framing is fitted
// to that aspect), a whole multiple of 16 wide so the encoder takes it, and no larger than the master; its file is labelled with
// its size, so it never takes a master's name; and delivery, which checks the size, refuses it.
TEST(FlowMovieWeb, ADiagnosticClipSizeIsSixteenByNineNoLargerThanTheMasterAndNamedForItsSize) {
    EXPECT_EQ(web::clip_size_refusal(1920u, 1080u), "");
    EXPECT_EQ(web::clip_size_refusal(1280u, 720u), "");
    EXPECT_EQ(web::clip_size_refusal(web::kWidth, web::kHeight), "") << "the master's own size is allowed";
    for (const auto& [w, h] : std::vector<std::pair<uint32_t, uint32_t>>{{0u, 0u}, {1920u, 1081u}, {1000u, 563u}, {7680u, 4320u},
                                                                          {1930u, 1086u}, {640u, 480u}, {16u, 0u}}) {
        const std::string why = web::clip_size_refusal(w, h);
        EXPECT_FALSE(why.empty()) << w << "x" << h;
        EXPECT_NE(why.find("clip-size"), std::string::npos) << why;
    }
    EXPECT_EQ(web::clip_label(0u, 0u), "sim") << "no diagnostic size: the master's label";
    EXPECT_EQ(web::clip_label(1920u, 1080u), "diag-1920x1080");
    EXPECT_NE(web::web_file_name("S8", "rotor-wake-volume", web::clip_label(1920u, 1080u), "mp4"),
              web::web_file_name("S8", "rotor-wake-volume", web::clip_label(0u, 0u), "mp4"));
}

// --lines (the lead, 2026-11-17; Physics' web-lines): the rotors of a web D1 clip as ACTUATOR LINES, one per blade, in place of discs.
// The blade and its polar come from a prop part file under the assets (library/parts/*.prop.yaml, scene::line_propeller); a line run
// is another simulation, so its cache folder has its own name (a lines cache must never be read as a disc cache or the reverse).
TEST(FlowMovieWeb, ALinesRunKeepsItsOwnCacheFolderAndOnlyTheD1ClipsTakeLines) {
    EXPECT_EQ(web::lines_stem_suffix(false), "");
    EXPECT_EQ(web::lines_stem_suffix(true), "-lines");
    EXPECT_EQ(web::lines_refusal(true), "");
    const std::string why = web::lines_refusal(false);
    EXPECT_NE(why.find("--lines"), std::string::npos) << why;
    EXPECT_NE(why.find("D1"), std::string::npos) << why;
}

TEST(FlowMovieWeb, APropPartFileIsTheLinesBladeAndARefusedFileIsNamed) {
    const std::filesystem::path assets(SPADE_ASSETS_DIR);
    const auto lines = flow_movie::live_lines_from_prop_file(assets / "library/parts/uiuc_apce_10x5.prop.yaml", 8u);
    ASSERT_TRUE(lines.has_value()) << lines.error().context;
    EXPECT_EQ(lines->blade.blades, 2u);
    EXPECT_NEAR(lines->blade.radius, 0.1194f, 0.002f) << "the file's geometry is UIUC's at 9.4 in (the 10x5 is the nominal size), so R = 0.1194 m";
    EXPECT_EQ(lines->n_sub, 8u);
    EXPECT_FALSE(lines->blade.stations.empty());
    const auto other = flow_movie::live_lines_from_prop_file(assets / "library/parts/uiuc_mit_5x4.prop.yaml", 4u);
    ASSERT_TRUE(other.has_value()) << other.error().context;
    EXPECT_EQ(other->n_sub, 4u);
    EXPECT_LT(other->blade.radius, lines->blade.radius) << "the 5 inch one is smaller";
    const auto missing = flow_movie::live_lines_from_prop_file(assets / "library/parts/no_such.prop.yaml", 8u);
    ASSERT_FALSE(missing.has_value());
    EXPECT_NE(missing.error().context.find("no_such.prop.yaml"), std::string::npos) << missing.error().context;
    const auto motor = flow_movie::live_lines_from_prop_file(assets / "library/parts/iris_920kv.motor.yaml", 8u);
    ASSERT_FALSE(motor.has_value()) << "a motor is not a propeller";
    EXPECT_NE(motor.error().context.find("iris_920kv.motor.yaml"), std::string::npos) << motor.error().context;
    const auto no_sub = flow_movie::live_lines_from_prop_file(assets / "library/parts/uiuc_apce_10x5.prop.yaml", 0u);
    ASSERT_FALSE(no_sub.has_value());
    EXPECT_NE(no_sub.error().context.find("n_sub"), std::string::npos) << no_sub.error().context;
}

// CAPTIONS NAME NO BRANDS (Oversight, 2026-11-17, via the lead): the command a caption shows has --visual-mesh's and --lines' file
// arguments replaced by plain words, so neither a model's name, a propeller maker nor a path under a vendor's folder is printed; every
// other word of the command stays as it was. The source, the licence and the copyright notice belong in the clip's .md record.
TEST(FlowMovieWeb, ACaptionsCommandNamesNeitherTheVisualMeshNorThePropellerFile) {
    const std::string command =
        "flow_movie --web S8 --drone phantom3_class --lines library/parts/uiuc_apce_10x5.prop.yaml "
        "--visual-mesh C:/Users/Someone/KAT/content/meshes/drone/x500.gltf --q-surfaces --q-look l1=0.5";
    const std::string shown = web::command_in_words(command, web::default_drone());
    for (const char* brand : {"x500", "X500", "apce", "uiuc", "UIUC", "KAT", "gltf", "Someone"}) {
        EXPECT_EQ(shown.find(brand), std::string::npos) << brand << " in: " << shown;
    }
    EXPECT_NE(shown.find("--visual-mesh reference-quad-model"), std::string::npos) << "the word is the drone's own alias and a noun (the default drone here): " << shown;
    EXPECT_NE(shown.find("--lines measured-propeller-polar"), std::string::npos) << shown;
    EXPECT_NE(shown.find("--web S8"), std::string::npos) << "the rest of the command is as given";
    EXPECT_NE(shown.find("--q-surfaces --q-look l1=0.5"), std::string::npos) << shown;
    const std::string quoted = web::command_in_words("flow_movie --visual-mesh \"C:/a b/x500.gltf\" --q-surfaces", web::default_drone());
    EXPECT_EQ(quoted.find("x500"), std::string::npos) << quoted;
    EXPECT_EQ(quoted.find("a b"), std::string::npos) << "a quoted path with a space is replaced whole: " << quoted;
    EXPECT_NE(quoted.find("--q-surfaces"), std::string::npos) << quoted;
    EXPECT_EQ(web::command_in_words("flow_movie --lines", web::default_drone()), "flow_movie --lines") << "a flag with no value is left alone";
}

// O268 (2026-11-24): a caption's "How rendered" line went to a public page with --cloud-range-from C:/Users/<name>/...: every flag that takes a file or folder of this box is shown
// from build-ninja/ on, else by the file's own name, never absolute (the old writer did that for --out and --cache-dir only).
TEST(FlowMovieWeb, ACaptionsCommandShowsEveryFileFlagRelativeNeverUnderAUserFolder) {
    const std::string command =
        "flow_movie --web S8 --stream --peak-log C:/Users/Someone/Desktop/Projects/spade-wt/x/build-ninja/film-a/p1.peak.log "
        "--cloud-range-from C:/Users/Someone/Desktop/Projects/spade-wt/x/build-ninja/film-a/p1.peak.log --from-save C:/Users/Someone/saves/hover.save "
        "--export-deliver C:/Users/Someone/raw --out C:/Users/Someone/x/build-ninja/film-a/p2 --cache-dir C:/Users/Someone/cache --window 0.2:0.235";
    const std::string shown = web::command_in_words(command, web::default_drone());
    EXPECT_EQ(shown.find("Someone"), std::string::npos) << shown;
    EXPECT_EQ(shown.find("C:/"), std::string::npos) << shown;
    EXPECT_NE(shown.find("--peak-log build-ninja/film-a/p1.peak.log "), std::string::npos) << shown;
    EXPECT_NE(shown.find("--cloud-range-from build-ninja/film-a/p1.peak.log "), std::string::npos) << shown;
    EXPECT_NE(shown.find("--from-save hover.save "), std::string::npos) << "outside build-ninja/: the file's own name: " << shown;
    EXPECT_NE(shown.find("--export-deliver raw "), std::string::npos) << shown;
    EXPECT_NE(shown.find("--window 0.2:0.235"), std::string::npos) << "the rest is as given: " << shown;
    EXPECT_EQ(web::command_in_words("flow_movie --peak-log", web::default_drone()), "flow_movie --peak-log") << "a flag with no value is left alone";
}

// --cache-dir DIR (a still redrawn from a frame someone else's run wrote, as Physics' 2 mm frame): the web run reads DIR instead of its
// own cache folder and must never simulate or write there. So it is refused unless the run is a still-only redraw of a named still
// (--web-still, --still-frame N) whose frame file is already in DIR; each missing piece is named.
TEST(FlowMovieWeb, ACacheDirIsOnlyForAStillOnlyRedrawOfAFrameThatIsThere) {
    EXPECT_EQ(web::cache_dir_refusal("", true, true, true), "") << "no --cache-dir: nothing to refuse";
    EXPECT_EQ(web::cache_dir_refusal("", false, false, false), "");
    EXPECT_EQ(web::cache_dir_refusal("D", true, true, true), "");
    for (const std::string& why : {web::cache_dir_refusal("D", false, true, true), web::cache_dir_refusal("D", true, false, true),
                                   web::cache_dir_refusal("D", true, true, false)}) {
        EXPECT_NE(why.find("--cache-dir"), std::string::npos) << why;
    }
    EXPECT_NE(web::cache_dir_refusal("D", false, true, true).find("--web-still"), std::string::npos);
    EXPECT_NE(web::cache_dir_refusal("D", true, false, true).find("--still-frame"), std::string::npos);
    EXPECT_NE(web::cache_dir_refusal("D", true, true, false).find("D"), std::string::npos) << "the folder is named";
    EXPECT_NE(web::cache_dir_refusal("D", true, true, false).find("never simulates"), std::string::npos);
}

// --loop-blend S (Oversight via the lead, 2026-11-17: the site loops each clip and the flow does not repeat, so S8 jumped every 10 s):
// the clip renders E = round(S x 30) frames PAST its end; its first E frames are a crossfade from the continuation (frame N + j) to
// the clip's own start (frame j), so the last frame N - 1 runs into a head that begins as frame N would have, and ends as frame E, the
// frame after the blend. The weight of the start in frame j is a smoothstep of (j + 1) / (E + 1): strictly between 0 and 1, rising,
// 0.5 in the middle. The caption names the method.
TEST(FlowMovieWeb, ALoopBlendIsAWholeNumberOfFramesLessThanHalfTheClipAndRendersThatManyExtra) {
    EXPECT_EQ(web::loop_blend_frames(1.0, 300u), 30u);
    EXPECT_EQ(web::loop_blend_frames(0.5, 300u), 15u);
    EXPECT_EQ(web::loop_blend_frames(0.0, 300u), 0u) << "off";
    EXPECT_EQ(web::loop_blend_refusal(1.0, 300u), "");
    EXPECT_EQ(web::loop_blend_refusal(0.0, 300u), "");
    for (const auto& [seconds, frames] : std::vector<std::pair<double, uint32_t>>{{-1.0, 300u}, {5.1, 300u}, {10.0, 300u}, {0.01, 300u}, {1.0, 40u}}) {
        const std::string why = web::loop_blend_refusal(seconds, frames);
        EXPECT_NE(why.find("--loop-blend"), std::string::npos) << seconds << " of " << frames << ": " << why;
    }
    EXPECT_EQ(web::loop_blend_total_frames(300u, 30u), 330u) << "the clip's frames and the blend's extra";
    EXPECT_EQ(web::loop_blend_total_frames(300u, 0u), 300u);
}

TEST(FlowMovieWeb, TheLoopBlendWeightRisesStrictlyFromNearNothingToNearOneAndIsHalfInTheMiddle) {
    const uint32_t e = 30;
    float previous = 0.0f;
    for (uint32_t j = 0; j < e; ++j) {
        const float w = web::loop_blend_weight(j, e);
        EXPECT_GT(w, 0.0f) << j;
        EXPECT_LT(w, 1.0f) << j;
        EXPECT_GT(w, previous) << "strictly rising at " << j;
        previous = w;
    }
    EXPECT_LT(web::loop_blend_weight(0, e), 0.01f) << "the first blended frame is almost the continuation";
    EXPECT_GT(web::loop_blend_weight(e - 1, e), 0.99f) << "the last is almost the start";
    EXPECT_NEAR(web::loop_blend_weight(14, 29), 0.5f, 0.02f) << "the middle of an odd count";
    EXPECT_NEAR(web::loop_blend_weight(0, 1), 0.5f, 1e-6f) << "one frame: halfway";
}

TEST(FlowMovieWeb, ABlendedPixelIsTheWeightedMixRoundedAndWeightsOfZeroAndOneKeepTheEnds) {
    const std::vector<uint8_t> tail = {0, 100, 200, 255, 10, 20, 30, 255};   // two RGBA pixels
    const std::vector<uint8_t> head = {100, 200, 0, 255, 250, 20, 30, 255};
    auto mixed = web::blend_rgba(tail, head, 0.25f);
    ASSERT_EQ(mixed.size(), tail.size());
    EXPECT_EQ(mixed[0], 25) << "0.75 x 0 + 0.25 x 100";
    EXPECT_EQ(mixed[1], 125);
    EXPECT_EQ(mixed[2], 150);
    EXPECT_EQ(mixed[3], 255) << "alpha is kept";
    EXPECT_EQ(mixed[4], 70);
    EXPECT_EQ(web::blend_rgba(tail, head, 0.0f), tail);
    EXPECT_EQ(web::blend_rgba(tail, head, 1.0f), head);
    EXPECT_TRUE(web::blend_rgba(tail, std::vector<uint8_t>{1, 2, 3}, 0.5f).empty()) << "frames of different sizes are not blended";
}

TEST(FlowMovieWeb, ALoopBlendedCaptionNamesTheMethod) {
    EXPECT_EQ(web::loop_blend_caption(0u), "");
    const std::string said = web::loop_blend_caption(30u);
    EXPECT_NE(said.find("crossfade"), std::string::npos) << said;
    EXPECT_NE(said.find("1 s"), std::string::npos) << said;
}

// THE OPEN-SOURCE QUADCOPTER (the lead, 2026-11-18, L86k/L88l): the website clips' drone is the X500's flow model (Physics' tool data,
// tools/flow_movie/data/x500, not the default library), named "x500" on the command line and in no caption: the clip says "an open-source
// quadcopter". It is a 13-inch-rotor drone, so its shot is wider than the camera quadcopter's; its model file is reachable from the assets
// directory like the library's; and the parts-build options (--build-parts, --part-store) are words in a caption, never paths.
TEST(FlowMovieWeb, TheOpenSourceQuadcopterIsADroneOfTheClipsWhoseWordsNameNoBrand) {
    const web::Drone* drone = web::find_drone("x500");
    ASSERT_NE(drone, nullptr);
    EXPECT_EQ(web::find_drone("open-source-quadcopter"), drone) << "the caption's alias names the same drone";
    EXPECT_EQ(web::drone_stem_suffix(*drone), "-x500");
    for (const std::string& words : {std::string(drone->alias), std::string(drone->title_noun), std::string(drone->the_noun),
                                     std::string(drone->description)}) {
        for (const char* brand : {"x500", "X500", "PX4", "px4", "Holybro", "holybro", "KAT", "Pixhawk", "UIUC", "APC"}) {
            EXPECT_EQ(words.find(brand), std::string::npos) << "'" << words << "' carries " << brand;
        }
    }
    EXPECT_NE(std::string(drone->title_noun).find("quadcopter"), std::string::npos);
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(SPADE_ASSETS_DIR) / drone->model_file))
        << "the model file is found from the assets directory: " << drone->model_file;
    const web::Framing& x = drone->framing;
    const web::Framing& p = web::find_drone("phantom3_class")->framing;
    EXPECT_GT(x.subject_m, p.subject_m) << "13-inch rotors reach 0.35 m from the axis: a wider shot";
    EXPECT_GT(x.push_close_m, p.push_close_m);
    EXPECT_GT(x.push_wide_m, x.push_close_m);
    EXPECT_LE(x.elevation_deg, 45.0f);
}

TEST(FlowMovieWeb, ACaptionsCommandNamesNeitherThePartsTableNorThePartStore) {
    const web::Drone* found = web::find_drone("x500");
    ASSERT_NE(found, nullptr);
    const web::Drone& drone = *found;
    const std::string said = web::command_in_words(
        "flow_movie --web S8 --drone x500 --build-parts C:/Users/someone/Desktop/Projects/KAT/x500_build/parts.yaml --part-store "
        "\"C:/Users/someone/Desktop/Projects/part-store\" --vorticity-cloud",
        drone);
    EXPECT_EQ(said.find("x500"), std::string::npos) << said;
    EXPECT_EQ(said.find("KAT"), std::string::npos) << said;
    EXPECT_EQ(said.find("part-store\""), std::string::npos) << said;
    EXPECT_EQ(said.find("someone"), std::string::npos) << said;
    EXPECT_NE(said.find("--drone open-source-quadcopter"), std::string::npos) << said;
    EXPECT_NE(said.find("--build-parts open-source-quadcopter-parts-table"), std::string::npos) << said;
    EXPECT_NE(said.find("--part-store part-store"), std::string::npos) << said;
    EXPECT_NE(said.find("--vorticity-cloud"), std::string::npos) << "the rest of the command is kept: " << said;
    EXPECT_EQ(web::command_in_words("flow_movie --web S8 --build-parts", drone), "flow_movie --web S8 --build-parts") << "no value: left alone";
}

// THE SEAM (the lead, 2026-11-18, after the cloud thinning was set on the plan's copy of the look while the film's look state read the
// options' copy, and never reached a frame): a web run's look is made ONCE, by web_look(), and main assigns that one value to both
// opt.look (the film's look state) and plan.look (the film's setup). So what a look option says on the command line is what a frame is
// drawn with, for every field of Look: web_look keeps every one the options set (compared whole, so a field added later is covered
// without editing this test), adds the drone's wake fade only where it applies, and adds the cloud's thinning round the held body
// only when the nasa look asks for it.
TEST(FlowMovieWeb, AWebRunsLookKeepsEveryOptionTheCommandLineSetAndAddsOnlyTheFadeAndTheThinning) {
    const web::Drone& drone = *web::find_drone("x500");
    flow_movie::Look set;
    set.l2_level = 3.5f;
    set.l2_smooth = true;
    set.min_cells = 7u;
    set.mean_frames = 4u;
    ASSERT_TRUE(set.any());

    // nothing applies: the options' look, whole
    EXPECT_EQ(web::web_look(set, drone, false, nullptr), set);

    // the fade applies (S2 and S8 without a particle or nasa look): the drone's fade and nothing else changes
    flow_movie::Look faded = set;
    faded.fade = drone.framing.fade();
    ASSERT_TRUE(faded.fade.on());
    EXPECT_EQ(web::web_look(set, drone, true, nullptr), faded);

    // the nasa look with a thinning: the held body's centre (the drone's own height), the radius and the floor; the rest as set
    // thin_r is a multiple of the drone's own reach (Drone::reach_m, the farthest point of its rotors from the axis): the X500 reaches
    // 0.37 m and the camera quadcopter 0.30, so the same 0.74 thins a larger ball (the lead, 2026-11-18)
    flow_movie::QLook q;
    q.thin_r = 0.74f;
    q.thin_floor = 0.05f;
    flow_movie::Look thinned = set;
    thinned.thin.centre = glm::vec3(0.0f, drone.body_y_m, 0.0f);
    thinned.thin.radius = 0.74f * drone.reach_m;
    thinned.thin.floor = 0.05f;
    EXPECT_EQ(web::web_look(set, drone, false, &q), thinned);
    EXPECT_NEAR(web::web_look(set, drone, false, &q).thin.centre.y, 0.014f, 1e-7f) << "the X500's body is 0.014 m up in its box";
    const web::Drone& small = *web::find_drone("phantom3_class");
    EXPECT_NEAR(web::web_look(set, small, false, &q).thin.radius, 0.74f * small.reach_m, 1e-7f);
    EXPECT_GT(web::web_look(set, drone, false, &q).thin.radius, 1.2f * web::web_look(set, small, false, &q).thin.radius)
        << "the bigger drone's thinned ball is bigger";

    // a nasa look without a thinning leaves the thinning off
    const flow_movie::QLook none;
    EXPECT_EQ(web::web_look(set, drone, false, &none), set);
    EXPECT_FALSE(web::web_look(set, drone, false, &none).thin.on());

    // an option's own fade is not undone by a run that adds none
    flow_movie::Look own = set;
    own.fade = drone.framing.fade();
    EXPECT_EQ(web::web_look(own, drone, false, nullptr), own);
}

// THE WAKE FADE IN THE CLOUD LOOK (the lead, 2026-11-18: the flat cut at the box's top and sides): the soft edge of a drawn wake is for S2
// and S8, and for the nasa CLOUD look (a soft volume); not for S1, the particle looks, or the nasa Q SURFACES (a faded surface vanishes).
TEST(FlowMovieWeb, TheWakeFadeAppliesToTheCloudLookAndNotToTheQSurfacesOrTheParticles) {
    EXPECT_TRUE(web::web_fade_applies("S8", false, false, false, false)) << "the plain S8";
    EXPECT_TRUE(web::web_fade_applies("S2", false, false, false, false));
    EXPECT_TRUE(web::web_fade_applies("S8", false, false, true, true)) << "the nasa cloud";
    EXPECT_FALSE(web::web_fade_applies("S8", false, false, true, false)) << "the nasa Q surfaces";
    EXPECT_FALSE(web::web_fade_applies("S8", false, true, false, false)) << "the particles";
    EXPECT_FALSE(web::web_fade_applies("S8", true, false, false, false)) << "the particle preview";
    EXPECT_FALSE(web::web_fade_applies("S1", false, false, false, false));
    EXPECT_FALSE(web::web_fade_applies("S1", false, false, true, true));
}

// THE X500's SHOT (the lead, 2026-11-18): the drone fills about a third of the height, looked down on at about 20 degrees, the wake's bell in frame.
TEST(FlowMovieWeb, TheOpenSourceQuadcoptersShotIsTightAndLooksDownAboutTwentyDegrees) {
    const web::Framing& x = web::find_drone("x500")->framing;
    EXPECT_NEAR(x.elevation_deg, 20.0f, 0.5f);
    EXPECT_GE(x.subject_m, 0.36f);
    EXPECT_LE(x.subject_m, 0.46f);
    EXPECT_GT(x.aim_below_m, 0.0f);
    EXPECT_GT(x.wake_fade_to_below_m, x.wake_fade_from_below_m) << "the wake fades going down, above the box's floor";
    EXPECT_LT(x.wake_fade_to_below_m, 0.31f) << "the X500's box floor is 0.3135 m below the origin";
}

// A drone's REACH (the thinning radius is a multiple of it): the farthest point of its rotors from the vertical axis through its centre,
// a rotor's hub distance plus its radius; the model's own proxy radius for the camera quadcopter (0.2963 m), the X500's 10 inch rotors
// (R 0.127 m) at 0.174 m on each axis: 0.2461 + 0.127.
TEST(FlowMovieWeb, ADronesReachIsItsFarthestRotorTipFromTheAxis) {
    EXPECT_NEAR(web::find_drone("phantom3_class")->reach_m, 0.2963f, 2e-3f);
    EXPECT_NEAR(web::find_drone("x500")->reach_m, 0.373f, 2e-3f);
    EXPECT_GT(web::find_drone("x500")->reach_m, web::find_drone("phantom3_class")->reach_m);
}

// THE CAMERA'S ELEVATION (--elevation DEG, the web stills): the X500 shot looks down 20 degrees; a close-up of the boards on the top plate
// (which way the controller, the computer and the GPS face) needs a higher camera. One number, whole, above 0 and at most 85 (a camera
// straight overhead has no "up" for the orbit); nothing else is a camera.
TEST(FlowMovieWeb, TheCameraElevationOptionTakesOneNumberAboveZeroAndAtMost85) {
    ASSERT_TRUE(web::parse_elevation_deg("20").has_value());
    EXPECT_FLOAT_EQ(*web::parse_elevation_deg("20"), 20.0f);
    EXPECT_FLOAT_EQ(*web::parse_elevation_deg("62.5"), 62.5f);
    EXPECT_FLOAT_EQ(*web::parse_elevation_deg("85"), 85.0f);
    for (const char* bad : {"", "0", "-5", "86", "90", "1e1", "20deg", " 20", "twenty", "."}) {
        EXPECT_FALSE(web::parse_elevation_deg(bad).has_value()) << "'" << bad << "'";
    }
}

// WHERE WORKING OUTPUT GOES BY DEFAULT (Cameron, O74, 2026-11-18; moved by O84, 2026-11-19): all videos live under Desktop/Vantage/Videos, and Spade's
// footage under Footage/Spade, one dated folder a day. Desktop/Projects/Videos no longer exists, so writing there would make a stray. Anything posted or
// kept goes wherever --out names; this is only the default.
TEST(FlowMovieWeb, TheDefaultOutputFolderIsTheSpadeFootageFolderOfTheVideosArchiveByDate) {
    EXPECT_EQ(web::default_out_dir("C:/Users/Someone", "2026-11-18"),
              std::filesystem::path("C:/Users/Someone") / "Desktop" / "Vantage" / "Videos" / "Footage" / "Spade" / "2026-11-18");
    const std::string text = web::default_out_dir("C:/Users/Someone", "2026-11-18").generic_string();
    EXPECT_EQ(text.find("spade-videos"), std::string::npos) << "the old Desktop folder is not the default any more: " << text;
    EXPECT_EQ(text.find("Projects"), std::string::npos) << "Desktop/Projects/Videos is gone: " << text;
    EXPECT_EQ(web::default_out_dir("", "2026-11-18"), std::filesystem::path(".") / "Desktop" / "Vantage" / "Videos" / "Footage" / "Spade" / "2026-11-18")
        << "no profile: relative to the working directory, as before";
}


// THE OpenFrame-5F's DRONE ENTRY (O138, the lead): the real open-hardware 5 inch FPV frame, its model file Physics' (tools/flow_movie/data/openframe5f), its fine box the FPV's
// 1.25 mm one with the hub disc 0.0436 m above the design origin (Interface's table), the farthest tip at the hubs' radius plus the rotor's (0.1764 m), and the words a card
// carries: the kit named factually ("OpenFrame-5F", no endorsement wording), the stand-in prop sentence, the published-dimensions sentence.
TEST(FlowMovieWeb, TheOpenFrameFiveFEntryDeclaresItsModelBoxHubAndWords) {
    const web::Drone* d = web::find_drone("openframe5f");
    ASSERT_NE(d, nullptr);
    EXPECT_EQ(web::find_drone("fpv-quadcopter"), d) << "found by its alias too";
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(SPADE_ASSETS_DIR) / d->model_file)) << d->model_file;
    EXPECT_FLOAT_EQ(d->fine_cell_mm, 1.25f);
    EXPECT_NEAR(d->hub_above_origin_m, 0.0436f, 1.0e-6f) << "the film box holds the DESIGN origin (the world origin), so the hold takes the disc height above it: d1_fpv_hold(0.0436), y 0.00875 m (Physics, tried on the device: 0.03875 left the line outside the grid)";
    EXPECT_NEAR(d->reach_m, std::hypot(0.069534f, 0.089f) + 0.0635f, 2.0e-3f);
    EXPECT_FLOAT_EQ(d->blade_cp_range, 6.0f) << "the kit's own stills read C_p p1 -7.1, p50 -2.0, p95 -0.4 (6.0% clipped at +-6, 1.4% at +-7): the X500's range stands";
    EXPECT_EQ(web::cell_mm_refusal(1.25f, "openframe5f", true), "");
    EXPECT_NE(web::cell_mm_refusal(2.5f, "openframe5f", true), "") << "its box is its own 1.25 mm one";

    const std::string description(d->description);
    EXPECT_NE(description.find("OpenFrame-5F"), std::string::npos) << description;
    for (const char* never : {"endorse", "official", "certified", "approved", "partner", "sponsor", "UIUC"}) {
        EXPECT_EQ(description.find(never), std::string::npos) << never << " in: " << description;
        EXPECT_EQ(std::string(d->card_extra).find(never), std::string::npos) << never << " in: " << d->card_extra;
    }
    const std::string extra(d->card_extra);
    EXPECT_NE(extra.find("a measured 5x4 three-blade stand-in for the kit's 5x4.3x3"), std::string::npos) << extra;
    EXPECT_NE(extra.find("above the speeds it was measured at"), std::string::npos) << extra;
    // The film runs the rotors at the chain trim, 973.704 rad/s (9,298 rpm), not the 941.0 of Physics' O139 gate (0.84 of W/4 in a 0.05 s check, which must not be quoted for it): the card's
    // thrust share is Physics' gate at 973.7 run to 0.20 s, "about N% of the weight in a 0.20 s check" (the lead, 2026-11-21). The 90% was the generic fpv_5inch's.
    EXPECT_EQ(extra.find("0.05 s"), std::string::npos) << extra;
    EXPECT_EQ(extra.find("84%"), std::string::npos) << extra;
    // Physics' gate at 973.704 rad/s to 0.20 s: the mean thrust of the four rotors 0.904 of W/4 at 0.20 s (0.89 to 0.91 from 0.05 s on), open air, no frame: N is 90 (measured now; the old
    // 90% was the generic fpv_5inch's).
    EXPECT_NE(extra.find("about 90% of the weight in a 0.20 s check, in open air with no frame"), std::string::npos) << extra;
    const std::size_t share_at = extra.find("% of the weight in a 0.20 s check");
    ASSERT_NE(share_at, std::string::npos) << extra;
    ASSERT_GE(share_at, 8u) << extra;
    EXPECT_EQ(extra.substr(share_at - 8u, 6u), "about ") << extra;  // "about " then two digits then "%"
    EXPECT_TRUE(std::isdigit(static_cast<unsigned char>(extra[share_at - 2u])) && std::isdigit(static_cast<unsigned char>(extra[share_at - 1u]))) << extra;
    // The battery is an assumed typical 6S pack, not from published dimensions.
    EXPECT_NE(extra.find("motors and flight stack modelled from published dimensions"), std::string::npos) << extra;
    EXPECT_NE(extra.find("battery: an assumed typical 6S pack"), std::string::npos) << extra;
    // The framing is centred on the drone: the aim is the kit's centre of mass, 0.0300 m above the design origin the box holds (a negative "below"), so the drone sits mid-frame (the lead, 2026-11-21).
    EXPECT_NEAR(d->framing.aim_below_m, -0.0300f, 1.0e-6f);
    EXPECT_FLOAT_EQ(d->framing.elevation_deg, 70.0f);
    // Centred, the drone is no nearer the camera than the aim, so it reads smaller than when it sat high (above the aim, closer): the subject radius 0.15 m (from 0.19) fills about three quarters of the 1080 p frame's height at 70 degrees.
    EXPECT_NEAR(d->framing.subject_m, 0.15f, 1.0e-6f);
    // The O144 re-make: "lighten the colors a bit". The kit's parts range is +-0.8 of the disc loading (from the X500's 0.4, which read the arms as saturated dark red): measured on the
    // solve's cache at 70 degrees, 0.7 and 1.0 bracket it (the arms' red cores shrink to the hot spots under the rotors, the pale body stays pale); the blades keep their own +-6.
    EXPECT_FLOAT_EQ(d->parts_cp_range, 0.8f);
    EXPECT_FLOAT_EQ(d->blade_cp_range, 6.0f) << "the blades' own range does not move: O128's colour stays";
    EXPECT_NE(std::string(d->blade_words).find("stand-in"), std::string::npos) << d->blade_words;
    // The clip record's Look sentence names the blades this drone draws: the kit's are the generated stand-in, the X500's real meshes (the default).
    EXPECT_EQ(std::string(d->look_blades), "the stand-in's generated blades");
    EXPECT_EQ(std::string(web::find_drone("x500")->look_blades), "the rotors' real blades");

    web::CaptionInput in;
    in.clip = web::find_clip("S8");
    in.drone = d;
    in.lines = true;
    in.pressure = true;
    in.shaded = true;
    in.blades = true;
    in.cell_mm = 1.25f;
    in.step_us = 25u;
    in.command = "flow_movie --web S8 --drone openframe5f --surface-pressure --prop-blur mode=blades";
    const std::string text = web::caption_text(in);
    EXPECT_EQ(text.substr(0, text.find('\n')), "# 5 inch FPV quadcopter in hover: the air pressure on the airframe and beside the rotor blades") << text;
    EXPECT_EQ(text.find("openframe5f"), std::string::npos) << "the library name stays off the command line shown: " << text;
    EXPECT_NE(text.find("- Drone: "), std::string::npos) << text;
    EXPECT_NE(text.find("\n- " + extra + "\n"), std::string::npos) << "its own card lines follow the caveats: " << text;
    EXPECT_NE(text.find("(the frame, arms, stack, motors and battery)"), std::string::npos) << text;
}

// A caption's command names its drone's own table and model in words: the kit's parts table is the 5 inch FPV quadcopter's, not the open-source quadcopter's
// (the kit's test card carried the X500's words, found by reading its caption, 2026-11-21).
TEST(FlowMovieWeb, ACaptionsCommandNamesTheKitsOwnPartsTableAndModelInWords) {
    const web::Drone* kit = web::find_drone("openframe5f");
    ASSERT_NE(kit, nullptr);
    const std::string said = web::command_in_words(
        "flow_movie --web S8 --drone openframe5f --build-parts C:/Users/someone/openframe5f_build/parts.yaml --visual-mesh C:/Users/someone/kit.glb --lines "
        "C:/Users/someone/mit5x4.prop.yaml --part-store C:/Users/someone/part-store",
        *kit);
    EXPECT_NE(said.find("--build-parts fpv-quadcopter-parts-table"), std::string::npos) << said;
    EXPECT_NE(said.find("--visual-mesh fpv-quadcopter-model"), std::string::npos) << said;
    EXPECT_EQ(said.find("open-source"), std::string::npos) << "the X500's words stay off the kit's card: " << said;
    EXPECT_EQ(said.find("openframe5f"), std::string::npos) << said;
    EXPECT_NE(said.find("--lines measured-propeller-polar"), std::string::npos) << said;
    const web::Drone* x500 = web::find_drone("x500");
    ASSERT_NE(x500, nullptr);
    EXPECT_NE(web::command_in_words("flow_movie --build-parts p.yaml --visual-mesh m.glb", *x500).find("--build-parts open-source-quadcopter-parts-table --visual-mesh open-source-quadcopter-model"),
              std::string::npos) << "the X500's words are unchanged";
}

// THE KIT FILM'S SPEED-DERIVED FIGURES (the lead, 2026-11-21): every figure on its card and caption follows from the speed it runs, the chain trim 973.704 rad/s, not the 941.0 of the first gate.
// 9,298 rpm; a rotor turn 6.45 ms; 35 ms of simulated time over a 10 s clip is 286 times slower than real time, so a turn takes 1.84 s on screen; and 9,298 rpm is above the 6,057 rpm of the
// measured propeller point the rotor model was fitted through (the wording "above the speeds it was measured at").
TEST(FlowMovieWeb, TheKitFilmsSpeedDerivedFiguresFollowFromItsChainTrimSpeed) {
    constexpr double kOmega = 973.704, kPi = 3.14159265358979323846;
    const double rpm = kOmega * 60.0 / (2.0 * kPi);
    const double turn_s = 2.0 * kPi / kOmega;
    const double slow = 10.0 / 0.035;
    EXPECT_NEAR(rpm, 9298.0, 0.5);
    EXPECT_NEAR(turn_s * 1000.0, 6.45, 0.005);
    EXPECT_NEAR(slow, 286.0, 0.5);
    EXPECT_NEAR(turn_s * slow, 1.84, 0.005);
    EXPECT_GT(rpm, 6057.0);
}

// ============================== O144: the OpenFrame-5F re-make with the vortices round the rotors (the owner: "lighten the colors a bit, make sure there are some vortices around the
// drone rotors and pressure on the rotors"; Oversight's terms through the lead, 2026-11-21) ==============================

// --surface-pressure and --vorticity-cloud together draw the pressure film with the vorticity cloud over it (one flow layer, depth-tested against the parts); --q-surfaces on its own (the Q
// surfaces) is still a different look.
TEST(FlowMovieWeb, TheVorticesJoinThePressureFilmThroughTheCloudOnly) {
    // surface_pressure_refusal(s8, window, still_redraw, stream, particles, particles_preview, nasa, nasa_cloud)
    EXPECT_EQ(web::surface_pressure_refusal(true, true, false, true, false, false, true, true), "") << "the streamed window film with the cloud";
    EXPECT_EQ(web::surface_pressure_refusal(true, true, true, false, false, false, true, true), "") << "a redraw of kept frames with the cloud";
    const std::string q_surfaces = web::surface_pressure_refusal(true, true, false, true, false, false, true, false);
    EXPECT_NE(q_surfaces.find("--q-surfaces"), std::string::npos) << q_surfaces;
    EXPECT_NE(web::surface_pressure_refusal(true, true, false, true, true, false, true, true).find("particle"), std::string::npos) << "the particle looks are still apart";
    // the cloud's own refusal lets a redraw of kept frames through (a run drawn with --from-cache passes it as a redraw)
    EXPECT_EQ(web::nasa_refusal(true, true, true, false, false, false, true), "");
}

// The S8 view a run's flags choose (main's ternary, now a function so the new combination is pinned): the pressure film, with or without the shading, and with the cloud over it;
// otherwise what it always was.
TEST(FlowMovieWeb, TheS8ViewNameFollowsTheLookFlags) {
    // s8_view_name(pressure, shade, nasa, cloud, particles, particles_preview)
    EXPECT_EQ(web::s8_view_name(true, true, true, true, false, false), "surface-pressure-vortices-shaded");
    EXPECT_EQ(web::s8_view_name(true, false, true, true, false, false), "surface-pressure-vortices");
    EXPECT_EQ(web::s8_view_name(true, true, false, false, false, false), "surface-pressure-shaded");
    EXPECT_EQ(web::s8_view_name(true, false, false, false, false, false), "surface-pressure");
    EXPECT_EQ(web::s8_view_name(false, false, true, true, false, false), "vorticity-cloud");
    EXPECT_EQ(web::s8_view_name(false, false, true, false, false, false), "q-surfaces");
    EXPECT_EQ(web::s8_view_name(false, false, false, false, true, false), "particles");
    EXPECT_EQ(web::s8_view_name(false, false, false, false, false, true), "particles-preview");
    EXPECT_EQ(web::s8_view_name(false, false, false, false, false, false), "speed-volume");
}

// The cloud's soft edge (the wake fade at the box's cut) applies to the pressure film WITH the cloud, which draws a wake; the pressure film alone and the Q surfaces keep none.
TEST(FlowMovieWeb, TheWakeFadeAppliesToThePressureFilmWithTheCloud) {
    EXPECT_TRUE(web::web_fade_applies("S8", false, false, true, true, true)) << "pressure with the cloud";
    EXPECT_FALSE(web::web_fade_applies("S8", false, false, false, false, true)) << "the pressure film alone: no wake";
    EXPECT_FALSE(web::web_fade_applies("S8", false, false, true, false, true)) << "pressure with the Q surfaces: refused anyway, and a faded surface vanishes";
    EXPECT_TRUE(web::web_fade_applies("S8", false, false, true, true)) << "the cloud alone, as before";
}

// --from-cache draws a film from the frames already in the cache folder (the O144 re-make solves once, with --simulate-only, then draws stills and the film from that cache): it
// never solves, so it needs every frame there, and it is not for --stream or --simulate-only.
TEST(FlowMovieWeb, FromCacheNeedsTheWholeCacheAndNoSolve) {
    // from_cache_refusal(from_cache, stream, simulate_only, cached_frames, needed_frames)
    EXPECT_EQ(web::from_cache_refusal(false, false, false, 0u, 300u), "") << "not asked: nothing to say";
    EXPECT_EQ(web::from_cache_refusal(true, false, false, 300u, 300u), "");
    EXPECT_EQ(web::from_cache_refusal(true, false, false, 305u, 300u), "") << "more than needed is fine";
    const std::string few = web::from_cache_refusal(true, false, false, 120u, 300u);
    EXPECT_NE(few.find("120"), std::string::npos) << few;
    EXPECT_NE(few.find("300"), std::string::npos) << few;
    EXPECT_NE(web::from_cache_refusal(true, true, false, 300u, 300u).find("--stream"), std::string::npos);
    EXPECT_NE(web::from_cache_refusal(true, false, true, 300u, 300u).find("--simulate-only"), std::string::npos);
}

// The parts' pressure range is the drone's own (the X500's is the 0.4 it always was; the kit's is set from its own stills, lighter), and the blades' gain follows it: the parts'
// range over the blades'.
TEST(FlowMovieWeb, ADronesPartsRangeIsItsOwnAndTheBladeGainFollowsIt) {
    EXPECT_FLOAT_EQ(web::find_drone("x500")->parts_cp_range, 0.4f) << "the X500 stays as it was";
    EXPECT_FLOAT_EQ(web::default_drone().parts_cp_range, web::kSurfacePressureCpRange);
    EXPECT_FLOAT_EQ(web::blade_flow_gain(6.0f), 0.4f / 6.0f);
    EXPECT_FLOAT_EQ(web::blade_flow_gain(6.0f, 0.8f), 0.8f / 6.0f) << "the blades' own range stays 6 disc loadings; the gain is the parts' range over it";
    // the caption states the drone's own parts range, and the X500's stays +-0.4
    web::CaptionInput in;
    in.clip = web::find_clip("S8");
    in.drone = web::find_drone("x500");
    in.lines = true;
    in.pressure = true;
    in.shaded = true;
    in.blades = true;
    in.cell_mm = 2.5f;
    in.step_us = 50u;
    in.command = "flow_movie --web S8 --drone x500 --surface-pressure --prop-blur mode=blades";
    EXPECT_NE(web::caption_text(in).find("fixed at +-0.4 of the disc loading on the parts and at +-6 of the disc loading on the blades"), std::string::npos);
}

// THE VORTEX WORDS (Oversight's terms): the card and the caption say how the swirls are drawn and that they come from the simulated air itself, not a measurement; the rule
// and its threshold are the cloud's own (QLook), so a changed --q-look changes the words.
TEST(FlowMovieWeb, TheVortexNoteSaysHowTheSwirlsAreDrawnAndThatTheyAreTheSimulatedAirs) {
    const flow_movie::QLook look;  // vmax 0.5, onset 0.15, sigma 30
    const std::string note = flow_movie::vortex_note(look);
    EXPECT_NE(note.find("the simulated air's own vorticity"), std::string::npos) << note;
    EXPECT_NE(note.find("not a measurement"), std::string::npos) << note;
    EXPECT_NE(note.find("15%"), std::string::npos) << "clear below the onset: " << note;
    EXPECT_NE(note.find("50%"), std::string::npos) << "the map's top, a share of the frame's largest vorticity: " << note;
    EXPECT_NE(note.find("blue"), std::string::npos) << note;
    EXPECT_NE(note.find("magenta"), std::string::npos) << note;
    EXPECT_EQ(note.find("measured"), std::string::npos) << "nothing here is measured: " << note;
    flow_movie::QLook other;
    other.onset = 0.30f;
    other.vorticity_max = 0.25f;
    const std::string changed = flow_movie::vortex_note(other);
    EXPECT_NE(changed.find("30%"), std::string::npos) << changed;
    EXPECT_NE(changed.find("25%"), std::string::npos) << changed;

    web::CaptionInput in;
    in.clip = web::find_clip("S8");
    in.drone = web::find_drone("openframe5f");
    in.lines = true;
    in.pressure = true;
    in.cloud = true;
    in.shaded = true;
    in.blades = true;
    in.cell_mm = 1.25f;
    in.step_us = 25u;
    in.vortex_note = note;
    in.command = "flow_movie --web S8 --drone openframe5f --surface-pressure --vorticity-cloud --prop-blur mode=blades";
    const std::string text = web::caption_text(in);
    EXPECT_EQ(text.substr(0, text.find('\n')), "# 5 inch FPV quadcopter in hover: the air pressure on the airframe and beside the rotor blades, with the vortices round the rotors") << text;
    EXPECT_NE(text.find("vorticity round the rotors"), std::string::npos) << "the Shows line names the swirls: " << text;
    EXPECT_NE(text.find(note), std::string::npos) << "the caveats carry the vortex rule verbatim: " << text;
    EXPECT_NE(text.find("blade colour is the air pressure the rotor model makes beside the blades"), std::string::npos) << "O128's blade words stay: " << text;
    // without the cloud nothing changes: the pressure film's own words
    web::CaptionInput plain = in;
    plain.cloud = false;
    plain.vortex_note.clear();
    plain.command = "flow_movie --web S8 --drone openframe5f --surface-pressure --prop-blur mode=blades";  // no cloud flag in it either
    EXPECT_EQ(web::caption_text(plain).find("vortic"), std::string::npos) << web::caption_text(plain);
}

// --fixed-cloud-range (O144, the lead's call after the per-frame cloud top stepped 13.6% between frames): the cloud's top becomes a share of the CLIP's largest vorticity, read from the cache's
// headers, so it needs the cloud, and every frame already on disk (a redraw: --from-cache or --web-still), never a streamed or --simulate-only run.
TEST(FlowMovieWeb, TheFixedCloudRangeNeedsTheCloudAndTheWholeCacheOnDisk) {
    // fixed_cloud_range_refusal(fixed, nasa_cloud, stream, simulate_only, redraw, cached_frames, needed_frames)
    EXPECT_EQ(web::fixed_cloud_range_refusal(false, false, true, true, false, 0u, 300u), "") << "not asked: nothing to say";
    EXPECT_EQ(web::fixed_cloud_range_refusal(true, true, false, false, true, 300u, 300u), "");
    EXPECT_NE(web::fixed_cloud_range_refusal(true, false, false, false, true, 300u, 300u).find("--vorticity-cloud"), std::string::npos);
    EXPECT_NE(web::fixed_cloud_range_refusal(true, true, true, false, true, 300u, 300u).find("--stream"), std::string::npos);
    EXPECT_NE(web::fixed_cloud_range_refusal(true, true, false, true, true, 300u, 300u).find("--simulate-only"), std::string::npos);
    const std::string not_redraw = web::fixed_cloud_range_refusal(true, true, false, false, false, 300u, 300u);
    EXPECT_NE(not_redraw.find("--from-cache"), std::string::npos) << not_redraw;
    EXPECT_NE(not_redraw.find("--web-still"), std::string::npos) << not_redraw;
    const std::string few = web::fixed_cloud_range_refusal(true, true, false, false, true, 120u, 300u);
    EXPECT_NE(few.find("120"), std::string::npos) << few;
    EXPECT_NE(few.find("300"), std::string::npos) << few;
}

// The vorticity peak log (the cloud remake, O258). Pass 1 of a streamed run writes each frame's header maximum; pass 2 takes its range from the log and checks every frame against it.
namespace {
uint32_t float_bits(float v) {
    uint32_t b = 0;
    std::memcpy(&b, &v, sizeof b);
    return b;
}
std::string log_of(const std::vector<float>& maxima, std::string_view channel = "vorticity", bool header = true) {
    std::string text = header ? web::peak_log_header(channel) + "\n" : std::string();
    for (uint32_t k = 0; k < maxima.size(); ++k) text += web::peak_log_line(k, maxima[k]) + "\n";
    return text;
}
}  // namespace

TEST(FlowMovieWeb, ThePeakLogRoundTripsEveryFramesMaximumBitForBitAndNamesTheLargest) {
    const std::vector<float> maxima = {1.0f, 8240.123f, 0.1f, 12345.678f, 3.4e-3f};
    std::vector<float> back;
    EXPECT_EQ(web::parse_peak_log(log_of(maxima), 5u, "vorticity", back), "");
    ASSERT_EQ(back.size(), maxima.size());
    for (size_t k = 0; k < maxima.size(); ++k) EXPECT_EQ(float_bits(back[k]), float_bits(maxima[k])) << "frame " << k;
    EXPECT_EQ(web::peak_log_largest(back), 12345.678f);
    const std::string line = web::peak_log_line(17u, 8240.5f);
    EXPECT_EQ(line.rfind("17 ", 0), 0u) << line;
    EXPECT_NE(line.find(std::format("{:08x}", float_bits(8240.5f))), std::string::npos) << "the exact bits are in the line: " << line;
}

TEST(FlowMovieWeb, ATruncatedWrongLengthOutOfOrderOrDamagedPeakLogIsRefusedByName) {
    const std::vector<float> maxima = {1.0f, 2.0f, 3.0f};
    std::vector<float> out;
    EXPECT_NE(web::parse_peak_log("", 3u, "vorticity", out).find("empty"), std::string::npos);
    std::string cut = log_of(maxima);
    cut.pop_back();
    EXPECT_NE(web::parse_peak_log(cut, 3u, "vorticity", out).find("truncated"), std::string::npos) << "a last line with no newline is a run that stopped mid-write";
    const std::string few = web::parse_peak_log(log_of({1.0f, 2.0f}), 3u, "vorticity", out);
    EXPECT_NE(few.find('2'), std::string::npos) << few;
    EXPECT_NE(few.find('3'), std::string::npos) << few;
    std::string swapped = web::peak_log_header("vorticity") + "\n" + web::peak_log_line(0u, 1.0f) + "\n" + web::peak_log_line(2u, 2.0f) + "\n" + web::peak_log_line(1u, 3.0f) + "\n";
    EXPECT_NE(web::parse_peak_log(swapped, 3u, "vorticity", out).find("frame 2"), std::string::npos) << "the second line should be frame 1";
    std::string wrong_bits = log_of(maxima);
    const size_t at = wrong_bits.find(std::format("{:08x}", float_bits(2.0f)));
    ASSERT_NE(at, std::string::npos);
    wrong_bits.replace(at, 8u, "00000000");
    EXPECT_NE(web::parse_peak_log(wrong_bits, 3u, "vorticity", out).find("frame 1"), std::string::npos) << "the bits and the value disagree: the line was damaged";
    EXPECT_NE(web::parse_peak_log(log_of({1.0f, -2.0f, 3.0f}), 3u, "vorticity", out).find("frame 1"), std::string::npos) << "a maximum is not negative";
    EXPECT_NE(web::parse_peak_log(log_of({1.0f, std::numeric_limits<float>::infinity(), 3.0f}), 3u, "vorticity", out).find("frame 1"), std::string::npos);
    EXPECT_NE(web::parse_peak_log(log_of({0.0f, 0.0f, 0.0f}), 3u, "vorticity", out).find("no vorticity"), std::string::npos) << "a log whose every maximum is zero gives no range";
}

// O158: the tubes' levels are fractions of the clip's largest q_hat, so the same two passes run on that channel. The log says which channel it holds in its first line, and a pass 2 given the other
// channel's log is refused by name: fixing the tubes' levels from a vorticity log would be a wrong range with no error.
TEST(FlowMovieWeb, TheTubesFilmLogsAndReadsTheQHatChannelAndACloudFilmTheVorticity) {
    EXPECT_EQ(web::peak_log_channel(true), "q_hat") << "--pressure-colour: the tubes' levels";
    EXPECT_EQ(web::peak_log_channel(false), "vorticity") << "the cloud's range";
    EXPECT_EQ(web::peak_log_header("q_hat"), "# channel q_hat");
    EXPECT_EQ(web::peak_log_header("vorticity"), "# channel vorticity");
    const std::vector<float> maxima = {2.0e6f, 5.5e6f, 3.1e6f};
    std::vector<float> back;
    EXPECT_EQ(web::parse_peak_log(log_of(maxima, "q_hat"), 3u, "q_hat", back), "");
    ASSERT_EQ(back.size(), 3u);
    EXPECT_EQ(float_bits(back[1]), float_bits(5.5e6f));
    EXPECT_EQ(web::peak_log_largest(back), 5.5e6f);
    // the other channel's log
    const std::string wrong = web::parse_peak_log(log_of(maxima, "vorticity"), 3u, "q_hat", back);
    EXPECT_NE(wrong.find("vorticity"), std::string::npos) << wrong;
    EXPECT_NE(wrong.find("q_hat"), std::string::npos) << wrong;
    const std::string other = web::parse_peak_log(log_of(maxima, "q_hat"), 3u, "vorticity", back);
    EXPECT_NE(other.find("q_hat"), std::string::npos) << other;
    // a log with no header line is the one the first cloud remake wrote: vorticity, and refused for q_hat
    EXPECT_EQ(web::parse_peak_log(log_of(maxima, "vorticity", /*header=*/false), 3u, "vorticity", back), "") << "the c76698df format still reads as vorticity";
    EXPECT_NE(web::parse_peak_log(log_of(maxima, "vorticity", /*header=*/false), 3u, "q_hat", back).find("q_hat"), std::string::npos);
    // an all-zero q_hat log names its own channel
    EXPECT_NE(web::parse_peak_log(log_of({0.0f, 0.0f, 0.0f}, "q_hat"), 3u, "q_hat", back).find("no q_hat"), std::string::npos);
}

TEST(FlowMovieWeb, APeakMismatchIsNamedByFrameWithBothValuesAndAMissingFrameIsOne) {
    const std::vector<float> log = {1.0f, 8240.0f, 3.0f};
    EXPECT_EQ(web::peak_mismatch(log, 1u, "vorticity", 8240.0f), "");
    const std::string off = web::peak_mismatch(log, 1u, "vorticity", std::nextafter(8240.0f, 9000.0f));
    EXPECT_NE(off.find("frame 1"), std::string::npos) << "one ulp is a mismatch: " << off;
    EXPECT_NE(off.find("8240"), std::string::npos) << off;
    EXPECT_NE(off.find("vorticity"), std::string::npos) << off;
    const std::string beyond = web::peak_mismatch(log, 3u, "vorticity", 1.0f);
    EXPECT_NE(beyond.find("frame 3"), std::string::npos) << beyond;
    EXPECT_NE(beyond.find('3'), std::string::npos);
    EXPECT_NE(web::peak_mismatch(log, 1u, "q_hat", 9000.0f).find("q_hat"), std::string::npos) << "the stop message names the channel it checked";
}

TEST(FlowMovieWeb, ThePeakLogFlagsNeedAStreamedRunAndTheCloudOrTheTubesAndExcludeEachOther) {
    // peak_log_refusal(write, read, nasa_cloud, pressure_colour, stream, fixed_cloud_range)
    EXPECT_EQ(web::peak_log_refusal(false, false, false, false, false, false), "") << "not asked";
    EXPECT_EQ(web::peak_log_refusal(true, false, true, false, true, false), "");
    EXPECT_EQ(web::peak_log_refusal(false, true, true, false, true, false), "");
    EXPECT_EQ(web::peak_log_refusal(false, true, false, true, true, false), "") << "--pressure-colour alone gives the tubes' log to read";
    EXPECT_NE(web::peak_log_refusal(true, true, true, false, true, false).find("use one"), std::string::npos);
    EXPECT_NE(web::peak_log_refusal(true, false, true, false, false, false).find("--stream"), std::string::npos);
    EXPECT_NE(web::peak_log_refusal(false, true, true, false, false, false).find("--stream"), std::string::npos);
    const std::string neither = web::peak_log_refusal(false, true, false, false, true, false);
    EXPECT_NE(neither.find("--vorticity-cloud"), std::string::npos) << neither;
    EXPECT_NE(neither.find("--pressure-colour"), std::string::npos) << neither;
    EXPECT_NE(web::peak_log_refusal(false, true, true, false, true, true).find("--fixed-cloud-range"), std::string::npos);
    EXPECT_EQ(web::peak_log_refusal(true, false, false, false, true, false), "") << "writing the log does not need either: it is a maximum";
}

// The words follow the rule: with a clip-wide peak the card and caption say the cloud tops out at a share of the CLIP's largest vorticity (and its figure), the same in every frame; without one
// they say each frame's, as before.
TEST(FlowMovieWeb, TheVortexNoteNamesTheClipsLargestVorticityWhenTheRangeIsFixed) {
    flow_movie::QLook look;
    look.vorticity_max = 0.4f;
    const std::string per_frame = flow_movie::vortex_note(look);
    EXPECT_NE(per_frame.find("40% of each frame's largest vorticity"), std::string::npos) << per_frame;
    EXPECT_EQ(per_frame.find("the clip's"), std::string::npos) << per_frame;
    look.vorticity_peak = 18960.0f;
    const std::string fixed = flow_movie::vortex_note(look);
    EXPECT_NE(fixed.find("40% of the clip's largest vorticity"), std::string::npos) << fixed;
    EXPECT_NE(fixed.find("18960 per second"), std::string::npos) << fixed;
    EXPECT_NE(fixed.find("the same in every frame"), std::string::npos) << fixed;
    EXPECT_NE(fixed.find("7584 per second"), std::string::npos) << "the absolute top, 40% of the peak: " << fixed;
    EXPECT_NE(fixed.find("1138 per second"), std::string::npos) << "the absolute show threshold, 15% of that top: " << fixed;
    EXPECT_NE(fixed.find("weaker frames show fewer, dimmer swirls"), std::string::npos) << fixed;
    EXPECT_EQ(fixed.find("each frame's"), std::string::npos) << fixed;
    EXPECT_NE(fixed.find("the simulated air's own vorticity"), std::string::npos) << "the rest of the rule is unchanged: " << fixed;
    EXPECT_NE(fixed.find("not a measurement"), std::string::npos) << fixed;
}

// NO "NASA" IN A CAPTION OR A RECORD (Oversight, 2026-11-21, via the lead): a public caption that names NASA can read as NASA having made or endorsed the film, and footage records name no
// brand. The flags are neutral (--vorticity-cloud, --q-surfaces) and so is the Q-surface look's name (q-surfaces), and nothing the tool writes -- the "How rendered" command, the refusals a
// caption could quote, the view names that reach a file name or a record -- carries the word. A code comment may still credit where the look came from; the source scan is for the flag and the look's
// name only (a quoted "--nasa..." option and a "nasa" string literal).
namespace {
[[nodiscard]] std::string lowered(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}
[[nodiscard]] std::string whole_file(const char* relative) {
    std::ifstream in(fs::path(SPADE_REPO_DIR) / relative, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}
}  // namespace

TEST(FlowMovieWeb, NothingTheToolWritesNamesNasaAndTheLooksFlagsAreNeutral) {
    std::vector<std::string> said;
    for (const bool a : {false, true}) {
        for (const bool b : {false, true}) {
            for (const bool c : {false, true}) {
                said.push_back(web::nasa_refusal(a, b, c, !a, b, !c, a != b));
                said.push_back(web::surface_pressure_refusal(a, b, c, !a, b, !c, a != c, b));
                said.push_back(web::fixed_cloud_range_refusal(true, a, b, c, !a, 3u, 300u));
                said.push_back(web::fixed_cloud_range_refusal(true, true, a, b, c, 3u, 300u));
                said.push_back(web::from_cache_refusal(true, a, b, 1u, 300u));
            }
        }
    }
    for (const std::string& s : said) EXPECT_EQ(lowered(s).find("nasa"), std::string::npos) << s;
    for (const bool pressure : {false, true}) {
        for (const bool nasa : {false, true}) {
            for (const bool cloud : {false, true}) {
                const std::string view = web::s8_view_name(pressure, false, nasa, cloud, false, false);
                EXPECT_EQ(lowered(view).find("nasa"), std::string::npos) << view;
            }
        }
    }
    EXPECT_EQ(web::s8_view_name(false, false, true, false, false, false), "q-surfaces") << "the Q-surface look's neutral name";
    EXPECT_EQ(web::s8_view_name(false, false, true, true, false, false), "vorticity-cloud");
    // the refusals name the flags by their neutral names
    EXPECT_NE(web::nasa_refusal(true, true, false, true, false, false, false).find("--vorticity-cloud"), std::string::npos);
    EXPECT_NE(web::surface_pressure_refusal(true, true, false, true, false, false, true, false).find("--q-surfaces"), std::string::npos);
    EXPECT_NE(web::fixed_cloud_range_refusal(true, false, false, false, true, 300u, 300u).find("--vorticity-cloud"), std::string::npos);
    // a caption and its "How rendered" words for the cloud film
    web::CaptionInput in;
    in.clip = web::find_clip("S8");
    in.drone = web::find_drone("openframe5f");
    in.lines = true;
    in.pressure = true;
    in.cloud = true;
    in.shaded = true;
    in.blades = true;
    in.cell_mm = 1.25f;
    in.step_us = 25u;
    in.vortex_note = flow_movie::vortex_note(flow_movie::QLook{});
    in.command = "flow_movie --web S8 --drone openframe5f --surface-pressure --vorticity-cloud --fixed-cloud-range --prop-blur mode=blades";
    EXPECT_EQ(lowered(web::caption_text(in)).find("nasa"), std::string::npos) << web::caption_text(in);
    EXPECT_NE(web::caption_text(in).find("--vorticity-cloud"), std::string::npos);
    // the source: no quoted --nasa option and no "nasa" literal in the tool's own files
    for (const char* file : {"tools/flow_movie/main.cpp", "tools/flow_movie/web_masters.hpp", "tools/flow_movie/q_look.hpp"}) {
        const std::string text = whole_file(file);
        ASSERT_FALSE(text.empty()) << file;
        EXPECT_EQ(lowered(text).find("--nasa"), std::string::npos) << file << " still names a --nasa flag";
        EXPECT_EQ(text.find("\"nasa\""), std::string::npos) << file << " still names the look \"nasa\"";
    }
}

// ---- O158: the flags of the pressure-coloured tubes film, and the run's CG floor -----------------------------------------------------------------------------------------------
// --cg-floor N (Oversight: the pressure film's solve runs TIGHT): the solids pressure solve's CG iteration floor, passed to the run (Physics' LiveRun option; default 8, bit-identical to a run without
// the flag). Only 8 to 16 is taken; anything else is refused by name, with the range and what it was given, before any solve.
TEST(FlowMovieWeb, TheCgFloorIsEightToSixteenAndAnythingElseIsRefusedByName) {
    for (const uint32_t n : {8u, 9u, 12u, 16u}) EXPECT_EQ(web::cg_floor_refusal(n), "") << n;
    for (const uint32_t n : {0u, 1u, 7u, 17u, 100u}) {
        const std::string why = web::cg_floor_refusal(n);
        EXPECT_NE(why.find("--cg-floor"), std::string::npos) << n << ": " << why;
        EXPECT_NE(why.find("8"), std::string::npos) << n << ": " << why;
        EXPECT_NE(why.find("16"), std::string::npos) << n << ": " << why;
        EXPECT_NE(why.find(std::to_string(n)), std::string::npos) << "it says what it was given: " << why;
    }
}

// --pressure-colour (O158): the Q tubes (--q-surfaces) coloured by the air's pressure on the parts' own scale, in the pressure film. It needs both (the scale is the parts'), not the vorticity cloud
// (one wake look), and S8.
TEST(FlowMovieWeb, ThePressureColourNeedsTheTubesAndThePressureFilmAndNoCloud) {
    // pressure_colour_refusal(asked, s8, surface_pressure, q_surfaces, vorticity_cloud)
    EXPECT_EQ(web::pressure_colour_refusal(false, false, false, false, true), "") << "not asked: nothing to say";
    EXPECT_EQ(web::pressure_colour_refusal(true, true, true, true, false), "");
    EXPECT_NE(web::pressure_colour_refusal(true, false, true, true, false).find("S8"), std::string::npos);
    EXPECT_NE(web::pressure_colour_refusal(true, true, false, true, false).find("--surface-pressure"), std::string::npos);
    EXPECT_NE(web::pressure_colour_refusal(true, true, true, false, false).find("--q-surfaces"), std::string::npos);
    EXPECT_NE(web::pressure_colour_refusal(true, true, true, true, true).find("--vorticity-cloud"), std::string::npos);
    for (const bool a : {false, true}) {
        for (const bool b : {false, true}) {
            for (const bool c : {false, true}) {
                std::string why = web::pressure_colour_refusal(true, a, b, c, !a);
                std::transform(why.begin(), why.end(), why.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                EXPECT_EQ(why.find("nasa"), std::string::npos) << why;
            }
        }
    }
    // the pressure film and the tubes, which --surface-pressure refused as different looks, are one look with --pressure-colour
    EXPECT_EQ(web::surface_pressure_refusal(true, true, true, true, false, false, true, false, true), "");
    EXPECT_NE(web::surface_pressure_refusal(true, true, true, true, false, false, true, false, false).find("--q-surfaces"), std::string::npos);
    // the view it draws
    EXPECT_EQ(web::s8_view_name(true, false, true, false, false, false, true), "surface-pressure-tubes");
    EXPECT_EQ(web::s8_view_name(true, true, true, false, false, false, true), "surface-pressure-tubes-shaded");
    EXPECT_EQ(web::s8_view_name(true, false, true, false, false, false, false), "surface-pressure") << "tubes not asked for: as before";
    // surfaces vanish when faded: the tubes film does not fade the wake, as the plain Q surfaces do not
    EXPECT_FALSE(web::web_fade_applies("S8", false, false, true, false, true));
}

// The tubes film's caption (O158, O163): the pressure film with the vortices drawn as smooth surfaces coloured by the air's pressure. The title and the Shows line name that, the caveats carry the tube
// note (fixed levels, the parts' scale, display-only smoothing, not a measurement) and the blade sentence (O128) stays; nothing of the vorticity cloud or its colour is left in it.
TEST(FlowMovieWeb, TheTubesFilmsCaptionNamesTheTubesColouredByPressureAndKeepsTheBladeSentence) {
    web::CaptionInput in;
    in.clip = web::find_clip("S8");
    in.drone = web::find_drone("openframe5f");
    in.lines = true;
    in.pressure = true;
    in.tubes = true;
    in.shaded = true;
    in.blades = true;
    in.cell_mm = 1.25f;
    in.step_us = 25u;
    flow_movie::QLook look;
    look.q_peak = 20.0f;
    in.vortex_note = flow_movie::tube_note(look, 0.8f, 3u, true);
    in.command = "flow_movie --web S8 --drone openframe5f --surface-pressure --q-surfaces --pressure-colour --prop-blur mode=blades";
    const std::string text = web::caption_text(in);
    std::string lower = text;
    for (char& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    EXPECT_NE(text.find("with the vortices round the rotors as pressure-coloured surfaces"), std::string::npos) << text;
    EXPECT_NE(text.find("smooth surfaces in the same blue-to-red"), std::string::npos) << "the Shows line: " << text;
    EXPECT_NE(text.find("same scale as the parts"), std::string::npos) << "the tube note is in the caveats: " << text;
    EXPECT_NE(text.find("display only"), std::string::npos) << text;
    EXPECT_NE(text.find("spread over about 5 mm"), std::string::npos) << "the O128 blade sentence stays: " << text;
    EXPECT_EQ(lower.find("vorticity"), std::string::npos) << "nothing of the vorticity cloud is left: " << text;
    EXPECT_EQ(lower.find("soft cloud"), std::string::npos) << text;
    EXPECT_EQ(lower.find("nasa"), std::string::npos) << text;
}

// O158 (Oversight): the 5 inch FPV's film says how much of the rotor model's force lands in solid cells, from Physics' measurement of the solver's own build_solids on the film's propeller:
// the exact words below, on the FPV's card and no other drone's (the X500 carries no such claim). No caption anywhere carries the retracted geometry-only bounds (4%, 2%, about 4).
TEST(FlowMovieWeb, TheFpvCardSaysTheRotorForceInSolidCellsAsMeasuredAndNoCaptionCarriesTheRetractedBounds) {
    const std::string measured = "the actuator line's force reaching solid cells: measured at under 0.05% of the thrust at the motor tops, counting partly closed faces";
    const auto caption_of = [](const char* drone, float cell_mm, bool tubes) {
        web::CaptionInput in;
        in.clip = web::find_clip("S8");
        in.drone = web::find_drone(drone);
        in.lines = true;
        in.pressure = true;
        in.blades = true;
        in.tubes = tubes;
        in.shaded = true;
        in.cell_mm = cell_mm;
        in.step_us = 25u;
        in.command = "flow_movie --web S8";
        return web::caption_text(in);
    };
    const std::string fpv = caption_of("openframe5f", 1.25f, false);
    const std::string fpv_tubes = caption_of("openframe5f", 1.25f, true);
    const std::string x500 = caption_of("x500", 2.5f, false);
    EXPECT_NE(fpv.find(measured), std::string::npos) << fpv;
    EXPECT_NE(fpv_tubes.find(measured), std::string::npos) << fpv_tubes;
    EXPECT_EQ(x500.find("force reaching solid cells"), std::string::npos) << "the X500 carries no such claim: " << x500;
    for (const std::string* text : {&fpv, &fpv_tubes, &x500}) {
        EXPECT_EQ(text->find("4%"), std::string::npos) << *text;
        EXPECT_EQ(text->find("2%"), std::string::npos) << *text;
        EXPECT_EQ(text->find("about 4"), std::string::npos) << *text;
    }
}

// The cache's mark names a raised CG floor and nothing for the engine's own (O158): 0 (not given) and 8 are the same solve and give the same words, none; 12 names the floor, so a cache solved at
// another floor is never reused for it.
TEST(FlowMovieWeb, TheCacheMarkNamesARaisedCgFloorAndNothingForTheEnginesOwn) {
    EXPECT_EQ(web::cg_floor_mark(0u), "");
    EXPECT_EQ(web::cg_floor_mark(8u), "") << "8 is the engine's own floor: the same solve as 0";
    EXPECT_EQ(web::cg_floor_mark(12u), " cg_floor 12");
    EXPECT_NE(web::cg_floor_mark(12u), web::cg_floor_mark(16u));
}
