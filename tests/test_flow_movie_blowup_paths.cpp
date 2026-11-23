// The blow-up illustration's paths (tools/flow_movie/blowup_paths.hpp, O186, re-founded on the announcement page's figure): streamlines of the library's leading field at one frame's tau, coloured by the
// angular rotation Omega = u_theta / r on a log scale from teal (slow) through blue to orange (fast), drawn as tapered ribbons.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "../tools/flow_movie/blowup_paths.hpp"

namespace {

namespace bv = spade::blowup_viz;

[[nodiscard]] flow_movie::BlowupFilm film() {
    flow_movie::BlowupFilm f;
    f.clock.tau_first = 0.1;
    f.clock.tau_last = 1.0e-4;
    f.clock.frames = 31;
    return f;
}

constexpr double kTaus[] = {0.1, 1.0e-2, 1.0e-4};

}  // namespace

TEST(FlowMovieBlowupPaths, TheAngularRotationIsUThetaOverRAndFiniteOnTheAxis) {
    for (const double h : {0.005, 0.3}) {
        bv::Params params;
        params.h = h;
        const bv::Field field{params};
        for (const double tau : kTaus) {
            const double core = field.extent(tau).core_radius;
            for (const double z : {0.0, 0.3 * field.extent(tau).core_half_height}) {
                for (const double fraction : {0.1, 0.4, 0.8}) {
                    const double r = fraction * core;
                    const double want = field.velocity_cyl(r, z, tau).theta / r;
                    EXPECT_NEAR(flow_movie::angular_rotation(field, r, z, tau), want, 1.0e-9 * std::fabs(want)) << "h " << h << " tau " << tau << " r " << r << " z " << z;
                }
                const double axis = flow_movie::angular_rotation(field, 0.0, z, tau);
                ASSERT_TRUE(std::isfinite(axis)) << "h " << h << " tau " << tau;
                const double near = field.velocity_cyl(1.0e-7 * core, z, tau).theta / (1.0e-7 * core);
                EXPECT_NEAR(axis, near, 1.0e-5 * near) << "the axis value is the limit r -> 0 (h " << h << ", tau " << tau << ")";
            }
        }
    }
}

TEST(FlowMovieBlowupPaths, TheSeedsAreDeterministicInsideTheCoreAndEveryPathFollowsTheVelocity) {
    const bv::Field field{bv::Params{}};
    flow_movie::PathOptions options;
    options.seeds = 24;
    options.max_points = 1000000;  // no decimation: the tangent is the field's at every point
    for (const double tau : kTaus) {
        const auto a = flow_movie::blowup_paths(field, tau, options);
        const auto b = flow_movie::blowup_paths(field, tau, options);
        ASSERT_EQ(a.size(), b.size());
        ASSERT_GE(a.size(), 20u) << "tau " << tau << ": almost every seed makes a path";
        for (size_t i = 0; i < a.size(); ++i) {
            ASSERT_EQ(a[i].points.size(), b[i].points.size());
            ASSERT_EQ(a[i].points.size(), a[i].omega.size());
            for (size_t k = 0; k < a[i].points.size(); ++k) {
                ASSERT_EQ(a[i].points[k], b[i].points[k]) << "the same tau and options give the same bits";
            }
            const glm::dvec3 seed = a[i].points[a[i].seed];
            const bv::Similarity s = field.similarity(std::hypot(seed.x, seed.y), seed.z, tau);
            EXPECT_LT(s.x, 3.0) << "tau " << tau << " path " << i << ": a seed is inside X_v, where the inflow and the axial flow are";
            EXPECT_LT(std::fabs(s.eta), 0.5);
            double worst = 1.0;
            for (size_t k = 0; k + 1 < a[i].points.size(); k += 7) {
                const glm::dvec3 d = glm::normalize(a[i].points[k + 1] - a[i].points[k]);
                const glm::dvec3 mid = 0.5 * (a[i].points[k] + a[i].points[k + 1]);
                const bv::Vec3 v = field.velocity(mid.x, mid.y, mid.z, tau);
                const glm::dvec3 u = glm::normalize(glm::dvec3(v.x, v.y, v.z));
                worst = std::min(worst, glm::dot(d, u));
            }
            EXPECT_GT(worst, 0.999) << "tau " << tau << " path " << i << ": a step lies along the velocity at its middle (the cosine)";
        }
    }
}

TEST(FlowMovieBlowupPaths, APathEndsAtTheAxialStopAfterAtMostTheTurnsAndKeepsAtMostItsPoints) {
    const bv::Field field{bv::Params{}};
    for (const double tau : kTaus) {
        flow_movie::PathOptions options;
        options.seeds = 120;
        const auto paths = flow_movie::blowup_paths(field, tau, options);
        ASSERT_GE(paths.size(), 100u);
        const double stop = options.stop_z * field.extent(tau).core_half_height;
        const double stop_r = options.stop_radius * field.extent(tau).core_radius;
        size_t points = 0;
        for (const auto& path : paths) {
            EXPECT_LE(path.points.size(), options.max_points + 1u);
            points += path.points.size();
            for (const glm::dvec3& p : path.points) {
                EXPECT_LE(std::fabs(p.z), 1.05 * stop) << "tau " << tau << ": no point is past the axial stop (one step's slack)";
                EXPECT_LE(std::hypot(p.x, p.y), 1.05 * stop_r) << "tau " << tau << ": nor past the radial stop";
            }
            double turned = 0.0;
            for (size_t k = 0; k + 1 < path.points.size(); ++k) {
                const glm::dvec3 a = path.points[k], b = path.points[k + 1];
                turned += std::fabs(std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y));
            }
            EXPECT_LE(turned, 2.0 * options.max_turns * 6.2832 + 1.0) << "a path turns at most max_turns each way";
        }
        EXPECT_LE(points + paths.size() * flow_movie::kBlowupTaperPieces, spade::render::kMaxFlowLineVertices) << "the whole frame, the taper pieces' shared joints included, is inside the renderer's line budget";
    }
}

TEST(FlowMovieBlowupPaths, TheColourScaleIsLogFromTealThroughBlueToOrangeAndClamps) {
    const flow_movie::OmegaScale scale{10.0, 1.0e4};
    const glm::vec3 low = flow_movie::omega_colour(10.0, scale), middle = flow_movie::omega_colour(std::sqrt(10.0 * 1.0e4), scale), high = flow_movie::omega_colour(1.0e4, scale);
    EXPECT_GT(low.g, low.r + 0.3f) << "the slow end is a teal: green and blue over red";
    EXPECT_GT(low.b, low.r + 0.3f);
    EXPECT_GT(middle.b, middle.g + 0.2f) << "the middle is a blue";
    EXPECT_GT(middle.b, middle.r + 0.5f);
    EXPECT_GT(high.r, high.b + 0.5f) << "the fast end is an orange: red over green over blue";
    EXPECT_GT(high.g, high.b);
    EXPECT_EQ(flow_movie::omega_colour(1.0, scale), low) << "below the scale is the low end";
    EXPECT_EQ(flow_movie::omega_colour(1.0e9, scale), high) << "above it is the high end";
    EXPECT_EQ(flow_movie::omega_colour(-3.0, scale), low) << "a non-positive Omega reads as the low end, not a failure";
    const glm::vec3 geometric = flow_movie::omega_colour(std::sqrt(10.0 * 1.0e4), scale), arithmetic = flow_movie::omega_colour(0.5 * (10.0 + 1.0e4), scale);
    EXPECT_NE(geometric, arithmetic) << "the axis is logarithmic: the geometric mean is the middle, not the arithmetic";
}

TEST(FlowMovieBlowupPaths, TheFilmsScaleRunsFromTheFirstFramesSlowestToTheLastFramesAxis) {
    const flow_movie::BlowupFilm f = film();
    const flow_movie::OmegaScale scale = flow_movie::film_omega_scale(f);
    const bv::Field field{f.params};
    EXPECT_GT(scale.hi, scale.lo);
    EXPECT_GE(scale.hi, flow_movie::angular_rotation(field, 0.0, 0.0, 1.0e-4)) << "the top holds the last frame's axis value";
    EXPECT_LT(scale.lo, flow_movie::angular_rotation(field, 0.0, 0.0, 0.1)) << "the bottom is below the first frame's axis value";
    EXPECT_GT(scale.hi / scale.lo, 500.0) << "about a thousandfold over the film (Omega ~ tau^-(1 + h))";
    const flow_movie::OmegaScale own = flow_movie::frame_omega_scale(flow_movie::blowup_paths(field, 0.1));
    EXPECT_GT(own.hi, own.lo);
    EXPECT_LT(own.hi, scale.hi) << "the first frame's own top is far under the film's";
}

TEST(FlowMovieBlowupPaths, TheRibbonsTaperToPointsAndTheAxisPointsUpWithAnArrowhead) {
    EXPECT_LT(flow_movie::ribbon_width(0.0, 10.0f), 1.0f);
    EXPECT_LT(flow_movie::ribbon_width(1.0, 10.0f), 1.0f);
    EXPECT_FLOAT_EQ(flow_movie::ribbon_width(0.5, 10.0f), 10.0f);
    EXPECT_GT(flow_movie::ribbon_width(0.25, 10.0f), flow_movie::ribbon_width(0.1, 10.0f));
    const bv::Field field{bv::Params{}};
    const auto paths = flow_movie::blowup_paths(field, 1.0e-2);
    const flow_movie::OmegaScale scale = flow_movie::frame_omega_scale(paths);
    const auto lines = flow_movie::path_polylines(paths, scale, 1.0, 8.0f);
    ASSERT_FALSE(lines.empty());
    size_t vertices = 0;
    float thin = 1.0e9f, wide = 0.0f;
    for (const auto& line : lines) {
        EXPECT_EQ(line.points.size(), line.colours.size());
        EXPECT_GE(line.width_px, 0.5f);
        EXPECT_LE(line.width_px, 64.0f);
        vertices += line.points.size();
        thin = std::min(thin, line.width_px);
        wide = std::max(wide, line.width_px);
    }
    EXPECT_LT(thin, 2.0f);
    EXPECT_GT(wide, 5.0f);
    EXPECT_LE(vertices, spade::render::kMaxFlowLineVertices);
    EXPECT_EQ(lines.size(), paths.size() * flow_movie::kBlowupTaperPieces) << "each path is the same number of pieces";
    // the paper's (x1, x2, z) is the engine's (x, -z, y): the paper's +z is up
    EXPECT_EQ(flow_movie::blowup_world_point(glm::dvec3(1.0, 2.0, 3.0), 2.0), glm::vec3(0.5f, 1.5f, -1.0f));
    const auto axis = flow_movie::axis_polylines(1.0f, 2.0f, 0.2f);
    ASSERT_EQ(axis.size(), 3u) << "the shaft and two barbs";
    EXPECT_EQ(axis[0].points.front(), glm::vec3(0.0f, -1.0f, 0.0f));
    EXPECT_EQ(axis[0].points.back(), glm::vec3(0.0f, 2.0f, 0.0f));
    EXPECT_EQ(axis[1].points.front(), glm::vec3(0.0f, 2.0f, 0.0f)) << "the barbs start at the tip";
    EXPECT_LT(axis[1].points.back().y, 2.0f);
    EXPECT_GT(flow_movie::paths_radius(paths, 1.0), 0.0);
    EXPECT_NEAR(flow_movie::paths_radius(paths, 2.0), 0.5 * flow_movie::paths_radius(paths, 1.0), 1.0e-9) << "twice the physical length per world metre halves the world size";
}

TEST(FlowMovieBlowupPaths, ASharedOfTheSeedsSitsNearTheAxisSoTheFastCoreHasHelicesOfItsOwn) {
    const bv::Field field{bv::Params{}};
    for (const double tau : kTaus) {
        flow_movie::PathOptions options;
        options.seeds = 100;
        const auto paths = flow_movie::blowup_paths(field, tau, options);
        size_t near = 0;
        double fastest = 0.0, slowest = 1.0e300;
        for (const auto& path : paths) {
            const glm::dvec3 seed = path.points[path.seed];
            const bv::Similarity s = field.similarity(std::hypot(seed.x, seed.y), seed.z, tau);
            if (s.x < options.core_x_max) ++near;
            fastest = std::max(fastest, path.omega[path.seed]);
            slowest = std::min(slowest, path.omega[path.seed]);
        }
        EXPECT_GE(near, static_cast<size_t>(0.3 * options.seeds)) << "tau " << tau << ": the core's share of the seeds";
        EXPECT_LE(near, static_cast<size_t>(0.6 * options.seeds)) << "and the rest is outside it";
        EXPECT_GT(fastest, 3.0 * slowest) << "tau " << tau << ": the seeds span the fast core and the slow edge";
    }
}

TEST(FlowMovieBlowupPaths, TheExtentAndTheCameraDistanceFitBothTheHeightAndTheWidth) {
    const bv::Field field{bv::Params{}};
    const auto paths = flow_movie::blowup_paths(field, 1.0e-2);
    const flow_movie::PathExtent e = flow_movie::paths_extent(paths, 1.0);
    double up = 0.0, side = 0.0;
    for (const auto& path : paths) {
        for (const glm::dvec3& p : path.points) {
            up = std::max(up, std::fabs(p.z));
            side = std::max(side, std::hypot(p.x, p.y));
        }
    }
    EXPECT_NEAR(e.vertical, up, 1.0e-6 * up) << "the paper's z is the engine's y";
    EXPECT_NEAR(e.horizontal, side, 1.0e-6 * side);
    EXPECT_NEAR(flow_movie::paths_extent(paths, 4.0).vertical, 0.25 * up, 1.0e-6 * up);
    const float fov = 0.7f;
    for (const float aspect : {1.0f, 2.7f}) {
        const float d = flow_movie::camera_distance_for_extent(e, fov, aspect, 0.08f);
        ASSERT_GT(d, 0.0f);
        const float half_height = std::tan(0.5f * fov) * d;
        EXPECT_LE(e.vertical, 0.92 * half_height + 1.0e-4) << "the body is inside the picture's height with the margin (aspect " << aspect << ")";
        EXPECT_LE(e.horizontal, 0.92 * half_height * aspect + 1.0e-4) << "and inside its width";
        EXPECT_TRUE(e.vertical >= 0.9 * 0.92 * half_height - 1.0e-4 || e.horizontal >= 0.9 * 0.92 * half_height * aspect - 1.0e-4) << "and one of the two just touches it: no slack beyond the margin (aspect " << aspect << ")";
    }
}

TEST(FlowMovieBlowupPaths, ATubeIsDarkestAlongTheLightAndBrightestAcrossIt) {
    const glm::vec3 light = glm::normalize(glm::vec3(0.3f, 0.8f, 0.5f));
    EXPECT_NEAR(flow_movie::tube_shade(light, light), 0.55f, 1.0e-5f);
    EXPECT_NEAR(flow_movie::tube_shade(-light, light), 0.55f, 1.0e-5f) << "a tube has no direction";
    const glm::vec3 across = glm::normalize(glm::cross(light, glm::vec3(0.0f, 0.0f, 1.0f)));
    EXPECT_NEAR(flow_movie::tube_shade(across, light), 1.0f, 1.0e-5f);
    const glm::vec3 slanted = glm::normalize(across + light);
    EXPECT_GT(flow_movie::tube_shade(slanted, light), 0.55f);
    EXPECT_LT(flow_movie::tube_shade(slanted, light), 1.0f);
}
