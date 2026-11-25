// The blow-up illustration's paths (tools/flow_movie/blowup_paths.hpp, O186, re-founded on the announcement page's figure): streamlines of the library's leading field at one frame's tau, coloured by the
// angular rotation Omega = u_theta / r on a log scale from teal (slow) through blue to orange (fast), drawn as tapered ribbons.
#include <gtest/gtest.h>
#include <glm/gtc/quaternion.hpp>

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
    options.rings.clear();  // the golden-ratio seeds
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
        options.rings.clear();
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
        options.rings.clear();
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

TEST(FlowMovieBlowupPaths, AnElevatedCameraSeesTheTopCoilsRimAboveTheirHeightAndTheFitKeepsItInside) {
    const flow_movie::PathExtent e{2.0, 3.0};
    EXPECT_NEAR(flow_movie::view_extent(e, 0.0).vertical, 3.0, 1.0e-12);
    EXPECT_NEAR(flow_movie::view_extent(e, 90.0).vertical, 2.0, 1.0e-9) << "from straight above, the height is the radius";
    EXPECT_NEAR(flow_movie::view_extent(e, 18.0).vertical, 3.0 * std::cos(18.0 * 3.141592653589793 / 180.0) + 2.0 * std::sin(18.0 * 3.141592653589793 / 180.0), 1.0e-12);
    EXPECT_GT(flow_movie::view_extent(e, 18.0).vertical, 3.0 * 0.95 + 0.6) << "the 2.0-wide body adds 0.62 to the height at 18 degrees";
    EXPECT_EQ(flow_movie::view_extent(e, 18.0).horizontal, 2.0);
    const float tight = flow_movie::camera_distance_for_extent(flow_movie::view_extent(e, 18.0), 1.0f, 1.9f, 0.1f);
    const float loose = flow_movie::camera_distance_for_extent(e, 1.0f, 1.9f, 0.1f);
    EXPECT_GT(tight, loose) << "an elevated view needs the camera farther back to keep the top coils in the picture";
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

// ---- iteration 3 (Oversight, Cameron O240): rings of seeds, a compact envelope, lit tubes ------------------------------------------------------------------------------------------------------

TEST(FlowMovieBlowupPaths, TheDefaultSeedsAreRingsAtFixedRadiiAndHeightsWithEquallySpacedAzimuthsAndNoStrandLeavesTheEnvelope) {
    const bv::Field field{bv::Params{}};
    const std::vector<flow_movie::SeedRing> rings = flow_movie::default_rings();
    ASSERT_GE(rings.size(), 10u);
    size_t want = 0;
    size_t inner = 0, outer = 0;
    for (const auto& r : rings) {
        EXPECT_GT(r.count, 1u);
        EXPECT_LT(r.x, 3.0) << "inside X_v = 3, where the field has an inflow and an axial flow";
        EXPECT_LT(std::fabs(r.eta), 0.5);
        want += r.count;
        (r.x < 0.5 ? inner : outer) += r.count;
    }
    EXPECT_GT(inner, outer / 2) << "the fast inner helices are the visual focus: they get a large share";
    flow_movie::PathOptions options;
    EXPECT_EQ(options.rings.size(), rings.size()) << "the rings are the default";
    EXPECT_LE(options.stop_radius, 1.25) << "the envelope: a compact silhouette, no flyaway strands";
    EXPECT_LE(options.stop_z, 1.35);
    options.max_points = 1000000;  // no decimation: the seed is at path.seed
    for (const double tau : kTaus) {
        const auto paths = flow_movie::blowup_paths(field, tau, options);
        ASSERT_EQ(paths.size(), want) << "tau " << tau << ": one strand to a seed";
        std::vector<std::vector<double>> azimuths(rings.size());
        for (const auto& path : paths) {
            const glm::dvec3 p = path.points[path.seed];
            const auto s = field.similarity(std::hypot(p.x, p.y), p.z, tau);
            size_t which = rings.size();
            for (size_t k = 0; k < rings.size(); ++k) {
                if (std::fabs(s.x - rings[k].x) <= 1.0e-6 * (1.0 + rings[k].x) && std::fabs(s.eta - rings[k].eta) <= 1.0e-6) which = k;
            }
            ASSERT_LT(which, rings.size()) << "tau " << tau << ": every seed is on a ring (X " << s.x << ", eta " << s.eta << ")";
            azimuths[which].push_back(std::atan2(p.y, p.x));
            EXPECT_LE(std::hypot(p.x, p.y), 1.05 * options.stop_radius * field.extent(tau).core_radius) << "tau " << tau << ": inside the envelope";
        }
        for (size_t k = 0; k < rings.size(); ++k) {
            ASSERT_EQ(azimuths[k].size(), rings[k].count) << "ring " << k;
            std::sort(azimuths[k].begin(), azimuths[k].end());
            for (size_t j = 0; j < azimuths[k].size(); ++j) {
                const double next = j + 1 < azimuths[k].size() ? azimuths[k][j + 1] : azimuths[k][0] + 6.283185307179586;
                EXPECT_NEAR(next - azimuths[k][j], 6.283185307179586 / rings[k].count, 1.0e-6) << "ring " << k << ": equal azimuths";
            }
        }
        double widest = 0.0;
        for (const auto& path : paths) {
            for (const glm::dvec3& p : path.points) widest = std::max(widest, std::hypot(p.x, p.y));
        }
        EXPECT_LE(widest, 1.05 * 1.25 * field.extent(tau).core_radius) << "tau " << tau << ": no strand leaves the envelope";
    }
}

namespace {

[[nodiscard]] flow_movie::Path straight_path(const glm::dvec3& from, const glm::dvec3& step, double omega, size_t n = 30) {
    flow_movie::Path path;
    for (size_t k = 0; k < n; ++k) {
        path.points.push_back(from + step * static_cast<double>(k));
        path.omega.push_back(omega);
    }
    path.seed = n / 2;
    return path;
}

[[nodiscard]] float brightness(const glm::vec3& c) { return c.x + c.y + c.z; }

}  // namespace

TEST(FlowMovieBlowupPaths, ATubeIsThreeStackedLayersRimBodyHighlightEachTaperedAndLiftedTowardTheEye) {
    const flow_movie::OmegaScale scale{1.0, 100.0};
    const std::vector<flow_movie::Path> paths = {straight_path({-1.0, 0.0, 0.0}, {0.07, 0.0, 0.0}, 10.0)};
    flow_movie::TubeLook look;
    look.lift = 0.01f;
    const auto lines = flow_movie::tube_polylines(paths, scale, 1.0, look);
    const size_t pieces = flow_movie::kBlowupTaperPieces;
    ASSERT_EQ(lines.size(), 3u * pieces) << "rim, body and highlight, every layer in the same pieces";
    const size_t mid = pieces / 2;
    const auto& rim = lines[mid];
    const auto& body = lines[pieces + mid];
    const auto& high = lines[2u * pieces + mid];
    EXPECT_GT(rim.width_px, body.width_px);
    EXPECT_GT(body.width_px, high.width_px);
    EXPECT_GT(high.width_px, 0.0f);
    ASSERT_EQ(rim.points.size(), body.points.size());
    const size_t m = body.points.size() / 2;
    EXPECT_LT(brightness(rim.colours[m]), brightness(body.colours[m])) << "the rim is the dark edge";
    EXPECT_GT(brightness(high.colours[m]), brightness(body.colours[m])) << "the highlight is the light on the tube's ridge";
    const auto from_eye = [&](const spade::render::FlowPolyline& l) { return glm::length(look.eye - l.points[m]); };
    EXPECT_LT(from_eye(body), from_eye(rim)) << "each layer is lifted toward the eye";
    EXPECT_LT(from_eye(high), from_eye(body));
    EXPECT_NEAR(from_eye(rim) - from_eye(body), look.lift, 1.0e-4f);
    for (const auto& l : lines) {
        EXPECT_EQ(l.points.size(), l.colours.size());
        EXPECT_GE(l.width_px, 0.5f);
        EXPECT_LE(l.width_px, 64.0f);
        EXPECT_EQ(l.shading, spade::render::LineShading::gradient);
        EXPECT_FALSE(l.aa) << "hard edges, the picture is supersampled: overlapping soft capsule edges bead a strand at every joint";
    }
    EXPECT_LT(lines[0].width_px, 0.5f * lines[mid].width_px) << "the layers taper toward the ends, as the ribbons do";
}

TEST(FlowMovieBlowupPaths, TheDepthCueKeepsTheFarStrandsSaturatedAndTheFadeIsTheLooksNotAConstant) {
    const flow_movie::OmegaScale scale{1.0, 100.0};
    flow_movie::TubeLook look;
    EXPECT_LE(look.fade, 0.15f) << "the cue was 0.25: the last frame's skirt read lavender-grey";
    const size_t pieces = flow_movie::kBlowupTaperPieces;
    const auto far_body = [&](float fade) {
        look.fade = fade;
        const auto lines = flow_movie::tube_polylines({straight_path({-1.0, 5.0, 0.0}, {0.07, 0.0, 0.0}, 90.0)}, scale, 1.0, look);  // orange, 15 from the eye: the far end of the cue
        return lines.at(pieces + pieces / 2).colours.at(lines.at(pieces + pieces / 2).colours.size() / 2);
    };
    const glm::vec3 saturated = far_body(0.12f), washed = far_body(0.25f);
    const auto spread = [](const glm::vec3& c) { return std::max(c.x, std::max(c.y, c.z)) - std::min(c.x, std::min(c.y, c.z)); };
    EXPECT_GT(spread(saturated), spread(washed)) << "less fade, more colour";
    EXPECT_GT(spread(saturated), 0.3f) << "an orange strand at the far end of the cue is still orange, not near white";
    EXPECT_LT(std::min(saturated.x, std::min(saturated.y, saturated.z)), 0.6f) << "its dullest channel is nowhere near white";
}

TEST(FlowMovieBlowupPaths, TheCameraShiftsLeftSoTheSceneSitsRightOfTheReadoutPanel) {
    spade::render::Camera c;
    c.position = glm::vec3(1.0f, 2.0f, 3.0f);
    c.orientation = glm::angleAxis(0.5f, glm::vec3(0.0f, 1.0f, 0.0f));
    const spade::render::Camera moved = flow_movie::shifted_right_of_panel(c, 0.2f);
    const glm::vec3 right = c.orientation * glm::vec3(1.0f, 0.0f, 0.0f);
    EXPECT_NEAR(glm::length(moved.position - (c.position - 0.2f * right)), 0.0f, 1.0e-6f);
    EXPECT_EQ(moved.orientation, c.orientation);
    EXPECT_EQ(flow_movie::shifted_right_of_panel(c, 0.0f).position, c.position);
}

// ---- iteration 4 (Cameron O253): can the TRUE flow make the page's spindle? --------------------------------------------------------------------------------------------------------------------

TEST(FlowMovieBlowupPaths, TheSpindleRingsSeedTheOuterStrandsOnlyInAMidPlaneBandAndTheInnerOnesNearTheAxis) {
    const auto rings = flow_movie::spindle_rings();
    size_t inner = 0, middle = 0, outer = 0;
    for (const auto& r : rings) {
        EXPECT_GT(r.count, 1u);
        EXPECT_LT(r.x, 3.9) << "inside the larger X_v the spindle runs with";
        (r.x < 0.5 ? inner : (r.x < 1.0 ? middle : outer)) += r.count;
        if (r.x >= 0.5) {
            EXPECT_LE(std::fabs(r.eta), 0.1) << "nothing is seeded at a large radius away from the mid-plane (X " << r.x << ")";
        }
        if (r.x < 0.5) {
            EXPECT_GE(std::fabs(r.eta), 0.15) << "the inner strands start off the mid-plane, where their axial flow lifts them";
        }
    }
    EXPECT_GE(outer, 40u);
    EXPECT_GE(inner, 50u);
    EXPECT_GT(middle, 0u);
    const flow_movie::PathOptions o = flow_movie::spindle_options();
    EXPECT_EQ(o.rings.size(), rings.size());
    EXPECT_GE(o.stop_z, 2.5) << "the helices climb well past the sheet";
    EXPECT_GE(o.max_turns, 5.0);
}

TEST(FlowMovieBlowupPaths, WithTheStandInsLargerAmplitudeTheTrueFlowDrawsASpindleWideAtTheMidPlaneAndNarrowAbove) {
    for (const double u_amp : {1.0, 2.0}) {
        bv::Params params;
        params.u_amp = u_amp;
        params.x_v = 3.9;
        const bv::Field field{params};
        for (const double tau : {1.0e-1, 1.0e-2, 1.0e-4}) {
            const auto paths = flow_movie::blowup_paths(field, tau, flow_movie::spindle_options());
            const auto extent = field.extent(tau);
            double mid_reach = 0.0, high_reach = 0.0, highest = 0.0;
            for (const auto& path : paths) {
                for (const glm::dvec3& p : path.points) {
                    const double r = std::hypot(p.x, p.y), z = std::fabs(p.z) / extent.core_half_height;
                    if (z <= 0.3) mid_reach = std::max(mid_reach, r);
                    if (z >= 2.0) high_reach = std::max(high_reach, r);
                    highest = std::max(highest, z);
                }
            }
            EXPECT_GT(highest, 1.5) << "u_amp " << u_amp << " tau " << tau << ": some strand climbs to 1.5 core half-heights (the highest is " << highest << ")";
            EXPECT_GT(mid_reach, 0.0);
            EXPECT_LT(high_reach, 0.95 * mid_reach) << "u_amp " << u_amp << " tau " << tau << ": above 2 half-heights the strands are inside the mid-plane sheet's reach (" << high_reach << " against " << mid_reach << ")";
        }
    }
}

TEST(FlowMovieBlowupPaths, AFunnelNarrowsTheRadialLimitWithHeightSoTheSilhouetteIsASpindleAndZeroLeavesTheCylinder) {
    bv::Params params;
    params.u_amp = 1.0;
    params.x_v = 3.9;
    const bv::Field field{params};
    const double tau = 1.0e-2;
    const auto extent = field.extent(tau);
    flow_movie::PathOptions cylinder = flow_movie::spindle_options();
    cylinder.funnel = 0.0;
    flow_movie::PathOptions spindle = flow_movie::spindle_options();
    EXPECT_GE(spindle.funnel, 0.5) << "the spindle layout narrows";
    const double z_stop = spindle.stop_z * extent.core_half_height, r_stop = spindle.stop_radius * extent.core_radius;
    double cylinder_top = 0.0, spindle_top = 0.0, highest = 0.0;
    for (const auto& path : flow_movie::blowup_paths(field, tau, cylinder)) {
        for (const glm::dvec3& p : path.points) {
            if (std::fabs(p.z) >= 0.5 * z_stop) cylinder_top = std::max(cylinder_top, std::hypot(p.x, p.y));
        }
    }
    for (const auto& path : flow_movie::blowup_paths(field, tau, spindle)) {
        for (const glm::dvec3& p : path.points) {
            const double limit = r_stop * (1.0 - spindle.funnel * std::min(1.0, std::fabs(p.z) / z_stop));
            EXPECT_LE(std::hypot(p.x, p.y), 1.05 * limit + 1.0e-12) << "z " << p.z / extent.core_half_height << " half-heights: inside the funnel (one step's slack)";
            if (std::fabs(p.z) >= 0.5 * z_stop) spindle_top = std::max(spindle_top, std::hypot(p.x, p.y));
            highest = std::max(highest, std::fabs(p.z) / extent.core_half_height);
        }
    }
    EXPECT_LT(spindle_top, 0.75 * cylinder_top) << "above half the axial stop the funnel's strands are inside 0.75 of the cylinder's (" << spindle_top << " against " << cylinder_top << ")";
    EXPECT_GT(highest, 1.5) << "the helices still climb";
}

TEST(FlowMovieBlowupPaths, ThePiecesLayoutSeedsTheCoreAtSixHeightsAndTheSheetOnlyAtTheMidPlaneAndEndsEachPieceAfterItsTurns) {
    const auto rings = flow_movie::pieces_rings();
    std::vector<double> heights;
    size_t inner = 0, outer = 0, total = 0;
    for (const auto& r : rings) {
        total += r.count;
        if (r.x < 0.5) {
            inner += r.count;
            if (std::find(heights.begin(), heights.end(), r.eta) == heights.end()) heights.push_back(r.eta);
        } else {
            outer += r.count;
            EXPECT_LE(std::fabs(r.eta), 0.1) << "the sheet is seeded only in the mid-plane band (X " << r.x << ")";
        }
    }
    EXPECT_EQ(heights.size(), 6u);
    EXPECT_GE(*std::max_element(heights.begin(), heights.end()), 0.4);
    EXPECT_LE(*std::min_element(heights.begin(), heights.end()), -0.4);
    EXPECT_GE(inner, 100u) << "the fast core's helices are the focus";
    size_t arcs = 0;
    for (const auto& r : rings) {
        if (r.x >= 3.0 && r.turns > 0.0) {
            arcs += r.count;
            EXPECT_GE(r.turns, 0.25) << "the wide middle's arcs run a quarter to half a turn (X " << r.x << ")";
            EXPECT_LE(r.turns, 0.5);
        }
    }
    EXPECT_GE(arcs, 60u) << "mid-plane arcs out to X 6 make the sheet the widest part";
    EXPECT_GE(std::max_element(rings.begin(), rings.end(), [](const auto& a, const auto& b) { return a.x < b.x; })->x, 6.0);
    for (const double turns : {0.5, 1.0, 1.5}) {
        const flow_movie::PathOptions o = flow_movie::pieces_options(turns);
        EXPECT_EQ(o.funnel, 0.0) << "no crop: trace length and seeding only";
        EXPECT_LE(total * o.max_points * 3u + total * 3u * flow_movie::kBlowupTaperPieces, spade::render::kMaxFlowLineVertices) << "three layers of every piece stay inside the vertex budget";
        bv::Params params;
        params.u_amp = 1.0;
        params.x_v = 3.9;
        const bv::Field field{params};
        const double tau = 1.0e-2;
        EXPECT_TRUE(o.stop_outward);
        const auto pieces = flow_movie::blowup_paths(field, tau, o);
        for (const auto& ring : rings) {
            const double q = tau / (1.0 - ring.eta * ring.eta);
            const double u_r = field.velocity_cyl(std::sqrt(2.0 * q * ring.x), ring.eta * std::pow(q, 0.5 - field.params().h), tau).r;
            if (u_r > 0.0) ADD_FAILURE() << "ring X " << ring.x << " eta " << ring.eta << " seeds where u_r = " << u_r << " > 0";
        }
        EXPECT_EQ(pieces.size(), total) << "every seed gives a piece (none starts where the flow already turns outward)";
        for (const auto& path : pieces) {
            size_t outward = 0;
            for (const glm::dvec3& p : path.points) {
                if (field.velocity_cyl(std::hypot(p.x, p.y), p.z, tau).r > 0.0) ++outward;
            }
            EXPECT_LE(outward, 3u) << "a piece ends where its own streamline turns outward (only the step that crosses it may lie beyond)";
            double turned = 0.0;
            for (size_t k = 0; k + 1 < path.points.size(); ++k) {
                const glm::dvec3 a = path.points[k], b = path.points[k + 1];
                turned += std::fabs(std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y));
            }
            EXPECT_LE(turned, 2.0 * turns * 6.2832 + 1.0) << "a piece turns at most `turns` each way (" << turns << ")";
        }
    }
}

TEST(FlowMovieBlowupPaths, ThePerspectiveFitKeepsAWideFlatBodysNearRimInsideThePictureWhereTheOrthographicFitCutsItOff) {
    std::vector<glm::vec3> disc;
    for (int k = 0; k < 72; ++k) {
        const float a = 6.2831853f * static_cast<float>(k) / 72.0f;
        disc.push_back(glm::vec3(2.0f * std::cos(a), 0.0f, 2.0f * std::sin(a)));
    }
    const float elevation = 18.0f * 3.14159265f / 180.0f, fov = 0.8f, aspect = 1920.0f / 1004.0f, margin = 0.12f;
    const auto make = [&](float d) {
        spade::render::Camera c;
        const glm::vec3 direction(0.0f, std::sin(elevation), std::cos(elevation));
        c.position = d * direction;
        c.orientation = glm::quatLookAt(-direction, glm::vec3(0.0f, 1.0f, 0.0f));
        return c;
    };
    const flow_movie::PathExtent flat{2.0, 0.0};
    const float ortho = flow_movie::camera_distance_for_extent(flow_movie::view_extent(flat, 18.0), fov, aspect, margin);
    const float fitted = flow_movie::projected_fit_distance(disc, make, fov, aspect, margin, ortho);
    EXPECT_GT(fitted, 1.03f * ortho) << "the near rim is magnified: the fit has to back off (ortho " << ortho << ", fitted " << fitted << ")";
    const spade::render::Camera c = make(fitted);
    const glm::vec3 right = c.orientation * glm::vec3(1.0f, 0.0f, 0.0f), up = c.orientation * glm::vec3(0.0f, 1.0f, 0.0f), forward = c.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
    EXPECT_GT(glm::dot(-c.position, forward), 0.0f) << "the camera looks at the origin";
    float worst = 0.0f;
    for (const glm::vec3& p : disc) {
        const glm::vec3 v = p - c.position;
        const float depth = glm::dot(v, forward);
        worst = std::max({worst, std::fabs(glm::dot(v, right)) / (depth * std::tan(0.5f * fov) * aspect), std::fabs(glm::dot(v, up)) / (depth * std::tan(0.5f * fov))});
    }
    EXPECT_LE(worst, 1.0f - margin + 1.0e-3f);
    EXPECT_GT(worst, 1.0f - margin - 0.1f) << "and it is not backed off further than it needs";
}

// ---- iteration 4d (Cameron O261): no machined rings -------------------------------------------------------------------------------------------------------------------------------------------------

TEST(FlowMovieBlowupPaths, TheJitteredSeedsNeverShareARadiusAHeightOrAPhaseAndLieOnlyWhereTheFlowHasAnInflow) {
    const double x_v = 3.9;
    const auto rings = flow_movie::jitter_rings(x_v, 0.25);
    const auto again = flow_movie::jitter_rings(x_v, 0.25);
    ASSERT_EQ(rings.size(), again.size());
    for (size_t i = 0; i < rings.size(); ++i) {
        EXPECT_EQ(rings[i].x, again[i].x) << "the same run draws the same picture";
        EXPECT_EQ(rings[i].eta, again[i].eta);
        EXPECT_EQ(rings[i].count, 1u) << "one seed a ring: the phase is the golden angle of the ring's index, never a shared set of equal azimuths";
        EXPECT_LT(rings[i].x, x_v) << "no seed where the flow is pure swirl (X >= x_v)";
        EXPECT_GT(rings[i].x, 0.0);
    }
    std::vector<double> xs, etas, sheet_x;
    size_t sheet = 0, helices = 0;
    for (const auto& r : rings) {
        xs.push_back(r.x);
        etas.push_back(r.eta);
        if (r.min_inward > 0.0) {
            ++sheet;
            sheet_x.push_back(r.x);
            EXPECT_GE(r.x, 0.8) << "the sheet is seeded away from the axis, where the inflow is";
            EXPECT_LE(std::fabs(r.eta), 0.1) << "and in the mid-plane band";
        } else {
            ++helices;
            EXPECT_LT(r.x, 0.5);
        }
    }
    EXPECT_GE(sheet, 100u);
    EXPECT_GE(helices, 80u);
    std::sort(xs.begin(), xs.end());
    std::sort(etas.begin(), etas.end());
    EXPECT_TRUE(std::adjacent_find(xs.begin(), xs.end()) == xs.end()) << "no two seeds share a radius";
    EXPECT_TRUE(std::adjacent_find(etas.begin(), etas.end()) == etas.end()) << "or a height";
    std::sort(sheet_x.begin(), sheet_x.end());
    double gap = 0.0;
    for (size_t i = 1; i < sheet_x.size(); ++i) gap = std::max(gap, sheet_x[i] - sheet_x[i - 1]);
    EXPECT_LT(gap, 0.15) << "a low-discrepancy set has no big gap in X over the sheet (150 seeds over 2.9)";
}

TEST(FlowMovieBlowupPaths, ASheetPieceIsDrawnOnlyIfItMovesInwardByTheStatedFractionAndStartsAtItsSeed) {
    constexpr double kMinInward = 0.25;
    for (const double u_amp : {1.0, 2.0}) {
        bv::Params params;
        params.u_amp = u_amp;
        params.x_v = 3.9;
        const bv::Field field{params};
        const double tau = 1.0e-2;
        const flow_movie::PathOptions options = flow_movie::jitter_options(params.x_v, 1.5, kMinInward, 0.0);
        EXPECT_TRUE(options.forward_only);
        const auto paths = flow_movie::blowup_paths(field, tau, options);
        size_t sheet_seeds = 0;
        for (const auto& r : options.rings) sheet_seeds += r.min_inward > 0.0 ? r.count : 0u;
        std::vector<double> inward;
        for (const auto& path : paths) {
            EXPECT_EQ(path.seed, 0u) << "a piece starts at its seed (downstream only)";
            if (path.inward >= 0.0) {
                EXPECT_GE(path.inward, kMinInward) << "u_amp " << u_amp;
                inward.push_back(path.inward);
                const double r_seed = std::hypot(path.points.front().x, path.points.front().y);
                double r_min = r_seed;
                for (const glm::dvec3& p : path.points) r_min = std::min(r_min, std::hypot(p.x, p.y));
                EXPECT_NEAR((r_seed - r_min) / r_seed, path.inward, 0.02) << "the stored fraction is the drawn piece's own (the thinning keeps the end points)";
            }
        }
        std::sort(inward.begin(), inward.end());
        ASSERT_GE(inward.size(), 40u) << "u_amp " << u_amp << ": drawn sheet pieces";
        EXPECT_LE(inward.size(), sheet_seeds);
        EXPECT_GE(inward[inward.size() / 2], kMinInward) << "the median drawn piece moves inward by at least the fraction";
        if (u_amp == 1.0) {
            EXPECT_LT(inward.size(), sheet_seeds) << "where the inflow is too weak (near X_v) a piece is not drawn at all";
        }
    }
}

TEST(FlowMovieBlowupPaths, ATubeWiderThanTheRenderersLimitIsClampedToIt) {
    // 30 px ribbons drawn 3x as large for supersampling ask for 90 px; the polyline pass refuses more than 64 ("the width is not 0 or 0.5 to 64 pixels")
    const flow_movie::OmegaScale scale{1.0, 100.0};
    const std::vector<flow_movie::Path> paths = {straight_path({-1.0, 0.0, 0.0}, {0.07, 0.0, 0.0}, 1.2)};
    flow_movie::TubeLook look;
    look.max_px = 90.0f;
    for (const auto& line : flow_movie::tube_polylines(paths, scale, 1.0, look)) {
        EXPECT_LE(line.width_px, 64.0f);
        EXPECT_GE(line.width_px, 0.5f);
    }
}

TEST(FlowMovieBlowupPaths, ATubesLayerCountCanBeCutToTheBodyAloneOrRimAndBody) {
    const flow_movie::OmegaScale scale{1.0, 100.0};
    const std::vector<flow_movie::Path> paths = {straight_path({-1.0, 0.0, 0.0}, {0.07, 0.0, 0.0}, 10.0)};
    flow_movie::TubeLook look;
    for (const uint32_t layers : {1u, 2u, 3u}) {
        look.layers = layers;
        EXPECT_EQ(flow_movie::tube_polylines(paths, scale, 1.0, look).size(), layers * flow_movie::kBlowupTaperPieces) << layers;
    }
    look.layers = 1;
    const auto body = flow_movie::tube_polylines(paths, scale, 1.0, look);
    look.layers = 3;
    const auto all = flow_movie::tube_polylines(paths, scale, 1.0, look);
    EXPECT_EQ(body[flow_movie::kBlowupTaperPieces / 2].width_px, all[flow_movie::kBlowupTaperPieces + flow_movie::kBlowupTaperPieces / 2].width_px) << "the body alone is the body layer";
}

TEST(FlowMovieBlowupPaths, TheFastRotatingStrandsAreThinnerAndTheFarOnesFadeTowardWhite) {
    const flow_movie::OmegaScale scale{1.0, 100.0};
    flow_movie::TubeLook look;
    const size_t pieces = flow_movie::kBlowupTaperPieces;
    const auto body_mid = [&](const std::vector<flow_movie::Path>& paths) {
        const auto lines = flow_movie::tube_polylines(paths, scale, 1.0, look);
        return lines.at(pieces + pieces / 2);
    };
    const auto slow = body_mid({straight_path({-1.0, 0.0, 0.0}, {0.07, 0.0, 0.0}, 1.5)});
    const auto fast = body_mid({straight_path({-1.0, 0.0, 0.0}, {0.07, 0.0, 0.0}, 80.0)});
    EXPECT_LT(fast.width_px, 0.75f * slow.width_px) << "the fastest strands are the thinnest, the slowest the broadest";
    // the paper's (x1, x2, z) is the engine's (x, -z, y): world z = -x2; the eye is at world z = 10
    const auto near_body = body_mid({straight_path({-1.0, -5.0, 0.0}, {0.07, 0.0, 0.0}, 10.0)});  // world z = 5: 5 from the eye
    const auto far_body = body_mid({straight_path({-1.0, 5.0, 0.0}, {0.07, 0.0, 0.0}, 10.0)});    // world z = -5: 15 from the eye
    const size_t m = near_body.points.size() / 2;
    const auto low = [](const glm::vec3& c) { return std::min(c.x, std::min(c.y, c.z)); };
    EXPECT_GT(low(far_body.colours[m]), low(near_body.colours[m]) + 0.05f) << "a depth cue: farther is paler";
}

TEST(FlowMovieBlowupPaths, AFramesTubesStayInsideTheRenderersVertexBudget) {
    const bv::Field field{bv::Params{}};
    for (const double tau : kTaus) {
        const auto paths = flow_movie::blowup_paths(field, tau);
        const flow_movie::OmegaScale scale = flow_movie::frame_omega_scale(paths);
        const auto lines = flow_movie::tube_polylines(paths, scale, field.extent(tau).core_radius, flow_movie::TubeLook{});
        ASSERT_FALSE(lines.empty()) << "tau " << tau;
        size_t vertices = 0;
        for (const auto& l : lines) vertices += l.points.size();
        EXPECT_LE(vertices, spade::render::kMaxFlowLineVertices) << "tau " << tau << ": three layers of every strand, joints included";
    }
}
