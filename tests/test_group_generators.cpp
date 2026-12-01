// test_group_generators.cpp -- the starter groups as pure functions of their parameters (scene/group_generators.hpp). A3b of the builder spec; Test/Docs' bars S8-S16
// (the shipped files equal the defaults, S8 and S15, are in test_library_starters.cpp). The checks use libm (std::sin, std::cos, std::acos) on purpose: the generators
// do not, so the closed forms below are an independent measurement of them.
//
//   GroupGenerators.TheDefaultsArePinned                                  S8: ring 8 gates r 8; figure-eight 12 gates r 8; slalom 8 poles at 3 m; wall corridor 4 pairs, 4 m clear
//   GroupGenerators.TheObjectSizesTheGeneratorsAssumeAreTheLibrarys       the gate, pole and wall object files hold the sizes the header names
//   GroupGenerators.TheRingIsTheClosedFormCircle                          S9: gate k at angle 360 k / N, radius r, y 0.85; chord 2 r sin(pi / N); closed; names gate_1..gate_N
//   GroupGenerators.TheFigureEightCrossesOnceAtRightAnglesAndIsSymmetric  S10: one crossing, the two passes 90 degrees apart, the x and z mirrors, radius scales x and z exactly
//   GroupGenerators.TheSlalomAlternatesAndSpacingChangesOnlyZ             S11
//   GroupGenerators.TheWallCorridorHasTheClearWidthAndTilesWithoutGap     S11
//   GroupGenerators.EveryGateFacesTheLapAndTheStartFacesGateOne           S12: +z of each gate within 15 degrees of the path there; the start in front of gate 1, facing it
//   GroupGenerators.EveryBadParameterIsRefusedByGeneratorAndName          S13: code and the "<generator> <parameter>:" prefix
//   GroupGenerators.AcceptedSetsAreValidAndRefusedSetsMakeNoGroup         S13: a grid; accepted -> validate_group_file ok and no two members in one place
//   GroupGenerators.TheSameParametersGiveTheSameBytesTwice                S16
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "scene/group_file.hpp"
#include "scene/group_generators.hpp"

namespace {

namespace sc = spade::scene;
using spade::Code;

constexpr double kPi = 3.14159265358979323846;

glm::dvec3 pos(const sc::GroupMember& m) { return glm::dvec3(m.pose.position); }
glm::dvec3 axis(const spade::SdfPose& p) {
    return glm::dquat(static_cast<double>(p.rotation.w), static_cast<double>(p.rotation.x), static_cast<double>(p.rotation.y), static_cast<double>(p.rotation.z)) *
           glm::dvec3(0.0, 0.0, 1.0);
}
double degrees_between(const glm::dvec3& a, const glm::dvec3& b) {
    const double c = glm::dot(glm::normalize(a), glm::normalize(b));
    return std::acos(std::fmax(-1.0, std::fmin(1.0, c))) * 180.0 / kPi;
}

sc::GroupFile ring(uint32_t count = 8, double radius = 8.0) {
    const auto g = sc::make_gate_ring({count, radius});
    EXPECT_TRUE(g.has_value()) << "ring " << count << " " << radius << ": " << (g.has_value() ? "" : g.error().context);
    return g.has_value() ? *g : sc::GroupFile{};
}
sc::GroupFile eight(uint32_t count = 12, double radius = 8.0) {
    const auto g = sc::make_figure_eight({count, radius});
    EXPECT_TRUE(g.has_value()) << "figure-eight " << count << " " << radius << ": " << (g.has_value() ? "" : g.error().context);
    return g.has_value() ? *g : sc::GroupFile{};
}

std::string slurp(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

// the direction of travel at gate k: the mean of the incoming and outgoing chords of the closed lap
glm::dvec3 lap_direction(const sc::GroupFile& g, std::size_t k) {
    const std::size_t n = g.members.size();
    return pos(g.members[(k + 1) % n]) - pos(g.members[(k + n - 1) % n]);
}

}  // namespace

TEST(GroupGenerators, TheDefaultsArePinned) {
    EXPECT_EQ(sc::RingParams{}.count, 8u);
    EXPECT_EQ(sc::RingParams{}.radius, 8.0);
    EXPECT_EQ(sc::FigureEightParams{}.count, 12u);
    EXPECT_EQ(sc::FigureEightParams{}.radius, 8.0);
    EXPECT_EQ(sc::SlalomParams{}.count, 8u);
    EXPECT_EQ(sc::SlalomParams{}.spacing, 3.0);
    EXPECT_EQ(sc::WallCorridorParams{}.segments, 4u);
    EXPECT_EQ(sc::WallCorridorParams{}.width, 4.0);

    const auto r = sc::make_gate_ring();
    const auto f = sc::make_figure_eight();
    const auto s = sc::make_slalom();
    const auto w = sc::make_wall_corridor();
    ASSERT_TRUE(r.has_value() && f.has_value() && s.has_value() && w.has_value());
    EXPECT_EQ(r->name, "gate_ring");
    EXPECT_EQ(r->members.size(), 8u);
    EXPECT_EQ(f->name, "figure_eight");
    EXPECT_EQ(f->members.size(), 12u);
    EXPECT_EQ(s->name, "slalom");
    EXPECT_EQ(s->members.size(), 8u);
    EXPECT_EQ(w->name, "wall_corridor");
    EXPECT_EQ(w->members.size(), 8u);
    for (const sc::GroupFile* g : {&*r, &*f, &*s, &*w}) {
        EXPECT_EQ(g->spawns.size(), 1u) << g->name;
        EXPECT_TRUE(sc::validate_group_file(*g).has_value()) << g->name;
    }
}

TEST(GroupGenerators, TheObjectSizesTheGeneratorsAssumeAreTheLibrarys) {
    const std::filesystem::path dir = std::filesystem::path(SPADE_REPO_DIR) / "assets" / "library" / "obstacles";
    const std::string gate = slurp(dir / "gate.object.yaml");
    const std::string pole = slurp(dir / "pole.object.yaml");
    const std::string wall = slurp(dir / "wall.object.yaml");
    EXPECT_NE(gate.find("params: [0.850000024, 0.850000024, 0.0500000007, 0]"), std::string::npos) << "a gate is a 0.85 half-extent frame";
    EXPECT_NE(pole.find("params: [0.0500000007, 1, 0, 0]"), std::string::npos) << "a pole is a cylinder of half height 1";
    EXPECT_NE(wall.find("params: [1.5, 1, 0.100000001, 0]"), std::string::npos) << "a wall is 3 m wide, 2 m tall, 0.2 m thick";
    EXPECT_EQ(sc::kGateHalfHeight, 0.85);
    EXPECT_EQ(sc::kPoleHalfHeight, 1.0);
    EXPECT_EQ(sc::kWallWidth, 3.0);
    EXPECT_EQ(sc::kWallThickness, 0.2);
}

TEST(GroupGenerators, TheRingIsTheClosedFormCircle) {
    for (const uint32_t n : {3u, 4u, 5u, 8u, 12u, 24u, 64u}) {
        const double least = 1.1 / std::sin(kPi / n);
        for (const double r : {least * 1.01, 8.0 > least ? 8.0 : least * 2.0, 40.0}) {
            const sc::GroupFile g = ring(n, r);
            ASSERT_EQ(g.members.size(), n);
            for (uint32_t k = 0; k < n; ++k) {
                const double a = 2.0 * kPi * k / n;
                const glm::dvec3 p = pos(g.members[k]);
                EXPECT_NEAR(p.x, r * std::cos(a), 1e-5) << n << " " << r << " gate " << k;
                EXPECT_NEAR(p.y, 0.85, 1e-6);
                EXPECT_NEAR(p.z, r * std::sin(a), 1e-5) << n << " " << r << " gate " << k;
                EXPECT_EQ(g.members[k].name, "gate_" + std::to_string(k + 1));
                EXPECT_EQ(g.members[k].object, "default:object.gate");
                EXPECT_EQ(g.members[k].pose.scale, 1.0f);
                // adjacent gates, and gate_N to gate_1 (the lap is closed)
                const glm::dvec3 q = pos(g.members[(k + 1) % n]);
                EXPECT_NEAR(glm::length(q - p), 2.0 * r * std::sin(kPi / n), 1e-4) << n << " " << r << " gate " << k;
            }
        }
    }
}

TEST(GroupGenerators, TheFigureEightCrossesOnceAtRightAnglesAndIsSymmetric) {
    const auto cross = [](double ax, double az, double bx, double bz) { return ax * bz - az * bx; };
    // wide enough that no two of n gates overlap (3 n m), and the shipped default (12, 8)
    const std::vector<std::pair<uint32_t, double>> sets = {{8, 24.0}, {12, 36.0}, {16, 48.0}, {24, 72.0}, {64, 192.0}, {12, 8.0}};
    for (const auto& [n, r] : sets) {
        const sc::GroupFile g = eight(n, r);
        ASSERT_EQ(g.members.size(), n);
        // the closed polygon through the gates in order: count the proper crossings of non-adjacent chords
        int crossings = 0;
        double heading_gap = 0.0;
        for (uint32_t i = 0; i < n; ++i) {
            for (uint32_t j = i + 2; j < n; ++j) {
                if (i == 0 && j == n - 1) continue;
                const glm::dvec3 a = pos(g.members[i]), b = pos(g.members[(i + 1) % n]);
                const glm::dvec3 c = pos(g.members[j]), d = pos(g.members[(j + 1) % n]);
                const double d1 = cross(b.x - a.x, b.z - a.z, c.x - a.x, c.z - a.z), d2 = cross(b.x - a.x, b.z - a.z, d.x - a.x, d.z - a.z);
                const double d3 = cross(d.x - c.x, d.z - c.z, a.x - c.x, a.z - c.z), d4 = cross(d.x - c.x, d.z - c.z, b.x - c.x, b.z - c.z);
                if (d1 * d2 < 0.0 && d3 * d4 < 0.0) {
                    ++crossings;
                    heading_gap = degrees_between(b - a, d - c);
                }
            }
        }
        EXPECT_EQ(crossings, 1) << "count " << n << ": a figure-eight crosses itself once";
        EXPECT_GE(heading_gap, 45.0) << "count " << n << ": the two passes through the crossing differ in heading";
        // SYMMETRY: the gate set is mirrored by x -> -x and by z -> -z
        for (const sc::GroupMember& m : g.members) {
            const glm::dvec3 p = pos(m);
            bool mirror_x = false, mirror_z = false;
            for (const sc::GroupMember& o : g.members) {
                const glm::dvec3 q = pos(o);
                if (std::fabs(q.x + p.x) < 1e-5 && std::fabs(q.z - p.z) < 1e-5) mirror_x = true;
                if (std::fabs(q.x - p.x) < 1e-5 && std::fabs(q.z + p.z) < 1e-5) mirror_z = true;
            }
            EXPECT_TRUE(mirror_x) << "count " << n << " gate " << m.name << " has no x mirror";
            EXPECT_TRUE(mirror_z) << "count " << n << " gate " << m.name << " has no z mirror";
        }
        // the closed form: t = 360 (k + 0.5) / N, (r cos t, 0.85, 0.5 r sin 2t)
        for (uint32_t k = 0; k < n; ++k) {
            const double t = 2.0 * kPi * (k + 0.5) / n;
            EXPECT_NEAR(pos(g.members[k]).x, r * std::cos(t), 1e-5);
            EXPECT_NEAR(pos(g.members[k]).z, 0.5 * r * std::sin(2.0 * t), 1e-5);
            EXPECT_NEAR(pos(g.members[k]).y, 0.85, 1e-6);
        }
    }
    // the radius scales x and z exactly (y and the start's y stay)
    const sc::GroupFile one = eight(12, 8.0), two = eight(12, 16.0);
    ASSERT_EQ(one.members.size(), two.members.size());
    for (std::size_t k = 0; k < one.members.size(); ++k) {
        EXPECT_NEAR(pos(two.members[k]).x, 2.0 * pos(one.members[k]).x, 1e-5);
        EXPECT_NEAR(pos(two.members[k]).z, 2.0 * pos(one.members[k]).z, 1e-5);
        EXPECT_EQ(pos(two.members[k]).y, pos(one.members[k]).y);
    }
    ASSERT_EQ(one.spawns.size(), 1u);
    ASSERT_EQ(two.spawns.size(), 1u);
    EXPECT_NEAR(two.spawns[0].pose.position.x, 2.0 * one.spawns[0].pose.position.x, 1e-5);
    EXPECT_NEAR(two.spawns[0].pose.position.z, 2.0 * one.spawns[0].pose.position.z, 1e-5);
    EXPECT_EQ(two.spawns[0].pose.position.y, one.spawns[0].pose.position.y);
}

TEST(GroupGenerators, TheSlalomAlternatesAndSpacingChangesOnlyZ) {
    const auto three = sc::make_slalom({8, 3.0});
    const auto five = sc::make_slalom({8, 5.0});
    ASSERT_TRUE(three.has_value() && five.has_value());
    ASSERT_EQ(three->members.size(), 8u);
    for (std::size_t i = 0; i < 8; ++i) {
        const sc::GroupMember& a = three->members[i];
        const sc::GroupMember& b = five->members[i];
        EXPECT_EQ(a.name, "pole_" + std::to_string(i + 1));
        EXPECT_EQ(a.object, "default:object.pole");
        EXPECT_EQ(a.pose.position.x, (i % 2 == 0) ? -1.5f : 1.5f) << "alternating sides";
        EXPECT_EQ(a.pose.position.y, 1.0f);
        EXPECT_NEAR(a.pose.position.z, 4.0 + 3.0 * static_cast<double>(i), 1e-5);
        EXPECT_NEAR(b.pose.position.z, 4.0 + 5.0 * static_cast<double>(i), 1e-5);
        EXPECT_EQ(a.pose.position.x, b.pose.position.x) << "spacing changes only z";
        EXPECT_EQ(a.pose.position.y, b.pose.position.y);
        EXPECT_EQ(a.pose.rotation, b.pose.rotation);
    }
}

TEST(GroupGenerators, TheWallCorridorHasTheClearWidthAndTilesWithoutGap) {
    for (const double width : {1.0, 4.0, 7.25}) {
        for (const uint32_t segments : {1u, 4u, 9u}) {
            const auto g = sc::make_wall_corridor({segments, width});
            ASSERT_TRUE(g.has_value()) << g.error().context;
            ASSERT_EQ(g->members.size(), 2u * segments);
            for (uint32_t i = 0; i < segments; ++i) {
                const sc::GroupMember& left = g->members[2 * i];
                const sc::GroupMember& right = g->members[2 * i + 1];
                EXPECT_EQ(left.name, "left_" + std::to_string(i + 1));
                EXPECT_EQ(right.name, "right_" + std::to_string(i + 1));
                EXPECT_EQ(left.object, "default:object.wall");
                // the clear width between the faces: the centre distance less one wall thickness
                EXPECT_NEAR(pos(right).x - pos(left).x - sc::kWallThickness, width, 1e-5) << width << " " << segments;
                EXPECT_NEAR(pos(left).x, -pos(right).x, 1e-6);
                EXPECT_NEAR(pos(left).z, pos(right).z, 1e-6) << "a pair faces across the corridor";
                // the wall's width runs along z (turned a quarter turn), and consecutive pairs touch edge to edge
                EXPECT_NEAR(std::fabs(axis(left.pose).x), 1.0, 1e-6) << "local +z is across the corridor";
                EXPECT_NEAR(pos(left).z, sc::kWallWidth * (i + 0.5), 1e-5);
                EXPECT_NEAR(pos(left).y, 1.0, 1e-6);
            }
            // the whole corridor: segments * 3 m from z = 0, no gap (centres 3 m apart) and no overlap
            EXPECT_NEAR(pos(g->members[2 * (segments - 1)]).z + sc::kWallWidth / 2.0, sc::kWallWidth * segments, 1e-5);
        }
    }
}

TEST(GroupGenerators, EveryGateFacesTheLapAndTheStartFacesGateOne) {
    const auto check = [](const sc::GroupFile& g, const char* what) {
        const std::size_t n = g.members.size();
        for (std::size_t k = 0; k < n; ++k) {
            EXPECT_LT(degrees_between(axis(g.members[k].pose), lap_direction(g, k)), 15.0) << what << " " << n << " gate " << k;
        }
        ASSERT_EQ(g.spawns.size(), 1u) << what;
        const sc::GroupSpawn& start = g.spawns[0];
        EXPECT_EQ(start.name, "start");
        EXPECT_NEAR(start.pose.position.y, 0.3, 1e-6);
        const glm::dvec3 to_gate = pos(g.members[0]) - glm::dvec3(start.pose.position.x, 0.85, start.pose.position.z);
        EXPECT_LT(degrees_between(axis(start.pose), glm::dvec3(to_gate.x, 0.0, to_gate.z)), 0.01) << what << " " << n << ": the start faces gate_1";
        EXPECT_GT(glm::dot(axis(start.pose), glm::dvec3(to_gate.x, 0.0, to_gate.z)), 0.0) << "and is behind it";
        // the lap's own direction at gate_1 is the start's heading, to within the lap's turn
        EXPECT_LT(degrees_between(axis(start.pose), axis(g.members[0].pose)), 90.0) << what;
    };
    for (const uint32_t n : {3u, 5u, 8u, 12u, 64u}) {
        check(ring(n, 1.1 / std::sin(kPi / n) * 1.02 + 1.0), "ring");
    }
    for (const uint32_t n : {8u, 12u, 20u, 64u}) {
        check(eight(n, 6.0 + 2.0 * n), "figure-eight");
    }
    // the ring's gates also lie along the exact tangent
    const sc::GroupFile g = ring(8, 8.0);
    for (uint32_t k = 0; k < 8; ++k) {
        const double a = 2.0 * kPi * k / 8.0;
        EXPECT_LT(degrees_between(axis(g.members[k].pose), glm::dvec3(-std::sin(a), 0.0, std::cos(a))), 0.01);
    }
}

TEST(GroupGenerators, TheOpenEndStartsAndTheFigureEightsClosestPairHold) {
    // S5/S12 gaps (TD, A3b): the slalom's and the corridor's start points are at the open end, 0.3 m up, facing +z
    const auto slalom = sc::make_slalom();
    const auto corridor = sc::make_wall_corridor();
    ASSERT_TRUE(slalom.has_value() && corridor.has_value());
    ASSERT_EQ(slalom->spawns.size(), 1u);
    ASSERT_EQ(corridor->spawns.size(), 1u);
    EXPECT_EQ(slalom->spawns[0].name, "start");
    EXPECT_EQ(slalom->spawns[0].pose.position, glm::vec3(0.0f, 0.3f, 0.0f));
    EXPECT_EQ(corridor->spawns[0].pose.position, glm::vec3(0.0f, 0.3f, -1.0f));
    EXPECT_LT(degrees_between(axis(slalom->spawns[0].pose), glm::dvec3(0, 0, 1)), 1e-4);
    EXPECT_LT(degrees_between(axis(corridor->spawns[0].pose), glm::dvec3(0, 0, 1)), 1e-4);
    EXPECT_GT(slalom->members[0].pose.position.z, slalom->spawns[0].pose.position.z) << "the poles are ahead of the start";
    EXPECT_GT(corridor->members[0].pose.position.z - 1.5, corridor->spawns[0].pose.position.z) << "the first wall is ahead of the start";

    // gates of the two passes near the crossing come closer than adjacent ones: over every accepted figure-eight set the closest pair is at least kMinGateSpacing
    int accepted = 0;
    for (uint32_t n = 8; n <= 64; n += 4) {
        for (const double r : {4.0, 6.0, 8.0, 12.0, 16.0, 30.0, 60.0}) {
            const auto g = sc::make_figure_eight({n, r});
            if (!g.has_value()) continue;
            ++accepted;
            double closest = 1e300;
            for (std::size_t i = 0; i < g->members.size(); ++i) {
                for (std::size_t j = i + 1; j < g->members.size(); ++j) {
                    closest = std::fmin(closest, glm::length(pos(g->members[i]) - pos(g->members[j])));
                }
            }
            EXPECT_GE(closest, sc::kMinGateSpacing - 1e-4) << n << " gates on " << r << " m";
        }
    }
    EXPECT_GT(accepted, 10);
    const auto crowded = sc::make_figure_eight({64, 16.0});
    ASSERT_FALSE(crowded.has_value()) << "64 gates on 16 m overlap near the crossing";
    EXPECT_EQ(crowded.error().context.rfind("figure-eight radius", 0), 0u) << crowded.error().context;
}

TEST(GroupGenerators, EveryBadParameterIsRefusedByGeneratorAndName) {
    const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
    struct Case {
        const char* prefix;
        spade::Result<sc::GroupFile> result;
    };
    const std::vector<Case> cases = {
        {"ring count", sc::make_gate_ring({2, 8.0})},
        {"ring count", sc::make_gate_ring({0, 8.0})},
        {"ring count", sc::make_gate_ring({65, 8.0})},
        {"ring radius", sc::make_gate_ring({8, 0.0})},
        {"ring radius", sc::make_gate_ring({8, -3.0})},
        {"ring radius", sc::make_gate_ring({8, nan})},
        {"ring radius", sc::make_gate_ring({8, inf})},
        {"ring radius", sc::make_gate_ring({8, 501.0})},
        {"ring radius", sc::make_gate_ring({8, 1.0})},  // 8 gates on a 1 m circle overlap
        {"figure-eight count", sc::make_figure_eight({4, 8.0})},
        {"figure-eight count", sc::make_figure_eight({10, 8.0})},
        {"figure-eight count", sc::make_figure_eight({68, 8.0})},
        {"figure-eight radius", sc::make_figure_eight({12, 0.0})},
        {"figure-eight radius", sc::make_figure_eight({12, nan})},
        {"figure-eight radius", sc::make_figure_eight({12, -1.0})},
        {"figure-eight radius", sc::make_figure_eight({12, 1.0})},  // the gates would overlap
        {"slalom count", sc::make_slalom({0, 3.0})},
        {"slalom count", sc::make_slalom({65, 3.0})},
        {"slalom spacing", sc::make_slalom({8, 0.0})},
        {"slalom spacing", sc::make_slalom({8, 0.5})},
        {"slalom spacing", sc::make_slalom({8, nan})},
        {"slalom spacing", sc::make_slalom({8, 51.0})},
        {"wall corridor segments", sc::make_wall_corridor({0, 4.0})},
        {"wall corridor segments", sc::make_wall_corridor({65, 4.0})},
        {"wall corridor width", sc::make_wall_corridor({4, 0.0})},
        {"wall corridor width", sc::make_wall_corridor({4, 0.4})},
        {"wall corridor width", sc::make_wall_corridor({4, nan})},
        {"wall corridor width", sc::make_wall_corridor({4, inf})},
        {"wall corridor width", sc::make_wall_corridor({4, 51.0})},
    };
    for (const Case& c : cases) {
        ASSERT_FALSE(c.result.has_value()) << c.prefix << " was accepted";
        EXPECT_EQ(c.result.error().code, Code::invalid_argument) << c.prefix;
        EXPECT_EQ(c.result.error().context.rfind(c.prefix, 0), 0u) << "'" << c.result.error().context << "' does not begin '" << c.prefix << "'";
    }
}

TEST(GroupGenerators, AcceptedSetsAreValidAndRefusedSetsMakeNoGroup) {
    const auto check = [](const spade::Result<sc::GroupFile>& r, const std::string& what) {
        if (!r.has_value()) {
            EXPECT_EQ(r.error().code, Code::invalid_argument) << what;
            return;
        }
        EXPECT_TRUE(sc::validate_group_file(*r).has_value()) << what;
        for (std::size_t i = 0; i < r->members.size(); ++i) {
            for (std::size_t j = i + 1; j < r->members.size(); ++j) {
                EXPECT_NE(r->members[i].pose.position, r->members[j].pose.position) << what << ": " << i << " and " << j << " in one place";
            }
        }
    };
    int accepted = 0, refused = 0;
    for (const uint32_t n : {0u, 2u, 3u, 4u, 7u, 8u, 12u, 32u, 64u, 65u}) {
        for (const double v : {-1.0, 0.0, 0.4, 1.0, 2.0, 4.0, 8.0, 50.0, 500.0, 501.0}) {
            const std::string at = std::to_string(n) + "," + std::to_string(v);
            const auto a = sc::make_gate_ring({n, v});
            const auto b = sc::make_figure_eight({n, v});
            const auto c = sc::make_slalom({n, v});
            const auto d = sc::make_wall_corridor({n, v});
            check(a, "ring " + at);
            check(b, "figure-eight " + at);
            check(c, "slalom " + at);
            check(d, "wall corridor " + at);
            for (const bool ok : {a.has_value(), b.has_value(), c.has_value(), d.has_value()}) (ok ? accepted : refused)++;
        }
    }
    EXPECT_GT(accepted, 20) << "the grid reaches accepted sets";
    EXPECT_GT(refused, 20) << "and refused ones";
}

TEST(GroupGenerators, TheSameParametersGiveTheSameBytesTwice) {
    const auto text = [](const spade::Result<sc::GroupFile>& g) {
        EXPECT_TRUE(g.has_value());
        const auto t = g.has_value() ? sc::group_to_yaml(*g) : spade::Result<std::string>(std::string());
        EXPECT_TRUE(t.has_value());
        return t.has_value() ? *t : std::string();
    };
    EXPECT_EQ(text(sc::make_gate_ring({11, 13.5})), text(sc::make_gate_ring({11, 13.5})));
    EXPECT_EQ(text(sc::make_figure_eight({20, 21.25})), text(sc::make_figure_eight({20, 21.25})));
    EXPECT_EQ(text(sc::make_slalom({5, 2.5})), text(sc::make_slalom({5, 2.5})));
    EXPECT_EQ(text(sc::make_wall_corridor({6, 3.5})), text(sc::make_wall_corridor({6, 3.5})));
    EXPECT_NE(text(sc::make_gate_ring({11, 13.5})), text(sc::make_gate_ring({11, 13.6})));
}
