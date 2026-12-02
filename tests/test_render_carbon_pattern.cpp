// test_render_carbon_pattern.cpp -- realistic-materials slice D, the carbon weave (render/surface_pattern.hpp's PatternKind::carbon; Core's SurfacePatternKind::carbon through scene_from_world as kind 5).
//
// THE WEAVE. A 2/2 twill: the surface is cut into cubic cells one tow wide (scale_m); a cell (i, j, k) shows colour_a (the tow lying one way, on top) when (i + j + k) mod 4 is 0 or 1 and colour_b (the tow
// lying the other way) when it is 2 or 3: two cells over, two under, along the diagonal of any axis-aligned plane, the rib of a twill. Like the checker it is a function of the world position on all three axes,
// so a floor, a wall and a curved part each show the diagonal. The pixel's footprint is filtered EXACTLY: with the phase i^n the wave is Re(P) + Im(P) for P the product of the three axes' averaged i^floor(u),
// and each average has a closed form (the antiderivative of i^floor(u) is periodic), so, as the checker's, the average of the hard weave over the pixel's box is what comes out.
//
// CB1 the hard cells. CB2 a box of one whole period (4 cells) on any axis averages to the mean exactly. CB3 the filtered value is the exact average of the hard weave over the box (an exact cell-overlap integral in
// double, 400 seeded boxes, footprints 0 to 6 cells). CB4 the kind is valid, one past it is refused by name. CB5 the weave is deterministic and its colour never leaves the segment between the two tones.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>

#include <glm/glm.hpp>

#include "render/surface_pattern.hpp"

namespace {

using spade::render::PatternKind;
using spade::render::SurfacePattern;

[[nodiscard]] SurfacePattern carbon(float scale_m = 0.01f) {
    SurfacePattern p;
    p.kind = PatternKind::carbon;
    p.colour_a = glm::vec3(0.04f, 0.045f, 0.05f);
    p.colour_b = glm::vec3(0.12f, 0.125f, 0.13f);
    p.scale_m = scale_m;
    return p;
}

[[nodiscard]] int floor_mod4(int n) { return ((n % 4) + 4) % 4; }

}  // namespace

// CB1 -- the hard cells. At the centre of every cell of a 11 x 11 x 11 block of tows the colour is colour_a for (i + j + k) mod 4 in {0, 1} and colour_b for {2, 3}, with no footprint.
TEST(CarbonPattern, CB1TheHardCellsAreTwoOverTwoUnderAlongTheDiagonal) {
    const SurfacePattern p = carbon(0.01f);
    int a = 0, b = 0;
    for (int i = -5; i <= 5; ++i) {
        for (int j = -5; j <= 5; ++j) {
            for (int k = -5; k <= 5; ++k) {
                const glm::vec3 centre((static_cast<float>(i) + 0.5f) * 0.01f, (static_cast<float>(j) + 0.5f) * 0.01f, (static_cast<float>(k) + 0.5f) * 0.01f);
                const glm::vec3 got = spade::render::pattern_albedo(p, centre, glm::vec3(0.0f));
                const bool top_a = floor_mod4(i + j + k) < 2;
                const glm::vec3 want = top_a ? p.colour_a : p.colour_b;
                EXPECT_NEAR(got.x, want.x, 1.0e-6f) << i << "," << j << "," << k;
                EXPECT_NEAR(got.y, want.y, 1.0e-6f) << i << "," << j << "," << k;
                EXPECT_NEAR(got.z, want.z, 1.0e-6f) << i << "," << j << "," << k;
                (top_a ? a : b)++;
            }
        }
    }
    EXPECT_EQ(a + b, 11 * 11 * 11);
    EXPECT_GT(a, 600);  // the two tones are in near-equal share: the weave is balanced
    EXPECT_GT(b, 600);
}

// CB1b -- the diagonal. On the plane y = 0.5 cell (the ground) the colour is constant along x + z = const and steps every two cells across it: moving one cell in x then one in z back is the same tow's run.
TEST(CarbonPattern, CB1bTheRibRunsAlongTheDiagonalOfAnAxisAlignedPlane) {
    const SurfacePattern p = carbon(0.01f);
    const auto at = [&](int i, int k) { return spade::render::pattern_albedo(p, glm::vec3((static_cast<float>(i) + 0.5f) * 0.01f, 0.005f, (static_cast<float>(k) + 0.5f) * 0.01f), glm::vec3(0.0f)); };
    for (int i = -6; i <= 6; ++i) {
        for (int k = -6; k <= 6; ++k) {
            EXPECT_EQ(at(i, k), at(i + 1, k - 1)) << "along the rib " << i << "," << k;
            EXPECT_EQ(at(i, k), at(i + 4, k)) << "the period is four cells " << i << "," << k;
        }
    }
    EXPECT_NE(at(0, 0), at(2, 0)) << "two cells across the rib the other tow is on top";
}

// CB2 -- a box of one whole period on any single axis, hard on the other two, is exactly the mean of the two tones.
TEST(CarbonPattern, CB2AWholePeriodOnAnyAxisAveragesToTheMean) {
    const SurfacePattern p = carbon(0.01f);
    const glm::vec3 mean = 0.5f * (p.colour_a + p.colour_b);
    std::mt19937 rng(2024u);
    std::uniform_real_distribution<float> u(-3.0f, 3.0f);
    for (int axis = 0; axis < 3; ++axis) {
        for (int n = 0; n < 40; ++n) {
            const glm::vec3 pos(u(rng) * 0.01f, u(rng) * 0.01f, u(rng) * 0.01f);
            glm::vec3 fp(0.0f);
            fp[axis] = 0.04f;  // 4 cells
            const glm::vec3 got = spade::render::pattern_albedo(p, pos, fp);
            EXPECT_NEAR(got.x, mean.x, 1.0e-5f) << "axis " << axis << " sample " << n;
            EXPECT_NEAR(got.y, mean.y, 1.0e-5f) << "axis " << axis << " sample " << n;
            EXPECT_NEAR(got.z, mean.z, 1.0e-5f) << "axis " << axis << " sample " << n;
        }
    }
}

// CB3 -- the filtered value is the exact average of the hard weave over the pixel's box. The box is `centre +- footprint / 2` on each axis (an axis with footprint 0 is a point); the reference sums the overlap
// of the box with every cell it touches, in double, and takes the colour as the mean plus the averaged wave times the half difference. 400 seeded boxes, each footprint between 0 and 6 cells.
TEST(CarbonPattern, CB3TheFilteredWeaveIsTheExactAverageOfTheHardWeaveOverTheBox) {
    const SurfacePattern p = carbon(0.5f);  // a large tow so the float position keeps its digits
    std::mt19937 rng(99u);
    std::uniform_real_distribution<float> pos(-8.0f, 8.0f), fpc(0.0f, 6.0f);
    const glm::dvec3 a(p.colour_a), b(p.colour_b), mean = 0.5 * (a + b);
    double worst = 0.0;
    for (int n = 0; n < 400; ++n) {
        const glm::vec3 centre(pos(rng) * 0.5f, pos(rng) * 0.5f, pos(rng) * 0.5f);
        glm::vec3 fp(fpc(rng) * 0.5f, fpc(rng) * 0.5f, fpc(rng) * 0.5f);
        if (n % 5 == 0) fp.y = 0.0f;  // a flat box too
        const glm::vec3 got = spade::render::pattern_albedo(p, centre, fp);
        // the exact average, in cell units (the raster's edge offset 1e-3 of a cell is the same shift on every axis)
        const double edge = static_cast<double>(spade::render::kPatternEdge);
        double lo[3], hi[3];
        for (int c = 0; c < 3; ++c) {
            const double u = static_cast<double>(centre[c]) / 0.5 + edge;
            const double half = 0.5 * static_cast<double>(fp[c]) / 0.5;
            lo[c] = u - half;
            hi[c] = u + half;
        }
        double sum = 0.0, vol = 1.0;
        bool point[3];
        for (int c = 0; c < 3; ++c) {
            point[c] = !(hi[c] - lo[c] > 1.0e-4);
            vol *= point[c] ? 1.0 : (hi[c] - lo[c]);
        }
        const auto cells = [&](int c, auto&& visit) {
            if (point[c]) {
                visit(static_cast<int>(std::floor(0.5 * (lo[c] + hi[c]))), 1.0);
                return;
            }
            for (int i = static_cast<int>(std::floor(lo[c])); static_cast<double>(i) < hi[c]; ++i) visit(i, std::min(hi[c], static_cast<double>(i + 1)) - std::max(lo[c], static_cast<double>(i)));
        };
        cells(0, [&](int i, double wx) {
            cells(1, [&](int j, double wy) {
                cells(2, [&](int k, double wz) { sum += wx * wy * wz * (floor_mod4(i + j + k) < 2 ? 1.0 : -1.0); });
            });
        });
        const double wave = sum / vol;
        const glm::dvec3 want = mean + std::abs(wave) * ((wave >= 0.0 ? a : b) - mean);
        for (int c = 0; c < 3; ++c) worst = std::max(worst, std::abs(static_cast<double>(got[c]) - want[c]) / std::max(1.0e-6, std::abs(b[c] - a[c])));
    }
    EXPECT_LT(worst, 2.0e-3) << "the largest error, in units of the tones' difference";
}

// CB4 -- the kind is valid; the one past it is refused by name, and an in-range pattern of the old kinds is unchanged.
TEST(CarbonPattern, CB4CarbonIsAKindAndOnePastItIsRefusedByName) {
    SurfacePattern p = carbon();
    EXPECT_TRUE(spade::render::validate_surface_pattern(p).has_value());
    p.kind = static_cast<PatternKind>(6);
    const auto bad = spade::render::validate_surface_pattern(p);
    ASSERT_FALSE(bad.has_value());
    EXPECT_NE(bad.error().context.find("kind 6"), std::string::npos) << bad.error().context;
    EXPECT_NE(bad.error().context.find("carbon"), std::string::npos) << "the refusal lists the kinds, carbon among them: " << bad.error().context;
}

// CB5 -- deterministic, and every colour it returns lies on the segment between the two tones (no overshoot from the filter), over 2000 seeded boxes of any size.
TEST(CarbonPattern, CB5DeterministicAndNeverOutsideTheTwoTones) {
    const SurfacePattern p = carbon(0.002f);
    std::mt19937 rng(5u);
    std::uniform_real_distribution<float> pos(-50.0f, 50.0f), fpc(0.0f, 0.1f);
    for (int n = 0; n < 2000; ++n) {
        const glm::vec3 centre(pos(rng), pos(rng), pos(rng)), fp(fpc(rng), fpc(rng), fpc(rng));
        const glm::vec3 c1 = spade::render::pattern_albedo(p, centre, fp), c2 = spade::render::pattern_albedo(p, centre, fp);
        EXPECT_EQ(c1, c2);
        for (int c = 0; c < 3; ++c) {
            EXPECT_GE(c1[c], std::min(p.colour_a[c], p.colour_b[c]) - 1.0e-6f);
            EXPECT_LE(c1[c], std::max(p.colour_a[c], p.colour_b[c]) + 1.0e-6f);
        }
    }
}
