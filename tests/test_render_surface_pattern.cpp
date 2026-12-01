// ---------------------------------------------------------------------------
// test_render_surface_pattern.cpp -- O168: the procedural surface pattern module (render/surface_pattern.hpp), on the CPU. The golden numbers are from an independent reference of
// the same maths (a Python script written from the design, not from the C++): the integer parts equal bit for bit, the colours to 5e-6. The GL equality and band tests come with the
// shader port.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "render/surface_pattern.hpp"

namespace {

using spade::render::PatternKind;
using spade::render::pattern_albedo;
using spade::render::pattern_cell_hash;
using spade::render::pattern_filter_weight;
using spade::render::pattern_hash32;
using spade::render::pattern_lerp16;
using spade::render::pattern_noise16;
using spade::render::pattern_octave_seed;
using spade::render::pattern_smooth;
using spade::render::SurfacePattern;
using spade::render::validate_surface_pattern;

const glm::vec3 kA(0.05f, 0.05f, 0.06f), kB(0.35f, 0.34f, 0.33f);

SurfacePattern make(PatternKind kind, float scale, uint8_t axis = 0, float contrast = 0.8f, uint32_t seed = 4242u) {
    SurfacePattern p;
    p.kind = kind;
    p.colour_a = kA;
    p.colour_b = kB;
    p.scale_m = scale;
    p.axis = axis;
    p.contrast = contrast;
    p.seed = seed;
    return p;
}

void expect_colour(const glm::vec3& got, const glm::vec3& want, const char* what, float tol = 5.0e-6f) {
    EXPECT_NEAR(got.x, want.x, tol) << what;
    EXPECT_NEAR(got.y, want.y, tol) << what;
    EXPECT_NEAR(got.z, want.z, tol) << what;
}

TEST(RenderSurfacePattern, APlaneOnALatticePlaneIsNotFlippedByRoundingNoiseInItsCoordinate) {
    // The ground at y = 0 under a 3D checker: the raster's recovered y is 0 plus noise of either sign; the parity must not depend on it (found by the CPU raster's oblique test: 9 pixels flipped).
    SurfacePattern c;
    c.kind = PatternKind::checker;
    c.colour_a = glm::vec3(0.9f, 0.1f, 0.1f);
    c.colour_b = glm::vec3(0.1f, 0.2f, 0.9f);
    c.scale_m = 8.0f;
    SurfacePattern s = c;
    s.kind = PatternKind::stripes;
    s.axis = 1;  // alternating along y: the plane y = 0 is ON the stripe edge
    for (const float noise : {1.0e-7f, -1.0e-7f, 5.0e-6f, -5.0e-6f}) {
        for (const SurfacePattern& p : {c, s}) {
            const glm::vec3 a = pattern_albedo(p, glm::vec3(3.0f, 0.0f, 11.0f), 0.0f);
            const glm::vec3 b = pattern_albedo(p, glm::vec3(3.0f, noise, 11.0f), 0.0f);
            EXPECT_EQ(a, b) << "noise " << noise << (p.kind == PatternKind::checker ? " checker" : " stripes");
        }
    }
}

TEST(RenderSurfacePattern, TheHashAndTheCellHashAndTheOctaveSeedsAreBitForBitTheKnownOnes) {
    EXPECT_EQ(pattern_hash32(0u), 129708002u);
    EXPECT_EQ(pattern_hash32(1u), 2831084092u);
    EXPECT_EQ(pattern_hash32(2u), 2055130248u);
    EXPECT_EQ(pattern_hash32(0xFFFFFFFFu), 3861530882u);
    EXPECT_EQ(pattern_hash32(123456789u), 4272394698u);
    EXPECT_EQ(pattern_cell_hash(0, 0, 0, 0u), 2368882721u);
    EXPECT_EQ(pattern_cell_hash(-1, 2, -3, 12345u), 494140615u) << "a negative cell wraps as an unsigned, the same on both sides";
    EXPECT_EQ(pattern_cell_hash(7, 7, 7, 1u), 2525969152u);
    EXPECT_EQ(pattern_cell_hash(1, 0, 0, 1u), 2157230610u);
    EXPECT_NE(pattern_cell_hash(1, 0, 0, 1u), pattern_cell_hash(0, 1, 0, 1u)) << "the axes are not interchangeable";
    EXPECT_EQ(pattern_octave_seed(7u, 0u), 1360305691u);
    EXPECT_EQ(pattern_octave_seed(7u, 1u), 1976942106u);
    EXPECT_EQ(pattern_octave_seed(7u, 2u), 38559445u);
    EXPECT_EQ(pattern_octave_seed(7u, 3u), 4128767964u);
}

TEST(RenderSurfacePattern, TheIntegerSmoothstepAndLerpAreExactAtTheirKnownPoints) {
    EXPECT_EQ(pattern_smooth(0u), 0u);
    EXPECT_EQ(pattern_smooth(1024u), 640u) << "smoothstep(0.25) = 0.15625 of 4096";
    EXPECT_EQ(pattern_smooth(2048u), 2048u);
    EXPECT_EQ(pattern_smooth(3072u), 3456u);
    EXPECT_EQ(pattern_smooth(4095u), 4095u);
    EXPECT_EQ(pattern_smooth(4096u), 4096u);
    uint32_t last = 0;
    for (uint32_t t = 0; t <= 4096u; ++t) {
        const uint32_t s = pattern_smooth(t);
        EXPECT_GE(s, last) << "monotone at " << t;
        last = s;
    }
    EXPECT_EQ(pattern_lerp16(0u, 65535u, 2048u), 32767u);
    EXPECT_EQ(pattern_lerp16(1000u, 2000u, 1024u), 1250u);
    EXPECT_EQ(pattern_lerp16(1234u, 5678u, 0u), 1234u);
    EXPECT_EQ(pattern_lerp16(1234u, 5678u, 4096u), 5678u);
}

TEST(RenderSurfacePattern, TheLatticeNoiseMatchesTheReferenceAndIsTheCornerValueOnTheLattice) {
    EXPECT_EQ(pattern_noise16(7u, 0.5f, 0.25f, 0.75f), 29599u);
    EXPECT_EQ(pattern_noise16(99u, -3.3f, 10.1f, 2.9f), 7912u);
    EXPECT_EQ(pattern_noise16(5u, 1.0f, 2.0f, 3.0f), 63480u);
    EXPECT_EQ(pattern_noise16(5u, 0.0f, 0.0f, 0.0f), 42377u);
    EXPECT_EQ(pattern_noise16(5u, 1.0f, 2.0f, 3.0f), pattern_cell_hash(1, 2, 3, 5u) >> 16) << "on a lattice point the noise is that cell's value";
    for (int i = 0; i < 200; ++i) {
        const float u = -7.3f + 0.137f * static_cast<float>(i);
        EXPECT_LT(pattern_noise16(11u, u, 0.5f * u, -u), 65536u);
    }
    // smooth, not blocky: a tiny step moves the value a tiny amount
    const uint32_t n0 = pattern_noise16(3u, 2.30f, 1.10f, 0.70f), n1 = pattern_noise16(3u, 2.3005f, 1.10f, 0.70f);
    EXPECT_LT(std::abs(static_cast<int>(n1) - static_cast<int>(n0)), 200);
}

TEST(RenderSurfacePattern, TheCheckerAndTheStripesMatchTheReferenceAndRepeatWithTheirPeriod) {
    const SurfacePattern checker = make(PatternKind::checker, 1.0f);
    expect_colour(pattern_albedo(checker, glm::vec3(0.3f, 0.0f, 0.7f), 0.0f), kA, "checker (0.3, 0, 0.7)");
    expect_colour(pattern_albedo(checker, glm::vec3(1.3f, 0.0f, 0.7f), 0.0f), kB, "checker (1.3, 0, 0.7)");
    expect_colour(pattern_albedo(checker, glm::vec3(-0.4f, 0.2f, 2.6f), 0.0f), kB, "checker (-0.4, 0.2, 2.6)");
    expect_colour(pattern_albedo(checker, glm::vec3(12.34f, 0.0f, -5.67f), 0.0f), kA, "checker (12.34, 0, -5.67)");
    for (int axis = 0; axis < 3; ++axis) {
        glm::vec3 step(0.0f);
        step[axis] = 2.0f;
        const glm::vec3 p(0.3f, 0.4f, 0.7f);
        expect_colour(pattern_albedo(checker, p + step, 0.0f), pattern_albedo(checker, p, 0.0f), "two squares along an axis is a period", 0.0f);
        step[axis] = 1.0f;
        EXPECT_NE(pattern_albedo(checker, p + step, 0.0f), pattern_albedo(checker, p, 0.0f)) << "one square flips the colour, axis " << axis;
    }
    const SurfacePattern stripes = make(PatternKind::stripes, 0.5f, /*axis=*/2);
    expect_colour(pattern_albedo(stripes, glm::vec3(0.3f, 0.0f, 0.7f), 0.0f), kB, "stripes (0.3, 0, 0.7)");
    expect_colour(pattern_albedo(stripes, glm::vec3(12.34f, 0.0f, -5.67f), 0.0f), kA, "stripes (12.34, 0, -5.67)");
    EXPECT_EQ(pattern_albedo(stripes, glm::vec3(0.3f, 0.0f, 0.7f), 0.0f), pattern_albedo(stripes, glm::vec3(-9.1f, 4.4f, 0.7f), 0.0f)) << "the colour alternates along z only";
    EXPECT_NE(pattern_albedo(stripes, glm::vec3(0.3f, 0.0f, 0.2f), 0.0f), pattern_albedo(stripes, glm::vec3(0.3f, 0.0f, 0.7f), 0.0f));
    EXPECT_EQ(pattern_albedo(stripes, glm::vec3(0.3f, 0.0f, 0.2f), 0.0f), pattern_albedo(stripes, glm::vec3(0.3f, 0.0f, 1.2f), 0.0f)) << "two stripe widths is the period";
}

TEST(RenderSurfacePattern, TheAsphaltAndGrassMatchTheReferenceAndAreAFunctionOfTheSeedAndContrastAlone) {
    const SurfacePattern asphalt = make(PatternKind::asphalt, 0.2f);
    expect_colour(pattern_albedo(asphalt, glm::vec3(0.3f, 0.0f, 0.7f), 0.0f), glm::vec3(0.178008f, 0.173741f, 0.175207f), "asphalt 0");
    expect_colour(pattern_albedo(asphalt, glm::vec3(1.3f, 0.0f, 0.7f), 0.0f), glm::vec3(0.141925f, 0.138861f, 0.142732f), "asphalt 1");
    expect_colour(pattern_albedo(asphalt, glm::vec3(-0.4f, 0.2f, 2.6f), 0.0f), glm::vec3(0.235554f, 0.229368f, 0.226998f), "asphalt 2");
    expect_colour(pattern_albedo(asphalt, glm::vec3(12.34f, 0.0f, -5.67f), 0.0f), glm::vec3(0.162067f, 0.158331f, 0.160860f), "asphalt 3");
    const SurfacePattern grass = make(PatternKind::grass, 0.3f);
    expect_colour(pattern_albedo(grass, glm::vec3(0.3f, 0.0f, 0.7f), 0.0f), glm::vec3(0.171211f, 0.167170f, 0.169090f), "grass 0");
    expect_colour(pattern_albedo(grass, glm::vec3(1.3f, 0.0f, 0.7f), 0.0f), glm::vec3(0.140515f, 0.137498f, 0.141463f), "grass 1");
    expect_colour(pattern_albedo(grass, glm::vec3(-0.4f, 0.2f, 2.6f), 0.0f), glm::vec3(0.155269f, 0.151760f, 0.154742f), "grass 2");
    expect_colour(pattern_albedo(grass, glm::vec3(12.34f, 0.0f, -5.67f), 0.0f), glm::vec3(0.201781f, 0.196721f, 0.196603f), "grass 3");
    const glm::vec3 p(0.3f, 0.0f, 0.7f);
    EXPECT_EQ(pattern_albedo(asphalt, p, 0.0f), pattern_albedo(make(PatternKind::asphalt, 0.2f), p, 0.0f)) << "the same seed is the same surface";
    EXPECT_NE(pattern_albedo(asphalt, p, 0.0f), pattern_albedo(make(PatternKind::asphalt, 0.2f, 0, 0.8f, 4243u), p, 0.0f)) << "another seed is another surface";
    EXPECT_EQ(pattern_albedo(make(PatternKind::asphalt, 0.2f, 0, 0.0f), p, 0.0f), kA) << "contrast 0 is colour_a everywhere";
    // every point lies between the two colours, and contrast 1 reaches well past the middle somewhere
    float highest = 0.0f;
    for (int i = 0; i < 40; ++i) {
        for (int j = 0; j < 40; ++j) {
            const glm::vec3 c = pattern_albedo(make(PatternKind::asphalt, 0.2f, 0, 1.0f), glm::vec3(0.037f * static_cast<float>(i), 0.0f, 0.041f * static_cast<float>(j)), 0.0f);
            EXPECT_GE(c.x, kA.x - 1.0e-6f);
            EXPECT_LE(c.x, kB.x + 1.0e-6f);
            highest = std::max(highest, (c.x - kA.x) / (kB.x - kA.x));
        }
    }
    EXPECT_GT(highest, 0.6f);
    // grass is the asphalt's noise stretched along its axis at the finest octave: along x and along z they differ
    EXPECT_NE(pattern_albedo(make(PatternKind::grass, 0.3f, 0), p, 0.0f), pattern_albedo(make(PatternKind::grass, 0.3f, 2), p, 0.0f));
}

TEST(RenderSurfacePattern, TheFootprintFilterFadesAFeatureSmallerThanAPixelToTheMeanAndNoFurther) {
    EXPECT_FLOAT_EQ(pattern_filter_weight(1.0f, 0.0f), 1.0f) << "no footprint, no filtering";
    // Realistic-materials slice A moved the band from [half the footprint, the footprint] to [the footprint, twice the footprint]: a feature is whole at two pixels or more (the sampling limit).
    // Old values: (1, 1) was 1, (1, 2) was 0, (1, 1.5) was 1/3. New values below.
    EXPECT_FLOAT_EQ(pattern_filter_weight(1.0f, 0.5f), 1.0f) << "a feature of two pixels is whole";
    EXPECT_FLOAT_EQ(pattern_filter_weight(1.0f, 1.0f), 0.0f) << "a feature as big as the pixel is the mean (was whole before slice A)";
    EXPECT_FLOAT_EQ(pattern_filter_weight(1.0f, 10.0f), 0.0f);
    EXPECT_FLOAT_EQ(pattern_filter_weight(3.0f, 2.0f), 0.5f) << "linear between: 3 / 2 - 1 (was 2 x 3 / 2 - 1 = 2, clamped to 1)";
    float last = 1.0f;
    for (int i = 0; i <= 300; ++i) {
        const float w = pattern_filter_weight(0.5f, 0.01f * static_cast<float>(i));
        EXPECT_LE(w, last + 1.0e-6f) << "monotone in the footprint, " << i;
        last = w;
    }
    // far away every pattern is its mean colour: colour_a + (colour_b - colour_a) x (0.5 x contrast for the noise, 0.5 for the two-colour kinds)
    const glm::vec3 p(0.3f, 0.0f, 0.7f);
    expect_colour(pattern_albedo(make(PatternKind::checker, 1.0f), p, 100.0f), 0.5f * (kA + kB), "checker far");
    expect_colour(pattern_albedo(make(PatternKind::stripes, 0.5f, 2), p, 100.0f), 0.5f * (kA + kB), "stripes far");
    expect_colour(pattern_albedo(make(PatternKind::asphalt, 0.2f), p, 100.0f), kA + (kB - kA) * 0.4f, "asphalt far: contrast 0.8 x a half");
    expect_colour(pattern_albedo(make(PatternKind::grass, 0.3f), p, 100.0f), kA + (kB - kA) * 0.4f, "grass far");
    // part way
    // a checker is box-filtered exactly (slice A): at (0.3, 0.25, 0.7) under a 1.5 square box each axis' filtered wave is 1/3, 0.25 (a 1.5 window about 0.25 holds 1.25 + 0.25 of the part period) and 1/3; their product 1/27 of the way from the mean to colour_a
    // (the three hand values come from the wave's antiderivative, in double, outside the code). Before slice A this point read (0.15, 0.146667, 0.15), the old linear fade.
    expect_colour(pattern_albedo(make(PatternKind::checker, 1.0f), glm::vec3(0.3f, 0.25f, 0.7f), 1.5f), glm::vec3(0.194444f, 0.189630f, 0.19f), "checker at 1.5 squares, exact box average", 1.0e-5f);
    // an asphalt whose cell is under a pixel is its mean (the first octave is whole at two pixels): at 0.3 over a 0.2 cell it is the mean, where before slice A it was (0.180366, 0.176020, 0.177329)
    expect_colour(pattern_albedo(make(PatternKind::asphalt, 0.2f), p, 0.3f), kA + (kB - kA) * 0.4f, "asphalt at 1.5 cells: the mean");
    // part way: a footprint of 0.15 over a 0.2 cell leaves the first octave a third whole (0.2 / 0.15 - 1); the same weight the old band gave a footprint of 0.3 (2 x 0.2 / 0.3 - 1), so the old literal stands at the new footprint
    expect_colour(pattern_albedo(make(PatternKind::asphalt, 0.2f), p, 0.15f), glm::vec3(0.180366f, 0.176020f, 0.177329f), "asphalt at 0.75 cells: the first octave a third whole");
    // a footprint under the smallest feature (the 1 mm grain) changes nothing
    EXPECT_EQ(pattern_albedo(make(PatternKind::asphalt, 0.2f), p, 0.0005f), pattern_albedo(make(PatternKind::asphalt, 0.2f), p, 0.0f));
    // and the spread of an asphalt over a patch only shrinks as the footprint grows
    const auto spread = [&](float footprint) {
        std::vector<float> v;
        for (int i = 0; i < 30; ++i) {
            for (int j = 0; j < 30; ++j) v.push_back(pattern_albedo(make(PatternKind::asphalt, 0.2f), glm::vec3(0.031f * static_cast<float>(i), 0.0f, 0.037f * static_cast<float>(j)), footprint).x);
        }
        float mean = 0.0f;
        for (const float x : v) mean += x;
        mean /= static_cast<float>(v.size());
        float var = 0.0f;
        for (const float x : v) var += (x - mean) * (x - mean);
        return var / static_cast<float>(v.size());
    };
    float previous = spread(0.0f);
    EXPECT_GT(previous, 1.0e-4f);
    for (const float f : {0.002f, 0.01f, 0.05f, 0.2f, 0.5f, 2.0f}) {
        const float s = spread(f);
        EXPECT_LE(s, previous * 1.0001f) << "footprint " << f;
        previous = s;
    }
    EXPECT_LT(previous, 1.0e-9f) << "a pixel that covers a cell twice over sees only the mean";
}

TEST(RenderSurfacePattern, APatternThatCannotBeDrawnIsRefusedByName) {
    EXPECT_TRUE(validate_surface_pattern(make(PatternKind::asphalt, 0.2f)).has_value());
    EXPECT_TRUE(validate_surface_pattern(make(PatternKind::checker, 1.0f)).has_value());
    const auto why = [](SurfacePattern p) {
        const auto r = validate_surface_pattern(p);
        EXPECT_FALSE(r.has_value());
        return r.has_value() ? std::string() : r.error().context;
    };
    SurfacePattern p = make(PatternKind::checker, 1.0f);
    p.kind = static_cast<PatternKind>(9);
    EXPECT_NE(why(p).find("kind"), std::string::npos) << why(p);
    p = make(PatternKind::checker, 0.0f);
    EXPECT_NE(why(p).find("scale_m"), std::string::npos) << why(p);
    p = make(PatternKind::checker, std::numeric_limits<float>::quiet_NaN());
    EXPECT_NE(why(p).find("scale_m"), std::string::npos) << why(p);
    p = make(PatternKind::asphalt, 0.2f, 0, 1.5f);
    EXPECT_NE(why(p).find("contrast"), std::string::npos) << why(p);
    p = make(PatternKind::stripes, 0.5f, 3);
    EXPECT_NE(why(p).find("axis"), std::string::npos) << why(p);
    p = make(PatternKind::checker, 1.0f);
    p.colour_a.y = 1.2f;
    EXPECT_NE(why(p).find("colour_a"), std::string::npos) << why(p);
    p = make(PatternKind::checker, 1.0f);
    p.colour_b.z = std::numeric_limits<float>::infinity();
    EXPECT_NE(why(p).find("colour_b"), std::string::npos) << why(p);
    EXPECT_EQ(pattern_albedo(SurfacePattern{}, glm::vec3(1.0f), 0.0f), SurfacePattern{}.colour_a) << "none gives colour_a";
}

}  // namespace
