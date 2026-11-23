// The scaling illustration's field sampler (tools/flow_movie/blowup_field.hpp, O186): a box of the film cache's cells filled from an analytic velocity field, no solve. The test provider is a
// solid-body rotation about +y at Omega = 2 rad/s: u = Omega (z, 0, -x) (a time-independent field here, tau ignored). Its vorticity magnitude is 2 Omega = 4 and its Q is Omega^2 = 4, so q-hat = 2 in every
// interior cell, and the velocity at a cell centre is exact to half precision. The sampler refuses a malformed box by name and gives the same volume on every call.
//
//   FlowMovieBlowup.*   the cell centres' velocity, the vorticity channel, q-hat from central differences, the header ranges, refusals, determinism
#include <gtest/gtest.h>

#include <chrono>
#include <array>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <set>
#include <thread>

#include "../tools/flow_movie/blowup_field.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"

namespace {

struct Rotation {
    double omega = 2.0;
    glm::dvec3 velocity(const glm::dvec3& p, double) const { return glm::dvec3(omega * p.z, 0.0, -omega * p.x); }
    double vorticity_magnitude(const glm::dvec3&, double) const { return 2.0 * omega; }
};

[[nodiscard]] flow_movie::BlowupBox box() {
    flow_movie::BlowupBox b;
    b.origin = glm::vec3(-0.4f, -0.4f, -0.4f);
    b.cell = 0.1f;
    b.nx = b.ny = b.nz = 8;
    return b;
}

[[nodiscard]] float channel(const spade::FlowVolume& v, uint32_t i, uint32_t j, uint32_t k, spade::FlowChannel c) {
    return spade::fp16::to_f32(spade::flow_half(v, spade::flow_cell_index(v.header, i, j, k), c));
}

}  // namespace

TEST(FlowMovieBlowup, ACellCentresVelocityVorticityAndQHatAreTheFieldsOwn) {
    const auto volume = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    ASSERT_TRUE(spade::validate_flow_volume(*volume).has_value());
    EXPECT_EQ(volume->header.nx, 8u);
    EXPECT_FLOAT_EQ(volume->header.cell, 0.1f);
    // cell (6, 3, 2): centre (0.25, -0.05, -0.15): u = 2 (z, 0, -x) = (-0.3, 0, -0.5)
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowU), -0.3f, 1e-3f);
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowV), 0.0f, 1e-6f);
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowW), -0.5f, 1e-3f);
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowVorticity), 4.0f, 1e-2f);
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowQHat), 2.0f, 1e-2f) << "Q = Omega^2 = 4, q-hat = sqrt(Q) = 2, from the velocity's gradient";
    EXPECT_FLOAT_EQ(channel(*volume, 6, 3, 2, spade::kFlowPressure), 0.0f);
    EXPECT_FLOAT_EQ(channel(*volume, 6, 3, 2, spade::kFlowDye), 0.0f);
    EXPECT_NEAR(volume->header.channel_max[spade::kFlowQHat], 2.0f, 1e-2f) << "the header carries the range the transfer functions read";
    EXPECT_NEAR(volume->header.channel_max[spade::kFlowVorticity], 4.0f, 1e-2f);
    EXPECT_NE(volume->generation, 0u) << "a written volume names itself, so a cache never draws stale halves";
}

TEST(FlowMovieBlowup, AMalformedBoxIsRefusedByNameAndTheSameCallGivesTheSameVolume) {
    flow_movie::BlowupBox bad = box();
    bad.cell = 0.0f;
    const auto refused = flow_movie::sample_blowup_volume(Rotation{}, bad, 0.5);
    ASSERT_FALSE(refused.has_value());
    EXPECT_NE(refused.error().context.find("cell"), std::string::npos) << refused.error().context;
    bad = box();
    bad.ny = 0u;
    EXPECT_FALSE(flow_movie::sample_blowup_volume(Rotation{}, bad, 0.5).has_value());
    const auto a = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5);
    const auto b = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5);
    ASSERT_TRUE(a.has_value() && b.has_value());
    EXPECT_EQ(a->v, b->v);
    EXPECT_EQ(a->s, b->s);
}

// The cache stores half precision, whose largest value is 65504; a field past it (the construction's peak vorticity as tau shrinks) is refused by name, never written as infinity (which the cache reads as
// no data) and never clipped silently: the caller scales its field (the film draws a normalised one) or stops earlier.
TEST(FlowMovieBlowup, AValueBeyondHalfPrecisionIsRefusedByNameNotWrittenAsInfinity) {
    struct Huge {
        glm::dvec3 velocity(const glm::dvec3&, double) const { return glm::dvec3(7.0e4, 0.0, 0.0); }
        double vorticity_magnitude(const glm::dvec3&, double) const { return 1.0; }
    };
    const auto refused = flow_movie::sample_blowup_volume(Huge{}, box(), 0.5);
    ASSERT_FALSE(refused.has_value());
    EXPECT_NE(refused.error().context.find("half"), std::string::npos) << refused.error().context;
}

namespace {

// A field that notes the threads it is called on, and (optionally) is not finite above a height.
struct Noting {
    mutable std::mutex lock;
    mutable std::set<std::thread::id> threads;
    double nan_above_z = 1.0e9;
    bool wait_for_a_peer = false;  // a call waits (up to two seconds) until a second thread has called, so that a fast first thread cannot take every layer before the others start
    glm::dvec3 velocity(const glm::dvec3& p, double) const {
        const auto began = std::chrono::steady_clock::now();
        for (;;) {
            {
                std::lock_guard<std::mutex> guard(lock);
                threads.insert(std::this_thread::get_id());
                if (!wait_for_a_peer || threads.size() >= 2u) break;
            }
            if (std::chrono::steady_clock::now() - began > std::chrono::seconds(2)) break;
            std::this_thread::yield();
        }
        if (p.z > nan_above_z) return glm::dvec3(std::nan(""), 0.0, 0.0);
        return glm::dvec3(2.0 * p.z, 0.0, -2.0 * p.x);
    }
    double vorticity_magnitude(const glm::dvec3&, double) const { return 4.0; }
};

[[nodiscard]] flow_movie::BlowupBox uneven_box() {
    flow_movie::BlowupBox b = box();
    b.nz = 9;  // not a multiple of any thread count tried
    return b;
}

}  // namespace

TEST(FlowMovieBlowup, TheWorkIsSharedAcrossThreadsWhenAskedTo) {
    if (std::thread::hardware_concurrency() < 2u) GTEST_SKIP() << "one hardware thread";
    Noting one, four;
    four.wait_for_a_peer = true;
    ASSERT_TRUE(flow_movie::sample_blowup_volume(one, uneven_box(), 0.5, 1u).has_value());
    ASSERT_TRUE(flow_movie::sample_blowup_volume(four, uneven_box(), 0.5, 4u).has_value());
    EXPECT_EQ(one.threads.size(), 1u) << "threads = 1 stays on the calling thread";
    EXPECT_GE(four.threads.size(), 2u) << "threads = 4 uses more than one";
}

TEST(FlowMovieBlowup, EveryThreadCountGivesTheSameBitsAndTheSameRanges) {
    const auto base = flow_movie::sample_blowup_volume(Rotation{}, uneven_box(), 0.5, 1u);
    ASSERT_TRUE(base.has_value()) << base.error().context;
    for (const unsigned n : {2u, 3u, 8u, 64u, 0u}) {
        const auto got = flow_movie::sample_blowup_volume(Rotation{}, uneven_box(), 0.5, n);
        ASSERT_TRUE(got.has_value()) << n;
        EXPECT_EQ(got->v, base->v) << "threads " << n;
        EXPECT_EQ(got->s, base->s) << "threads " << n;
        for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
            EXPECT_EQ(got->header.channel_min[c], base->header.channel_min[c]) << n << " " << c;
            EXPECT_EQ(got->header.channel_max[c], base->header.channel_max[c]) << n << " " << c;
        }
    }
}

TEST(FlowMovieBlowup, TheRefusalNamesTheSameFirstBadCellWhateverTheThreadCount) {
    Noting field;
    field.nan_above_z = 0.0;  // every cell in the upper slabs is bad: the first in (k, j, i) order is the one named
    const auto serial = flow_movie::sample_blowup_volume(field, uneven_box(), 0.5, 1u);
    ASSERT_FALSE(serial.has_value());
    for (const unsigned n : {2u, 4u, 9u, 0u}) {
        const auto threaded = flow_movie::sample_blowup_volume(field, uneven_box(), 0.5, n);
        ASSERT_FALSE(threaded.has_value()) << n;
        EXPECT_EQ(threaded.error().context, serial.error().context) << "threads " << n;
    }
}

// ---- the level channels (the ripple fix): a surface read at the zero of q_hat / L - 1, where half precision is finest
TEST(FlowMovieBlowup, ALevelChannelStoresQHatRelativeToItsLevelWithFinerResolutionThanQHatItself) {
    // Rotation: q_hat = Omega = 2 everywhere. Half precision cannot tell 2.0 from 2.0003 (its step at 2 is 2^-9), but q_hat / 2.0003 - 1 = -1.49977e-4 it stores to 1e-8.
    const std::array<double, 3> levels{2.0003, 1.5, 0.0};
    const auto volume = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5, 0u, levels);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowDye), 2.0 / 2.0003 - 1.0, 1e-7) << "level 0 goes in the dye channel";
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowPressure), 2.0 / 1.5 - 1.0, 1e-3) << "level 1 in the pressure channel";
    EXPECT_FLOAT_EQ(channel(*volume, 6, 3, 2, spade::kFlowLambda2Hat), 0.0f) << "a level of 0 leaves its channel 0";
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowQHat), 2.0f, 2e-3f) << "q_hat itself is as it was";
    EXPECT_FLOAT_EQ(channel(*volume, 6, 3, 2, spade::kFlowQHat), channel(*volume, 2, 5, 4, spade::kFlowQHat));
    // the zero crossing is where q_hat crosses the level: a level just above 2 gives a negative channel, just below a positive one
    const auto above = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5, 0u, std::array<double, 3>{2.001, 0.0, 0.0});
    const auto below = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5, 0u, std::array<double, 3>{1.999, 0.0, 0.0});
    ASSERT_TRUE(above.has_value() && below.has_value());
    EXPECT_LT(channel(*above, 6, 3, 2, spade::kFlowDye), 0.0f);
    EXPECT_GT(channel(*below, 6, 3, 2, spade::kFlowDye), 0.0f);
}

TEST(FlowMovieBlowup, ALevelChannelIsClampedNotRefusedFarInsideTheSurface) {
    const auto volume = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5, 0u, std::array<double, 3>{1.0e-6, 0.0, 0.0});
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    EXPECT_NEAR(channel(*volume, 6, 3, 2, spade::kFlowDye), 60000.0f, 64.0f) << "q_hat / L - 1 = 2e6, clamped to the level clamp";
    // no levels: the channels stay 0, and the volume is the one it always was
    const auto plain = flow_movie::sample_blowup_volume(Rotation{}, box(), 0.5);
    ASSERT_TRUE(plain.has_value());
    EXPECT_FLOAT_EQ(channel(*plain, 6, 3, 2, spade::kFlowDye), 0.0f);
    EXPECT_EQ(plain->v.size(), volume->v.size());
}
