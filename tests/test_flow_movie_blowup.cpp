// The scaling illustration's field sampler (tools/flow_movie/blowup_field.hpp, O186): a box of the film cache's cells filled from an analytic velocity field, no solve. The test provider is a
// solid-body rotation about +y at Omega = 2 rad/s: u = Omega (z, 0, -x) (a time-independent field here, tau ignored). Its vorticity magnitude is 2 Omega = 4 and its Q is Omega^2 = 4, so q-hat = 2 in every
// interior cell, and the velocity at a cell centre is exact to half precision. The sampler refuses a malformed box by name and gives the same volume on every call.
//
//   FlowMovieBlowup.*   the cell centres' velocity, the vorticity channel, q-hat from central differences, the header ranges, refusals, determinism
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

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
