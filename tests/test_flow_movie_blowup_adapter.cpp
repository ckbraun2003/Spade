// The blow-up illustration's provider (tools/flow_movie/blowup_adapter.hpp, O186): the paper's field in this engine's axes, through the film-cache sampler. The library has its own tests
// (BlowupViz.*); these are the mapping and what a sampled frame carries.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <glm/glm.hpp>

#include "../tools/flow_movie/blowup_adapter.hpp"
#include "../tools/flow_movie/blowup_field.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"

namespace {

using spade::blowup_viz::Params;

constexpr double kTau = 0.01;

[[nodiscard]] float channel(const spade::FlowVolume& v, uint32_t i, uint32_t j, uint32_t k, spade::FlowChannel c) {
    return spade::fp16::to_f32(spade::flow_half(v, spade::flow_cell_index(v.header, i, j, k), c));
}

// A cubic box around the core at tau: wide enough for the core's radius and half-height, 64 cells a side.
[[nodiscard]] flow_movie::BlowupBox core_box(const spade::blowup_viz::Field& field, double tau) {
    const spade::blowup_viz::Extent e = field.extent(tau);
    const double half = 1.5 * std::max(e.core_radius, e.core_half_height);
    flow_movie::BlowupBox b;
    b.origin = glm::vec3(static_cast<float>(-half));
    b.cell = static_cast<float>(2.0 * half / 64.0);
    b.nx = b.ny = b.nz = 64;
    return b;
}

}  // namespace

TEST(FlowMovieBlowupAdapter, TheSwirlTurnsCounterclockwiseSeenFromPlusYAndItsAxisIsY) {
    const flow_movie::BlowupProvider provider{Params{}};
    const glm::dvec3 p(0.1, 0.0, 0.0);
    const glm::dvec3 v = provider.velocity(p, kTau);
    // the angular momentum about +y, L_y = z vx - x vz, is positive for a counterclockwise turn seen from +y (the right-hand rule)
    EXPECT_GT(p.z * v.x - p.x * v.z, 0.0) << "(" << v.x << ", " << v.y << ", " << v.z << ")";
    // in the mid-plane (paper z = 0) the axial part is zero: the stand-in is odd in eta
    EXPECT_NEAR(v.y, 0.0, 1e-9 * std::fabs(v.z) + 1e-12);
}

TEST(FlowMovieBlowupAdapter, TheMapIsTheLibrarysFieldWithXTwoAsMinusZAndZAsY) {
    const Params params;
    const flow_movie::BlowupProvider provider{params};
    const spade::blowup_viz::Field field{params};
    const glm::dvec3 p(0.07, 0.03, -0.05);  // paper (x1, x2, z) = (0.07, 0.05, 0.03)
    const spade::blowup_viz::Vec3 paper = field.velocity(0.07, 0.05, 0.03, kTau);
    const glm::dvec3 got = provider.velocity(p, kTau);
    EXPECT_DOUBLE_EQ(got.x, paper.x);
    EXPECT_DOUBLE_EQ(got.y, paper.z);
    EXPECT_DOUBLE_EQ(got.z, -paper.y);
    EXPECT_GT(std::fabs(paper.x) + std::fabs(paper.y) + std::fabs(paper.z), 0.0) << "a point where the field is not zero";
    EXPECT_DOUBLE_EQ(provider.vorticity_magnitude(p, kTau), field.vorticity_magnitude(0.07, 0.05, 0.03, kTau));
}

TEST(FlowMovieBlowupAdapter, ASampledFramesVorticityIsTheAnalyticCurlAndItsPeakSpeedIsTheFieldsOwn) {
    const Params params;
    const flow_movie::BlowupProvider provider{params};
    const flow_movie::BlowupBox box = core_box(provider.field(), kTau);
    const auto volume = flow_movie::sample_blowup_volume(provider, box, kTau);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    double peak = 0.0;
    int checked = 0;
    for (uint32_t k = 0; k < box.nz; k += 7) {
        for (uint32_t j = 0; j < box.ny; j += 7) {
            for (uint32_t i = 0; i < box.nx; i += 7) {
                const glm::dvec3 p = glm::dvec3(box.origin) + static_cast<double>(box.cell) * glm::dvec3(i + 0.5, j + 0.5, k + 0.5);
                const double want = provider.vorticity_magnitude(p, kTau);
                const double got = channel(*volume, i, j, k, spade::kFlowVorticity);
                EXPECT_NEAR(got, want, 1.1e-3 * std::fabs(want) + 1e-6) << i << "," << j << "," << k;
                ++checked;
            }
        }
    }
    EXPECT_GT(checked, 100);
    for (uint32_t k = 0; k < box.nz; ++k) {
        for (uint32_t j = 0; j < box.ny; ++j) {
            for (uint32_t i = 0; i < box.nx; ++i) {
                const double u = channel(*volume, i, j, k, spade::kFlowU), v = channel(*volume, i, j, k, spade::kFlowV), w = channel(*volume, i, j, k, spade::kFlowW);
                peak = std::max(peak, std::sqrt(u * u + v * v + w * w));
            }
        }
    }
    const double field_peak = provider.field().peak_speed(kTau);
    EXPECT_LE(peak, field_peak * 1.002) << "no cell is faster than the field's own peak";
    EXPECT_GE(peak, field_peak * 0.9) << "the box holds the peak (64 cells across 3 core radii)";
}

TEST(FlowMovieBlowupAdapter, ATauWhereTheSwirlPassesHalfPrecisionIsRefusedByName) {
    const flow_movie::BlowupProvider provider{Params{}};
    flow_movie::BlowupBox b;
    b.origin = glm::vec3(-1.0e-7f);
    b.cell = 5.0e-8f;
    b.nx = b.ny = b.nz = 8;
    const auto volume = flow_movie::sample_blowup_volume(provider, b, 1.0e-14);
    ASSERT_FALSE(volume.has_value());
    EXPECT_NE(volume.error().context.find("half precision"), std::string::npos) << volume.error().context;
}
