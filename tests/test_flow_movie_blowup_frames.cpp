// The blow-up illustration's frames (tools/flow_movie/blowup_frames.hpp, O186): a fixed world box that holds the core at every frame, the readouts the film prints (the library's own numbers),
// and a sampled frame whose speeds are the physical ones at the clock's tau.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <glm/glm.hpp>

#include "../tools/flow_movie/blowup_frames.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"

namespace {

[[nodiscard]] flow_movie::BlowupFilm film(uint32_t frames = 31, uint32_t cells = 48) {
    flow_movie::BlowupFilm f;
    f.clock.tau_first = 0.1;
    f.clock.tau_last = 1.0e-4;
    f.clock.frames = frames;
    f.cells = cells;
    return f;
}

// The peak speed of a sampled frame in physical units: the volume holds speeds times the film's value_scale.
[[nodiscard]] double speed_peak(const spade::FlowVolume& v, double value_scale) {
    double peak = 0.0;
    const spade::FlowVolumeHeader& h = v.header;
    for (uint32_t k = 0; k < h.nz; ++k) {
        for (uint32_t j = 0; j < h.ny; ++j) {
            for (uint32_t i = 0; i < h.nx; ++i) {
                const size_t c = spade::flow_cell_index(h, i, j, k);
                const double u = spade::fp16::to_f32(spade::flow_half(v, c, spade::kFlowU));
                const double w = spade::fp16::to_f32(spade::flow_half(v, c, spade::kFlowV));
                const double z = spade::fp16::to_f32(spade::flow_half(v, c, spade::kFlowW));
                peak = std::max(peak, std::sqrt(u * u + w * w + z * z));
            }
        }
    }
    return peak / value_scale;
}

}  // namespace

TEST(FlowMovieBlowupFrames, TheFixedBoxHoldsTheCoreAtEveryFrameWithRoomAround) {
    const flow_movie::BlowupFilm f = film();
    const flow_movie::BlowupBox box = flow_movie::world_box(f);
    ASSERT_EQ(box.nx, 48u);
    ASSERT_EQ(box.ny, 48u);
    ASSERT_EQ(box.nz, 48u);
    const spade::blowup_viz::Field field{f.params};
    const double half = 0.5 * 48.0 * box.cell;
    EXPECT_NEAR(box.origin.x, -half, 1e-4 * half) << "centred on the swirl axis";
    EXPECT_NEAR(box.origin.y, -half, 1e-4 * half);
    EXPECT_NEAR(box.origin.z, -half, 1e-4 * half);
    for (const uint32_t k : {0u, 15u, 30u}) {
        const double tau = f.clock.tau_at(k);
        const spade::blowup_viz::Extent e = field.extent(tau);
        const double zoom = f.clock.zoom_at(tau);
        EXPECT_LE(e.core_radius / zoom, half / f.margin * 1.0001) << "frame " << k;
        EXPECT_LE(e.core_half_height / zoom, half / f.margin * 1.0001) << "frame " << k;
    }
    // and the largest of them sits at the margin: the box is no larger than it needs to be
    double largest = 0.0;
    for (uint32_t k = 0; k < f.clock.frames; ++k) {
        const double tau = f.clock.tau_at(k);
        const spade::blowup_viz::Extent e = field.extent(tau);
        largest = std::max({largest, e.core_radius / f.clock.zoom_at(tau), e.core_half_height / f.clock.zoom_at(tau)});
    }
    EXPECT_NEAR(half, f.margin * largest, 1e-3 * half);
}

TEST(FlowMovieBlowupFrames, TheReadoutIsTheLibrarysOwnNumbersAtTheClocksTau) {
    const flow_movie::BlowupFilm f = film();
    const spade::blowup_viz::Field field{f.params};
    for (const uint32_t k : {0u, 12u, 30u}) {
        const flow_movie::BlowupReadout r = flow_movie::readout(f, k);
        const double tau = f.clock.tau_at(k);
        EXPECT_EQ(r.frame, k);
        EXPECT_DOUBLE_EQ(r.tau, tau);
        EXPECT_DOUBLE_EQ(r.s, -std::log(tau));
        EXPECT_DOUBLE_EQ(r.zoom, f.clock.zoom_at(tau));
        EXPECT_DOUBLE_EQ(r.peak_speed, field.peak_speed(tau));
        EXPECT_DOUBLE_EQ(r.peak_vorticity, field.peak_vorticity(tau));
        EXPECT_DOUBLE_EQ(r.core_aspect, field.core_aspect(tau));
        EXPECT_DOUBLE_EQ(r.core_radius_world, field.extent(tau).core_radius / f.clock.zoom_at(tau));
        EXPECT_DOUBLE_EQ(r.core_radius, field.extent(tau).core_radius) << "the core radius in the paper's units, for the readout";
    }
    // the exact scalings the film shows: the peak speed grows as tau^-(1/2 + h) and the elongation as tau^-h
    const double h = f.params.h;
    const flow_movie::BlowupReadout a = flow_movie::readout(f, 0), b = flow_movie::readout(f, 30);
    EXPECT_NEAR(b.peak_speed / a.peak_speed, std::pow(b.tau / a.tau, -(0.5 + h)), 2e-3 * (b.peak_speed / a.peak_speed));
    EXPECT_NEAR(b.core_aspect / a.core_aspect, std::pow(b.tau / a.tau, -h), 2e-3 * (b.core_aspect / a.core_aspect));
}

TEST(FlowMovieBlowupFrames, ASampledFramesSpeedsArePhysicalAndItsGenerationIsFresh) {
    const flow_movie::BlowupFilm f = film();
    const auto first = flow_movie::sample_frame(f, 0);
    ASSERT_TRUE(first.has_value()) << first.error().context;
    ASSERT_TRUE(spade::validate_flow_volume(*first).has_value());
    const auto last = flow_movie::sample_frame(f, 30);
    ASSERT_TRUE(last.has_value()) << last.error().context;
    const flow_movie::BlowupReadout r0 = flow_movie::readout(f, 0), r30 = flow_movie::readout(f, 30);
    // 48 cells across 3 core radii at the first frame; the last frame's core is a sixth of that, so only a floor
    EXPECT_GE(speed_peak(*first, f.value_scale), 0.9 * r0.peak_speed);
    EXPECT_LE(speed_peak(*first, f.value_scale), 1.002 * r0.peak_speed);
    EXPECT_GE(speed_peak(*last, f.value_scale), 0.5 * r30.peak_speed);
    EXPECT_LE(speed_peak(*last, f.value_scale), 1.002 * r30.peak_speed) << "no cell is faster than the field";
    EXPECT_GT(speed_peak(*last, f.value_scale), 5.0 * speed_peak(*first, f.value_scale)) << "the swirl is much faster at the last frame: the colour range is fixed, so the growth shows";
    EXPECT_NE(first->generation, last->generation);
    EXPECT_EQ(first->header.nx, 48u);
    EXPECT_FLOAT_EQ(first->header.cell, last->header.cell) << "the camera and the box do not move";
}

TEST(FlowMovieBlowupFrames, AFrameOutsideTheFilmOrAnUnusableFilmIsRefusedByName) {
    flow_movie::BlowupFilm f = film();
    const auto past = flow_movie::sample_frame(f, 31);
    ASSERT_FALSE(past.has_value());
    EXPECT_NE(past.error().context.find("frame"), std::string::npos) << past.error().context;
    f.cells = 4;
    const auto coarse = flow_movie::sample_frame(f, 0);
    ASSERT_FALSE(coarse.has_value());
    EXPECT_NE(coarse.error().context.find("cells"), std::string::npos) << coarse.error().context;
    f = film();
    f.clock.frames = 1;
    const auto bad = flow_movie::sample_frame(f, 0);
    ASSERT_FALSE(bad.has_value());
    EXPECT_NE(bad.error().context.find("frames"), std::string::npos) << bad.error().context;
    f = film();
    f.params.h = 0.9;
    const auto params = flow_movie::sample_frame(f, 0);
    ASSERT_FALSE(params.has_value());
    EXPECT_NE(params.error().context.find("h must"), std::string::npos) << params.error().context;
}

TEST(FlowMovieBlowupFrames, TheLastFramesVorticityPassesHalfPrecisionAtUnitScaleAndTheDefaultScaleHoldsIt) {
    flow_movie::BlowupFilm f = film();
    f.value_scale = 1.0;
    const auto unit = flow_movie::sample_frame(f, 30);
    ASSERT_FALSE(unit.has_value()) << "the physical vorticity at tau = 1e-4 is past 65504";
    EXPECT_NE(unit.error().context.find("half precision"), std::string::npos) << unit.error().context;
    f.value_scale = 1.0 / 64.0;
    const auto held = flow_movie::sample_frame(f, 30);
    ASSERT_TRUE(held.has_value()) << held.error().context;
    f.value_scale = 0.0;
    const auto bad = flow_movie::sample_frame(f, 30);
    ASSERT_FALSE(bad.has_value());
    EXPECT_NE(bad.error().context.find("value_scale"), std::string::npos) << bad.error().context;
}

TEST(FlowMovieBlowupFrames, TheDefaultBoxMarginClearsTheOuterTubesOfTheFirstFrames) {
    // measured (spade_blowup_film, 256 cells, exponent 0.45, frame 5): the lowest tube (10% of the peak) reached the box's face at margin 1.5 and was clear at 2.0 (the guard in the tool refuses a cut frame)
    const flow_movie::BlowupFilm f;
    EXPECT_GE(f.margin, 2.0);
}

TEST(FlowMovieBlowupFrames, ASampledFramesQHatIsTheLibrarysAnalyticQCriterionAtTheWorldsScale) {
    // q_hat = sign(Q) sqrt|Q|, Q the library's analytic Q-criterion (not a difference of the velocity) at the physical point p * zoom (the paper's (x1, x2, z) is the engine's (x, -z, y)); a velocity
    // gradient taken in world metres is zoom times the physical one, so Q is value_scale^2 zoom^2 times the physical Q and q_hat is value_scale zoom times the physical q_hat.
    const flow_movie::BlowupFilm f = film(7, 16);
    const flow_movie::BlowupProvider provider{f.params};
    for (const uint32_t frame : {0u, 3u, 6u}) {
        const auto volume = flow_movie::sample_frame(f, frame);
        ASSERT_TRUE(volume.has_value()) << volume.error().context;
        const double tau = f.clock.tau_at(frame);
        const double zoom = f.clock.zoom_at(tau);
        const spade::FlowVolumeHeader& h = volume->header;
        double largest = 0.0, worst = 0.0;
        for (uint32_t k = 0; k < h.nz; ++k) {
            for (uint32_t j = 0; j < h.ny; ++j) {
                for (uint32_t i = 0; i < h.nx; ++i) {
                    const glm::dvec3 p = glm::dvec3(h.origin) + static_cast<double>(h.cell) * glm::dvec3(i + 0.5, j + 0.5, k + 0.5);
                    const double q = provider.field().q_criterion(p.x * zoom, -p.z * zoom, p.y * zoom, tau);
                    const double want = f.value_scale * zoom * (q >= 0.0 ? std::sqrt(q) : -std::sqrt(-q));
                    const double have = spade::fp16::to_f32(spade::flow_half(*volume, spade::flow_cell_index(h, i, j, k), spade::kFlowQHat));
                    largest = std::max(largest, std::fabs(want));
                    worst = std::max(worst, std::fabs(have - want));
                }
            }
        }
        EXPECT_LE(worst, 1.0e-3 * largest) << "frame " << frame << ": the largest difference from the analytic q_hat, against its largest magnitude " << largest << " (binary16 rounds to 5e-4)";
    }
}
