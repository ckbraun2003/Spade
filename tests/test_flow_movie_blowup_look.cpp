// The blow-up illustration's look (tools/flow_movie/blowup_look.hpp, O186): a colour range fixed for the film that its last frame reaches the top of, and a far-field level fixed in the paper's units.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "../tools/flow_movie/blowup_look.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"

namespace {

[[nodiscard]] flow_movie::BlowupFilm small_film() {
    flow_movie::BlowupFilm f;
    f.clock.tau_first = 0.1;
    f.clock.tau_last = 1.0e-4;
    f.clock.frames = 7;
    f.clock.zoom_exponent = 0.4;
    f.cells = 64;
    return f;
}

[[nodiscard]] double stored(const spade::FlowVolume& v, uint32_t i, uint32_t j, uint32_t k, spade::FlowChannel c) {
    return static_cast<double>(spade::fp16::to_f32(spade::flow_half(v, spade::flow_cell_index(v.header, i, j, k), c)));
}

struct Counts {
    double above = 0.0;          // the share of cells at or above the level
    double vorticity_max = 0.0;  // the largest vorticity among them
};

[[nodiscard]] Counts above_level(const spade::FlowVolume& v, double level) {
    const spade::FlowVolumeHeader& h = v.header;
    Counts out;
    for (uint32_t k = 0; k < h.nz; ++k) {
        for (uint32_t j = 0; j < h.ny; ++j) {
            for (uint32_t i = 0; i < h.nx; ++i) {
                if (stored(v, i, j, k, spade::kFlowQHat) < level) continue;
                out.above += 1.0;
                out.vorticity_max = std::max(out.vorticity_max, stored(v, i, j, k, spade::kFlowVorticity));
            }
        }
    }
    out.above /= static_cast<double>(h.nx) * h.ny * h.nz;
    return out;
}

}  // namespace

TEST(FlowMovieBlowupLook, TheColourTopIsAFractionOfTheLastFramesPeakAndItsCoreTubeReachesIt) {
    const flow_movie::BlowupFilm f = small_film();
    const flow_movie::BlowupLook look = flow_movie::film_look(f);
    const flow_movie::BlowupReadout last = flow_movie::readout(f, f.clock.frames - 1u);
    EXPECT_NEAR(look.vorticity_top, flow_movie::kBlowupColourTopFraction * last.peak_vorticity * f.value_scale, 1e-5 * look.vorticity_top);
    ASSERT_GT(look.vorticity_top, 0.0f);
    const auto volume = flow_movie::sample_frame(f, f.clock.frames - 1u);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    const Counts tube = above_level(*volume, 0.5 * volume->header.channel_max[spade::kFlowQHat]);
    EXPECT_GE(tube.vorticity_max, look.vorticity_top) << "the last frame's top tube reaches the map's top colour";
    EXPECT_LT(tube.vorticity_max, 1.05 * last.peak_vorticity * f.value_scale);
    // the same look for the same film, however it is asked (a chunk asks again)
    const flow_movie::BlowupLook again = flow_movie::film_look(f);
    EXPECT_EQ(again.vorticity_top, look.vorticity_top);
    EXPECT_EQ(again.far_level_physical, look.far_level_physical);
}

TEST(FlowMovieBlowupLook, TheLadderIsTwoCoreTubesAndAFarFieldSheetFixedInThePapersUnitsEachOnItsOwnLevelChannel) {
    const flow_movie::BlowupFilm f = small_film();
    const flow_movie::BlowupLook look = flow_movie::film_look(f);
    ASSERT_GT(look.far_level_physical, 0.0);
    // the ladder is the same three surfaces in every frame: the zero of each level channel, the colour map the film's fixed one
    const std::vector<spade::render::IsoSurface> isos = flow_movie::blowup_isos(look);
    ASSERT_EQ(isos.size(), 3u);
    const spade::render::FlowQuantity quantities[3] = {spade::render::FlowQuantity::dye, spade::render::FlowQuantity::pressure, spade::render::FlowQuantity::lambda2_hat};
    const float opacities[3] = {0.95f, 0.6f, 0.3f};
    for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(isos[i].quantity, quantities[i]) << i;
        EXPECT_FLOAT_EQ(isos[i].value, 0.0f) << i;
        EXPECT_FLOAT_EQ(isos[i].opacity, opacities[i]) << i;
        ASSERT_TRUE(isos[i].colour_by.has_value());
        EXPECT_FALSE(isos[i].colour_by->auto_range) << "the colour range is fixed";
        EXPECT_FLOAT_EQ(isos[i].colour_by->range_min, 0.0f);
        EXPECT_FLOAT_EQ(isos[i].colour_by->range_max, look.vorticity_top) << "the same top in every frame";
    }
    double last_share = 0.0, first_share = 0.0;
    for (const uint32_t k : {0u, 3u, 6u}) {
        // the frame's own peak, measured on the 64^3 sample the levels are taken from
        flow_movie::BlowupFilm coarse = f;
        coarse.cells = flow_movie::kBlowupFarSampleCells;
        const auto sampled = flow_movie::sample_frame(coarse, k);
        ASSERT_TRUE(sampled.has_value()) << sampled.error().context;
        const double p = sampled->header.channel_max[spade::kFlowQHat];
        const double far_world = look.far_level_physical * f.value_scale * f.clock.zoom_at(f.clock.tau_at(k));
        const std::array<double, 3> levels = flow_movie::frame_levels(f, look, k);
        EXPECT_NEAR(levels[0], 0.5 * p, 1e-9 * p) << "frame " << k;
        EXPECT_NEAR(levels[1], 0.25 * p, 1e-9 * p);
        EXPECT_NEAR(levels[2], std::min(far_world, 0.1 * p), 1e-9 * p) << "frame " << k;
        EXPECT_GT(levels[0], levels[1]);
        EXPECT_GT(levels[1], levels[2]);
        EXPECT_GT(levels[2], 0.0);
        if (k == 0u) {
            EXPECT_NEAR(levels[2], 0.1 * p, 1e-9 * p) << "the film starts on the level it always had";
        }
        const auto volume = flow_movie::sample_frame(f, k, levels);
        ASSERT_TRUE(volume.has_value()) << volume.error().context;
        // the far sheet's level channel is positive where q_hat is above the level and negative below it (clear of half precision's own step)
        uint64_t inside = 0, total = 0;
        const spade::FlowVolumeHeader& h = volume->header;
        for (uint32_t kk = 0; kk < h.nz; ++kk) {
            for (uint32_t jj = 0; jj < h.ny; ++jj) {
                for (uint32_t ii = 0; ii < h.nx; ++ii) {
                    const double q = stored(*volume, ii, jj, kk, spade::kFlowQHat);
                    const double shifted = stored(*volume, ii, jj, kk, spade::kFlowLambda2Hat);
                    if (q > 1.01 * levels[2]) {
                        EXPECT_GT(shifted, 0.0);
                    }
                    if (q < 0.99 * levels[2]) {
                        EXPECT_LT(shifted, 0.0);
                    }
                    inside += shifted >= 0.0 ? 1u : 0u;
                    ++total;
                }
            }
        }
        const double share = static_cast<double>(inside) / static_cast<double>(total);
        if (k == 0u) first_share = share;
        if (k == 6u) last_share = share;
    }
    // the outer sheet is not lost as the core sharpens: in the last frame a tenth-of-peak level would have no cell worth drawing, this one still encloses a real share of the box
    EXPECT_GT(last_share, 0.02);
    EXPECT_LT(last_share, 0.9) << "and it is a surface inside the box, not the whole box";
    EXPECT_GT(first_share, 0.0);
}

TEST(FlowMovieBlowupLook, TheFarFractionScalesTheOuterSheetsFixedLevelAndNothingElse) {
    flow_movie::BlowupFilm base = small_film();
    flow_movie::BlowupFilm raised = small_film();
    raised.far_fraction = 0.3;
    const flow_movie::BlowupLook a = flow_movie::film_look(base);
    const flow_movie::BlowupLook b = flow_movie::film_look(raised);
    ASSERT_GT(a.far_level_physical, 0.0);
    EXPECT_NEAR(b.far_level_physical / a.far_level_physical, 3.0, 1e-9);
    EXPECT_EQ(a.vorticity_top, b.vorticity_top) << "the colour map is not touched";
    const std::array<double, 3> la = flow_movie::frame_levels(base, a, 6);
    const std::array<double, 3> lb = flow_movie::frame_levels(raised, b, 6);
    EXPECT_NEAR(lb[2] / la[2], 3.0, 1e-9) << "in the last frame the far level is the fixed one, three times higher";
    EXPECT_EQ(lb[0], la[0]);
    EXPECT_EQ(lb[1], la[1]);
    // the first frame is capped at a tenth of its own peak whatever the fraction, so the film opens the same
    EXPECT_EQ(flow_movie::frame_levels(raised, b, 0)[2], flow_movie::frame_levels(base, a, 0)[2]);
}
