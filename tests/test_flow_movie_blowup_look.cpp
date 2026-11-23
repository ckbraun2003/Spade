// The blow-up illustration's look (tools/flow_movie/blowup_look.hpp, O186): a colour range fixed for the film that its last frame reaches the top of, and a far-field level fixed in the paper's units.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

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

TEST(FlowMovieBlowupLook, TheLadderIsTwoCoreTubesAndAFarFieldSheetFixedInThePapersUnits) {
    const flow_movie::BlowupFilm f = small_film();
    const flow_movie::BlowupLook look = flow_movie::film_look(f);
    ASSERT_GT(look.far_level_physical, 0.0);
    double last_share = 0.0, first_share = 0.0;
    for (const uint32_t k : {0u, 3u, 6u}) {
        const auto volume = flow_movie::sample_frame(f, k);
        ASSERT_TRUE(volume.has_value()) << volume.error().context;
        const double q_peak = volume->header.channel_max[spade::kFlowQHat];
        const double tau = f.clock.tau_at(k);
        const double far_world = look.far_level_physical * f.value_scale * f.clock.zoom_at(tau);
        const std::vector<spade::render::IsoSurface> isos = flow_movie::blowup_isos(*volume, f, look, k);
        ASSERT_EQ(isos.size(), 3u) << "frame " << k;
        EXPECT_NEAR(isos[0].value, 0.5 * q_peak, 1e-5 * q_peak);
        EXPECT_NEAR(isos[1].value, 0.25 * q_peak, 1e-5 * q_peak);
        EXPECT_NEAR(isos[2].value, std::min(far_world, 0.1 * q_peak), 1e-5 * isos[2].value) << "frame " << k;
        EXPECT_GT(isos[0].value, isos[1].value);
        EXPECT_GT(isos[1].value, isos[2].value);
        EXPECT_FLOAT_EQ(isos[0].opacity, 0.95f);
        EXPECT_FLOAT_EQ(isos[1].opacity, 0.6f);
        EXPECT_FLOAT_EQ(isos[2].opacity, 0.3f);
        for (const spade::render::IsoSurface& iso : isos) {
            ASSERT_TRUE(iso.colour_by.has_value());
            EXPECT_FALSE(iso.colour_by->auto_range) << "the colour range is fixed";
            EXPECT_FLOAT_EQ(iso.colour_by->range_min, 0.0f);
            EXPECT_FLOAT_EQ(iso.colour_by->range_max, look.vorticity_top) << "the same top in every frame";
        }
        const double share = above_level(*volume, isos[2].value).above;
        if (k == 0u) first_share = share;
        if (k == 6u) last_share = share;
        if (k == 0u) EXPECT_NEAR(isos[2].value, 0.1 * q_peak, 1e-5 * q_peak) << "the film starts on the level it always had";
    }
    // the outer sheet is not lost as the core sharpens: in the last frame a tenth-of-peak level would have no cell worth drawing, this one still encloses a real share of the box
    EXPECT_GT(last_share, 0.02);
    EXPECT_LT(last_share, 0.9) << "and it is a surface inside the box, not the whole box";
    EXPECT_GT(first_share, 0.0);
}
