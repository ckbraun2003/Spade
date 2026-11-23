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

TEST(FlowMovieBlowupLook, TheColourTopIsTheLastFramesPeakVorticityNothingClampsAndTheSkirtsReachNearIt) {
    const flow_movie::BlowupFilm f = small_film();
    const flow_movie::BlowupLook look = flow_movie::film_look(f);
    const flow_movie::BlowupReadout last = flow_movie::readout(f, f.clock.frames - 1u);
    EXPECT_DOUBLE_EQ(flow_movie::kBlowupColourTopFraction, 1.0) << "the map's top is the final frame's peak (the line on screen says one colour scale for the whole film)";
    EXPECT_NEAR(look.vorticity_top, last.peak_vorticity * f.value_scale, 1e-5 * look.vorticity_top);
    ASSERT_GT(look.vorticity_top, 0.0f);
    const auto volume = flow_movie::sample_frame(f, f.clock.frames - 1u);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    const double q_peak = volume->header.channel_max[spade::kFlowQHat];
    const Counts tube = above_level(*volume, 0.5 * q_peak);
    const Counts skirt = above_level(*volume, 0.1 * q_peak);
    // no tube is clamped to the top colour (nothing past the map's top), the core tube sits in the upper half of the map and the outer skirts near its top: the last frame uses the range
    EXPECT_LE(skirt.vorticity_max, 1.001 * look.vorticity_top) << "no surface is past the map's top";
    EXPECT_GE(skirt.vorticity_max, 0.6 * look.vorticity_top);  // 0.68 at this 64^3 box, 0.92 to 0.94 of the peak at 128^3
    EXPECT_GE(tube.vorticity_max, 0.5 * look.vorticity_top);
    EXPECT_LE(tube.vorticity_max, skirt.vorticity_max);
    // the same look for the same film, however it is asked (a chunk asks again)
    const flow_movie::BlowupLook again = flow_movie::film_look(f);
    EXPECT_EQ(again.vorticity_top, look.vorticity_top);
}

TEST(FlowMovieBlowupLook, TheLadderIsThreeTubesAtFractionsOfTheFramesOwnPeakOnTheFixedColourMap) {
    const flow_movie::BlowupFilm f = small_film();
    const flow_movie::BlowupLook look = flow_movie::film_look(f);
    for (const uint32_t k : {0u, 3u, 6u}) {
        const auto volume = flow_movie::sample_frame(f, k);
        ASSERT_TRUE(volume.has_value()) << volume.error().context;
        const double q_peak = volume->header.channel_max[spade::kFlowQHat];
        const std::vector<spade::render::IsoSurface> isos = flow_movie::blowup_isos(*volume, look);
        ASSERT_EQ(isos.size(), 3u) << "frame " << k;
        const double fractions[3] = {0.5, 0.25, 0.1};
        const float opacities[3] = {0.95f, 0.6f, 0.3f};
        for (int i = 0; i < 3; ++i) {
            EXPECT_EQ(isos[i].quantity, spade::render::FlowQuantity::q_hat) << "frame " << k << " level " << i;
            EXPECT_NEAR(isos[i].value, fractions[i] * q_peak, 1e-5 * q_peak) << "frame " << k << " level " << i;
            EXPECT_FLOAT_EQ(isos[i].opacity, opacities[i]);
            ASSERT_TRUE(isos[i].colour_by.has_value());
            EXPECT_FALSE(isos[i].colour_by->auto_range) << "the colour range is fixed";
            EXPECT_FLOAT_EQ(isos[i].colour_by->range_min, 0.0f);
            EXPECT_FLOAT_EQ(isos[i].colour_by->range_max, look.vorticity_top) << "the same top in every frame";
        }
        // a tube is drawn in every frame: a tenth of the frame's own peak encloses some cells and not the whole box (the self-similar picture; the far field is not asked for)
        const double share = above_level(*volume, isos[2].value).above;
        EXPECT_GT(share, 0.0) << "frame " << k;
        EXPECT_LT(share, 0.3) << "frame " << k;
    }
    // no volume with Q above zero, or a look with no colour range, gives no ladder
    spade::FlowVolume empty;
    EXPECT_TRUE(flow_movie::blowup_isos(empty, look).empty());
    EXPECT_TRUE(flow_movie::blowup_isos(*flow_movie::sample_frame(f, 0), flow_movie::BlowupLook{}).empty());
}

TEST(FlowMovieBlowupLook, TheCameraKeepsTheWholeBoxSphereInThePictureWithAClearMargin) {
    const float fov = 1.0471975511965976f;  // the renderer's default
    for (const float aspect : {1920.0f / 795.0f, 16.0f / 9.0f, 1.0f}) {
        const float half = 0.37f;
        const float d = flow_movie::blowup_camera_distance(half, fov, aspect);
        // the sphere's angular radius, against the half-frame along the narrower axis
        const double tan_sphere = static_cast<double>(half) / std::sqrt(static_cast<double>(d) * d - static_cast<double>(half) * half);
        const double tan_frame = std::min(std::tan(0.5 * fov), std::tan(0.5 * fov) * static_cast<double>(aspect));
        EXPECT_LE(tan_sphere, tan_frame * (1.0 - 2.0 * flow_movie::kBlowupCameraMargin) * 1.0001) << "aspect " << aspect << ": the sphere leaves the margin clear";
        EXPECT_GE(tan_sphere, tan_frame * (1.0 - 2.0 * flow_movie::kBlowupCameraMargin) * 0.9999) << "aspect " << aspect << ": and no more (the picture is as large as the margin allows)";
    }
}

TEST(FlowMovieBlowupLook, ATubeAtTheBoxFaceIsFoundAndTheFilmsBoxHoldsItsFirstFramesWholeLadder) {
    flow_movie::BlowupFilm tight = small_film();
    tight.margin = 1.0;  // a box no larger than the largest core: the outer tubes run past it
    const auto cut = flow_movie::sample_frame(tight, 0);
    ASSERT_TRUE(cut.has_value()) << cut.error().context;
    const double cut_peak = cut->header.channel_max[spade::kFlowQHat];
    EXPECT_TRUE(flow_movie::touches_box_face(*cut, 0.1 * cut_peak)) << "the shape runs past a box that small";
    // the film's own box: no tube of the ladder reaches a face, at the first frame (the largest shape in the box) or any other
    const flow_movie::BlowupFilm f = small_film();
    for (const uint32_t k : {0u, 1u, 3u, 6u}) {
        const auto volume = flow_movie::sample_frame(f, k);
        ASSERT_TRUE(volume.has_value()) << volume.error().context;
        const double q_peak = volume->header.channel_max[spade::kFlowQHat];
        EXPECT_FALSE(flow_movie::touches_box_face(*volume, 0.1 * q_peak)) << "frame " << k << ": the picture would be cut at the box";
    }
}

TEST(FlowMovieBlowupLook, TheTubeExtentIsTheReachOfTheShapeAndTheViewRadiusHoldsTheFirstFramesLowestTube) {
    const flow_movie::BlowupFilm f = small_film();
    const auto volume = flow_movie::sample_frame(f, 0);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    const double q_peak = volume->header.channel_max[spade::kFlowQHat];
    const double half = 0.5 * volume->header.cell * volume->header.nx;
    const double low = flow_movie::tube_half_extent(*volume, flow_movie::kBlowupLowestTubeFraction * q_peak);
    const double high = flow_movie::tube_half_extent(*volume, 0.5 * q_peak);
    EXPECT_GT(high, 0.0);
    EXPECT_GE(low, high) << "a lower level reaches at least as far";
    EXPECT_LT(low, half) << "inside the box";
    EXPECT_EQ(flow_movie::tube_half_extent(*volume, 10.0 * q_peak), 0.0) << "nothing above the peak";
    // a cell on a face is the full half-width less half a cell
    EXPECT_NEAR(flow_movie::tube_half_extent(*volume, -1.0e30), half - 0.5 * volume->header.cell, 1e-6 * half);
    // the view radius is the 64-cell probe's reach with 10% slack, inside the box, and the camera fits it
    flow_movie::BlowupFilm probe = f;
    probe.cells = 64;
    const auto first = flow_movie::sample_frame(probe, 0);
    ASSERT_TRUE(first.has_value()) << first.error().context;
    const double reach = flow_movie::tube_half_extent(*first, flow_movie::kBlowupLowestTubeFraction * first->header.channel_max[spade::kFlowQHat]);
    const double view = flow_movie::view_radius(f);
    EXPECT_NEAR(view, 1.1 * reach, 1e-9 * reach);
    EXPECT_LE(view, half);
    EXPECT_GE(view, reach) << "the shape is inside the sphere the camera fits";
}
