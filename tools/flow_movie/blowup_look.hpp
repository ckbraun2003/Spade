// The blow-up illustration's tubes and colours (O186). Two things the first test render showed:
//  * THE COLOUR. The vorticity map is FIXED for the whole film (so a colour means the same in every frame): its top is kBlowupColourTopFraction of the LAST frame's peak vorticity, which is where the
//    last frame's core tube (the 0.5-of-peak Q level) sits, measured 0.64 to 0.67 of its peak at 128^3 on frames 0 to 297 -- so the last frame reaches the top colour, and the early frames, whose
//    vorticity is thousands of times lower on this linear map, are the dark end.
//  * THE FAR FIELD. Tube levels that are only fractions of each frame's own peak Q lose the far field as the core sharpens (the peak grows about 60x while the far field hardly changes). The ladder
//    is two core tubes at 0.5 and 0.25 of the frame's peak, and the third level FIXED IN THE PAPER'S UNITS: 0.1 of the first frame's peak sqrt(Q) (measured on a 64^3 sample of frame 0), turned into
//    each frame's world units by value_scale x zoom, so the outer sheet is the same physical surface in every frame; and never above 0.1 of the frame's own peak, so the ladder keeps its order.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "blowup_frames.hpp"
#include "core/flow_volume.hpp"
#include "render/flow_render.hpp"
#include "render/transfer_function.hpp"

namespace flow_movie {

inline constexpr double kBlowupColourTopFraction = 0.6;

struct BlowupLook {
    float vorticity_top = 0.0f;       // the colour map's top, in the volume's stored (value_scale) units, the same for every frame
    double far_level_physical = 0.0;  // the outer sheet's sqrt(Q), in the paper's units
};

inline constexpr double kBlowupFarFraction = 0.1;      // of the first frame's peak sqrt(Q)
inline constexpr uint32_t kBlowupFarSampleCells = 64;  // the box the first frame's peak is measured on

// The film's look, from the film alone (a chunk asks the same question and gets the same answer). The film must be usable (refusal() == ""): its first frame is sampled once, on a coarse box.
[[nodiscard]] inline BlowupLook film_look(const BlowupFilm& film) {
    BlowupLook look;
    if (film.clock.frames == 0u) return look;
    const BlowupReadout last = readout(film, film.clock.frames - 1u);
    look.vorticity_top = static_cast<float>(kBlowupColourTopFraction * last.peak_vorticity * film.value_scale);
    BlowupFilm coarse = film;
    coarse.cells = kBlowupFarSampleCells;
    const auto first = sample_frame(coarse, 0u);
    if (first) {
        const double zoom = film.clock.zoom_at(film.clock.tau_at(0u));
        look.far_level_physical = kBlowupFarFraction * static_cast<double>(first->header.channel_max[spade::kFlowQHat]) / (film.value_scale * zoom);
    }
    return look;
}

// The frame's ladder, highest level first: two core tubes at 0.5 and 0.25 of the frame's peak q-hat and the far-field sheet at the film's fixed level in this frame's world units (never above 0.1 of the
// frame's peak); each coloured by the vorticity on the film's fixed map. Empty when the volume has no Q above zero.
[[nodiscard]] inline std::vector<spade::render::IsoSurface> blowup_isos(const spade::FlowVolume& volume, const BlowupFilm& film, const BlowupLook& look, uint32_t frame) {
    const double q_peak = static_cast<double>(volume.header.channel_max[spade::kFlowQHat]);
    if (!(std::isfinite(q_peak) && q_peak > 0.0) || !(look.vorticity_top > 0.0f)) return {};
    spade::render::TransferFunction colours;
    colours.quantity = spade::render::FlowQuantity::vorticity;
    colours.colours = spade::render::ColourMapId::blue_magenta;
    colours.auto_range = false;
    colours.range_min = 0.0f;
    colours.range_max = look.vorticity_top;
    const double far_world = look.far_level_physical * film.value_scale * film.clock.zoom_at(film.clock.tau_at(frame));
    const double third = far_world > 0.0 ? std::min(far_world, kBlowupFarFraction * q_peak) : kBlowupFarFraction * q_peak;
    const double levels[3] = {0.5 * q_peak, 0.25 * q_peak, third};
    const float opacity[3] = {0.95f, 0.6f, 0.3f};
    std::vector<spade::render::IsoSurface> isos;
    for (int i = 0; i < 3; ++i) {
        spade::render::IsoSurface iso;
        iso.quantity = spade::render::FlowQuantity::q_hat;
        iso.value = static_cast<float>(levels[i]);
        iso.opacity = opacity[i];
        iso.colour_by = colours;
        isos.push_back(std::move(iso));
    }
    return isos;
}

}  // namespace flow_movie
