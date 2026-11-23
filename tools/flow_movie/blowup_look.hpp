// The blow-up illustration's tubes and colours (O186).
//  * THE SURFACES are q_hat tubes at 0.5, 0.25 and 0.1 of EACH FRAME'S OWN peak, so the picture is the self-similar shape at every frame and the core is always the subject. (A far-field sheet at a level
//    fixed in the paper's units was tried and withdrawn: it sat at Q of about 2e-5 against the core's 1918, where the finite-difference Q is not accurate, and the real exterior leaves the zoomed window.)
//    Because the surfaces are scaled to each frame, their shape alone does not show the growth: the readout's numbers and the colour do.
//  * THE COLOUR. The vorticity map is FIXED for the whole film (so a colour means the same in every frame): its top is kBlowupColourTopFraction of the LAST frame's peak vorticity. The last frame's core
//    tube (the 0.5-of-peak level) sits at 0.64 to 0.67 of that peak (measured at 128^3, frames 0 to 297), so with the top at 0.6 the last frames' cores reach the top colour and clamp there; the early
//    frames, whose vorticity is thousands of times lower on this linear map, are the dark end.
#pragma once

#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "blowup_frames.hpp"
#include "core/flow_volume.hpp"
#include "render/flow_render.hpp"
#include "render/transfer_function.hpp"

namespace flow_movie {

inline constexpr double kBlowupColourTopFraction = 0.6;

struct BlowupLook {
    float vorticity_top = 0.0f;  // the colour map's top, in the volume's stored (value_scale) units, the same for every frame
};

// The film's look, from the film alone (a chunk asks the same question and gets the same answer). The film must be usable (refusal() == "").
[[nodiscard]] inline BlowupLook film_look(const BlowupFilm& film) {
    BlowupLook look;
    if (film.clock.frames == 0u) return look;
    const BlowupReadout last = readout(film, film.clock.frames - 1u);
    look.vorticity_top = static_cast<float>(kBlowupColourTopFraction * last.peak_vorticity * film.value_scale);
    return look;
}

// The frame's ladder, highest level first: q_hat tubes at 0.5, 0.25 and 0.1 of the volume's own peak, each coloured by the vorticity on the film's fixed map. Empty when the volume has no Q above
// zero or the look has no colour range.
[[nodiscard]] inline std::vector<spade::render::IsoSurface> blowup_isos(const spade::FlowVolume& volume, const BlowupLook& look) {
    const double q_peak = static_cast<double>(volume.header.channel_max[spade::kFlowQHat]);
    if (!(std::isfinite(q_peak) && q_peak > 0.0) || !(look.vorticity_top > 0.0f)) return {};
    spade::render::TransferFunction colours;
    colours.quantity = spade::render::FlowQuantity::vorticity;
    colours.colours = spade::render::ColourMapId::blue_magenta;
    colours.auto_range = false;
    colours.range_min = 0.0f;
    colours.range_max = look.vorticity_top;
    const double fractions[3] = {0.5, 0.25, 0.1};
    const float opacity[3] = {0.95f, 0.6f, 0.3f};
    std::vector<spade::render::IsoSurface> isos;
    for (int i = 0; i < 3; ++i) {
        spade::render::IsoSurface iso;
        iso.quantity = spade::render::FlowQuantity::q_hat;
        iso.value = static_cast<float>(fractions[i] * q_peak);
        iso.opacity = opacity[i];
        iso.colour_by = colours;
        isos.push_back(std::move(iso));
    }
    return isos;
}

}  // namespace flow_movie
