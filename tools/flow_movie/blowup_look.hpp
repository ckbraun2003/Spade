// The blow-up illustration's tubes and colours (O186). Two things the first test render showed:
//  * THE COLOUR. The vorticity map is FIXED for the whole film (so a colour means the same in every frame): its top is kBlowupColourTopFraction of the LAST frame's peak vorticity, which is where the
//    last frame's core tube (the 0.5-of-peak Q level) sits, measured 0.64 to 0.67 of its peak at 128^3 on frames 0 to 297 -- so the last frame reaches the top colour, and the early frames, whose
//    vorticity is thousands of times lower on this linear map, are the dark end.
//  * THE FAR FIELD. Tube levels that are only fractions of each frame's own peak Q lose the far field as the core sharpens (the peak grows about 60x while the far field hardly changes). The ladder
//    is two core tubes at 0.5 and 0.25 of the frame's peak, and the third level FIXED IN THE PAPER'S UNITS: 0.1 of the first frame's peak sqrt(Q) (measured on a 64^3 sample of frame 0), turned into
//    each frame's world units by value_scale x zoom, so the outer sheet is the same physical surface in every frame; and never above 0.1 of the frame's own peak, so the ladder keeps its order.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <cstdint>
#include <vector>

#include "blowup_frames.hpp"
#include "render/flow_render.hpp"

namespace flow_movie {

inline constexpr double kBlowupColourTopFraction = 0.6;

struct BlowupLook {
    float vorticity_top = 0.0f;       // the colour map's top, in the volume's stored (value_scale) units, the same for every frame
    double far_level_physical = 0.0;  // the outer sheet's sqrt(Q), in the paper's units
};

[[nodiscard]] inline BlowupLook film_look(const BlowupFilm&) { return {}; }
[[nodiscard]] inline std::vector<spade::render::IsoSurface> blowup_isos(const spade::FlowVolume&, const BlowupFilm&, const BlowupLook&, uint32_t) { return {}; }

}  // namespace flow_movie
