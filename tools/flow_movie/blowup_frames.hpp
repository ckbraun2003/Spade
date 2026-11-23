// The blow-up illustration's frames (O186): frame k of the film is the field at the clock's tau_k, sampled in a FIXED cubic world box (the camera is fixed), at the clock's zoom, plus the numbers the
// film prints for that frame, taken from the library's own analytic functions and not read back off the sampled voxels.
// A world point p is the physical point p * zoom(tau): the speeds and the vorticity are the physical values (so the colour range can be fixed and the growth shows); the Q-hat the sampler
// forms from this volume is that of the world-scaled velocity (a gradient taken per world metre), so a film draws its tubes at a fraction of each frame's own peak Q-hat.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <cstdint>

#include <glm/glm.hpp>

#include "../blowup_viz/blowup_viz.hpp"
#include "blowup_adapter.hpp"
#include "blowup_clock.hpp"
#include "blowup_field.hpp"
#include "core/error.hpp"
#include "core/flow_volume.hpp"

namespace flow_movie {

struct BlowupFilm {
    spade::blowup_viz::Params params;
    BlowupClock clock;
    uint32_t cells = 128;     // the cubic box's cells a side
    double margin = 1.5;      // the box's half-width over the largest core extent of any frame, in world metres
};

struct BlowupReadout {
    uint32_t frame = 0;
    double tau = 0.0;
    double s = 0.0;               // -ln(tau)
    double zoom = 1.0;            // physical length per world metre
    double peak_speed = 0.0;      // the field's own, physical units
    double peak_vorticity = 0.0;
    double core_aspect = 0.0;     // half-height over radius
    double core_radius_world = 0.0;
};

[[nodiscard]] inline BlowupBox world_box(const BlowupFilm&) { return {}; }
[[nodiscard]] inline BlowupReadout readout(const BlowupFilm&, uint32_t frame) { return BlowupReadout{.frame = frame, .tau = 1.0, .peak_speed = 1.0, .peak_vorticity = 1.0, .core_aspect = 1.0, .core_radius_world = 1.0}; }
[[nodiscard]] inline spade::Result<spade::FlowVolume> sample_frame(const BlowupFilm&, uint32_t) { return spade::FlowVolume{}; }

}  // namespace flow_movie
