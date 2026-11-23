// The blow-up illustration's aliasing check (O186): Physics' warning is that a voxel coarser than about 0.05 sqrt(tau) (physical units) aliases the core-to-exterior blend region. This compares a SAMPLED
// frame, read back the way the renderer reads a volume (trilinear between cell centres, the speeds undone from value_scale), with the library's analytic field at points in the blend region
// (the mid-plane and a quarter of the core's half-height up), and reports the worst speed difference as a fraction of the field's peak speed at that tau.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <cstdint>

#include "blowup_frames.hpp"

namespace flow_movie {

struct AliasReport {
    uint32_t frame = 0;
    double tau = 0.0;
    double cell_physical = 0.0;    // the voxel's edge in the paper's units: the world cell times the zoom
    double cell_over_limit = 1.0;  // cell_physical / (0.05 sqrt(tau)); above 1 is coarser than the warning's limit
    uint32_t points = 0;           // sample points in the blend region
    double worst_speed_error = 0.0;  // largest |sampled - analytic| speed over those points, as a fraction of the field's peak speed
};

[[nodiscard]] inline spade::Result<AliasReport> alias_report(const BlowupFilm&, uint32_t frame) {
    AliasReport r;
    r.frame = frame;
    return r;
}

}  // namespace flow_movie
