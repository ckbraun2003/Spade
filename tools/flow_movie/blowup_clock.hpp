// The blow-up illustration's film clock (O186): film time is s = -ln(tau), uniform, so every frame is the same step in the similarity variables, and a frame at tau and one at tau / 10 are the same
// picture scaled by the construction's exact exponents. tau runs from `tau_first` down to `tau_last` in `frames` frames. The camera is fixed and zooms PARTLY: the world shows the field at
// physical length (tau / tau_first)^zoom_exponent per world metre, so a structure whose radius falls as tau^(1/2) falls on screen as tau^(1/2 - zoom_exponent), here tau^(1/4) at the default 1/4.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <cstdint>
#include <string>

namespace flow_movie {

struct BlowupClock {
    double tau_first = 0.1;
    double tau_last = 1.0e-4;
    uint32_t frames = 0;
    double zoom_exponent = 0.25;

    // "" when usable, else the reason, naming the field.
    [[nodiscard]] std::string refusal() const { return {}; }
    [[nodiscard]] double s_at(uint32_t) const { return 0.0; }
    [[nodiscard]] double tau_at(uint32_t) const { return 0.0; }
    // Physical length (the paper's units) per world metre at tau.
    [[nodiscard]] double zoom_at(double) const { return 1.0; }
};

}  // namespace flow_movie
