// The blow-up illustration's film clock (O186): film time is s = -ln(tau), uniform, so every frame is the same step in the similarity variables, and a frame at tau and one at tau / 10 are the same
// picture scaled by the construction's exact exponents. tau runs from `tau_first` down to `tau_last` in `frames` frames. The camera is fixed and zooms PARTLY: the world shows the field at
// physical length (tau / tau_first)^zoom_exponent per world metre, so a structure whose radius falls as tau^(1/2) falls on screen as tau^(1/2 - zoom_exponent), here tau^(0.05) at the default 0.45 (the lead's ruling).
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

namespace flow_movie {

struct BlowupClock {
    double tau_first = 0.1;
    double tau_last = 1.0e-4;
    uint32_t frames = 0;
    double zoom_exponent = 0.45;

    // "" when usable, else the reason, naming the field.
    [[nodiscard]] std::string refusal() const {
        if (frames < 2u) return "frames is " + std::to_string(frames) + ": a film needs at least 2";
        if (!(std::isfinite(tau_first) && tau_first > 0.0)) return "tau_first is not finite and > 0";
        if (!(std::isfinite(tau_last) && tau_last > 0.0)) return "tau_last is not finite and > 0";
        if (!(tau_last < tau_first)) return "tau_last is not below tau_first: the film runs toward the blow-up";
        if (!(std::isfinite(zoom_exponent) && zoom_exponent >= 0.0 && zoom_exponent <= 0.5)) return "zoom_exponent is not in [0, 1/2]";
        return {};
    }
    // s = -ln(tau), uniform in the frame index: frame 0 is tau_first, the last frame tau_last.
    [[nodiscard]] double s_at(uint32_t k) const {
        const double s_first = -std::log(tau_first), s_last = -std::log(tau_last);
        return s_first + (s_last - s_first) * static_cast<double>(k) / static_cast<double>(frames - 1u);
    }
    [[nodiscard]] double tau_at(uint32_t k) const {
        if (k == 0u) return tau_first;
        if (k + 1u >= frames) return tau_last;  // the ends exactly, not through exp(-s)
        return std::exp(-s_at(k));
    }
    // Physical length (the paper's units) per world metre at tau: 1 at the first tau, (tau / tau_first)^zoom_exponent after.
    [[nodiscard]] double zoom_at(double tau) const { return std::pow(tau / tau_first, zoom_exponent); }
};

}  // namespace flow_movie
