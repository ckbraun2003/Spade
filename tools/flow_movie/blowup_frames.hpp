// The blow-up illustration's frames (O186): frame k of the film is the field at the clock's tau_k, sampled in a FIXED cubic world box (the camera is fixed), at the clock's zoom, plus the numbers the
// film prints for that frame, taken from the library's own analytic functions and not read back off the sampled voxels.
// A world point p is the physical point p * zoom(tau): the speeds and the vorticity are the physical values times `value_scale` (so the colour range can be fixed and the growth shows); the Q-hat the sampler
// forms from this volume is that of the world-scaled velocity (a gradient taken per world metre), so a film draws its tubes at a fraction of each frame's own peak Q-hat.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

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
    double margin = 2.0;      // the box's half-width over the largest core extent of any frame, in world metres (the outer tubes reach past the core: 1.5 cut frame 5)
    // The cache stores half precision, whose largest finite value is 65504, and the swirl's vorticity at tau = 1e-4 is past it; so the volume holds speeds and vorticity TIMES this (a power of two, exact),
    // and a film divides by it for the colour range and the readouts. 1 would be the physical values.
    double value_scale = 1.0 / 64.0;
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
    double core_radius = 0.0;     // the core radius in the paper's units (the library's extent)
};

// "" when the film and the frame are usable, else the reason: the library's own for its parameters, the clock's, then this film's.
[[nodiscard]] inline std::string refusal(const BlowupFilm& film, uint32_t frame) {
    if (const char* why = spade::blowup_viz::check(film.params)) return why;
    if (const std::string why = film.clock.refusal(); !why.empty()) return why;
    if (film.cells < 16u) return "cells is " + std::to_string(film.cells) + ": the box needs at least 16 a side";
    if (!(std::isfinite(film.margin) && film.margin >= 1.0)) return "margin is not finite and >= 1";
    if (!(std::isfinite(film.value_scale) && film.value_scale > 0.0)) return "value_scale is not finite and > 0";
    if (frame >= film.clock.frames) return "frame " + std::to_string(frame) + " is past the film's " + std::to_string(film.clock.frames) + " frames";
    return {};
}

// The fixed cubic box, centred on the swirl axis, that holds the largest core extent (radius or half-height, in world metres) of any frame with the margin.
[[nodiscard]] inline BlowupBox world_box(const BlowupFilm& film) {
    const spade::blowup_viz::Field field{film.params};
    double largest = 0.0;
    for (uint32_t k = 0; k < film.clock.frames; ++k) {
        const double tau = film.clock.tau_at(k);
        const spade::blowup_viz::Extent e = field.extent(tau);
        largest = std::max({largest, e.core_radius / film.clock.zoom_at(tau), e.core_half_height / film.clock.zoom_at(tau)});
    }
    const double half = film.margin * largest;
    BlowupBox box;
    box.cell = static_cast<float>(2.0 * half / static_cast<double>(film.cells));
    box.origin = glm::vec3(-0.5f * box.cell * static_cast<float>(film.cells));
    box.nx = box.ny = box.nz = film.cells;
    return box;
}

[[nodiscard]] inline BlowupReadout readout(const BlowupFilm& film, uint32_t frame) {
    const spade::blowup_viz::Field field{film.params};
    BlowupReadout r;
    r.frame = frame;
    r.tau = film.clock.tau_at(frame);
    r.s = -std::log(r.tau);
    r.zoom = film.clock.zoom_at(r.tau);
    r.peak_speed = field.peak_speed(r.tau);
    r.peak_vorticity = field.peak_vorticity(r.tau);
    r.core_aspect = field.core_aspect(r.tau);
    r.core_radius = field.extent(r.tau).core_radius;
    r.core_radius_world = r.core_radius / r.zoom;
    return r;
}

// The provider at a frame's zoom: world point p is the physical point p * zoom.
class ScaledBlowup {
public:
    ScaledBlowup(const BlowupProvider& inner, double zoom, double value_scale) : inner_(inner), zoom_(zoom), value_scale_(value_scale) {}
    [[nodiscard]] glm::dvec3 velocity(const glm::dvec3& p, double tau) const { return value_scale_ * inner_.velocity(p * zoom_, tau); }
    [[nodiscard]] double vorticity_magnitude(const glm::dvec3& p, double tau) const { return value_scale_ * inner_.vorticity_magnitude(p * zoom_, tau); }
    // A gradient taken in world metres is zoom times the physical one, and the values are value_scale times the physical ones, so Q is (value_scale zoom)^2 times the physical Q.
    [[nodiscard]] double q_criterion(const glm::dvec3& p, double tau) const { return value_scale_ * value_scale_ * zoom_ * zoom_ * inner_.q_criterion(p * zoom_, tau); }

private:
    const BlowupProvider& inner_;
    double zoom_;
    double value_scale_;
};

[[nodiscard]] inline spade::Result<spade::FlowVolume> sample_frame(const BlowupFilm& film, uint32_t frame) {
    if (const std::string why = refusal(film, frame); !why.empty()) {
        return std::unexpected(spade::Error{spade::Code::invalid_argument, "blowup frames: " + why});
    }
    const BlowupProvider provider{film.params};
    const double tau = film.clock.tau_at(frame);
    return sample_blowup_volume(ScaledBlowup(provider, film.clock.zoom_at(tau), film.value_scale), world_box(film), tau);
}

}  // namespace flow_movie
