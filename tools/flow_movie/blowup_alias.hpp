// The blow-up illustration's aliasing check (O186): Physics' warning is that a voxel coarser than about 0.05 sqrt(tau) (physical units) aliases the core-to-exterior blend region. This compares a SAMPLED
// frame, read back the way the renderer reads a volume (trilinear between cell centres, the speeds undone from value_scale), with the library's analytic field at points in the blend region
// (the mid-plane and a quarter of the core's half-height up), and reports the worst speed difference as a fraction of the field's peak speed at that tau.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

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

namespace detail {

// A component of the sampled volume at a world point, trilinear between cell centres (clamped at the box's faces), as a renderer reads a volume.
[[nodiscard]] inline double trilinear(const spade::FlowVolume& v, const glm::dvec3& p, spade::FlowChannel channel) {
    const spade::FlowVolumeHeader& h = v.header;
    const glm::dvec3 u = (p - glm::dvec3(h.origin)) / static_cast<double>(h.cell) - 0.5;
    const std::uint32_t n[3] = {h.nx, h.ny, h.nz};
    std::int64_t i0[3];
    double t[3];
    for (int a = 0; a < 3; ++a) {
        const double f = std::floor(u[a]);
        i0[a] = static_cast<std::int64_t>(f);
        t[a] = u[a] - f;
    }
    const auto at = [&](std::int64_t i, std::int64_t j, std::int64_t k) {
        const auto c = [](std::int64_t q, std::uint32_t size) { return static_cast<std::uint32_t>(std::clamp<std::int64_t>(q, 0, static_cast<std::int64_t>(size) - 1)); };
        return static_cast<double>(spade::fp16::to_f32(spade::flow_half(v, spade::flow_cell_index(h, c(i, n[0]), c(j, n[1]), c(k, n[2])), channel)));
    };
    double out = 0.0;
    for (int dk = 0; dk < 2; ++dk) {
        for (int dj = 0; dj < 2; ++dj) {
            for (int di = 0; di < 2; ++di) {
                const double w = (di ? t[0] : 1.0 - t[0]) * (dj ? t[1] : 1.0 - t[1]) * (dk ? t[2] : 1.0 - t[2]);
                out += w * at(i0[0] + di, i0[1] + dj, i0[2] + dk);
            }
        }
    }
    return out;
}

}  // namespace detail

// The points are in the blend region X = r^2 / (2 q) in {2 .. 4} (the library's X_blend to X_b at its defaults), twelve azimuths off the grid's axes at the mid-plane and at a quarter of the core's
// half-height; a point's physical radius is sqrt(2 q X) with q the library's own root at that height.
[[nodiscard]] inline spade::Result<AliasReport> alias_report(const BlowupFilm& film, uint32_t frame) {
    if (const std::string why = refusal(film, frame); !why.empty()) {
        return std::unexpected(spade::Error{spade::Code::invalid_argument, "blowup alias: " + why});
    }
    auto volume = sample_frame(film, frame);
    if (!volume) return std::unexpected(volume.error());
    const BlowupProvider provider{film.params};
    const spade::blowup_viz::Field& field = provider.field();
    AliasReport r;
    r.frame = frame;
    r.tau = film.clock.tau_at(frame);
    const double zoom = film.clock.zoom_at(r.tau);
    const BlowupBox box = world_box(film);
    r.cell_physical = static_cast<double>(box.cell) * zoom;
    r.cell_over_limit = r.cell_physical / (0.05 * std::sqrt(r.tau));
    const double peak = field.peak_speed(r.tau);
    const double half_height_world = field.extent(r.tau).core_half_height / zoom;
    for (const double height_fraction : {0.0, 0.25}) {
        const double y_world = height_fraction * half_height_world;
        const double q = spade::blowup_viz::solve_q(y_world * zoom, r.tau, film.params.h);
        for (const double x : {2.0, 2.5, 3.0, 3.5, 4.0}) {
            const double r_world = std::sqrt(2.0 * q * x) / zoom;
            for (int a = 0; a < 12; ++a) {
                const double angle = (static_cast<double>(a) + 0.37) * 2.0 * std::numbers::pi / 12.0;
                const glm::dvec3 p(r_world * std::cos(angle), y_world, r_world * std::sin(angle));
                const glm::dvec3 exact = provider.velocity(p * zoom, r.tau);
                const glm::dvec3 got = glm::dvec3(detail::trilinear(*volume, p, spade::kFlowU), detail::trilinear(*volume, p, spade::kFlowV), detail::trilinear(*volume, p, spade::kFlowW)) / film.value_scale;
                r.worst_speed_error = std::max(r.worst_speed_error, glm::length(got - exact) / peak);
                ++r.points;
            }
        }
    }
    return r;
}

}  // namespace flow_movie
