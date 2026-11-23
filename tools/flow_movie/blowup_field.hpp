// The film cache's frame from an analytic velocity field (O186, the scaling illustration): a box of cells, each cell centre's velocity from a provider, its vorticity magnitude, and the Q-hat
// of its velocity gradient (central differences of the provider, half a cell either side; q_hat = sign(Q) sqrt(|Q|), as the solver's publish). No solve: the field is a formula.
// The provider is anything with
//     glm::dvec3 velocity(const glm::dvec3& p, double tau) const;           // Cartesian, metres and seconds (the swirl axis is +y)
//     double     vorticity_magnitude(const glm::dvec3& p, double tau) const;
// so the field library under tools/blowup_viz/ plugs in without this file knowing its names. Pressure, dye and lambda2-hat are not part of the construction: all 0.
// The cache stores half precision: a value past 65504 is refused by name (never written as infinity, which a cache reads as no data), so the caller scales its field or stops earlier.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include <glm/glm.hpp>

#include "core/error.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"

namespace flow_movie {

struct BlowupBox {
    glm::vec3 origin{0.0f};  // the minimum corner, metres
    float cell = 0.0f;       // the cubic cell's edge
    uint32_t nx = 0, ny = 0, nz = 0;
};

inline constexpr double kBlowupHalfMax = 65504.0;  // the largest finite binary16

template <typename Provider>
[[nodiscard]] spade::Result<spade::FlowVolume> sample_blowup_volume(const Provider& field, const BlowupBox& box, double tau, unsigned threads = 0u) {
    (void)threads;  // STUB (RED): serial
    const auto refuse = [](const std::string& why) { return std::unexpected(spade::Error{spade::Code::invalid_argument, "blowup field: " + why}); };
    if (!(std::isfinite(box.cell) && box.cell > 0.0f)) return refuse("the cell " + std::to_string(box.cell) + " m is not finite and > 0");
    if (box.nx == 0u || box.ny == 0u || box.nz == 0u) return refuse("a box dimension is zero");
    if (!(std::isfinite(box.origin.x) && std::isfinite(box.origin.y) && std::isfinite(box.origin.z))) return refuse("the origin is not finite");
    const std::size_t cells = std::size_t{box.nx} * box.ny * box.nz;
    if (cells / box.nx / box.ny != box.nz || cells > (std::numeric_limits<std::size_t>::max() / 8u)) return refuse("the box is too large");

    spade::FlowVolume out;
    spade::FlowVolumeHeader& h = out.header;
    h.origin = box.origin;
    h.cell = box.cell;
    h.nx = box.nx;
    h.ny = box.ny;
    h.nz = box.nz;
    out.v.assign(cells * spade::kFlowHalvesPerCell, 0u);
    out.s.assign(cells * spade::kFlowHalvesPerCell, 0u);

    std::array<double, spade::kFlowChannelCount> lo{}, hi{};
    bool first = true;
    const double cell = static_cast<double>(box.cell);
    const double step = 0.5 * cell;
    const glm::dvec3 origin(box.origin);
    for (uint32_t k = 0; k < box.nz; ++k) {
        for (uint32_t j = 0; j < box.ny; ++j) {
            for (uint32_t i = 0; i < box.nx; ++i) {
                const glm::dvec3 p = origin + cell * glm::dvec3(i + 0.5, j + 0.5, k + 0.5);
                const glm::dvec3 u = field.velocity(p, tau);
                // grad[c][a] = d u_a / d x_c by central differences of the field itself
                glm::dmat3 grad(0.0);
                for (int c = 0; c < 3; ++c) {
                    glm::dvec3 d(0.0);
                    d[c] = step;
                    grad[c] = (field.velocity(p + d, tau) - field.velocity(p - d, tau)) / (2.0 * step);
                }
                // Q = -1/2 tr(G^2), G_ab = d u_a / d x_b = grad[b][a]
                double trace_g2 = 0.0;
                for (int a = 0; a < 3; ++a) {
                    for (int b = 0; b < 3; ++b) trace_g2 += grad[b][a] * grad[a][b];
                }
                const double q = -0.5 * trace_g2;
                const double q_hat = q >= 0.0 ? std::sqrt(q) : -std::sqrt(-q);
                std::array<double, spade::kFlowChannelCount> value{};
                value[spade::kFlowU] = u.x;
                value[spade::kFlowV] = u.y;
                value[spade::kFlowW] = u.z;
                value[spade::kFlowVorticity] = field.vorticity_magnitude(p, tau);
                value[spade::kFlowQHat] = q_hat;
                const std::size_t cell_index = spade::flow_cell_index(h, i, j, k);
                for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
                    if (!std::isfinite(value[c])) return refuse("channel " + std::to_string(c) + " is not finite at cell (" + std::to_string(i) + ", " + std::to_string(j) + ", " + std::to_string(k) + ")");
                    if (std::fabs(value[c]) > kBlowupHalfMax) {
                        return refuse("channel " + std::to_string(c) + " is " + std::to_string(value[c]) + " at cell (" + std::to_string(i) + ", " + std::to_string(j) + ", " + std::to_string(k) +
                                      "), past half precision's 65504: scale the field or stop earlier");
                    }
                    const uint16_t bits = spade::fp16::from_f32(static_cast<float>(value[c])).bits;
                    std::vector<uint16_t>& texture = c < spade::kFlowHalvesPerCell ? out.v : out.s;
                    texture[cell_index * spade::kFlowHalvesPerCell + (c % spade::kFlowHalvesPerCell)] = bits;
                    const double stored = static_cast<double>(spade::fp16::to_f32(bits));
                    if (first) {
                        lo[c] = hi[c] = stored;
                    } else {
                        lo[c] = std::min(lo[c], stored);
                        hi[c] = std::max(hi[c], stored);
                    }
                }
                first = false;
            }
        }
    }
    for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
        h.channel_min[c] = static_cast<float>(lo[c]);
        h.channel_max[c] = static_cast<float>(hi[c]);
    }
    out.generation = spade::next_flow_generation();
    return out;
}

}  // namespace flow_movie
