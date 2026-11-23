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
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <thread>
#include <vector>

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

// THE LEVEL CHANNELS (O186, the ripples): the cache stores half precision, whose relative step is about 2^-11, so an iso-surface of q_hat on a slowly varying far field is read off a staircase of
// stored values, and its position and its shading gradient show the staircase's contours as concentric ripples. A level channel stores the q_hat RELATIVE to one iso level L instead,
// q_hat / L - 1, clamped to +-kBlowupLevelClamp: the surface is then the zero of that channel, where half precision is finest, so the crossing and the gradient are as exact as the field. Level i
// (when above 0) goes in kFlowDye, kFlowPressure, kFlowLambda2Hat for i = 0, 1, 2; a level of 0 leaves its channel 0.
inline constexpr double kBlowupLevelClamp = 60000.0;
inline constexpr spade::FlowChannel kLevelChannels[3] = {spade::kFlowDye, spade::kFlowPressure, spade::kFlowLambda2Hat};

template <typename Provider>
[[nodiscard]] spade::Result<spade::FlowVolume> sample_blowup_volume(const Provider& field, const BlowupBox& box, double tau, unsigned threads = 0u,
                                                                    const std::array<double, 3>& q_levels = {}) {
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

    // One z layer at a time is one unit of work, independent of every other (a cell reads only the provider), so the layers are taken by a pool of threads in any order and the result is the
    // same bits for every thread count: each layer keeps its own ranges and its own first refusal, merged in layer order below. A refusal names the first bad cell in (k, j, i) order, as the
    // serial loop did.
    struct Layer {
        std::array<double, spade::kFlowChannelCount> lo{}, hi{};
        bool any = false;
        std::string refusal;
    };
    std::vector<Layer> layers(box.nz);
    const double cell = static_cast<double>(box.cell);
    const double step = 0.5 * cell;
    const glm::dvec3 origin(box.origin);
    std::atomic<uint32_t> lowest_refused{std::numeric_limits<uint32_t>::max()};
    const auto do_layer = [&](uint32_t k) {
        Layer& layer = layers[k];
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
                for (int level = 0; level < 3; ++level) {
                    if (q_levels[level] > 0.0) value[kLevelChannels[level]] = std::clamp(q_hat / q_levels[level] - 1.0, -kBlowupLevelClamp, kBlowupLevelClamp);
                }
                const std::size_t cell_index = spade::flow_cell_index(h, i, j, k);
                for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
                    if (!std::isfinite(value[c])) {
                        layer.refusal = "blowup field: channel " + std::to_string(c) + " is not finite at cell (" + std::to_string(i) + ", " + std::to_string(j) + ", " + std::to_string(k) + ")";
                        return;
                    }
                    if (std::fabs(value[c]) > kBlowupHalfMax) {
                        layer.refusal = "blowup field: channel " + std::to_string(c) + " is " + std::to_string(value[c]) + " at cell (" + std::to_string(i) + ", " + std::to_string(j) + ", " + std::to_string(k) +
                                        "), past half precision's 65504: scale the field or stop earlier";
                        return;
                    }
                    const uint16_t bits = spade::fp16::from_f32(static_cast<float>(value[c])).bits;
                    std::vector<uint16_t>& texture = c < spade::kFlowHalvesPerCell ? out.v : out.s;
                    texture[cell_index * spade::kFlowHalvesPerCell + (c % spade::kFlowHalvesPerCell)] = bits;
                    const double stored = static_cast<double>(spade::fp16::to_f32(bits));
                    if (!layer.any) {
                        layer.lo[c] = layer.hi[c] = stored;
                    } else {
                        layer.lo[c] = std::min(layer.lo[c], stored);
                        layer.hi[c] = std::max(layer.hi[c], stored);
                    }
                }
                layer.any = true;
            }
        }
    };
    unsigned count = threads != 0u ? threads : std::thread::hardware_concurrency();
    count = std::clamp(count, 1u, box.nz);
    std::atomic<uint32_t> next{0};
    const auto worker = [&] {
        for (uint32_t k = next.fetch_add(1u); k < box.nz; k = next.fetch_add(1u)) {
            if (k > lowest_refused.load()) continue;  // a lower layer already refused: this one cannot be the first
            do_layer(k);
            if (!layers[k].refusal.empty()) {
                uint32_t seen = lowest_refused.load();
                while (k < seen && !lowest_refused.compare_exchange_weak(seen, k)) {
                }
            }
        }
    };
    if (count == 1u) {
        worker();
    } else {
        std::vector<std::thread> pool;
        pool.reserve(count);
        for (unsigned n = 0; n < count; ++n) pool.emplace_back(worker);
        for (std::thread& t : pool) t.join();
    }
    for (const Layer& layer : layers) {
        if (!layer.refusal.empty()) return std::unexpected(spade::Error{spade::Code::invalid_argument, layer.refusal});
    }
    std::array<double, spade::kFlowChannelCount> lo{}, hi{};
    bool first = true;
    for (const Layer& layer : layers) {
        if (!layer.any) continue;
        for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
            lo[c] = first ? layer.lo[c] : std::min(lo[c], layer.lo[c]);
            hi[c] = first ? layer.hi[c] : std::max(hi[c], layer.hi[c]);
        }
        first = false;
    }
    for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
        h.channel_min[c] = static_cast<float>(lo[c]);
        h.channel_max[c] = static_cast<float>(hi[c]);
    }
    out.generation = spade::next_flow_generation();
    return out;
}

}  // namespace flow_movie
