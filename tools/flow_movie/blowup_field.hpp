// The film cache's frame from an analytic velocity field (O186, the scaling illustration): a box of cells, each cell centre's velocity from a provider, its vorticity magnitude, and the Q-hat
// of its velocity gradient (central differences of the provider, half a cell either side; q_hat = sign(Q) sqrt(|Q|), as the solver's publish). No solve: the field is a formula.
// The provider is anything with
//     glm::dvec3 velocity(const glm::dvec3& p, double tau) const;           // Cartesian, metres and seconds (the swirl axis is +y)
//     double     vorticity_magnitude(const glm::dvec3& p, double tau) const;
// so the field library under tools/blowup_viz/ plugs in without this file knowing its names. Pressure and dye are not part of the construction: both 0.
// STUB (RED): returns an error until written.
#pragma once

#include <cstdint>
#include <string>

#include <glm/glm.hpp>

#include "core/error.hpp"
#include "core/flow_volume.hpp"

namespace flow_movie {

struct BlowupBox {
    glm::vec3 origin{0.0f};  // the minimum corner, metres
    float cell = 0.0f;       // the cubic cell's edge
    uint32_t nx = 0, ny = 0, nz = 0;
};

template <typename Provider>
[[nodiscard]] spade::Result<spade::FlowVolume> sample_blowup_volume(const Provider&, const BlowupBox&, double) {
    return std::unexpected(spade::Error{spade::Code::invalid_argument, "blowup field: not written yet"});
}

}  // namespace flow_movie
