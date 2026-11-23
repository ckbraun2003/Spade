// The blow-up scaling illustration's field (tools/blowup_viz/blowup_viz.hpp, the paper's similarity form with our core) as a provider for sample_blowup_volume (blowup_field.hpp), O186.
// The paper's right-handed (x1, x2, z) is this engine's (x, -z, y): the swirl axis is +y, and x1 = x, x2 = -z, so the swirl keeps its sense (counterclockwise seen from +y, by the right-hand rule).
// The velocity and the vorticity are the library's own, the analytic curl, not a difference of the velocity.
//
// STUB (RED): returns zero.
#pragma once

#include <glm/glm.hpp>

#include "../blowup_viz/blowup_viz.hpp"

namespace flow_movie {

class BlowupProvider {
public:
    explicit BlowupProvider(const spade::blowup_viz::Params& params) : field_(params) {}
    [[nodiscard]] const spade::blowup_viz::Field& field() const noexcept { return field_; }
    [[nodiscard]] glm::dvec3 velocity(const glm::dvec3&, double) const { return glm::dvec3(0.0); }
    [[nodiscard]] double vorticity_magnitude(const glm::dvec3&, double) const { return 0.0; }

private:
    spade::blowup_viz::Field field_;
};

}  // namespace flow_movie
