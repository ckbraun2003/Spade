// The blow-up scaling illustration's field (tools/blowup_viz/blowup_viz.hpp, the paper's similarity form with our core) as a provider for sample_blowup_volume (blowup_field.hpp), O186.
// The paper's right-handed (x1, x2, z) is this engine's (x, -z, y): the swirl axis is +y, and x1 = x, x2 = -z, so the swirl keeps its sense (counterclockwise seen from +y, by the right-hand rule).
// The velocity and the vorticity are the library's own, the analytic curl, not a difference of the velocity.
#pragma once

#include <glm/glm.hpp>

#include "../blowup_viz/blowup_viz.hpp"

namespace flow_movie {

class BlowupProvider {
public:
    explicit BlowupProvider(const spade::blowup_viz::Params& params) : field_(params) {}
    [[nodiscard]] const spade::blowup_viz::Field& field() const noexcept { return field_; }
    // (x, y, z) here is the paper's (x1, x2, z) = (x, -z, y); a vector comes back by the same map: (v1, v2, v3) is (v1, v3, -v2) here.
    [[nodiscard]] glm::dvec3 velocity(const glm::dvec3& p, double tau) const {
        const spade::blowup_viz::Vec3 v = field_.velocity(p.x, -p.z, p.y, tau);
        return glm::dvec3(v.x, v.z, -v.y);
    }
    [[nodiscard]] double vorticity_magnitude(const glm::dvec3& p, double tau) const { return field_.vorticity_magnitude(p.x, -p.z, p.y, tau); }
    // The Q-criterion, from the library's analytic velocity gradient (a rotation of the axes leaves Q alone).
    [[nodiscard]] double q_criterion(const glm::dvec3& p, double tau) const { return field_.q_criterion(p.x, -p.z, p.y, tau); }

private:
    spade::blowup_viz::Field field_;
};

}  // namespace flow_movie
