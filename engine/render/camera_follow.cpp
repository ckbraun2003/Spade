// camera_follow.cpp -- the bound camera and the smoothed chase (see camera_follow.hpp). + - * / and sqrt only (SR-14): the heading's turn needs an angle, so it uses Core's own
// arithmetic-only kernels, spade::math::atan2_arith and sincos_deg_arith (core/detail/math_ops_f64.hpp). sincos_deg_arith takes DEGREES: the radian step angle is turned by one multiply
// (180 / pi), a relative error of 1e-16, far inside the bar's "at most alpha x the angle + 1e-9".

#include "render/camera_follow.hpp"

#include <cmath>
#include <string>

#include "core/detail/math_ops_f64.hpp"

namespace spade::render {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegPerRad = 180.0 / kPi;

[[nodiscard]] Error refusal(const std::string& what) { return Error{Code::invalid_argument, what}; }

[[nodiscard]] bool finite(double v) { return std::isfinite(v); }
[[nodiscard]] bool finite3(const glm::dvec3& v) { return finite(v.x) && finite(v.y) && finite(v.z); }
[[nodiscard]] bool finite4(const glm::dquat& q) { return finite(q.w) && finite(q.x) && finite(q.y) && finite(q.z); }

// "" when `q` can be normalised (finite, not zero), else what is wrong.
[[nodiscard]] std::string quat_issue(const glm::dquat& q) {
    if (!finite4(q)) return "must be finite";
    const double n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!finite(n2) || !(n2 > 0.0)) return "must not be the zero quaternion";
    return {};
}

// The horizontal part of v, normalised; false when it is (all but) zero.
[[nodiscard]] bool horizontal_unit(const glm::dvec3& v, glm::dvec3& out) {
    const double len = std::sqrt(v.x * v.x + v.z * v.z);
    if (!(len > 1e-9)) return false;
    out = glm::dvec3(v.x / len, 0.0, v.z / len);
    return true;
}

[[nodiscard]] std::string lens_issue(const Camera& c) {
    const double fov = static_cast<double>(c.fov_y_radians);
    if (!finite(fov) || !(fov > 0.0) || !(fov < kPi)) return "fov_y_radians must be finite and in (0, pi)";
    const double near_p = static_cast<double>(c.near_plane), far_p = static_cast<double>(c.far_plane);
    if (!finite(near_p) || !(near_p > 0.0)) return "near_plane must be finite and above 0";
    if (!finite(far_p) || !(far_p > near_p)) return "far_plane must be finite and above near_plane";
    return {};
}

// The camera's float quaternion, in ONE canonical form (w not negative, no negative zero) so the same rotation is the same bits whatever branch a quaternion cast took.
[[nodiscard]] glm::quat to_float(const glm::dquat& q) {
    const double sign = q.w < 0.0 ? -1.0 : 1.0;
    return glm::quat(static_cast<float>(sign * q.w) + 0.0f, static_cast<float>(sign * q.x) + 0.0f, static_cast<float>(sign * q.y) + 0.0f, static_cast<float>(sign * q.z) + 0.0f);
}

}  // namespace

Result<Camera> bound_camera(const FollowBody& body, const FollowOffset& offset, const Camera& lens) {
    if (!finite3(body.position)) return std::unexpected(refusal("bound_camera body.position: must be finite"));
    if (const std::string why = quat_issue(body.orientation); !why.empty()) return std::unexpected(refusal("bound_camera body.orientation: " + why));
    if (!finite3(body.velocity)) return std::unexpected(refusal("bound_camera body.velocity: must be finite"));
    if (!finite3(offset.position)) return std::unexpected(refusal("bound_camera offset.position: must be finite"));
    if (const std::string why = quat_issue(offset.orientation); !why.empty()) return std::unexpected(refusal("bound_camera offset.orientation: " + why));
    if (const std::string why = lens_issue(lens); !why.empty()) return std::unexpected(refusal("bound_camera lens: " + why));

    const glm::dquat qb = glm::normalize(body.orientation);
    const glm::dquat qo = glm::normalize(offset.orientation);
    const glm::dvec3 position = body.position + qb * offset.position;
    const glm::dquat orientation = glm::normalize(qb * qo);
    Camera out = lens;
    out.position = glm::vec3(static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z));
    out.orientation = to_float(orientation);
    return out;
}

Result<ChaseState> chase_step(const ChaseState& prev, const FollowBody& body, double dt, const ChaseParams& params) {
    if (!finite(dt) || !(dt > 0.0)) return std::unexpected(refusal("chase_step dt: must be finite and above 0"));
    if (!finite3(body.position)) return std::unexpected(refusal("chase_step body.position: must be finite"));
    if (const std::string why = quat_issue(body.orientation); !why.empty()) return std::unexpected(refusal("chase_step body.orientation: " + why));
    if (!finite3(body.velocity)) return std::unexpected(refusal("chase_step body.velocity: must be finite"));
    if (!finite(params.distance_m) || !(params.distance_m > 0.0)) return std::unexpected(refusal("chase_step params.distance_m: must be finite and above 0"));
    if (!finite(params.height_m)) return std::unexpected(refusal("chase_step params.height_m: must be finite"));
    if (!finite(params.position_tau_s) || params.position_tau_s < 0.0) return std::unexpected(refusal("chase_step params.position_tau_s: must be finite and 0 or more"));
    if (!finite(params.heading_tau_s) || params.heading_tau_s < 0.0) return std::unexpected(refusal("chase_step params.heading_tau_s: must be finite and 0 or more"));
    if (!finite(params.min_speed_mps) || params.min_speed_mps < 0.0) return std::unexpected(refusal("chase_step params.min_speed_mps: must be finite and 0 or more"));
    if (!finite3(params.body_forward) || !(glm::dot(params.body_forward, params.body_forward) > 0.0)) {
        return std::unexpected(refusal("chase_step params.body_forward: must be finite and not zero"));
    }

    // The heading this step asks for: the horizontal velocity when it is fast enough.
    const double hspeed = std::sqrt(body.velocity.x * body.velocity.x + body.velocity.z * body.velocity.z);
    glm::dvec3 travel(0.0);
    const bool moving = hspeed > 0.0 && hspeed >= params.min_speed_mps && horizontal_unit(body.velocity, travel);

    ChaseState next;
    next.valid = true;
    next.focus = body.position;
    const glm::dvec3 up(0.0, 1.0, 0.0);

    if (!prev.valid) {
        if (moving) {
            next.heading = travel;
        } else {
            const glm::dvec3 forward = glm::normalize(body.orientation) * glm::normalize(params.body_forward);
            glm::dvec3 h;
            next.heading = horizontal_unit(forward, h) ? h : glm::dvec3(1.0, 0.0, 0.0);
        }
        next.position = body.position - next.heading * params.distance_m + up * params.height_m;
        return next;
    }

    // The heading holds below the minimum speed, bit for bit; otherwise it turns by alpha x the signed angle to the new heading, the short way.
    next.heading = prev.heading;
    if (moving) {
        if (params.heading_tau_s == 0.0) {
            next.heading = travel;
        } else {
            const double alpha_h = dt / (params.heading_tau_s + dt);
            const glm::dvec3 from = prev.heading;
            const double cross_y = from.x * travel.z - from.z * travel.x;  // + when `travel` is to the right of `from` (+x -> +z)
            const double dot = from.x * travel.x + from.z * travel.z;
            double angle;  // about +y, positive counter-clockwise seen from above (x toward -z)
            if (dot < 0.0 && std::abs(cross_y) <= 1e-12) {
                angle = -kPi;  // an exact reversal: through the right-hand side of the old heading
            } else {
                angle = spade::math::atan2_arith(-cross_y, dot);
            }
            const double phi = alpha_h * angle;
            double s, c;
            spade::math::sincos_deg_arith(phi * kDegPerRad, s, c);
            const double x = from.x * c + from.z * s, z = -from.x * s + from.z * c;  // Ry(phi): +x -> (cos, -sin)
            const double len = std::sqrt(x * x + z * z);
            next.heading = glm::dvec3(x / len, 0.0, z / len);
        }
    }

    const glm::dvec3 target = body.position - next.heading * params.distance_m + up * params.height_m;
    if (params.position_tau_s == 0.0) {
        next.position = target;
    } else {
        const double alpha_p = dt / (params.position_tau_s + dt);
        next.position = prev.position + alpha_p * (target - prev.position);
    }
    return next;
}

Camera chase_camera(const ChaseState& state, const Camera& lens) {
    if (!state.valid) return lens;
    const glm::dvec3 to_focus = state.focus - state.position;
    const double dist = std::sqrt(glm::dot(to_focus, to_focus));
    if (!(dist > 1e-12)) return lens;
    const glm::dvec3 forward = to_focus / dist;
    const glm::dvec3 up(0.0, 1.0, 0.0);
    glm::dvec3 right = glm::cross(forward, up);
    const double rlen = std::sqrt(glm::dot(right, right));
    if (rlen > 1e-9) {
        right /= rlen;
    } else {  // straight above or below the body: the heading's own right (heading x up)
        right = glm::normalize(glm::cross(state.heading, up));
    }
    const glm::dvec3 cam_up = glm::cross(right, forward);
    Camera out = lens;
    out.position = glm::vec3(static_cast<float>(state.position.x), static_cast<float>(state.position.y), static_cast<float>(state.position.z));
    out.orientation = to_float(glm::normalize(glm::quat_cast(glm::dmat3(right, cam_up, -forward))));
    return out;
}

}  // namespace spade::render
