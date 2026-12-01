// camera_follow.cpp -- the bound camera and the smoothed chase (see camera_follow.hpp). RED STUB: every call refuses, so the tests fail until the GREEN.

#include "render/camera_follow.hpp"

namespace spade::render {

Result<Camera> bound_camera(const BodyState& /*body*/, const FollowOffset& /*offset*/, const Camera& /*lens*/) {
    return std::unexpected(Error{Code::invalid_argument, "bound_camera: not written yet"});
}

Result<ChaseState> chase_step(const ChaseState& /*prev*/, const BodyState& /*body*/, double /*dt*/, const ChaseParams& /*params*/) {
    return std::unexpected(Error{Code::invalid_argument, "chase_step: not written yet"});
}

Camera chase_camera(const ChaseState& /*state*/, const Camera& lens) { return lens; }

}  // namespace spade::render
