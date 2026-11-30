// vehicles/throttle_point.hpp -- one point of a vehicle's THROTTLE TABLE (K2 1b / the manual-flight slice).
//
// The table is MODEL DATA (ModelType::throttle_table): the thrust one motor makes at a normalised throttle, piecewise linear through the
// points and saturating at both ends (vehicles/rotor.hpp's throttle_to_thrust). It lives in its own header so model_type.hpp and rotor.hpp
// can both name it without including each other.
#pragma once

#include <cstddef>

namespace spade::vehicles {

struct ThrottlePoint {
    float throttle = 0.0f;  // normalised, in [0, 1]
    float thrust_n = 0.0f;  // N per motor, >= 0
};

// The most points a model's table may hold (ModelType::validate refuses more, by name).
inline constexpr std::size_t kMaxThrottlePoints = 32;

}  // namespace spade::vehicles
