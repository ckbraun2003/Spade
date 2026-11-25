#include "vehicles/spawn_overrides.hpp"

#include <cmath>
#include <string>

#include "physics/forces.hpp"
#include "vehicles/model_type.hpp"

namespace spade::vehicles {

namespace {

[[nodiscard]] Error refused(const char* field, const std::string& why) {
    return Error{Code::invalid_argument, std::string("spawn override ") + field + ": " + why};
}

[[nodiscard]] bool time_constant_ok(float tau) { return std::isfinite(tau) && tau >= 0.0f && tau <= kMaxRotorTauS; }

}  // namespace

Result<void> validate_vehicle_spawn_overrides(const VehicleSpawnOverrides& overrides, const ModelType* model) {
    // The value rules: they need nothing but the values.
    if (overrides.command_delay_ticks.has_value() && *overrides.command_delay_ticks > kMaxCommandDelayTicks) {
        return std::unexpected(refused("command_delay_ticks", "ticks must be at most " + std::to_string(kMaxCommandDelayTicks)));
    }
    // SLICE 1a: the delay ring is not built yet, so a delay above 0 would be accepted and ignored. Refuse it by name until slice 1b lands the ring
    // (the validator is what spawn and an adapter's amend both call, so both refuse alike).
    if (overrides.command_delay_ticks.has_value() && *overrides.command_delay_ticks > 0u) {
        return std::unexpected(refused("command_delay_ticks", "not supported until the delay ring lands"));
    }
    if (overrides.tau_up.has_value() && !time_constant_ok(*overrides.tau_up)) {
        return std::unexpected(refused("tau_up", "must be finite and in [0, 10] s"));
    }
    if (overrides.tau_down.has_value() && !time_constant_ok(*overrides.tau_down)) {
        return std::unexpected(refused("tau_down", "must be finite and in [0, 10] s"));
    }
    if (overrides.drag_coeffs.has_value()) {
        const glm::vec3& c = *overrides.drag_coeffs;
        for (int axis = 0; axis < 3; ++axis) {
            if (!(std::isfinite(c[axis]) && c[axis] >= 0.0f)) {
                return std::unexpected(refused("drag_coeffs", "every component must be finite and >= 0"));
            }
        }
    }

    // A fall time constant is a lag, so it needs a rise one: the explicit tau_up when given, else the model's own rotor tau (every rotor).
    if (overrides.tau_down.has_value() && *overrides.tau_down > 0.0f) {
        const char* why = "needs a positive tau_up (a fall time constant without a rise one)";
        if (overrides.tau_up.has_value()) {
            if (!(*overrides.tau_up > 0.0f)) return std::unexpected(refused("tau_down", why));
        } else if (model != nullptr) {
            for (const RotorDesc& rotor : model->rotors) {
                if (!(rotor.tau > 0.0f)) return std::unexpected(refused("tau_down", why));
            }
        }
    }

    // The drag override is the componentwise form on the vehicle's one drag body.
    if (overrides.drag_coeffs.has_value() && model != nullptr) {
        if (model->drag_bodies.size() != 1) {
            return std::unexpected(refused("drag_coeffs", "the model must have exactly one drag body"));
        }
        if (model->drag_bodies.front().mode != physics::drag_mode::componentwise) {
            return std::unexpected(refused("drag_coeffs", "the model's drag is not componentwise"));
        }
    }
    return {};
}

}  // namespace spade::vehicles
