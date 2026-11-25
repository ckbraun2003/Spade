#pragma once

// ---------------------------------------------------------------------------
// vehicles/spawn_overrides.hpp -- the spawn-time motor overrides (K2, docs/design/physics/plans/2026-11-24-k2-kat-plant-move.md
// section 9, "the per-episode door: decided (b')"), and the pure function that checks them.
//
// KAT starts an episode by replaying each vehicle's stored spawn descriptor (kathost_reset), so a per-episode draw (the delay, the
// lag, the drag) rides the descriptor into VehicleSpawn::overrides. Every field is optional; UNSET means the model's own value, and a
// spawn with nothing set is bit-identical to a spawn made before this struct existed.
//
// PER VEHICLE: one value applies to all of the vehicle's rotors (KAT's plant has one delay and one lag per airframe).
//
//   command_delay_ticks  PHYSICS BASE TICKS (the Simulation's step, not a substep), 0..kMaxCommandDelayTicks.
//   tau_up               seconds, 0..kMaxRotorTauS: the rotor lag time constant when the target is at or above the shaft speed
//                        (RotorRow::tau). 0 = no lag, exact follow.
//   tau_down             seconds, 0..kMaxRotorTauS: the time constant when the target is below the shaft speed (RotorRow::tau_down).
//                        0 = the same as tau_up; a positive value needs a positive tau_up.
//   drag_coeffs          kg/m (N s^2/m^2) per BODY axis (x, y, z) of the vehicle's one drag body, which must be componentwise:
//                        F_i = -c_i |v_i| v_i in the body frame on v_world - wind. Each finite and >= 0.
//
// validate_vehicle_spawn_overrides is PURE: no Simulation, no world, no backend, no side effects. Without a model it applies the value
// rules; with one it also applies the two that need the model (tau_down against the model's rotor tau when tau_up is unset, and
// drag_coeffs against the model's drag body). Simulation::spawn calls it with the registered model; an adapter calls it before
// STORING a descriptor, because a bad stored descriptor faults at replay. Every refusal is Code::invalid_argument and its context
// begins "spawn override <field>: ".
// ---------------------------------------------------------------------------

#include <cstdint>
#include <optional>

#include <glm/vec3.hpp>

#include "core/error.hpp"

namespace spade::vehicles {

struct ModelType;

inline constexpr uint32_t kMaxCommandDelayTicks = 64;
inline constexpr float kMaxRotorTauS = 10.0f;

struct VehicleSpawnOverrides {
    std::optional<uint32_t> command_delay_ticks;
    std::optional<float> tau_up;
    std::optional<float> tau_down;
    std::optional<glm::vec3> drag_coeffs;
};

[[nodiscard]] Result<void> validate_vehicle_spawn_overrides(const VehicleSpawnOverrides& overrides,
                                                            const ModelType* model = nullptr);

}  // namespace spade::vehicles
