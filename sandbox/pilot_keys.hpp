// N17's pilot keys (the lead's Q1): what each key does to the pilot's
// analysis::Controls, display-free. WHICH key does which is the keymap's
// (editor_keys.hpp turns the scene actions into a PilotKeys; the shipped layout is
// Space, W/S, the arrows, A/D and R); the window reads the keyboard only when ImGui
// doesn't have it, and the workspace applies the keys only while Run flies a drone.
//
//   arm          arm / disarm (an edge); disarming drops the throttle, so the
//                drone re-arms at idle, never at its old throttle
//   throttle     up / down by editing::keymap::throttle_step, within [0, 1], on
//                SIMULATED time (0.6 a second at full axis; none while paused)
//   pitch, roll  tilt: pitch -1 nose down, +1 nose up, roll +1 the right side
//                down, toward 30 degrees at 60 degrees a second, back to level
//                when released
//   yaw          heading, 90 degrees a second, wrapping (+1 is left)
//   level        level pitch and roll (an edge); the heading stays
#pragma once

#include <algorithm>
#include <cmath>

#include "analysis/case.hpp"  // Controls
#include "editing/keymap.hpp"  // throttle_step: the throttle's one rate and clamp, shared with KAT's editor

namespace spade::sandbox::flight {

// The keys as one frame holds them: an axis is -1, 0 or +1.
struct PilotKeys {
    bool arm_pressed = false;    // Space, edge
    float throttle = 0.0f;       // PgUp +1, PgDn -1
    float pitch = 0.0f;          // Down +1 (nose up), Up -1 (nose down)
    float roll = 0.0f;           // Right +1, Left -1
    float yaw = 0.0f;            // Z +1 (left), X -1
    bool level_pressed = false;  // R, edge
};

inline constexpr float kTiltDegPerSecond = 60.0f;
inline constexpr float kTiltMaxDeg = 30.0f;
inline constexpr float kYawDegPerSecond = 90.0f;

namespace detail {

// `deg` moved toward `held` * kTiltMaxDeg (0 when released) by at most the
// tilt rate times dt.
[[nodiscard]] inline float tilt_toward(float deg, float held, float dt) {
    const float target = std::clamp(held, -1.0f, 1.0f) * kTiltMaxDeg;
    const float step = kTiltDegPerSecond * dt;
    if (deg < target) return std::min(deg + step, target);
    if (deg > target) return std::max(deg - step, target);
    return deg;
}

}  // namespace detail

// `dt` is the frame's wall seconds (the tilt and heading are setpoints that follow the keys at any time); `sim_dt` is the
// SIMULATED seconds the frame advanced (0 while paused): the throttle level moves by editing::keymap::throttle_step, the rate
// both editors share (0.6 a second at full axis), on simulation time.
inline void apply_pilot_keys(const PilotKeys& keys, float dt, analysis::Controls& c, float sim_dt) {
    if (!(dt >= 0.0f) || !std::isfinite(dt)) dt = 0.0f;
    if (!(sim_dt >= 0.0f) || !std::isfinite(sim_dt)) sim_dt = 0.0f;
    if (keys.arm_pressed) {
        c.armed = !c.armed;
        if (!c.armed) c.throttle = 0.0f;
    }
    c.throttle = editing::keymap::throttle_step(c.throttle, std::clamp(keys.throttle, -1.0f, 1.0f), sim_dt);
    c.pitch_deg = detail::tilt_toward(c.pitch_deg, keys.pitch, dt);
    c.roll_deg = detail::tilt_toward(c.roll_deg, keys.roll, dt);
    float yaw = c.yaw_deg + std::clamp(keys.yaw, -1.0f, 1.0f) * kYawDegPerSecond * dt;
    while (yaw > 180.0f) yaw -= 360.0f;
    while (yaw <= -180.0f) yaw += 360.0f;
    c.yaw_deg = yaw;
    if (keys.level_pressed) {
        c.pitch_deg = 0.0f;
        c.roll_deg = 0.0f;
    }
}

// A frame whose simulated time is its wall time (the keys outside a Run, a test).
inline void apply_pilot_keys(const PilotKeys& keys, float dt, analysis::Controls& c) { apply_pilot_keys(keys, dt, c, dt); }

}  // namespace spade::sandbox::flight
