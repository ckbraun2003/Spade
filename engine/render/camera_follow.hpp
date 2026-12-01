#pragma once
// ---------------------------------------------------------------------------
// camera_follow.hpp -- the bound camera and the smoothed chase (BLD-405, the scene builder's Follow camera; docs/design/rendering/plans/2026-12-01-bound-camera-chase.md).
//
// Pure functions that make a render::Camera from a body's pose. They draw nothing and keep nothing: the host passes the body's state each frame and calls render() or the GL
// draw() with the camera it gets back. + - * / and sqrt only (the heading's angle maths is Core's atan2_arith and sincos_deg_arith), so the same inputs give the same bits on every build (SR-14).
//
// FRAMES. World: y up. BODY: the DESIGN frame (+X forward, +Y up, +Z right; library_compile.cpp:47), NOT the engine's principal-inertia frame: FollowBody::orientation is the design-frame
// attitude, the offset is in design axes, and the chase's first-frame forward is design +X (a host gets it from Simulation::vehicle_state(ref): FrameState pos / orient / vel are the vehicle's DESIGN origin, design-to-world attitude and world velocity; call sync_resident() first on a device-resident world). CAMERA: the render::Camera's, looking along its local -z, +x right, +y
// up, orientation local -> world. A velocity is the WORLD-frame velocity.
//
// THE BOUND CAMERA. Rigidly attached to the body at a BODY-frame offset, resolved at render time from the body state of THIS frame (no lag):
//   position = body.position + body.orientation * offset.position;   orientation = body.orientation * offset.orientation   (offset.orientation: camera local -> body).
// fov_y, near and far come from `lens`; its position and orientation are ignored. A quaternion that is not exactly unit is NORMALISED (any finite, non-zero one); a zero or non-finite
// one is refused. The lens is checked the way pick_at checks a camera (fov_y in (0, pi), near above 0, far above near).
//
// THE CHASE. A camera behind the direction of travel that eases toward it. ChaseState holds all of it (copy it to replay: nothing hidden). Each step, with dt the time since the last one:
//   heading   the HORIZONTAL part of the world velocity (the up axis removed), normalised, when its speed is above 0 and at least min_speed_mps; below that the heading HOLDS (a hovering
//             body's noise does not swing the camera). With no heading to hold (the first step) and no travel it is the body's forward axis (`ChaseParams::body_forward`, default +x)
//             projected on the horizontal plane; if that is vertical too (a body pitched straight up or down) it is the world +x axis.
//   target    body.position - heading * distance_m + (0, 1, 0) * height_m.
//   ease      alpha_p = dt / (position_tau_s + dt), alpha_h = dt / (heading_tau_s + dt): exact, no exp. Position: p += alpha_p * (target - p). Heading: turned about the up axis
//             by alpha_h times the signed angle to the new heading, THE SHORT WAY (so it never spins and the per-step turn is at most alpha_h of the angle left). An exact 180-degree
//             reversal turns through the RIGHT-hand side of the old heading (clockwise seen from above; heading x up points right). tau 0 snaps. The first step (prev.valid false) snaps both.
//   look      the camera looks AT the body (state.focus = body.position); its right vector is horizontal (roll-free). If the camera is directly above or below the body the right
//             vector is the heading's own right, so a camera is always finite.
// The steady lag in a straight line at constant speed v is exactly v * position_tau_s (the camera behind that step's target). The ease depends on dt (a different frame rate is a
// different, equally smooth curve).
//
// A refused call returns no value and changes nothing ("bound_camera <field>: ...", "chase_step <field>: ..."), invalid_argument.
// ---------------------------------------------------------------------------

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/target.hpp"

namespace spade::render {

// A body at one instant. orientation: body -> world (any non-zero finite quaternion; normalised). velocity: world frame, m/s.
struct FollowBody {
    glm::dvec3 position{0.0};
    glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
    glm::dvec3 velocity{0.0};
};

// A camera's place in the body frame: position (m, from the body's origin) and orientation (camera local -> body).
struct FollowOffset {
    glm::dvec3 position{0.0};
    glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
};

[[nodiscard]] Result<Camera> bound_camera(const FollowBody& body, const FollowOffset& offset, const Camera& lens);

struct ChaseParams {
    double distance_m = 4.0;         // behind the body along the heading; above 0
    double height_m = 1.5;           // above the body (any finite value)
    double position_tau_s = 0.25;    // the position's time constant; 0 or more (0 snaps)
    double heading_tau_s = 0.5;      // the heading's time constant; 0 or more
    double min_speed_mps = 0.5;      // horizontal speed (m/s) below which the heading holds; 0 or more. 0.5 is Rendering's proposal, the lead's to confirm
    glm::dvec3 body_forward{1.0, 0.0, 0.0};  // the body's forward axis in the body frame (x forward, the airframes' frame)
};

struct ChaseState {
    bool valid = false;               // false: the first step, which snaps
    glm::dvec3 position{0.0};         // the camera's position, world
    glm::dvec3 heading{1.0, 0.0, 0.0};  // unit, horizontal (y = 0)
    glm::dvec3 focus{0.0};            // what it looks at: the body's position at the last step
};

[[nodiscard]] Result<ChaseState> chase_step(const ChaseState& prev, const FollowBody& body, double dt, const ChaseParams& params);

// The camera of a chase state: at state.position, looking at state.focus, roll-free; fov_y, near and far from `lens`. A state that is not valid, or whose position is state.focus, gives `lens` unchanged.
[[nodiscard]] Camera chase_camera(const ChaseState& state, const Camera& lens);

}  // namespace spade::render
