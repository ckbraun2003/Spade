# Bound camera and smoothed chase (design note, Rendering realm, 2026-12-01, for the lead)

Status: DRAFT. Asked of the lead: the lead's order of 2026-11-30 (hold lifted, O299): "bound camera + smoothed chase (~d8)". Source of the need: the scene-builder spec, BLD-405 and journey J5 (Interface), `camera_follow`: in Play the camera tracks the focused drone at its offset; the chase view smooths and faces the direction of travel; the same inputs give the same frames. Test/Docs' bars come before the RED.

## 1. What it is

Two pure functions, one header (`engine/render/camera_follow.hpp`), no state outside what the caller passes, no libm (`+ - * /` and `sqrt` only, SR-14). They make a `render::Camera` from a body's pose; they draw nothing. The host calls one each frame before `render()` or the GL `draw()`.

- **Bound camera** `bound_camera(body, offset, lens)`: the camera is rigidly attached to the body at a BODY-frame offset. `position = body.position + body.orientation * offset.position`; `orientation = body.orientation * offset.orientation` (the offset's orientation is camera-local to body). `fov_y`, `near` and `far` come from `lens`. Resolved at render time from the body pose the host passes, so a saved view needs only its offset (the `views:` key's `follow{vehicle, offset}`).
- **Chase** `chase_step(prev, body, dt, params)` and `chase_camera(state, lens)`: a camera that sits behind the direction of travel and eases toward it. The state is whole in `ChaseState` (position, heading, valid flag), so the same inputs give the same frames, a pause and resume from a copied state gives the same frames, and a test can step it by hand.

## 2. The chase rule

- **Heading.** The horizontal (y-up) part of the body's velocity, normalised, when its speed is at least `min_speed`; below it the heading HOLDS (a hovering drone does not swing the camera on noise). At the first step with no heading to hold, the heading is the horizontal part of the body's own forward axis (`body_forward`, default +x, the IMU/KAT body convention of `camera_mount.hpp`).
- **Smoothing.** `a = dt / (tau + dt)`, exact, no `exp`; `heading += (target - heading) * a`, renormalised; `position += (target_position - position) * a`. `tau = 0` snaps (a = 1). The first step (`prev.valid == false`) snaps both. Monotone, no overshoot. The ease depends on the step `dt` (a different frame rate is a different, still smooth, curve); that is the price of being exact and libm-free.
- **Target.** `target_position = body.position - heading * distance + (0, 1, 0) * height`. The camera looks at `body.position`.
- **Look-at.** Forward = normalise(body - camera); right = normalise(cross(forward, up)); the camera's local axes are (right, up', -forward) (the GL view's convention, `pick.hpp`). If the camera is straight above or below the body, right falls back to the heading's own right.

## 3. Refusals by name

`bound_camera body.position: not finite`, `... orientation: not a unit-ish quaternion` (zero or non-finite), `offset.*` likewise; `chase_step dt: must be finite and above 0`; `params.distance`/`height` finite, distance above 0; `params.position_tau_s`/`heading_tau_s` finite and 0 or more; `params.min_speed` finite and 0 or more. Nothing is returned half-built.

## 4. What it is not

No rate limit on a fast turn (the ease is the only smoothing; if the bars want a limit it is one more field). No collision of the camera with the scene. No view bookkeeping: `views:` is Core's key (A2); the host reads the descriptor and calls these.
