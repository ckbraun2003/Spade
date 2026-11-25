# Appearance sets (Phase 3.5): Core's part, its size, and what is needed before the RED

**Owner:** Core. **Status: PARKED 2026-11-25** (no consumer until KAT's camera-image training; KAT: world file only, no API, no record when it comes). This note is the plan for when a consumer appears; nothing is built and no world file version 6 is written. Written 2026-11-25T20:27Z, box clock. **Inputs:** `../rendering/2026-11-19-camera-sensor-design.md` section 6a, section 11 item 7 and the phase table (row 6a: "Rendering, Core (keys)"); `2026-11-20-world-file-v4-design.md` section 3 (3.5 left open, "a version of its own"); the lead's L120 (camera 3.5, from KAT's answer, KAT master 1a7d6242); the merged world file v5 (`engine/world/world_file.hpp`) and `Simulation::reseed` / `Simulation::world_params`.

## 1. What 3.5 is, and whose part is whose

The camera design (6a) has an **appearance set**: a render-only description of what may vary per episode (a material pool, a sky pool, ranges for the sun, the ambient term and the exposure; later a texture pool and distractor templates), and an **episode draw**: a pure host function that turns (set, world seed, env index) into one concrete **appearance record** per env at reset. The phase table gives 6a to **Rendering, with Core for the keys**. So:

- **Rendering's:** what the set's fields mean, the draw, the record, the CPU goldens (the same draw twice, in two processes and after a reset, byte for byte).
- **Core's:** the set as data in `WorldDesc`, its world file keys and validation, its exclusion from every hash and digest, and the seed reaching the draw.

## 2. The seed plumbing is already there: nothing to build

KAT resets an env by `Simulation::reseed(scene_seed)` on that env's own single-world session with a fresh seed per episode, and its `kathost_reset` runs **twice per episode** (L120). `reseed` rewrites `WorldParams::seed = splitmix64(scene_seed ^ fnv1a64("world") ^ w)`, the one place a world seed is stored, and `Simulation::world_params(w)` reads it. So the draw's input is `world_params(w)->seed` and the env index `w`; there is **no episode counter and no new registered state** (L120). The one rule this puts on the draw, for Rendering: it must be a **pure function of (set, world seed, env index)** with no state of its own, so the second `kathost_reset` of an episode returns the same record as the first, and a draw that advanced a counter would be a bug. Its rng domain tags are Rendering's to pin (`kinds.hpp`'s rule: a tag is pinned once a recorded digest contains it). Core adds no code for this; the existing `M1B.ReseedIsDeterministic` pins that the seed is a function of the scene seed.

## 3. The keys (Core's slice)

One new, optional, render-only block in the world file, written only when the world has an appearance set, so a world without one is byte for byte what it is today (the writer's lowest-version rule, as v5). Proposed shape, **to be confirmed by Rendering** (section 5):

- `WorldDesc::appearance` (`std::optional<AppearanceSetDesc>`; unset is every world before), file key `appearance:` at **world file version 6** (v5 is merged; this is a version of its own, as v4's design said).
- 6a content only: a material pool (each entry a name, a base colour range lo..hi, a shading flag), a sky pool (zenith and horizon colour ranges), sun azimuth and elevation ranges, an intensity range and a tint range, an ambient range, an exposure-gain range. **Textures (6c) and distractors (6b) are not in this version**: each adds its keys when its phase starts, and a world that uses none of them keeps its version.
- Validation in `validate_world_desc()` (so a world built in memory and a file are refused alike): every range finite with lo <= hi, colours 0..1, counts bounded, names non-empty and unique, by path (`appearance.sky[2].zenith: ...`).
- **Render-only, out of `config_hash` and every digest** (like `node_labels` and `node_layers`): no pass reads it, no snapshot carries it. The `sizeof(WorldDesc)` guard in `sim/world_set.cpp` moves and `world_set.hpp`'s exclusion list names the field with its reason.
- The scene and object files refuse the block (the shared representability check), as for `node_layers` and a material pattern.
- Procedural texture recipes (6c) will reuse v5's `SurfacePatternDesc` (checker, stripes, asphalt, grass); nothing is added for them now.

## 4. Size

One slice, about the size of world file v5 (two to three days of work): this note, the RED tests (round trip, canonical re-emission, byte-identical v2 to v5 without the block, an older document naming the block is refused with its schema, every range and path refusal, hash exclusion with a `config_hash` test, scene and object refusal), the type and builder, the file, the size guard and the docs. The whole slice is one READY with one full CPU run and one gcc check; a `-L gpu` run is needed only if the size guard or a layout moves a GPU digest (it does not: host-only data). **It does not depend on O190 slice 2 or on Physics' K2**; it can start the day Rendering states the field list. With the queue's waits (1 to 2 hours a job), about 2026-12-01 for READY if the list is settled by 2026-11-27.

## 5. The answers, and why it is parked

Asked of KAT through the lead and answered the same day (2026-11-25):

1. **File or API: the world file only.** The optional `appearance:` block (world file v6), no `CameraHost` API for it. (This settles section 3's "file" default and drops the API route.)
2. **No consumer now.** 6a is used only when camera-image training starts (D186 phase 2, with D190's wide randomisation), which KAT has not scheduled: "do not hurry 6a for KAT". By the YAGNI rule nothing is built until a consumer exists, so **there is no version 6 and no code now**, and the field list in section 3 was not sent to Rendering for review (the lead cancelled that review).
3. **No record back.** KAT logs (set, world seed, env index) and recomputes the record itself. If it is ever needed it is a pure library function of those three, never a per-episode call, and Core adds no `CameraHost` accessor. This is the section 2 rule seen from the caller's side: the draw has no state, so recomputing it is the same as asking for it.

What was asked before the answers, kept for when this is picked up: the blocker is **Rendering's field list** for 6a (types, units, ranges; section 3 is a proposal, not a decision); the version is **v6 with 6a alone** (agreed by the lead, 2026-11-25) and capacities (texture bytes, sky entries, `camera_instances`) are 6b and 6c's, not 6a's. The slice is then about the size of world file v5, RED first, and independent of everything else Core is doing.
