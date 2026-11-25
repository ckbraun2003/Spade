# Appearance sets (Phase 3.5): Core's part, its size, and what is needed before the RED

**Owner:** Core. **Status: PARKED 2026-11-25** (no consumer until KAT's camera-image training; KAT: world file only, no API, no record when it comes). This note is the plan for when a consumer appears; nothing is built and no world file version 6 is written. Written 2026-11-25T20:27Z, box clock. **Inputs:** `../rendering/2026-11-19-camera-sensor-design.md` section 6a, section 11 item 7 and the phase table (row 6a: "Rendering, Core (keys)"); `2026-11-20-world-file-v4-design.md` section 3 (3.5 left open, "a version of its own"); the lead's L120 (camera 3.5, from KAT's answer, KAT master 1a7d6242); the merged world file v5 (`engine/world/world_file.hpp`) and `Simulation::reseed` / `Simulation::world_params`.

## 1. What 3.5 is, and whose part is whose

The camera design (6a) has an **appearance set**: a render-only description of what may vary per episode (a material pool, a sky pool, ranges for the sun, the ambient term and the exposure; later a texture pool and distractor templates), and an **episode draw**: a pure host function that turns (set, world seed, env index) into one concrete **appearance record** per env at reset. The phase table gives 6a to **Rendering, with Core for the keys**. So:

- **Rendering's:** what the set's fields mean, the draw, the record, the CPU goldens (the same draw twice, in two processes and after a reset, byte for byte).
- **Core's:** the set as data in `WorldDesc`, its world file keys and validation, its exclusion from every hash and digest, and the seed reaching the draw.

## 2. The seed plumbing is already there: nothing to build

KAT resets an env by `Simulation::reseed(scene_seed)` on that env's own single-world session with a fresh seed per episode, and its `kathost_reset` runs **twice per episode** (L120). `reseed` rewrites `WorldParams::seed = splitmix64(scene_seed ^ fnv1a64("world") ^ w)`, the one place a world seed is stored, and `Simulation::world_params(w)` reads it. So the draw's input is `world_params(w)->seed` and the env index `w`; there is **no episode counter and no new registered state** (L120). The one rule this puts on the draw, for Rendering: it must be a **pure function of (set, world seed, env index)** with no state of its own, so the second `kathost_reset` of an episode returns the same record as the first, and a draw that advanced a counter would be a bug. Its rng domain tags are Rendering's to pin (`kinds.hpp`'s rule: a tag is pinned once a recorded digest contains it). Core adds no code for this; the existing `M1B.ReseedIsDeterministic` pins that the seed is a function of the scene seed.

## 3. The keys: Rendering's field list (reviewed 2026-11-25) and Core's side of it

Core proposed a field list; Rendering reviewed it on 2026-11-25 and corrected it, and the list below is **theirs, as corrected** (A to F), with Core's own part after it. It is the field list of the parked plan; nothing is built.

**Conventions.** A range is `{lo, hi}` with `lo <= hi`, both finite. A **colour range** is an RGB box: `lo` and `hi` are each three floats in [0, 1], drawn per channel, uniform. A scalar range is drawn uniform. **Every aspect is optional**: absent, or an empty pool, keeps the world's own value.

- **A. Material pool.** Entries `{name, target, colour, shading}`: `name` non-empty and unique in the pool; `target` the NAME of a material in the world's `materials[]` (validated to exist, path `appearance.materials[i].target`); `colour` a colour range; `shading` one of `lambert`, `unlit`, `emissive` (the world's existing `MaterialShading` names). Entries sharing a target form that target's pool; the draw picks one per target, uniformly (repeat an entry to weight it; there is no weight field); alpha stays the world's. At most 64 entries.
- **B. Sky pool.** Entries `{name, zenith, horizon}`, the two colour ranges RGB boxes; one entry is picked, then its two colours drawn. At most 16 entries.
- **C. Sun, one group.** `azimuth_deg {lo, hi}` in [0, 360], `elevation_deg {lo, hi}` in [0, 90], `intensity {lo, hi}` in [0, 16], `tint` a colour range. Azimuth is about +y, horizontal `(cos a, 0, sin a)` from +x toward +z; the direction is `(cos e cos a, sin e, cos e sin a)` TOWARD the sun (`RND-1`). No wrapping ranges.
- **D. Ambient and exposure.** `ambient` a colour range; `exposure_gain {lo, hi}` a scalar, a linear multiplier before quantisation, in [0.05, 64] (per-frame jitter and noise stay the camera's own).
- **E. The record** is Rendering's type (a flat, byte-comparable struct; Rendering sends the header with its RED). KAT wants no record back (section 5), so there is no `CameraHost` accessor.
- **F. The draw** is a pure function of (set, `world_params(w)->seed`, env index `w`), with no state and no counter (section 2); Rendering agrees this improves its design and will drop the episode counter from camera design 6a when the work unparks. Streams use one rng domain tag per aspect.

**Not in 6a:** textures, distractors, per-frame variation (6b and 6c get their own versions when designed).

**Core's side** (the same shape as world file v5; all of it waits for a consumer):
- `WorldDesc::appearance` (`std::optional<AppearanceSetDesc>`; unset is every world before), file key `appearance:` at **world file version 6**, written only when set, so a world without one is byte for byte what it is today (the lowest-version rule).
- **Validation** in `validate_world_desc()` (a world built in memory and a file are refused alike, by path): the `target` exists; every colour channel in [0, 1]; `lo <= hi` and finite for every range, and each scalar inside its stated bounds (sun, intensity, exposure gain); counts within 64 and 16; names non-empty and unique; shading one of the three.
- **Render-only, out of `config_hash` and every digest** (like `node_labels` and `node_layers`): no pass reads it, no snapshot carries it. The `sizeof(WorldDesc)` guard in `sim/world_set.cpp` moves and `world_set.hpp`'s exclusion list names the field with its reason.
- The scene and object files refuse the block (the shared representability check), as for `node_layers` and a material pattern.
- Procedural texture recipes (6c) will reuse v5's `SurfacePatternDesc`; nothing is added for them now.

## 4. Size

One slice, about the size of world file v5 (two to three days of work): this note, the RED tests (round trip, canonical re-emission, byte-identical v2 to v5 without the block, an older document naming the block is refused with its schema, every range and path refusal, hash exclusion with a `config_hash` test, scene and object refusal), the type and builder, the file, the size guard and the docs. The whole slice is one READY with one full CPU run and one gcc check; a `-L gpu` run is needed only if the size guard or a layout moves a GPU digest (it does not: host-only data). **It does not depend on O190 slice 2 or on Physics' K2**; it can start the day Rendering states the field list. With the queue's waits (1 to 2 hours a job), about 2026-12-01 for READY if the list is settled by 2026-11-27.

## 5. The answers, and why it is parked

Asked of KAT through the lead and answered the same day (2026-11-25):

1. **File or API: the world file only.** The optional `appearance:` block (world file v6), no `CameraHost` API for it. (This settles section 3's "file" default and drops the API route.)
2. **No consumer now.** 6a is used only when camera-image training starts (D186 phase 2, with D190's wide randomisation), which KAT has not scheduled: "do not hurry 6a for KAT". By the YAGNI rule nothing is built until a consumer exists, so **there is no version 6 and no code now**, and the lead cancelled the review he had asked Rendering for. **That review had already been done:** the two messages crossed, and Rendering reviewed section 3 on 2026-11-25 and **corrected it** (it was not approved as written); section 3 above is their corrected list, kept as the field list of the parked plan.
3. **No record back.** KAT logs (set, world seed, env index) and recomputes the record itself. If it is ever needed it is a pure library function of those three, never a per-episode call, and Core adds no `CameraHost` accessor. This is the section 2 rule seen from the caller's side: the draw has no state, so recomputing it is the same as asking for it.

What stays open for when this is picked up: **nothing about the field list** (section 3 is Rendering's reviewed list) and no question for KAT; only a consumer. The version is **v6 with 6a alone** (agreed by the lead, 2026-11-25) and capacities (texture bytes, sky entries, `camera_instances`) are 6b and 6c's, not 6a's. The slice is then about the size of world file v5, RED first, and independent of everything else Core is doing.
