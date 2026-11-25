# Appearance sets (Phase 3.5): Core's part, its size, and what is needed before the RED

**Owner:** Core. **Status:** NOTE, nothing built (2026-11-25T20:27Z, box clock). **Inputs:** `../rendering/2026-11-19-camera-sensor-design.md` section 6a, section 11 item 7 and the phase table (row 6a: "Rendering, Core (keys)"); `2026-11-20-world-file-v4-design.md` section 3 (3.5 left open, "a version of its own"); the lead's L120 (camera 3.5, from KAT's answer, KAT master 1a7d6242); the merged world file v5 (`engine/world/world_file.hpp`) and `Simulation::reseed` / `Simulation::world_params`.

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

## 5. What is needed before the RED (questions, in order)

1. **The 6a field list.** The design names the pools and ranges in prose (section 6a) but not the fields; Rendering states them, or approves section 3's list as written. This is the only blocker.
2. **File, API, or both.** Section 11 item 7 says "in the world file or the API". The file is Core's route (versioned, validated, round-trips, like labels and layers). An API route (`CameraHost::set_appearance_set`) is a few lines more; KAT says which it needs (it loads worlds from files today, per L120's host path, but may build sets in code).
3. **Version now or batched.** v6 for 6a alone, then again for 6b and 6c, or hold the bump until 6b and 6c are designed and bring all three at once. v5's cost was low (one slice, no hash moved), so this note proposes **v6 now with 6a only**: KAT's randomisation (D190) is wanted before distractors and textures.
4. **Capacities** (texture bytes, sky entries, `camera_instances` an env, design section 11 item 7) belong to 6b and 6c, not 6a: a host-side set bounded by its own size needs none. Not proposed now.
5. **Where the record is read.** The appearance record is "readable by the caller" (item 7). It is Rendering's type; if it is to come out of `CameraHost`, Core adds the accessor once Rendering fixes the record.
