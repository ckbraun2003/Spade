# Resolved blades, Phase 0: Core's part (O190), a design note

**Owner:** Core. **Status:** DRAFT, docs only, written ahead of Physics' word that the O158 solve's code path is free; nothing here is built. **Update 2026-11-23:** Physics' own design for the sparse piece has since merged (`../../physics/plans/2026-11-22-phase0-sparse-solid-field.md`, 55833e69) and answers question 1 of section 4 (8 x 8 x 8-face tiles, a `0xFFFFFFFF` directory entry for a default tile, a tile allocated when any of its faces differs from the default); the lead approved Core's first slice (the host tile map and packer, with that design's tests 1 and 2, CPU only, new files, no Slang) and it is built on `core/sparse-solids`. Sections 2 to 5 below stand as the first draft and are not rewritten. **Inputs:** `../../physics/plans/2026-11-22-resolved-blades.md` (sections 1, 9 and 11), and what I read in the headers: `physics/airflow/solids.hpp`, `physics/airflow/grid_io.hpp`, `physics/airflow/mac_grid.hpp`, `core/fp16.hpp`. **Grades:** *read* (from a header), *derived* (arithmetic on those), *asked* (a question for Physics).

## 1. What Phase 0 does and does not touch

- **The airflow grid and its solid field are not registered Simulation state.** `SolidField` is host vectors per face (`theta`, `wall`, `phi`, `link`, `layer`: 17 B a face, *read*) built from the posed parts by `build_solids`, and the grid blob (`SPADEGRD`, version 1) holds only `u, v, w, p` as fp32; the solids, the regions and the multigrid weights are derived and rebuilt on restore (*read*, grid_io.hpp). So Phase 0 moves **no registered state, no snapshot, no standard-set digest**, and the "hierarchy inside Simulation's state" alternative (Core 11 to 15 days) is not taken, as the plan says.
- **The blob does not change in Phase 0.** Blob v2 (a patch table of integer boxes and per-patch field arrays) is Phase 1's, with the patches. Phase 0 leaves `kGridBlobVersion` at 1, so every saved cache and every existing film reads as before.
- **fp16 storage stays off.** `core/fp16.hpp` already exists and is bit-exact (integer bit manipulation, round to nearest even, a quiet-NaN no-data rule), first used by the flow volume. The plan puts fp16 for u, v, w, p "not first" (it saves 8 of 221 B). Phase 0 therefore builds **no** fp16 path; the flag is named when a phase needs it (YAGNI). If Physics wants it earlier I add the pack and unpack twins, CPU and GPU, with a test against `core/fp16.hpp`'s table.

## 2. What Core builds in Phase 0 (about 2 to 3 of Core's 8 to 11 days; the rest is Phase 1's blob v2 and canonical order)

1. **The packed, sparse solid layout as NEW structs** (never an edit of an existing one, so no existing SPIR-V row moves). The shape, for Physics to confirm (*asked*): a tile (4^3 or 8^3 faces) index per tile (`u32`, or "none"), and the band payload (theta, wall velocity, phi, link, layer) stored only for tiles that touch the 2 dx band round a part. Core fixes the record layouts, their `static_assert`s on size and offsets, the Slang twin in the shared layouts file, and the CPU/GPU parity of the packing; Physics writes the kernels that read it.
2. **The pin rows.** Every Slang struct member rename moves the SPIR-V of every kernel that uses the struct (the lesson of the tau_down change). New structs only, so the existing airflow rows must come out **unchanged**, and that is itself a test: `test_spirv_pin.cpp` is run before and after and any moved row is a failure unless it names a deliberate re-record and why. New kernels get new rows, each with its reason.
3. **The allocation probe's contract.** Physics adds the probe (bytes a cell by box size); Core pins what it reports as a number the test compares to a stated budget, so "about 85 B a cell" is a failing test until it is true and not a sentence.
4. **The proof of "no change to the numbers"** (the lead's condition). RED first, in this order: (a) a test that builds the sparse solid field and the dense one for the same parts and compares **every sampled face**, bit for bit, on the CPU; it fails until the sparse structure exists; (b) a test that the existing fluid runs' digests (a list Physics names, *asked*) are equal before and after, the "before" values recorded from a build of the parent commit and stored beside the test as goldens with their provenance; (c) the whole `-L gpu` run equal before and after, and the GpuParity bands unchanged. A digest that moves is brought to the lead before anything merges.

## 3. A limit to decide: `kGridByteCap`

`mac_grid.hpp` caps a grid at 4 GiB (`kGridByteCap`, *read*). The plan's target is about 88 M cells at about 85 B, which is about 7.5 GB, **over the cap** even after the diet, and the plan's own refinement totals (47.7 M cells at 85 B = 3.9 GiB) sit just under it. So the cap decides what Phase 0's payoff can show. *Asked:* is the cap per grid, per level, or per run, and should it become a figure derived from the device's memory? That is a change to a safety limit, so it is the lead's to rule on, not mine to make quietly.

## 4. Questions for Physics (so the RED can be written the day the code path is free)

1. Tile edge (4 or 8 faces) and the band width (2 dx as `build_solids` samples today, or the union of its boxes).
2. Is the sparse store host vectors with a tile index (as `SolidField` is), or a pooled device buffer with a host mirror?
3. The list of fluid runs whose digests must be equal before and after (the same list, CPU and GPU).
4. Which of the three scratch changes (recompute `lo` and `hi`, fuse `next`, alias the pressure-solve buffers) ride in Phase 0's commits, since each is a kernel change and needs its own twin and pin row.

## 5. Order and what I do not do

When Physics gives the word: RED tests for 2.1 and 2.4(a), the layout structs and their pins, the sparse store's CPU twin, then the GPU twin with Physics, then the equal-numbers gates. I stop at a gated commit if a higher-priority item arrives. I do not touch the solver kernels, the blob, or fp16 in Phase 0.
