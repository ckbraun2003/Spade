# Spade file formats

The one place that says what each Spade file holds, how it is read and written, and how its version moves. Every example below is a file in
[`examples/`](examples/) that a test loads, validates and re-saves byte for byte (`tests/test_format_doc.cpp`), and the version table is
checked against the `k*Version` constants by the same test, so a changed schema without a changed doc fails the build.

## 1. The files and how they depend on each other

A **scene** names one **world** (path + hash), carries **assets** (placed objects), **models** (drones) and **vehicles**, and may carry **groups**
(v7). The world holds what collides and what is drawn. An **object**, a **model**, a **part** and a **group** are library files: a library root's
index lists them, and placing one copies it into the scene (a scene never needs a library to be understood). A **mesh** sidecar holds a triangle
mesh named by its content hash.

| Kind | Extension | Constant | Version | Reads from | Reader and writer (one validator each) | Example |
|---|---|---|---|---|---|---|
| world | `*.world.yaml` | `kWorldFileVersion` | 5 | 1 | `engine/world/world_file.hpp` | [bounce_lane.world.yaml](examples/bounce_lane.world.yaml) |
| scene | `*.scene.yaml` | `kSceneFileVersion` | 7 | 1 | `engine/scene/scene_file.hpp` | [bounce_lane.scene.yaml](examples/bounce_lane.scene.yaml) |
| object | `*.object.yaml` | `kObjectFileVersion` | 1 | 1 | `engine/scene/object_file.hpp` | [box.object.yaml](examples/box.object.yaml) |
| group | `*.group.yaml` | `kGroupFileVersion` | 1 | 1 | `engine/scene/group_file.hpp` | [slalom.group.yaml](examples/slalom.group.yaml) |
| model | `*.model.yaml` | `kModelFileVersion` | 2 | 1 | `engine/scene/model_file.hpp` | [crate.model.yaml](examples/crate.model.yaml) |
| part | `*.motor/prop/esc/battery.yaml` | `kPartVersion` | 1 | 1 | `engine/scene/part_file.hpp` | (generated; see `assets/library/parts/`) |
| mesh sidecar | `*.spmesh` | `kMeshFileVersion` | 1 | 1 | `engine/world/mesh_file.hpp` | (binary) |
| library index (one folder) | `index.yaml` | `kLibraryVersion` | 2 | 1 | `engine/scene/library.hpp` | [index.yaml](examples/index.yaml) (hand-written) |
| library root | `library.yaml` + per-kind `index.yaml` (`index_version` 1) | `kLibrarySetVersion` | 3 | 1 | `engine/scene/library_set.hpp` | (see `assets/library/library.yaml`) |
| sources | `sources.yaml` | `kSourcesVersion` | 1 | 1 | `engine/scene/library_sources.hpp` | (see `assets/library/SOURCES.md`) |

"Reads from" is the oldest version the reader accepts; the writer only ever writes the version in the table or an older one (rule 3).
This table is the version table the test checks: change a constant and this table in the same commit.

**Each kind's keys, types, ranges and defaults are in its example file**, in the order the writer emits them, with the writer's own comment
blocks. Those comments are part of the canonical text: they are not stripped on re-save.

## 2. Conventions

- **Units** SI: metres, kilograms, seconds, radians (volts, amperes, ohms, henries where a model has a propulsion chain).
- **Frame** right-handed, Y-up. Quaternions are `[w, x, y, z]`. A model's design frame is +X forward, +Y left, +Z up and is converted at spawn.
- **Floats** are written with 9 significant digits, doubles with the fewest that read back; a value survives load and save bit for bit (-0 included).
- **Text** UTF-8 with LF line ends; CRLF is read as LF.
- **Paths** inside a file are relative to that file, with forward slashes, no `..` and no `:`; names that differ only in case are one name (Windows).

## 3. Rules every file follows

1. **Canonical text.** The writer is a pure function of the in-memory description; key order, comments and spelling are fixed, so a saved file re-saves to the same bytes.
2. **One validator.** The reader calls it after parsing, the writer before emitting, and anything that builds a description in memory calls it too. The writer never emits what the reader refuses.
3. **The lowest-version rule.** The version written is the oldest one that holds everything in the file, so a file using no newer feature is byte for byte what the older build wrote; an older build reading a newer file says `schema_mismatch` ("upgrade"), not "unknown key". The version is the first key read.
4. **Refusals by path.** Unknown, missing and duplicate keys are refused at every level, with the dotted path (`assets[2].collider`), the line and the column. A version gate and a content refusal carry different codes.
5. **Names, not indices.** Materials, models and parts are referred to by name. (The world's SDF `node_materials` are the one index-based exception, by design.)
6. **Placing copies.** A library entry is copied into a scene. A placed asset records its `source` (the library id) and `source_hash` for information, never as a dependency.
7. **Hand editing is supported.** Every field is validated on load; re-saving normalizes to the canonical form.

## 4. Versioning

A new key arrives as a new version, optional, and is written only when set, so files that do not use it keep their old version and their old bytes.
A version is retired only by raising the oldest version a reader accepts, never silently. What each version added is in its kind's header
(the top of the header file named in the table).

## 5. Determinism and hashing

Render-only content (props, node labels and layers, appearance sets, an asset's `layer`) is out of `config_hash` and every physics digest and snapshot.
A scene pins its world by the world hash (`world.hash`), the hash of the world's canonical text.

## 6. Compatibility with other programs

Programs that read these files through the library keep to the C ABI `spade.library/1` (`docs/design/core/plans/2026-11-17-spade-library-json-contract.md`).

## 7. Change log

- 2026-12-01: first version: the table, conventions and rules above, with six example files checked by `tests/test_format_doc.cpp`.
