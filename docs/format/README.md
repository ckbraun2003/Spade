# Spade file formats

The one place that says what each Spade file holds, how it is read and written, and how its version moves. Every example below is a file in
[`examples/`](examples/) that a test loads, validates and re-saves byte for byte (`tests/test_format_doc.cpp`), and the version table is
checked against the `k*Version` constants by the same test, so a changed schema without a changed doc fails the build.

## 1. The files and how they depend on each other

A **scene** names one **world** (path + hash), carries **assets** (placed objects), **models** (drones) and **vehicles**, and may carry **groups**
(v7). The world holds what collides and what is drawn. An **object**, a **model**, a **part** and a **group** are library files: a library root's
index lists them, and placing one copies it into the scene (a scene never needs a library to be understood). A **mesh** sidecar holds a triangle
mesh named by its content hash.

| Kind | Extension | Constant | Version | Reader and writer (one validator each) | Example |
|---|---|---|---|---|---|
| world | `*.world.yaml` | `kWorldFileVersion` | 5 | `engine/world/world_file.hpp` | [bounce_lane.world.yaml](examples/bounce_lane.world.yaml) |
| scene | `*.scene.yaml` | `kSceneFileVersion` | 7 | `engine/scene/scene_file.hpp` | [bounce_lane.scene.yaml](examples/bounce_lane.scene.yaml) |
| object | `*.object.yaml` | `kObjectFileVersion` | 1 | `engine/scene/object_file.hpp` | [box.object.yaml](examples/box.object.yaml) |
| group | `*.group.yaml` | `kGroupFileVersion` | 1 | `engine/scene/group_file.hpp` | [slalom.group.yaml](examples/slalom.group.yaml) |
| project | `<name>.spade-project.yaml` | `kProjectFileVersion` | 1 | `engine/scene/project_file.hpp` (making and opening one: `engine/scene/project.hpp`) | [bounce_lane.spade-project.yaml](examples/bounce_lane.spade-project.yaml) |
| model | `*.model.yaml` | `kModelFileVersion` | 2 | `engine/scene/model_file.hpp` | [crate.model.yaml](examples/crate.model.yaml) |
| part | `*.motor/prop/esc/battery.yaml` | `kPartVersion` | 1 | `engine/scene/part_file.hpp` | (generated; see `assets/library/parts/`) |
| mesh sidecar | `*.spmesh` | `kMeshFileVersion` | 1 | `engine/world/mesh_file.hpp` | (binary) |
| library index (one folder) | `index.yaml` | `kLibraryVersion` | 2 | `engine/scene/library.hpp` | [index.yaml](examples/index.yaml) (hand-written) |
| library root | `library.yaml` + per-kind `index.yaml` (`index_version` 1) | `kLibrarySetVersion` | 3 | `engine/scene/library_set.hpp` | (see `assets/library/library.yaml`) |
| sources | `sources.yaml` | `kSourcesVersion` | 1 | `engine/scene/library_sources.hpp` | (see `assets/library/SOURCES.md`) |
| keymap | `default.keymap.json` (shipped), `keymap.user.json` (a user's: only the bindings that differ) | `kKeymapVersion` | 1 | `engine/editing/keymap.hpp` (the module: load, merge, the canonical writer; the text is read by `engine/editing/keymap_reader.hpp` in the library, or by a host's own reader) | [default.keymap.json](../../engine/editing/default.keymap.json) |

A **keymap** says which input does which editor action: `{"keymap_version": 1, "name": "Mine", "contexts": {"scene": {"throttle_up": ["T"]}}}` rebinds one key and changes nothing else. It is JSON, which is valid YAML 1.2, so one file serves a JSON reader and a YAML reader; its example is the shipped default itself, which `tests/test_keymap.cpp` holds to the canonical text (sorted keys, two spaces) and to its JSON Schema, `engine/editing/keymap.schema.json`. It is not a library or scene file, so it has no `*.yaml` extension and no example in `examples/`.

The writer only ever writes the version in the table or an older one (rule 3); a reader reads back to its kind's oldest version named in its header.

Other versioned files, each read and written by its own module (no example here yet):

| Kind | Constant | Version | Header |
|---|---|---|---|
| analysis case | `kCaseFileVersion` | 2 | `engine/analysis/case.hpp` |
| controls | `kControlsFileVersion` | 1 | `engine/analysis/controls.hpp` |
| live-run save | `kLiveRunSaveVersion` | 3 | `engine/analysis/live_run.hpp` |
| airflow grid blob | `kGridBlobVersion` | 1 | `engine/physics/airflow/grid_io.hpp` |
| model sources | `kModelSourcesVersion` | 1 | `engine/scene/model_sources.hpp` |
| state snapshot | `kSnapshotVersion` | 3 | `engine/state/snapshot.hpp` |
| scenario | `kScenarioFileVersion` | 1 | `engine/testing/scenario_file.hpp` |

The two tables are the version tables the test checks: it scans the `engine/` headers for every `k...Version` constant, so a constant added anywhere must be added here in the same commit (the test names it). A kind's oldest readable version, the world's base version and two internal layout versions are not file versions and are not listed.

**Each kind's keys, types, ranges and defaults are in its example file**, in the order the writer emits them, with the writer's own comment
blocks. Those comments are part of the canonical text: they are not stripped on re-save.

A **project** is a folder: `<name>.spade-project.yaml`, `library/<root>/` (an own COPY of each library it uses), `scenes/`, `worlds/`, `meshes/` and `exports/`. The project file lists the libraries
in display order (each with an `origin`: what the copy started from, so "differs from the installed library" is a hash comparison of the copy now against `origin.hash`), the scenes, and the
scene to open first. `origin.hash` is `sha256:` over one `<path> TAB <file sha256>` line per file, CRLF folded in text files, so it ignores modified times and the folder's place
(`library_folder_hash`, `engine/scene/project.hpp`). Every path in the file is relative to the project folder, so the folder can be moved or zipped.

## 2. Conventions

- **Units** SI: metres, kilograms, seconds, radians (volts, amperes, ohms, henries where a model has a propulsion chain).
- **Frame** right-handed, Y-up. Quaternions are `[w, x, y, z]`. A library model file is written in the library's design frame, +X forward, +Y left, +Z up; compile (`engine/scene/library_compile.cpp`) converts it to the engine's AirframeSpec frame, +X forward, +Y up, +Z right.
- **Floats** are written with 9 significant digits, doubles with the fewest that read back; a value survives load and save bit for bit (-0 included).
- **Text** UTF-8 with LF line ends; CRLF is read as LF.
- **Paths** a library index, a group or a project file names are relative to that file's folder, with forward slashes, no `..` and no `:`. A scene's `world.file` is relative to the scene's folder and may go up (`..`) inside the library root at compose (the A3 root rule). Names that differ only in case are one name (Windows).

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
The world hash (`world_hash`) covers the world's canonical text, a layer included, by design: two worlds that differ only in a layer hash differently and step identically. A scene pins its world by that hash (`world.hash`).

## 6. Compatibility with other programs

Programs that read these files through the library keep to the C ABI `spade.library/1` (`docs/design/core/plans/2026-11-17-spade-library-json-contract.md`).

## 7. Change log

- 2026-12-01: first version: the table, conventions and rules above, with six example files checked by `tests/test_format_doc.cpp`.
