#pragma once

// ---------------------------------------------------------------------------
// The versioned YAML world file (engine design D7, spec section 8 "Worlds &
// the file format").
//
// A world file is the SERIALIZED FORM OF A WorldDesc -- the WorldBuilder's
// product, not its call sequence. The builder compiles a fluent authoring
// chain into a flat postfix SDF program plus a transform table; this format
// writes exactly that, so a file is an image of what the engine will actually
// evaluate rather than a recipe someone has to re-derive.
//
// THE TWO PROPERTIES THAT MAKE IT USABLE AS AN ENGINE ARTIFACT
//
//   1. BIT-EXACT. Every float is written with 9 significant digits, which is
//      exactly what an IEEE-754 binary32 needs to survive a decimal round trip
//      (FLT_DECIMAL_DIG). A world saved and reloaded is the SAME world down to
//      the last bit of every parameter -- which is what lets the determinism
//      corpus (tests/golden/scenarios/*.scenario.yaml) be pinned against
//      worlds that live in files instead of in C++.
//
//      That claim is only worth as much as its weakest conversion, so both
//      directions avoid the standard library's LOCALE-SENSITIVE text paths:
//      emission goes through std::to_chars, parsing through std::from_chars,
//      and yaml-cpp's own as<float>() (iostream-shaped, hence locale-shaped)
//      is never used. See the long note in world_file.cpp.
//
//   2. ONE VALIDATION. Loading is parse -> validate_world_desc() -> WorldDesc,
//      calling the SAME function WorldBuilder::build() calls. There is no
//      second, file-specific notion of a valid world that could drift from the
//      builder's.
//
// On top of that shared validation the loader enforces what only a text format
// can get wrong: the schema version, unknown keys (an error at every level --
// a v1 reader must never silently drop a field a later version added),
// missing keys, duplicate keys, malformed numbers, and out-of-range indices.
//
// DIAGNOSTICS, precisely. Every error raised by the PARSE LAYER -- the checks
// listed above, the ones that are about the document -- carries the offending
// node's YAML line and column. Errors raised by the SHARED VALIDATION do not,
// and deliberately so: validate_world_desc() sees a WorldDesc, which has no
// idea it came from a file, and giving it one would be exactly the
// file-specific validation path property 2 exists to prevent. Those errors
// name the offending FIELD instead ("duplicate spawn point name 'start'").
// load_world_file() prefixes the file path to both kinds.
//
// NO EXCEPTIONS ESCAPE. yaml-cpp reports parse failures by throwing; those are
// caught at the boundary and returned as Error, like every other Spade API.
// ---------------------------------------------------------------------------

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

#include "core/error.hpp"
#include "world/builder.hpp"

namespace spade {

// The highest schema version this build reads and writes. A file carrying a
// version this build does not read at all (below kWorldFileMinReadVersion or
// above this) is rejected rather than guessed at: version gating IS the upgrade
// path, which is precisely why unknown keys are an error.
//
// VERSION 3 IS VERSION 2 PLUS OPTIONAL KEYS (L85 SP-2; the same pattern as the
// scene file's v6): today only `anchor`, the world's geodetic anchor, and the
// module API's planned keys (required module set, regions, objects) join it the
// same way. The WRITER WRITES THE LOWEST VERSION THAT HOLDS THE WORLD: a world
// with no v3 content is written as version 2, byte for byte as before, and a
// world with an anchor as version 3. A build that reads only version 2 refuses a
// version-3 file as schema_mismatch ("upgrade"), never by dropping its anchor.
//
// VERSION 4 IS VERSION 3 PLUS TWO MORE OPTIONAL KEYS (docs/design/core/2026-11-20-world-file-v4-design.md): the camera capacities
// (`capacities.cameras`, `camera_pixels`, `keypoint_groups`, `keypoints_per_group`, each written only when non-zero) and `sdf.node_labels` (a uint16
// object label a node, written only when any is non-zero). A world with neither is written exactly as before, at version 2 or 3; an older build refuses a
// version-4 file as schema_mismatch, never by dropping its cameras or labels.
//
// VERSION 5 IS VERSION 4 PLUS THREE MORE OPTIONAL KEYS (H1b, O168): a prop's render `layer` (an integer 1..31; unset, the key left out, is a prop on no layer, drawn
// whatever the render call's layer mask says; 0 is the ground grid's layer and is refused) and a material's `pattern:` mapping (a procedural surface by world position:
// kind checker | stripes | asphalt | grass, colour_a, colour_b, and the optional scale_m, contrast, seed, axis) and `sdf.node_layers` (one uint8 per SDF node, parallel to `nodes`
// like node_labels: 0 is no layer, 1..31 puts the node's whole subtree on that layer; only the root, or a node with nothing but plain unions above it, may be layered, so
// a layer never hides part of what a subtract, an intersect or a smooth_union works on; render-only, in no hash or digest). All three are written only when set, so the writer's rule keeps
// every world that has none of them at version 2, 3 or 4, byte for byte, version line included. A version-4 document with any of the keys is refused naming it.
//
// VERSION 6 IS VERSION 5 PLUS TWO MORE OPTIONAL ADDITIONS (realistic materials, TD bars MK1-MK3, MD1): a material's `pbr: {metallic, roughness}` (PBR-lite, both keys
// required: metallic 0..1, roughness 0.04..1) and a fifth `pattern` kind, `carbon` (a 2/2 twill by world position; uses colour_a, colour_b and scale_m, the tow width;
// contrast, seed and axis do not apply to it and are refused). Both are render-only and written only when used, so every world with neither keeps the version it has,
// byte for byte. A version-5 document with `pbr` or kind `carbon` is refused naming it and its schema.
inline constexpr uint32_t kWorldFileVersion = 6;

// The version a world with no version-3 content is written as, and the one the
// diagnostics for shapes common to versions 2 and 3 name.
inline constexpr uint32_t kWorldFileBaseVersion = 2;

// The oldest schema version this build still READS, via an upgrade path: a
// `world_version: 1` file loads successfully and its WorldDesc gains schema
// v2's three new sections at their defaults (one default material, default
// lighting, no props) -- see world_file.cpp's parse_world(). This build never
// WRITES version 1 again; kWorldFileVersion above is the only version
// world_to_yaml() ever produces.
inline constexpr uint32_t kWorldFileMinReadVersion = 1;

// Serializes a VALIDATED world to canonical schema-v2 YAML text (LF line
// endings). Fails with the validation error if `world` is not valid --
// nothing invalid is ever written -- and with invalid_argument if the world
// holds something schema v2 cannot represent.
//
// CANONICAL means the text is a pure function of the WorldDesc: fixed key
// order, fixed float spelling, fixed comment blocks. world_to_yaml(
// *world_from_yaml(t)) == t for any t this function produced.
[[nodiscard]] Result<std::string> world_to_yaml(const WorldDesc& world);

// Parses schema-v1-or-v2 YAML text (see kWorldFileMinReadVersion) and returns
// the validated world. Diagnostics do NOT carry a file path (there is no file
// here -- load_world_file() adds it).
//
// Codes: schema_mismatch when the file states a `world_version` this build
// does not read at all -- the one failure a caller may answer by upgrading
// rather than by editing, so it is distinguishable without matching on a
// string; invalid_argument for every other rejection (malformed YAML, unknown
// or missing or duplicate keys, bad numbers, and everything
// validate_world_desc() rejects); capacity_exceeded for an SDF program past
// kMaxSdfDepth.
[[nodiscard]] Result<WorldDesc> world_from_yaml(std::string_view yaml_text);

// world_to_yaml() + write. Writes bytes verbatim (binary mode: the LF line
// endings in the text are the ones that reach the disk, on every platform).
// Does NOT create parent directories -- creating a tree as a side effect of
// "save this file" is the kind of surprise a tool should ask for explicitly.
[[nodiscard]] Result<void> save_world_file(const WorldDesc& world,
                                           const std::filesystem::path& path);

// Read + world_from_yaml(). io_error if the file cannot be read; otherwise
// world_from_yaml()'s error with the path prefixed.
[[nodiscard]] Result<WorldDesc> load_world_file(const std::filesystem::path& path);

}  // namespace spade
