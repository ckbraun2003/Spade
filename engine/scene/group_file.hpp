// ---------------------------------------------------------------------------
// scene/group_file.hpp -- the group file: a named set of library objects with RELATIVE poses (a gate corridor, a slalom, a wall course), the unit a track
// is built from (spade::scene). Builder spec, Core's section 1.5.
//
// THE TEXT, top-level keys in this order:
//   group_version: 1
//   group:
//     name:     the group's own name (the scene gives its placement a name of its own)
//     members:  [{name, object: "<root>:<local id>", pose}] -- at least one; each pose is RELATIVE to the group
//     spawns:   OPTIONAL, written only when not empty: [{name, pose}] -- start points, relative to the group; a spawn's scale is 1
//
// Properties, the object file's: canonical text (a pure function of the GroupFile, floats at 9 significant digits so every value survives text and back
// bit for bit), ONE validator (the reader calls it after parsing, the writer before emitting), a version gate (schema_mismatch, read first) and unknown,
// missing and duplicate keys refused at every level, each with its dotted path and line.
//
// A member NAMES an object by its library id; the file holds no object. Whether each id resolves, and to an object (not a model), is the library's to
// check (scene/library_set.hpp, resolve_group): this file has no library. Names never contain '/', because a placed member is "<group>/<member>".
// ---------------------------------------------------------------------------
#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "core/error.hpp"
#include "world/builder.hpp"  // SdfPose

namespace spade::scene {

inline constexpr uint32_t kGroupFileVersion = 1;

struct GroupMember {
    std::string name{};
    std::string object{};  // "<root>:<local id>", as the library spells it
    SdfPose pose{};        // relative to the group
};

struct GroupSpawn {
    std::string name{};
    SdfPose pose{};  // relative to the group; scale 1
};

struct GroupFile {
    std::string name{};
    std::vector<GroupMember> members{};
    std::vector<GroupSpawn> spawns{};
};

// The one validator. invalid_argument naming the first violation: the group's name (non-empty, no '/'); at least one member; each member's name
// (non-empty, no '/', unique), object id ("<root>:<local>", both parts non-empty) and pose (finite, scale > 0, unit orientation); each spawn's name
// (non-empty, no '/', unique among spawns) and pose (as a member's, scale exactly 1). Each message carries the dotted path ("group.members[1].pose").
[[nodiscard]] Result<void> validate_group_file(const GroupFile& file);

// GroupFile -> canonical text. Validates first.
[[nodiscard]] Result<std::string> group_to_yaml(const GroupFile& file);

// Text -> GroupFile. schema_mismatch for a group_version this build does not read; invalid_argument for everything else, with the dotted path and the
// line and column.
[[nodiscard]] Result<GroupFile> group_from_yaml(std::string_view text);

// Reads `path` and runs group_from_yaml(). io_error when it cannot be read; a parse diagnostic comes back prefixed with the path.
[[nodiscard]] Result<GroupFile> load_group_file(const std::filesystem::path& path);

}  // namespace spade::scene
