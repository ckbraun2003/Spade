#pragma once
// scene/scene_edit.hpp -- the group operations of the scene (A2 of the builder spec; Test/Docs' bars C19, C21-C23, C26, C28-C30). Each is PURE on the description: it takes a
// scene and returns the changed one, never touching its input, and a refusal changes nothing (the input is the scene still). Each result is validated through
// validate_scene(), so a name taken, a world name colliding with a top-level asset, a bad pose and the rest are refused by the one validator, by dotted path.
//
// PLACING COPIES. add_group and add_generated_group read the library once, at placing time, and copy what they find into the scene (a member is a full asset block with its
// own collider and visual, plus the library id it came from and that entry's hash at that moment, informational). Nothing after them needs a library: compose reads none,
// reset_member restores a stored pose, regenerate_group re-uses the copies already in the group.
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "core/error.hpp"
#include "scene/library_set.hpp"
#include "scene/scene_file.hpp"

namespace spade::scene {

// Places the library group entry `entry_id` ("<root>:group.<name>") in the scene as a group named `name` at `pose`: the group's members are copied in member order with
// their RELATIVE poses (each from its object entry), its start points come with them, and the record carries the group's own source id and hash and each member's.
// Refused (the scene unchanged): an id that is not found or not a group, a member that cannot be resolved (the library's own refusal, with its field), and whatever
// validate_scene() refuses of the result: `name` taken by a group, an asset or a vehicle, a "<name>/<member>" that is already a top-level asset's name.
[[nodiscard]] Result<SceneDesc> add_group(const SceneDesc& scene, const LibrarySet& set, std::string_view entry_id, std::string_view name, const SdfPose& pose);

// Runs the generator `generator` (scene/group_generators.hpp) and places what it makes as a group named `name` at `pose`, with the generator record on the group so its
// parameters can be changed later (regenerate_group). The members' objects come from `set`. The group's source is the library's starter entry of the generator's name
// ("<root>:group.<generator>", the root the members come from) when the library has one, else empty. Refused as the generator refuses (by name, "ring radius: ...").
[[nodiscard]] Result<SceneDesc> add_generated_group(const SceneDesc& scene, const LibrarySet& set, const SceneGeneratorRef& generator, std::string_view name,
                                                    const SdfPose& pose);

// Sets the group's own pose. One write: no member changes, and no member gains a source_pose.
[[nodiscard]] Result<SceneDesc> move_group(const SceneDesc& scene, std::string_view group, const SdfPose& pose);

// Sets a member's pose (relative to the group). The first time it differs from the pose the member was placed with, that pose is kept as `source_pose` (the member is
// "edited"); a later edit keeps the ORIGINAL; setting it back to exactly the placed pose removes the key.
[[nodiscard]] Result<SceneDesc> set_member_pose(const SceneDesc& scene, std::string_view group, std::string_view member, const SdfPose& pose);

// Restores an edited member to the pose it was placed with (no library access); a member that is not edited is left as it is.
[[nodiscard]] Result<SceneDesc> reset_member(const SceneDesc& scene, std::string_view group, std::string_view member);

// What ungroup() drops: the group's source and hash, its generator, the source_pose of each edited member (by member name), and its start points.
struct UngroupReport {
    std::string group{};
    std::string source{};
    std::string source_hash{};
    std::optional<SceneGeneratorRef> generator{};
    std::vector<std::pair<std::string, SdfPose>> edited_members{};  // member name, the pose it was placed with
    std::vector<SceneSpawn> spawns{};
};
struct UngroupResult {
    SceneDesc scene{};
    UngroupReport dropped{};
};

// Dissolves a group: its members become top-level assets named "<group>/<member>" at their composed poses (compose_group_pose), appended to the assets in member order,
// each keeping its collider, visual, layer, source and source_hash; the group record goes. A lossy, explicit step: what is lost is returned.
[[nodiscard]] Result<UngroupResult> ungroup(const SceneDesc& scene, std::string_view group);

// Changes the parameters of a group that a generator made: its members and start points are rewritten to what the generator gives for `parameters` (the same name), and
// the record's parameters with them; the group's name, pose and source stay. Refused, the scene unchanged: a group with no generator; another generator's name;
// bad parameters (the generator's own refusal, by name); and ANY edited member (a member with a source_pose), naming the group and listing every edited member, because
// a regenerate would lose the edit: reset the members or ungroup first.
[[nodiscard]] Result<SceneDesc> regenerate_group(const SceneDesc& scene, std::string_view group, const SceneGeneratorRef& parameters);

}  // namespace spade::scene
