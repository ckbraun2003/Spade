// ---------------------------------------------------------------------------
// scene/library_group.hpp -- a group file's members resolved against an opened library set (spade::scene). A1 of the builder spec.
//
// A group file NAMES its objects by library id (scene/group_file.hpp); placing it needs those objects' files. resolve_group() loads them all, in member
// order, and refuses the first member that cannot be placed, naming its path. ALL OR NOTHING: nothing is returned in part. The scene-side placing
// (add_group, which copies the objects into a scene under one group record) is scene v7's and builds on this.
//
// Refusals (LibraryRefusal, `field` = "group.members[<i>].object" and `id` = the member's id):
//   root_not_loaded, entry_not_found, store_file_missing   as find_entry()
//   invalid_entry            the entry is not an object (a drone, a part, a world, a group)
//   foreign_root_reference   the member's root is neither `home_root` nor one it depends on (only checked when `home_root` is given: a group in the
//                            root `tracks` may name `tracks:` and its dependencies, as an index entry's `requires` may)
//   io_error / invalid_entry the object file does not load (the loader's text in `message`)
// ---------------------------------------------------------------------------
#pragma once

#include <string_view>
#include <vector>

#include "scene/group_file.hpp"
#include "scene/library_set.hpp"
#include "scene/object_file.hpp"

namespace spade::scene {

struct ResolvedGroup {
    GroupFile group{};
    std::vector<ObjectFile> objects{};  // parallel to group.members
};

[[nodiscard]] LibraryResult<ResolvedGroup> resolve_group(const LibrarySet& set, const GroupFile& group, std::string_view home_root = {});

// A group ENTRY by full id ("tracks:group.pair"): found, its file loaded, then resolved with the entry's own root as home. Refused as find_entry()
// does, `invalid_entry` for an entry that is not a group, and the group file's own refusal (invalid_entry, its text in `message`).
[[nodiscard]] LibraryResult<ResolvedGroup> resolve_group_entry(const LibrarySet& set, std::string_view id);

}  // namespace spade::scene
