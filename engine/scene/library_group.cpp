#include "scene/library_group.hpp"

#include <algorithm>
#include <string>
#include <utility>

#include "scene/library_query.hpp"

namespace spade::scene {
namespace {

[[nodiscard]] LibraryRefusal refused(std::string code, std::string message, std::string field, std::string id, std::string root = {}) {
    LibraryRefusal r;
    r.code = std::move(code);
    r.message = std::move(message);
    r.field = std::move(field);
    r.id = std::move(id);
    r.root = std::move(root);
    return r;
}

[[nodiscard]] const SetRoot* find_root(const LibrarySet& set, std::string_view name) {
    for (const SetRoot& r : set.roots) {
        if (r.name == name) return &r;
    }
    return nullptr;
}

}  // namespace

LibraryResult<ResolvedGroup> resolve_group(const LibrarySet& set, const GroupFile& group, std::string_view home_root) {
    const SetRoot* home = home_root.empty() ? nullptr : find_root(set, home_root);
    ResolvedGroup out;
    out.group = group;
    out.objects.reserve(group.members.size());
    for (std::size_t i = 0; i < group.members.size(); ++i) {
        const std::string& id = group.members[i].object;
        const std::string field = "group.members[" + std::to_string(i) + "].object";

        const LibraryResult<FindResult> found = find_entry(set, id, {});
        if (!found) {
            LibraryRefusal r = found.error();
            r.field = field;
            if (r.id.empty()) r.id = id;
            return std::unexpected(std::move(r));
        }
        const SetEntry& entry = *found->entry;

        // A group in a root may name that root and the roots it depends on, as an index entry's `requires` may.
        if (home != nullptr && entry.root != home->name &&
            std::find(home->depends.begin(), home->depends.end(), entry.root) == home->depends.end()) {
            return std::unexpected(refused("foreign_root_reference",
                                           "'" + id + "' names the root '" + entry.root + "', which '" + home->name + "' does not depend on", field, id,
                                           entry.root));
        }
        if (entry.kind != "object") {
            return std::unexpected(refused("invalid_entry", "'" + id + "' is a " + entry.kind + " entry, not an object: a group places objects", field, id,
                                           entry.root));
        }
        if (entry.file.empty()) {
            return std::unexpected(refused("invalid_entry", "'" + id + "' has no file to read", field, id, entry.root));
        }
        Result<ObjectFile> object = load_object_file(entry.file);
        if (!object) {
            LibraryRefusal r = refused("invalid_entry", object.error().context, field, id, entry.root);
            r.path = entry.file.generic_string();
            return std::unexpected(std::move(r));
        }
        out.objects.push_back(std::move(*object));
    }
    return out;
}

LibraryResult<ResolvedGroup> resolve_group_entry(const LibrarySet& set, std::string_view id) {
    const LibraryResult<FindResult> found = find_entry(set, id, {});
    if (!found) return std::unexpected(found.error());
    const SetEntry& entry = *found->entry;
    if (entry.kind != "group") {
        return std::unexpected(refused("invalid_entry", "'" + std::string(id) + "' is not a group entry", {}, std::string(id), entry.root));
    }
    if (entry.file.empty()) {
        return std::unexpected(refused("invalid_entry", "'" + std::string(id) + "' has no file to read", {}, std::string(id), entry.root));
    }
    const Result<GroupFile> group = load_group_file(entry.file);
    if (!group) {
        LibraryRefusal r = refused("invalid_entry", group.error().context, {}, std::string(id), entry.root);
        r.path = entry.file.generic_string();
        return std::unexpected(std::move(r));
    }
    return resolve_group(set, *group, entry.root);
}

}  // namespace spade::scene
