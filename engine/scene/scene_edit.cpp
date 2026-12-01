// scene_edit.cpp -- the group operations of the scene (see scene_edit.hpp). Each works on a copy and validates it, so a refusal changes nothing.

#include "scene/scene_edit.hpp"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "scene/compose.hpp"  // compose_group_pose
#include "scene/group_generators.hpp"
#include "scene/library_group.hpp"
#include "scene/library_query.hpp"
#include "scene/object_file.hpp"  // add_object

namespace spade::scene {
namespace {

[[nodiscard]] Error invalid(std::string context) { return Error{Code::invalid_argument, std::move(context)}; }

[[nodiscard]] Error from_library(const LibraryRefusal& r) {
    std::string text = r.code + ": " + r.message;
    if (!r.id.empty() && r.message.find(r.id) == std::string::npos) text += " (" + r.id + ")";
    if (!r.field.empty()) text += " [" + r.field + "]";
    return invalid(std::move(text));
}

[[nodiscard]] Result<SceneDesc> finish(SceneDesc&& next) {
    if (Result<void> r = validate_scene(next); !r) return std::unexpected(r.error());
    return std::move(next);
}

[[nodiscard]] SceneGroup* find_group(SceneDesc& scene, std::string_view name) {
    for (SceneGroup& g : scene.groups) {
        if (g.name == name) return &g;
    }
    return nullptr;
}

[[nodiscard]] Error no_such_group(std::string_view name) { return invalid("there is no group '" + std::string(name) + "' in the scene"); }

[[nodiscard]] SceneAsset* find_member(SceneGroup& group, std::string_view name) {
    for (SceneAsset& m : group.members) {
        if (m.name == name) return &m;
    }
    return nullptr;
}

[[nodiscard]] Error no_such_member(const SceneGroup& group, std::string_view name) {
    return invalid("group '" + group.name + "' has no member '" + std::string(name) + "'");
}

[[nodiscard]] bool same_pose(const SdfPose& a, const SdfPose& b) { return a.position == b.position && a.rotation == b.rotation && a.scale == b.scale; }

// The hash of the library entry `id`, as find_entry() reports it.
[[nodiscard]] Result<std::string> hash_of(const LibrarySet& set, std::string_view id) {
    const LibraryResult<FindResult> found = find_entry(set, id, {});
    if (!found) return std::unexpected(from_library(found.error()));
    return found->hash;
}

// Places `file` (a group file's members and start points, already generated or read) as a group of the scene. Members come from the library through
// resolve_group(); their materials are merged into the scene's as add_object() merges them.
[[nodiscard]] Result<SceneDesc> place_group(const SceneDesc& scene, const LibrarySet& set, std::string_view name, const SdfPose& pose, const GroupFile& file,
                                            std::string source, std::string source_hash, std::optional<SceneGeneratorRef> generator) {
    for (const SceneGroup& g : scene.groups) {
        if (g.name == name) return std::unexpected(invalid("the group name '" + std::string(name) + "' is taken by a group in the scene"));
    }
    const LibraryResult<ResolvedGroup> resolved = resolve_group(set, file);
    if (!resolved) return std::unexpected(from_library(resolved.error()));

    SceneDesc next = scene;
    SceneGroup group;
    group.name = std::string(name);
    group.pose = pose;
    group.source = std::move(source);
    group.source_hash = std::move(source_hash);
    group.generator = std::move(generator);
    for (std::size_t i = 0; i < file.members.size(); ++i) {
        // add_object() merges the object's materials into `next` and checks the asset; the asset is then taken into the group under the member's name.
        const std::string temp = "\x01member" + std::to_string(i);
        if (Result<void> r = add_object(next, resolved->objects[i], temp, file.members[i].pose); !r) {
            return std::unexpected(invalid("member '" + file.members[i].name + "': " + r.error().context));
        }
        SceneAsset member = std::move(next.assets.back());
        next.assets.pop_back();
        member.name = file.members[i].name;
        member.pose = file.members[i].pose;
        member.source = file.members[i].object;
        const Result<std::string> hash = hash_of(set, file.members[i].object);
        if (!hash) return std::unexpected(hash.error());
        member.source_hash = *hash;
        group.members.push_back(std::move(member));
    }
    for (const GroupSpawn& s : file.spawns) {
        SceneSpawn spawn;
        spawn.name = s.name;
        spawn.pose = s.pose;
        group.spawns.push_back(std::move(spawn));
    }
    next.groups.push_back(std::move(group));
    return finish(std::move(next));
}

}  // namespace

Result<SceneDesc> add_group(const SceneDesc& scene, const LibrarySet& set, std::string_view entry_id, std::string_view name, const SdfPose& pose) {
    const LibraryResult<FindResult> found = find_entry(set, entry_id, {});
    if (!found) return std::unexpected(from_library(found.error()));
    const LibraryResult<ResolvedGroup> resolved = resolve_group_entry(set, entry_id);
    if (!resolved) return std::unexpected(from_library(resolved.error()));
    return place_group(scene, set, name, pose, resolved->group, found->entry->id, found->hash, std::nullopt);
}

Result<SceneDesc> add_generated_group(const SceneDesc& scene, const LibrarySet& set, const SceneGeneratorRef& generator, std::string_view name, const SdfPose& pose) {
    const Result<GroupFile> made = make_generated(generator);
    if (!made) return std::unexpected(made.error());
    // The starter entry of the generator's name, in the root its first member comes from, is the group's source.
    std::string source, source_hash;
    const std::string& first = made->members.front().object;
    const std::size_t colon = first.find(':');
    if (colon != std::string::npos) {
        const std::string starter = first.substr(0, colon) + ":group." + generator.name;
        const LibraryResult<FindResult> found = find_entry(set, starter, {});
        if (found && found->entry->kind == "group") {
            source = found->entry->id;
            source_hash = found->hash;
        }
    }
    return place_group(scene, set, name, pose, *made, std::move(source), std::move(source_hash), generator);
}

Result<SceneDesc> move_group(const SceneDesc& scene, std::string_view group, const SdfPose& pose) {
    SceneDesc next = scene;
    SceneGroup* g = find_group(next, group);
    if (g == nullptr) return std::unexpected(no_such_group(group));
    g->pose = pose;
    return finish(std::move(next));
}

Result<SceneDesc> set_member_pose(const SceneDesc& scene, std::string_view group, std::string_view member, const SdfPose& pose) {
    SceneDesc next = scene;
    SceneGroup* g = find_group(next, group);
    if (g == nullptr) return std::unexpected(no_such_group(group));
    SceneAsset* m = find_member(*g, member);
    if (m == nullptr) return std::unexpected(no_such_member(*g, member));
    if (!m->source_pose && !same_pose(m->pose, pose)) m->source_pose = m->pose;  // the first edit keeps the pose it was placed with
    m->pose = pose;
    if (m->source_pose && same_pose(*m->source_pose, m->pose)) m->source_pose.reset();  // back to the placed pose: no longer edited
    return finish(std::move(next));
}

Result<SceneDesc> reset_member(const SceneDesc& scene, std::string_view group, std::string_view member) {
    SceneDesc next = scene;
    SceneGroup* g = find_group(next, group);
    if (g == nullptr) return std::unexpected(no_such_group(group));
    SceneAsset* m = find_member(*g, member);
    if (m == nullptr) return std::unexpected(no_such_member(*g, member));
    if (m->source_pose) {
        m->pose = *m->source_pose;
        m->source_pose.reset();
    }
    return finish(std::move(next));
}

Result<UngroupResult> ungroup(const SceneDesc& scene, std::string_view group) {
    SceneDesc next = scene;
    std::size_t index = next.groups.size();
    for (std::size_t i = 0; i < next.groups.size(); ++i) {
        if (next.groups[i].name == group) index = i;
    }
    if (index == next.groups.size()) return std::unexpected(no_such_group(group));
    const SceneGroup g = next.groups[index];

    UngroupResult out;
    out.dropped.group = g.name;
    out.dropped.source = g.source;
    out.dropped.source_hash = g.source_hash;
    out.dropped.generator = g.generator;
    out.dropped.spawns = g.spawns;
    for (const SceneAsset& m : g.members) {
        if (m.source_pose) out.dropped.edited_members.emplace_back(m.name, *m.source_pose);
        SceneAsset asset = m;
        asset.name = g.name + "/" + m.name;
        asset.pose = compose_group_pose(g.pose, m.pose);
        asset.source_pose.reset();
        next.assets.push_back(std::move(asset));
    }
    next.groups.erase(next.groups.begin() + static_cast<std::ptrdiff_t>(index));
    Result<SceneDesc> done = finish(std::move(next));
    if (!done) return std::unexpected(done.error());
    out.scene = std::move(*done);
    return out;
}

Result<SceneDesc> regenerate_group(const SceneDesc& scene, std::string_view group, const SceneGeneratorRef& parameters) {
    SceneDesc next = scene;
    SceneGroup* g = find_group(next, group);
    if (g == nullptr) return std::unexpected(no_such_group(group));
    if (!g->generator) return std::unexpected(invalid("group '" + g->name + "' was not made by a generator: there is nothing to regenerate"));
    if (g->generator->name != parameters.name) {
        return std::unexpected(invalid("group '" + g->name + "' was made by the generator '" + g->generator->name + "', not '" + parameters.name + "'"));
    }
    std::string edited;
    for (const SceneAsset& m : g->members) {
        if (m.source_pose) edited += (edited.empty() ? "" : ", ") + m.name;
    }
    if (!edited.empty()) {
        return std::unexpected(invalid("group '" + g->name + "' has edited members: " + edited +
                                       "; regenerating would lose the edits: reset them (reset_member) or ungroup first"));
    }
    const Result<GroupFile> fresh = make_generated(parameters);
    if (!fresh) return std::unexpected(fresh.error());

    // The members are the generator's, each a copy of an existing member of the same object (the group already holds the copies: no library is read).
    std::vector<SceneAsset> members;
    for (const GroupMember& m : fresh->members) {
        const auto template_of = std::find_if(g->members.begin(), g->members.end(), [&](const SceneAsset& a) { return a.source == m.object; });
        if (template_of == g->members.end()) {
            return std::unexpected(invalid("group '" + g->name + "' holds no copy of '" + m.object + "' to regenerate from"));
        }
        SceneAsset a = *template_of;
        a.name = m.name;
        a.pose = m.pose;
        a.source_pose.reset();
        members.push_back(std::move(a));
    }
    g->members = std::move(members);
    g->spawns.clear();
    for (const GroupSpawn& s : fresh->spawns) {
        SceneSpawn spawn;
        spawn.name = s.name;
        spawn.pose = s.pose;
        g->spawns.push_back(std::move(spawn));
    }
    g->generator = parameters;
    return finish(std::move(next));
}

}  // namespace spade::scene
