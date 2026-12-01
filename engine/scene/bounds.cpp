// bounds.cpp -- the box of a library entry (see bounds.hpp). + - * / and sqrt only, no libm, no clock: the box of a collider is sdf_bounds()'s (world/sdf.hpp), a turned
// member's is the box of its 8 corners moved in double and rounded outward.

#include "scene/bounds.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "scene/group_generators.hpp"
#include "scene/library_query.hpp"
#include "vehicles/model_part.hpp"
#include "vehicles/model_type.hpp"

namespace spade::scene {
namespace {

[[nodiscard]] LibraryRefusal refused(std::string code, std::string message, std::string id, std::string root = {}) {
    LibraryRefusal r;
    r.code = std::move(code);
    r.message = std::move(message);
    r.id = std::move(id);
    r.root = std::move(root);
    return r;
}

[[nodiscard]] float round_down(double v) {
    const float f = static_cast<float>(v);
    return static_cast<double>(f) > v ? std::nextafter(f, -std::numeric_limits<float>::infinity()) : f;
}

[[nodiscard]] float round_up(double v) {
    const float f = static_cast<float>(v);
    return static_cast<double>(f) < v ? std::nextafter(f, std::numeric_limits<float>::infinity()) : f;
}

void unite(std::optional<Aabb>& into, const Aabb& box) {
    if (!into) {
        into = box;
        return;
    }
    into->min = glm::min(into->min, box.min);
    into->max = glm::max(into->max, box.max);
}

// sdf_bounds() has one code for every refusal; an unbounded solid is the one a caller tells apart, so it gets its own.
[[nodiscard]] std::string refusal_code(const std::string& text) { return text.find("unbounded") != std::string::npos ? "unbounded" : "invalid_entry"; }

[[nodiscard]] LibraryResult<BoundsAnswer> answer_of_object(const ObjectFile& object, const std::string& id, const std::string& root) {
    const Result<std::optional<Aabb>> box = object_bounds(object);
    if (!box) return std::unexpected(refused(refusal_code(box.error().context), "'" + id + "': " + box.error().context, id, root));
    BoundsAnswer out;
    out.box = *box;
    if (!box->has_value()) {
        out.warnings.push_back(refused("no_bounds", "'" + id + "' has no collider, so no box is known (a visual-only object: the mesh box is not read yet)", id, root));
    }
    return out;
}

[[nodiscard]] LibraryResult<BoundsAnswer> answer_of_group(const ResolvedGroup& group, const std::string& id, const std::string& root) {
    const Result<GroupBox> box = group_bounds(group);
    if (!box) return std::unexpected(refused(refusal_code(box.error().context), "'" + id + "': " + box.error().context, id, root));
    BoundsAnswer out;
    out.box = box->box;
    if (!box->box) {
        out.warnings.push_back(refused("no_bounds", "no member of '" + id + "' has a box, so none is known", id, root));
    } else if (!box->skipped.empty()) {
        std::string names;
        for (const std::string& name : box->skipped) names += (names.empty() ? "'" : ", '") + name + "'";
        out.warnings.push_back(refused("bounds_partial", "the box of '" + id + "' leaves out the members with no box: " + names, id, root));
    }
    return out;
}

}  // namespace

Aabb transformed_box(const Aabb& box, const SdfPose& pose) {
    const glm::dquat q = glm::normalize(glm::dquat(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z));
    const glm::dvec3 at(pose.position);
    const double scale = static_cast<double>(pose.scale);
    glm::dvec3 lo(std::numeric_limits<double>::infinity()), hi(-std::numeric_limits<double>::infinity());
    for (int c = 0; c < 8; ++c) {
        const glm::dvec3 corner((c & 1) ? box.max.x : box.min.x, (c & 2) ? box.max.y : box.min.y, (c & 4) ? box.max.z : box.min.z);
        const glm::dvec3 p = at + q * (scale * corner);
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
    }
    Aabb out;
    out.min = glm::vec3(round_down(lo.x), round_down(lo.y), round_down(lo.z));
    out.max = glm::vec3(round_up(hi.x), round_up(hi.y), round_up(hi.z));
    return out;
}

Result<std::optional<Aabb>> collider_bounds(const SdfProgram& collider) {
    if (collider.nodes.empty()) return std::optional<Aabb>{};
    const Result<Aabb> box = sdf_bounds(collider);
    if (!box) return std::unexpected(box.error());
    return std::optional<Aabb>{*box};
}

Result<std::optional<Aabb>> object_bounds(const ObjectFile& object) { return collider_bounds(object.object.collider); }

Result<std::optional<Aabb>> model_bounds(const vehicles::ModelType& model) {
    std::optional<Aabb> out;
    for (const vehicles::PartDesc& part : model.parts) {
        const Result<Aabb> own = vehicles::part_bounds(part);
        if (!own) return std::unexpected(Error{own.error().code, own.error().context});  // part_bounds names the part ("part 'arm': ...")
        SdfPose mount;
        mount.position = part.mount_pos;
        mount.rotation = part.mount_orient;
        unite(out, transformed_box(*own, mount));
    }
    return out;
}

Result<GroupBox> group_bounds(const ResolvedGroup& group) {
    GroupBox out;
    for (std::size_t i = 0; i < group.group.members.size(); ++i) {
        const GroupMember& member = group.group.members[i];
        const Result<std::optional<Aabb>> own = object_bounds(group.objects[i]);
        if (!own) return std::unexpected(Error{own.error().code, "member '" + member.name + "': " + own.error().context});
        if (!own->has_value()) {
            out.skipped.push_back(member.name);
            continue;
        }
        unite(out.box, transformed_box(**own, member.pose));
    }
    return out;
}

LibraryResult<BoundsAnswer> entry_bounds(const LibrarySet& set, std::string_view id) {
    const LibraryResult<FindResult> found = find_entry(set, id, {});
    if (!found) return std::unexpected(found.error());
    const SetEntry& entry = *found->entry;
    const std::string full = entry.id;

    if (entry.kind == "object") {
        if (entry.file.empty()) return std::unexpected(refused("invalid_entry", "'" + full + "' has no file to read", full, entry.root));
        const Result<ObjectFile> object = load_object_file(entry.file);
        if (!object) {
            LibraryRefusal r = refused("invalid_entry", object.error().context, full, entry.root);
            r.path = entry.file.generic_string();
            return std::unexpected(std::move(r));
        }
        return answer_of_object(*object, full, entry.root);
    }
    if (entry.kind == "group") {
        const LibraryResult<ResolvedGroup> resolved = resolve_group_entry(set, full);
        if (!resolved) return std::unexpected(resolved.error());
        return answer_of_group(*resolved, full, entry.root);
    }
    if (entry.kind == "mesh" || entry.kind == "opaque") {
        BoundsAnswer out;
        out.warnings.push_back(refused("no_bounds", "'" + full + "' is a " + entry.kind + " entry: no box is known for it", full, entry.root));
        return out;
    }
    if (entry.kind == "world") {
        return std::unexpected(refused("invalid_entry", "'" + full + "' is a world entry: a world is not placed, so it has no placing box", full, entry.root));
    }
    if (entry.kind == "model" || entry.kind == "drone") {
        // A drone that is only a parts_map has no model file to read: no box is known for it.
        if (entry.file.empty()) {
            BoundsAnswer out;
            out.warnings.push_back(refused("no_bounds", "'" + full + "' is a drone with a parts map and no model file: compile it to know its box", full, entry.root));
            return out;
        }
        const Result<ModelFile> model = load_model_file(entry.file);
        if (!model) {
            LibraryRefusal r = refused("invalid_entry", model.error().context, full, entry.root);
            r.path = entry.file.generic_string();
            return std::unexpected(std::move(r));
        }
        const Result<std::optional<Aabb>> box = model_bounds(model->model);
        if (!box) return std::unexpected(refused(refusal_code(box.error().context), "'" + full + "': " + box.error().context, full, entry.root));
        BoundsAnswer out;
        out.box = *box;
        if (!box->has_value()) out.warnings.push_back(refused("no_bounds", "'" + full + "' has no parts, so no box is known", full, entry.root));
        return out;
    }
    // part: its block shape (point, sphere, box, cylinder) is not read yet, so no box is known
    BoundsAnswer out;
    out.warnings.push_back(refused("no_bounds", "'" + full + "' is a " + entry.kind + " entry: its shape is not read yet, so no box is known", full, entry.root));
    return out;
}

LibraryResult<BoundsAnswer> generated_bounds(const LibrarySet& set, const SceneGeneratorRef& generator) {
    const Result<GroupFile> made = make_generated(generator);
    if (!made) return std::unexpected(refused("invalid_generator", made.error().context, {}));
    const LibraryResult<ResolvedGroup> resolved = resolve_group(set, *made);
    if (!resolved) return std::unexpected(resolved.error());
    return answer_of_group(*resolved, generator.name, {});
}

}  // namespace spade::scene
