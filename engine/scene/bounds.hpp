#pragma once
// scene/bounds.hpp -- the box of a library entry (KAT item 5, the builder's `bounds`: the editor sizes a selection box and a placing ghost from it before anything is placed).
//
// WHAT A BOX IS. An axis-aligned box in the ENTRY's own frame, metres, relative to the entry's origin. For an object it is the box of its collider where the object file
// puts it: the file's own `pose` is NOT applied (placing an object puts it at the pose it is given, so the entry's frame is the one its collider is written in). For a group
// it is the union of its members' boxes, each member's box taken through that member's pose RELATIVE to the group (scale, then rotation, then position). A box is
// CONSERVATIVE: it holds the solid (sdf_bounds' padding, world/sdf.hpp, added once, and for a turned member the box of the turned box's 8 corners, moved in double and rounded
// outward), so a turned member's box can be larger than its solid's tight box and never smaller. A group of members that only translate is exact. A box may be FLAT (min ==
// max on an axis) and is then valid.
//
// THE TABLE (one row per kind; a test per row). "none" is an answer, `box` empty, NEVER a zero box; a refusal is a different answer.
//   object   a collider                     -> its box.        No collider (visual only; the mesh box joins later, a test names today's rule) -> none + warning `no_bounds`.
//            an UNBOUNDED collider (a plane) -> refused `unbounded`.
//   group    members with boxes             -> the union. Some member has none -> the known members' box + warning `bounds_partial` naming the skipped members.
//            every member has none          -> none + `no_bounds`. A member refused -> refused, naming the member.
//   mesh     none + `no_bounds` (Rendering's mesh box is not here yet).      opaque  none + `no_bounds`.
//   world    refused `invalid_entry`: a world is not placed, it has no placing box.
//   model    the union of every part's part_bounds (vehicles/model_part.hpp) through its mount, in the design frame: nothing is added on top of the parts' own padding; a part
//            part_bounds refuses refuses the call, naming the part. A model with no parts: none + `no_bounds`.
//   drone    with a model file: its model's box. A drone that is only a parts_map (no file): none + `no_bounds`.
//   part     none + `no_bounds`: a part's block shape (point, sphere, box, cylinder) is not read yet.
// A generated group is asked for by a generator ref {name, params} (scene v7's generator record) instead of an id: the generator makes the group (scene/group_generators.hpp,
// its refusals by name) and the members' objects come from the set, so a ring's radius has its box before any compose.
//
// PURE. The same entry gives the same bytes: nothing but the entry's own files is read, no clock, no libm.
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "core/error.hpp"
#include "scene/library_group.hpp"
#include "scene/library_set.hpp"
#include "scene/model_file.hpp"
#include "scene/object_file.hpp"
#include "scene/scene_file.hpp"
#include "world/aabb.hpp"
#include "world/sdf.hpp"

namespace spade::scene {

// The box of `box` taken through `pose` (scale, rotation, position), conservative: the 8 corners moved in double, the min and max rounded outward to float.
[[nodiscard]] Aabb transformed_box(const Aabb& box, const SdfPose& pose);

// The box of a collider program in its own frame: sdf_bounds(); no nodes gives none. Refused as sdf_bounds() refuses (an unbounded solid, an invalid program).
[[nodiscard]] Result<std::optional<Aabb>> collider_bounds(const SdfProgram& collider);

// An object's box (its collider's).
[[nodiscard]] Result<std::optional<Aabb>> object_bounds(const ObjectFile& object);

// A model's box: the union of its parts' boxes through their mounts (design frame). Refused, naming the part, when part_bounds() refuses it.
[[nodiscard]] Result<std::optional<Aabb>> model_bounds(const vehicles::ModelType& model);

// A resolved group's box: the union, members in order; `skipped` names the members that have none (visual only), in member order. Refused, naming the member, when a member's
// box is refused.
struct GroupBox {
    std::optional<Aabb> box{};
    std::vector<std::string> skipped{};
};
[[nodiscard]] Result<GroupBox> group_bounds(const ResolvedGroup& group);

// What the `bounds` call answers: the box (or none) and the warnings that go with it, refusal-shaped (code, message, id): `no_bounds` and `bounds_partial`.
struct BoundsAnswer {
    std::optional<Aabb> box{};
    std::vector<LibraryRefusal> warnings{};
};

// By id, per the table above. Refused as find_entry() refuses (`entry_not_found`, `bare_id`, `root_not_loaded`), `invalid_entry` for a kind the table refuses or an unreadable
// file, `unbounded` for an unbounded collider (the id, and the member for a group).
[[nodiscard]] LibraryResult<BoundsAnswer> entry_bounds(const LibrarySet& set, std::string_view id);

// By generator ref: the box of the group the generator makes, its objects resolved from the set. Refused `invalid_generator` with the generator's own words
// ("ring radius: ...") for an unknown name or a bad parameter; the rest as entry_bounds().
[[nodiscard]] LibraryResult<BoundsAnswer> generated_bounds(const LibrarySet& set, const SceneGeneratorRef& generator);

}  // namespace spade::scene
