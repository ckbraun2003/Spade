// bounds.cpp -- STUB for the RED commit: every box is "none".
#include "scene/bounds.hpp"

namespace spade::scene {

Aabb transformed_box(const Aabb& box, const SdfPose&) { return box; }
Result<std::optional<Aabb>> collider_bounds(const SdfProgram&) { return std::optional<Aabb>{}; }
Result<std::optional<Aabb>> object_bounds(const ObjectFile&) { return std::optional<Aabb>{}; }
Result<GroupBox> group_bounds(const ResolvedGroup&) { return GroupBox{}; }
LibraryResult<BoundsAnswer> entry_bounds(const LibrarySet&, std::string_view) { return BoundsAnswer{}; }
LibraryResult<BoundsAnswer> generated_bounds(const LibrarySet&, const SceneGeneratorRef&) { return BoundsAnswer{}; }

}  // namespace spade::scene
