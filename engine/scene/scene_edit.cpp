// scene_edit.cpp -- STUB for the RED commit: every operation refuses.
#include "scene/scene_edit.hpp"

namespace spade::scene {
namespace {
Error not_built() { return Error{Code::invalid_argument, "not built yet"}; }
}  // namespace

Result<SceneDesc> add_group(const SceneDesc&, const LibrarySet&, std::string_view, std::string_view, const SdfPose&) { return std::unexpected(not_built()); }
Result<SceneDesc> add_generated_group(const SceneDesc&, const LibrarySet&, const SceneGeneratorRef&, std::string_view, const SdfPose&) { return std::unexpected(not_built()); }
Result<SceneDesc> move_group(const SceneDesc&, std::string_view, const SdfPose&) { return std::unexpected(not_built()); }
Result<SceneDesc> set_member_pose(const SceneDesc&, std::string_view, std::string_view, const SdfPose&) { return std::unexpected(not_built()); }
Result<SceneDesc> reset_member(const SceneDesc&, std::string_view, std::string_view) { return std::unexpected(not_built()); }
Result<UngroupResult> ungroup(const SceneDesc&, std::string_view) { return std::unexpected(not_built()); }
Result<SceneDesc> regenerate_group(const SceneDesc&, std::string_view, const SceneGeneratorRef&) { return std::unexpected(not_built()); }

}  // namespace spade::scene
