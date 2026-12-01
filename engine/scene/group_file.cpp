#include "scene/group_file.hpp"

namespace spade::scene {

Result<void> validate_group_file(const GroupFile&) { return std::unexpected(Error{Code::internal, "group file: not built"}); }
Result<std::string> group_to_yaml(const GroupFile&) { return std::unexpected(Error{Code::internal, "group file: not built"}); }
Result<GroupFile> group_from_yaml(std::string_view) { return std::unexpected(Error{Code::internal, "group file: not built"}); }
Result<GroupFile> load_group_file(const std::filesystem::path&) { return std::unexpected(Error{Code::internal, "group file: not built"}); }

}  // namespace spade::scene
