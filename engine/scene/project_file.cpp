#include "scene/project_file.hpp"

#include <utility>

namespace spade::scene {

Result<void> validate_project_file(const ProjectFile&) { return {}; }  // RED stub
Result<std::string> project_to_yaml(const ProjectFile&) { return std::unexpected(Error{Code::internal, "project_to_yaml: not built"}); }
Result<ProjectFile> project_from_yaml(std::string_view) { return std::unexpected(Error{Code::internal, "project_from_yaml: not built"}); }
Result<ProjectFile> load_project_file(const std::filesystem::path&) { return std::unexpected(Error{Code::internal, "load_project_file: not built"}); }

}  // namespace spade::scene
