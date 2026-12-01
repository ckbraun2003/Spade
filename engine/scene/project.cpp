#include "scene/project.hpp"

namespace spade::scene {

Result<std::string> library_folder_hash(const std::filesystem::path&) { return std::unexpected(Error{Code::internal, "library_folder_hash: not built"}); }
Result<LibraryCopy> copy_library_folder(const std::filesystem::path&, const std::filesystem::path&, const WriteHook&) {
    return std::unexpected(Error{Code::internal, "copy_library_folder: not built"});
}
std::string project_file_name(std::string_view name) { return std::string(name) + ".spade-project.yaml"; }
Result<ProjectFile> create_project(const std::filesystem::path&, std::string_view, const std::filesystem::path&, const WriteHook&) {
    return std::unexpected(Error{Code::internal, "create_project: not built"});
}
Result<OpenedProject> open_project(const std::filesystem::path&) { return std::unexpected(Error{Code::internal, "open_project: not built"}); }
Result<ProjectFile> add_library(const std::filesystem::path&, const std::filesystem::path&, std::string_view, const WriteHook&) {
    return std::unexpected(Error{Code::internal, "add_library: not built"});
}

}  // namespace spade::scene
