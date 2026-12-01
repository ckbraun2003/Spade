// ---------------------------------------------------------------------------
// scene/project.hpp -- making and opening a project folder (spade::scene). Builder spec, Core's section 2.3. The file itself is scene/project_file.hpp.
//
//   library_folder_hash   "sha256:<64 hex>" over a folder's files: each file's path relative to the folder (forward slashes) and its sha256, in path order.
//                         Content and names only: the same files in another place hash the same; a changed byte or a renamed file does not.
//   copy_library_folder   a library folder copied file by file, each file's sha256 checked after its copy; on any failure everything the call
//                         created is removed and the refusal names the file. The destination must not exist. The source must open as a library.
//   create_project        a new project folder: library/<root>/ is a COPY of the installed library (the project then reads only its own copy; the
//                         installed library is never written), and <name>.spade-project.yaml records it with an `origin` (what the copy started from).
//   open_project          the project's libraries opened as one LibrarySet, in the project file's order, each root's folder taken relative to the
//                         project file. Nothing is read from the environment, so a project folder that was moved or zipped opens the same.
//   add_library           another library copied to library/<its name>/ and appended to the project file. Refused, with the project file and folder as
//                         they were, when its name is taken (naming both folders) or when the project's libraries no longer open together with it.
//
// Every refusal is an Error whose message says what failed and names the file or folder. A library the library set refuses is passed through with its
// issue list in the message.
// ---------------------------------------------------------------------------
#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>

#include "core/error.hpp"
#include "scene/library_set.hpp"
#include "scene/project_file.hpp"

namespace spade::scene {

[[nodiscard]] Result<std::string> library_folder_hash(const std::filesystem::path& folder);

// What a copy started from: the root's own name, its library_version, and the copy's hash.
struct LibraryCopy {
    std::string name{};
    uint32_t version = 0;
    std::string hash{};
};

// `after_copy` is called with each destination file once it is written and before it is verified: a seam for tests (corrupt the file to see the
// refusal and the cleanup). Empty in normal use.
[[nodiscard]] Result<LibraryCopy> copy_library_folder(const std::filesystem::path& source, const std::filesystem::path& dest,
                                                      const std::function<void(const std::filesystem::path&)>& after_copy = {});

// "<name>.spade-project.yaml".
[[nodiscard]] std::string project_file_name(std::string_view name);

// `project_dir` must not exist or be empty. Returns the file as written (at project_dir / project_file_name(name)).
[[nodiscard]] Result<ProjectFile> create_project(const std::filesystem::path& project_dir, std::string_view name,
                                                 const std::filesystem::path& installed_library);

[[nodiscard]] Result<LibrarySet> open_project(const std::filesystem::path& project_file);

// Returns the project file as written.
[[nodiscard]] Result<ProjectFile> add_library(const std::filesystem::path& project_file, const std::filesystem::path& source_library);

}  // namespace spade::scene
