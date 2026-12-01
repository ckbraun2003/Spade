// ---------------------------------------------------------------------------
// scene/project.hpp -- making and opening a project folder (spade::scene). Builder spec, Core's section 2.3. The file itself is scene/project_file.hpp.
//
//   library_folder_hash   "sha256:<64 hex>": the sha256 of one line per file under the folder, in ascending order of the file's path relative to the
//                         folder (forward slashes, compared as bytes): <path> TAB <sha256 of the file's content> LF. A text file (.yaml .yml .json .md
//                         .txt) is hashed with CRLF folded to LF; every other file is hashed as it is. Content and names only: a modified time, the
//                         folder's own place and its name do not matter; a changed byte or a renamed file does.
//   copy_library_folder   a library folder copied file by file, each file's sha256 (raw bytes) checked against the source's after its copy. On any
//                         failure everything the call made is removed (a destination that existed, empty, stays, empty) and the refusal names the
//                         file and the cause. The destination must be absent or an empty folder. The source must open as a library.
//   create_project        <project_dir>/<name>.spade-project.yaml, library/<root>/ (a COPY of the installed library; the project then reads only its own
//                         copy and the installed library is never written) and the empty folders scenes/, worlds/, meshes/ and exports/. The library
//                         is listed first, read-only, with an `origin`: the installed library's own name and version and the hash of the copy as it
//                         stands right after the copy. `project_dir` must be absent or an empty folder, and its parent must exist.
//   open_project          the project file and its libraries opened as one LibrarySet, in the file's order, each folder taken relative to the project
//                         file (nothing is read from the environment, so a moved or zipped folder opens the same). Every scene the file lists must
//                         exist.
//   add_library           another library copied to library/<its name>/ (or <rename_to>: the COPY's library.yaml `name:` is rewritten, never the
//                         source's) and appended to the file with its origin (the source's own name and version; the hash of the copy right after the
//                         copy and the rename). Refused, with the project file and folders exactly as they were, when the name is taken (the message
//                         names both folders) or when the project's libraries no longer open together with it. A library whose group files name its own root
//                         (a group member "<root>:object.x") is not renamed: the reference would no longer resolve, so the rename is refused, naming the
//                         entry and the reference (added under its own name it is fine). Rewriting those references can come if a user needs it.
//
// `after_write` is the fault seam: called with each file the operation writes, after it is written and before it is verified (index 0..count-1 for a
// library's files, index == count for the project file), it may damage the file (corrupt, truncate) or return an error (a failed write). Empty in normal
// use.
//
// Every refusal is an Error (io_error or invalid_argument; schema_mismatch only for a file's version gate) whose message starts with the operation's name
// and names the file or folder and the cause. A library the library set refuses is passed through with its issue list in the message.
// ---------------------------------------------------------------------------
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>

#include "core/error.hpp"
#include "scene/library_set.hpp"
#include "scene/project_file.hpp"

namespace spade::scene {

using WriteHook = std::function<Result<void>(const std::filesystem::path& written, std::size_t index, std::size_t count)>;

[[nodiscard]] Result<std::string> library_folder_hash(const std::filesystem::path& folder);

// What a copy started from: the root's own name, its library_version, and the copy's hash.
struct LibraryCopy {
    std::string name{};
    uint32_t version = 0;
    std::string hash{};
    std::size_t files = 0;  // how many files were copied
};

[[nodiscard]] Result<LibraryCopy> copy_library_folder(const std::filesystem::path& source, const std::filesystem::path& dest, const WriteHook& after_write = {});

// "<name>.spade-project.yaml".
[[nodiscard]] std::string project_file_name(std::string_view name);

// Returns the file as written (at project_dir / project_file_name(name)).
[[nodiscard]] Result<ProjectFile> create_project(const std::filesystem::path& project_dir, std::string_view name,
                                                 const std::filesystem::path& installed_library, const WriteHook& after_write = {});

struct OpenedProject {
    ProjectFile file{};
    LibrarySet set{};
};

[[nodiscard]] Result<OpenedProject> open_project(const std::filesystem::path& project_file);

// Returns the project file as written. `rename_to` empty = keep the library's own name.
[[nodiscard]] Result<ProjectFile> add_library(const std::filesystem::path& project_file, const std::filesystem::path& source_library,
                                              std::string_view rename_to = {}, const WriteHook& after_write = {});

}  // namespace spade::scene
