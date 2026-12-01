// ---------------------------------------------------------------------------
// scene/project_file.hpp -- the project file: the one file that says what a project folder holds (spade::scene). Builder spec, Core's section 2.2.
//
// A project is a folder: <name>.spade-project.yaml, library/<root>/ (a COPY of each library the project uses), scenes/, worlds/, meshes/, exports/.
// This file lists the libraries (in display order), the scenes, and the scene the editor opens first. Every path in it is relative to the project
// folder, so the folder can be moved or zipped.
//
// THE TEXT, top-level keys in this order:
//   project_version: 1
//   project:
//     name:           the project's name; also the file's stem (<name>.spade-project.yaml), so it holds none of  / \ : * ? " < > | , does not end in a space
//                     or a dot and is not a Windows device name (CON, NUL, COM1 ...)
//     libraries:      [{name, path, origin, writable}] in display order. `name` is the root's name ([a-z][a-z0-9_]*), unique; `path` the root's
//                     folder (relative, forward slashes, no '..'), unique; `origin` OPTIONAL, written only when set: {name, version, hash}, what
//                     the copy started from (the library it was copied from, that root's version, the copy's hash at copy time), so "the copy
//                     differs from the installed library" is a hash comparison, never a guess; `writable` whether the host may write there.
//     scenes:         [path] relative scene files (".scene.yaml"), unique
//     default_scene:  OPTIONAL, written only when set: one of `scenes`
//
// Properties, the other files': canonical text (a pure function of the ProjectFile; the writer never emits what the reader refuses), ONE validator
// (the reader calls it after parsing, the writer before emitting), a version gate (schema_mismatch, read first), and unknown, missing and duplicate
// keys refused at every level, each with its dotted path and line.
// ---------------------------------------------------------------------------
#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "core/error.hpp"
#include "scene/library_set.hpp"

namespace spade::scene {

inline constexpr uint32_t kProjectFileVersion = 1;

// What a library copy started from.
struct ProjectOrigin {
    std::string name{};      // the root it was copied from, as that root names itself
    uint32_t version = 0;    // that root's library version
    std::string hash{};      // the copy's hash at copy time (the library's own spelling)
};

struct ProjectLibrary {
    std::string name{};
    std::string path{};  // relative to the project folder
    std::optional<ProjectOrigin> origin{};
    bool writable = false;
};

struct ProjectFile {
    std::string name{};
    std::vector<ProjectLibrary> libraries{};
    std::vector<std::string> scenes{};  // relative to the project folder
    std::string default_scene{};        // empty = none; else one of `scenes`
};

// The one validator. invalid_argument naming the first violation, each message carrying the dotted path ("project.libraries[1].path").
[[nodiscard]] Result<void> validate_project_file(const ProjectFile& file);

// ProjectFile -> canonical text. Validates first.
[[nodiscard]] Result<std::string> project_to_yaml(const ProjectFile& file);

// Text -> ProjectFile. schema_mismatch for a project_version this build does not read; invalid_argument for everything else, with the dotted path
// and the line and column.
[[nodiscard]] Result<ProjectFile> project_from_yaml(std::string_view text);

// Reads `path` and runs project_from_yaml(). io_error when it cannot be read; a parse diagnostic comes back prefixed with the path. The file's name must
// be <name>.spade-project.yaml with the project's own name (invalid_argument naming both otherwise).
[[nodiscard]] Result<ProjectFile> load_project_file(const std::filesystem::path& path);

// The libraries as the roots open_libraries() takes: in the file's order, each folder joined to the project file's folder (absolute). `project_file`
// must be absolute (invalid_argument naming it otherwise). Nothing is read from the environment.
[[nodiscard]] Result<std::vector<LibraryRootSpec>> project_library_roots(const std::filesystem::path& project_file, const ProjectFile& file);

}  // namespace spade::scene
