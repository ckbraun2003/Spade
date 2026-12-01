#include "scene/project.hpp"

#include <algorithm>
#include <array>
#include <exception>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <span>
#include <system_error>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "scene/group_file.hpp"
#include "scene/library_query.hpp"
#include "world/sha256.hpp"

namespace spade::scene {
namespace {

namespace fs = std::filesystem;

[[nodiscard]] Error refuse(std::string_view op, Code code, const std::string& message) { return Error{code, std::string(op) + ": " + message}; }

[[nodiscard]] std::string shown(const fs::path& path) { return "'" + path.generic_string() + "'"; }

[[nodiscard]] Result<std::string> read_file(std::string_view op, const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::unexpected(refuse(op, Code::io_error, "cannot read " + shown(path)));
    std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (in.bad()) return std::unexpected(refuse(op, Code::io_error, "failed reading " + shown(path)));
    return bytes;
}

[[nodiscard]] Result<void> write_file(std::string_view op, const fs::path& path, const std::string& bytes) {
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return std::unexpected(refuse(op, Code::io_error, "cannot write " + shown(path)));
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    out.flush();
    if (!out) return std::unexpected(refuse(op, Code::io_error, "failed writing " + shown(path)));
    return {};
}

// The regular files under `folder`: path relative to it (forward slashes) in ascending byte order.
[[nodiscard]] Result<std::vector<std::string>> file_list(std::string_view op, const fs::path& folder) {
    std::error_code ec;
    if (!fs::is_directory(folder, ec)) return std::unexpected(refuse(op, Code::io_error, shown(folder) + " is not a folder"));
    std::vector<std::string> out;
    for (fs::recursive_directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) {
        if (it->is_regular_file(ec)) out.push_back(fs::relative(it->path(), folder, ec).generic_string());
    }
    if (ec) return std::unexpected(refuse(op, Code::io_error, "cannot list " + shown(folder) + ": " + ec.message()));
    std::sort(out.begin(), out.end());
    return out;
}

[[nodiscard]] std::string refusal_text(const LibraryRefusal& r) {
    std::string out = r.code + ": " + r.message;
    for (const LibraryRefusal& issue : r.issues) out += "; " + issue.code + ": " + issue.message + (issue.path.empty() ? "" : " (" + issue.path + ")");
    return out;
}

struct RootHeader {
    std::string name{};
    uint32_t version = 0;
};

// The root's own name and library_version, read from its library.yaml.
[[nodiscard]] Result<RootHeader> read_header(std::string_view op, const fs::path& folder) {
    const fs::path file = folder / "library.yaml";
    std::error_code ec;
    if (!fs::is_regular_file(file, ec)) return std::unexpected(refuse(op, Code::io_error, shown(folder) + " is not a library: it has no library.yaml"));
    try {
        const YAML::Node root = YAML::LoadFile(file.string());
        if (!root.IsMap() || !root["name"] || !root["library_version"]) {
            return std::unexpected(refuse(op, Code::invalid_argument, shown(file) + " has no name or library_version"));
        }
        return RootHeader{root["name"].as<std::string>(), root["library_version"].as<uint32_t>()};
    } catch (const std::exception& e) {
        return std::unexpected(refuse(op, Code::invalid_argument, "cannot read " + shown(file) + ": " + e.what()));
    }
}

// The folder must open as a library, alone.
[[nodiscard]] Result<RootHeader> check_source(std::string_view op, const fs::path& folder) {
    Result<RootHeader> header = read_header(op, folder);
    if (!header) return header;
    LibraryRootSpec spec;
    spec.name = header->name;
    spec.path = fs::absolute(folder);
    const LibraryResult<LibrarySet> opened = open_libraries(std::span<const LibraryRootSpec>(&spec, 1));
    if (!opened) return std::unexpected(refuse(op, Code::invalid_argument, shown(folder) + " does not open as a library: " + refusal_text(opened.error())));
    return header;
}

// Empties `folder` of everything in it (the folder itself stays), or removes it when `remove_folder`.
void clear_folder(const fs::path& folder, bool remove_folder) {
    std::error_code ec;
    if (remove_folder) {
        fs::remove_all(folder, ec);
        return;
    }
    for (fs::directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) {
        std::error_code rm;
        fs::remove_all(it->path(), rm);
    }
}

[[nodiscard]] bool exists_and_not_empty(const fs::path& folder) {
    std::error_code ec;
    if (!fs::exists(folder, ec)) return false;
    return !fs::is_directory(folder, ec) || fs::directory_iterator(folder, ec) != fs::directory_iterator();
}

// copy_library_folder's body, with the caller's operation name in its refusals. On any failure what it made is removed.
// `open_alone`: the source must open as a library by itself (a library that depends on others cannot: its caller checks it opens with them).
[[nodiscard]] Result<LibraryCopy> copy_impl(std::string_view op, const fs::path& source, const fs::path& dest, const WriteHook& after_write, bool open_alone) {
    Result<RootHeader> header = open_alone ? check_source(op, source) : read_header(op, source);
    if (!header) return std::unexpected(header.error());
    std::error_code ec;
    if (exists_and_not_empty(dest)) return std::unexpected(refuse(op, Code::invalid_argument, "the destination " + shown(dest) + " exists and is not empty"));
    const bool dest_existed = fs::exists(dest, ec);
    Result<std::vector<std::string>> files = file_list(op, source);
    if (!files) return std::unexpected(files.error());
    // The highest folder this call will have to make (the destination's missing parents too): what a failure removes. The climb stops at the first folder that
    // exists, at a relative path's start, and at a root that does not exist (a drive that is not there: refused, nothing made). A folder whose state cannot be
    // read (a stat error) is never ours to remove: the copy is refused before it makes anything.
    fs::path made_top = dest;
    for (fs::path p = dest;;) {
        std::error_code stat;
        const bool there = fs::exists(p, stat);
        if (stat) return std::unexpected(refuse(op, Code::io_error, "cannot tell whether " + shown(p) + " exists: " + stat.message()));
        if (there) break;
        made_top = p;
        const fs::path parent = p.parent_path();
        if (parent.empty()) break;  // a relative path: the working folder is its start
        if (parent == p) return std::unexpected(refuse(op, Code::io_error, "cannot create " + shown(dest) + ": " + shown(p) + " does not exist"));
        p = parent;
    }

    const auto fail = [&](Code code, const std::string& message) -> Result<LibraryCopy> {
        if (dest_existed) {
            clear_folder(dest, false);
        } else {
            clear_folder(made_top, true);
        }
        return std::unexpected(refuse(op, code, message));
    };
    fs::create_directories(dest, ec);
    if (ec) return fail(Code::io_error, "cannot create " + shown(dest) + ": " + ec.message());
    for (std::size_t i = 0; i < files->size(); ++i) {
        const std::string& rel = (*files)[i];
        const Result<std::string> bytes = read_file(op, source / rel);
        if (!bytes) return fail(bytes.error().code, bytes.error().context.substr(op.size() + 2));
        const fs::path target = dest / rel;
        if (Result<void> w = write_file(op, target, *bytes); !w) return fail(w.error().code, w.error().context.substr(op.size() + 2));
        if (after_write) {
            if (Result<void> hook = after_write(target, i, files->size()); !hook) {
                return fail(hook.error().code, "writing '" + rel + "' failed: " + hook.error().context);
            }
        }
        const Result<std::string> copied = read_file(op, target);
        if (!copied) return fail(copied.error().code, copied.error().context.substr(op.size() + 2));
        if (sha256_hex(*copied) != sha256_hex(*bytes)) {
            return fail(Code::io_error, "'" + rel + "' differs from its source after the copy (sha256 " + sha256_hex(*copied) + " against " + sha256_hex(*bytes) + ")");
        }
    }
    Result<std::string> hash = library_folder_hash(dest);
    if (!hash) return fail(hash.error().code, hash.error().context);
    LibraryCopy out;
    out.name = header->name;
    out.version = header->version;
    out.hash = *hash;
    out.files = files->size();
    return out;
}

// Writes the project file as a temporary file beside it, shows the temporary to the fault seam, reads it back (it must be exactly the text) and only
// then renames it over `path`: a failure leaves the old file untouched and removes the temporary, and a process that dies leaves no torn project file.
[[nodiscard]] Result<void> write_project_file(std::string_view op, const fs::path& path, const std::string& text, std::size_t count, const WriteHook& after_write) {
    fs::path temp = path;
    temp += ".tmp";
    const auto fail = [&](const std::string& message) -> Result<void> {
        std::error_code ec;
        fs::remove(temp, ec);
        return std::unexpected(refuse(op, Code::io_error, message));
    };
    if (Result<void> w = write_file(op, temp, text); !w) return fail(w.error().context.substr(op.size() + 2));
    if (after_write) {
        if (Result<void> hook = after_write(temp, count, count); !hook) {
            return fail("writing the project file " + shown(temp) + " failed: " + hook.error().context);
        }
    }
    const Result<std::string> back = read_file(op, temp);
    if (!back) return fail(back.error().context.substr(op.size() + 2));
    if (*back != text) return fail("the project file " + shown(temp) + " differs from what was written");
    std::error_code ec;
    fs::rename(temp, path, ec);
    if (ec) return fail("cannot move " + shown(temp) + " to " + shown(path) + ": " + ec.message());
    return {};
}

}  // namespace

Result<std::string> library_folder_hash(const fs::path& folder) {
    constexpr std::string_view op = "library_folder_hash";
    Result<std::vector<std::string>> files = file_list(op, folder);
    if (!files) return std::unexpected(files.error());
    std::string manifest;
    for (const std::string& rel : *files) {
        Result<std::string> bytes = read_file(op, folder / rel);
        if (!bytes) return std::unexpected(bytes.error());
        const std::string content = is_text_file(rel) ? fold_crlf(*bytes) : *bytes;
        manifest += rel + "\t" + sha256_hex(content) + "\n";
    }
    return "sha256:" + sha256_hex(manifest);
}

Result<LibraryCopy> copy_library_folder(const fs::path& source, const fs::path& dest, const WriteHook& after_write) {
    return copy_impl("copy_library_folder", source, dest, after_write, true);
}

std::string project_file_name(std::string_view name) { return std::string(name) + ".spade-project.yaml"; }

Result<ProjectFile> create_project(const fs::path& project_dir, std::string_view name, const fs::path& installed_library, const WriteHook& after_write) {
    constexpr std::string_view op = "create_project";
    ProjectFile file;
    file.name = std::string(name);
    if (Result<void> r = validate_project_file(file); !r) return std::unexpected(refuse(op, Code::invalid_argument, r.error().context));
    std::error_code ec;
    if (!fs::is_directory(project_dir.parent_path().empty() ? fs::path(".") : project_dir.parent_path(), ec)) {
        return std::unexpected(refuse(op, Code::io_error, "the parent folder " + shown(project_dir.parent_path()) + " of " + shown(project_dir) + " does not exist"));
    }
    if (exists_and_not_empty(project_dir)) return std::unexpected(refuse(op, Code::invalid_argument, "the folder " + shown(project_dir) + " exists and is not empty"));
    Result<RootHeader> header = check_source(op, installed_library);
    if (!header) return std::unexpected(header.error());

    const bool existed = fs::exists(project_dir, ec);
    const auto fail = [&](Code code, const std::string& message) -> Result<ProjectFile> {
        clear_folder(project_dir, !existed);
        return std::unexpected(Error{code, message});
    };
    fs::create_directories(project_dir, ec);
    if (ec) return fail(Code::io_error, std::string(op) + ": cannot create " + shown(project_dir) + ": " + ec.message());
    Result<LibraryCopy> copy = copy_impl(op, installed_library, project_dir / "library" / header->name, after_write, true);
    if (!copy) return fail(copy.error().code, copy.error().context);
    for (const char* folder : {"scenes", "worlds", "meshes", "exports"}) {
        fs::create_directories(project_dir / folder, ec);
        if (ec) return fail(Code::io_error, std::string(op) + ": cannot create " + shown(project_dir / folder) + ": " + ec.message());
    }
    ProjectLibrary lib;
    lib.name = copy->name;
    lib.path = "library/" + copy->name;
    lib.origin = ProjectOrigin{copy->name, copy->version, copy->hash};
    lib.writable = false;
    file.libraries.push_back(std::move(lib));
    const Result<std::string> text = project_to_yaml(file);
    if (!text) return fail(text.error().code, std::string(op) + ": " + text.error().context);
    if (Result<void> w = write_project_file(op, project_dir / project_file_name(name), *text, copy->files, after_write); !w) {
        return fail(w.error().code, w.error().context);
    }
    return file;
}

Result<OpenedProject> open_project(const fs::path& project_file) {
    constexpr std::string_view op = "open_project";
    std::error_code ec;
    const fs::path file_path = fs::absolute(project_file, ec);
    Result<ProjectFile> file = load_project_file(file_path);
    if (!file) return std::unexpected(Error{file.error().code, std::string(op) + ": " + file.error().context});
    const fs::path folder = file_path.parent_path();
    for (const ProjectLibrary& lib : file->libraries) {
        if (!fs::is_directory(folder / lib.path, ec)) {
            return std::unexpected(refuse(op, Code::io_error, "the folder '" + lib.path + "' of the library '" + lib.name + "' is missing from " + shown(folder)));
        }
    }
    for (const std::string& scene : file->scenes) {
        if (!fs::is_regular_file(folder / scene, ec)) return std::unexpected(refuse(op, Code::io_error, "the scene '" + scene + "' is listed in " + shown(file_path) + " but is not there"));
    }
    Result<std::vector<LibraryRootSpec>> roots = project_library_roots(file_path, *file);
    if (!roots) return std::unexpected(refuse(op, roots.error().code, roots.error().context));
    LibraryResult<LibrarySet> set = open_libraries(*roots);
    if (!set) {
        std::string where;
        for (const LibraryRootSpec& r : *roots) where += (where.empty() ? "" : ", ") + r.name + " at " + shown(r.path);
        return std::unexpected(refuse(op, Code::invalid_argument, "the libraries of " + shown(file_path) + " (" + where + ") do not open: " + refusal_text(set.error())));
    }
    return OpenedProject{std::move(*file), std::move(*set)};
}

Result<ProjectFile> add_library(const fs::path& project_file, const fs::path& source_library, std::string_view rename_to, const WriteHook& after_write) {
    constexpr std::string_view op = "add_library";
    std::error_code ec;
    const fs::path file_path = fs::absolute(project_file, ec);
    Result<ProjectFile> loaded = load_project_file(file_path);
    if (!loaded) return std::unexpected(Error{loaded.error().code, std::string(op) + ": " + loaded.error().context});
    ProjectFile file = std::move(*loaded);
    const fs::path folder = file_path.parent_path();
    Result<RootHeader> header = read_header(op, source_library);
    if (!header) return std::unexpected(header.error());
    const std::string target = rename_to.empty() ? header->name : std::string(rename_to);
    for (const ProjectLibrary& lib : file.libraries) {
        if (lib.name == target) {
            return std::unexpected(refuse(op, Code::invalid_argument,
                                          "the library name '" + target + "' is taken by the folder " + shown(folder / lib.path) + " (" + lib.path + "); the library being added is " +
                                              shown(source_library) + " (add it under another name)"));
        }
    }
    ProjectLibrary added;
    added.name = target;
    added.path = "library/" + target;
    added.origin = ProjectOrigin{header->name, header->version, std::string("sha256:") + std::string(64, '0')};
    ProjectFile next = file;
    next.libraries.push_back(added);
    if (Result<void> r = validate_project_file(next); !r) return std::unexpected(refuse(op, Code::invalid_argument, r.error().context));
    const fs::path dest = folder / added.path;
    if (fs::exists(dest, ec)) return std::unexpected(refuse(op, Code::invalid_argument, "the folder " + shown(dest) + " already exists"));

    const bool library_dir_existed = fs::exists(folder / "library", ec);
    const auto fail = [&](Code code, const std::string& message) -> Result<ProjectFile> {
        clear_folder(dest, true);
        if (!library_dir_existed) clear_folder(folder / "library", true);
        return std::unexpected(Error{code, message});
    };
    Result<LibraryCopy> copy = copy_impl(op, source_library, dest, after_write, false);
    if (!copy) return fail(copy.error().code, copy.error().context);
    if (target != header->name) {
        // A group file that names its own root (<root>:object.x) would no longer resolve under another name (spec 2.4: the libraries must open together).
        // Rewriting those references can come later if a user needs it; for now the rename is refused, naming the entry and the reference.
        const LibraryResult<LibrarySet> alone = open_libraries(std::span<const LibraryRootSpec>(std::array<LibraryRootSpec, 1>{LibraryRootSpec{header->name, fs::absolute(source_library), false}}));
        Result<std::vector<std::string>> copied_files = file_list(op, dest);
        if (!copied_files) return fail(copied_files.error().code, copied_files.error().context);
        for (const std::string& rel : *copied_files) {
            if (rel.size() < 11 || rel.compare(rel.size() - 11, 11, ".group.yaml") != 0) continue;
            const Result<GroupFile> group = load_group_file(dest / rel);
            if (!group) continue;
            for (const GroupMember& member : group->members) {
                if (member.object.rfind(header->name + ":", 0) != 0) continue;
                std::string entry = "(" + rel + ")";
                if (alone) {
                    for (const SetEntry& e : alone->entries) {
                        if (e.rel_file == rel) entry = "'" + e.id + "' (" + rel + ")";
                    }
                }
                return fail(Code::invalid_argument, std::string(op) + ": the library '" + header->name + "' names its own root: the entry " + entry + " holds the reference '" +
                                                       member.object + "' (member '" + member.name + "'), which would not resolve under the name '" + target +
                                                       "'; a library that names its own root is added under its own name");
            }
        }
        const fs::path index = dest / "library.yaml";
        Result<std::string> text = read_file(op, index);
        if (!text) return fail(text.error().code, text.error().context);
        static const std::regex name_line(R"((^|\n)name:[ \t]*[^\r\n]*)");
        std::smatch m;
        if (!std::regex_search(*text, m, name_line)) return fail(Code::invalid_argument, std::string(op) + ": " + shown(index) + " has no name line to rename");
        const std::string replaced = text->substr(0, static_cast<std::size_t>(m.position(0))) + m.str(1) + "name: " + target + text->substr(static_cast<std::size_t>(m.position(0) + m.length(0)));
        if (Result<void> w = write_file(op, index, replaced); !w) return fail(w.error().code, w.error().context);
    }
    // the libraries must open together
    Result<std::string> copy_hash = library_folder_hash(dest);
    if (!copy_hash) return fail(copy_hash.error().code, copy_hash.error().context);
    next.libraries.back().origin->hash = *copy_hash;
    Result<std::vector<LibraryRootSpec>> roots = project_library_roots(file_path, next);
    if (!roots) return fail(roots.error().code, std::string(op) + ": " + roots.error().context);
    const LibraryResult<LibrarySet> set = open_libraries(*roots);
    if (!set) return fail(Code::invalid_argument, std::string(op) + ": the libraries of " + shown(file_path) + " do not open with " + shown(source_library) + ": " + refusal_text(set.error()));
    const Result<std::string> text = project_to_yaml(next);
    if (!text) return fail(text.error().code, std::string(op) + ": " + text.error().context);
    if (Result<void> w = write_project_file(op, file_path, *text, copy->files, after_write); !w) return fail(w.error().code, w.error().context);
    return next;
}

}  // namespace spade::scene
