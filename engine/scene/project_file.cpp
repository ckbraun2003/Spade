#include "scene/project_file.hpp"

#include <algorithm>
#include <cctype>
#include <exception>
#include <fstream>
#include <iterator>
#include <set>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "world/detail/yaml_text.hpp"

namespace spade::scene {
namespace {

using yaml_text::at;
using yaml_text::dec;
using yaml_text::field;
using yaml_text::has;
using yaml_text::mark_of;
using yaml_text::parse_uint;
using yaml_text::path_text;

[[nodiscard]] Error invalid(std::string context) { return Error{Code::invalid_argument, std::move(context)}; }

constexpr std::string_view kSchema = "project schema v1";
constexpr std::string_view kTop = "project file";
constexpr std::string_view kSceneSuffix = ".scene.yaml";

// ===========================================================================
// The rules
// ===========================================================================

[[nodiscard]] std::string lower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

// CON, PRN, AUX, NUL, COM1-9 and LPT1-9, in any case, with or without an extension after a dot: a Windows device, not a file.
[[nodiscard]] bool is_device_name(const std::string& name) {
    std::string stem = name.substr(0, name.find('.'));
    std::transform(stem.begin(), stem.end(), stem.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    const bool numbered = stem.size() == 4 && (stem.compare(0, 3, "COM") == 0 || stem.compare(0, 3, "LPT") == 0) && stem[3] >= '1' && stem[3] <= '9';
    return stem == "CON" || stem == "PRN" || stem == "AUX" || stem == "NUL" || numbered;
}

[[nodiscard]] bool has_control(const std::string& text) {
    return std::any_of(text.begin(), text.end(), [](unsigned char c) { return c < 0x20 || c == 0x7f; });
}

// The name is the file's stem (<name>.spade-project.yaml): nothing a file name cannot hold, no edge space, no trailing dot.
[[nodiscard]] Result<void> check_project_name(const std::string& name, const std::string& path) {
    if (name.empty()) return std::unexpected(invalid(path + " must not be empty"));
    if (has_control(name)) return std::unexpected(invalid(path + " must not hold a control character"));
    if (name.find_first_of("/\\:*?\"<>|") != std::string::npos) {
        return std::unexpected(invalid(path + " '" + name + "' is the file's stem and must not contain any of  / \\ : * ? \" < > |"));
    }
    if (name.front() == ' ' || name.back() == ' ' || name.back() == '.') {
        return std::unexpected(invalid(path + " '" + name + "' must not start or end with a space or end with a dot"));
    }
    if (is_device_name(name)) return std::unexpected(invalid(path + " '" + name + "' is a Windows device name, which cannot be a file's name"));
    return {};
}

// "sha256:" and 64 lowercase hex digits: the library's own spelling of a hash.
[[nodiscard]] bool is_library_hash(const std::string& hash) {
    constexpr std::string_view kPrefix = "sha256:";
    if (hash.size() != kPrefix.size() + 64 || hash.compare(0, kPrefix.size(), kPrefix) != 0) return false;
    return std::all_of(hash.begin() + static_cast<std::ptrdiff_t>(kPrefix.size()), hash.end(), [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); });
}

// Whether one folder (lower-cased, forward slashes) is the other or inside it.
[[nodiscard]] bool nests(const std::string& a, const std::string& b) {
    const auto inside = [](const std::string& inner, const std::string& outer) { return inner.size() > outer.size() && inner.compare(0, outer.size(), outer) == 0 && inner[outer.size()] == '/'; };
    return a == b || inside(a, b) || inside(b, a);
}

// A library root's name, the library set's own rule: [a-z][a-z0-9_]*.
[[nodiscard]] Result<void> check_root_name(const std::string& name, const std::string& path) {
    const bool ok = !name.empty() && name.front() >= 'a' && name.front() <= 'z' &&
                    std::all_of(name.begin(), name.end(), [](char c) { return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_'; });
    if (!ok) return std::unexpected(invalid(path + " '" + name + "' must be a library root's name: [a-z][a-z0-9_]*"));
    if (is_device_name(name)) return std::unexpected(invalid(path + " '" + name + "' is a Windows device name (the library's folder would be a device, not a folder)"));
    return {};
}

// Relative to the project folder: forward slashes, no '..', no ':', no empty or '.' segment, no trailing slash, not absolute.
[[nodiscard]] Result<void> check_relative_path(const std::string& value, const std::string& path) {
    const std::string shown = path + " '" + value + "'";
    if (value.empty()) return std::unexpected(invalid(path + " must not be empty"));
    if (value.find('\\') != std::string::npos) return std::unexpected(invalid(shown + " must use forward slashes"));
    if (value.find(':') != std::string::npos) return std::unexpected(invalid(shown + " must be relative to the project folder (no ':')"));
    if (value.front() == '/') return std::unexpected(invalid(shown + " must be relative to the project folder, not absolute"));
    std::size_t begin = 0;
    while (begin <= value.size()) {
        std::size_t end = value.find('/', begin);
        if (end == std::string::npos) end = value.size();
        const std::string segment = value.substr(begin, end - begin);
        if (segment.empty()) return std::unexpected(invalid(shown + " must not hold an empty segment or end with '/'"));
        if (segment == "." || segment == "..") return std::unexpected(invalid(shown + " must not hold a '.' or '..' segment"));
        if (has_control(segment)) return std::unexpected(invalid(shown + " must not hold a control character"));
        if (segment.find_first_of("*?\"<>|") != std::string::npos) return std::unexpected(invalid(shown + " must not hold any of  * ? \" < > |  (not a file name on every system)"));
        if (segment.front() == ' ' || segment.back() == ' ' || segment.back() == '.') {
            return std::unexpected(invalid(shown + " must not hold a segment that starts or ends with a space or ends with a dot"));
        }
        if (is_device_name(segment)) return std::unexpected(invalid(shown + " holds the segment '" + segment + "', a Windows device name"));
        begin = end + 1;
    }
    return {};
}

// ===========================================================================
// Emission
// ===========================================================================

constexpr std::string_view kHeaderRule = "# =============================================================================\n";
constexpr std::string_view kFileHeader = R"YAML(#
# WHAT THIS IS: what a project folder holds -- the libraries it reads (each a
# COPY in library/<name>/), its scenes, and the scene the editor opens first.
# Every path is relative to this file's folder, so the folder can be moved or
# zipped. `origin` records what a library copy started from (the library it
# was copied from, that library's version, the copy's hash at copy time), so
# "the copy differs from the installed library" is a hash comparison.
#
# GENERATED by spade::scene::project_to_yaml(). Hand editing is supported:
# every field is validated on load, and re-saving normalizes the file back to
# this canonical form (fixed key order, these comments).
# =============================================================================
)YAML";

[[nodiscard]] std::string emit(const ProjectFile& file) {
    std::string out;
    out.reserve(1024);
    out += kHeaderRule;
    out += "# Spade project file -- schema version " + dec(kProjectFileVersion) + ".\n";
    out += kFileHeader;
    out += "\nproject_version: " + dec(kProjectFileVersion) + "\n";
    out += "project:\n";
    out += "  name: " + yaml_text::quote_yaml(file.name) + "\n";
    if (file.libraries.empty()) {
        out += "  libraries: []\n";
    } else {
        out += "  libraries:\n";
        for (const ProjectLibrary& lib : file.libraries) {
            out += "    - {name: " + yaml_text::quote_yaml(lib.name) + ", path: " + yaml_text::quote_yaml(lib.path);
            if (lib.origin) {
                out += ", origin: {name: " + yaml_text::quote_yaml(lib.origin->name) + ", version: " + dec(lib.origin->version) +
                       ", hash: " + yaml_text::quote_yaml(lib.origin->hash) + "}";
            }
            out += std::string(", writable: ") + (lib.writable ? "true" : "false") + "}\n";
        }
    }
    if (file.scenes.empty()) {
        out += "  scenes: []\n";
    } else {
        out += "  scenes:\n";
        for (const std::string& scene : file.scenes) out += "    - " + yaml_text::quote_yaml(scene) + "\n";
    }
    if (!file.default_scene.empty()) out += "  default_scene: " + yaml_text::quote_yaml(file.default_scene) + "\n";
    return out;
}

// ===========================================================================
// Parsing
// ===========================================================================

[[nodiscard]] Result<bool> parse_bool(const YAML::Node& node, const std::string& what) {
    const Result<std::string> text = yaml_text::scalar(node, what);
    if (!text) return std::unexpected(text.error());
    if (*text == "true") return true;
    if (*text == "false") return false;
    return std::unexpected(at(node, what + " must be true or false"));
}

[[nodiscard]] Result<ProjectOrigin> parse_origin(const YAML::Node& node, const std::string& what) {
    if (Result<void> r = yaml_text::check_map(node, what, {"name", "version", "hash"}, kSchema); !r) return std::unexpected(r.error());
    ProjectOrigin out;
    const Result<std::string> name = yaml_text::string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    out.name = *name;
    const Result<uint32_t> version = yaml_text::uint_field<uint32_t>(node, "version", what);
    if (!version) return std::unexpected(version.error());
    out.version = *version;
    const Result<std::string> hash = yaml_text::string_field(node, "hash", what);
    if (!hash) return std::unexpected(hash.error());
    out.hash = *hash;
    return out;
}

[[nodiscard]] Result<ProjectFile> parse_file(const YAML::Node& root) {
    if (!root.IsMap()) {
        return std::unexpected(at(root, "a project file's top level must be a mapping with a 'project_version' key"));
    }
    // VERSION FIRST, before the unknown-key sweep: a later version's keys would otherwise be reported as unknown.
    const Result<YAML::Node> version_node = field(root, "project_version", kTop);
    if (!version_node) return std::unexpected(version_node.error());
    const Result<uint32_t> version = parse_uint<uint32_t>(*version_node, "project_version");
    if (!version) return std::unexpected(version.error());
    if (*version != kProjectFileVersion) {
        return std::unexpected(Error{Code::schema_mismatch, "project file is schema version " + dec(*version) + ", this build reads version " +
                                                                dec(kProjectFileVersion) + " only" + mark_of(*version_node)});
    }
    if (Result<void> r = yaml_text::check_map(root, kTop, {"project_version", "project"}, kSchema); !r) return std::unexpected(r.error());

    const Result<YAML::Node> project = field(root, "project", kTop);
    if (!project) return std::unexpected(project.error());
    if (Result<void> r = yaml_text::check_map(*project, "project", {"name", "libraries", "scenes", "default_scene"}, kSchema); !r) {
        return std::unexpected(r.error());
    }

    ProjectFile out{};
    const Result<std::string> name = yaml_text::string_field(*project, "name", "project");
    if (!name) return std::unexpected(name.error());
    out.name = *name;

    const Result<YAML::Node> libraries = field(*project, "libraries", "project");
    if (!libraries) return std::unexpected(libraries.error());
    if (!libraries->IsSequence()) return std::unexpected(at(*libraries, "project.libraries must be a sequence"));
    for (std::size_t i = 0; i < libraries->size(); ++i) {
        const std::string what = "project.libraries[" + dec(i) + "]";
        const YAML::Node item = (*libraries)[i];
        if (Result<void> r = yaml_text::check_map(item, what, {"name", "path", "origin", "writable"}, kSchema); !r) return std::unexpected(r.error());
        ProjectLibrary lib;
        const Result<std::string> lib_name = yaml_text::string_field(item, "name", what);
        if (!lib_name) return std::unexpected(lib_name.error());
        lib.name = *lib_name;
        const Result<std::string> lib_path = yaml_text::string_field(item, "path", what);
        if (!lib_path) return std::unexpected(lib_path.error());
        lib.path = *lib_path;
        if (has(item, "origin")) {
            const Result<ProjectOrigin> origin = parse_origin(item["origin"], what + ".origin");
            if (!origin) return std::unexpected(origin.error());
            lib.origin = *origin;
        }
        const Result<YAML::Node> writable = field(item, "writable", what);
        if (!writable) return std::unexpected(writable.error());
        const Result<bool> writable_value = parse_bool(*writable, what + ".writable");
        if (!writable_value) return std::unexpected(writable_value.error());
        lib.writable = *writable_value;
        out.libraries.push_back(std::move(lib));
    }

    const Result<YAML::Node> scenes = field(*project, "scenes", "project");
    if (!scenes) return std::unexpected(scenes.error());
    if (!scenes->IsSequence()) return std::unexpected(at(*scenes, "project.scenes must be a sequence"));
    for (std::size_t i = 0; i < scenes->size(); ++i) {
        const Result<std::string> scene = yaml_text::scalar((*scenes)[i], "project.scenes[" + dec(i) + "]");
        if (!scene) return std::unexpected(scene.error());
        out.scenes.push_back(*scene);
    }

    if (has(*project, "default_scene")) {
        const Result<std::string> def = yaml_text::string_field(*project, "default_scene", "project");
        if (!def) return std::unexpected(def.error());
        out.default_scene = *def;
    }
    return out;
}

// yaml-cpp reports every syntax failure by throwing; nothing may leave a Spade API that way.
[[nodiscard]] Result<ProjectFile> parse_text(std::string_view text) {
    try {
        const YAML::Node root = YAML::Load(std::string(text));
        return parse_file(root);
    } catch (const YAML::Exception& e) {
        return std::unexpected(Error{Code::invalid_argument, std::string(e.what())});
    } catch (const std::exception& e) {
        return std::unexpected(Error{Code::internal, std::string("project file parse failed: ") + e.what()});
    }
}

}  // namespace

// ===========================================================================
// Public API
// ===========================================================================

Result<void> validate_project_file(const ProjectFile& file) {
    if (Result<void> r = check_project_name(file.name, "project.name"); !r) return r;
    std::set<std::string> names;
    std::set<std::string> paths;
    for (std::size_t i = 0; i < file.libraries.size(); ++i) {
        const ProjectLibrary& lib = file.libraries[i];
        const std::string at_path = "project.libraries[" + dec(i) + "]";
        if (Result<void> r = check_root_name(lib.name, at_path + ".name"); !r) return r;
        if (!names.insert(lib.name).second) return std::unexpected(invalid(at_path + ".name '" + lib.name + "' is used by an earlier library"));
        if (Result<void> r = check_relative_path(lib.path, at_path + ".path"); !r) return r;
        const std::string folder = lower(lib.path);
        for (const std::string& earlier : paths) {
            if (nests(folder, earlier)) {
                return std::unexpected(invalid(at_path + ".path '" + lib.path + "' is, or is inside or around, the folder of another library, '" + earlier +
                                               "' (names that differ only in case are one name)"));
            }
        }
        paths.insert(folder);
        if (lib.origin) {
            if (Result<void> r = check_root_name(lib.origin->name, at_path + ".origin.name"); !r) return r;
            if (lib.origin->version < 1) return std::unexpected(invalid(at_path + ".origin.version must be at least 1"));
            if (!is_library_hash(lib.origin->hash)) {
                return std::unexpected(invalid(at_path + ".origin.hash '" + lib.origin->hash + "' must be the library's own spelling, sha256: and 64 lowercase hex digits"));
            }
        }
    }
    std::set<std::string> scenes;
    for (std::size_t i = 0; i < file.scenes.size(); ++i) {
        const std::string& scene = file.scenes[i];
        const std::string at_path = "project.scenes[" + dec(i) + "]";
        if (Result<void> r = check_relative_path(scene, at_path); !r) return r;
        if (scene.size() <= kSceneSuffix.size() || scene.compare(scene.size() - kSceneSuffix.size(), kSceneSuffix.size(), kSceneSuffix) != 0) {
            return std::unexpected(invalid(at_path + " '" + scene + "' must be a scene file, ending in .scene.yaml"));
        }
        if (!scenes.insert(lower(scene)).second) {
            return std::unexpected(invalid(at_path + " '" + scene + "' is listed twice (names that differ only in case are one name)"));
        }
    }
    if (!file.default_scene.empty() && std::find(file.scenes.begin(), file.scenes.end(), file.default_scene) == file.scenes.end()) {
        return std::unexpected(invalid("project.default_scene '" + file.default_scene + "' must be one of project.scenes"));
    }
    return {};
}

Result<std::string> project_to_yaml(const ProjectFile& file) {
    if (Result<void> r = validate_project_file(file); !r) return std::unexpected(r.error());
    try {
        return emit(file);
    } catch (const std::exception& e) {
        return std::unexpected(Error{Code::internal, std::string("project file emission failed: ") + e.what()});
    }
}

Result<ProjectFile> project_from_yaml(std::string_view text) {
    Result<ProjectFile> file = parse_text(text);
    if (!file) return file;
    if (Result<void> r = validate_project_file(*file); !r) return std::unexpected(r.error());
    return file;
}

Result<ProjectFile> load_project_file(const std::filesystem::path& path) {
    std::string text;
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in) return std::unexpected(Error{Code::io_error, "cannot open project file '" + path_text(path) + "'"});
        text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        if (in.bad()) return std::unexpected(Error{Code::io_error, "failed reading project file '" + path_text(path) + "'"});
    } catch (const std::exception& e) {
        return std::unexpected(Error{Code::io_error, "failed reading project file '" + path_text(path) + "': " + e.what()});
    }
    Result<ProjectFile> file = project_from_yaml(text);
    if (!file) return std::unexpected(Error{file.error().code, path_text(path) + ": " + file.error().context});
    // The file's name is the project's name.
    const std::string leaf = path.filename().string();
    constexpr std::string_view kSuffix = ".spade-project.yaml";
    if (leaf.size() <= kSuffix.size() || leaf.compare(leaf.size() - kSuffix.size(), kSuffix.size(), kSuffix) != 0) {
        return std::unexpected(invalid("project file '" + path_text(path) + "' must be named <name>" + std::string(kSuffix)));
    }
    const std::string stem = leaf.substr(0, leaf.size() - kSuffix.size());
    if (stem != file->name) {
        return std::unexpected(invalid("project file '" + path_text(path) + "' is named for '" + stem + "' but holds the project '" + file->name + "'"));
    }
    return file;
}

Result<std::vector<LibraryRootSpec>> project_library_roots(const std::filesystem::path& project_file, const ProjectFile& file) {
    if (!project_file.is_absolute()) {
        return std::unexpected(invalid("project file '" + path_text(project_file) + "' must be an absolute path: the folder its libraries are relative to is not known"));
    }
    const std::filesystem::path folder = project_file.parent_path();
    std::vector<LibraryRootSpec> roots;
    roots.reserve(file.libraries.size());
    for (const ProjectLibrary& lib : file.libraries) {
        LibraryRootSpec spec;
        spec.name = lib.name;
        spec.path = (folder / std::filesystem::path(lib.path)).lexically_normal();
        spec.writable = lib.writable;
        roots.push_back(std::move(spec));
    }
    return roots;
}

}  // namespace spade::scene
