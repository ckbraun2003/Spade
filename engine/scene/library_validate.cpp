// ---------------------------------------------------------------------------
// scene/library_validate.cpp -- validate_text(): the existing loader for a kind run on a
// document's text (scene/library_validate.hpp).
// ---------------------------------------------------------------------------
#include "scene/library_validate.hpp"

#include <charconv>
#include <string>
#include <string_view>

#include "scene/group_file.hpp"
#include "scene/library.hpp"
#include "scene/model_file.hpp"
#include "scene/object_file.hpp"
#include "scene/part_file.hpp"
#include "world/world_file.hpp"

namespace spade::scene {

namespace {

LibraryRefusal refuse(std::string code, std::string message, std::string field = {}, std::string path = {}) {
    LibraryRefusal r;
    r.code = std::move(code);
    r.message = std::move(message);
    r.field = std::move(field);
    r.path = std::move(path);
    return r;
}

const char* code_name(Code c) {
    switch (c) {
        case Code::invalid_argument: return "invalid_argument";
        case Code::capacity_exceeded: return "capacity_exceeded";
        case Code::not_found: return "not_found";
        case Code::io_error: return "io_error";
        case Code::schema_mismatch: return "schema_mismatch";
        case Code::internal: return "internal";
        case Code::unavailable: return "unavailable";
    }
    return "internal";
}

// The loaders end a message with " (line N, column M)" when they know the position.
void read_position(LibraryIssue& issue) {
    const std::string& m = issue.message;
    const std::size_t at = m.rfind(" (line ");
    if (at == std::string::npos) {
        return;
    }
    const char* p = m.data() + at + 7;
    const char* end = m.data() + m.size();
    uint32_t line = 0;
    const auto a = std::from_chars(p, end, line);
    if (a.ec != std::errc() || end - a.ptr < 9 || std::string_view(a.ptr, 9) != ", column ") {
        return;
    }
    uint32_t column = 0;
    const auto b = std::from_chars(a.ptr + 9, end, column);
    if (b.ec != std::errc() || b.ptr == end || *b.ptr != ')') {
        return;
    }
    issue.line = line;
    issue.column = column;
}

// Where the list token starts when "materials[" at `at` is exactly "materials[", "world.materials[" or "scene.materials[" at the message's start or right after a space;
// npos otherwise (so "world.sdf.node_materials[1]" is not one, nor "my_materials[").
std::size_t material_list_start(std::string_view m, std::size_t at) {
    const auto boundary = [&](std::size_t s) { return s == 0 || m[s - 1] == ' '; };
    if (boundary(at)) {
        return at;
    }
    for (const std::string_view prefix : {std::string_view("world."), std::string_view("scene.")}) {
        if (at >= prefix.size() && m.compare(at - prefix.size(), prefix.size(), prefix) == 0 && boundary(at - prefix.size())) {
            return at - prefix.size();
        }
    }
    return std::string_view::npos;
}

// The field path of a material's key, when the loader's message names one (a world's, a scene's or an object's material list): "world.materials[0] ('paint').pbr.metallic: ..."
// for a value, "missing required key 'k' in P" or "unknown key 'k' in P -- ..." for a mapping (the path is P.k). Any other message, a node's material index included, gives "".
std::string material_key_path_of(std::string_view m) {
    std::size_t list = m.find("materials[");
    std::size_t begin = std::string_view::npos;
    while (list != std::string_view::npos) {
        begin = material_list_start(m, list);
        if (begin != std::string_view::npos) {
            break;
        }
        list = m.find("materials[", list + 1);
    }
    if (begin == std::string_view::npos) {
        return {};
    }
    std::size_t end = list + 10;
    while (end < m.size() && m[end] >= '0' && m[end] <= '9') {
        ++end;
    }
    if (end >= m.size() || m[end] != ']') {
        return {};
    }
    ++end;
    if (m.compare(end, 3, " ('") == 0) {  // the material's name, as the readers print it
        const std::size_t close = m.find("')", end + 3);
        if (close == std::string_view::npos) {
            return {};
        }
        end = close + 2;
    }
    while (end < m.size() && m[end] == '.') {
        std::size_t next = end + 1;
        while (next < m.size() && ((m[next] >= 'a' && m[next] <= 'z') || (m[next] >= 'A' && m[next] <= 'Z') || (m[next] >= '0' && m[next] <= '9') || m[next] == '_')) {
            ++next;
        }
        if (next == end + 1) {
            break;
        }
        end = next;
    }
    std::string path(m.substr(begin, end - begin));
    for (const std::string_view lead : {std::string_view("missing required key '"), std::string_view("unknown key '")}) {
        if (m.compare(0, lead.size(), lead) != 0) {
            continue;
        }
        const std::size_t quote = m.find('\'', lead.size());
        if (quote != std::string_view::npos && m.compare(quote, 5, "' in ") == 0 && m.compare(quote + 5, path.size(), path) == 0) {
            path += "." + std::string(m.substr(lead.size(), quote - lead.size()));
        }
    }
    return path;
}

ValidationResult answer(const Error& e) {
    ValidationResult r;
    r.valid = false;
    LibraryIssue issue;
    issue.code = code_name(e.code);
    issue.message = e.context;
    read_position(issue);
    issue.path = material_key_path_of(issue.message);
    r.issues.push_back(std::move(issue));
    return r;
}

ValidationResult ok() {
    ValidationResult r;
    r.valid = true;
    return r;
}

template <class T>
ValidationResult of(const Result<T>& loaded) {
    return loaded ? ok() : answer(loaded.error());
}

}  // namespace

std::string material_key_path(std::string_view message) {
    return material_key_path_of(message);
}

LibraryResult<ValidationResult> validate_text(std::string_view text, const ValidateOptions& options) {
    const std::string& as = options.as;
    if (!options.base_dir.empty() && !options.base_dir.is_absolute()) {
        return std::unexpected(refuse("relative_path", "base_dir must be an absolute path", "base_dir",
                                      options.base_dir.string()));
    }
    if (as == "model") {
        return of(model_from_yaml(text, options.base_dir));
    }
    if (as == "object") {
        return of(object_from_yaml(text));
    }
    if (as == "group") {
        return of(group_from_yaml(text));
    }
    if (as == "world") {
        return of(world_from_yaml(text));
    }
    if (as == "part.motor") {
        return of(part_from_yaml(text, PartKind::motor));
    }
    if (as == "part.prop") {
        return of(part_from_yaml(text, PartKind::prop));
    }
    if (as == "part.esc") {
        return of(part_from_yaml(text, PartKind::esc));
    }
    if (as == "part.battery") {
        return of(part_from_yaml(text, PartKind::battery));
    }
    if (as == "index") {
        return of(library_from_yaml(text));
    }
    if (as == "drone") {
        return std::unexpected(refuse("not_implemented", "validating a drone entry is not built yet", "as"));
    }
    return std::unexpected(refuse("invalid_request",
                                  "'as' is one of model, object, group, world, part.motor, part.prop, part.esc, part.battery, "
                                  "index (drone is not built yet); got '" + as + "'",
                                  "as"));
}

}  // namespace spade::scene
