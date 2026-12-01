// editing/keymap_reader.cpp -- see keymap_reader.hpp.

#include "editing/keymap_reader.hpp"

#include <charconv>
#include <expected>
#include <cstddef>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace spade::editing::keymap {

namespace {

constexpr int kMaxDepth = 64;
constexpr std::size_t kMaxEntries = 100000;

[[nodiscard]] Error refuse(std::string text) { return Error{Code::invalid_argument, "keymap file: " + std::move(text)}; }

[[nodiscard]] Error refuse_at(const YAML::Mark& mark, const std::string& text) {
    if (mark.is_null()) return refuse(text);
    return refuse("line " + std::to_string(mark.line + 1) + ", column " + std::to_string(mark.column + 1) + ": " + text);
}

// A plain scalar is a number only when the WHOLE text is a JSON number: -?(0|[1-9][0-9]*)(.[0-9]+)?([eE][+-]?[0-9]+)?
[[nodiscard]] bool json_number(const std::string& s, double& out) {
    std::size_t i = 0;
    const std::size_t n = s.size();
    const auto digit = [&](std::size_t k) { return k < n && s[k] >= '0' && s[k] <= '9'; };
    if (i < n && s[i] == '-') ++i;
    if (!digit(i)) return false;
    if (s[i] == '0') {
        ++i;
    } else {
        while (digit(i)) ++i;
    }
    if (i < n && s[i] == '.') {
        ++i;
        if (!digit(i)) return false;
        while (digit(i)) ++i;
    }
    if (i < n && (s[i] == 'e' || s[i] == 'E')) {
        ++i;
        if (i < n && (s[i] == '+' || s[i] == '-')) ++i;
        if (!digit(i)) return false;
        while (digit(i)) ++i;
    }
    if (i != n) return false;
    const auto r = std::from_chars(s.data(), s.data() + n, out);
    return r.ec == std::errc{} && r.ptr == s.data() + n;
}

[[nodiscard]] Result<Value> convert(const YAML::Node& node, int depth, std::size_t& entries) {
    if (++entries > kMaxEntries) return std::unexpected(refuse("too many entries (more than 100000)"));
    if (depth > kMaxDepth) return std::unexpected(refuse("nested more than 64 deep"));
    switch (node.Type()) {
        case YAML::NodeType::Scalar: {
            const std::string& text = node.Scalar();
            if (node.Tag() != "?") return Value::make_string(text);  // quoted ("!") or tagged: text
            if (text == "true") return Value::make_bool(true);
            if (text == "false") return Value::make_bool(false);
            double d = 0.0;
            if (json_number(text, d)) return Value::make_number(d);
            return Value::make_string(text);
        }
        case YAML::NodeType::Sequence: {
            std::vector<Value> items;
            for (const YAML::Node item : node) {
                Result<Value> v = convert(item, depth + 1, entries);
                if (!v) return v;
                items.push_back(std::move(*v));
            }
            return Value::make_list(std::move(items));
        }
        case YAML::NodeType::Map: {
            std::vector<std::pair<std::string, Value>> pairs;
            for (const auto& kv : node) {
                if (!kv.first.IsScalar()) return std::unexpected(refuse_at(kv.first.Mark(), "a key must be text"));
                Result<Value> v = convert(kv.second, depth + 1, entries);
                if (!v) return v;
                pairs.emplace_back(kv.first.Scalar(), std::move(*v));
            }
            return Value::make_map(std::move(pairs));
        }
        case YAML::NodeType::Null:
        case YAML::NodeType::Undefined: return Value{};
    }
    return Value{};
}

}  // namespace

Result<Value> read_text(std::string_view text) {
    if (text.size() >= 3 && text.substr(0, 3) == "\xEF\xBB\xBF") text.remove_prefix(3);
    if (text.find_first_not_of(" \t\r\n") == std::string_view::npos) return std::unexpected(refuse("the file is empty"));
    std::vector<YAML::Node> documents;
    try {
        documents = YAML::LoadAll(std::string(text));
    } catch (const YAML::Exception& e) {
        return std::unexpected(refuse_at(e.mark, e.msg));
    }
    if (documents.empty()) return std::unexpected(refuse("the file is empty"));
    if (documents.size() > 1) return std::unexpected(refuse_at(documents[1].Mark(), "more than one document in the file"));
    std::size_t entries = 0;
    return convert(documents[0], 1, entries);
}

}  // namespace spade::editing::keymap
