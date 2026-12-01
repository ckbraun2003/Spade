// The keymap's text reader (editing/keymap_reader.hpp; builder spec 4a): the compiled half beside the header-only module.
// It reads a keymap file (JSON, which is YAML 1.2, or a hand-written YAML one) into the neutral tree, through yaml-cpp,
// so the editor needs no parser of its own. What it must get right is what the validator cannot see afterwards: a
// repeated key still reaches the validator, a quoted "true" stays a string, a file that is not a file is refused with the
// line and column, and an alias bomb cannot eat the machine.

#include <gtest/gtest.h>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

#include "editing/keymap.hpp"
#include "editing/keymap_reader.hpp"

namespace {

namespace km = spade::editing::keymap;
using km::Value;
using spade::Result;

const std::filesystem::path kEditing = std::filesystem::path(SPADE_REPO_DIR) / "engine" / "editing";

[[nodiscard]] std::string read_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    EXPECT_TRUE(in.good()) << path.string();
    std::ostringstream ss;
    ss << in.rdbuf();
    std::string out;
    for (const char ch : ss.str()) {
        if (ch != '\r') out += ch;  // the repo marks the keymap files eol=lf; this is a belt for a clone that ignores it
    }
    return out;
}

// nlohmann's reading of a JSON text, as the neutral tree: the reference the library's reading is compared with. Read as
// ordered_json, so the entries keep the file's order as the library keeps them (plain json sorts an object's keys).
[[nodiscard]] Value from_json(const nlohmann::ordered_json& j) {
    if (j.is_boolean()) return Value::make_bool(j.get<bool>());
    if (j.is_number()) return Value::make_number(j.get<double>());
    if (j.is_string()) return Value::make_string(j.get<std::string>());
    if (j.is_array()) {
        std::vector<Value> items;
        for (const auto& e : j) items.push_back(from_json(e));
        return Value::make_list(std::move(items));
    }
    if (j.is_object()) {
        std::vector<std::pair<std::string, Value>> entries;
        for (const auto& [k, v] : j.items()) entries.emplace_back(k, from_json(v));
        return Value::make_map(std::move(entries));
    }
    return Value{};
}

[[nodiscard]] Value reference(std::string_view text) {
    const nlohmann::ordered_json j = nlohmann::ordered_json::parse(text, nullptr, /*allow_exceptions=*/false);
    EXPECT_FALSE(j.is_discarded()) << text;
    return from_json(j);
}

[[nodiscard]] Value read_ok(std::string_view text) {
    const Result<Value> v = km::read_text(text);
    EXPECT_TRUE(v.has_value()) << (v ? "" : v.error().context) << "\n" << text;
    return v ? *v : Value{};
}

[[nodiscard]] std::string refusal(std::string_view text) {
    const Result<Value> v = km::read_text(text);
    EXPECT_FALSE(v.has_value()) << "expected a refusal for: " << text;
    return v ? std::string() : v.error().context;
}

TEST(KeymapReader, TheShippedDefaultReadsToTheTreeAJsonReaderGives) {
    const std::string text = read_file(kEditing / "default.keymap.json");
    EXPECT_EQ(read_ok(text), reference(text));
    // And the module accepts it: the same keymap as the one the validator builds from the reference tree.
    const Result<km::Keymap> from_library = km::load(read_ok(text));
    const Result<km::Keymap> from_reference = km::load(reference(text));
    ASSERT_TRUE(from_library.has_value()) << from_library.error().context;
    ASSERT_TRUE(from_reference.has_value());
    EXPECT_EQ(*from_library, *from_reference);
}

TEST(KeymapReader, TheCanonicalWriterAndTheReaderAreInverses) {
    const std::string text = read_file(kEditing / "default.keymap.json");
    EXPECT_EQ(km::to_json(read_ok(text)), text) << "the default is in the canonical form";
    const Value v = reference(text);
    EXPECT_EQ(read_ok(km::to_json(v)), v);
}

TEST(KeymapReader, CompactIndentedTabbedCrlfAndBomFilesReadTheSame) {
    const std::string compact = R"({"keymap_version":1,"name":"x","contexts":{"world":{"tool_move":["W"],"duplicate":["Ctrl+D"]},"scene":{"yaw":[{"xinput":"left_stick_x","invert":true}]}}})";
    const Value want = reference(compact);
    EXPECT_EQ(read_ok(compact), want) << "minified, no space after a colon";
    const std::string tabbed =
        "{\n\t\"keymap_version\": 1,\n\t\"name\": \"x\",\n\t\"contexts\": {\n\t\t\"world\": {\"tool_move\": [\"W\"], \"duplicate\": [\"Ctrl+D\"]},\n\t\t\"scene\": {\"yaw\": [{\"xinput\": \"left_stick_x\", \"invert\": true}]}\n\t}\n}\n";
    EXPECT_EQ(read_ok(tabbed), want) << "indented with tabs";
    std::string crlf;
    for (const char ch : tabbed) {
        if (ch == '\n') crlf += '\r';
        crlf += ch;
    }
    EXPECT_EQ(read_ok(crlf), want) << "CRLF line ends";
    EXPECT_EQ(read_ok("\xEF\xBB\xBF" + tabbed), want) << "a UTF-8 byte order mark, as Notepad wrote one";
}

TEST(KeymapReader, ValuesKeepTheirKinds) {
    const Value v = read_ok(R"({"n": null, "t": true, "f": false, "i": 3, "x": -0.5, "e": 1e3, "big": 12345678901234567890,
        "qt": "true", "qi": "3", "empty": "", "u": "café", "esc": "a\"b\\c\nd\/e", "l": [], "m": {}})");
    ASSERT_EQ(v.kind, Value::Kind::map);
    const auto get = [&](std::string_view k) -> const Value& {
        const Value* p = v.find(k);
        static const Value none;
        EXPECT_NE(p, nullptr) << k;
        return p != nullptr ? *p : none;
    };
    EXPECT_EQ(get("n").kind, Value::Kind::null);
    EXPECT_EQ(get("t"), Value::make_bool(true));
    EXPECT_EQ(get("f"), Value::make_bool(false));
    EXPECT_EQ(get("i"), Value::make_number(3.0));
    EXPECT_EQ(get("x"), Value::make_number(-0.5));
    EXPECT_EQ(get("e"), Value::make_number(1000.0));
    EXPECT_EQ(get("big").kind, Value::Kind::number);
    EXPECT_EQ(get("qt"), Value::make_string("true")) << "a quoted true is text, not a bool";
    EXPECT_EQ(get("qi"), Value::make_string("3")) << "a quoted 3 is text, not a number";
    EXPECT_EQ(get("empty"), Value::make_string(""));
    EXPECT_EQ(get("u"), Value::make_string("caf\xC3\xA9")) << "\\u00e9 is its UTF-8";
    EXPECT_EQ(get("esc"), Value::make_string("a\"b\\c\nd/e"));
    EXPECT_EQ(get("l"), Value::make_list());
    EXPECT_EQ(get("m"), Value::make_map());
}

// What a hand-written YAML keymap may use: no quotes, a block layout. A plain word is text; only true and false are bools
// (YAML 1.2: yes and no are words), only a whole plain number is a number.
TEST(KeymapReader, AHandWrittenYamlFileIsRead) {
    const Value v = read_ok("keymap_version: 1\nname: Mine\ncontexts:\n  scene:\n    level: [R]\n    yaw_left: [Ctrl+A]\n    flag: yes\n    count: 0x10\n    ratio: 0.25\n");
    const Value* scene = v.find("contexts")->find("scene");
    ASSERT_NE(scene, nullptr);
    EXPECT_EQ(*scene->find("level"), Value::make_list({Value::make_string("R")}));
    EXPECT_EQ(*scene->find("yaw_left"), Value::make_list({Value::make_string("Ctrl+A")}));
    EXPECT_EQ(*scene->find("flag"), Value::make_string("yes"));
    EXPECT_EQ(*scene->find("count"), Value::make_string("0x10")) << "hex is not a JSON number";
    EXPECT_EQ(*scene->find("ratio"), Value::make_number(0.25));
    EXPECT_EQ(*v.find("keymap_version"), Value::make_number(1.0));
}

// A repeated key reaches the validator, which refuses it by name. If the reader folded it, a file naming one action twice
// would load with one of them silently dropped.
TEST(KeymapReader, ARepeatedKeyStillReachesTheValidator) {
    const Value v = read_ok(R"({"keymap_version": 1, "name": "x", "contexts": {"scene": {"level": ["R"], "level": ["T"]}}})");
    const Value* scene = v.find("contexts")->find("scene");
    ASSERT_NE(scene, nullptr);
    ASSERT_EQ(scene->map.size(), 2u) << "both entries, in file order";
    EXPECT_EQ(scene->map[0].second, Value::make_list({Value::make_string("R")}));
    EXPECT_EQ(scene->map[1].second, Value::make_list({Value::make_string("T")}));
    const Result<km::Keymap> k = km::load(v);
    ASSERT_FALSE(k.has_value());
    EXPECT_EQ(k.error().context, "keymap: scene: level: listed twice");
    const Value top = read_ok(R"({"keymap_version": 1, "keymap_version": 1, "name": "x", "contexts": {}})");
    EXPECT_EQ(top.map.size(), 4u);
}

TEST(KeymapReader, AFileThatIsNotAFileIsRefusedWithItsLineAndColumn) {
    EXPECT_EQ(refusal(""), "keymap file: the file is empty");
    EXPECT_EQ(refusal("  \n\t\n"), "keymap file: the file is empty");
    const std::regex located(R"(^keymap file: line (\d+), column (\d+): .+)");
    std::smatch m;
    // A flow map never closed, the fault at the end.
    const std::string open = refusal("{\n  \"a\": 1,\n  \"b\": [1, 2\n}\n");
    ASSERT_TRUE(std::regex_match(open, m, located)) << open;
    EXPECT_GE(std::stoi(m[1]), 3) << open;
    EXPECT_LE(std::stoi(m[1]), 4) << open;
    // A quoted string never closed.
    const std::string quote = refusal("{\"a\": \"abc}\n");
    ASSERT_TRUE(std::regex_match(quote, m, located)) << quote;
    // Two documents are not one file.
    const std::string two = refusal("a: 1\n---\nb: 2\n");
    EXPECT_NE(two.find("keymap file: "), std::string::npos) << two;
    EXPECT_NE(two.find("more than one"), std::string::npos) << two;
    // A key that is not text.
    const std::string complex = refusal("{[1, 2]: 3}");
    ASSERT_TRUE(std::regex_match(complex, m, located)) << complex;
    EXPECT_NE(complex.find("a key must be text"), std::string::npos) << complex;
    // Nested past the limit.
    EXPECT_EQ(refusal(std::string(65, '[') + std::string(65, ']')), "keymap file: nested more than 64 deep");
    EXPECT_TRUE(km::read_text(std::string(64, '[') + std::string(64, ']')).has_value()) << "64 deep is allowed";
}

// An anchor and its aliases make a few characters stand for an enormous tree (the billion-laughs shape). The reader's
// budget stops it before it eats the memory.
TEST(KeymapReader, AnAliasBombIsRefusedNotExpanded) {
    // Seven lists, each nine references to the one before: 9^7, about 4.8 million leaves, from under 200 characters.
    std::string bomb = "[&a [x, x, x, x, x, x, x, x, x]";
    std::string previous = "a";
    for (const char* name : {"b", "c", "d", "e", "f", "g"}) {
        bomb += std::string(", &") + name + " [";
        for (int i = 0; i < 9; ++i) bomb += std::string(i == 0 ? "" : ", ") + "*" + previous;
        bomb += "]";
        previous = name;
    }
    bomb += "]";
    EXPECT_LT(bomb.size(), 400u);
    EXPECT_EQ(refusal(bomb), "keymap file: too many entries (more than 100000)");
}

}  // namespace
