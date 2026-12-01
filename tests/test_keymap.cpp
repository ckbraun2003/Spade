// The keymap module (editing/keymap.hpp; builder spec 4a, BLD-312): the shipped default (layout A) loads and is in the
// canonical JSON form; JSON read as JSON and as YAML is the same tree; a user's file overrides one binding and nothing
// else; every refusal is by name and path; the JSON Schema and the validator accept and refuse the same example files.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <limits>
#include <regex>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include "editing/keymap.hpp"

namespace {

namespace km = spade::editing::keymap;
using km::Context;
using km::Input;
using km::Value;
using spade::Result;

const std::filesystem::path kEditing = std::filesystem::path(SPADE_REPO_DIR) / "engine" / "editing";

// A file's text, with the line ends a checkout on Windows may have given it taken back to LF (the repo marks the
// keymap files eol=lf, so this is a belt for a clone that ignores it).
[[nodiscard]] std::string read_text(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    EXPECT_TRUE(in.good()) << path.string();
    std::ostringstream ss;
    ss << in.rdbuf();
    std::string s = ss.str();
    std::string out;
    for (const char ch : s) {
        if (ch != '\r') out += ch;
    }
    return out;
}

[[nodiscard]] Value from_json(const nlohmann::json& j) {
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

[[nodiscard]] Value parse_json(std::string_view text) {
    const nlohmann::json j = nlohmann::json::parse(text, nullptr, /*allow_exceptions=*/false);
    EXPECT_FALSE(j.is_discarded()) << text;
    return from_json(j);
}

// yaml-cpp's tree as the neutral tree: a quoted scalar is a string, a plain one a bool, a number or a string.
[[nodiscard]] Value from_yaml(const YAML::Node& n) {
    if (n.IsNull()) return Value{};
    if (n.IsSequence()) {
        std::vector<Value> items;
        for (const YAML::Node e : n) items.push_back(from_yaml(e));
        return Value::make_list(std::move(items));
    }
    if (n.IsMap()) {
        std::vector<std::pair<std::string, Value>> entries;
        for (const auto& kv : n) entries.emplace_back(kv.first.as<std::string>(), from_yaml(kv.second));
        return Value::make_map(std::move(entries));
    }
    const std::string text = n.Scalar();
    if (n.Tag() == "!") return Value::make_string(text);  // quoted
    if (text == "true" || text == "false") return Value::make_bool(text == "true");
    try {
        std::size_t used = 0;
        const double d = std::stod(text, &used);
        if (used == text.size()) return Value::make_number(d);
    } catch (...) {  // not a number: a plain string
    }
    return Value::make_string(text);
}

[[nodiscard]] Value default_tree() { return parse_json(read_text(kEditing / "default.keymap.json")); }

[[nodiscard]] km::Keymap default_map() {
    const Result<km::Keymap> k = km::load(default_tree());
    EXPECT_TRUE(k.has_value()) << (k ? "" : k.error().context);
    return k ? *k : km::Keymap{};
}

[[nodiscard]] Input key(std::string_view text) {
    // The parser is the module's: one line through a one-binding map.
    Value in = Value::make_map({{"keymap_version", Value::make_number(1)},
                                {"contexts", Value::make_map({{"world", Value::make_map({{"tool_move", Value::make_list({Value::make_string(std::string(text))})}})}})}});
    const Result<km::Keymap> k = km::load(in, km::LoadMode::partial);
    EXPECT_TRUE(k.has_value()) << (k ? "" : k.error().context);
    return k && !k->in(Context::world).empty() && !k->in(Context::world)[0].inputs.empty() ? k->in(Context::world)[0].inputs[0] : Input{};
}

// A user file over the default: the one action's inputs.
[[nodiscard]] Value user_file(std::string_view context, std::string_view action, std::vector<Value> inputs) {
    return Value::make_map(
        {{"keymap_version", Value::make_number(1)},
         {"contexts", Value::make_map({{std::string(context), Value::make_map({{std::string(action), Value::make_list(std::move(inputs))}})}})}});
}

[[nodiscard]] Value str(std::string_view s) { return Value::make_string(std::string(s)); }

[[nodiscard]] std::string refusal_of(const Result<km::Keymap>& r) {
    EXPECT_FALSE(r.has_value()) << "expected a refusal";
    return r ? std::string() : r.error().context;
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------
// The shipped default (layout A).
// ---------------------------------------------------------------------------------------------------------------------
TEST(Keymap, TheShippedDefaultLoadsAsLayoutA) {
    const km::Keymap d = default_map();
    EXPECT_EQ(d.version, 1);
    EXPECT_EQ(d.name, "Layout A");
    const auto bound = [&](Context c, std::string_view action) -> std::string {
        const km::Binding* b = d.find(c, action);
        if (b == nullptr || b->inputs.empty()) return "";
        std::string out;
        for (const Input& in : b->inputs) out += (out.empty() ? "" : ", ") + km::describe(in);
        return out;
    };
    EXPECT_EQ(bound(Context::global, "view_mode_next"), "Tab");
    EXPECT_EQ(bound(Context::world, "tool_move"), "W");
    EXPECT_EQ(bound(Context::world, "tool_rotate"), "E");
    EXPECT_EQ(bound(Context::world, "tool_scale"), "R");
    EXPECT_EQ(bound(Context::world, "tool_select"), "Q");
    EXPECT_EQ(bound(Context::world, "frame_selection"), "F");
    EXPECT_EQ(bound(Context::world, "duplicate"), "Ctrl+D");
    EXPECT_EQ(bound(Context::world, "delete"), "Delete");
    EXPECT_EQ(bound(Context::scene, "throttle_up"), "W");
    EXPECT_EQ(bound(Context::scene, "throttle_down"), "S");
    EXPECT_EQ(bound(Context::scene, "yaw_left"), "A");
    EXPECT_EQ(bound(Context::scene, "yaw_right"), "D");
    EXPECT_EQ(bound(Context::scene, "pitch_up"), "Up");
    EXPECT_EQ(bound(Context::scene, "pitch_down"), "Down");
    EXPECT_EQ(bound(Context::scene, "roll_left"), "Left");
    EXPECT_EQ(bound(Context::scene, "roll_right"), "Right");
    EXPECT_EQ(bound(Context::scene, "level"), "R") << "R is scale in World and level in Scene: different contexts";
    for (const char* not_spades : {"arm", "disarm", "flight_mode_toggle"}) {
        EXPECT_EQ(d.find(Context::scene, not_spades), nullptr) << not_spades << ": Spade's editor does not perform it";
    }
    EXPECT_EQ(bound(Context::scene, "throttle"), "xinput left_stick_y");
    EXPECT_EQ(bound(Context::scene, "yaw"), "xinput left_stick_x");
    EXPECT_EQ(bound(Context::scene, "pitch"), "xinput right_stick_y");
    EXPECT_EQ(bound(Context::scene, "roll"), "xinput right_stick_x");
    // Space is Spade's own: the editor's one arm key, in Spade's namespace.
    EXPECT_EQ(bound(Context::scene, "spade.arm"), "Space");
    EXPECT_FALSE(d.find(Context::scene, "spade.arm")->foreign);
}

// Spade's default holds no other host's names: every prefixed action in it is spade.*, so a host's own actions come from
// the host's own keymap file layered over it.
TEST(Keymap, TheShippedDefaultNamesOnlySpadeActions) {
    const km::Keymap d = default_map();
    std::size_t prefixed = 0;
    for (const Context c : km::kContexts) {
        for (const km::Binding& b : d.in(c)) {
            if (b.action.find('.') == std::string::npos) continue;
            ++prefixed;
            EXPECT_EQ(b.action.rfind("spade.", 0), 0u) << b.action;
        }
    }
    EXPECT_GE(prefixed, 1u) << "spade.arm at least";
    EXPECT_EQ(read_text(kEditing / "default.keymap.json").find("kat"), std::string::npos) << "no KAT name in Spade's file";
}

// A host defines its own actions in its own namespace and layers its file over the default: the same module, the same
// merge. KAT's file adds kat.play_pause on Space; under Spade the same layered file carries it, under KAT spade.arm is the
// carried one, and neither counts the other's in a clash.
TEST(Keymap, AHostLayersItsOwnNamespaceOverTheDefault) {
    const Value host_file = user_file("scene", "kat.play_pause", {str("Space")});
    // The host's own view: its namespace is its own.
    const Result<km::Keymap> kat_default = km::load(default_tree(), km::LoadMode::complete, "kat");
    ASSERT_TRUE(kat_default.has_value()) << kat_default.error().context;
    EXPECT_TRUE(kat_default->find(Context::scene, "spade.arm")->foreign);
    const Result<km::Keymap> kat_layer = km::load(host_file, km::LoadMode::partial, "kat");
    ASSERT_TRUE(kat_layer.has_value()) << kat_layer.error().context;
    EXPECT_FALSE(kat_layer->find(Context::scene, "kat.play_pause")->foreign);
    const Result<km::Keymap> kat = km::merge(*kat_default, *kat_layer);
    ASSERT_TRUE(kat.has_value()) << kat.error().context;
    EXPECT_EQ(km::action_for(*kat, Context::scene, key("Space")), "kat.play_pause") << "KAT's Space; spade.arm is carried, never answers";
    // Spade reading the same layered file: kat.play_pause is carried.
    const Result<km::Keymap> spade_layer = km::load(host_file, km::LoadMode::partial, "spade");
    ASSERT_TRUE(spade_layer.has_value());
    EXPECT_TRUE(spade_layer->find(Context::scene, "kat.play_pause")->foreign);
    const Result<km::Keymap> spade = km::merge(default_map(), *spade_layer);
    ASSERT_TRUE(spade.has_value()) << spade.error().context;
    EXPECT_EQ(km::action_for(*spade, Context::scene, key("Space")), "spade.arm");
    // KAT's pad buttons are KAT's own actions in its own file, not Spade's catalogue's: carried by Spade, answering in KAT.
    const Value kat_pad = Value::make_map(
        {{"keymap_version", Value::make_number(1)},
         {"contexts", Value::make_map({{"scene", Value::make_map({{"kat.arm", Value::make_list({Value::make_map({{"xinput", str("a")}})})},
                                                                    {"kat.flight_mode_toggle", Value::make_list({Value::make_map({{"xinput", str("y")}})})}})}})}});
    Input pad_a;
    pad_a.kind = Input::Kind::xinput;
    pad_a.name = "a";
    const Result<km::Keymap> kat_pad_layer = km::load(kat_pad, km::LoadMode::partial, "kat");
    ASSERT_TRUE(kat_pad_layer.has_value()) << kat_pad_layer.error().context;
    const Result<km::Keymap> kat_with_pad = km::merge(*kat_default, *kat_pad_layer);
    ASSERT_TRUE(kat_with_pad.has_value()) << kat_with_pad.error().context;
    EXPECT_EQ(km::action_for(*kat_with_pad, Context::scene, pad_a), "kat.arm");
    const Result<km::Keymap> spade_pad_layer = km::load(kat_pad, km::LoadMode::partial, "spade");
    ASSERT_TRUE(spade_pad_layer.has_value()) << spade_pad_layer.error().context;
    EXPECT_TRUE(spade_pad_layer->find(Context::scene, "kat.arm")->foreign);
    const Result<km::Keymap> spade_with_pad = km::merge(default_map(), *spade_pad_layer);
    ASSERT_TRUE(spade_with_pad.has_value()) << spade_with_pad.error().context;
    EXPECT_FALSE(km::action_for(*spade_with_pad, Context::scene, pad_a).has_value()) << "KAT's pad button never answers in Spade";
    // The unprefixed names KAT's file does not use are refused, not carried: they are not in Spade's catalogue.
    EXPECT_EQ(refusal_of(km::load(user_file("scene", "arm", {Value::make_map({{"xinput", str("a")}})}), km::LoadMode::partial)),
              "keymap: scene: arm: unknown action");
    // Any namespace: a third host's.
    const Result<km::Keymap> acme = km::load(user_file("world", "acme.zoom_all", {str("Home")}), km::LoadMode::partial, "acme");
    ASSERT_TRUE(acme.has_value()) << acme.error().context;
    EXPECT_FALSE(acme->find(Context::world, "acme.zoom_all")->foreign);
}

TEST(Keymap, TheDefaultFileIsInTheCanonicalJsonForm) {
    const std::string text = read_text(kEditing / "default.keymap.json");
    EXPECT_EQ(km::to_json(default_tree()), text) << "the default is stored exactly as the module writes it";
    EXPECT_EQ(km::to_json(km::to_value(default_map())), text) << "load, then write: the same bytes";
}

// JSON is valid YAML 1.2: the same bytes read by a JSON reader and by the YAML reader are one tree.
TEST(Keymap, TheDefaultFileLoadsThroughTheJsonReaderAndTheYamlReaderToTheSameTree) {
    const std::string text = read_text(kEditing / "default.keymap.json");
    const Value from_json_reader = parse_json(text);
    const Value from_yaml_reader = from_yaml(YAML::Load(text));
    EXPECT_EQ(from_json_reader, from_yaml_reader);
    EXPECT_EQ(km::to_json(from_yaml_reader), text);
    const Result<km::Keymap> via_yaml = km::load(from_yaml_reader);
    ASSERT_TRUE(via_yaml.has_value()) << via_yaml.error().context;
    EXPECT_EQ(*via_yaml, default_map());
}

// A hand-written YAML keymap is read too (YAML is the superset).
TEST(Keymap, AHandWrittenYamlKeymapIsRead) {
    const Value tree = from_yaml(YAML::Load(
        "keymap_version: 1\n"
        "name: Mine\n"
        "contexts:\n"
        "  world:\n"
        "    tool_move: [\"G\"]\n"
        "    tool_rotate:\n"
        "      - \"Ctrl+E\"\n"));
    const Result<km::Keymap> k = km::load(tree);
    ASSERT_TRUE(k.has_value()) << k.error().context;
    EXPECT_EQ(k->name, "Mine");
    EXPECT_EQ(km::describe(k->find(Context::world, "tool_move")->inputs.at(0)), "G");
    EXPECT_EQ(km::describe(k->find(Context::world, "tool_rotate")->inputs.at(0)), "Ctrl+E");
}

// ---------------------------------------------------------------------------------------------------------------------
// A user's file: it changes what it names and nothing else.
// ---------------------------------------------------------------------------------------------------------------------
TEST(Keymap, AUserOverrideChangesOneBindingAndNothingElse) {
    const km::Keymap d = default_map();
    const Result<km::Keymap> user = km::load(user_file("scene", "throttle_up", {str("T")}), km::LoadMode::partial);
    ASSERT_TRUE(user.has_value()) << user.error().context;
    const Result<km::Keymap> merged = km::merge(d, *user);
    ASSERT_TRUE(merged.has_value()) << merged.error().context;
    EXPECT_EQ(merged->find(Context::scene, "throttle_up")->inputs, std::vector<Input>{key("T")});
    km::Keymap expected = d;
    for (km::Binding& b : expected.in(Context::scene)) {
        if (b.action == "throttle_up") b.inputs = {key("T")};
    }
    EXPECT_EQ(*merged, expected) << "every other binding is the default's";
    // W, freed by the first override, is free for another action; over the bare default it is still throttle_up's.
    const Result<km::Keymap> second = km::load(user_file("scene", "yaw_left", {str("W")}), km::LoadMode::partial);
    ASSERT_TRUE(second.has_value());
    const Result<km::Keymap> both = km::merge(*merged, *second);
    ASSERT_TRUE(both.has_value()) << both.error().context;
    EXPECT_EQ(both->find(Context::scene, "yaw_left")->inputs, std::vector<Input>{key("W")});
    const Result<km::Keymap> over_default = km::merge(d, *second);
    ASSERT_FALSE(over_default.has_value()) << "W is still throttle_up's in the default";
    EXPECT_EQ(over_default.error().context, "keymap: scene: W is bound to both throttle_up and yaw_left");
}

TEST(Keymap, AnEmptyListUnbindsAndTheFreedKeyCanBeTakenByAnother) {
    const km::Keymap d = default_map();
    Value both = Value::make_map({{"keymap_version", Value::make_number(1)},
                                  {"contexts", Value::make_map({{"scene", Value::make_map({{"throttle_up", Value::make_list()},
                                                                                           {"yaw_left", Value::make_list({str("W")})}})}})}});
    const Result<km::Keymap> user = km::load(both, km::LoadMode::partial);
    ASSERT_TRUE(user.has_value()) << user.error().context;
    const Result<km::Keymap> merged = km::merge(d, *user);
    ASSERT_TRUE(merged.has_value()) << merged.error().context;
    EXPECT_TRUE(merged->find(Context::scene, "throttle_up")->inputs.empty()) << "unbound, said explicitly";
    EXPECT_EQ(merged->find(Context::scene, "yaw_left")->inputs, std::vector<Input>{key("W")});
}

TEST(Keymap, AnOverrideThatTakesAnInputTheDefaultStillGivesAnotherActionIsRefusedNamingBoth) {
    const km::Keymap d = default_map();
    const Result<km::Keymap> user = km::load(user_file("scene", "yaw_left", {str("W")}), km::LoadMode::partial);
    ASSERT_TRUE(user.has_value());
    const Result<km::Keymap> merged = km::merge(d, *user);
    ASSERT_FALSE(merged.has_value());
    EXPECT_EQ(merged.error().context, "keymap: scene: W is bound to both throttle_up and yaw_left");
    EXPECT_EQ(merged.error().code, spade::Code::invalid_argument);
    // The caller keeps the default: merge left it as it was.
    EXPECT_EQ(d, default_map());
}

// ---------------------------------------------------------------------------------------------------------------------
// Refusals, by name and path.
// ---------------------------------------------------------------------------------------------------------------------
TEST(Keymap, EveryRefusalNamesItsPath) {
    struct Case {
        std::string label;
        std::string json;
        std::string want;
    };
    const std::string head = R"("keymap_version": 1, "name": "x", )";
    const std::vector<Case> cases = {
        {"not a map", "[1]", "keymap: the file is not a map"},
        {"no version", R"({"name": "x", "contexts": {}})", "keymap: keymap_version: missing"},
        {"wrong version", R"({"keymap_version": 2, "name": "x", "contexts": {}})", "keymap: keymap_version: not supported (this reads 1)"},
        {"fractional version", R"({"keymap_version": 1.5, "name": "x", "contexts": {}})", "keymap: keymap_version: not supported (this reads 1)"},
        {"no name", R"({"keymap_version": 1, "contexts": {}})", "keymap: name: missing"},
        {"name not a string", R"({"keymap_version": 1, "name": 3, "contexts": {}})", "keymap: name: must be a string"},
        {"no contexts", R"({"keymap_version": 1, "name": "x"})", "keymap: contexts: missing"},
        {"unknown top key", "{" + head + R"("contexts": {}, "colour": 1})", "keymap: colour: unknown key"},
        {"unknown context", "{" + head + R"("contexts": {"pilot": {}}})", "keymap: contexts: pilot: unknown context (global, world, scene)"},
        {"unknown action", "{" + head + R"("contexts": {"scene": {"pilot_thrust": ["W"]}}})", "keymap: scene: pilot_thrust: unknown action"},
        {"an action of another context", "{" + head + R"("contexts": {"world": {"throttle_up": ["W"]}}})", "keymap: world: throttle_up: unknown action"},
        {"inputs not a list", "{" + head + R"("contexts": {"scene": {"level": "R"}}})", "keymap: scene: level: must be a list of inputs (an empty list is unbound)"},
        {"unknown key name", "{" + head + R"("contexts": {"scene": {"level": ["w"]}}})", "keymap: scene: level: input 1: unknown key 'w'"},
        {"unknown modifier", "{" + head + R"("contexts": {"scene": {"level": ["Super+W"]}}})", "keymap: scene: level: input 1: unknown key 'Super+W'"},
        {"repeated modifier", "{" + head + R"("contexts": {"scene": {"level": ["Ctrl+Ctrl+W"]}}})", "keymap: scene: level: input 1: key 'Ctrl+Ctrl+W' repeats Ctrl"},
        {"unknown xinput control", "{" + head + R"("contexts": {"scene": {"level": [{"xinput": "turbo"}]}}})", "keymap: scene: level: input 1: unknown xinput control 'turbo'"},
        {"hid axis out of range", "{" + head + R"("contexts": {"scene": {"yaw": [{"hid_axis": 16}]}}})", "keymap: scene: yaw: input 1: hid_axis must be a whole number 0 to 15"},
        {"hid button not whole", "{" + head + R"("contexts": {"scene": {"level": [{"hid_button": 1.5}]}}})", "keymap: scene: level: input 1: hid_button must be a whole number 0 to 127"},
        {"two device fields", "{" + head + R"("contexts": {"scene": {"level": [{"xinput": "a", "hid_button": 1}]}}})", "keymap: scene: level: input 1: a device input has exactly one of xinput, hid_axis, hid_button"},
        {"no device field", "{" + head + R"("contexts": {"scene": {"level": [{"invert": true}]}}})", "keymap: scene: level: input 1: a device input has exactly one of xinput, hid_axis, hid_button"},
        {"unknown input field", "{" + head + R"("contexts": {"scene": {"level": [{"xinput": "a", "turbo": 1}]}}})", "keymap: scene: level: input 1: unknown field 'turbo'"},
        {"invert on a button", "{" + head + R"("contexts": {"scene": {"level": [{"xinput": "a", "invert": true}]}}})", "keymap: scene: level: input 1: invert is only for an axis"},
        {"a ramp field (the throttle is always a rate)", "{" + head + R"("contexts": {"scene": {"throttle": [{"xinput": "left_stick_y", "ramp": true}]}}})", "keymap: scene: throttle: input 1: unknown field 'ramp'"},
        {"input twice", "{" + head + R"("contexts": {"scene": {"level": ["R", "R"]}}})", "keymap: scene: level: R listed twice"},
        {"a clash in one context", "{" + head + R"("contexts": {"scene": {"yaw_left": ["A"], "yaw_right": ["A"]}}})", "keymap: scene: A is bound to both yaw_left and yaw_right"},
        {"a clash with global", "{" + head + R"("contexts": {"global": {"view_mode_next": ["Tab"]}, "world": {"tool_move": ["Tab"]}}})", "keymap: world: Tab is bound to both view_mode_next (global) and tool_move"},
        {"a clash across spellings of one input", "{" + head + R"("contexts": {"scene": {"yaw_left": ["Ctrl+Shift+A"], "yaw_right": ["Shift+Ctrl+A"]}}})", "keymap: scene: Ctrl+Shift+A is bound to both yaw_left and yaw_right"},
    };
    for (const Case& c : cases) {
        EXPECT_EQ(refusal_of(km::load(parse_json(c.json))), c.want) << c.label;
    }
    // A JSON reader folds a repeated key before the module sees it (nlohmann keeps the last), so the tree is built by
    // hand: a reader that keeps file order, as the YAML one can, hands the module exactly this.
    const Value twice = Value::make_map(
        {{"keymap_version", Value::make_number(1)},
         {"name", str("x")},
         {"contexts", Value::make_map({{"scene", Value::make_map({{"level", Value::make_list({str("R")})},
                                                                    {"level", Value::make_list({str("T")})}})}})}});
    EXPECT_EQ(refusal_of(km::load(twice)), "keymap: scene: level: listed twice") << "an action listed twice";
}

TEST(Keymap, ARefusedFileLoadsNothingFromItselfAndTheDefaultStillLoads) {
    // The caller's rule: a refused user file is not merged; the default alone is the keymap.
    const Result<km::Keymap> bad = km::load(user_file("scene", "pilot_thrust", {str("W")}), km::LoadMode::partial);
    ASSERT_FALSE(bad.has_value());
    EXPECT_EQ(bad.error().context, "keymap: scene: pilot_thrust: unknown action");
    EXPECT_EQ(default_map().find(Context::scene, "throttle_up")->inputs, std::vector<Input>{key("W")});
}

TEST(Keymap, AnotherEditorsPrefixedActionsAreCarriedNotChecked) {
    // kat.* is another host's: Spade carries it, never counts it in a clash and never answers a key with it; a host
    // reading the same file with its own prefix sees spade.* as the foreign one.
    const Value tree = parse_json(R"({"keymap_version": 1, "name": "x", "contexts": {"scene": {
        "level": ["R"], "kat.play_pause": ["R"], "spade.arm": ["Space"], "kat.other": ["Space"]}}})");
    const Result<km::Keymap> spade = km::load(tree, km::LoadMode::complete, "spade");
    ASSERT_TRUE(spade.has_value()) << spade.error().context;
    EXPECT_TRUE(spade->find(Context::scene, "kat.play_pause")->foreign);
    EXPECT_FALSE(spade->find(Context::scene, "spade.arm")->foreign);
    EXPECT_EQ(km::action_for(*spade, Context::scene, key("R")), "level") << "KAT's action on R never answers in Spade";
    EXPECT_EQ(km::action_for(*spade, Context::scene, key("Space")), "spade.arm");
    // Seen from kat the same tree is NOT fine: kat.play_pause is its own, and R is level's too.
    const Result<km::Keymap> kat_refuses = km::load(tree, km::LoadMode::complete, "kat");
    ASSERT_FALSE(kat_refuses.has_value());
    EXPECT_EQ(kat_refuses.error().context, "keymap: scene: R is bound to both kat.play_pause and level");
    const Value kat_tree = parse_json(R"({"keymap_version": 1, "name": "x", "contexts": {"scene": {
        "level": ["R"], "kat.play_pause": ["P"], "spade.arm": ["Space"], "kat.other": ["Space"]}}})");
    const Result<km::Keymap> kat = km::load(kat_tree, km::LoadMode::complete, "kat");
    ASSERT_TRUE(kat.has_value()) << kat.error().context;
    EXPECT_TRUE(kat->find(Context::scene, "spade.arm")->foreign);
    EXPECT_EQ(km::action_for(*kat, Context::scene, key("Space")), "kat.other") << "spade.arm is carried, never answers in kat";
    // A user who binds a catalogue action to the key spade.arm uses is refused, both actions named.
    const Result<km::Keymap> user = km::load(user_file("scene", "yaw_left", {str("Space")}), km::LoadMode::partial);
    ASSERT_TRUE(user.has_value());
    const Result<km::Keymap> merged = km::merge(default_map(), *user);
    ASSERT_FALSE(merged.has_value());
    EXPECT_EQ(merged.error().context, "keymap: scene: Space is bound to both spade.arm and yaw_left");
    // A malformed prefix is not a prefixed action.
    EXPECT_EQ(refusal_of(km::load(parse_json(R"({"keymap_version": 1, "name": "x", "contexts": {"scene": {"Kat.play": ["F5"]}}})"))),
              "keymap: scene: Kat.play: unknown action");
}

// ---------------------------------------------------------------------------------------------------------------------
// Lookup and the keyboard-only editor.
// ---------------------------------------------------------------------------------------------------------------------
TEST(Keymap, AKeyDoesTheActionOfTheModeItIsPressedInThenGlobals) {
    const km::Keymap d = default_map();
    EXPECT_EQ(km::action_for(d, Context::world, key("W")), "tool_move");
    EXPECT_EQ(km::action_for(d, Context::scene, key("W")), "throttle_up");
    EXPECT_EQ(km::action_for(d, Context::world, key("R")), "tool_scale");
    EXPECT_EQ(km::action_for(d, Context::scene, key("R")), "level");
    EXPECT_EQ(km::action_for(d, Context::world, key("Tab")), "view_mode_next");
    EXPECT_EQ(km::action_for(d, Context::scene, key("Tab")), "view_mode_next");
    EXPECT_EQ(km::action_for(d, Context::world, key("Ctrl+D")), "duplicate");
    EXPECT_FALSE(km::action_for(d, Context::world, key("D")).has_value()) << "D alone is not Ctrl+D";
    EXPECT_FALSE(km::action_for(d, Context::global, key("W")).has_value());
}

TEST(Keymap, ADevicePadInputIsKeptAndAKeyboardOnlyEditorNamesWhatItSkips) {
    const km::Keymap d = default_map();
    const std::vector<std::string> skipped = km::unsupported_inputs(d);
    ASSERT_EQ(skipped.size(), 4u) << "the four axes";
    EXPECT_NE(std::find(skipped.begin(), skipped.end(), "keymap: scene: throttle: xinput left_stick_y is not supported by this editor (keyboard only), skipped"), skipped.end());
    // The pad inputs the default carries never answer a key press.
    Input pad;
    pad.kind = Input::Kind::xinput;
    pad.name = "left_stick_y";
    EXPECT_EQ(km::action_for(d, Context::scene, pad), "throttle") << "a pad input still finds its action (a pad editor)";
}

// ---------------------------------------------------------------------------------------------------------------------
// The canonical writer.
// ---------------------------------------------------------------------------------------------------------------------
TEST(Keymap, TheCanonicalJsonHasSortedKeysTwoSpacesAndInlinePlainLists) {
    const Value v = Value::make_map({{"b", Value::make_list({str("x"), Value::make_map({{"z", Value::make_bool(true)}, {"a", Value::make_number(2)}})})},
                                     {"a", Value::make_map({{"k", Value::make_list()}, {"j", Value::make_map()}})},
                                     {"c", Value::make_number(0.5)},
                                     {"d", Value{}}});
    EXPECT_EQ(km::to_json(v),
              "{\n"
              "  \"a\": {\n"
              "    \"j\": {},\n"
              "    \"k\": []\n"
              "  },\n"
              "  \"b\": [\"x\", {\"a\": 2, \"z\": true}],\n"
              "  \"c\": 0.5,\n"
              "  \"d\": null\n"
              "}\n");
    EXPECT_EQ(km::to_json(Value::make_string("a\"b\\c\nd\te\x01")), "\"a\\\"b\\\\c\\nd\\te\\u0001\"\n");
    EXPECT_EQ(km::to_json(Value::make_number(-3)), "-3\n");
    EXPECT_EQ(km::to_json(Value::make_list({Value::make_list({Value::make_number(1)})})), "[\n  [1]\n]\n") << "a list of lists is not inlined";
}

TEST(Keymap, AnEditedKeymapIsWrittenAndReadBackTheSame) {
    const Result<km::Keymap> user = km::load(user_file("scene", "throttle_up", {str("Shift+T"), Value::make_map({{"hid_button", Value::make_number(5)}})}), km::LoadMode::partial);
    ASSERT_TRUE(user.has_value()) << user.error().context;
    const std::string text = km::to_json(km::to_value(*user));
    EXPECT_EQ(text,
              "{\n"
              "  \"contexts\": {\n"
              "    \"scene\": {\n"
              "      \"throttle_up\": [\"Shift+T\", {\"hid_button\": 5}]\n"
              "    }\n"
              "  },\n"
              "  \"keymap_version\": 1\n"
              "}\n");
    const Result<km::Keymap> back = km::load(parse_json(text), km::LoadMode::partial);
    ASSERT_TRUE(back.has_value()) << back.error().context;
    EXPECT_EQ(*back, *user);
}

// ---------------------------------------------------------------------------------------------------------------------
// What the pilot axes MEAN (Mode 2, the layout KAT's editor already flies; KAT confirmed 2026-12-01). One definition in
// the shared module, so the two editors cannot drift.
// ---------------------------------------------------------------------------------------------------------------------
TEST(Keymap, TheDefaultPutsTheFourAxesOnTheSticksOfMode2WithNoInvert) {
    const km::Keymap d = default_map();
    const auto axis_of = [&](std::string_view action) -> const Input& {
        const km::Binding* b = d.find(Context::scene, action);
        EXPECT_TRUE(b != nullptr && b->inputs.size() == 1) << action;
        static const Input none;
        return b != nullptr && b->inputs.size() == 1 ? b->inputs[0] : none;
    };
    EXPECT_EQ(km::describe(axis_of("throttle")), "xinput left_stick_y");
    EXPECT_EQ(km::describe(axis_of("yaw")), "xinput left_stick_x");
    EXPECT_EQ(km::describe(axis_of("pitch")), "xinput right_stick_y");
    EXPECT_EQ(km::describe(axis_of("roll")), "xinput right_stick_x");
    for (const char* action : {"throttle", "yaw", "pitch", "roll"}) EXPECT_FALSE(axis_of(action).invert) << action;
}

// Dead zone 0.10 of full deflection per axis, rescaled so the zone's edge is 0 and full deflection is 1.
TEST(Keymap, TheDeadZoneIsTenPercentRescaledSoItsEdgeIsZero) {
    EXPECT_EQ(km::kAxisDeadZone, 0.10f);
    for (const float inside : {0.0f, 0.05f, -0.05f, 0.10f, -0.10f}) EXPECT_EQ(km::axis_value(inside), 0.0f) << inside;
    EXPECT_NEAR(km::axis_value(0.55f), 0.5f, 1e-6f) << "(0.55 - 0.10) / 0.90";
    EXPECT_NEAR(km::axis_value(-0.55f), -0.5f, 1e-6f);
    EXPECT_NEAR(km::axis_value(1.0f), 1.0f, 1e-6f);
    EXPECT_NEAR(km::axis_value(-1.0f), -1.0f, 1e-6f);
    EXPECT_NEAR(km::axis_value(0.1001f), 0.0001f / 0.9f, 1e-6f) << "no jump at the edge";
    EXPECT_NEAR(km::axis_value(1.5f), 1.0f, 1e-6f) << "past full deflection counts as full";
    EXPECT_EQ(km::axis_value(std::numeric_limits<float>::quiet_NaN()), 0.0f);
    EXPECT_NEAR(km::axis_value(0.55f, /*invert=*/true), -0.5f, 1e-6f);
    EXPECT_EQ(km::axis_value(0.05f, /*invert=*/true), 0.0f) << "the dead zone stays 0 inverted";
}

// left_stick_y: throttle RATE. throttle += stick x 0.6 / s x dt, clamped to 0..1. Centred holds, down ramps down.
TEST(Keymap, TheThrottleIsARateAndNotTheSticksPosition) {
    EXPECT_EQ(km::kThrottleRatePerSecond, 0.6f);
    const auto run = [](float level, float raw_stick, float seconds, int steps) {
        for (int i = 0; i < steps; ++i) level = km::throttle_step(level, km::axis_value(raw_stick), seconds / static_cast<float>(steps));
        return level;
    };
    EXPECT_NEAR(run(0.0f, 1.0f, 1.0f, 10), 0.6f, 1e-5f) << "full stick for a second: 0.6";
    EXPECT_NEAR(run(0.0f, 0.55f, 1.0f, 10), 0.3f, 1e-5f) << "half deflection (axis 0.5): 0.3 a second";
    EXPECT_NEAR(run(0.5f, -1.0f, 0.5f, 5), 0.2f, 1e-5f) << "down ramps down";
    EXPECT_EQ(run(0.4f, 0.0f, 5.0f, 50), 0.4f) << "centred holds the level, however long";
    EXPECT_EQ(run(0.4f, 0.08f, 5.0f, 50), 0.4f) << "inside the dead zone holds";
    EXPECT_EQ(run(0.4f, -0.10f, 5.0f, 50), 0.4f) << "at the dead zone's edge holds";
    EXPECT_EQ(run(0.0f, 1.0f, 3.0f, 30), 1.0f) << "clamped at 1";
    EXPECT_EQ(run(0.5f, -1.0f, 3.0f, 30), 0.0f) << "clamped at 0";
    // The level is where the stick LEFT it, not where the stick is: raise, then centre.
    float level = run(0.0f, 1.0f, 1.0f, 10);
    level = run(level, 0.0f, 2.0f, 20);
    EXPECT_NEAR(level, 0.6f, 1e-5f);
}

// The ramp integrates SIM time: paused it does not move; per simulated second it is the same however fast it runs.
TEST(Keymap, ThePausedRampDoesNotMoveAndASimSecondFeelsTheSameAtAnySpeed) {
    float level = 0.3f;
    for (int i = 0; i < 1000; ++i) level = km::throttle_step(level, 1.0f, 0.0f);
    EXPECT_EQ(level, 0.3f) << "paused (0 simulated seconds a tick): no change, bit for bit";
    EXPECT_EQ(km::throttle_step(0.3f, 1.0f, -0.1f), 0.3f) << "time does not run backwards";
    // One simulated second as 30 ticks of 1/30 s (real time), as 3 ticks of 1/3 s (a tick covering 10x), as one tick.
    const auto one_second = [](int ticks) {
        float v = 0.0f;
        for (int i = 0; i < ticks; ++i) v = km::throttle_step(v, 1.0f, 1.0f / static_cast<float>(ticks));
        return v;
    };
    EXPECT_NEAR(one_second(30), 0.6f, 1e-5f);
    EXPECT_NEAR(one_second(3), 0.6f, 1e-5f);
    EXPECT_NEAR(one_second(1), 0.6f, 1e-6f);
    EXPECT_NEAR(one_second(30), one_second(3), 1e-5f);
}

// left_stick_x yaw and right_stick_x roll keep the stick's sign; right_stick_y pitch pushed forward (+y) is pitch +1, and
// positive pitch is nose DOWN.
TEST(Keymap, YawAndRollKeepTheSticksSignAndPitchForwardIsPlusOneNoseDown) {
    EXPECT_GT(km::axis_value(1.0f), 0.0f) << "yaw right is +, roll right is +";
    EXPECT_LT(km::axis_value(-1.0f), 0.0f) << "yaw left is -, roll left is -";
    EXPECT_EQ(km::axis_value(1.0f), 1.0f) << "right_stick_y pushed forward (+y): pitch +1, nose DOWN";
    EXPECT_EQ(km::axis_value(-1.0f), -1.0f) << "pulled back: pitch -1, nose UP";
    EXPECT_EQ(km::axis_value(1.0f, /*invert=*/true), -1.0f) << "an entry's invert flips it";
}

// ---------------------------------------------------------------------------------------------------------------------
// The JSON Schema and the validator say the same thing about the same files. No schema library is linked, so this is a
// small evaluator of exactly the keywords keymap.schema.json uses ($ref, type, const, enum, pattern, minLength,
// minimum, maximum, uniqueItems, items, oneOf, properties, patternProperties, additionalProperties: false,
// required); a keyword outside that set fails the test, so the schema cannot grow past what is checked here.
// ---------------------------------------------------------------------------------------------------------------------
namespace {

using Json = nlohmann::json;

[[nodiscard]] bool schema_ok(const Json& root, const Json& s, const Json& v) {
    static const std::vector<std::string> known = {"$schema",  "title",   "description",          "$defs",   "$ref",
                                                   "type",     "const",   "enum",                 "pattern", "minLength",
                                                   "minimum",  "maximum", "uniqueItems",          "items",   "oneOf",
                                                   "properties", "patternProperties", "additionalProperties", "required"};
    for (const auto& item : s.items()) {
        EXPECT_NE(std::find(known.begin(), known.end(), item.key()), known.end())
            << "the schema uses '" << item.key() << "', which this evaluator does not check";
    }
    if (s.contains("$ref")) {
        const std::string ref = s["$ref"].get<std::string>();
        const std::string prefix = "#/$defs/";
        EXPECT_EQ(ref.rfind(prefix, 0), 0u) << ref;
        return schema_ok(root, root["$defs"][ref.substr(prefix.size())], v);
    }
    if (s.contains("const") && v != s["const"]) return false;
    if (s.contains("enum")) {
        bool found = false;
        for (const Json& e : s["enum"]) found = found || e == v;
        if (!found) return false;
    }
    if (s.contains("type")) {
        const std::string t = s["type"].get<std::string>();
        bool ok = false;
        if (t == "object") ok = v.is_object();
        if (t == "array") ok = v.is_array();
        if (t == "string") ok = v.is_string();
        if (t == "boolean") ok = v.is_boolean();
        if (t == "integer") ok = v.is_number_integer() || (v.is_number_float() && v.get<double>() == static_cast<double>(static_cast<long long>(v.get<double>())));
        if (!ok) return false;
    }
    if (v.is_string()) {
        if (s.contains("pattern") && !std::regex_search(v.get<std::string>(), std::regex(s["pattern"].get<std::string>()))) return false;
        if (s.contains("minLength") && v.get<std::string>().size() < s["minLength"].get<std::size_t>()) return false;
    }
    if (v.is_number()) {
        if (s.contains("minimum") && v.get<double>() < s["minimum"].get<double>()) return false;
        if (s.contains("maximum") && v.get<double>() > s["maximum"].get<double>()) return false;
    }
    if (v.is_array()) {
        if (s.contains("uniqueItems") && s["uniqueItems"].get<bool>()) {
            for (std::size_t i = 0; i < v.size(); ++i) {
                for (std::size_t j = i + 1; j < v.size(); ++j) {
                    if (v[i] == v[j]) return false;
                }
            }
        }
        if (s.contains("items")) {
            for (const Json& e : v) {
                if (!schema_ok(root, s["items"], e)) return false;
            }
        }
    }
    if (s.contains("oneOf")) {
        int matches = 0;
        for (const Json& alt : s["oneOf"]) matches += schema_ok(root, alt, v) ? 1 : 0;
        if (matches != 1) return false;
    }
    if (v.is_object()) {
        if (s.contains("required")) {
            for (const Json& r : s["required"]) {
                if (!v.contains(r.get<std::string>())) return false;
            }
        }
        for (const auto& [key_name, val] : v.items()) {
            bool covered = false;
            if (s.contains("properties") && s["properties"].contains(key_name)) {
                covered = true;
                if (!schema_ok(root, s["properties"][key_name], val)) return false;
            }
            if (s.contains("patternProperties")) {
                for (const auto& [pattern, sub] : s["patternProperties"].items()) {
                    if (!std::regex_search(key_name, std::regex(pattern))) continue;
                    covered = true;
                    if (!schema_ok(root, sub, val)) return false;
                }
            }
            if (!covered && s.contains("additionalProperties") && s["additionalProperties"] == false) return false;
        }
    }
    return true;
}

}  // namespace

TEST(Keymap, TheSchemaAndTheValidatorAcceptAndRefuseTheSameExampleFiles) {
    const Json schema = Json::parse(read_text(kEditing / "keymap.schema.json"), nullptr, /*allow_exceptions=*/false);
    ASSERT_FALSE(schema.is_discarded()) << "keymap.schema.json is not JSON";
    struct Example {
        std::string label;
        std::string json;
        bool schema_accepts;     // what the schema says
        bool validator_accepts;  // what km::load (complete) says
    };
    const std::string head = R"("keymap_version": 1, "name": "x", )";
    const auto file = [&](std::string contexts) { return "{" + head + "\"contexts\": " + contexts + "}"; };
    const std::vector<Example> examples = {
        // accepted by both
        {"the shipped default", read_text(kEditing / "default.keymap.json"), true, true},
        {"no contexts at all", file("{}"), true, true},
        {"an empty list is unbound", file(R"({"scene": {"level": []}})"), true, true},
        {"a modifier chord", file(R"({"world": {"duplicate": ["Ctrl+Shift+D"]}})"), true, true},
        {"every named key", file(R"({"world": {"tool_move": ["F12", "PageUp", "Backspace", "0"]}})"), true, true},
        {"a prefixed action of any editor", file(R"({"scene": {"acme.fire": ["F5"], "kat.play_pause": ["Space"]}})"), true, true},
        {"a hid axis, inverted", file(R"({"scene": {"pitch": [{"hid_axis": 3, "invert": true}]}})"), true, true},
        {"a hid button", file(R"({"scene": {"level": [{"hid_button": 127}]}})"), true, true},
        {"a pad trigger, inverted", file(R"({"scene": {"yaw": [{"xinput": "right_trigger", "invert": true}]}})"), true, true},
        // refused by both
        {"a wrong version", R"({"keymap_version": 2, "name": "x", "contexts": {}})", false, false},
        {"no name", R"({"keymap_version": 1, "contexts": {}})", false, false},
        {"an empty name", R"({"keymap_version": 1, "name": "", "contexts": {}})", false, false},
        {"no contexts key", R"({"keymap_version": 1, "name": "x"})", false, false},
        {"an unknown top key", "{" + head + R"("contexts": {}, "colour": 1})", false, false},
        {"an unknown context", file(R"({"pilot": {}})"), false, false},
        {"an unknown action", file(R"({"scene": {"pilot_thrust": ["W"]}})"), false, false},
        {"an action of another context", file(R"({"world": {"throttle_up": ["W"]}})"), false, false},
        {"a malformed prefix", file(R"({"scene": {"Kat.play": ["F5"]}})"), false, false},
        {"a lower-case key", file(R"({"scene": {"level": ["w"]}})"), false, false},
        {"F13", file(R"({"scene": {"level": ["F13"]}})"), false, false},
        {"F0", file(R"({"scene": {"level": ["F0"]}})"), false, false},
        {"a repeated modifier", file(R"({"scene": {"level": ["Ctrl+Ctrl+W"]}})"), false, false},
        {"an unknown modifier", file(R"({"scene": {"level": ["Super+W"]}})"), false, false},
        {"a modifier alone", file(R"({"scene": {"level": ["Ctrl"]}})"), false, false},
        {"inputs not a list", file(R"({"scene": {"level": "R"}})"), false, false},
        {"an input twice", file(R"({"scene": {"level": ["R", "R"]}})"), false, false},
        {"an unknown xinput control", file(R"({"scene": {"level": [{"xinput": "turbo"}]}})"), false, false},
        {"hid_axis 16", file(R"({"scene": {"yaw": [{"hid_axis": 16}]}})"), false, false},
        {"hid_button 128", file(R"({"scene": {"level": [{"hid_button": 128}]}})"), false, false},
        {"hid_button 1.5", file(R"({"scene": {"level": [{"hid_button": 1.5}]}})"), false, false},
        {"two device fields", file(R"({"scene": {"level": [{"xinput": "a", "hid_button": 1}]}})"), false, false},
        {"no device field", file(R"({"scene": {"level": [{"invert": true}]}})"), false, false},
        {"an unknown input field", file(R"({"scene": {"level": [{"xinput": "a", "turbo": 1}]}})"), false, false},
        {"invert on a button", file(R"({"scene": {"level": [{"xinput": "a", "invert": false}]}})"), false, false},
        {"a ramp field", file(R"({"scene": {"throttle": [{"xinput": "left_stick_y", "ramp": true}]}})"), false, false},
        {"a mode field (not built)", file(R"({"scene": {"throttle": [{"xinput": "left_stick_y", "mode": "absolute"}]}})"), false, false},
        // what a schema cannot say: it accepts, the validator refuses
        {"two actions on one key", file(R"({"scene": {"yaw_left": ["A"], "yaw_right": ["A"]}})"), true, false},
        {"a key in global and in a context", file(R"({"global": {"view_mode_next": ["Tab"]}, "world": {"tool_move": ["Tab"]}})"), true, false},
        {"one chord spelled two ways", file(R"({"scene": {"yaw_left": ["Ctrl+Shift+A"], "yaw_right": ["Shift+Ctrl+A"]}})"), true, false},
        {"one chord twice in an action", file(R"({"scene": {"level": ["Ctrl+Shift+A", "Shift+Ctrl+A"]}})"), true, false},
    };
    for (const Example& e : examples) {
        const Json j = Json::parse(e.json, nullptr, /*allow_exceptions=*/false);
        ASSERT_FALSE(j.is_discarded()) << e.label;
        EXPECT_EQ(schema_ok(schema, schema, j), e.schema_accepts) << "schema, " << e.label;
        const Result<km::Keymap> loaded = km::load(from_json(j));
        EXPECT_EQ(loaded.has_value(), e.validator_accepts) << "validator, " << e.label << (loaded ? "" : ": " + loaded.error().context);
    }
}
