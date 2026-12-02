// What the keys do, from the keymap (sandbox/editor_keys.hpp; builder spec 4a/4b), display-free: the shipped default's layout
// answered by exact modifiers in each input mode, the World tools quiet while the right button flies, Tab (and F3 as the
// fallback) switching the mode, the pilot's keys the scene actions make, and the two files (the default beside the exe, the
// user's over it) with the refusals each gets: a bad default stops the editor, a bad user file is a warning and the default
// stays.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <string_view>

#include "../sandbox/editor_keys.hpp"
#include "unique_temp.hpp"

namespace {

namespace ek = spade::sandbox::keys;
namespace km = spade::editing::keymap;
namespace fl = spade::sandbox::flight;
using ek::InputMode;

const std::filesystem::path kDefaultFile = std::filesystem::path(SPADE_REPO_DIR) / "engine" / "editing" / "default.keymap.json";

[[nodiscard]] std::string slurp(const std::filesystem::path& file) {
    const std::optional<std::string> text = ek::read_text_file(file);
    EXPECT_TRUE(text.has_value()) << file.string();
    return text.value_or(std::string{});
}

[[nodiscard]] ek::Loaded shipped() {
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(slurp(kDefaultFile), std::nullopt);
    EXPECT_TRUE(loaded.has_value()) << (loaded ? "" : loaded.error().context);
    return loaded ? *loaded : ek::Loaded{};
}

// Keys held (and went down) this frame.
[[nodiscard]] ek::KeyboardFrame held(std::initializer_list<const char*> names, bool edge = false) {
    ek::KeyboardFrame f;
    for (const char* n : names) {
        f.down.emplace_back(n);
        if (edge) f.pressed.emplace_back(n);
    }
    return f;
}

void write_file(const std::filesystem::path& file, std::string_view text) {
    std::ofstream out(file, std::ios::binary);
    out << text;
}

}  // namespace

TEST(EditorKeys, TheShippedDefaultLoadsWithNoWarningAndWIsAToolInWorldAndThrottleInScene) {
    const ek::Loaded d = shipped();
    EXPECT_TRUE(d.warnings.empty()) << "a clean install starts with no warning (its pad inputs are skipped silently)";
    const ek::ActionFrame world = ek::resolve(d.map, InputMode::world, held({"W"}));
    EXPECT_TRUE(world.holds("tool_move"));
    EXPECT_FALSE(world.holds("throttle_up"));
    const ek::ActionFrame scene = ek::resolve(d.map, InputMode::scene, held({"W"}));
    EXPECT_TRUE(scene.holds("throttle_up"));
    EXPECT_FALSE(scene.holds("tool_move"));
}

TEST(EditorKeys, ModifiersAreExact) {
    const ek::Loaded d = shipped();
    ek::KeyboardFrame ctrl_w = held({"W"});
    ctrl_w.ctrl = true;
    EXPECT_TRUE(ek::resolve(d.map, InputMode::world, ctrl_w).held.empty()) << "Ctrl+W is not W";
    EXPECT_TRUE(ek::resolve(d.map, InputMode::scene, ctrl_w).held.empty());

    ek::KeyboardFrame ctrl_d = held({"D"}, true);
    ctrl_d.ctrl = true;
    EXPECT_TRUE(ek::resolve(d.map, InputMode::world, ctrl_d).presses("duplicate"));
    EXPECT_TRUE(ek::resolve(d.map, InputMode::scene, ctrl_d).held.empty()) << "Ctrl+D is not yaw_right's D";
    EXPECT_FALSE(ek::resolve(d.map, InputMode::world, held({"D"}, true)).presses("duplicate"));

    ek::KeyboardFrame shift_w = held({"W"});
    shift_w.shift = true;
    EXPECT_TRUE(ek::resolve(d.map, InputMode::world, shift_w).held.empty());
}

TEST(EditorKeys, AnEdgeIsAKeyThatWentDownThisFrameAndAHoldIsAKeyThatIsDown) {
    const ek::Loaded d = shipped();
    const ek::ActionFrame down_now = ek::resolve(d.map, InputMode::world, held({"Q"}, true));
    EXPECT_TRUE(down_now.holds("tool_select"));
    EXPECT_TRUE(down_now.presses("tool_select"));
    const ek::ActionFrame still_down = ek::resolve(d.map, InputMode::world, held({"Q"}, false));
    EXPECT_TRUE(still_down.holds("tool_select"));
    EXPECT_FALSE(still_down.presses("tool_select"));
}

TEST(EditorKeys, TheWorldToolsAreQuietWhileTheRightButtonFliesTheCamera) {
    const ek::Loaded d = shipped();
    ek::KeyboardFrame flying = held({"W", "E", "Q", "R", "Delete"}, true);
    flying.right_button = true;
    const ek::ActionFrame w = ek::resolve(d.map, InputMode::world, flying);
    EXPECT_FALSE(w.holds("tool_move"));
    EXPECT_FALSE(w.holds("tool_rotate"));
    EXPECT_FALSE(w.holds("tool_select"));
    EXPECT_FALSE(w.holds("tool_scale"));
    EXPECT_TRUE(w.presses("delete")) << "only the tools give way to the fly keys";

    ek::KeyboardFrame piloting = held({"W"});
    piloting.right_button = true;
    EXPECT_TRUE(ek::resolve(d.map, InputMode::scene, piloting).holds("throttle_up")) << "the right button flies the camera in World only";
}

TEST(EditorKeys, TabSwitchesTheModeAndF3IsTheFallbackWhileNothingElseUsesF3) {
    const ek::Loaded d = shipped();
    const auto after = [&](const ek::KeyboardFrame& f, InputMode m) {
        return ek::mode_after(d.map, m, f, ek::resolve(d.map, m, f));
    };
    EXPECT_EQ(after(held({"Tab"}, true), InputMode::world), InputMode::scene);
    EXPECT_EQ(after(held({"Tab"}, true), InputMode::scene), InputMode::world);
    EXPECT_EQ(after(held({"Tab"}, false), InputMode::world), InputMode::world) << "a held Tab is not a press";
    EXPECT_EQ(after(held({"F3"}, true), InputMode::world), InputMode::scene);
    ek::KeyboardFrame ctrl_tab = held({"Tab"}, true);
    ctrl_tab.ctrl = true;
    EXPECT_EQ(after(ctrl_tab, InputMode::world), InputMode::world) << "Ctrl+Tab is not Tab";
}

TEST(EditorKeys, F3IsNotTheFallbackOnceTheKeymapUsesIt) {
    const std::string user = R"({"keymap_version": 1, "contexts": {"world": {"tool_select": ["F3"]}}})";
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(loaded.has_value()) << (loaded ? "" : loaded.error().context);
    EXPECT_TRUE(loaded->warnings.empty());
    const ek::KeyboardFrame f = held({"F3"}, true);
    const ek::ActionFrame a = ek::resolve(loaded->map, InputMode::world, f);
    EXPECT_TRUE(a.presses("tool_select"));
    EXPECT_EQ(ek::mode_after(loaded->map, InputMode::world, f, a), InputMode::world);
}

TEST(EditorKeys, ThePilotsKeysAreTheSceneActions) {
    const ek::Loaded d = shipped();
    const auto keys = [&](std::initializer_list<const char*> names, bool edge = false) {
        return ek::pilot_keys_of(ek::resolve(d.map, InputMode::scene, held(names, edge)));
    };
    EXPECT_EQ(keys({"W"}).throttle, 1.0f);
    EXPECT_EQ(keys({"S"}).throttle, -1.0f);
    EXPECT_EQ(keys({"W", "S"}).throttle, 0.0f);
    EXPECT_EQ(keys({"Up"}).pitch, -1.0f) << "the Up key tips the nose DOWN, as it always did";
    EXPECT_EQ(keys({"Down"}).pitch, 1.0f);
    EXPECT_EQ(keys({"Right"}).roll, 1.0f);
    EXPECT_EQ(keys({"Left"}).roll, -1.0f);
    EXPECT_EQ(keys({"A"}).yaw, 1.0f) << "yaw_left is +yaw";
    EXPECT_EQ(keys({"D"}).yaw, -1.0f);
    EXPECT_TRUE(keys({"Space"}, true).arm_pressed);
    EXPECT_FALSE(keys({"Space"}, false).arm_pressed) << "arm is an edge";
    EXPECT_TRUE(keys({"R"}, true).level_pressed);
    const fl::PilotKeys none = keys({});
    EXPECT_EQ(none.throttle, 0.0f);
    EXPECT_EQ(none.pitch, 0.0f);
    EXPECT_FALSE(none.arm_pressed);
}

// The Pilot section lists the keys, so nobody has to remember them (the lead); it reads them from the keymap in use.
TEST(EditorKeys, ThePilotHelpLineNamesTheKeysTheKeymapHas) {
    const ek::Loaded d = shipped();
    EXPECT_EQ(ek::pilot_help(d.map), "Space arm/disarm, W/S throttle, Up/Down pitch, Left/Right roll, A/D turn, R level");
    const std::string user = R"({"keymap_version": 1, "contexts": {"scene": {"throttle_up": ["T"], "level": []}}})";
    const spade::Result<ek::Loaded> mine = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(mine.has_value()) << (mine ? "" : mine.error().context);
    EXPECT_EQ(ek::pilot_help(mine->map), "Space arm/disarm, T/S throttle, Up/Down pitch, Left/Right roll, A/D turn")
        << "a rebound key is the one named; an unbound action is left out";
}

// The toolbar's mode button names the key that switches the mode, from the keymap in use.
TEST(EditorKeys, TheModeKeyIsNamedFromTheKeymap) {
    const ek::Loaded d = shipped();
    EXPECT_EQ(ek::mode_key_name(d.map), "Tab");
    const std::string user = R"({"keymap_version": 1, "contexts": {"global": {"view_mode_next": ["F4"]}}})";
    const spade::Result<ek::Loaded> mine = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(mine.has_value()) << (mine ? "" : mine.error().context);
    EXPECT_EQ(ek::mode_key_name(mine->map), "F4");
}

TEST(EditorKeys, NoPilotKeyActsInWorld) {
    const ek::Loaded d = shipped();
    const fl::PilotKeys k = ek::pilot_keys_of(ek::resolve(d.map, InputMode::world, held({"W", "A", "Up", "Space", "R"}, true)));
    EXPECT_EQ(k.throttle, 0.0f);
    EXPECT_EQ(k.yaw, 0.0f);
    EXPECT_EQ(k.pitch, 0.0f);
    EXPECT_FALSE(k.arm_pressed);
    EXPECT_FALSE(k.level_pressed);
}

TEST(EditorKeys, AUserFileRebindsOneActionAndLeavesTheRest) {
    const std::string user = R"({"keymap_version": 1, "contexts": {"scene": {"throttle_up": ["T"]}}})";
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(loaded.has_value()) << (loaded ? "" : loaded.error().context);
    EXPECT_TRUE(loaded->warnings.empty());
    EXPECT_TRUE(ek::resolve(loaded->map, InputMode::scene, held({"T"})).holds("throttle_up"));
    EXPECT_FALSE(ek::resolve(loaded->map, InputMode::scene, held({"W"})).holds("throttle_up"));
    EXPECT_TRUE(ek::resolve(loaded->map, InputMode::scene, held({"S"})).holds("throttle_down"));
    EXPECT_TRUE(ek::resolve(loaded->map, InputMode::world, held({"W"})).holds("tool_move"));
}

TEST(EditorKeys, AUserFileThatClashesIsNamedAndTheDefaultStays) {
    const std::string user = R"({"keymap_version": 1, "contexts": {"scene": {"yaw_left": ["W"]}}})";
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(loaded.has_value()) << "a bad user file does not stop the editor";
    ASSERT_EQ(loaded->warnings.size(), 1u);
    EXPECT_NE(loaded->warnings[0].find("keymap.user.json not used: keymap: scene: W is bound to both"), std::string::npos)
        << loaded->warnings[0];
    EXPECT_TRUE(ek::resolve(loaded->map, InputMode::scene, held({"W"})).holds("throttle_up")) << "the default's W";
    EXPECT_EQ(loaded->map, shipped().map);
}

TEST(EditorKeys, AUserFileThatIsNotAFileIsNamedWithItsLineAndColumn) {
    const std::string user = "{\n  \"contexts\": [1, 2\n";
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(loaded.has_value());
    ASSERT_EQ(loaded->warnings.size(), 1u);
    EXPECT_NE(loaded->warnings[0].find("keymap.user.json not used: keymap file: line "), std::string::npos) << loaded->warnings[0];
    EXPECT_EQ(loaded->map, shipped().map);
}

TEST(EditorKeys, APadInputInAUserFileIsNamedAndSkippedButTheRestApplies) {
    const std::string user = R"({"keymap_version": 1, "contexts": {"scene": {"level": ["L"], "yaw": [{"xinput": "left_trigger"}]}}})";
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(slurp(kDefaultFile), std::string_view(user));
    ASSERT_TRUE(loaded.has_value()) << (loaded ? "" : loaded.error().context);
    bool named = false;
    for (const std::string& w : loaded->warnings) {
        named = named || (w.find("xinput left_trigger") != std::string::npos && w.find("not supported") != std::string::npos);
    }
    EXPECT_TRUE(named) << "the user's pad input is named";
    EXPECT_TRUE(ek::resolve(loaded->map, InputMode::scene, held({"L"}, true)).presses("level"));
}

TEST(EditorKeys, ABrokenDefaultStopsTheEditorAndSaysSo) {
    const spade::Result<ek::Loaded> not_a_file = ek::load_keymap("{ nope", std::nullopt);
    ASSERT_FALSE(not_a_file.has_value());
    EXPECT_NE(not_a_file.error().context.find("the default keymap is not usable: keymap file: line "), std::string::npos)
        << not_a_file.error().context;
    const spade::Result<ek::Loaded> invalid = ek::load_keymap(R"({"keymap_version": 1, "name": "x", "contexts": {"scene": {"fly": ["F"]}}})", std::nullopt);
    ASSERT_FALSE(invalid.has_value());
    EXPECT_NE(invalid.error().context.find("the default keymap is not usable: keymap: "), std::string::npos) << invalid.error().context;
}

TEST(EditorKeys, TheFilesAreReadFromTheirFolders) {
    const spade::test::TempDir dir("editor_keys_files");
    const std::filesystem::path def = dir.path() / "default.keymap.json";
    const std::filesystem::path user = dir.path() / "keymap.user.json";

    const spade::Result<ek::Loaded> missing = ek::load_keymap_files(def, user);
    ASSERT_FALSE(missing.has_value());
    EXPECT_EQ(missing.error().code, spade::Code::not_found);
    EXPECT_NE(missing.error().context.find("the default keymap is missing: "), std::string::npos) << missing.error().context;
    EXPECT_NE(missing.error().context.find("default.keymap.json"), std::string::npos) << "it names the place it looked";

    write_file(def, slurp(kDefaultFile));
    const spade::Result<ek::Loaded> no_user = ek::load_keymap_files(def, user);
    ASSERT_TRUE(no_user.has_value()) << (no_user ? "" : no_user.error().context);
    EXPECT_TRUE(no_user->warnings.empty()) << "no user file is the normal case";

    write_file(user, R"({"keymap_version": 1, "contexts": {"scene": {"level": ["L"]}}})");
    const spade::Result<ek::Loaded> with_user = ek::load_keymap_files(def, user);
    ASSERT_TRUE(with_user.has_value());
    EXPECT_TRUE(with_user->warnings.empty());
    EXPECT_TRUE(ek::resolve(with_user->map, InputMode::scene, held({"L"}, true)).presses("level"));

    write_file(user, "not: [a keymap");
    const spade::Result<ek::Loaded> bad_user = ek::load_keymap_files(def, user);
    ASSERT_TRUE(bad_user.has_value());
    EXPECT_EQ(bad_user->warnings.size(), 1u);
}
