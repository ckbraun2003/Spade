// The editor's input (sandbox/editor_input.hpp; builder spec 4a/4b, BLD-310 and BLD-406), display-free: the keymap's actions turn a frame
// of keyboard into the FrameInput fields the session acts on, Tab (and F3) switch the mode, the World tools give way to the camera's
// fly keys while the right button is held, and Play enters Scene mode while Stop returns the mode and the camera pose from before it.
// Also the key table the window polls with: it names every key a keymap file can name, once.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "../sandbox/editor_input.hpp"
#include "../sandbox/key_table.hpp"

namespace {

namespace ek = spade::sandbox::keys;
namespace km = spade::editing::keymap;
using ek::InputMode;
using spade::sandbox::FrameInput;
using spade::sandbox::OrbitCamera;

[[nodiscard]] std::string read_default() {
    std::ifstream in(std::filesystem::path(SPADE_REPO_DIR) / "engine" / "editing" / "default.keymap.json", std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

[[nodiscard]] ek::EditorInput make_input() {
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(read_default(), std::nullopt);
    EXPECT_TRUE(loaded.has_value()) << (loaded ? "" : loaded.error().context);
    return ek::EditorInput(loaded ? *loaded : ek::Loaded{});
}

// A frame with these keys down (and, when `edge`, just pressed).
[[nodiscard]] FrameInput frame_with(std::initializer_list<const char*> names, bool edge = false, bool right = false) {
    FrameInput in;
    for (const char* n : names) {
        in.keyboard.down.emplace_back(n);
        if (edge) in.keyboard.pressed.emplace_back(n);
    }
    in.keyboard.right_button = right;
    return in;
}

}  // namespace

TEST(EditorInput, TheToolKeysPickTheToolInWorldWithTheRightButtonUp) {
    ek::EditorInput input = make_input();
    ASSERT_EQ(input.mode(), InputMode::world);
    EXPECT_TRUE(input.apply(frame_with({"W"}, true)).tool_move_pressed);
    EXPECT_TRUE(input.apply(frame_with({"E"}, true)).tool_rotate_pressed);
    EXPECT_FALSE(input.apply(frame_with({"W"}, false)).tool_move_pressed) << "a held W is not a press";
    EXPECT_TRUE(input.apply(frame_with({"R"}, true)).tool_scale_pressed) << "R is the scale tool in World (BLD-304, BLD-310)";
    EXPECT_FALSE(input.apply(frame_with({"R"}, false)).tool_scale_pressed) << "a held R is not a press";
}

TEST(EditorInput, RIsTheLevelKeyInSceneAndNotTheScaleTool) {
    ek::EditorInput input = make_input();
    input.toggle_mode();
    const FrameInput scene = input.apply(frame_with({"R"}, true));
    EXPECT_TRUE(scene.level_pressed);
    EXPECT_FALSE(scene.tool_scale_pressed);
}

// BLD-310 keys_tools: with the right button held the same keys fly the camera and do NOT change the tool.
TEST(EditorInput, WithTheRightButtonHeldTheSameKeysFlyTheCameraAndDoNotChangeTheTool) {
    ek::EditorInput input = make_input();
    FrameInput in = frame_with({"W", "E"}, true, true);
    in.move_forward = 1.0f;  // the window sets the fly moves only while the right button is held
    in.move_up = 1.0f;
    const FrameInput out = input.apply(in);
    EXPECT_FALSE(out.tool_move_pressed);
    EXPECT_FALSE(out.tool_rotate_pressed);
    EXPECT_EQ(out.move_forward, 1.0f);
    EXPECT_EQ(out.move_up, 1.0f);
}

TEST(EditorInput, DeleteDuplicateAndFrameAreWorldsAndModifiersAreExact) {
    ek::EditorInput input = make_input();
    EXPECT_TRUE(input.apply(frame_with({"Delete"}, true)).delete_pressed);
    EXPECT_TRUE(input.apply(frame_with({"F"}, true)).frame_pressed);
    FrameInput ctrl_d = frame_with({"D"}, true);
    ctrl_d.keyboard.ctrl = true;
    EXPECT_TRUE(input.apply(ctrl_d).duplicate_pressed);
    EXPECT_FALSE(input.apply(frame_with({"D"}, true)).duplicate_pressed) << "D alone is not Ctrl+D";
    FrameInput ctrl_f = frame_with({"F"}, true);
    ctrl_f.keyboard.ctrl = true;
    EXPECT_FALSE(input.apply(ctrl_f).frame_pressed) << "Ctrl+F is not F";
}

TEST(EditorInput, TabSwitchesTheModeAndTheKeysThenMeanTheOtherModes) {
    ek::EditorInput input = make_input();
    const FrameInput in_world = input.apply(frame_with({"Tab"}, true));
    EXPECT_EQ(input.mode(), InputMode::scene) << "Tab";
    EXPECT_FALSE(in_world.tool_move_pressed);
    const FrameInput throttle = input.apply(frame_with({"W"}));
    EXPECT_EQ(throttle.throttle, 1.0f) << "W is the throttle in Scene";
    EXPECT_FALSE(throttle.tool_move_pressed);
    (void)input.apply(frame_with({"F3"}, true));
    EXPECT_EQ(input.mode(), InputMode::world) << "F3, the fallback";
    input.toggle_mode();
    EXPECT_EQ(input.mode(), InputMode::scene) << "the toolbar's button";
}

TEST(EditorInput, ThePilotsKeysAreSceneOnly) {
    ek::EditorInput input = make_input();
    const FrameInput world = input.apply(frame_with({"A", "S", "Up", "Right", "Space", "R"}, true));
    EXPECT_FALSE(world.arm_pressed);
    EXPECT_EQ(world.throttle, 0.0f);
    EXPECT_EQ(world.attitude_pitch, 0.0f);
    EXPECT_EQ(world.attitude_yaw, 0.0f);
    EXPECT_FALSE(world.level_pressed);

    input.toggle_mode();
    const FrameInput scene = input.apply(frame_with({"S", "A", "Up", "Right", "Space", "R"}, true));
    EXPECT_EQ(scene.throttle, -1.0f);
    EXPECT_EQ(scene.attitude_yaw, 1.0f) << "A turns left, +yaw";
    EXPECT_EQ(scene.attitude_pitch, -1.0f) << "Up tips the nose down";
    EXPECT_EQ(scene.attitude_roll, 1.0f);
    EXPECT_TRUE(scene.arm_pressed);
    EXPECT_TRUE(scene.level_pressed);
}

TEST(EditorInput, InSceneTheCameraDoesNotFlyWithTheFlyKeys) {
    ek::EditorInput input = make_input();
    input.toggle_mode();
    FrameInput in = frame_with({"W"}, false, true);
    in.move_forward = 1.0f;
    in.move_right = -1.0f;
    in.move_up = 1.0f;
    const FrameInput out = input.apply(in);
    EXPECT_EQ(out.move_forward, 0.0f);
    EXPECT_EQ(out.move_right, 0.0f);
    EXPECT_EQ(out.move_up, 0.0f);
    EXPECT_EQ(out.throttle, 1.0f);
}

TEST(EditorInput, AFieldTheCallerSuppliedIsKeptNotReplaced) {
    ek::EditorInput input = make_input();
    FrameInput in;  // the live tour and the tests fill the fields directly, with no keyboard
    in.frame_pressed = true;
    in.throttle = 1.0f;
    in.move_forward = 0.5f;
    const FrameInput out = input.apply(in);
    EXPECT_TRUE(out.frame_pressed);
    EXPECT_EQ(out.throttle, 1.0f);
    EXPECT_EQ(out.move_forward, 0.5f);
}

// BLD-406 play_scene_mode.
TEST(EditorInput, PlayEntersSceneAndStopReturnsTheModeAndTheCameraPoseFromBeforePlay) {
    ek::EditorInput input = make_input();
    OrbitCamera camera;
    camera.yaw = 0.7f;
    camera.pitch = 0.2f;
    camera.distance = 11.0f;
    camera.target = glm::vec3(1.0f, 2.0f, 3.0f);
    const OrbitCamera before = camera;

    input.run_state(true, camera);
    EXPECT_EQ(input.mode(), InputMode::scene) << "Play";

    // Fly about in Scene, switch to World and back, as journey J6 does.
    camera.yaw = -2.0f;
    camera.distance = 3.0f;
    camera.target = glm::vec3(-5.0f);
    (void)input.apply(frame_with({"Tab"}, true));
    EXPECT_EQ(input.mode(), InputMode::world);
    input.run_state(true, camera);
    EXPECT_EQ(input.mode(), InputMode::world) << "a run that goes on does not take the mode back";

    input.run_state(false, camera);
    EXPECT_EQ(input.mode(), InputMode::world) << "Stop: the mode from before Play";
    EXPECT_EQ(camera.yaw, before.yaw);
    EXPECT_EQ(camera.pitch, before.pitch);
    EXPECT_EQ(camera.distance, before.distance);
    EXPECT_EQ(camera.target, before.target);
}

TEST(EditorInput, StopReturnsSceneModeWhenPlayWasPressedInIt) {
    ek::EditorInput input = make_input();
    OrbitCamera camera;
    input.toggle_mode();
    input.run_state(true, camera);
    (void)input.apply(frame_with({"Tab"}, true));
    ASSERT_EQ(input.mode(), InputMode::world);
    input.run_state(false, camera);
    EXPECT_EQ(input.mode(), InputMode::scene);
}

TEST(EditorInput, WithNoRunStopChangesNothing) {
    ek::EditorInput input = make_input();
    OrbitCamera camera;
    camera.yaw = 1.25f;
    input.run_state(false, camera);
    input.run_state(false, camera);
    EXPECT_EQ(input.mode(), InputMode::world);
    EXPECT_EQ(camera.yaw, 1.25f);
}

TEST(EditorInput, AUserKeymapIsWhatTheInputFollows) {
    const std::string user = R"({"keymap_version": 1, "contexts": {"world": {"tool_move": ["T"]}}})";
    const spade::Result<ek::Loaded> loaded = ek::load_keymap(read_default(), std::string_view(user));
    ASSERT_TRUE(loaded.has_value());
    ek::EditorInput input(*loaded);
    EXPECT_TRUE(input.apply(frame_with({"T"}, true)).tool_move_pressed);
    EXPECT_FALSE(input.apply(frame_with({"W"}, true)).tool_move_pressed);
    EXPECT_NE(input.pilot_help().find("Space arm/disarm"), std::string::npos);
}

// The live tour's editor starts as the real one does, through the keymap, so the editor.keys step drives the real path. A tour runs
// where nobody can press OK and must be the same on every machine: it loads the DEFAULT beside the program and never the user's file,
// and a missing default is a failed check that names the file (the run goes red and exits non-zero), never a message box that holds
// a gate job until its limit. main.cpp's tell() is that box, and only the interactive editor calls it.
TEST(EditorInput, TheLiveTourLoadsTheDefaultKeymapOnlyAndNeverShowsABox) {
    std::ifstream in(std::filesystem::path(SPADE_REPO_DIR) / "sandbox" / "live_tour.cpp", std::ios::binary);
    ASSERT_TRUE(in.good());
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();
    EXPECT_NE(text.find("load_keymap_files(app::default_keymap_file("), std::string::npos) << "the tour loads the default beside the program";
    EXPECT_NE(text.find("set_keymap("), std::string::npos);
    EXPECT_EQ(text.find("user_keymap_file"), std::string::npos) << "never the developer's own file";
    EXPECT_EQ(text.find("user_data_dir"), std::string::npos);
    EXPECT_EQ(text.find("show_error"), std::string::npos) << "no modal box in a tour";
    EXPECT_EQ(text.find("tell("), std::string::npos);
    // The step names the keys it injects against the table, and uses the keymap's own rate (not a literal) behind a precondition on the start.
    EXPECT_NE(text.find("kKeyTable"), std::string::npos);
    EXPECT_NE(text.find("\"throttle-start\""), std::string::npos);
    EXPECT_NE(text.find("kThrottleRatePerSecond"), std::string::npos);
}

// A tour step that finds its precondition missing (no box in the scene because a short run did not run editor.place) must FAIL a named
// check, or place what it needs itself: ending the step with a bare `return;` leaves the run green with nothing proved (editor.move
// and editor.scale both passed on only their "open" check). The scan reads the tour from its first step on and looks at BOTH forms:
//  - a one-line `if (...) return;`, allowed when its condition is the open() check (itself a named check), holds a s.check(...) or
//    fly(...) call that records the failure, is one of the two x500 settle-loop lines (the "still" and "settled-on-feet" checks right
//    after report what it left), or is one of two harness lines that are not a step's precondition (a stopped tour, which the ledger
//    already fails as a step that began and never finished, and the bodies chapter's pump);
//  - a multi-line `if (...) {` ... `return;` ... `}`, allowed when its header or its body holds a s.check(...) or fly(...) call, or
//    it is the settle loop's success exit (it has just set seconds_to_still).
namespace {

[[nodiscard]] std::string silent_tour_returns(const std::string& source) {
    std::vector<std::string> lines;
    {
        std::istringstream in(source);
        for (std::string line; std::getline(in, line);) lines.push_back(line);
    }
    const auto trimmed = [](const std::string& line) {
        const std::size_t start = line.find_first_not_of(" \t");
        const std::size_t end = line.find_last_not_of(" \t\r");
        return start == std::string::npos ? std::string() : line.substr(start, end - start + 1);
    };
    const auto indent = [](const std::string& line) {
        const std::size_t start = line.find_first_not_of(" \t");
        return start == std::string::npos ? line.size() : start;
    };
    const std::string tail = ") return;";
    std::size_t first_step = 0;
    while (first_step < lines.size() && lines[first_step].find("t.step(") == std::string::npos) ++first_step;
    std::string bare;
    for (std::size_t i = first_step; i < lines.size(); ++i) {
        const std::string text = trimmed(lines[i]);
        const std::size_t end = text.rfind(tail);
        if (text.rfind("if (", 0) == 0 && end != std::string::npos) {
            const std::string cond = text.substr(4, end - 4);
            const bool named = cond == "!open()" || cond.find("s.check(") != std::string::npos || cond.find("fly(") != std::string::npos;
            const bool settle_loop = cond == "run == nullptr" || cond == "!st";
            const bool harness = cond == "t.stopped()" || cond == "!t.pump(1, {}, draw)";
            if (!named && !settle_loop && !harness) bare += "  line " + std::to_string(i + 1) + ": " + text + "\n";
        } else if (text == "return;") {
            // the nearest earlier `if (` at a smaller indent opens the block this return ends
            std::size_t j = i;
            while (j > first_step) {
                --j;
                const std::string head = trimmed(lines[j]);
                if ((head.rfind("if (", 0) == 0 || head.rfind("} else if (", 0) == 0) && indent(lines[j]) < indent(lines[i])) break;
            }
            std::string block;
            for (std::size_t k = j; k <= i; ++k) block += lines[k] + "\n";
            const bool recorded = block.find("s.check(") != std::string::npos || block.find("fly(") != std::string::npos ||
                                  block.find("seconds_to_still") != std::string::npos;
            if (!recorded) bare += "  line " + std::to_string(i + 1) + ": " + trimmed(lines[j]) + " ... return;\n";
        }
    }
    return bare;
}

[[nodiscard]] std::string read_tour_source() {
    std::ifstream in(std::filesystem::path(SPADE_REPO_DIR) / "sandbox" / "live_tour.cpp", std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

}  // namespace

TEST(EditorInput, ATourStepNeverEndsOnAMissingPreconditionWithoutACheck) {
    const std::string source = read_tour_source();
    ASSERT_FALSE(source.empty());
    const std::string bare = silent_tour_returns(source);
    EXPECT_TRUE(bare.empty()) << "a tour step ends silently on a missing precondition:\n" << bare;
}

// The scan itself: it flags a silent return in either form and passes one that records a check, so the real tour's pass means something.
TEST(EditorInput, TheTourScanFlagsASilentReturnInEitherFormAndPassesARecordedOne) {
    const std::string silent_one_line = "t.step(\"editor\", \"x\", [&] {\n    if (!open() || scene_now().assets.empty()) return;\n});\n";
    EXPECT_NE(silent_tour_returns(silent_one_line).find("line 2"), std::string::npos);
    const std::string silent_block =
        "t.step(\"editor\", \"x\", [&] {\n    if (!open()) return;\n    if (scene_now().assets.empty()) {\n        then(3);\n        return;\n    }\n});\n";
    EXPECT_NE(silent_tour_returns(silent_block).find("line 5"), std::string::npos);
    const std::string recorded =
        "t.step(\"editor\", \"x\", [&] {\n    if (!open()) return;\n    if (!s.check(!scene_now().assets.empty(), \"has-asset\", \"\")) return;\n"
        "    if (!s.check(from.has_value(), \"in-view\", \"\")) {\n        command(undo);\n        return;\n    }\n});\n";
    EXPECT_EQ(silent_tour_returns(recorded), "");
    // before the first step is the harness's own code (the recorder, the ledger), which this rule does not govern
    EXPECT_EQ(silent_tour_returns("void f() {\n    if (x) {\n        return;\n    }\n}\n"), "");
}

// The window polls exactly the keys a keymap file can name: A-Z, 0-9, F1-F12 and the 14 named keys, each once.
TEST(KeyTable, NamesEveryKeyAKeymapFileCanNameOnceAndNothingElse) {
    std::set<std::string> table_names;
    std::set<int> codes;
    for (const ek::KeyCode& k : ek::kKeyTable) {
        EXPECT_TRUE(km::is_key_name(k.name)) << k.name << " is not a name the keymap accepts";
        EXPECT_TRUE(table_names.insert(std::string(k.name)).second) << k.name << " is in the table twice";
        EXPECT_TRUE(codes.insert(k.glfw).second) << k.glfw << " is in the table twice";
    }
    // Every name the keymap accepts is in the table.
    std::size_t expected = 0;
    for (char c = 'A'; c <= 'Z'; ++c) {
        ++expected;
        EXPECT_EQ(table_names.count(std::string(1, c)), 1u) << c;
    }
    for (char c = '0'; c <= '9'; ++c) {
        ++expected;
        EXPECT_EQ(table_names.count(std::string(1, c)), 1u) << c;
    }
    for (int f = 1; f <= 12; ++f) {
        ++expected;
        EXPECT_EQ(table_names.count("F" + std::to_string(f)), 1u) << "F" << f;
    }
    for (const std::string_view named : km::kNamedKeys) {
        ++expected;
        EXPECT_EQ(table_names.count(std::string(named)), 1u) << named;
    }
    EXPECT_EQ(ek::kKeyTable.size(), expected);
}
