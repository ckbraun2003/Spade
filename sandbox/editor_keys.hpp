// What the keys do, from the keymap (builder spec 4a/4b), display-free. The window reads the keyboard into a KeyboardFrame by the
// keymap's own key names; this turns a frame into the editor's ACTIONS (resolve), the pilot's keys (pilot_keys_of) and the editor's
// input mode (World or Scene, switched by view_mode_next, Tab, or F3 as the fallback), and loads the keymap from the two files:
// the default shipped beside the exe and the user's keymap.user.json over it. Nothing here knows GLFW or ImGui.
//
//   Input modes   World = the scene is being built (tools, gizmo, camera); Scene = the run is being flown (the pilot's keys). Each
//                 is a keymap context; `global` actions answer in both. The window decides what each mode draws.
//   Modifiers     exact: "W" answers only with Ctrl, Shift and Alt all up; "Ctrl+D" only with exactly Ctrl.
//   Flying        in World, with the right mouse button held, W/A/S/D/Q/E fly the camera, so the World tool actions
//                 (tool_move, tool_rotate, tool_scale, tool_select) are quiet then; delete, duplicate and frame_selection are not.
//   The pilot     pitch_up is the key ABOVE pitch_down, the Up key, and it tips the nose DOWN (pitch -1), as the arrow keys always
//                 did and as Mode 2's forward stick does (keymap.hpp); roll_right is +1; yaw_left is +1 (positive yaw is
//                 left); spade.arm toggles on its edge; level is an edge.
//   Throttle      throttle_up less throttle_down is the axis, +-1; flight::apply_pilot_keys moves the level by it with
//                 editing::keymap::throttle_step on SIMULATION time (0.6 a second, none while paused).
//   Files         a refused DEFAULT is an error the editor stops on, named; a refused or unreadable USER file is a warning
//                 ("keymap.user.json not used: <why>") and the default stays; pad and HID inputs in a user file are named
//                 and skipped, in the default they are skipped silently (a keyboard-only editor).
#pragma once

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "core/error.hpp"
#include "editing/keymap.hpp"
#include "editing/keymap_reader.hpp"
#include "pilot_keys.hpp"

namespace spade::sandbox::keys {

namespace km = ::spade::editing::keymap;

enum class InputMode { world, scene };

[[nodiscard]] constexpr km::Context context_of(InputMode m) noexcept {
    return m == InputMode::scene ? km::Context::scene : km::Context::world;
}
[[nodiscard]] constexpr InputMode next_mode(InputMode m) noexcept {
    return m == InputMode::world ? InputMode::scene : InputMode::world;
}
[[nodiscard]] constexpr std::string_view mode_name(InputMode m) noexcept { return m == InputMode::world ? "World" : "Scene"; }

// One frame of the keyboard, by the keymap's key names ("W", "Space", "PageUp", "F3"), with the modifiers as they stand.
struct KeyboardFrame {
    std::vector<std::string> down;     // the keys held
    std::vector<std::string> pressed;  // the keys that went down this frame (an edge; each is also in `down`)
    bool ctrl = false;
    bool shift = false;
    bool alt = false;
    bool right_button = false;  // the right mouse button is held

    [[nodiscard]] bool is_down(std::string_view name) const {
        return std::find(down.begin(), down.end(), name) != down.end();
    }
    [[nodiscard]] bool went_down(std::string_view name) const {
        return std::find(pressed.begin(), pressed.end(), name) != pressed.end();
    }
};

// What a frame does: the actions whose input is held, and those whose input went down this frame.
struct ActionFrame {
    std::vector<std::string> held;
    std::vector<std::string> pressed;

    [[nodiscard]] bool holds(std::string_view action) const {
        return std::find(held.begin(), held.end(), action) != held.end();
    }
    [[nodiscard]] bool presses(std::string_view action) const {
        return std::find(pressed.begin(), pressed.end(), action) != pressed.end();
    }
};

namespace detail {

[[nodiscard]] inline bool key_matches(const km::Input& in, const KeyboardFrame& f, bool edge) {
    if (in.kind != km::Input::Kind::key) return false;
    if (in.ctrl != f.ctrl || in.shift != f.shift || in.alt != f.alt) return false;
    return edge ? f.went_down(in.name) : f.is_down(in.name);
}

// The World tools take W/A/S/D/Q/E's place while the right button flies the camera.
[[nodiscard]] inline bool is_world_tool(std::string_view action) { return action.substr(0, 5) == "tool_"; }

}  // namespace detail

// The actions `frame` does in `mode`: the mode's own bindings, then `global`'s. Another editor's prefixed actions never answer.
[[nodiscard]] inline ActionFrame resolve(const km::Keymap& map, InputMode mode, const KeyboardFrame& frame) {
    ActionFrame out;
    const bool flying = mode == InputMode::world && frame.right_button;
    for (const km::Context c : {context_of(mode), km::Context::global}) {
        for (const km::Binding& b : map.in(c)) {
            if (b.foreign) continue;
            if (flying && detail::is_world_tool(b.action)) continue;
            bool held = false;
            bool edge = false;
            for (const km::Input& in : b.inputs) {
                held = held || detail::key_matches(in, frame, false);
                edge = edge || detail::key_matches(in, frame, true);
            }
            if (held) out.held.push_back(b.action);
            if (edge) out.pressed.push_back(b.action);
        }
    }
    return out;
}

// F3 is the mode key's fallback, for a keyboard where Tab is taken: only while no binding of the keymap uses plain F3.
[[nodiscard]] inline bool f3_is_free(const km::Keymap& map) {
    for (const km::Context c : km::kContexts) {
        for (const km::Binding& b : map.in(c)) {
            for (const km::Input& in : b.inputs) {
                if (in.kind == km::Input::Kind::key && in.name == "F3" && !in.ctrl && !in.shift && !in.alt) return false;
            }
        }
    }
    return true;
}

// The mode after this frame: view_mode_next (Tab) or the F3 fallback moves to the other mode.
[[nodiscard]] inline InputMode mode_after(const km::Keymap& map, InputMode mode, const KeyboardFrame& frame,
                                          const ActionFrame& actions) {
    const bool f3 = frame.went_down("F3") && !frame.ctrl && !frame.shift && !frame.alt && f3_is_free(map);
    return actions.presses("view_mode_next") || f3 ? next_mode(mode) : mode;
}

// The pilot's keys for the frame's scene actions (none in World: resolve gives no scene action there).
[[nodiscard]] inline flight::PilotKeys pilot_keys_of(const ActionFrame& a) {
    const auto axis = [&](std::string_view plus, std::string_view minus) {
        return (a.holds(plus) ? 1.0f : 0.0f) - (a.holds(minus) ? 1.0f : 0.0f);
    };
    flight::PilotKeys k;
    k.arm_pressed = a.presses("spade.arm");
    k.throttle = axis("throttle_up", "throttle_down");
    k.pitch = axis("pitch_down", "pitch_up");  // pitch_up is the Up key: nose DOWN, -1
    k.roll = axis("roll_right", "roll_left");
    k.yaw = axis("yaw_left", "yaw_right");  // yaw_left is +1
    k.level_pressed = a.presses("level");
    return k;
}

namespace detail {

// The first keyboard input bound to a scene action ("W", "Ctrl+D"), or "" when it has none.
[[nodiscard]] inline std::string key_of(const km::Keymap& map, std::string_view action) {
    if (const km::Binding* b = map.find(km::Context::scene, action)) {
        for (const km::Input& in : b->inputs) {
            if (in.kind == km::Input::Kind::key) return km::describe(in);
        }
    }
    return {};
}

// "W/S throttle": the two keys, or the one that is bound; nothing when neither is.
[[nodiscard]] inline std::string pair_help(const km::Keymap& map, std::string_view a, std::string_view b, std::string_view what) {
    const std::string ka = key_of(map, a);
    const std::string kb = key_of(map, b);
    if (ka.empty() && kb.empty()) return {};
    return (ka.empty() ? kb : kb.empty() ? ka : ka + "/" + kb) + " " + std::string(what);
}

}  // namespace detail

// The Pilot section's one line of keys, from the keymap in use, so a rebound key is the one it names:
// "Space arm/disarm, W/S throttle, Up/Down pitch, Left/Right roll, A/D turn, R level" for the shipped default.
[[nodiscard]] inline std::string pilot_help(const km::Keymap& map) {
    std::string out;
    const auto add = [&](const std::string& part) {
        if (part.empty()) return;
        out += (out.empty() ? "" : ", ") + part;
    };
    const std::string arm = detail::key_of(map, "spade.arm");
    add(arm.empty() ? std::string{} : arm + " arm/disarm");
    add(detail::pair_help(map, "throttle_up", "throttle_down", "throttle"));
    add(detail::pair_help(map, "pitch_up", "pitch_down", "pitch"));
    add(detail::pair_help(map, "roll_left", "roll_right", "roll"));
    add(detail::pair_help(map, "yaw_left", "yaw_right", "turn"));
    const std::string level = detail::key_of(map, "level");
    add(level.empty() ? std::string{} : level + " level");
    return out;
}

// ---------------------------------------------------------------------------------------------------------------------
// The files.
// ---------------------------------------------------------------------------------------------------------------------
inline constexpr const char* kDefaultKeymapFile = "default.keymap.json";  // in <exe dir>/keymaps/
inline constexpr const char* kUserKeymapFile = "keymap.user.json";        // in the user data folder

struct Loaded {
    km::Keymap map;
    std::vector<std::string> warnings;  // for the console and the status line
};

[[nodiscard]] inline Result<Loaded> load_keymap(std::string_view default_text, std::optional<std::string_view> user_text) {
    const auto stop = [](const Error& e) {
        return std::unexpected(Error{e.code, std::string("the default keymap is not usable: ") + e.context});
    };
    const Result<km::Value> tree = km::read_text(default_text);
    if (!tree) return stop(tree.error());
    Result<km::Keymap> base = km::load(*tree, km::LoadMode::complete);
    if (!base) return stop(base.error());
    Loaded out{std::move(*base), {}};
    if (!user_text) return out;

    const auto not_used = [&](const Error& e) {
        out.warnings.push_back(std::string(kUserKeymapFile) + " not used: " + e.context);
        return out;
    };
    const Result<km::Value> user_tree = km::read_text(*user_text);
    if (!user_tree) return not_used(user_tree.error());
    const Result<km::Keymap> user = km::load(*user_tree, km::LoadMode::partial);
    if (!user) return not_used(user.error());
    Result<km::Keymap> merged = km::merge(out.map, *user);
    if (!merged) return not_used(merged.error());
    out.map = std::move(*merged);
    for (std::string& w : km::unsupported_inputs(*user)) out.warnings.push_back(std::move(w));
    return out;
}

[[nodiscard]] inline std::optional<std::string> read_text_file(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in) return std::nullopt;
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

// The default from `default_file` (missing or refused: an error naming the file) and the user's from `user_file` when it is
// there (absent is normal; present but unreadable is a warning).
[[nodiscard]] inline Result<Loaded> load_keymap_files(const std::filesystem::path& default_file,
                                                      const std::filesystem::path& user_file) {
    const std::optional<std::string> base = read_text_file(default_file);
    if (!base) {
        return std::unexpected(Error{Code::not_found, "the default keymap is missing: " + default_file.generic_string() +
                                                          " (the installer puts it beside the editor)"});
    }
    std::error_code ec;
    std::optional<std::string> user;
    std::string unreadable;
    if (!user_file.empty() && std::filesystem::exists(user_file, ec)) {
        user = read_text_file(user_file);
        if (!user) unreadable = std::string(kUserKeymapFile) + " not used: it could not be read: " + user_file.generic_string();
    }
    Result<Loaded> out = load_keymap(*base, user ? std::optional<std::string_view>(*user) : std::nullopt);
    if (out && !unreadable.empty()) out->warnings.push_back(std::move(unreadable));
    return out;
}

}  // namespace spade::sandbox::keys
