// editing/keymap.hpp -- the keymap: which input does which editor action (BLD-312; builder spec section 4a,
// decided C11 "Realistically they should be configurable").
//
// SHARED WITH KAT'S EDITOR. Header-only, no parser and no renderer: each editor parses its own text (JSON is
// valid YAML 1.2, so one file serves a JSON reader and a YAML reader) into the small neutral value tree below and
// hands that over. The module validates the tree, merges a user's tree over the default tree, looks bindings up,
// and writes the canonical JSON text of a tree. The refusal strings, the clash rules and what an override means
// live HERE, so the two editors cannot drift.
//
// The file (keymap_version 1):  { "keymap_version": 1, "name": "...",
//   "contexts": { "global" | "world" | "scene": { "<action>": [ <input>, ... ] } } }
//   keyboard input   "W", "Ctrl+D", "Up"   (Ctrl+, Shift+, Alt+ and a name from key_names())
//   XInput input     {"xinput": "left_stick_y"}  (xinput_controls()), optional "invert": true on an axis
//   HID input        {"hid_axis": 2} or {"hid_button": 5}, optional "invert": true on an axis
//   an empty list = unbound, said explicitly.
// What an AXIS action means is pinned below (axis_value, throttle_step, the constants), not left to each editor: the
// stick's dead zone, the throttle as a RATE, the pitch sign. A later optional key on the throttle entry (an absolute
// throttle for a transmitter used as a joystick) can be added without changing a file that lacks it; it is not built.
// An action is unprefixed and in this module's catalogue (actions()), or prefixed "<namespace>.<name>" and defined by
// a host in ANY namespace. The shipped default names only `spade.*` actions; a host layers its own keymap file over
// the default (merge()) to add its own, and loads with its own namespace (load()'s `editor`): its own actions are
// checked and clash-checked, every other namespace's are carried without being checked and are left out of the
// clash check.
//
// No libm (BitPortability): nothing here needs it.

#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "core/error.hpp"

namespace spade::editing::keymap {

inline constexpr int kKeymapVersion = 1;

// ---------------------------------------------------------------------------------------------------------------------
// The neutral value tree: null, bool, number, string, list, map. A map keeps its entries in file order and may hold the
// same key twice (a parser that does not refuse that hands it over; the validator refuses it by name).
// ---------------------------------------------------------------------------------------------------------------------
struct Value {
    enum class Kind { null, boolean, number, string, list, map };
    Kind kind = Kind::null;
    bool boolean = false;
    double number = 0.0;
    std::string text;
    std::vector<Value> list;
    std::vector<std::pair<std::string, Value>> map;

    [[nodiscard]] static Value make_bool(bool b) {
        Value v;
        v.kind = Kind::boolean;
        v.boolean = b;
        return v;
    }
    [[nodiscard]] static Value make_number(double n) {
        Value v;
        v.kind = Kind::number;
        v.number = n;
        return v;
    }
    [[nodiscard]] static Value make_string(std::string s) {
        Value v;
        v.kind = Kind::string;
        v.text = std::move(s);
        return v;
    }
    [[nodiscard]] static Value make_list(std::vector<Value> items = {}) {
        Value v;
        v.kind = Kind::list;
        v.list = std::move(items);
        return v;
    }
    [[nodiscard]] static Value make_map(std::vector<std::pair<std::string, Value>> entries = {}) {
        Value v;
        v.kind = Kind::map;
        v.map = std::move(entries);
        return v;
    }

    // The first entry of a map under `key`, or nullptr (also for a value that is not a map).
    [[nodiscard]] const Value* find(std::string_view key) const {
        if (kind != Kind::map) return nullptr;
        for (const auto& e : map) {
            if (e.first == key) return &e.second;
        }
        return nullptr;
    }

    friend bool operator==(const Value&, const Value&) = default;
};

// ---------------------------------------------------------------------------------------------------------------------
// The catalogue.
// ---------------------------------------------------------------------------------------------------------------------
enum class Context { global, world, scene };
inline constexpr std::array<Context, 3> kContexts = {Context::global, Context::world, Context::scene};

[[nodiscard]] constexpr std::string_view context_name(Context c) {
    switch (c) {
        case Context::global: return "global";
        case Context::world: return "world";
        case Context::scene: return "scene";
    }
    return "global";
}

[[nodiscard]] inline std::optional<Context> context_from(std::string_view name) {
    for (const Context c : kContexts) {
        if (context_name(c) == name) return c;
    }
    return std::nullopt;
}

// The unprefixed actions of each context, in the order the binding editor lists them. The catalogue holds only what
// Spade's editor performs: it arms with one key on one toggle (Space), so that is Spade's own `spade.arm`, and it has no
// flight modes. A host's other actions (KAT's pad arm, disarm and flight-mode toggle) are the host's own, prefixed, in the
// host's file layered over the default.
[[nodiscard]] inline const std::vector<std::string_view>& actions(Context c) {
    static const std::vector<std::string_view> global = {"view_mode_next"};
    static const std::vector<std::string_view> world = {"tool_move", "tool_rotate", "tool_scale", "tool_select",
                                                        "frame_selection", "duplicate", "delete"};
    static const std::vector<std::string_view> scene = {
        "throttle_up", "throttle_down", "yaw_left", "yaw_right", "pitch_up", "pitch_down", "roll_left", "roll_right",
        "level",       "throttle",      "yaw",      "pitch",     "roll"};
    switch (c) {
        case Context::global: return global;
        case Context::world: return world;
        case Context::scene: return scene;
    }
    return global;
}

[[nodiscard]] inline bool known_action(Context c, std::string_view action) {
    const auto& list = actions(c);
    return std::find(list.begin(), list.end(), action) != list.end();
}

// Keyboard names (after any Ctrl+, Shift+, Alt+): A-Z, 0-9, F1-F12 and these.
inline constexpr std::array<std::string_view, 14> kNamedKeys = {"Up",    "Down",  "Left",   "Right",     "PageUp",
                                                                "PageDown", "Space", "Tab", "Delete", "Escape",
                                                                "Enter", "Backspace", "Home", "End"};

[[nodiscard]] inline bool is_key_name(std::string_view n) {
    if (n.size() == 1) return (n[0] >= 'A' && n[0] <= 'Z') || (n[0] >= '0' && n[0] <= '9');
    if (n.size() >= 2 && n[0] == 'F') {
        int f = 0;
        const auto r = std::from_chars(n.data() + 1, n.data() + n.size(), f);
        return r.ec == std::errc{} && r.ptr == n.data() + n.size() && f >= 1 && f <= 12 && n[1] != '0';
    }
    return std::find(kNamedKeys.begin(), kNamedKeys.end(), n) != kNamedKeys.end();
}

// The XInput control names: buttons, then axes (a stick or trigger axis may be inverted).
inline constexpr std::array<std::string_view, 14> kXInputButtons = {
    "a",    "b",          "x",           "y",         "left_shoulder", "right_shoulder", "back",
    "start", "left_thumb", "right_thumb", "dpad_up",   "dpad_down",     "dpad_left",     "dpad_right"};
inline constexpr std::array<std::string_view, 6> kXInputAxes = {"left_stick_x",  "left_stick_y",  "right_stick_x",
                                                                "right_stick_y", "left_trigger", "right_trigger"};

[[nodiscard]] inline bool is_xinput_button(std::string_view n) {
    return std::find(kXInputButtons.begin(), kXInputButtons.end(), n) != kXInputButtons.end();
}
[[nodiscard]] inline bool is_xinput_axis(std::string_view n) {
    return std::find(kXInputAxes.begin(), kXInputAxes.end(), n) != kXInputAxes.end();
}

inline constexpr int kHidAxes = 16;      // hid_axis 0..15
inline constexpr int kHidButtons = 128;  // hid_button 0..127

// ---------------------------------------------------------------------------------------------------------------------
// An input and a binding.
// ---------------------------------------------------------------------------------------------------------------------
struct Input {
    enum class Kind { key, xinput, hid_axis, hid_button };
    Kind kind = Kind::key;
    bool ctrl = false, shift = false, alt = false;  // a key
    std::string name;                                // a key's name, an xinput control's name
    int index = 0;                                   // a hid axis or button
    bool invert = false;                             // an axis

    // Same physical input (invert is how it is read, not which input it is).
    [[nodiscard]] bool same_input(const Input& o) const {
        return kind == o.kind && ctrl == o.ctrl && shift == o.shift && alt == o.alt && name == o.name && index == o.index;
    }
    friend bool operator==(const Input&, const Input&) = default;
};

// "Ctrl+Shift+Alt+W", "xinput left_stick_y", "hid axis 2": how a refusal and the binding editor name an input.
[[nodiscard]] inline std::string describe(const Input& in) {
    switch (in.kind) {
        case Input::Kind::key: {
            std::string s;
            if (in.ctrl) s += "Ctrl+";
            if (in.shift) s += "Shift+";
            if (in.alt) s += "Alt+";
            return s + in.name;
        }
        case Input::Kind::xinput: return "xinput " + in.name;
        case Input::Kind::hid_axis: return "hid axis " + std::to_string(in.index);
        case Input::Kind::hid_button: return "hid button " + std::to_string(in.index);
    }
    return {};
}

struct Binding {
    std::string action;
    std::vector<Input> inputs;  // empty = unbound
    bool foreign = false;       // another editor's prefixed action: carried, never checked

    friend bool operator==(const Binding&, const Binding&) = default;
};

struct Keymap {
    int version = kKeymapVersion;
    std::string name;
    std::string editor = "spade";  // this editor's action prefix
    std::array<std::vector<Binding>, 3> contexts;  // by Context, each sorted by action

    [[nodiscard]] const std::vector<Binding>& in(Context c) const { return contexts[static_cast<std::size_t>(c)]; }
    [[nodiscard]] std::vector<Binding>& in(Context c) { return contexts[static_cast<std::size_t>(c)]; }

    [[nodiscard]] const Binding* find(Context c, std::string_view action) const {
        for (const Binding& b : in(c)) {
            if (b.action == action) return &b;
        }
        return nullptr;
    }
    friend bool operator==(const Keymap&, const Keymap&) = default;
};

// ---------------------------------------------------------------------------------------------------------------------
// Loading: a tree -> a Keymap, or one named refusal ("keymap: scene: pilot_thrust: unknown action").
// ---------------------------------------------------------------------------------------------------------------------
enum class LoadMode {
    complete,  // the shipped default: name and contexts required
    partial,   // a user's file: only the bindings that differ; name and contexts optional
};

namespace detail {

[[nodiscard]] inline Error refuse(std::string text) { return Error{Code::invalid_argument, "keymap: " + std::move(text)}; }

[[nodiscard]] inline bool is_ident(std::string_view s) {
    if (s.empty() || !(s[0] >= 'a' && s[0] <= 'z')) return false;
    for (const char ch : s) {
        if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_')) return false;
    }
    return true;
}

// "kat.play_pause" -> prefix "kat"; nullopt for an unprefixed (or malformed-prefix) id.
[[nodiscard]] inline std::optional<std::string_view> prefix_of(std::string_view action) {
    const std::size_t dot = action.find('.');
    if (dot == std::string_view::npos) return std::nullopt;
    const std::string_view prefix = action.substr(0, dot);
    const std::string_view rest = action.substr(dot + 1);
    if (!is_ident(prefix) || !is_ident(rest)) return std::nullopt;
    return prefix;
}

[[nodiscard]] inline Result<Input> parse_key(std::string_view text) {
    Input in;
    in.kind = Input::Kind::key;
    std::size_t pos = 0;
    while (true) {
        const std::size_t plus = text.find('+', pos);
        const std::string_view part = text.substr(pos, plus == std::string_view::npos ? plus : plus - pos);
        if (plus == std::string_view::npos) {
            if (!is_key_name(part)) return std::unexpected(Error{Code::invalid_argument, "unknown key '" + std::string(text) + "'"});
            in.name = std::string(part);
            return in;
        }
        bool* flag = part == "Ctrl" ? &in.ctrl : part == "Shift" ? &in.shift : part == "Alt" ? &in.alt : nullptr;
        if (flag == nullptr) return std::unexpected(Error{Code::invalid_argument, "unknown key '" + std::string(text) + "'"});
        if (*flag) return std::unexpected(Error{Code::invalid_argument, "key '" + std::string(text) + "' repeats " + std::string(part)});
        *flag = true;
        pos = plus + 1;
    }
}

[[nodiscard]] inline std::optional<int> whole_number(const Value& v, int lo, int hi) {
    if (v.kind != Value::Kind::number) return std::nullopt;
    const double d = v.number;
    if (!(d >= static_cast<double>(lo) && d <= static_cast<double>(hi))) return std::nullopt;
    const int i = static_cast<int>(d);
    if (static_cast<double>(i) != d) return std::nullopt;
    return i;
}

// One input value (a string, or a map with one device field and optional invert).
[[nodiscard]] inline Result<Input> parse_input(const Value& v) {
    auto bad = [](std::string text) { return std::unexpected(Error{Code::invalid_argument, std::move(text)}); };
    if (v.kind == Value::Kind::string) return parse_key(v.text);
    if (v.kind != Value::Kind::map) return bad("must be a key name or a device input");
    Input in;
    int device_fields = 0;
    bool saw_invert = false;
    for (const auto& [key, val] : v.map) {
        if (key == "xinput") {
            ++device_fields;
            if (val.kind != Value::Kind::string) return bad("xinput must be a control name");
            in.kind = Input::Kind::xinput;
            in.name = val.text;
            if (!is_xinput_button(in.name) && !is_xinput_axis(in.name)) return bad("unknown xinput control '" + in.name + "'");
        } else if (key == "hid_axis") {
            ++device_fields;
            const std::optional<int> n = whole_number(val, 0, kHidAxes - 1);
            if (!n) return bad("hid_axis must be a whole number 0 to " + std::to_string(kHidAxes - 1));
            in.kind = Input::Kind::hid_axis;
            in.index = *n;
        } else if (key == "hid_button") {
            ++device_fields;
            const std::optional<int> n = whole_number(val, 0, kHidButtons - 1);
            if (!n) return bad("hid_button must be a whole number 0 to " + std::to_string(kHidButtons - 1));
            in.kind = Input::Kind::hid_button;
            in.index = *n;
        } else if (key == "invert") {
            if (val.kind != Value::Kind::boolean) return bad("invert must be true or false");
            saw_invert = true;
            in.invert = val.boolean;
        } else {
            return bad("unknown field '" + key + "'");
        }
    }
    if (device_fields != 1) return bad("a device input has exactly one of xinput, hid_axis, hid_button");
    const bool axis = in.kind == Input::Kind::hid_axis || (in.kind == Input::Kind::xinput && is_xinput_axis(in.name));
    if (saw_invert && !axis) return bad("invert is only for an axis");
    return in;
}

// A refusal naming two actions that share an input: "scene: W is bound to both throttle_up and yaw_left".
[[nodiscard]] inline Error clash(Context c, const Input& in, std::string_view first, Context first_c,
                                 std::string_view second) {
    std::string a(first);
    if (first_c == Context::global && c != Context::global) a += " (global)";
    return refuse(std::string(context_name(c)) + ": " + describe(in) + " is bound to both " + a + " and " +
                  std::string(second));
}

}  // namespace detail

// The clash rule: within a context, and between `global` and a context, no input does two actions. Another editor's
// prefixed actions are left out.
[[nodiscard]] inline Result<void> check_clashes(const Keymap& km) {
    for (const Context c : kContexts) {
        const std::vector<Binding>& list = km.in(c);
        for (std::size_t i = 0; i < list.size(); ++i) {
            if (list[i].foreign) continue;
            for (const Input& a : list[i].inputs) {
                for (std::size_t j = i + 1; j < list.size(); ++j) {
                    if (list[j].foreign) continue;
                    for (const Input& b : list[j].inputs) {
                        if (a.same_input(b)) return std::unexpected(detail::clash(c, a, list[i].action, c, list[j].action));
                    }
                }
                if (c == Context::global) continue;
                for (const Binding& g : km.in(Context::global)) {
                    if (g.foreign) continue;
                    for (const Input& b : g.inputs) {
                        if (a.same_input(b)) return std::unexpected(detail::clash(c, a, g.action, Context::global, list[i].action));
                    }
                }
            }
        }
    }
    return {};
}

[[nodiscard]] inline Result<Keymap> load(const Value& tree, LoadMode mode = LoadMode::complete,
                                         std::string_view editor = "spade") {
    using detail::refuse;
    if (tree.kind != Value::Kind::map) return std::unexpected(refuse("the file is not a map"));
    Keymap km;
    km.editor = std::string(editor);
    // Top-level keys: each once, only the known ones.
    for (std::size_t i = 0; i < tree.map.size(); ++i) {
        const std::string& k = tree.map[i].first;
        if (k != "keymap_version" && k != "name" && k != "contexts") return std::unexpected(refuse(k + ": unknown key"));
        for (std::size_t j = 0; j < i; ++j) {
            if (tree.map[j].first == k) return std::unexpected(refuse(k + ": listed twice"));
        }
    }
    const Value* version = tree.find("keymap_version");
    if (version == nullptr) return std::unexpected(refuse("keymap_version: missing"));
    const std::optional<int> v = detail::whole_number(*version, 0, 1000000);
    if (!v || *v != kKeymapVersion) return std::unexpected(refuse("keymap_version: not supported (this reads " + std::to_string(kKeymapVersion) + ")"));
    km.version = *v;
    if (const Value* name = tree.find("name")) {
        if (name->kind != Value::Kind::string) return std::unexpected(refuse("name: must be a string"));
        if (name->text.empty()) return std::unexpected(refuse("name: must not be empty"));
        km.name = name->text;
    } else if (mode == LoadMode::complete) {
        return std::unexpected(refuse("name: missing"));
    }
    const Value* contexts = tree.find("contexts");
    if (contexts == nullptr) {
        if (mode == LoadMode::complete) return std::unexpected(refuse("contexts: missing"));
        return km;
    }
    if (contexts->kind != Value::Kind::map) return std::unexpected(refuse("contexts: must be a map"));
    for (std::size_t ci = 0; ci < contexts->map.size(); ++ci) {
        const auto& [cname, actions_value] = contexts->map[ci];
        const std::optional<Context> ctx = context_from(cname);
        if (!ctx) return std::unexpected(refuse("contexts: " + cname + ": unknown context (global, world, scene)"));
        for (std::size_t j = 0; j < ci; ++j) {
            if (contexts->map[j].first == cname) return std::unexpected(refuse("contexts: " + cname + ": listed twice"));
        }
        if (actions_value.kind != Value::Kind::map) return std::unexpected(refuse(cname + ": must be a map of actions"));
        std::vector<Binding>& out = km.in(*ctx);
        for (std::size_t ai = 0; ai < actions_value.map.size(); ++ai) {
            const auto& [action, inputs] = actions_value.map[ai];
            const std::string where = cname + ": " + action + ": ";
            for (std::size_t j = 0; j < ai; ++j) {
                if (actions_value.map[j].first == action) return std::unexpected(refuse(where + "listed twice"));
            }
            Binding b;
            b.action = action;
            if (const std::optional<std::string_view> prefix = detail::prefix_of(action)) {
                b.foreign = *prefix != editor;
            } else if (!known_action(*ctx, action)) {
                return std::unexpected(refuse(where + "unknown action"));
            }
            if (inputs.kind != Value::Kind::list) return std::unexpected(refuse(where + "must be a list of inputs (an empty list is unbound)"));
            for (std::size_t ii = 0; ii < inputs.list.size(); ++ii) {
                Result<Input> in = detail::parse_input(inputs.list[ii]);
                if (!in) return std::unexpected(refuse(where + "input " + std::to_string(ii + 1) + ": " + in.error().context));
                for (const Input& earlier : b.inputs) {
                    if (earlier.same_input(*in)) return std::unexpected(refuse(where + describe(*in) + " listed twice"));
                }
                b.inputs.push_back(std::move(*in));
            }
            out.push_back(std::move(b));
        }
        std::sort(out.begin(), out.end(), [](const Binding& a, const Binding& b) { return a.action < b.action; });
    }
    if (Result<void> ok = check_clashes(km); !ok) return std::unexpected(ok.error());
    return km;
}

// The user's bindings over the default's: an action the user lists takes the user's inputs (an empty list unbinds
// it), every other action keeps the default's. Refused, naming both actions, when the result gives one input two
// actions; the caller then keeps the default and tells the user why.
[[nodiscard]] inline Result<Keymap> merge(const Keymap& base, const Keymap& user) {
    Keymap out = base;
    for (const Context c : kContexts) {
        for (const Binding& u : user.in(c)) {
            const auto it = std::find_if(out.in(c).begin(), out.in(c).end(), [&](const Binding& b) { return b.action == u.action; });
            if (it != out.in(c).end()) {
                *it = u;
            } else {
                out.in(c).push_back(u);
            }
        }
        std::sort(out.in(c).begin(), out.in(c).end(), [](const Binding& a, const Binding& b) { return a.action < b.action; });
    }
    if (Result<void> ok = check_clashes(out); !ok) return std::unexpected(ok.error());
    return out;
}

// The action `pressed` does when `active` is the editor's mode: the mode's own action first, then `global`'s.
// Another editor's prefixed actions never answer.
[[nodiscard]] inline std::optional<std::string_view> action_for(const Keymap& km, Context active, const Input& pressed) {
    for (const Context c : {active, Context::global}) {
        for (const Binding& b : km.in(c)) {
            if (b.foreign) continue;
            for (const Input& in : b.inputs) {
                if (in.same_input(pressed)) return std::string_view(b.action);
            }
        }
        if (active == Context::global) break;
    }
    return std::nullopt;
}

// A keyboard-only editor skips pad and HID inputs; for a USER file it names what it skipped (the shipped default
// is skipped silently, so a clean install starts with no warning).
[[nodiscard]] inline std::vector<std::string> unsupported_inputs(const Keymap& km) {
    std::vector<std::string> out;
    for (const Context c : kContexts) {
        for (const Binding& b : km.in(c)) {
            if (b.foreign) continue;
            for (const Input& in : b.inputs) {
                if (in.kind == Input::Kind::key) continue;
                out.push_back("keymap: " + std::string(context_name(c)) + ": " + b.action + ": " + describe(in) +
                              " is not supported by this editor (keyboard only), skipped");
            }
        }
    }
    return out;
}

// ---------------------------------------------------------------------------------------------------------------------
// What the pilot axes MEAN (Mode 2, the layout KAT's editor already flies; confirmed by KAT 2026-12-01). One definition
// for both editors, so they cannot drift. A pad reads its raw stick as -1..1 (+y = pushed forward or up, +x = right).
//   left_stick_y   throttle RATE:  throttle += axis x kThrottleRatePerSecond x dt, clamped to 0..1. Centred holds the
//                  level; down ramps down. The throttle is never the stick's position.
//   left_stick_x   yaw, with the stick's sign.        right_stick_x   roll, with the stick's sign.
//   right_stick_y  pitch: pushed forward (+y) = pitch +1 = nose DOWN (positive pitch is nose down).
//   Every axis has the dead zone, rescaled so the zone's edge is 0, then the entry's `invert`.
// The ramp integrates SIMULATION time: pass the simulated seconds a step advances. Paused is 0 s, so the level does not
// move; 10x speed is 10x the simulated seconds per wall tick, so a second of simulation feels the same at any speed.
// ---------------------------------------------------------------------------------------------------------------------
inline constexpr float kAxisDeadZone = 0.10f;          // of full deflection, per axis
inline constexpr float kThrottleRatePerSecond = 0.6f;  // full stick moves the level 0.6 a second

// One axis through the dead zone: |raw| <= 0.10 is 0; beyond it (|raw| - 0.10) / 0.90 with the raw sign, so the edge is 0
// and full deflection is 1; `invert` flips the sign. A raw value past +-1 counts as +-1; NaN counts as 0.
[[nodiscard]] inline float axis_value(float raw, bool invert = false) {
    if (!(raw == raw)) return 0.0f;
    const float sign = raw < 0.0f ? -1.0f : 1.0f;
    float mag = raw < 0.0f ? -raw : raw;
    if (mag > 1.0f) mag = 1.0f;
    if (mag <= kAxisDeadZone) return 0.0f;
    const float v = sign * ((mag - kAxisDeadZone) / (1.0f - kAxisDeadZone));
    return invert ? -v : v;
}

// The throttle level after `sim_dt_s` simulated seconds with the throttle axis at `axis` (already through axis_value):
// level + axis x 0.6 x dt, clamped to 0..1. A dt of 0 (paused) or less leaves the level as it is.
[[nodiscard]] inline float throttle_step(float level, float axis, float sim_dt_s) {
    if (!(sim_dt_s > 0.0f)) return level < 0.0f ? 0.0f : (level > 1.0f ? 1.0f : level);
    float next = level + axis * kThrottleRatePerSecond * sim_dt_s;
    if (!(next == next)) next = level;
    return next < 0.0f ? 0.0f : (next > 1.0f ? 1.0f : next);
}

// ---------------------------------------------------------------------------------------------------------------------
// Writing: a Keymap -> a tree, and a tree -> its canonical JSON text (sorted keys, 2 spaces, lists of plain inputs on
// one line, one newline at the end). The shipped default is stored in exactly this form.
// ---------------------------------------------------------------------------------------------------------------------
[[nodiscard]] inline Value to_value(const Keymap& km) {
    std::vector<std::pair<std::string, Value>> contexts;
    for (const Context c : kContexts) {
        if (km.in(c).empty()) continue;
        std::vector<std::pair<std::string, Value>> actions_out;
        for (const Binding& b : km.in(c)) {
            std::vector<Value> inputs;
            for (const Input& in : b.inputs) {
                if (in.kind == Input::Kind::key) {
                    inputs.push_back(Value::make_string(describe(in)));
                    continue;
                }
                std::vector<std::pair<std::string, Value>> m;
                switch (in.kind) {
                    case Input::Kind::xinput: m.emplace_back("xinput", Value::make_string(in.name)); break;
                    case Input::Kind::hid_axis: m.emplace_back("hid_axis", Value::make_number(in.index)); break;
                    case Input::Kind::hid_button: m.emplace_back("hid_button", Value::make_number(in.index)); break;
                    case Input::Kind::key: break;
                }
                if (in.invert) m.emplace_back("invert", Value::make_bool(true));
                inputs.push_back(Value::make_map(std::move(m)));
            }
            actions_out.emplace_back(b.action, Value::make_list(std::move(inputs)));
        }
        contexts.emplace_back(std::string(context_name(c)), Value::make_map(std::move(actions_out)));
    }
    std::vector<std::pair<std::string, Value>> top;
    top.emplace_back("keymap_version", Value::make_number(km.version));
    if (!km.name.empty()) top.emplace_back("name", Value::make_string(km.name));
    if (!contexts.empty()) top.emplace_back("contexts", Value::make_map(std::move(contexts)));
    return Value::make_map(std::move(top));
}

namespace detail {

inline void write_string(std::string& out, std::string_view s) {
    out += '"';
    for (const char ch : s) {
        const auto u = static_cast<unsigned char>(ch);
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (u < 0x20) {
                    constexpr std::string_view hex = "0123456789abcdef";
                    out += "\\u00";
                    out += hex[u >> 4];
                    out += hex[u & 15u];
                } else {
                    out += ch;
                }
        }
    }
    out += '"';
}

inline void write_number(std::string& out, double n) {
    char buf[40];
    const bool whole = n > -1e15 && n < 1e15 && static_cast<double>(static_cast<std::int64_t>(n)) == n;
    std::to_chars_result r{};
    if (whole) {
        r = std::to_chars(buf, buf + sizeof buf, static_cast<std::int64_t>(n));
    } else if (n - n == 0.0) {  // finite
        r = std::to_chars(buf, buf + sizeof buf, n);
    } else {
        out += "null";  // JSON has no NaN or infinity
        return;
    }
    out.append(buf, r.ptr);
}

[[nodiscard]] inline bool scalar(const Value& v) { return v.kind != Value::Kind::list && v.kind != Value::Kind::map; }

[[nodiscard]] inline bool flat_map(const Value& v) {
    return v.kind == Value::Kind::map && std::all_of(v.map.begin(), v.map.end(), [](const auto& e) { return scalar(e.second); });
}

[[nodiscard]] inline bool flat_list(const Value& v) {
    return v.kind == Value::Kind::list && std::all_of(v.list.begin(), v.list.end(), [](const Value& e) { return scalar(e) || flat_map(e); });
}

[[nodiscard]] inline std::vector<const std::pair<std::string, Value>*> sorted_entries(const Value& m) {
    std::vector<const std::pair<std::string, Value>*> e;
    for (const auto& entry : m.map) e.push_back(&entry);
    std::stable_sort(e.begin(), e.end(), [](const auto* a, const auto* b) { return a->first < b->first; });
    return e;
}

inline void write_value(std::string& out, const Value& v, int depth);

inline void write_inline(std::string& out, const Value& v) {
    if (v.kind == Value::Kind::list) {
        out += '[';
        for (std::size_t i = 0; i < v.list.size(); ++i) {
            if (i != 0) out += ", ";
            write_inline(out, v.list[i]);
        }
        out += ']';
    } else if (v.kind == Value::Kind::map) {
        out += '{';
        bool first = true;
        for (const auto* e : sorted_entries(v)) {
            if (!first) out += ", ";
            first = false;
            write_string(out, e->first);
            out += ": ";
            write_inline(out, e->second);
        }
        out += '}';
    } else {
        write_value(out, v, 0);
    }
}

inline void write_value(std::string& out, const Value& v, int depth) {
    switch (v.kind) {
        case Value::Kind::null: out += "null"; return;
        case Value::Kind::boolean: out += v.boolean ? "true" : "false"; return;
        case Value::Kind::number: write_number(out, v.number); return;
        case Value::Kind::string: write_string(out, v.text); return;
        case Value::Kind::list:
            if (v.list.empty()) {
                out += "[]";
            } else if (flat_list(v)) {
                write_inline(out, v);
            } else {
                out += "[\n";
                for (std::size_t i = 0; i < v.list.size(); ++i) {
                    out.append(static_cast<std::size_t>(depth + 1) * 2, ' ');
                    write_value(out, v.list[i], depth + 1);
                    out += i + 1 < v.list.size() ? ",\n" : "\n";
                }
                out.append(static_cast<std::size_t>(depth) * 2, ' ');
                out += ']';
            }
            return;
        case Value::Kind::map: {
            if (v.map.empty()) {
                out += "{}";
                return;
            }
            const auto entries = sorted_entries(v);
            out += "{\n";
            for (std::size_t i = 0; i < entries.size(); ++i) {
                out.append(static_cast<std::size_t>(depth + 1) * 2, ' ');
                write_string(out, entries[i]->first);
                out += ": ";
                write_value(out, entries[i]->second, depth + 1);
                out += i + 1 < entries.size() ? ",\n" : "\n";
            }
            out.append(static_cast<std::size_t>(depth) * 2, ' ');
            out += '}';
            return;
        }
    }
}

}  // namespace detail

// The canonical JSON text of a tree, ending in one newline.
[[nodiscard]] inline std::string to_json(const Value& v) {
    std::string out;
    detail::write_value(out, v, 0);
    out += '\n';
    return out;
}

}  // namespace spade::editing::keymap
