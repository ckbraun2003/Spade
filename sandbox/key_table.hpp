// The keyboard keys the editor reads, by GLFW's public key codes (stable across versions: GLFW_KEY_A is 65, GLFW_KEY_F1 is 290),
// with the name the keymap files use for each (editing/keymap.hpp's key names). Display-free so the table can be checked without a
// window: a test holds it equal to the keymap's own list of key names, and gl_target_sink.cpp holds a few of its entries to the GLFW
// macros at compile time. The windowed sink polls exactly these keys into a KeyboardFrame (keyboard_frame.hpp).
#pragma once

#include <array>
#include <string_view>

namespace spade::sandbox::keys {

struct KeyCode {
    int glfw;
    std::string_view name;
};

inline constexpr std::array<KeyCode, 62> kKeyTable = {{
    {32, "Space"}, {48, "0"}, {49, "1"}, {50, "2"}, {51, "3"}, {52, "4"}, {53, "5"}, {54, "6"}, {55, "7"}, {56, "8"},
    {57, "9"}, {65, "A"}, {66, "B"}, {67, "C"}, {68, "D"}, {69, "E"}, {70, "F"}, {71, "G"}, {72, "H"}, {73, "I"}, {74, "J"},
    {75, "K"}, {76, "L"}, {77, "M"}, {78, "N"}, {79, "O"}, {80, "P"}, {81, "Q"}, {82, "R"}, {83, "S"}, {84, "T"}, {85, "U"},
    {86, "V"}, {87, "W"}, {88, "X"}, {89, "Y"}, {90, "Z"}, {256, "Escape"}, {257, "Enter"}, {258, "Tab"}, {259, "Backspace"},
    {261, "Delete"}, {262, "Right"}, {263, "Left"}, {264, "Down"}, {265, "Up"}, {266, "PageUp"}, {267, "PageDown"},
    {268, "Home"}, {269, "End"}, {290, "F1"}, {291, "F2"}, {292, "F3"}, {293, "F4"}, {294, "F5"}, {295, "F6"}, {296, "F7"},
    {297, "F8"}, {298, "F9"}, {299, "F10"}, {300, "F11"}, {301, "F12"},
}};

}  // namespace spade::sandbox::keys
