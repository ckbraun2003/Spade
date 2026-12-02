// One frame of the keyboard, by the keymap's own key names ("W", "Space", "PageUp", "F3"): what the window reads and what the editor's
// keys layer (editor_keys.hpp) resolves into actions. Display-free and light, so FrameInput (orbit_camera.hpp) can carry it.
#pragma once

#include <algorithm>
#include <string>
#include <string_view>
#include <vector>

namespace spade::sandbox::keys {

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
    [[nodiscard]] bool any() const { return !down.empty() || !pressed.empty(); }
};

}  // namespace spade::sandbox::keys
