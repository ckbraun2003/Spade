// The editor's input, from the keymap (builder spec 4a/4b; BLD-310, BLD-312, BLD-406), display-free. The window reads the keyboard into
// FrameInput::keyboard; this turns that into the FrameInput fields the session acts on (the tool keys, Delete, Ctrl+D, F, the pilot's
// keys), switches the input mode (Tab, F3), and keeps the Play/Stop rule: Play puts the editor in Scene mode, Stop returns the mode
// and the camera pose from before Play. The session is a thin shell over it, so every decision here is tested without a window.
//
//   A caller that supplies the legacy fields itself (the live tour, a test) keeps them: they are added to, never replaced.
//   World mode  the camera's WASD/QE move (the window sets them only while the right button is held) are kept; the tool keys are quiet
//               then (editor_keys.hpp resolve()).
//   Scene mode  W/A/S/D/Q/E are the pilot's, so the camera's move is zeroed; the right button still orbits.
#pragma once

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "editor_keys.hpp"
#include "orbit_camera.hpp"

namespace spade::sandbox::keys {

class EditorInput {
  public:
    explicit EditorInput(Loaded loaded) : loaded_(std::move(loaded)) {}

    [[nodiscard]] InputMode mode() const noexcept { return mode_; }
    [[nodiscard]] const km::Keymap& keymap() const noexcept { return loaded_.map; }
    [[nodiscard]] const std::vector<std::string>& warnings() const noexcept { return loaded_.warnings; }
    // The Pilot section's line of keys, and the mode button's key, from the keymap in use.
    [[nodiscard]] std::string pilot_help() const { return keys::pilot_help(loaded_.map); }
    [[nodiscard]] std::string mode_key() const { return keys::mode_key_name(loaded_.map); }

    // The toolbar's mode button.
    void toggle_mode() noexcept { mode_ = next_mode(mode_); }

    // One frame: `in` as the window filled it, to what the session acts on.
    [[nodiscard]] FrameInput apply(const FrameInput& in) {
        FrameInput out = in;
        const ActionFrame actions = resolve(loaded_.map, mode_, in.keyboard);
        // World: the tools, Delete, Ctrl+D, F.
        out.tool_move_pressed = out.tool_move_pressed || actions.presses("tool_move");
        out.tool_rotate_pressed = out.tool_rotate_pressed || actions.presses("tool_rotate");
        out.tool_scale_pressed = out.tool_scale_pressed || actions.presses("tool_scale");
        out.delete_pressed = out.delete_pressed || actions.presses("delete");
        out.duplicate_pressed = out.duplicate_pressed || actions.presses("duplicate");
        out.frame_pressed = out.frame_pressed || actions.presses("frame_selection");
        // Scene: the pilot's keys, into the fields the session already hands the workspace.
        const flight::PilotKeys k = pilot_keys_of(actions);
        out.arm_pressed = out.arm_pressed || k.arm_pressed;
        out.level_pressed = out.level_pressed || k.level_pressed;
        out.throttle = std::clamp(out.throttle + k.throttle, -1.0f, 1.0f);
        out.attitude_pitch = std::clamp(out.attitude_pitch + k.pitch, -1.0f, 1.0f);
        out.attitude_roll = std::clamp(out.attitude_roll + k.roll, -1.0f, 1.0f);
        out.attitude_yaw = std::clamp(out.attitude_yaw + k.yaw, -1.0f, 1.0f);
        // The camera's move is World's.
        if (mode_ == InputMode::scene) out.move_forward = out.move_right = out.move_up = 0.0f;
        // The mode key, last: this frame's keys were Scene's or World's as they stood when it was pressed.
        mode_ = mode_after(loaded_.map, mode_, in.keyboard, actions);
        return out;
    }

    // BLD-406: called every frame with whether a run is going. Play (not running -> running) remembers the mode and the camera
    // pose and enters Scene; Stop (running -> not) gives both back, whatever the mode was switched to meanwhile.
    void run_state(bool running, OrbitCamera& camera) {
        if (running && !was_running_) {
            before_play_mode_ = mode_;
            before_play_camera_ = camera;
            mode_ = InputMode::scene;
        } else if (!running && was_running_) {
            mode_ = before_play_mode_;
            camera = before_play_camera_;
        }
        was_running_ = running;
    }

  private:
    Loaded loaded_;
    InputMode mode_ = InputMode::world;
    bool was_running_ = false;
    InputMode before_play_mode_ = InputMode::world;
    OrbitCamera before_play_camera_;
};

}  // namespace spade::sandbox::keys
