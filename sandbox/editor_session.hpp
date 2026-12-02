// The editor in a window (editor plan Task 10): the workspace
// (editor_workspace.hpp), which decides everything, drawn.
//
// Each frame: the camera moves; a click in the view picks or places; Delete
// and Ctrl+D act on the selection; what the panels queued last frame is
// applied; the run steps; and the scene is drawn between the panels, with a
// box around the selection. The render scene is rebuilt only when the
// composition changes, so an idle editor uploads nothing.

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "core/error.hpp"
#include "editor_airflow.hpp"
#include "editor_files.hpp"
#include "editor_input.hpp"
#include "editor_selection_box.hpp"
#include "editor_views.hpp"
#include "editor_workspace.hpp"
#include "orbit_camera.hpp"
#include "render/scene.hpp"
#include "render/view_mode.hpp"
#include "render_parts/render_parts.hpp"
#include "scene_sessions.hpp"
#include "vehicle_draw.hpp"

namespace spade::sandbox {

class GlTargetSink;

class EditorSession {
  public:
    // Opens the documents in a workspace and builds what draws them. Needs no
    // window, so a scene that will not compose refuses before one opens.
    [[nodiscard]] static Result<std::unique_ptr<EditorSession>> create(editor::OpenedScene opened);

    // Shows the panels in `sink` and starts the GPU renderer in its context,
    // or announces the CPU fallback. `sink` must outlive this. Call once.
    void attach(GlTargetSink& sink);

    ~EditorSession();
    EditorSession(const EditorSession&) = delete;
    EditorSession& operator=(const EditorSession&) = delete;

    // One frame, `dt` seconds after the last.
    [[nodiscard]] Result<void> frame(const FrameInput& in, float dt);

    // The keymap the editor's keys follow (editor_input.hpp). Without one (a test, the tour) the frame's fields are used as the caller
    // filled them. Its warnings (a user file not used, a pad input skipped) show on the status line.
    void set_keymap(keys::Loaded loaded);
    [[nodiscard]] const keys::EditorInput* input() const noexcept { return input_ ? &*input_ : nullptr; }

    [[nodiscard]] editor::EditorWorkspace& workspace() noexcept { return *workspace_; }
    [[nodiscard]] OrbitCamera& camera() noexcept { return camera_; }
    [[nodiscard]] bool gpu_active() const noexcept { return gpu_ != nullptr; }
    // How many times the scene was uploaded to the GPU (the start, each composition, and each frame a CSG subtree moved or was edited).
    [[nodiscard]] uint64_t scene_uploads() const noexcept { return scene_uploads_; }
    // The loop draws every frame while this is true (a run or Run air steps), else on events and a heartbeat.
    [[nodiscard]] bool animating() const noexcept { return workspace_->animating(); }

    // What the last frame did with the view's mode, for the tour's
    // editor.views (Test/Docs' modes_drawn()): applied through apply_view(),
    // drawn by the path that presents, and what that path left unhonoured.
    struct ViewDrawn {
        bool applied = false;
        render::ViewBase base = render::ViewBase::shaded;  // what the frame drew: the chosen base, or shaded in its stead
        bool drawn = false;
        std::string unhonoured;  // GpuRenderer::unhonoured()'s names, ", "-joined; empty when all is honoured
        // The selection's wire box this frame (editor_selection_box.hpp), in the view's pixels: what the tour's editor.move and
        // editor.scale steps read. Drawn on the OpenGL path only (the CPU path's own overlay box is the scene's bounds).
        std::vector<editor::GizmoLine> selection_box;
    };
    [[nodiscard]] const ViewDrawn& last_view() const noexcept { return last_view_; }
    // The last frame's render scene, its vehicles bound: what the tour's
    // editor.add_drone counts and poses for Test/Docs' drawn.
    [[nodiscard]] const render::RenderScene& render_scene() const noexcept { return scene_; }
    // The options the window draws with (the soft-shadow defaults among them): what the tour's batch chapter checks.
    [[nodiscard]] const render::RenderOptions& render_options() const noexcept { return options_; }
    // While on, each frame draws the view's background alone: its item lists
    // are emptied after binding (the meshes stay, so nothing re-uploads). The
    // tour's editor.views judges "not blank" against this frame.
    void set_background_only(bool on) noexcept { background_only_ = on; }

  private:
    EditorSession() = default;
    [[nodiscard]] Result<void> rebuild_scene();
    void draw_items();
    // The view's backend, and its inputs read from the scene as apply_view()
    // reads them (editor_views.hpp).
    [[nodiscard]] render::ViewBackend view_backend() const noexcept;
    [[nodiscard]] render::ViewInputs view_inputs();
    // The gizmo's object: the selected asset's pose, or the selected
    // vehicle's start when no run moves it; none for anything else.
    [[nodiscard]] std::optional<editor::GizmoPose> gizmo_target() const;
    // The edit that gives the selection `pose`, its scale and the rest kept.
    [[nodiscard]] std::optional<editor::SceneEdit> pose_edit(const editor::GizmoPose& pose) const;

    std::unique_ptr<editor::EditorWorkspace> workspace_;
    GlTargetSink* sink_ = nullptr;
    render::RenderScene scene_;
    render::RenderOptions options_;
    // N12: the composed world and the meshes and materials vehicles draw with,
    // built once per composition; scene_ is a copy of it each frame, with the
    // vehicles bound in (bind_parts() writes statics).
    render::RenderScene base_;
    std::vector<std::pair<std::string, render_parts::PreparedParts>> prepared_;  // by model name
    bool has_csg_ = false;       // a model has a CSG-root piece, which marches at the pose it was uploaded with
    CsgUploadGate csg_gate_;     // what the renderer holds of the CSG subtrees: a frame uploads only when one changed
    uint64_t scene_uploads_ = 0;  // upload_scene() calls since the GPU started (a still CSG scene adds none)
    editor::ViewState view_;        // what the view shows (N19): editor state, not scene data
    render::ViewCache view_cache_;  // one across views and frames (streamlines traced once per generation)
    VehicleLook look_;
    uint32_t selected_material_ = 0;
    uint64_t drawn_composition_ = 0;
    ViewDrawn last_view_;
    bool background_only_ = false;
    std::unique_ptr<GpuRenderer> gpu_;
    OrbitCamera camera_;
    std::optional<editor::GizmoDrag> drag_;  // the gizmo's drag, from press to release
    editor::GizmoHandle hot_;                // the handle under the cursor, or dragged
    std::optional<keys::EditorInput> input_;  // the keymap, the input mode and Play's rule (set_keymap)
    std::vector<uint8_t> pixels_;
    // Run air's last frame (INT-15, §9), taken once per displayed frame and
    // held until the next, so its volume outlives apply_to() and the draw
    // (R-1); none while the air is stopped. The band's speed, by the
    // sandbox's clock.
    std::shared_ptr<const editor::AirFrame> air_frame_;
    editor::AirSpeed air_speed_;
};

}  // namespace spade::sandbox
