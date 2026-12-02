// What the editor's panels read and write. Display-free (SL15b).
//
// The window's ImGui code reads the top half, which the workspace fills each
// frame, and writes the bottom half: a selection, an edit, a toolbar command.
// Nothing here decides anything (INT-2): the workspace applies what the
// panels queue (editor_workspace.hpp), and a refusal comes back verbatim in
// `status`.
//
// docs/design/interface/plans/2026-10-05-editor-plan.md Task 10.

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "analysis/case.hpp"  // Controls
#include "builtin_records.hpp"
#include "editor_flight_readout.hpp"
#include "editor_gizmo.hpp"
#include "editor_library.hpp"
#include "editor_scene_edits.hpp"
#include "editor_views.hpp"
#include "editor_world_edits.hpp"
#include "viewport_rect.hpp"
#include "scene/scene_file.hpp"
#include "world/builder.hpp"

namespace spade::sandbox::editor {

// What the inspector shows: an asset or a vehicle by name, the scene's own
// settings, or its world's (editor spec §13: no panels of their own).
struct Selection {
    enum class Kind { none, scene, world, object };
    Kind kind = Kind::none;
    std::string name;  // the asset's or vehicle's, for Kind::object

    friend bool operator==(const Selection&, const Selection&) = default;
};

// The toolbar and the menus. Open and Save As use EditorPanels::path.
// Save to library saves the selection (EDT-020).
// arm and level act on the pilot (N17): arm toggles arming, level levels the
// tilt setpoint. run_air runs the selected drone's airflow region (INT-15);
// stop ends either run.
enum class Command { run, stop, pause, resume, step, undo, redo, save, save_as, open, load_item, save_to_library,
                     arm, level, import_parts, run_air };

struct HierarchyRow {
    Selection target;
    std::string label;
    bool vehicle = false;
};

// N17: who Run flies and what the pilot holds. The workspace picks the
// vehicle when Run starts (the selection if it is a drone with a chain, else
// the first such drone) and clears it all when Run stops; the pilot's keys and
// the Pilot section write `controls`.
struct PilotPanel {
    analysis::Controls controls{};  // armed, throttle, pitch/roll/yaw setpoints (degrees)
    std::string vehicle;            // the piloted vehicle's name; empty: none
    std::string why_not;            // why nothing is piloted, when nothing is
};

// Run air's physics level (D10, Cameron's direction via the lead,
// 2026-11-03), the session's choice in the inspector's Airflow section:
// what the air resolves. detailed: the drone's body as a solid at Run air's
// cell (analysis::live_grid()), on the device; not real time, so the band
// says how far from it. real_time: actuator discs alone over the same box,
// 48^3 on the device and 16^3 on the CPU (L17). editor_airflow.hpp's
// air_cases() says what each flies, so a
// level can be redefined there without touching the panels.
enum class AirLevel : uint8_t { detailed, real_time };
inline constexpr AirLevel kAirLevels[] = {AirLevel::detailed, AirLevel::real_time};

[[nodiscard]] inline const char* air_level_name(AirLevel level) {
    return level == AirLevel::detailed ? "Detailed" : "Real time";
}

// What a level costs in accuracy, one sentence, under the inspector's Physics
// combo (L13 (4); the lead, 2026-11-04, from Physics' wake-cost measurement,
// .agents/physics-wake-cost.md "For the labels"), each against the same run
// at CFL 0.5 so a reader can check it. No numbers beyond Physics'. Real time
// says "loose", the run line's word for a pressure past kLiveLooseResidual
// ("unconverged" is for past 7.1e-2; L32).
[[nodiscard]] inline const char* air_level_cost(AirLevel level) {
    return level == AirLevel::detailed
               ? "The body in the air: the wake is within 4% of the same run at CFL 0.5, and the load on the body "
                 "within about 40%."
               : "Discs only: the wake is within a few percent of the same run at CFL 0.5, and the pressure is loose "
                 "on nearly every step, moving neither the thrust nor the wake past noise.";
}

// The inspector's airflow-region line (INT-15) as last resolved, and the
// scene state and level it was resolved for (editor_airflow.hpp's
// air_line()).
struct AirLineCache {
    uint64_t opened = ~uint64_t{0};
    uint64_t serial = 0;
    AirLevel level = AirLevel::detailed;
    std::string region;
    std::string text;
    bool refused = false;
    uint64_t resolves = 0;  // how many times it has resolved
};

// The answer to "Save changes to <scene>?" (L73a item 11).
enum class CloseChoice { save, discard, cancel };

struct EditorPanels {
    // ---- Read by the panels; the workspace fills these every frame.
    const scene::SceneDesc* scene = nullptr;
    // The scene document's state, a cache key: which document (counted up
    // each time one is opened, since serials start over) and its serial
    // (moved by every edit, undo and redo).
    uint64_t scene_opened = 0;
    uint64_t scene_serial = 0;
    // While Run air runs (INT-15): its speed, then its run label, which the
    // command bar shows in place of the tick, elided at the label's end
    // before Save and File would leave the bar; the session fills it.
    std::string air_band;
    // While Run air runs: the Flight section's rows (flight_rows()), filled from the run's latest frame; empty
    // otherwise.
    std::vector<FlightRow> flight;
    // While Run air runs with the turbulence row on: the line the row shows (turbulence_line()); empty otherwise.
    std::string turbulence_line;
    AirLineCache air_line;  // kept by the panels between frames
    // ---- Written by the panels, read by the workspace at Run air.
    AirLevel air_level = AirLevel::detailed;
    // The Run-mode wind row (the lead's (c), 2026-11-11): the running world's wind, filled every frame (the document's
    // outside Run); and the panels' request to set it, taken by the workspace (EditorRun::set_wind()).
    glm::vec3 live_wind{0.0f};
    std::optional<glm::vec3> wind_request;
    bool air_turbulence = false;  // the Advanced "Subgrid turbulence" row: Run air at kAirSgsCs (GPU only)
    const WorldDesc* world = nullptr;
    const BuiltinRecords* records = nullptr;  // not saved with the world yet (EDT-018)
    std::string grid_cell;                    // its Grid cell row (grid_cell_line()): a Run's sized cell, and why
    std::string title;                        // the scene file's name, " *" when anything is unsaved
    bool running = false;
    bool air = false;  // Run air runs: Pause and Step are a Run's, off
    bool paused = false;
    uint64_t tick = 0;
    bool can_undo = false;
    bool can_redo = false;
    std::vector<HierarchyRow> hierarchy;      // the scene, the world, then its assets and vehicles in order
    std::vector<LibraryItem> library;         // the default (INT-14), the project's, then Load from file's
    std::vector<std::string> library_problems;  // what of the library would not load, verbatim
    uint64_t library_generation = 0;          // bumped whenever `library` changes
    // The window's: each library item's thumbnail as a texture (0: none),
    // parallel to `library`, uploaded again when the generation moves.
    std::vector<std::uintptr_t> library_textures;
    std::vector<SceneSource> sources;         // the File menu's scene picker (SL13)
    // The view (N19), filled by the session, which knows the backend.
    std::vector<ModeEntry> modes;             // the View menu: every base, supports()' answer for each
    std::vector<render::ViewLegend> legends;  // the view's last draw, one per layer
    std::string view_note;                    // why the view isn't drawing its chosen mode; empty when it is
    render::BaseLegend base_legend;           // the base's legend: depth's range, the normals key

    // Closing with unsaved changes (L73a item 11): the scene's name while the "Save changes to <scene>?" prompt shows,
    // empty otherwise (EditorWorkspace::request_close()); and the prompt's answer, taken by apply_panels().
    std::string close_prompt;
    std::optional<CloseChoice> close_choice;
    // Help > About Spade Editor's text (app_about.hpp), set by the host; Help > User Guide's request, taken by
    // apply_panels() (set_user_guide()).
    std::string about;
    bool user_guide_request = false;
    // The tour's hands on the About dialog (Help > About, and its Close button): the UI takes both each frame.
    bool about_request = false;
    bool about_dismiss = false;

    // ---- Written by the panels; the workspace applies and clears them.
    Selection selection;
    PilotPanel pilot;  // N17: written by the pilot's keys and the Pilot section
    std::string selected_source;  // N15: the path the selected asset's mesh was imported from; empty: none
    std::optional<std::size_t> armed;         // a library item the next click in the view places
    std::optional<std::size_t> inspected;     // a library part the inspector shows (INT-14); a selection ends it
    std::vector<SceneEdit> pending;
    std::vector<WorldEdit> pending_world;
    std::vector<Command> commands;
    std::string path;                         // what Open and Save As use
    std::string item_path;                    // what Load from file (Command::load_item) reads
    std::optional<bool> file_menu;            // a script's request: open (true) or close (false) the File menu
    std::optional<bool> advanced_open;        // a script's request: the airflow region's Advanced section open/folded
    bool turbulence_row_visible = false;      // the last frame drew the Subgrid turbulence row inside the inspector's view
    std::optional<std::size_t> library_scroll_to;  // a script's request: bring this item's tile into view
    // Where each library item's thumbnail was drawn this frame, in framebuffer
    // pixels from the top-left; none when it was not wholly in view. The
    // tour's editor.library reads the frame there (Test/Docs' thumbnails).
    std::vector<std::optional<ViewportRect>> library_tiles;
    // Which tiles drew the "assumed" mark this frame (INT-14), parallel to
    // `library`, for the tour's assumed-marked.
    std::vector<bool> library_badges;
    GizmoTool tool = GizmoTool::move;         // the gizmo's (W, E, R)
    std::optional<render::ViewBase> mode_request;  // chosen from the View menu; the session applies it
    bool snap = false;                        // the gizmo snaps; Ctrl held flips it for a drag
    // The editor's input mode (World or Scene; editor_input.hpp), named on the toolbar's button, whose click sets `mode_toggle` for the
    // session to take; `mode_key` is the key the keymap gives it, and `pilot_help` the Pilot section's line of keys (the keymap's).
    std::string input_mode = "World";
    std::string mode_key;
    bool mode_toggle = false;
    std::string pilot_help;

    // ---- Both: the last refusal, verbatim (INT-2); empty when none.
    std::string status;

    // ---- Written by the panels as they draw, for the live smoke's on-screen path watch: which of the strings above reach the screen. Reset at
    // the start of every draw; a string the panels do not draw is not on screen, whatever it holds.
    struct Drawn {
        bool scene_file_field = false;  // the File menu is open and its "Scene file" field shows `path`
        bool imported_from = false;     // the inspector shows "imported from <selected_source>"
        std::string mode_button;        // the toolbar's mode button as drawn ("Mode: Scene"); empty when the toolbar did not draw it
    };
    Drawn drawn;
};

// Inspects library item `i` when it has grades (has_grades(): a part, or a
// library drone with its L5 sidecar; INT-14, the lead's Q1, 2026-10-22,
// Unity's project panel): the inspector shows it in place of the scene's
// selection, which clears. Arming is left as it is: a part arms nothing, a
// drone's tile arms it as well. An object, a drone without a sidecar or an
// index past the library is refused, and nothing changes.
inline bool inspect_item(EditorPanels& p, std::size_t i) {
    if (i >= p.library.size() || !has_grades(p.library[i])) return false;
    p.inspected = i;
    p.selection = Selection{};
    return true;
}

}  // namespace spade::sandbox::editor
