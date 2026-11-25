// A film flown through Interface's LiveRun (D1; flow_movie --case): the
// case, the model LiveRun steps, the model whose parts each frame draws, and
// the control program it flies.
#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include <glm/glm.hpp>

#include "analysis/case.hpp"
#include "analysis/controls.hpp"
#include "analysis/live_run.hpp"
#include "core/error.hpp"
#include "../../tests/d1_case.hpp"  // D1's one builder, shared with the tests
#include "physics/airflow/mac_grid.hpp"
#include "vehicles/model_type.hpp"

namespace flow_movie {

struct LiveCase {
    spade::analysis::AnalysisCase c;
    spade::vehicles::ModelType run_model;   // what LiveRun steps
    spade::vehicles::ModelType draw_model;  // whose parts each frame draws
    spade::analysis::ControlProgram program;
    std::string program_name;  // "the showcase program", or the controls file's name
    double seconds = 0.0;      // how long to fly, simulated
    std::string name;          // the film's title
    std::string notes;         // what the film can't show yet, for its card
    std::string identity;      // the case, the program and both models, for the cache's mark
    float speed_max = 0.0f;    // the speed colours' top, m/s; 0: twice the wind (drawing only)
    // The vortex view's lambda2 iso, as a fraction of the frame's deepest
    // core (drawing only): a third shows a held body's wake; a powered
    // rotor's deepest core is a grid-scale spike, so its tip vortices need a
    // sixth.
    float vortex_fraction = 1.0f / 3.0f;
    // The grid, when it is not the case's cube: LiveRun holds the drone at
    // its centre either way. The case's box then names its longest side, and
    // identity names the grid.
    std::optional<spade::physics::airflow::GridShape> grid;
    // L63: where LiveRun holds the drone in that grid, from the box's centre (ResolvedCase::hold_from_centre; the drone
    // stays at the world origin and the box's centre sits at -hold). tests/d1_case.hpp's d1_hold(): zero in kD1Grid, so
    // a centred film is the centred run to the bit; 0.43 m up in kD1DeepGrid; a box shorter than kD1Grid stays centred
    // (zero). identity names it when it is not zero.
    glm::vec3 hold{0.0f};
    // O158: the solids pressure solve's CG iteration floor, passed to the run (ResolvedCase::solids_cg_floor, Physics' option): 0 is the engine's 8 bit for bit, 1 to 32 are allowed.
    uint32_t solids_cg_floor = 0;
    // L52: the Smagorinsky subgrid viscosity the film's DEVICE fluid is made with (0: off). LiveRun's own CPU fluid
    // has no such setting, so only a device film (main.cpp's maker) applies it; identity names it.
    float sgs_cs = 0.0f;
    // L86c: the resolved domain named in words (domain_line()), for a still-air clip's log, run header and caption:
    // the ambient wind, each face, the grid, h and Cs. Empty for a film that does not name it. Not in identity.
    std::string domain;
};

// The resolved case's domain in one line: "domain: ambient (0, 0, 0) m/s; faces x- open, ...; 240 x 392 x 168 cells at
// 4 mm; step 0.2 ms; Cs 0.17", so a stray wind cannot slip into a clip unseen (Physics' harness box once carried D1's own
// 3 m/s ambient without saying so).
[[nodiscard]] std::string domain_line(const spade::analysis::ResolvedCase& r, float step_s, float sgs_cs);

// "" when the resolved case's ambient is zero (still air); else a sentence naming the wind it found, for a clip that
// is meant to be in still air.
[[nodiscard]] std::string still_air_refusal(const spade::analysis::ResolvedCase& r);

// The fastest the case's air is expected to move, m/s, at least 1: the
// speed colours' top when the film sets one; else momentum theory's 2 v_h at
// the rotors' full throttle, through the model's chain, plus the wind; else
// twice the wind. A film's frames are held to ten times it (frame_check.hpp).
[[nodiscard]] float expected_speed(const LiveCase& lc);

// The case resolved against its run model, with LiveCase::grid in place of
// the cube's when set and the drone held LiveCase::hold from its centre. Refused
// as resolve() refuses, with every issue, and a grid past kGridByteCap.
[[nodiscard]] spade::Result<spade::analysis::ResolvedCase> resolve_live(const LiveCase& lc);

// The case's model, through the one path a case has to its model today:
// Core's scene reader on the scene file the case names, picking the model
// with the case's pinned identities. Swapped for Interface's
// load_case_model() when Core's model file lands; resolve() refuses a model
// the case doesn't pin either way.
[[nodiscard]] spade::Result<spade::vehicles::ModelType> case_model(const spade::analysis::AnalysisCase& c,
                                                                   const std::filesystem::path& case_file);

// A case file and its controls: the file's program, or the showcase program
// when `controls_file` is empty. `seconds` > 0 overrides how long to fly: by
// default the case's time.duration, or showcase_seconds() for the showcase.
[[nodiscard]] spade::Result<LiveCase> live_case_from_files(const std::filesystem::path& case_file,
                                                           const std::filesystem::path& controls_file,
                                                           double seconds);

// The reference quad (tests/reference_airframe.hpp, the airframe compile's
// one fixture, until Core's model file), compiled from its airframe and flown
// POWERED by its own propulsion chain: idle 5 % and the airframe's state of
// charge, LiveRun's tests' choice until the chain pin. It runs without its
// parts (the fluid meets the solid drone with P2) and is drawn with them,
// held at the box's centre in a 3 m/s wind, flying the showcase's moves
// around its HOVER: the throttle that holds m g = n k_T w^2, found by
// bisection on the throttle map, stands in for the showcase's 0.5.
//   quad_live_case(): the film's grid, a 0.8 m box at 12.5 mm (64^3, R/dx 6),
//     stepped every 0.5 ms;
//   smoke_live_case(): the smoke's, an 8^3 box of 0.8 m stepped every 4 ms.
[[nodiscard]] spade::Result<LiveCase> quad_live_case(double seconds);
[[nodiscard]] spade::Result<LiveCase> smoke_live_case(double seconds);

// D1's hover preview: tests/d1_case.hpp's d1_case() (the one builder flow_movie,
// Physics' B7 and Test/Docs' harness share), as a film. `grid` replaces
// kD1Grid, for a measurement. Without `parts_in_flow`, the parts are drawn
// only, and the film's title and card say "no parts" (--gpu, B7's G2).
// `heading_deg` is where the wind comes from, about +Y from the nose (Flight::heading_deg; Physics' d1_case():
// 0 the headwind, +90 air moving +z, a crosswind). The air only: the discs ignore an in-plane inflow and
// LiveRun holds the drone, so the hover throttle is the still-air one (Physics, 2026-11-08).
using spade::testing::kD1Grid;
[[nodiscard]] spade::Result<LiveCase> d1_live_case(double seconds,
                                                   const spade::physics::airflow::GridShape& grid = kD1Grid,
                                                   bool parts_in_flow = true, float heading_deg = 0.0f,
                                                   const char* model_file = spade::testing::kLibraryQuad);

// D1 in STILL AIR (the lead, 2026-11-10: "a hovering-quadrotor run"): the same case with the wind taken off, as
// Physics' hover-download row sets it (flight kind hover, speed 0), the parts as solids and the throttle the
// still-air hover. `grid` as d1_live_case().
// The box a website D1 clip runs in: `requested` (--grid) when given; else the deeper box for the still-air clips (S1, S2,
// S8: L63, the cameras' floor is 1.214 m under the drone), the shallow one for the side-wind clips (S3, S4).
//
// L106c: `cell_mm` (--cell-mm 2.5) is the X500's 2.5 mm box, tests/d1_case.hpp's kD1X500Grid (270 x 237 x 270), and d1_web_hold() the hold that goes with it
// (d1_x500_hold(), 13 rows lower than the deep box's), the harness's config. An explicit --grid still wins; with neither the box is as it was.
//
// The fine boxes are the harness's own, one per cell a drone entry can declare (web_masters.hpp's Drone::fine_cell_mm): 2.5 mm is the X500's (kD1X500Grid, d1_x500_hold(), no hub
// height), 1.25 mm the 5 inch FPV's (kD1FpvGrid, x along the kit's forward, and d1_fpv_hold(the entry's hub height above its design origin)). The CLI refuses a cell no entry declares
// before it gets here.
[[nodiscard]] inline spade::physics::airflow::GridShape d1_web_grid(
    bool still_air, const std::optional<spade::physics::airflow::GridShape>& requested, std::optional<float> cell_mm = std::nullopt) {
    if (requested) return *requested;
    if (cell_mm && *cell_mm == 1.25f) return spade::testing::kD1FpvGrid;
    if (cell_mm) return spade::testing::kD1X500Grid;
    return still_air ? spade::testing::kD1DeepGrid : spade::testing::kD1Grid;
}

[[nodiscard]] inline std::optional<glm::vec3> d1_web_hold(std::optional<float> cell_mm, float hub_above_origin_m = 0.0f) {
    if (cell_mm && *cell_mm == 1.25f) return spade::testing::d1_fpv_hold(hub_above_origin_m);
    if (cell_mm) return spade::testing::d1_x500_hold();
    return std::nullopt;
}

[[nodiscard]] spade::Result<LiveCase> d1_web_live_case(double seconds, const spade::physics::airflow::GridShape& grid,
                                                       float heading_deg, float step_s, float sgs_cs,
                                                       const char* model_file = spade::testing::kLibraryQuad,
                                                       std::optional<glm::vec3> hold = std::nullopt);

[[nodiscard]] spade::Result<LiveCase> d1_still_air_live_case(double seconds,
                                                             const spade::physics::airflow::GridShape& grid = kD1Grid,
                                                             const char* model_file = spade::testing::kLibraryQuad);

// O158: the measured hover trim of a drone in its own box (the frame's air force in the loop), as a small record the film reads
// (tools/flow_movie/data/<drone>/hover_trim.txt). `key: value` lines, '#' comments; every key is required.
struct HoverTrim {
    std::string drone;     // the web drone entry's id ("openframe5f"): the file is for that drone only
    double throttle = 0.0;  // the settled throttle
    double duty = 0.0;      // armed_duty(throttle) at the run's idle
    double omega_t = 0.0;   // rad/s, rotor_omega_for_duty(duty): the speed the trim settled at
    double share = 0.0;     // (lines' thrust + the frame's air force) / weight at the last window
    std::string verdict;    // "settled" (the settling rule's own word); any other is refused
    uint32_t steps = 0;
    uint32_t windows = 0;
    std::string ticket;
    std::string sha;
    std::string date;
    // The solve the trim ran at: the film must run the same one, or the trim is not its equilibrium (O158).
    uint32_t cg_floor = 0;     // the CG's floor in the pressure solve (8 is the engine's own)
    double cell_mm = 0.0;      // the box's cell
    uint32_t step_us = 0;      // the solver step, microseconds
    std::string start;         // "rest" (the rotors spin up from rest) or "hover_start" (they start at the commanded speed)
    std::string lines_hash;    // lines_hash() of the prop part file the rotors' lines were made from
};

// The solve a film is about to run, in the record's terms.
struct FilmSolve {
    uint32_t cg_floor = 8;  // the effective floor (0 given on the command line is the engine's 8)
    double cell_mm = 0.0;
    uint32_t step_us = 0;
    bool hover_start = false;
    std::string lines_hash;
};

// A short stable name for a prop part file's text (FNV-1a 64 over the text with carriage returns removed, 16 hex digits).
[[nodiscard]] std::string lines_hash(const std::string& prop_file_text);

// The file's text as a HoverTrim. Refused by name: a missing key, a key twice, an unknown key, a value that is not a number or a
// whole number, a non-finite or out-of-range number (throttle and duty in [0, 1], omega_t and share above 0), a verdict that is
// not "settled".
[[nodiscard]] spade::Result<HoverTrim> parse_hover_trim(const std::string& text);

// Puts the trim into the film: every control point's throttle becomes the file's. Refused by name: another drone than the file's,
// a film whose solve differs from the record's (named: cg_floor, cell_mm, step_us, start, lines_hash), a program whose points do not all hold one throttle (not a hover), a duty that is not armed_duty(throttle) at the case's idle
// (within 1e-4), and a setup whose rotor_omega_for_duty(duty) is not the file's omega_t within 0.25%. On success the cache's mark
// names the file (a hash of `file_text`) and the card's notes carry the trim's line (throttle, duty, omega_t, share, steps, windows,
// ticket, sha, date).
[[nodiscard]] spade::Result<void> apply_hover_trim(LiveCase& lc, const HoverTrim& trim, const std::string& file_text,
                                                   const std::string& drone_id, const FilmSolve& film);

}  // namespace flow_movie
