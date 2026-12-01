#pragma once
// hover_trim_driver.hpp -- what the FPV and the X500 hover-trim drivers share (tests/test_gpu_fpv_trim.cpp, tests/test_gpu_x500_trim.cpp): the record the film's
// `--hover-trim` reads, and the case a driver runs in (the film's own: the same resolved case, model and lines the film builds).
//
// THE X500 CASE is the cloud film's (the website's S8, the open-source quadcopter): flow_movie's d1_web_live_case() on the X500's 2.5 mm box (kD1X500Grid, 270 x 237 x 270)
// with the film's hold, 50 us step, Cs 0.17 and still air, its rotors as actuator lines from ONE pinned prop file (tools/flow_movie/data/x500/parts/x500_10in_apc10x5.prop.yaml at
// master, blade.fit_kernel_cells 2.93), the CG floor the engine's own (8, the film sets none). The posted cloud film's exact --lines bytes are unproven; no remake depends on them.
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>

#include "analysis/case.hpp"
#include "analysis/live_run.hpp"
#include "core/error.hpp"
#include "d1_case.hpp"
#include "../tools/flow_movie/lines.hpp"
#include "vehicles/model_type.hpp"
#include "../tools/flow_movie/live_case.hpp"

namespace spade::testing::hover_trim {

// What a settled run records and what it ran with: the record flow_movie's --hover-trim reads (tools/flow_movie/data/<drone>/hover_trim.txt).
struct TrimRecord {
    std::string drone;  // the web drone entry's library name: "openframe5f", "open-source-quadcopter"
    double throttle = 0.0;
    double duty = 0.0;
    double omega_t = 0.0;
    double share = 0.0;
    uint32_t steps = 0;
    uint32_t windows = 0;
    uint32_t cg_floor = 0;
    bool hover_start = false;
    double cell_mm = 0.0;
    uint32_t step_us = 0;
    std::string lines_hash;
    std::string ticket;
    std::string sha;
    std::string date;
    std::string note;  // '#' comment lines written first: the drone's own words (the pinned prop file's path and sha256, what the record's run is)
};

[[nodiscard]] inline std::string trim_record_text(const TrimRecord& r) {
    char buf[2400];
    std::snprintf(buf, sizeof buf,
                  "%s"
                  "# `flow_movie --hover-trim <this file>` refuses a film whose solve differs, and starts only if the setup's rotor_omega_for_duty(duty) gives omega_t within 0.25%%.\n"
                  "drone: %s\n"
                  "throttle: %.5f\n"
                  "duty: %.5f\n"
                  "omega_t: %.3f\n"
                  "share: %.5f\n"
                  "verdict: settled\n"
                  "steps: %u\n"
                  "windows: %u\n"
                  "ticket: %s\n"
                  "sha: %s\n"
                  "date: %s\n"
                  "cg_floor: %u\n"
                  "cell_mm: %g\n"
                  "step_us: %u\n"
                  "start: %s\n"
                  "lines_hash: %s\n",
                  r.note.c_str(), r.drone.c_str(), r.throttle, r.duty, r.omega_t, r.share, r.steps, r.windows, r.ticket.c_str(), r.sha.c_str(), r.date.c_str(), r.cg_floor,
                  r.cell_mm, r.step_us, r.hover_start ? "hover_start" : "rest", r.lines_hash.c_str());
    return buf;
}

// The case a driver runs in: the film's, built by flow_movie's own functions.
struct TrimCase {
    flow_movie::LiveCase live;               // the film's case (its program, its model, its identity)
    analysis::ResolvedCase resolved;         // resolve_live(live)
    analysis::LiveLines lines;               // the rotors as actuator lines, from prop_file
    std::filesystem::path prop_file;         // the pinned prop part file
    std::string prop_text;                   // its bytes (the record's lines_hash)
    std::string drone;                       // the record's drone id
    double cell_mm = 0.0;
    uint32_t step_us = 0;
};

// The pinned prop file of the X500 remake (the repo path under the assets directory's parent); the posted cloud film's exact --lines bytes are unproven.
inline constexpr const char* kX500PropFile = "../tools/flow_movie/data/x500/parts/x500_10in_apc10x5.prop.yaml";
inline constexpr const char* kX500Drone = "open-source-quadcopter";  // the drone table's library name for tools/flow_movie/data/x500

// The X500 cloud film's case (S8): flow_movie's d1_web_live_case() with exactly the arguments main.cpp's D1 path gives it for `--cell-mm 2.5 --step-us 50` in still air
// (0.45 s, the X500's box, heading 0, step 50 us, Cs 0.17, the X500's model file, the box's hold), resolved, with the lines from the pinned prop file at 8 sub-azimuths.
[[nodiscard]] inline Result<TrimCase> make_x500_trim_case() {
    const std::filesystem::path assets(SPADE_ASSETS_DIR);
    auto live = flow_movie::d1_web_live_case(0.45, kD1X500Grid, 0.0f, 50.0e-6f, 0.17f, "../tools/flow_movie/data/x500/x500.model.yaml",
                                             std::optional<glm::vec3>(d1_x500_hold()));
    if (!live) return std::unexpected(live.error());
    auto resolved = flow_movie::resolve_live(*live);
    if (!resolved) return std::unexpected(resolved.error());
    const std::filesystem::path prop = (assets / kX500PropFile).lexically_normal();
    auto lines = flow_movie::live_lines_from_prop_file(prop, 8u);
    if (!lines) return std::unexpected(lines.error());
    std::ifstream in(prop, std::ios::binary);
    if (!in.good()) return std::unexpected(Error{Code::io_error, "make_x500_trim_case: cannot read " + prop.string()});
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    TrimCase c{std::move(*live), std::move(*resolved), std::move(*lines), prop, std::move(text), kX500Drone, 2.5, 50u};
    return c;
}

}  // namespace spade::testing::hover_trim
