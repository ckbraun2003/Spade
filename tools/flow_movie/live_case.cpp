#include "live_case.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <map>
#include <numbers>
#include <string>
#include <utility>

#include <glm/glm.hpp>

#include "analysis/live_run.hpp"  // showcase_trim()
#include "physics/airflow/fluid_step.hpp"  // fluid_bytes()
#include "core/path_text.hpp"
#include "scene/model_file.hpp"
#include "scene/scene_file.hpp"
#include "vehicles/model_part.hpp"
#include "vehicles/propulsion_steady.hpp"
#include "vehicles/model_identity.hpp"

namespace flow_movie {
namespace an = spade::analysis;
namespace fs = std::filesystem;
using spade::vehicles::ModelType;

namespace {

[[nodiscard]] spade::Error invalid(std::string what) { return spade::Error{spade::Code::invalid_argument, std::move(what)}; }

[[nodiscard]] std::string hex(uint64_t v) {
    char buffer[24];
    std::snprintf(buffer, sizeof buffer, "%016llx", static_cast<unsigned long long>(v));
    return buffer;
}

// FNV-1a 64: a mark that reads the same in every build.
[[nodiscard]] uint64_t fnv(const std::string& text) {
    uint64_t h = 1469598103934665603ull;
    for (const char ch : text) {
        h ^= static_cast<unsigned char>(ch);
        h *= 1099511628211ull;
    }
    return h;
}

// The case, the program and both models, as one line the cache's mark holds.
[[nodiscard]] spade::Result<std::string> identity_of(const LiveCase& lc) {
    const auto case_text = an::case_to_yaml(lc.c);
    if (!case_text) return std::unexpected(case_text.error());
    const auto program_text = an::program_to_yaml(lc.program);
    if (!program_text) return std::unexpected(program_text.error());
    // The chain is the model's, the idle and charge the case's (INT-11).
    const std::string propulsion =
        lc.run_model.propulsion
            ? "propulsion " + hex(spade::vehicles::propulsion_identity(*lc.run_model.propulsion)) + " idle " +
                  std::to_string(lc.c.power.idle.value_or(an::kDefaultIdleDuty)) + " soc " +
                  std::to_string(lc.c.power.state_of_charge.value_or(an::kDefaultStateOfCharge))
            : std::string("unpowered");
    return "case " + hex(fnv(*case_text)) + ", controls " + hex(fnv(*program_text)) + ", model " +
           hex(spade::vehicles::model_identity(lc.run_model)) + ", parts " +
           hex(spade::vehicles::parts_identity(lc.draw_model)) + ", " + propulsion + ", " +
           std::to_string(lc.seconds) + " s" +
           (lc.grid ? ", grid " + std::to_string(lc.grid->nx) + " x " + std::to_string(lc.grid->ny) + " x " +
                          std::to_string(lc.grid->nz) + " at " + std::to_string(lc.grid->dx) + " m"
                    : std::string()) +
           (lc.hold != glm::vec3(0.0f)
                ? ", hold " + std::to_string(lc.hold.x) + " " + std::to_string(lc.hold.y) + " " + std::to_string(lc.hold.z) +
                      " m"
                : std::string()) +
           (lc.sgs_cs > 0.0f ? ", Smagorinsky Cs " + std::to_string(lc.sgs_cs) : std::string());
}

}  // namespace

spade::Result<ModelType> case_model(const an::AnalysisCase& c, const fs::path& case_file) {
    const fs::path scene = case_file.parent_path() / c.model.file;
    auto loaded = spade::scene::load_scene_file(scene);
    if (!loaded) {
        return std::unexpected(spade::Error{loaded.error().code, "case_model: the case's model file " + scene.string() +
                                                                     ": " + loaded.error().context});
    }
    for (const ModelType& m : loaded->models) {
        const an::ModelRef pins = an::pin_model(c.model.file, m);
        if (pins.identity == c.model.identity && pins.parts == c.model.parts && pins.propulsion == c.model.propulsion) {
            return m;
        }
    }
    return std::unexpected(invalid("case_model: no model in " + scene.string() + " has the case's pinned identity " +
                                   hex(c.model.identity) + ", parts " + hex(c.model.parts) + " and propulsion " +
                                   hex(c.model.propulsion) +
                                   "; re-pin the case to the model it is for"));
}

float expected_speed(const LiveCase& lc) {
    if (lc.speed_max > 0.0f) return std::max(lc.speed_max, 1.0f);
    const float wind = lc.c.flight.speed;
    const ModelType& m = lc.run_model;
    if (m.rotors.empty() || !m.propulsion) return std::max(2.0f * wind, 1.0f);
    // At full throttle the duty is 1 whatever the idle (armed_duty()).
    const auto full = spade::vehicles::rotor_omega_for_duty(
        *m.propulsion, 1.0, lc.c.fluid.density,
        static_cast<double>(lc.c.power.state_of_charge.value_or(an::kDefaultStateOfCharge)));
    if (!full) return std::max(2.0f * wind, 1.0f);
    const spade::vehicles::RotorDesc& rotor = m.rotors.front();
    const float thrust = rotor.thrust_coeff * full->omega_cmd * full->omega_cmd;
    const float v_h =
        std::sqrt(thrust / (2.0f * lc.c.fluid.density * std::numbers::pi_v<float> * rotor.radius * rotor.radius));
    return std::max(2.0f * v_h + wind, 1.0f);
}

spade::Result<an::ResolvedCase> resolve_live(const LiveCase& lc) {
    // The live run answers for a part the finest cell cannot hold (a prop blade, a sheet): drawn only, named (P-1). The
    // reference quad has none, so its resolve is what it was.
    auto resolved = spade::testing::resolve_with_grid(lc.c, lc.run_model, lc.grid, lc.hold,
                                                      spade::analysis::ThinWalls::drawn_by_the_live_run);
    if (resolved) resolved->solids_cg_floor = lc.solids_cg_floor;  // O158: host-set, like hold_from_centre; 0 is the engine's 8
    return resolved;
}

namespace {
// A component under a ten-thousandth of a metre a second prints as 0: heading 90's cos32 leaves 3e-7 m/s on an axis that is
// not in the wind, and "-0" or "3.4e-07" in a caption would read as a wind that is not there. A real wind prints as it is.
[[nodiscard]] float shown(float x) { return std::abs(x) < 1e-4f ? 0.0f : x; }

[[nodiscard]] std::string vec_text(const glm::vec3& v) {
    return std::format("({:g}, {:g}, {:g})", shown(v.x), shown(v.y), shown(v.z));
}
}  // namespace

std::string domain_line(const an::ResolvedCase& r, float step_s, float sgs_cs) {
    namespace af = spade::physics::airflow;
    static constexpr const char* kSide[6] = {"x-", "x+", "y-", "y+", "z-", "z+"};
    std::string faces;
    for (std::size_t s = 0; s < 6; ++s) {
        const af::FaceBc bc = r.domain.face[s];
        const char* name = bc == af::FaceBc::open ? "open" : bc == af::FaceBc::wall ? "wall" : "periodic";
        faces += std::format("{}{} {}", s == 0 ? "" : ", ", kSide[s], name);
    }
    return std::format("domain: ambient {} m/s; faces {}; {} x {} x {} cells at {:.3g} mm; step {:.3g} ms; Cs {:g}",
                       vec_text(r.domain.ambient), faces, r.base.nx, r.base.ny, r.base.nz,
                       static_cast<double>(r.base.dx) * 1000.0, static_cast<double>(step_s) * 1000.0, sgs_cs);
}

std::string still_air_refusal(const an::ResolvedCase& r) {
    if (r.domain.ambient == glm::vec3(0.0f)) return {};
    return "a still-air clip resolved with an ambient wind of " + vec_text(r.domain.ambient) +
           " m/s: still air is (0, 0, 0), and a side-wind clip has its own name";
}

spade::Result<LiveCase> live_case_from_files(const fs::path& case_file, const fs::path& controls_file, double seconds) {
    LiveCase lc;
    auto loaded = an::load_case(case_file);
    if (!loaded) return std::unexpected(loaded.error());
    lc.c = std::move(*loaded);
    auto model = case_model(lc.c, case_file);
    if (!model) return std::unexpected(model.error());
    lc.run_model = *model;
    lc.draw_model = std::move(*model);
    if (controls_file.empty()) {
        // Flown around the drone's own hover: its chain and the case's power
        // (INT-11).
        auto trim = an::showcase_trim(lc.c, lc.run_model);
        if (!trim) return std::unexpected(trim.error());
        lc.program = an::showcase_program(*trim);
        lc.program_name = "the showcase program";
        lc.seconds = seconds > 0.0 ? seconds : an::showcase_seconds();
    } else {
        auto program = an::load_program(controls_file);
        if (!program) return std::unexpected(program.error());
        lc.program = std::move(*program);
        lc.program_name = controls_file.filename().string();
        lc.seconds = seconds > 0.0 ? seconds : lc.c.time.duration;
    }
    lc.name = case_file.stem().string();
    auto id = identity_of(lc);
    if (!id) return std::unexpected(id.error());
    lc.identity = std::move(*id);
    return lc;
}

namespace {

// The powered library quad (tests/d1_case.hpp's builder) as a film: its
// title, its card's notes and the speed colours' top here (from the hover's
// thrust when `hover_only`, else the climb's).
[[nodiscard]] spade::Result<LiveCase> film_of(spade::Result<spade::testing::PoweredQuad> built, double seconds,
                                              bool hover_only, std::string name, std::string notes) {
    if (!built) return std::unexpected(built.error());
    LiveCase lc;
    lc.c = std::move(built->c);
    lc.run_model = std::move(built->run_model);
    lc.draw_model = std::move(built->draw_model);
    lc.program = std::move(built->program);
    lc.program_name = std::move(built->program_name);
    lc.grid = built->grid;
    // d1_hold() counts from kD1Grid's 177 rows, so a SHORTER box than that gets a negative hold, which puts the drone
    // outside a box like the gate's 112 x 80 x 112 (the rotors' discs leave the grid). A --grid shorter than D1's was always
    // centred on the drone and stays so; only a deeper box moves it.
    lc.hold = glm::max(built->hold, glm::vec3(0.0f));
    const spade::analysis::ShowcaseTrim trim = built->trim;
    lc.seconds = seconds;
    lc.name = std::move(name);
    lc.notes = std::move(notes);

    // The rotors' speed at an armed throttle, as LiveRun commands it.
    const spade::vehicles::RotorDesc& rotor = lc.run_model.rotors.front();
    const auto omega_at = [&lc](double throttle) -> spade::Result<float> {
        auto duty = spade::vehicles::armed_duty(true, throttle, static_cast<double>(*lc.c.power.idle));
        if (!duty) return std::unexpected(duty.error());
        auto cmd = spade::vehicles::rotor_omega_for_duty(*lc.run_model.propulsion, *duty, lc.c.fluid.density,
                                                         static_cast<double>(*lc.c.power.state_of_charge));
        if (!cmd) return std::unexpected(cmd.error());
        return cmd->omega_cmd;
    };
    auto at_hover = omega_at(trim.hover);
    if (!at_hover) return std::unexpected(at_hover.error());
    auto at_top = omega_at(trim.climb);
    if (!at_top) return std::unexpected(at_top.error());
    // The speed colours reach the far wake at the program's hardest thrust,
    // its climb (or the hover, held): momentum theory's 2 v_h,
    // v_h = sqrt(T / (2 rho pi R^2)), T = k_T w^2, plus the wind.
    const float hardest = hover_only ? *at_hover : *at_top;
    const float thrust = rotor.thrust_coeff * hardest * hardest;
    const float v_h = std::sqrt(thrust / (2.0f * lc.c.fluid.density * std::numbers::pi_v<float> * rotor.radius *
                                          rotor.radius));
    lc.speed_max = 2.0f * v_h + lc.c.flight.speed;
    lc.vortex_fraction = 1.0f / 6.0f;
    char line[220];
    std::snprintf(line, sizeof line,
                  "; hover: throttle %.3f, %.0f rad/s; thrust step: %.3f, %.0f rad/s",
                  static_cast<double>(trim.hover), *at_hover, static_cast<double>(trim.climb), *at_top);
    lc.notes += line;
    auto id = identity_of(lc);
    if (!id) return std::unexpected(id.error());
    lc.identity = std::move(*id);
    return lc;
}

}  // namespace

spade::Result<LiveCase> quad_live_case(double seconds) {
    const spade::testing::PoweredQuadSetup s{.seconds = seconds, .box = 0.8f, .spacing = 0.0125f, .step = 0.0005f};
    return film_of(spade::testing::powered_library_quad(s), seconds, false, "the powered quad in a wind",
                   "actuator discs, not blades; the airframe is drawn but not in the flow (its parts need 4 mm); "
                   "idle 5 % and the charge are the film's own (chain pin)");
}

spade::Result<LiveCase> smoke_live_case(double seconds) {
    const spade::testing::PoweredQuadSetup s{.seconds = seconds, .box = 0.8f, .spacing = 0.1f, .step = 0.004f};
    return film_of(spade::testing::powered_library_quad(s), seconds, false, "case smoke",
                   "the powered reference quad on an 8^3 grid: the --case path end to end, not a flow to read");
}

spade::Result<LiveCase> d1_live_case(double seconds, const spade::physics::airflow::GridShape& grid,
                                     bool parts_in_flow, float heading_deg, const char* model_file) {
    if (!parts_in_flow) {
        return film_of(spade::testing::d1_case(seconds, grid, false, 0.0f, model_file), seconds, true, "D1 hover preview, no parts",
                       "NO PARTS: the airframe is drawn but not in the flow, which meets only the rotors' discs; held "
                       "at hover, not flying; the rotors are actuator discs, not blades; idle 5 % and the charge are "
                       "the film's own (chain pin)");
    }
    if (heading_deg != 0.0f) {
        return film_of(spade::testing::d1_case(seconds, grid, true, heading_deg, model_file), seconds, true,
                       "D1 hover preview, crosswind",
                       "a crosswind setting supported but not validated; held at hover, not flying, at the still-air "
                       "throttle (the rotors ignore the wind); the rotors are actuator discs, not blades; the "
                       "airframe's parts are solids in the flow at 4 mm; idle 5 % and the charge are the film's own "
                       "(chain pin)");
    }
    return film_of(spade::testing::d1_case(seconds, grid, true, 0.0f, model_file), seconds, true, "D1 hover preview",
                   "held at hover, not flying; the rotors are actuator discs, not blades; the airframe's parts are "
                   "solids in the flow at 4 mm; idle 5 % and the charge are the film's own (chain pin)");
}

spade::Result<LiveCase> d1_still_air_live_case(double seconds, const spade::physics::airflow::GridShape& grid,
                                               const char* model_file) {
    auto q = spade::testing::d1_case(seconds, grid, true, 0.0f, model_file);
    if (q) {
        q->c.flight.kind = spade::analysis::FlightKind::hover;  // still air: no wind to carry or to bend the wake
        q->c.flight.speed = 0.0f;
    }
    return film_of(std::move(q), seconds, true, "D1 hover, still air",
                   "held at hover in still air, not flying; the rotors are actuator discs, not blades; the airframe's "
                   "parts are solids in the flow; idle 5 % and the charge are the film's own (chain pin)");
}

spade::Result<LiveCase> d1_web_live_case(double seconds, const spade::physics::airflow::GridShape& grid,
                                         float heading_deg, float step_s, float sgs_cs, const char* model_file,
                                         std::optional<glm::vec3> hold) {
    // The website masters' D1 (the lead, 2026-11-10, L54): the parts in the flow, held at hover, at the film's step
    // and with the L52 subgrid viscosity (0.2 ms and Cs 0.17 in web_masters.hpp). Heading 0: still air; else the side wind, as before.
    auto made = heading_deg == 0.0f ? d1_still_air_live_case(seconds, grid, model_file)
                                    : d1_live_case(seconds, grid, true, heading_deg, model_file);
    if (!made) return made;
    made->c.time.step = step_s;
    made->sgs_cs = sgs_cs;
    if (hold) made->hold = *hold;  // --cell-mm: the X500's hold in its own box (d1_web_hold())
    if (heading_deg == 0.0f) made->speed_max = 12.0f;  // the still-air clips' one speed range, 0 to 12 m/s (S1, S2, S8)
    char line[96];
    std::snprintf(line, sizeof line, "; step %.2g ms with a Smagorinsky subgrid viscosity, Cs %.2f",
                  static_cast<double>(step_s) * 1000.0, static_cast<double>(sgs_cs));
    made->notes += line;
    // L86c: the resolved domain, named; a still-air clip with any wind in it is refused, not filmed.
    const auto resolved = resolve_live(*made);
    if (!resolved) return std::unexpected(resolved.error());
    if (heading_deg == 0.0f) {
        if (const std::string why = still_air_refusal(*resolved); !why.empty()) {
            return std::unexpected(spade::Error{spade::Code::invalid_argument, why});
        }
    }
    made->domain = domain_line(*resolved, step_s, sgs_cs);
    made->notes += "; " + made->domain;
    auto id = identity_of(*made);
    if (!id) return std::unexpected(id.error());
    made->identity = std::move(*id);
    return made;
}

namespace {

[[nodiscard]] std::string trim_ws(const std::string& s) {
    const char* blank = " \t\r\n";
    const std::size_t a = s.find_first_not_of(blank);
    if (a == std::string::npos) return {};
    return s.substr(a, s.find_last_not_of(blank) - a + 1);
}

[[nodiscard]] spade::Result<double> trim_number(const std::string& key, const std::string& value) {
    char* end = nullptr;
    const double v = std::strtod(value.c_str(), &end);
    if (value.empty() || end != value.c_str() + value.size() || !std::isfinite(v)) {
        return std::unexpected(invalid("hover trim: '" + key + "' is not a finite number: '" + value + "'"));
    }
    return v;
}

[[nodiscard]] spade::Result<uint32_t> trim_count(const std::string& key, const std::string& value) {
    if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos || value.size() > 9) {
        return std::unexpected(invalid("hover trim: '" + key + "' is not a whole number: '" + value + "'"));
    }
    return static_cast<uint32_t>(std::stoul(value));
}

}  // namespace

spade::Result<HoverTrim> parse_hover_trim(const std::string& text) {
    static const char* const kKeys[] = {"drone", "throttle", "duty", "omega_t", "share", "verdict", "steps", "windows", "ticket", "sha", "date",
                                      "cg_floor", "cell_mm", "step_us", "start", "lines_hash"};
    std::map<std::string, std::string> kv;
    std::size_t at = 0;
    while (at <= text.size()) {
        std::size_t end = text.find('\n', at);
        if (end == std::string::npos) end = text.size();
        const std::string line = trim_ws(text.substr(at, end - at));
        at = end + 1;
        if (line.empty() || line.front() == '#') continue;
        const std::size_t colon = line.find(':');
        if (colon == std::string::npos) return std::unexpected(invalid("hover trim: a line without a 'key: value': '" + line + "'"));
        const std::string key = trim_ws(line.substr(0, colon));
        bool known = false;
        for (const char* k : kKeys) known = known || key == k;
        if (!known) return std::unexpected(invalid("hover trim: unknown key '" + key + "'"));
        if (kv.count(key) != 0u) return std::unexpected(invalid("hover trim: '" + key + "' is given twice"));
        kv[key] = trim_ws(line.substr(colon + 1));
    }
    for (const char* k : kKeys) {
        if (kv.count(k) == 0u) return std::unexpected(invalid(std::string("hover trim: no '") + k + "'"));
        if (kv[k].empty()) return std::unexpected(invalid(std::string("hover trim: '") + k + "' is empty"));
    }
    HoverTrim t;
    t.drone = kv["drone"];
    t.verdict = kv["verdict"];
    t.ticket = kv["ticket"];
    t.sha = kv["sha"];
    t.date = kv["date"];
    const auto throttle = trim_number("throttle", kv["throttle"]);
    if (!throttle) return std::unexpected(throttle.error());
    const auto duty = trim_number("duty", kv["duty"]);
    if (!duty) return std::unexpected(duty.error());
    const auto omega = trim_number("omega_t", kv["omega_t"]);
    if (!omega) return std::unexpected(omega.error());
    const auto share = trim_number("share", kv["share"]);
    if (!share) return std::unexpected(share.error());
    const auto steps = trim_count("steps", kv["steps"]);
    if (!steps) return std::unexpected(steps.error());
    const auto windows = trim_count("windows", kv["windows"]);
    if (!windows) return std::unexpected(windows.error());
    const auto floor_n = trim_count("cg_floor", kv["cg_floor"]);
    if (!floor_n) return std::unexpected(floor_n.error());
    const auto cell = trim_number("cell_mm", kv["cell_mm"]);
    if (!cell) return std::unexpected(cell.error());
    const auto step_us = trim_count("step_us", kv["step_us"]);
    if (!step_us) return std::unexpected(step_us.error());
    if (*floor_n < 1u || *floor_n > spade::physics::airflow::kSolidsCgCap) {
        return std::unexpected(invalid("hover trim: 'cg_floor' is outside 1 to " + std::to_string(spade::physics::airflow::kSolidsCgCap) + ": " + kv["cg_floor"]));
    }
    if (!(*cell > 0.0)) return std::unexpected(invalid("hover trim: 'cell_mm' is not above 0: " + kv["cell_mm"]));
    if (*step_us < 1u) return std::unexpected(invalid("hover trim: 'step_us' is not above 0: " + kv["step_us"]));
    if (kv["start"] != "rest" && kv["start"] != "hover_start") {
        return std::unexpected(invalid("hover trim: 'start' is '" + kv["start"] + "', it is 'rest' or 'hover_start'"));
    }
    if (kv["lines_hash"].size() != 16u || kv["lines_hash"].find_first_not_of("0123456789abcdef") != std::string::npos) {
        return std::unexpected(invalid("hover trim: 'lines_hash' is not 16 lower-case hex digits: '" + kv["lines_hash"] + "'"));
    }
    if (*throttle < 0.0 || *throttle > 1.0) return std::unexpected(invalid("hover trim: 'throttle' is outside 0 to 1: " + kv["throttle"]));
    if (*duty < 0.0 || *duty > 1.0) return std::unexpected(invalid("hover trim: 'duty' is outside 0 to 1: " + kv["duty"]));
    if (!(*omega > 0.0)) return std::unexpected(invalid("hover trim: 'omega_t' is not above 0: " + kv["omega_t"]));
    if (!(*share > 0.0)) return std::unexpected(invalid("hover trim: 'share' is not above 0: " + kv["share"]));
    if (t.verdict != "settled") return std::unexpected(invalid("hover trim: 'verdict' is '" + t.verdict + "', only a settled trim is used for a film"));
    t.throttle = *throttle;
    t.duty = *duty;
    t.omega_t = *omega;
    t.share = *share;
    t.steps = *steps;
    t.windows = *windows;
    t.cg_floor = *floor_n;
    t.cell_mm = *cell;
    t.step_us = *step_us;
    t.start = kv["start"];
    t.lines_hash = kv["lines_hash"];
    return t;
}

std::string lines_hash(const std::string& prop_file_text) {
    std::string text;
    text.reserve(prop_file_text.size());
    for (const char ch : prop_file_text) {
        if (ch != '\r') text += ch;
    }
    return hex(fnv(text));
}

spade::Result<void> apply_hover_trim(LiveCase& lc, const HoverTrim& trim, const std::string& file_text, const std::string& drone_id, const FilmSolve& film) {
    if (drone_id != trim.drone) {
        return std::unexpected(invalid("hover trim: the record is for '" + trim.drone + "', this film is '" + drone_id + "'"));
    }
    const auto differs = [&](const char* what, const std::string& recorded, const std::string& running) {
        return std::unexpected(invalid(std::string("hover trim: the trim ran at ") + what + " " + recorded + ", this film runs " + what + " " + running +
                                       "; a trim is the equilibrium of its own solve, so it has to be run again at the film's settings"));
    };
    if (film.cg_floor != trim.cg_floor) return differs("cg_floor", std::to_string(trim.cg_floor), std::to_string(film.cg_floor));
    if (std::fabs(film.cell_mm - trim.cell_mm) > 1.0e-6) return differs("cell_mm", std::format("{:g}", trim.cell_mm), std::format("{:g}", film.cell_mm));
    if (film.step_us != trim.step_us) return differs("step_us", std::to_string(trim.step_us), std::to_string(film.step_us));
    if (film.hover_start != (trim.start == "hover_start")) return differs("start", trim.start, film.hover_start ? "hover_start" : "rest");
    if (film.lines_hash != trim.lines_hash) return differs("lines_hash", trim.lines_hash, film.lines_hash);
    if (lc.program.points.empty()) return std::unexpected(invalid("hover trim: the film's program has no points"));
    const float first = lc.program.points.front().controls.throttle;
    for (const an::ControlPoint& p : lc.program.points) {
        if (!p.controls.armed || p.controls.throttle != first) {
            return std::unexpected(invalid("hover trim: the program's points do not all hold one armed throttle (not a hover); the trim replaces a hover's throttle only"));
        }
    }
    if (!lc.run_model.propulsion) return std::unexpected(invalid("hover trim: the film's model has no propulsion chain, so there is no omega to check"));
    const double idle = static_cast<double>(lc.c.power.idle.value_or(an::kDefaultIdleDuty));
    const double charge = static_cast<double>(lc.c.power.state_of_charge.value_or(an::kDefaultStateOfCharge));
    const auto duty = spade::vehicles::armed_duty(true, trim.throttle, idle);
    if (!duty) return std::unexpected(duty.error());
    if (std::fabs(*duty - trim.duty) > 1.0e-4) {
        return std::unexpected(invalid(std::format("hover trim: the record's duty {:.5f} is not the throttle {:.5f}'s duty {:.5f} at idle {:.3f}", trim.duty,
                                                   trim.throttle, *duty, idle)));
    }
    const auto cmd = spade::vehicles::rotor_omega_for_duty(*lc.run_model.propulsion, *duty, lc.c.fluid.density, charge);
    if (!cmd) return std::unexpected(cmd.error());
    const double off = std::fabs(static_cast<double>(cmd->omega_cmd) - trim.omega_t) / trim.omega_t;
    if (off > 0.0025) {
        return std::unexpected(invalid(std::format("hover trim: the film's setup gives omega {:.3f} rad/s at duty {:.5f}, the record's omega_t is {:.3f} rad/s ({:.2f}% apart, the limit is 0.25%)",
                                                   static_cast<double>(cmd->omega_cmd), *duty, trim.omega_t, off * 100.0)));
    }
    for (an::ControlPoint& p : lc.program.points) p.controls.throttle = static_cast<float>(trim.throttle);
    lc.identity += " hover_trim " + hex(fnv(file_text));
    char line[400];
    std::snprintf(line, sizeof line,
                  "; hover trim, the frame's air force in the loop: throttle %.5f, duty %.5f, %.2f rad/s, share %.4f, settled after %u steps (%u windows); ticket %s, sha %s, %s",
                  trim.throttle, trim.duty, trim.omega_t, trim.share, trim.steps, trim.windows, trim.ticket.c_str(), trim.sha.c_str(), trim.date.c_str());
    lc.notes += line;
    return {};
}
}  // namespace flow_movie
