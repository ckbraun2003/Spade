// test_x500_trim_case.cpp -- the X500 hover-trim driver's CASE and RECORD, on the CPU, always on (the driver itself is tests/test_gpu_x500_trim.cpp, opt-in GPU).
// The trim is the equilibrium of ITS solve only, so the driver must run the film's own setup: these tests pin that the case it builds is the cloud film's
// (box, step, hold, rotors as lines from the pinned prop file, the propulsion chain the guard needs) and that a record it writes is accepted by the film's
// guard (flow_movie::apply_hover_trim) and refused when one setting differs.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

#include "d1_case.hpp"
#include "hover_trim_driver.hpp"
#include "vehicles/propulsion_steady.hpp"
#include "../tools/flow_movie/live_case.hpp"

namespace {

namespace ht = spade::testing::hover_trim;
namespace an = spade::analysis;

constexpr const char* kDrone = "open-source-quadcopter";

}  // namespace

// The case is the cloud film's: the X500's 2.5 mm box, the film's hold and 50 us step, still air, four rotors as lines (R about 127 mm, the 10 in prop), the
// kernel the file declares, eight sub-azimuths, a propulsion chain, and the 11 parts the film solves as solids.
TEST(X500TrimCase, IsTheCloudFilmsBoxStepHoldAndRotors) {
    const auto c = ht::make_x500_trim_case();
    ASSERT_TRUE(c.has_value()) << c.error().context;
    EXPECT_EQ(c->drone, kDrone);
    EXPECT_EQ(c->cell_mm, 2.5);
    EXPECT_EQ(c->step_us, 50u);
    ASSERT_TRUE(c->live.grid.has_value());
    EXPECT_EQ(c->live.grid->nx, spade::testing::kD1X500Grid.nx);
    EXPECT_EQ(c->live.grid->ny, spade::testing::kD1X500Grid.ny);
    EXPECT_EQ(c->live.grid->nz, spade::testing::kD1X500Grid.nz);
    EXPECT_EQ(c->live.grid->dx, 0.0025f);
    EXPECT_EQ(c->live.hold, spade::testing::d1_x500_hold());
    EXPECT_EQ(c->live.c.time.step, 50.0e-6f);
    EXPECT_EQ(c->live.sgs_cs, 0.17f);
    EXPECT_EQ(c->live.solids_cg_floor, 0u);  // the engine's own 8, as the film leaves it
    ASSERT_EQ(c->live.run_model.rotors.size(), 4u);
    EXPECT_TRUE(c->live.run_model.propulsion.has_value());
    EXPECT_EQ(c->live.run_model.parts.size(), 11u);
    EXPECT_NEAR(c->lines.blade.radius, 0.127f, 0.002f);
    EXPECT_EQ(c->lines.n_sub, 8u);
    EXPECT_NEAR(c->lines.fit_kernel_cells, 2.93f, 1.0e-4f);  // blade.fit_kernel_cells, O207 (143eba61)
    EXPECT_FALSE(c->prop_text.empty());
    EXPECT_NE(c->prop_file.generic_string().find("data/x500/parts/x500_10in_apc10x5.prop.yaml"), std::string::npos) << c->prop_file;
}

// A record the driver writes at the case's own hover is accepted by the film's guard; one that differs in the CG floor, the lines or the start is refused by name.
TEST(X500TrimCase, TheRecordTheDriverWritesIsAcceptedByTheFilmsGuardAndARecordFromAnotherSolveIsNot) {
    auto c = ht::make_x500_trim_case();
    ASSERT_TRUE(c.has_value()) << c.error().context;
    const an::AnalysisCase& spec = c->resolved.spec;
    ASSERT_TRUE(c->live.run_model.propulsion.has_value());
    const double idle = static_cast<double>(spec.power.idle.value_or(an::kDefaultIdleDuty));
    const double soc = static_cast<double>(spec.power.state_of_charge.value_or(an::kDefaultStateOfCharge));
    const double throttle = static_cast<double>(c->live.program.points.front().controls.throttle);
    const auto duty = spade::vehicles::armed_duty(true, throttle, idle);
    ASSERT_TRUE(duty.has_value());
    const auto cmd = spade::vehicles::rotor_omega_for_duty(*c->live.run_model.propulsion, *duty, static_cast<double>(spec.fluid.density), soc);
    ASSERT_TRUE(cmd.has_value());

    ht::TrimRecord rec;
    rec.drone = kDrone;
    rec.throttle = throttle;
    rec.duty = *duty;
    rec.omega_t = static_cast<double>(cmd->omega_cmd);
    rec.share = 1.0;
    rec.steps = 10000;
    rec.windows = 20;
    rec.cg_floor = 8;
    rec.hover_start = true;
    rec.cell_mm = c->cell_mm;
    rec.step_us = c->step_us;
    rec.lines_hash = flow_movie::lines_hash(c->prop_text);
    rec.ticket = "t";
    rec.sha = "s";
    rec.date = "2026-12-01";
    rec.note = "# test record\n";
    const std::string text = ht::trim_record_text(rec);
    const auto trim = flow_movie::parse_hover_trim(text);
    ASSERT_TRUE(trim.has_value()) << trim.error().context;

    flow_movie::FilmSolve solve;
    solve.cg_floor = 8;
    solve.cell_mm = 2.5;
    solve.step_us = 50;
    solve.hover_start = true;
    solve.lines_hash = rec.lines_hash;
    flow_movie::LiveCase film = c->live;  // the guard rewrites the program's throttle: give it a copy
    const auto accepted = flow_movie::apply_hover_trim(film, *trim, text, kDrone, solve);
    EXPECT_TRUE(accepted.has_value()) << (accepted ? "" : accepted.error().context);

    flow_movie::FilmSolve floor16 = solve;
    floor16.cg_floor = 16;
    flow_movie::LiveCase film2 = c->live;
    const auto refused_floor = flow_movie::apply_hover_trim(film2, *trim, text, kDrone, floor16);
    ASSERT_FALSE(refused_floor.has_value());
    EXPECT_NE(refused_floor.error().context.find("cg_floor"), std::string::npos) << refused_floor.error().context;

    flow_movie::FilmSolve other_lines = solve;
    other_lines.lines_hash = "0000000000000000";
    flow_movie::LiveCase film3 = c->live;
    const auto refused_lines = flow_movie::apply_hover_trim(film3, *trim, text, kDrone, other_lines);
    ASSERT_FALSE(refused_lines.has_value());
    EXPECT_NE(refused_lines.error().context.find("lines_hash"), std::string::npos) << refused_lines.error().context;

    flow_movie::FilmSolve rest = solve;
    rest.hover_start = false;
    flow_movie::LiveCase film4 = c->live;
    const auto refused_start = flow_movie::apply_hover_trim(film4, *trim, text, kDrone, rest);
    ASSERT_FALSE(refused_start.has_value());
    EXPECT_NE(refused_start.error().context.find("start"), std::string::npos) << refused_start.error().context;

    EXPECT_NE(ht::trim_record_text(rec).find("# test record"), std::string::npos);  // the record carries the drone's own words as comments
}
