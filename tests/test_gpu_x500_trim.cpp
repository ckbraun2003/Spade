// test_gpu_x500_trim.cpp -- the X500 remake's hover trim (the website's S8 cloud film, the open-source quadcopter), the driver of tests/hover_trim_run.hpp on the film's own case
// (tests/hover_trim_driver.hpp's make_x500_trim_case(): the 2.5 mm box, 50 us, still air, the 11 parts as solids, the rotors as lines from the pinned prop file).
//
//   GpuX500Trim.MemoryProbe600Steps     opt-in: SPADE_X500_TRIM_PROBE=1 (GPU, about 5 to 10 minutes: the film config's memory and step cost, the first thing a film config is signed on)
//   GpuX500Trim.HoverTrimOnTheFilmBox   opt-in: SPADE_X500_TRIM_OUT=<file> (GPU, about 74 minutes a window set at the film's cost, 14 GB: a gpu-class job, --gpu-alone, --mem-gb 14, never in the gate)
//
// Environment: SPADE_X500_TRIM_FLOOR (the CG floor, 8 when not given: the film sets none), SPADE_X500_TRIM_HOVER_START (the film's --hover-start), and for the record flow_movie's
// --hover-trim reads: SPADE_X500_TRIM_RECORD=<file> with _TICKET, _SHA, _DATE and _PROP_SHA256 (the pinned prop file's sha256, written into the record's words).
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "compute/backend.hpp"
#include "compute/vulkan/context.hpp"

#include "flow_still.hpp"
#include "gpu_skip.hpp"
#include "hover_trim_driver.hpp"
#include "hover_trim_run.hpp"

namespace {

namespace ht = spade::testing::hover_trim;
using flow_still::env_cstr;

}  // namespace

TEST(GpuX500Trim, HoverTrimOnTheFilmBox) {
    const char* out_path = env_cstr("SPADE_X500_TRIM_OUT");
    if (out_path == nullptr) GTEST_SKIP() << "opt-in: SPADE_X500_TRIM_OUT=<file> (GPU, about 74 minutes a window set, 14 GB)";
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    auto c = ht::make_x500_trim_case();
    ASSERT_TRUE(c.has_value()) << c.error().context;
    const char* floor_env = env_cstr("SPADE_X500_TRIM_FLOOR");
    ht::RunOptions opt;
    opt.label = "x500 trim";
    opt.out_path = out_path;
    opt.cg_floor = floor_env != nullptr ? static_cast<uint32_t>(std::atoi(floor_env)) : 8u;
    opt.hover_start = env_cstr("SPADE_X500_TRIM_HOVER_START") != nullptr;
    opt.cell_mm = c->cell_mm;
    opt.step_us = c->step_us;
    opt.drone = c->drone;
    opt.lines_hash = flow_movie::lines_hash(c->prop_text);
    if (const char* record_path = env_cstr("SPADE_X500_TRIM_RECORD"); record_path != nullptr) {
        const char* ticket = env_cstr("SPADE_X500_TRIM_TICKET");
        const char* sha = env_cstr("SPADE_X500_TRIM_SHA");
        const char* date = env_cstr("SPADE_X500_TRIM_DATE");
        const char* prop_sha = env_cstr("SPADE_X500_TRIM_PROP_SHA256");
        ASSERT_TRUE(ticket != nullptr && sha != nullptr && date != nullptr && prop_sha != nullptr)
            << "SPADE_X500_TRIM_RECORD needs SPADE_X500_TRIM_TICKET, _SHA, _DATE and _PROP_SHA256 (the record names its own run and its prop file)";
        opt.record_path = record_path;
        opt.ticket = ticket;
        opt.sha = sha;
        opt.date = date;
        opt.note = std::string("# The X500 hover trim with the frame's air force in the loop (the remake of the website's S8 cloud film): GpuX500Trim.HoverTrimOnTheFilmBox on the film's case, LiveRun's own\n") +
                   "# rotors as lines and the 11 parts as solids, the throttle as the control, windows of 516 steps, gain 0.25, floor 12 windows, cap 16,000 steps. Written by the run itself.\n" +
                   "# The rotors' lines come from ONE pinned file: tools/flow_movie/data/x500/parts/x500_10in_apc10x5.prop.yaml, sha256 " + prop_sha + ".\n" +
                   "# The posted cloud film's exact --lines bytes are unproven; no remake depends on them.\n";
    }
    ht::run_hover_trim(c->resolved, c->live.run_model, c->lines, c->live.program.points.front().controls.throttle, opt);
}

// The film config's memory and step cost: the case's own start (hover-start, the pinned lines, the 11 parts as solids), 600 steps at the hover throttle, the device memory in use read every step
// (the peak is the run's own VRAM for the next ticket's --vram-gb), the wall time a step, the frame's air force and the lines' thrust every 25 steps. No record, no controller.
TEST(GpuX500Trim, MemoryProbe600Steps) {
    if (env_cstr("SPADE_X500_TRIM_PROBE") == nullptr) GTEST_SKIP() << "opt-in: SPADE_X500_TRIM_PROBE=1 (GPU, about 5 to 10 minutes)";
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    auto c = ht::make_x500_trim_case();
    ASSERT_TRUE(c.has_value()) << c.error().context;
    auto ctx = spade::compute::VulkanContext::create(spade::compute::BackendDesc{.kind = spade::compute::BackendKind::vulkan});
    ASSERT_TRUE(ctx.has_value()) << ctx.error().context;
    const auto usage_mib = [&]() { return static_cast<double>((*ctx)->memory_budget().usage) / (1024.0 * 1024.0); };
    const double baseline_mib = usage_mib();
    const spade::analysis::Controls hover{true, c->live.program.points.front().controls.throttle, 0.0f, 0.0f, 0.0f};
    ht::ObservedFluid* seen = nullptr;
    auto run = spade::analysis::LiveRun::start(c->resolved, c->live.run_model, ht::observed_maker(**ctx, seen), &c->lines, &hover);
    ASSERT_TRUE(run.has_value()) << run.error().context;
    ASSERT_NE(seen, nullptr);
    double peak_mib = usage_mib();
    const auto t0 = std::chrono::steady_clock::now();
    auto t10 = t0;
    constexpr int kSteps = 600;
    for (int i = 0; i < kSteps; ++i) {
        ASSERT_TRUE(run->step(hover).has_value());
        peak_mib = std::max(peak_mib, usage_mib());
        if (i + 1 == 10) t10 = std::chrono::steady_clock::now();
        if ((i + 1) % 100 == 0) {
            const auto wl = seen->wall_load();
            ASSERT_TRUE(wl.has_value()) << wl.error().context;
            std::printf("[ x500 probe ] step %d: lines %.5f N, frame force y %.5f N\n", i + 1, run->line_thrust(), static_cast<double>(wl->force.y));
            std::fflush(stdout);
        }
    }
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t10).count();
    std::printf("[ x500 probe ] %.4f s a step over steps 11 to %d (%.1f s); device memory in use: %.0f MiB before the run's start, peak %.0f MiB (%.3f GiB), the run's own cost %.3f GiB\n",
                seconds / (kSteps - 10), kSteps, seconds, baseline_mib, peak_mib, peak_mib / 1024.0, (peak_mib - baseline_mib) / 1024.0);
}
