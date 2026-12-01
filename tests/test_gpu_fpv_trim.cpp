// ---------------------------------------------------------------------------
// test_gpu_fpv_trim.cpp -- the FPV film's hover trim (O158, L-S31): ONE controller run on the film box that finds the rotor speed at which the four lines
// plus the air's force on the frame carry the weight. Test code only (the controller is tests/fpv_trim.hpp, tested offline against fake plants).
//
//   GpuFpvTrim.HoverTrimOnTheFilmBox   opt-in: SPADE_FPV_TRIM_OUT=<file> (GPU, about 40 to 100 minutes; a gpu-class job, never in the gate)
//   GpuFpvTrim.TheObservingWrapperChangesNoBit   opt-in: SPADE_FPV_TRIM_WRAPPER=1 (GPU, about 2 minutes)
//
// THE RUN. LiveRun::start() on the OpenFrame-5F kit model in the film's box kD1FpvGrid (252 x 237 x 284 at 1.25 mm, held by d1_fpv_hold), with the rotors as
// lines and the frame as solids, exactly as the film builds it. The fluid maker is gpu_live_fluid()'s own work behind a thin LiveFluid that forwards every
// call unchanged and ALSO reads the device's wall_load() (the pressure force on the frame) and the lines' thrust. The control is the DUTY: each window
// the controller's next speed (fpv_trim::next_omega) becomes a throttle by bisection on the chain's own steady map (rotor_omega_for_duty), so the plant the
// controller sees includes the chain's spin-up lag, the film's own. The share is (the lines' thrust + the frame's air force, upward) over the weight.
//
// WHAT IT PRINTS: every window's commanded speed and share, the outcome (settled with its throttle, duty and speed, or UNSETTLED), the device memory in use
// sampled each window (its peak is the run's own measured VRAM, for the next ticket's --vram-gb) and the wall time. SPADE_FPV_TRIM_OUT receives the same
// lines as text, each written as it is said. SPADE_FPV_TRIM_FLOOR and SPADE_FPV_TRIM_HOVER_START set the solve it runs at (the film's), and SPADE_FPV_TRIM_RECORD (with
// _TICKET, _SHA, _DATE) writes the record flow_movie's --hover-trim reads, settings included.
//
// THE WRAPPER CHECK. The wall_load read-back is a read, not a step: the second test runs 60 steps at the showcase trim through the plain gpu_live_fluid()
// maker and through the wrapper (reading wall_load every 25 steps) and asserts every step's line thrust is the same BITS. (wall_load itself is not in
// the plain path, so the comparison is on what the wrapper must not change.)
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "analysis/detail/hover.hpp"
#include "analysis/live_run.hpp"
#include "compute/backend.hpp"
#include "compute/vulkan/context.hpp"
#include "d1_case.hpp"
#include "flow_still.hpp"
#include "fpv_trim.hpp"
#include "hover_trim_driver.hpp"
#include "hover_trim_run.hpp"
#include "gpu_skip.hpp"
#include "../tools/flow_movie/live_case.hpp"  // flow_movie::HoverTrim, parse_hover_trim, lines_hash: the record the film reads
#include "openframe5f_model.hpp"
#include "phantom_case.hpp"
#include "physics/airflow/fluid_step.hpp"
#include "scene/part_file.hpp"
#include "scene/prop_line.hpp"
#include "spike/airflow/live_fluid.hpp"
#include "vehicles/propulsion_steady.hpp"

namespace {

namespace an = spade::analysis;
namespace af = spade::physics::airflow;
namespace ag = spade::airflow_gpu;
namespace ft = spade::test::fpv_trim;
namespace of = spade::testing::openframe5f;
namespace ht = spade::testing::hover_trim;
using flow_still::env_cstr;
using ht::ObservedFluid;
using ht::observed_maker;

constexpr const char* kFpvRecordNote =
    "# The FPV hover trim with the frame's air force in the loop (O158): GpuFpvTrim.HoverTrimOnTheFilmBox on the film's box, LiveRun's own rotors and frame, the throttle as the control,\n"
    "# windows of 516 steps, gain 0.25, floor 12 windows, cap 16,000 steps. Written by the run itself from its own settings; the solve below is the one it ran at, and\n";

struct Case {
    spade::testing::PhantomCase made;
    an::LiveLines lines;
};

[[nodiscard]] spade::Result<Case> film_case() {
    const af::GridShape grid = spade::testing::kD1FpvGrid;
    constexpr float kStepS = 25.0e-6f;
    const auto probe = spade::testing::still_air_case(of::data_dir() / of::kModelFile, "openframe5f", grid, kStepS, glm::vec3(0.0f));
    if (!probe) return std::unexpected(probe.error());
    float hub_mean = 0.0f;
    for (const auto& r : probe->model.rotors) hub_mean += r.local_pos.y / static_cast<float>(probe->model.rotors.size());
    hub_mean += probe->model.com_offset.y;  // the held point is the design origin
    auto made = spade::testing::still_air_case(of::data_dir() / of::kModelFile, "openframe5f", grid, kStepS, spade::testing::d1_fpv_hold(hub_mean));
    if (!made) return std::unexpected(made.error());
    std::ifstream in(of::data_dir() / of::kPropFile, std::ios::binary);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto part = spade::scene::prop_from_yaml(text);
    if (!part) return std::unexpected(part.error());
    const auto prop = spade::scene::line_propeller(*part);
    if (!prop) return std::unexpected(prop.error());
    Case c{std::move(*made), {}};
    c.lines.blade = prop->blade;
    c.lines.polar = prop->polar;
    c.lines.n_sub = 8;
    c.lines.kernel_cells = 0.0f;
    c.lines.fit_kernel_cells = prop->fit_kernel_cells;  // the declared kernel (2.97 cells, polar C), as flow_movie's lines.hpp does
    return c;
}

TEST(GpuFpvTrim, TheObservingWrapperChangesNoBit) {
    if (env_cstr("SPADE_FPV_TRIM_WRAPPER") == nullptr) GTEST_SKIP() << "opt-in: SPADE_FPV_TRIM_WRAPPER=1 (GPU, about 2 minutes)";
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    auto c = film_case();
    ASSERT_TRUE(c.has_value()) << c.error().context;
    auto ctx = spade::compute::VulkanContext::create(spade::compute::BackendDesc{.kind = spade::compute::BackendKind::vulkan});
    ASSERT_TRUE(ctx.has_value()) << ctx.error().context;
    constexpr int kSteps = 60;
    const auto usage_mib = [&]() { return static_cast<double>((*ctx)->memory_budget().usage) / (1024.0 * 1024.0); };
    const double baseline_mib = usage_mib();
    double peak_mib = baseline_mib;
    const an::Controls armed{true, c->made.trim.hover, 0.0f, 0.0f, 0.0f};
    std::vector<uint64_t> plain_bits;
    {
        const ag::DyeSetup dye{af::DyeRelease{.rate = 0.0f}, af::TipRelease{.gain = 1.5f}};
        auto run = an::LiveRun::start(c->made.resolved, c->made.model, ag::gpu_live_fluid(**ctx, 64u, 0.17f, dye), &c->lines);
        ASSERT_TRUE(run.has_value()) << run.error().context;
        auto t10 = std::chrono::steady_clock::now();
        for (int i = 0; i < kSteps; ++i) {
            ASSERT_TRUE(run->step(armed).has_value());
            plain_bits.push_back(std::bit_cast<uint64_t>(run->line_thrust()));
            if (i + 1 == 10) t10 = std::chrono::steady_clock::now();
        }
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t10).count();
        std::printf("[ fpv trim ] plain path: %.4f s a step over steps 11 to %d (%.2f s)\n", seconds / (kSteps - 10), kSteps, seconds);
    }
    std::vector<uint64_t> wrapped_bits;
    {
        ObservedFluid* seen = nullptr;
        auto run = an::LiveRun::start(c->made.resolved, c->made.model, observed_maker(**ctx, seen), &c->lines);
        ASSERT_TRUE(run.has_value()) << run.error().context;
        ASSERT_NE(seen, nullptr);
        peak_mib = std::max(peak_mib, usage_mib());
        for (int i = 0; i < kSteps; ++i) {
            ASSERT_TRUE(run->step(armed).has_value());
            wrapped_bits.push_back(std::bit_cast<uint64_t>(run->line_thrust()));
            peak_mib = std::max(peak_mib, usage_mib());
            if ((i + 1) % 25 == 0) {
                const auto wl = seen->wall_load();
                ASSERT_TRUE(wl.has_value()) << wl.error().context;
                std::printf("[ fpv trim ] step %d: frame force (%.5f, %.5f, %.5f) N\n", i + 1, static_cast<double>(wl->force.x),
                            static_cast<double>(wl->force.y), static_cast<double>(wl->force.z));
            }
        }
    }
    std::printf("[ fpv trim ] device memory in use: %.0f MiB before, peak %.0f MiB (%.3f GiB) over the wrapped run's start and %d steps; the run's own cost %.3f GiB\n",
                baseline_mib, peak_mib, peak_mib / 1024.0, kSteps, (peak_mib - baseline_mib) / 1024.0);
    for (std::size_t i = 0; i < wrapped_bits.size(); ++i) {
        std::printf("[ fpv trim ] line thrust bits, step %zu: 0x%016llx\n", i + 1, static_cast<unsigned long long>(wrapped_bits[i]));
    }
    ASSERT_EQ(plain_bits.size(), wrapped_bits.size());
    for (std::size_t i = 0; i < plain_bits.size(); ++i) {
        EXPECT_EQ(plain_bits[i], wrapped_bits[i]) << "step " << i + 1 << ": the wall_load read-back changed the lines' thrust";
    }
}

TEST(GpuFpvTrim, HoverTrimOnTheFilmBox) {
    const char* out_path = env_cstr("SPADE_FPV_TRIM_OUT");
    if (out_path == nullptr) GTEST_SKIP() << "opt-in: SPADE_FPV_TRIM_OUT=<file> (GPU, 40 to 100 minutes)";
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    auto c = film_case();
    ASSERT_TRUE(c.has_value()) << c.error().context;
    // The solve this trim runs at, from the environment: the film's own settings (SPADE_FPV_TRIM_FLOOR the CG's floor, 8 when not given, the engine's own; SPADE_FPV_TRIM_HOVER_START the
    // rotors start at the speed the first controls command, as the film's --hover-start does). They are written into the record, so the film can refuse a trim from another solve.
    const char* floor_env = env_cstr("SPADE_FPV_TRIM_FLOOR");
    ht::RunOptions opt;
    opt.label = "fpv trim";
    opt.out_path = out_path;
    opt.cg_floor = floor_env != nullptr ? static_cast<uint32_t>(std::atoi(floor_env)) : 8u;
    opt.hover_start = env_cstr("SPADE_FPV_TRIM_HOVER_START") != nullptr;
    opt.cell_mm = 1.25;  // the film box's cell (kD1FpvGrid)
    opt.step_us = 25;    // film_case()'s step
    opt.drone = "openframe5f";
    if (const char* record_path = env_cstr("SPADE_FPV_TRIM_RECORD"); record_path != nullptr) {
        const char* ticket = env_cstr("SPADE_FPV_TRIM_TICKET");
        const char* sha = env_cstr("SPADE_FPV_TRIM_SHA");
        const char* date = env_cstr("SPADE_FPV_TRIM_DATE");
        ASSERT_TRUE(ticket != nullptr && sha != nullptr && date != nullptr) << "SPADE_FPV_TRIM_RECORD needs SPADE_FPV_TRIM_TICKET, _SHA and _DATE (the record names its own run)";
        std::ifstream prop_in(of::data_dir() / of::kPropFile, std::ios::binary);
        ASSERT_TRUE(prop_in.good());
        const std::string prop_text((std::istreambuf_iterator<char>(prop_in)), std::istreambuf_iterator<char>());
        opt.record_path = record_path;
        opt.ticket = ticket;
        opt.sha = sha;
        opt.date = date;
        opt.lines_hash = flow_movie::lines_hash(prop_text);
        opt.note = kFpvRecordNote;
    }
    ht::run_hover_trim(c->made.resolved, c->made.model, c->lines, c->made.trim.hover, opt);
}

}  // namespace

// The record the driver writes is the record the film reads: it parses back to what ran, settings included (CPU, always on).
TEST(FpvTrimRecord, TheRecordTheDriverWritesParsesBackToWhatRanSettingsIncluded) {
    const ht::TrimRecord in{.drone = "openframe5f", .throttle = 0.17817, .duty = 0.21926, .omega_t = 1053.766, .share = 0.99502, .steps = 13416, .windows = 26, .cg_floor = 16,
                            .hover_start = true, .cell_mm = 1.25, .step_us = 25, .lines_hash = "94fe2587f49143c6", .ticket = "spade-physics-fpv-trim-gpu-abc12345", .sha = "abc12345",
                            .date = "2026-11-24", .note = ""};
    const auto t = flow_movie::parse_hover_trim(ht::trim_record_text(in));
    ASSERT_TRUE(t.has_value()) << t.error().context;
    EXPECT_EQ(t->drone, "openframe5f");
    EXPECT_NEAR(t->throttle, in.throttle, 1.0e-9);
    EXPECT_NEAR(t->duty, in.duty, 1.0e-9);
    EXPECT_NEAR(t->omega_t, in.omega_t, 1.0e-9);
    EXPECT_NEAR(t->share, in.share, 1.0e-9);
    EXPECT_EQ(t->verdict, "settled");
    EXPECT_EQ(t->steps, in.steps);
    EXPECT_EQ(t->windows, in.windows);
    EXPECT_EQ(t->cg_floor, 16u);
    EXPECT_DOUBLE_EQ(t->cell_mm, 1.25);
    EXPECT_EQ(t->step_us, 25u);
    EXPECT_EQ(t->start, "hover_start");
    EXPECT_EQ(t->lines_hash, in.lines_hash);
    EXPECT_EQ(t->ticket, in.ticket);
    EXPECT_EQ(t->sha, in.sha);
    EXPECT_EQ(t->date, in.date);
    ht::TrimRecord rest = in;
    rest.hover_start = false;
    const auto r = flow_movie::parse_hover_trim(ht::trim_record_text(rest));
    ASSERT_TRUE(r.has_value()) << r.error().context;
    EXPECT_EQ(r->start, "rest");
}
