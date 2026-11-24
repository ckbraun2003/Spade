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
using flow_still::env_cstr;

// LiveRun's fluid on the device (gpu_live_fluid()'s work), forwarding everything and exposing the device's wall_load().
class ObservedFluid final : public an::LiveFluid {
  public:
    explicit ObservedFluid(std::unique_ptr<ag::GpuLiveFluid> inner, ag::GpuFluid* device) noexcept : inner_(std::move(inner)), device_(device) {}
    [[nodiscard]] spade::Result<af::FluidHealth> step(std::span<const af::ActuatorDisc> discs) override { return inner_->step(discs); }
    [[nodiscard]] spade::Result<af::FluidHealth> step(std::span<const af::ActuatorDisc> discs, std::span<const af::LineRotor> lines) override {
        return inner_->step(discs, lines);
    }
    [[nodiscard]] spade::Result<void> publish(const af::PublishInput& in, spade::FlowVolume& out) override { return inner_->publish(in, out); }
    [[nodiscard]] spade::Result<void> read(af::MacGrid& g) const override { return inner_->read(g); }
    [[nodiscard]] double line_thrust() const override { return inner_->line_thrust(); }
    [[nodiscard]] spade::Result<af::WallLoad> wall_load() { return device_->wall_load(glm::vec3(0.0f)); }

  private:
    std::unique_ptr<ag::GpuLiveFluid> inner_;
    ag::GpuFluid* device_;  // owned by inner_
};

// The maker: GpuFluid::create() from the run's start, as gpu_live_fluid() does, with the device kept for wall_load(). `seen` receives the wrapper.
[[nodiscard]] an::LiveFluidMaker observed_maker(spade::compute::VulkanContext& ctx, ObservedFluid*& seen) {
    return [&ctx, &seen](const an::LiveFluidStart& s) -> spade::Result<std::unique_ptr<an::LiveFluid>> {
        auto config = s.config;
        config.sgs_cs = 0.17f;  // the film's subgrid constant, as flow_movie hands gpu_live_fluid
        std::optional<ag::LineSetup> line;
        if (s.lines != nullptr) {
            line = ag::LineSetup{.polar = &s.lines->polar, .elements = s.line_elements, .n_sub = s.lines->n_sub, .tip_correction = true,
                                 .binned = true, .rotors = s.line_rotors};
        }
        const ag::DyeSetup dye{af::DyeRelease{.rate = 0.0f}, af::TipRelease{.gain = 1.5f}};
        spade::Result<std::unique_ptr<ag::GpuFluid>> fluid =
            ag::GpuFluid::create(ctx, s.grid, s.domain, config, s.solids, 64u, line ? &*line : nullptr, &dye);
        if (!fluid) return std::unexpected(fluid.error());
        ag::GpuFluid* device = fluid->get();
        auto inner = std::make_unique<ag::GpuLiveFluid>(std::move(*fluid));
        auto wrapper = std::make_unique<ObservedFluid>(std::move(inner), device);
        seen = wrapper.get();
        return wrapper;
    };
}

// What the run settled at and what it ran with: the record flow_movie's --hover-trim reads (tools/flow_movie/data/<drone>/hover_trim.txt).
struct TrimRecord {
    double throttle = 0.0;
    double duty = 0.0;
    double omega_t = 0.0;
    double share = 0.0;
    uint32_t steps = 0;
    uint32_t windows = 0;
    uint32_t cg_floor = 0;
    bool hover_start = false;
    double cell_mm = 1.25;  // the film box's cell (kD1FpvGrid)
    uint32_t step_us = 25;  // film_case()'s step
    std::string lines_hash;
    std::string ticket;
    std::string sha;
    std::string date;
};

[[nodiscard]] std::string trim_record_text(const TrimRecord& r) {
    char buf[1600];
    std::snprintf(buf, sizeof buf,
                  "# The FPV hover trim with the frame's air force in the loop (O158): GpuFpvTrim.HoverTrimOnTheFilmBox on the film's box, LiveRun's own rotors and frame, the throttle as the control,\n"
                  "# windows of 516 steps, gain 0.25, floor 12 windows, cap 16,000 steps. Written by the run itself from its own settings; the solve below is the one it ran at, and\n"
                  "# `flow_movie --hover-trim <this file>` refuses a film whose solve differs, and starts only if the setup's rotor_omega_for_duty(duty) gives omega_t within 0.25%%.\n"
                  "drone: openframe5f\n"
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
                  r.throttle, r.duty, r.omega_t, r.share, r.steps, r.windows, r.ticket.c_str(), r.sha.c_str(), r.date.c_str(), r.cg_floor, r.cell_mm, r.step_us,
                  r.hover_start ? "hover_start" : "rest", r.lines_hash.c_str());
    return buf;
}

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
    const uint32_t cg_floor = floor_env != nullptr ? static_cast<uint32_t>(std::atoi(floor_env)) : 8u;
    ASSERT_GE(cg_floor, 1u);
    c->made.resolved.solids_cg_floor = cg_floor == 8u ? 0u : cg_floor;  // 0 is the engine's 8 to the bit, as the film's plan leaves it
    const bool hover_start = env_cstr("SPADE_FPV_TRIM_HOVER_START") != nullptr;
    const an::AnalysisCase& spec = c->made.resolved.spec;
    ASSERT_TRUE(c->made.model.propulsion.has_value());
    const auto& chain = *c->made.model.propulsion;
    const double idle = static_cast<double>(spec.power.idle.value_or(an::kDefaultIdleDuty));
    const double soc = static_cast<double>(spec.power.state_of_charge.value_or(an::kDefaultStateOfCharge));
    const double density = static_cast<double>(spec.fluid.density);
    const double weight = an::detail::world_weight(c->made.model);
    ASSERT_GT(weight, 0.0);

    const auto omega_of_duty = [&](double duty) {
        const auto cmd = spade::vehicles::rotor_omega_for_duty(chain, duty, density, soc);
        return cmd ? static_cast<double>(cmd->omega_cmd) : std::numeric_limits<double>::quiet_NaN();
    };
    // the duty whose steady commanded speed is omega (the map is monotone in duty): bisection to 1e-10 of the duty range
    const auto throttle_for = [&](double omega) {
        double lo = idle;
        double hi = 1.0;
        for (int i = 0; i < 80; ++i) {
            const double mid = 0.5 * (lo + hi);
            (omega_of_duty(mid) < omega ? lo : hi) = mid;
        }
        return static_cast<float>(((0.5 * (lo + hi)) - idle) / (1.0 - idle));
    };

    auto ctx = spade::compute::VulkanContext::create(spade::compute::BackendDesc{.kind = spade::compute::BackendKind::vulkan});
    ASSERT_TRUE(ctx.has_value()) << ctx.error().context;
    const double baseline_mib = static_cast<double>((*ctx)->memory_budget().usage) / (1024.0 * 1024.0);
    // start at the showcase trim's speed (the chain's hover for the weight over four, no frame force)
    const double omega0 = omega_of_duty(idle + (1.0 - idle) * static_cast<double>(c->made.trim.hover));
    ASSERT_TRUE(std::isfinite(omega0));
    const an::Controls first{true, throttle_for(omega0), 0.0f, 0.0f, 0.0f};
    ObservedFluid* seen = nullptr;
    auto run = an::LiveRun::start(c->made.resolved, c->made.model, observed_maker(**ctx, seen), &c->lines, hover_start ? &first : nullptr);
    ASSERT_TRUE(run.has_value()) << run.error().context;
    ASSERT_NE(seen, nullptr);

    std::ofstream out(out_path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(out.good()) << "cannot write SPADE_FPV_TRIM_OUT " << out_path;
    const auto say = [&](const std::string& line) {
        std::printf("[ fpv trim ] %s\n", line.c_str());
        std::fflush(stdout);
        out << line << '\n';
        out.flush();  // every line on disk as it is said: a run that stops an hour in keeps its windows
    };
    char buf[512];
    std::snprintf(buf, sizeof buf,
                  "weight %.5f N; CG floor %u, start %s; gain %.2f, windows of %zu steps, floor %zu windows, cap %zu steps; device memory %.0f MiB before the run's start", weight, cg_floor,
                  hover_start ? "hover_start" : "rest", ft::Config{}.gain, ft::Config{}.window_steps, ft::Config{}.rule.min_windows, ft::Config{}.cap_steps, baseline_mib);
    say(buf);

    double peak_mib = 0.0;
    uint64_t step_count = 0;
    const auto t0 = std::chrono::steady_clock::now();
    bool step_failed = false;
    std::string step_error;
    const auto plant = [&](double omega, std::size_t steps) -> double {
        const an::Controls controls{true, throttle_for(omega), 0.0f, 0.0f, 0.0f};
        double thrust_sum = 0.0;
        double force_sum = 0.0;
        std::size_t force_n = 0;
        for (std::size_t i = 0; i < steps; ++i) {
            const auto s = run->step(controls);
            if (!s) {
                step_failed = true;
                step_error = s.error().context;
                return std::numeric_limits<double>::quiet_NaN();
            }
            ++step_count;
            thrust_sum += run->line_thrust();
            if ((i + 1) % 25 == 0) {
                const auto wl = seen->wall_load();
                if (!wl) {
                    step_failed = true;
                    step_error = wl.error().context;
                    return std::numeric_limits<double>::quiet_NaN();
                }
                force_sum += static_cast<double>(wl->force.y);
                ++force_n;
            }
        }
        peak_mib = std::max(peak_mib, static_cast<double>((*ctx)->memory_budget().usage) / (1024.0 * 1024.0));
        const double thrust = thrust_sum / static_cast<double>(steps);
        const double force = force_n != 0 ? force_sum / static_cast<double>(force_n) : 0.0;
        const double share = (thrust + force) / weight;
        std::snprintf(buf, sizeof buf, "window %llu steps: omega_cmd %.3f rad/s (%.1f rpm), throttle %.5f, lines %.5f N, frame %.5f N, share %.5f; wall %.0f s",
                      static_cast<unsigned long long>(step_count), omega, omega * 60.0 / (2.0 * 3.14159265358979), static_cast<double>(controls.throttle),
                      thrust, force, share, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        say(buf);
        return share;
    };

    const ft::Result result = ft::run(plant, omega0);
    ASSERT_FALSE(step_failed) << step_error;
    const double device_peak = peak_mib;
    if (result.outcome == ft::Outcome::settled) {
        const float throttle = throttle_for(result.omega);
        std::snprintf(buf, sizeof buf, "SETTLED after %zu steps (%zu windows): omega_cmd %.3f rad/s (%.1f rpm), throttle %.5f, duty %.5f, share %.5f",
                      result.steps, result.windows.size(), result.omega, result.omega * 60.0 / (2.0 * 3.14159265358979), static_cast<double>(throttle),
                      idle + (1.0 - idle) * static_cast<double>(throttle), result.windows.back().share);
    } else {
        std::snprintf(buf, sizeof buf, "UNSETTLED after %zu steps (%zu windows, cap %zu): NOT to be used for the film; the last window's omega_cmd %.3f rad/s, share %.5f",
                      result.steps, result.windows.size(), ft::Config{}.cap_steps, result.windows.empty() ? 0.0 : result.windows.back().omega,
                      result.windows.empty() ? 0.0 : result.windows.back().share);
    }
    say(buf);
    if (result.outcome == ft::Outcome::settled) {  // the record the film reads, from the run's own numbers and settings
        if (const char* record_path = env_cstr("SPADE_FPV_TRIM_RECORD"); record_path != nullptr) {
            const char* ticket = env_cstr("SPADE_FPV_TRIM_TICKET");
            const char* sha = env_cstr("SPADE_FPV_TRIM_SHA");
            const char* date = env_cstr("SPADE_FPV_TRIM_DATE");
            ASSERT_TRUE(ticket != nullptr && sha != nullptr && date != nullptr) << "SPADE_FPV_TRIM_RECORD needs SPADE_FPV_TRIM_TICKET, _SHA and _DATE (the record names its own run)";
            std::ifstream prop_in(of::data_dir() / of::kPropFile, std::ios::binary);
            ASSERT_TRUE(prop_in.good());
            const std::string prop_text((std::istreambuf_iterator<char>(prop_in)), std::istreambuf_iterator<char>());
            const float throttle = throttle_for(result.omega);
            TrimRecord rec;
            rec.throttle = static_cast<double>(throttle);
            rec.duty = idle + (1.0 - idle) * static_cast<double>(throttle);
            rec.omega_t = result.omega;
            rec.share = result.windows.back().share;
            rec.steps = static_cast<uint32_t>(result.steps);
            rec.windows = static_cast<uint32_t>(result.windows.size());
            rec.cg_floor = cg_floor;
            rec.hover_start = hover_start;
            rec.lines_hash = flow_movie::lines_hash(prop_text);
            rec.ticket = ticket;
            rec.sha = sha;
            rec.date = date;
            std::ofstream rec_out(record_path, std::ios::binary | std::ios::trunc);
            ASSERT_TRUE(rec_out.good()) << "cannot write SPADE_FPV_TRIM_RECORD " << record_path;
            rec_out << trim_record_text(rec);
            say(std::string("record written to ") + record_path);
        }
    }
    std::snprintf(buf, sizeof buf, "device memory in use: baseline %.0f MiB, peak over the windows %.0f MiB (%.3f GiB); wall %.0f s", baseline_mib, device_peak,
                  device_peak / 1024.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    say(buf);
    EXPECT_NE(result.outcome, ft::Outcome::refused) << "the plant gave a non-finite share";
}

}  // namespace

// The record the driver writes is the record the film reads: it parses back to what ran, settings included (CPU, always on).
TEST(FpvTrimRecord, TheRecordTheDriverWritesParsesBackToWhatRanSettingsIncluded) {
    const TrimRecord in{.throttle = 0.17817, .duty = 0.21926, .omega_t = 1053.766, .share = 0.99502, .steps = 13416, .windows = 26, .cg_floor = 16,
                        .hover_start = true, .lines_hash = "94fe2587f49143c6", .ticket = "spade-physics-fpv-trim-gpu-abc12345", .sha = "abc12345", .date = "2026-11-24"};
    const auto t = flow_movie::parse_hover_trim(trim_record_text(in));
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
    TrimRecord rest = in;
    rest.hover_start = false;
    const auto r = flow_movie::parse_hover_trim(trim_record_text(rest));
    ASSERT_TRUE(r.has_value()) << r.error().context;
    EXPECT_EQ(r->start, "rest");
}
