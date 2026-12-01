#pragma once
// hover_trim_run.hpp -- the hover-trim driver, for any film's case (tests/test_gpu_fpv_trim.cpp, tests/test_gpu_x500_trim.cpp). GPU, opt-in, about 40 to 100 minutes: a gpu-class job, never in the gate.
//
// ONE controller run on the film's box (tests/fpv_trim.hpp, tested offline against fake plants) that finds the rotor speed at which the lines plus the air's force on the frame carry the weight.
// LiveRun::start() on the case's resolved case and model with the rotors as lines, exactly as the film builds it; the fluid maker is gpu_live_fluid()'s own work behind a thin LiveFluid that
// forwards every call unchanged and ALSO reads the device's wall_load() (the pressure force on the frame) and the lines' thrust. The control is the DUTY: each window the controller's next
// speed (fpv_trim::next_omega) becomes a throttle by bisection on the chain's own steady map (rotor_omega_for_duty), so the plant the controller sees includes the chain's spin-up lag,
// the film's own. The share is (the lines' thrust + the frame's air force, upward) over the weight. It prints every window, the outcome, the device memory in use sampled each window
// (its peak is the run's measured VRAM, for the next ticket's --vram-gb) and the wall time, and writes the record flow_movie's --hover-trim reads.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include "analysis/detail/hover.hpp"
#include "analysis/live_run.hpp"
#include "compute/backend.hpp"
#include "compute/vulkan/context.hpp"
#include "fpv_trim.hpp"
#include "gpu_skip.hpp"
#include "hover_trim_driver.hpp"
#include "physics/airflow/fluid_step.hpp"
#include "spike/airflow/live_fluid.hpp"
#include "vehicles/propulsion_steady.hpp"

namespace spade::testing::hover_trim {

namespace an = spade::analysis;
namespace af = spade::physics::airflow;
namespace ag = spade::airflow_gpu;
namespace ft = spade::test::fpv_trim;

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
[[nodiscard]] inline an::LiveFluidMaker observed_maker(spade::compute::VulkanContext& ctx, ObservedFluid*& seen) {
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


// What one run needs besides its case: where it writes, the solve it runs at, and the words the record carries.
struct RunOptions {
    const char* label = "trim";   // the printed prefix: "[ <label> ] ..."
    std::string out_path;         // every line, written as it is said
    std::string record_path;      // empty: no record; else the record flow_movie's --hover-trim reads (needs ticket, sha, date)
    std::string ticket;
    std::string sha;
    std::string date;
    std::string note;             // the record's '#' lines
    uint32_t cg_floor = 8;        // the CG's floor the run solves at (8 is the engine's own)
    bool hover_start = false;     // the rotors start at the speed the first controls command, as the film's --hover-start does
    double cell_mm = 0.0;         // the film's cell and step, written into the record
    uint32_t step_us = 0;
    std::string drone;            // the record's drone id
    std::string lines_hash;       // flow_movie::lines_hash of the prop file's text
};

// The run. `resolved`, `model`, `lines` and `hover_throttle` are the case's. gtest ASSERTs inside: call it as the whole body of a test.
inline void run_hover_trim(an::ResolvedCase resolved, const vehicles::ModelType& model, const an::LiveLines& lines, float hover_throttle, const RunOptions& opt) {
    ASSERT_GE(opt.cg_floor, 1u);
    resolved.solids_cg_floor = opt.cg_floor == 8u ? 0u : opt.cg_floor;  // 0 is the engine's 8 to the bit, as the film's plan leaves it
    const an::AnalysisCase& spec = resolved.spec;
    ASSERT_TRUE(model.propulsion.has_value());
    const auto& chain = *model.propulsion;
    const double idle = static_cast<double>(spec.power.idle.value_or(an::kDefaultIdleDuty));
    const double soc = static_cast<double>(spec.power.state_of_charge.value_or(an::kDefaultStateOfCharge));
    const double density = static_cast<double>(spec.fluid.density);
    const double weight = an::detail::world_weight(model);
    ASSERT_GT(weight, 0.0);

    const auto omega_of_duty = [&](double duty) {
        const auto cmd = vehicles::rotor_omega_for_duty(chain, duty, density, soc);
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

    auto ctx = compute::VulkanContext::create(compute::BackendDesc{.kind = compute::BackendKind::vulkan});
    ASSERT_TRUE(ctx.has_value()) << ctx.error().context;
    const double baseline_mib = static_cast<double>((*ctx)->memory_budget().usage) / (1024.0 * 1024.0);
    // start at the showcase trim's speed (the chain's hover for the weight over the rotor count, no frame force)
    const double omega0 = omega_of_duty(idle + (1.0 - idle) * static_cast<double>(hover_throttle));
    ASSERT_TRUE(std::isfinite(omega0));
    const an::Controls first{true, throttle_for(omega0), 0.0f, 0.0f, 0.0f};
    ObservedFluid* seen = nullptr;
    auto run = an::LiveRun::start(resolved, model, observed_maker(**ctx, seen), &lines, opt.hover_start ? &first : nullptr);
    ASSERT_TRUE(run.has_value()) << run.error().context;
    ASSERT_NE(seen, nullptr);

    std::ofstream out(opt.out_path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(out.good()) << "cannot write the out file " << opt.out_path;
    const auto say = [&](const std::string& line) {
        std::printf("[ %s ] %s\n", opt.label, line.c_str());
        std::fflush(stdout);
        out << line << '\n';
        out.flush();  // every line on disk as it is said: a run that stops an hour in keeps its windows
    };
    char buf[512];
    std::snprintf(buf, sizeof buf,
                  "weight %.5f N; CG floor %u, start %s; gain %.2f, windows of %zu steps, floor %zu windows, cap %zu steps; device memory %.0f MiB before the run's start", weight, opt.cg_floor,
                  opt.hover_start ? "hover_start" : "rest", ft::Config{}.gain, ft::Config{}.window_steps, ft::Config{}.rule.min_windows, ft::Config{}.cap_steps, baseline_mib);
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
    if (result.outcome == ft::Outcome::settled && !opt.record_path.empty()) {  // the record the film reads, from the run's own numbers and settings
        ASSERT_TRUE(!opt.ticket.empty() && !opt.sha.empty() && !opt.date.empty()) << "a record needs its ticket, sha and date (the record names its own run)";
        const float throttle = throttle_for(result.omega);
        TrimRecord rec;
        rec.drone = opt.drone;
        rec.throttle = static_cast<double>(throttle);
        rec.duty = idle + (1.0 - idle) * static_cast<double>(throttle);
        rec.omega_t = result.omega;
        rec.share = result.windows.back().share;
        rec.steps = static_cast<uint32_t>(result.steps);
        rec.windows = static_cast<uint32_t>(result.windows.size());
        rec.cg_floor = opt.cg_floor;
        rec.hover_start = opt.hover_start;
        rec.cell_mm = opt.cell_mm;
        rec.step_us = opt.step_us;
        rec.lines_hash = opt.lines_hash;
        rec.ticket = opt.ticket;
        rec.sha = opt.sha;
        rec.date = opt.date;
        rec.note = opt.note;
        std::ofstream rec_out(opt.record_path, std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(rec_out.good()) << "cannot write the record " << opt.record_path;
        rec_out << trim_record_text(rec);
        say("record written to " + opt.record_path);
    }
    std::snprintf(buf, sizeof buf, "device memory in use: baseline %.0f MiB, peak over the windows %.0f MiB (%.3f GiB); wall %.0f s", baseline_mib, device_peak,
                  device_peak / 1024.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    say(buf);
    EXPECT_NE(result.outcome, ft::Outcome::refused) << "the plant gave a non-finite share";
}

}  // namespace spade::testing::hover_trim
