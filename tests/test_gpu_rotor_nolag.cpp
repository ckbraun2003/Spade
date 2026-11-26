// test_gpu_rotor_nolag.cpp -- K2 slice 1 on the device. A rotor with no lag (tau <= 0) takes its command EXACTLY: the host pass assigns
// omega = omega_cmd (vehicles/rotor.cpp), and rotors.slang must do the same, because `w + (cmd - w) * 1` is not cmd in float (from 3 to
// 1e-8 it gives 0). One vehicle, four tau-0 rotors, one world; a command script 1e-5, 2500.7, 400.1, 1000 from a start at 3 rad/s, one
// step each; after each step the shaft speed read from the registry equals the command bit for bit on the host AND on the device, so
// the band is 0 and the two legs are identical. The host half is test_rotor.cpp (RotorNoLag.*). quad_hover, the corpus scenario with
// rotors, has tau > 0 and stays VERBATIM: it proves a lagged rotor's bits do not move; this file proves the tau-0 kernel branch.
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <iterator>
#include <utility>
#include <vector>

#include <glm/vec3.hpp>

#include "compute/backend.hpp"
#include "gpu_skip.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "vehicles/model_type.hpp"
#include "vehicles/quadrotor.hpp"
#include "vehicles/rotor.hpp"
#include "world/builder.hpp"

namespace {

using spade::vehicles::QuadrotorParams;
using spade::vehicles::RotorParams;
using spade::vehicles::kQuadrotorRotorCount;

[[nodiscard]] QuadrotorParams LagQuad(float tau) {
    QuadrotorParams params;
    params.name = "nolag_quad";
    params.param_schema_id = 7;
    params.visual_ref = "meshes/nolag_quad";
    params.mass = 1.0f;
    params.inertia_diag = glm::vec3(0.01f, 0.02f, 0.01f);
    params.arm_length = 0.2f;
    params.rotor_height = 0.0f;
    params.proxy_radius = 0.18f;
    for (std::size_t i = 0; i < kQuadrotorRotorCount; ++i) {
        RotorParams& rotor = params.rotors[i];
        rotor.tau = tau;  // 0: NO LAG, the point of the first two tests
        rotor.radius = 0.1f;
        rotor.thrust_coeff = 1.0e-5f;
        rotor.torque_coeff = 1.0e-7f;
    }
    params.drag.mode = spade::physics::drag_mode::quadratic;
    params.drag.area = 0.02f;
    params.drag.coeffs = glm::vec3(0.0f);
    params.imu.rate_divider = 1;
    return params;
}

[[nodiscard]] spade::WorldSetDesc OneVoidWorld() {
    spade::Environment env;
    env.gravity = glm::vec3(0.0f, -9.80665f, 0.0f);
    spade::Capacities caps;
    caps.bodies = 4;
    caps.force_elements = 8;
    caps.sensors = 2;
    caps.contacts = 1;
    const auto world = spade::WorldBuilder().name("void").environment(env).capacities(caps).build();
    EXPECT_TRUE(world.has_value());
    spade::WorldInstanceDesc instance;
    instance.world = *world;
    instance.seed = 0x0DAD4070ULL;
    instance.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
    instance.contacts.proxy_radius = 0.1f;
    instance.grid.cell_size = 0.5f;
    return spade::WorldSetDesc{{instance}};
}

// The shaft speed of rotor row `index`, read through the registry walk (the same read test_gpu_parity.cpp uses: no new accessor).
[[nodiscard]] float RotorOmega(const spade::Simulation& sim, std::size_t index) {
    float omega = std::numeric_limits<float>::quiet_NaN();
    sim.arenas().registry().for_each_array([&](const spade::RegisteredArray& array) {
        if (array.name != "rotors" || array.byte_size() < (index + 1) * sizeof(spade::vehicles::RotorRow)) return;
        std::memcpy(&omega, array.data + index * sizeof(spade::vehicles::RotorRow) + offsetof(spade::vehicles::RotorRow, omega),
                    sizeof(float));
    });
    return omega;
}

// Runs the command script on one backend and returns the four rotors' shaft speeds after each step (script length x 4).
[[nodiscard]] std::vector<float> RunScript(spade::compute::BackendKind kind, std::span<const float> script, float tau = 0.0f,
                                           float tau_down = 0.0f, float start = 3.0f) {
    std::vector<float> seen;
    auto sim = spade::Simulation::create(OneVoidWorld(), 1'000'000, 1, spade::compute::BackendDesc{.kind = kind});
    EXPECT_TRUE(sim.has_value()) << (sim ? "" : sim.error().context);
    if (!sim) return seen;
    auto model = spade::vehicles::make_quadrotor(LagQuad(tau));
    EXPECT_TRUE(model.has_value());
    if (!model) return seen;
    for (auto& rotor : model->rotors) rotor.tau_down = tau_down;
    const auto id = sim->register_model(*model);
    EXPECT_TRUE(id.has_value());
    if (!id) return seen;
    spade::VehicleSpawn where;
    where.pos = glm::vec3(0.0f, 50.0f, 0.0f);
    where.rotor_omega = start;
    const auto vehicle = sim->spawn(0, *id, where);
    EXPECT_TRUE(vehicle.has_value());
    if (!vehicle) return seen;
    EXPECT_TRUE(sim->flush_structural().has_value());
    for (const float cmd : script) {
        const float commands[kQuadrotorRotorCount] = {cmd, cmd, cmd, cmd};
        EXPECT_TRUE(sim->set_rotor_commands(*vehicle, commands).has_value());
        EXPECT_TRUE(sim->step(1).has_value());
        for (std::size_t i = 0; i < kQuadrotorRotorCount; ++i) seen.push_back(RotorOmega(*sim, i));
    }
    return seen;
}

constexpr float kScript[] = {1e-5f, 2500.7f, 400.1f, 1000.0f};

}  // namespace

TEST(GpuRotorNoLag, TheShaftTakesTheCommandBitForBitOnTheHost) {
    const std::vector<float> cpu = RunScript(spade::compute::BackendKind::cpu, kScript);
    ASSERT_EQ(cpu.size(), 4u * std::size(kScript));
    for (std::size_t k = 0; k < std::size(kScript); ++k) {
        for (std::size_t i = 0; i < kQuadrotorRotorCount; ++i) {
            const float got = cpu[k * kQuadrotorRotorCount + i];
            EXPECT_EQ(std::memcmp(&got, &kScript[k], sizeof(float)), 0) << "host, step " << k << ", rotor " << i << ": " << got;
        }
    }
}

TEST(GpuRotorNoLag, TheShaftTakesTheCommandBitForBitOnTheDeviceAsOnTheHost) {
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    const std::vector<float> cpu = RunScript(spade::compute::BackendKind::cpu, kScript);
    const std::vector<float> gpu = RunScript(spade::compute::BackendKind::vulkan, kScript);
    ASSERT_EQ(gpu.size(), cpu.size());
    for (std::size_t k = 0; k < std::size(kScript); ++k) {
        for (std::size_t i = 0; i < kQuadrotorRotorCount; ++i) {
            const float got = gpu[k * kQuadrotorRotorCount + i];
            EXPECT_EQ(std::memcmp(&got, &kScript[k], sizeof(float)), 0) << "device, step " << k << ", rotor " << i << ": " << got;
            EXPECT_EQ(std::memcmp(&got, &cpu[k * kQuadrotorRotorCount + i], sizeof(float)), 0) << "device against host, step " << k;
        }
    }
}

// tau_down on the device (K2 slice 1): the kernel reads the fall time constant as the host pass does (a command below the shaft speed lags with
// tau_down when it is positive, else with tau). A rise to 1500, a fall to 0, a rise to 400, a fall to 200 rad/s, one step each at 1 ms, tau 12.5 ms
// up and 25 ms down. The BAND is the lag rows' own, parity.hpp's kRotorOmega = kFloor (abs 5e-10, rel 5e-7: four float ulps, the few ulps the
// exponential can differ by between the legs); the tau-0 rows above stay bit-exact.
TEST(GpuRotorNoLag, ARotorWithAFallConstantMatchesTheHostWithinTheLagRowsBand) {
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    constexpr float kLagScript[] = {1500.0f, 0.0f, 400.0f, 200.0f};
    const std::vector<float> cpu = RunScript(spade::compute::BackendKind::cpu, kLagScript, 0.0125f, 0.025f, 1000.0f);
    const std::vector<float> gpu = RunScript(spade::compute::BackendKind::vulkan, kLagScript, 0.0125f, 0.025f, 1000.0f);
    ASSERT_EQ(cpu.size(), 4u * std::size(kLagScript));
    ASSERT_EQ(gpu.size(), cpu.size());
    for (std::size_t k = 0; k < cpu.size(); ++k) {
        const double band = 5.0e-10 + 5.0e-7 * std::fabs(static_cast<double>(cpu[k]));
        EXPECT_NEAR(gpu[k], cpu[k], band) << "sample " << k;
    }
    // and the fall IS the slow one: the step down from the shaft speed after the first rise follows tau_down (25 ms), not tau (12.5 ms).
    const double after_rise = static_cast<double>(cpu[0]);
    EXPECT_NEAR(cpu[1 * kQuadrotorRotorCount], after_rise * std::exp(-0.001 / 0.025), 1e-3);
}
