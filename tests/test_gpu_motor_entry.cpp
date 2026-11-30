// test_gpu_motor_entry.cpp -- the manual-flight slice on the device (bar M7). The motor entry (set_motor_commands, set_armed) is host-side and
// writes omega_cmd only, so a Vulkan world must give the same shaft speeds as the CPU world: the same THROTTLE script, armed, with a stretch at
// throttle 0 (the idle floor) and one above 1 (saturation), one tick per command, 100 ticks, then the rotor speeds compared inside the lag rows'
// own band (parity.hpp's kRotorOmega = kFloor: abs 5e-10, rel 5e-7). No band is added for this slice. A delay above 0 stays refused (1a's test).
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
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

using spade::vehicles::MotorCommandKind;
using spade::vehicles::QuadrotorParams;
using spade::vehicles::kQuadrotorRotorCount;

[[nodiscard]] QuadrotorParams FlightParams() {
    QuadrotorParams params;
    params.name = "gpu_flight_quad";
    params.param_schema_id = 7;
    params.visual_ref = "meshes/gpu_flight_quad";
    params.mass = 1.0f;
    params.inertia_diag = glm::vec3(0.01f, 0.02f, 0.01f);
    params.arm_length = 0.2f;
    params.proxy_radius = 0.18f;
    for (auto& rotor : params.rotors) {
        rotor.tau = 0.02f;
        rotor.radius = 0.1f;
        rotor.thrust_coeff = 1.0e-5f;
        rotor.torque_coeff = 1.0e-7f;
        rotor.idle_thrust_n = 0.17f;
        rotor.omega_max = 1032.0f;
    }
    params.throttle_table = {{0.0f, 0.0f}, {0.5f, 2.0f}, {1.0f, 8.0f}};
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

[[nodiscard]] std::vector<float> RotorOmegas(const spade::Simulation& sim) {
    std::vector<float> out;
    sim.arenas().registry().for_each_array([&](const spade::RegisteredArray& array) {
        if (array.name != "rotors") return;
        for (std::size_t i = 0; i < kQuadrotorRotorCount && (i + 1) * sizeof(spade::vehicles::RotorRow) <= array.byte_size(); ++i) {
            float w = 0.0f;
            std::memcpy(&w, array.data + i * sizeof(spade::vehicles::RotorRow) + offsetof(spade::vehicles::RotorRow, omega), sizeof(float));
            out.push_back(w);
        }
    });
    return out;
}

// The shaft speeds of the four rotors after 100 ticks of the script, and after tick 59 (the end of the throttle-0 stretch).
[[nodiscard]] std::vector<float> RunScript(spade::compute::BackendKind kind) {
    std::vector<float> seen;
    auto sim = spade::Simulation::create(OneVoidWorld(), 1'000'000, 1, spade::compute::BackendDesc{.kind = kind});
    EXPECT_TRUE(sim.has_value()) << (sim ? "" : sim.error().context);
    if (!sim) return seen;
    const auto model = spade::vehicles::make_quadrotor(FlightParams());
    EXPECT_TRUE(model.has_value()) << (model ? "" : model.error().context);
    const auto id = sim->register_model(*model);
    EXPECT_TRUE(id.has_value());
    if (!model || !id) return seen;
    spade::VehicleSpawn where;
    where.pos = glm::vec3(0.0f, 50.0f, 0.0f);
    const auto vehicle = sim->spawn(0, *id, where);
    EXPECT_TRUE(vehicle.has_value());
    if (!vehicle) return seen;
    EXPECT_TRUE(sim->flush_structural().has_value());
    EXPECT_TRUE(sim->set_armed(*vehicle, true).has_value());
    for (int k = 0; k < 100; ++k) {
        float t[kQuadrotorRotorCount];
        for (std::size_t i = 0; i < kQuadrotorRotorCount; ++i) {
            const float base = 0.5f + 0.45f * std::sin(0.13f * static_cast<float>(k) + static_cast<float>(i));
            t[i] = (k >= 40 && k < 60) ? 0.0f : (k >= 80 ? 1.5f : base);  // idle stretch, then saturation, else a wave
        }
        EXPECT_TRUE(sim->set_motor_commands(*vehicle, MotorCommandKind::throttle, t).has_value());
        EXPECT_TRUE(sim->step(1).has_value());
        if (k == 59 || k == 99) {
            const std::vector<float> w = RotorOmegas(*sim);
            seen.insert(seen.end(), w.begin(), w.end());
        }
    }
    return seen;
}

}  // namespace

TEST(GpuMotorEntry, TheSameThrottleScriptGivesTheSameShaftSpeedsOnTheDeviceAsOnTheHost) {
    if (const auto why = spade::testing::vulkan_skip_reason()) GTEST_SKIP() << *why;
    const std::vector<float> cpu = RunScript(spade::compute::BackendKind::cpu);
    const std::vector<float> gpu = RunScript(spade::compute::BackendKind::vulkan);
    ASSERT_EQ(cpu.size(), 2u * kQuadrotorRotorCount);
    ASSERT_EQ(gpu.size(), cpu.size());
    for (std::size_t k = 0; k < cpu.size(); ++k) {
        const double band = 5.0e-10 + 5.0e-7 * std::fabs(static_cast<double>(cpu[k]));
        EXPECT_NEAR(gpu[k], cpu[k], band) << "sample " << k;
    }
    // the script really exercised the entry: at the end of the throttle-0 stretch an armed rotor is still at or above the idle floor (it decays toward
    // it from above, never below), and after the saturated stretch it has risen.
    const double idle = std::sqrt(0.17 / 1.0e-5);
    for (std::size_t i = 0; i < kQuadrotorRotorCount; ++i) {
        EXPECT_GE(cpu[i], idle * (1.0 - 1.0e-5)) << "rotor " << i;
        EXPECT_GT(cpu[kQuadrotorRotorCount + i], cpu[i]) << "rotor " << i;
    }
}
