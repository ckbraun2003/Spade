// test_imu_interval_x500.cpp -- the IMU interval mean on the PX4 dry runs' plant: the X500 with its rotor lag, its tilted mount and its lever arm.
//
// tests/test_imu_hover.cpp is the STEADY HOVER check (a quad held in trim: the emitted mean equals the true mean to 1e-6). This is NOT a hover. A free X500 cannot
// hold one without an attitude controller: its centre of mass sits 4 mm off the thrust axis and the rotors' inflow factor falls as it sinks, so commanded at the
// quarter-weight speed (the kit's k_T gives 567 rad/s; 5450 rpm is 571) it tumbles and sinks: the run starts near g, its mean specific force over the 2 s is 7.1 m/s^2 and the last sample's is 0.55 (both printed).
// What it IS: a moving flight on the real plant, with every part of the sensor path the kit has (tools/flow_movie/data/x500/x500.model.yaml: four rotors with their
// time constants, the kit's mass and inertia, the IMU mount tilted 5.4 degrees, the mount's lever arm). The model's own IMU is at rate_divider 1, where a sample
// is the substep's own value and the mean changes nothing, so the test sets the mount to rate_divider 8, the divider where an impact or a ripple can alias.
//
// ONE RUN GIVES BOTH NUMBERS, BEFORE AND AFTER. Every substep's true mount-frame specific force is recorded from BodyState (exactly what the IMU pass reads: the
// substep-start specific force plus the lever-arm term, rotated by the mount). The emitted sample of an interval is compared with (1) the true mean of that
// interval, which the interval mean must equal (the AFTER), and (2) the value at the interval's closing substep, which is what the code emitted BEFORE the change
// (it read BodyState::specific_force at the emit substep). The difference between the two over the run is the error the old rule had on a signal that changes
// across the interval (here by the sinking and the tumble); at a steady hover the two coincide, which is test_imu_hover.cpp's claim.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "compute/backend.hpp"
#include "core/error.hpp"
#include "core/rng.hpp"
#include "scene/compose.hpp"
#include "scene/model_file.hpp"
#include "scene/scene_file.hpp"
#include "sensors/imu.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "vehicles/model_type.hpp"
#include "world/builder.hpp"
#include "world/world_file.hpp"

namespace {

namespace sc = spade::scene;

constexpr uint64_t kDtNs = 500'000;
constexpr uint32_t kDivider = 8;
constexpr int kSteps = 4000;  // 2 s
constexpr float kG = 9.80665f;

TEST(ImuIntervalX500, TheEmittedSampleIsTheIntervalMeanOnTheKitsPlant) {
    const std::filesystem::path file = std::filesystem::path(SPADE_REPO_DIR) / "tools" / "flow_movie" / "data" / "x500" / "x500.model.yaml";
    spade::Result<sc::ModelFile> loaded = sc::load_model_file(file);
    ASSERT_TRUE(loaded.has_value()) << loaded.error().context;
    ASSERT_FALSE(loaded->model.imu_mounts.empty());
    loaded->model.imu_mounts[0].rate_divider = kDivider;
    const glm::vec3 mount_pos = loaded->model.imu_mounts[0].mount_pos;
    const glm::quat to_body = loaded->model.imu_mounts[0].mount_orient;  // mount -> body
    const glm::quat to_mount = glm::conjugate(to_body);

    spade::Environment env;
    env.gravity = glm::vec3(0.0f, -kG, 0.0f);
    env.wind = glm::vec3(0.0f);
    env.air_density = 1.225f;
    const spade::Result<spade::WorldDesc> world = spade::WorldBuilder{}.name("air").environment(env).capacities(spade::Capacities{1, 1, 1, 1}).build();
    ASSERT_TRUE(world.has_value()) << world.error().context;

    // The speed that holds a quarter of the weight: the kit's notes put it at about 5450 rpm.
    const float hover_omega = 5450.0f * 2.0f * 3.14159265f / 60.0f;
    sc::SceneDesc scene;
    scene.name = "x500_hover";
    scene.world.file = "air.world.yaml";
    scene.world.hash = sc::world_hash(*world).value();
    scene.models.push_back(loaded->model);
    sc::SceneVehicle vehicle;
    vehicle.name = "drone";
    vehicle.model = loaded->model.name;
    vehicle.start.pos = glm::vec3(0.0f, 50.0f, 0.0f);
    vehicle.start.orient = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    vehicle.start.rotor_omega = hover_omega;
    scene.vehicles.push_back(vehicle);
    const spade::Result<sc::ComposedScene> composed = sc::compose(scene, *world);
    ASSERT_TRUE(composed.has_value()) << composed.error().context;

    spade::WorldInstanceDesc instance;
    instance.seed = 11;
    instance.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
    spade::Result<sc::SceneRun> run = sc::instantiate(*composed, instance, kDtNs, 1, spade::compute::BackendDesc{.kind = spade::compute::BackendKind::cpu});
    ASSERT_TRUE(run.has_value()) << run.error().context;
    ASSERT_GT(run->vehicles[0].imu_count, 0u);

    const float cmd[4] = {hover_omega, hover_omega, hover_omega, hover_omega};
    ASSERT_TRUE(run->sim.set_rotor_commands(run->vehicles[0], cmd).has_value());

    std::vector<glm::vec3> truth;  // per substep, mount frame
    std::vector<spade::sensors::ImuSample> emitted;
    std::vector<spade::sensors::ImuSample> buffer(spade::sensors::kRingDepth);
    spade::sensors::SampleIndex since = 0;
    for (int k = 0; k < kSteps; ++k) {
        ASSERT_TRUE(run->sim.step(1).has_value());
        const auto state = run->sim.body(run->vehicles[0].body);
        ASSERT_TRUE(state.has_value());
        const glm::vec3 omega = (*state)->omega_body;
        const glm::vec3 centripetal = glm::cross(omega, glm::cross(omega, mount_pos));
        truth.push_back(to_mount * ((*state)->specific_force + centripetal));
        const auto poll = run->sim.poll_imu(run->vehicles[0].imu_sensors[0], since, buffer);
        ASSERT_TRUE(poll.has_value());
        since = poll->next_since;
        for (const auto& s : poll->samples) emitted.push_back(s);
    }
    ASSERT_EQ(emitted.size(), static_cast<std::size_t>(kSteps) / kDivider);

    double new_max = 0.0, old_max = 0.0, new_sum = 0.0, old_sum = 0.0;
    glm::dvec3 new_bias(0.0), old_bias(0.0);
    for (std::size_t k = 0; k < emitted.size(); ++k) {
        glm::dvec3 mean(0.0);
        for (std::size_t i = 0; i < kDivider; ++i) mean += glm::dvec3(truth[k * kDivider + i]);
        mean /= static_cast<double>(kDivider);
        const glm::dvec3 after = glm::dvec3(emitted[k].accel) - mean;                                  // the interval mean's error
        const glm::dvec3 before = glm::dvec3(truth[k * kDivider + kDivider - 1]) - mean;               // the old rule's error
        new_max = std::max(new_max, glm::length(after));
        old_max = std::max(old_max, glm::length(before));
        new_sum += glm::length(after);
        old_sum += glm::length(before);
        new_bias += after;
        old_bias += before;
    }
    const double n = static_cast<double>(emitted.size());
    new_bias /= n;
    old_bias /= n;
    const glm::vec3 last = truth.back();
    double sf_sum = 0.0;
    for (const glm::vec3& t : truth) sf_sum += glm::length(t);
    std::printf("[ImuIntervalX500] divider %u, %zu samples over %.1f s, true specific force at the end (mount frame) = (%.4f, %.4f, %.4f) m/s^2, mean magnitude over the run %.3f (a hover holds g = 9.807: this run does NOT hover)\n"
                "[ImuIntervalX500] BEFORE (the closing substep's value): per-sample error mean %.3e max %.3e m/s^2; mean error over the run (%.3e, %.3e, %.3e), magnitude %.3e\n"
                "[ImuIntervalX500] AFTER  (the interval mean):           per-sample error mean %.3e max %.3e m/s^2; mean error over the run (%.3e, %.3e, %.3e), magnitude %.3e\n",
                kDivider, emitted.size(), kSteps * 0.5e-3, last.x, last.y, last.z, sf_sum / static_cast<double>(truth.size()), old_sum / n, old_max, old_bias.x, old_bias.y, old_bias.z, glm::length(old_bias),
                new_sum / n, new_max, new_bias.x, new_bias.y, new_bias.z, glm::length(new_bias));
    EXPECT_LT(new_max, 1.0e-3) << "an emitted sample is not the mean of the substeps it stands for";
    EXPECT_LT(glm::length(new_bias), 1.0e-4) << "the interval mean leaves a bias at hover";
}

}  // namespace
