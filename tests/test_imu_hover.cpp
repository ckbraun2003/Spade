// test_imu_hover.cpp -- does a steady hover alias? (the lead's and Interface's question, 2026-11-23: PX4 fused +33 mm over truth at a steady hover)
//
// A quadrotor held in hover trim for 5 s with the IMU at rate_divider 8 (one substep a step, 0.5 ms): the mean of the emitted accelerometer samples against
// the true mean specific force over the same span, from BodyState::specific_force every substep. Noise-free. If the force that feeds the IMU has a periodic
// part, one substep in eight can alias it into a nonzero mean difference; the interval mean cannot. The two numbers and their difference are printed on
// every run (so the same test reports BEFORE and AFTER the fix) and the difference is held to 1e-4 m/s^2.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <vector>

#include <glm/glm.hpp>

#include "fc_host_test_rig.hpp"
#include "sensors/imu.hpp"
#include "sim/simulation.hpp"

namespace {

TEST(ImuHover, TheMeanOfTheEmittedSamplesIsTheTrueMeanSpecificForceOverASteadyHover) {
    constexpr float kG = 9.80665f;
    constexpr uint32_t kDivider = 8;
    constexpr int kSteps = 10'000;  // 5 s at 0.5 ms
    std::optional<fc_host_test::Rig> rig = fc_host_test::make_rig(kDivider, 40, 20, fc_host_test::kDt, 1, -kG);
    ASSERT_TRUE(rig.has_value());
    ASSERT_GT(rig->vehicle.imu_count, 0u);
    const float hover_omega = std::sqrt(kG / (4.0f * 1.0e-5f));  // mass 1 kg, four rotors of thrust coefficient 1e-5
    const float cmd[4] = {hover_omega, hover_omega, hover_omega, hover_omega};
    ASSERT_TRUE(rig->sim.set_rotor_commands(rig->vehicle, cmd).has_value());

    std::vector<spade::sensors::ImuSample> buffer(spade::sensors::kRingDepth);
    spade::sensors::SampleIndex since = 0;
    double true_sum = 0.0;
    double emitted_sum = 0.0;
    int emitted = 0;
    for (int k = 0; k < kSteps; ++k) {
        ASSERT_TRUE(rig->sim.step(1).has_value());
        const auto state = rig->sim.body(rig->vehicle.body);
        ASSERT_TRUE(state.has_value());
        true_sum += static_cast<double>((*state)->specific_force.y);
        const auto poll = rig->sim.poll_imu(rig->vehicle.imu_sensors[0], since, buffer);
        ASSERT_TRUE(poll.has_value());
        since = poll->next_since;
        for (const auto& s : poll->samples) {
            emitted_sum += static_cast<double>(s.accel.y);
            ++emitted;
        }
    }
    ASSERT_EQ(emitted, kSteps / static_cast<int>(kDivider));
    const double true_mean = true_sum / kSteps;
    const double emitted_mean = emitted_sum / emitted;
    std::printf("[ImuHover] true mean specific force y = %.9f m/s^2, mean of the emitted samples = %.9f m/s^2, difference = %.3e m/s^2 (%d samples)\n", true_mean,
                emitted_mean, emitted_mean - true_mean, emitted);
    EXPECT_NEAR(emitted_mean, true_mean, 1e-4) << "the emitted samples alias the hover's force: their mean is not the true mean";
}

}  // namespace
