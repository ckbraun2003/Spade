// test_spawn_overrides.cpp -- K2 slice 1: vehicles::validate_vehicle_spawn_overrides, the pure check of the spawn-time motor
// overrides (vehicles/spawn_overrides.hpp). Every refusal is by name: Code::invalid_argument, context "spawn override <field>: ...".
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include <glm/vec3.hpp>

#include "core/error.hpp"
#include "vehicles/model_type.hpp"
#include "vehicles/quadrotor.hpp"
#include "vehicles/spawn_overrides.hpp"

namespace {

using spade::vehicles::VehicleSpawnOverrides;
using spade::vehicles::validate_vehicle_spawn_overrides;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// The refusal's field name: the text between "spawn override " and the first ":", or "" when the result is not a refusal of that form.
[[nodiscard]] std::string RefusedField(const spade::Result<void>& r) {
    if (r) return "";
    if (r.error().code != spade::Code::invalid_argument) return "wrong code";
    static const std::string kPrefix = "spawn override ";
    const std::string& c = r.error().context;
    if (c.rfind(kPrefix, 0) != 0) return "no prefix: " + c;
    const std::size_t colon = c.find(':', kPrefix.size());
    return colon == std::string::npos ? "no colon: " + c : c.substr(kPrefix.size(), colon - kPrefix.size());
}

[[nodiscard]] spade::vehicles::ModelType Quad(spade::vehicles::QuadrotorParams params) {
    params.name = "ovr_quad";
    params.param_schema_id = 7;
    params.visual_ref = "meshes/ovr_quad";
    params.mass = 1.0f;
    params.inertia_diag = glm::vec3(0.01f, 0.02f, 0.01f);
    params.arm_length = 0.2f;
    params.rotor_height = 0.0f;
    params.proxy_radius = 0.18f;
    for (auto& rotor : params.rotors) {
        rotor.radius = 0.1f;
        rotor.thrust_coeff = 1.0e-5f;
        rotor.torque_coeff = 1.0e-7f;
    }
    params.imu.rate_divider = 1;
    const auto model = spade::vehicles::make_quadrotor(params);
    EXPECT_TRUE(model.has_value());
    return *model;
}

[[nodiscard]] spade::vehicles::ModelType LaggedComponentwiseQuad(float tau) {
    spade::vehicles::QuadrotorParams p;
    for (auto& rotor : p.rotors) rotor.tau = tau;
    p.drag.mode = spade::physics::drag_mode::componentwise;
    p.drag.coeffs = glm::vec3(0.03f, 0.03f, 0.03f);
    return Quad(p);
}

}  // namespace

TEST(SpawnOverrides, NothingSetIsAccepted) {
    EXPECT_TRUE(validate_vehicle_spawn_overrides(VehicleSpawnOverrides{}).has_value());
    const auto model = LaggedComponentwiseQuad(0.02f);
    EXPECT_TRUE(validate_vehicle_spawn_overrides(VehicleSpawnOverrides{}, &model).has_value());
}

TEST(SpawnOverrides, EveryFieldAtItsLimitsIsAccepted) {
    VehicleSpawnOverrides o;
    o.command_delay_ticks = 0u;
    o.tau_up = 0.0f;
    o.tau_down = 0.0f;
    o.drag_coeffs = glm::vec3(0.0f);
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o).has_value());
    o.command_delay_ticks = spade::vehicles::kMaxCommandDelayTicks;
    o.tau_up = spade::vehicles::kMaxRotorTauS;
    o.tau_down = spade::vehicles::kMaxRotorTauS;
    o.drag_coeffs = glm::vec3(1000.0f);
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o).has_value());
}

TEST(SpawnOverrides, ADelayBeyondTheRingIsRefusedByName) {
    VehicleSpawnOverrides o;
    o.command_delay_ticks = spade::vehicles::kMaxCommandDelayTicks + 1u;
    EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(o)), "command_delay_ticks");
}

TEST(SpawnOverrides, ATimeConstantOutsideZeroToTenSecondsOrNotFiniteIsRefusedByName) {
    for (const float bad : {-0.001f, 10.001f, kNaN, kInf, -kInf}) {
        VehicleSpawnOverrides up;
        up.tau_up = bad;
        EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(up)), "tau_up") << bad;
        VehicleSpawnOverrides down;
        down.tau_up = 0.02f;
        down.tau_down = bad;
        EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(down)), "tau_down") << bad;
    }
}

TEST(SpawnOverrides, AFallConstantNeedsARiseConstant) {
    VehicleSpawnOverrides o;
    o.tau_up = 0.0f;
    o.tau_down = 0.01f;
    EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(o)), "tau_down");  // explicit pair: no model needed
    o.tau_up = 0.02f;
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o).has_value());
}

TEST(SpawnOverrides, AFallConstantWithNoExplicitRiseChecksTheModelsRotorTau) {
    VehicleSpawnOverrides o;
    o.tau_down = 0.01f;
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o).has_value());  // no model: nothing to check it against
    const auto lagged = LaggedComponentwiseQuad(0.02f);
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o, &lagged).has_value());
    const auto lagless = LaggedComponentwiseQuad(0.0f);
    EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(o, &lagless)), "tau_down");
}

TEST(SpawnOverrides, DragCoefficientsMustBeFiniteAndNotNegative) {
    for (const float bad : {-0.001f, kNaN, kInf}) {
        for (int axis = 0; axis < 3; ++axis) {
            VehicleSpawnOverrides o;
            glm::vec3 c(0.03f);
            c[axis] = bad;
            o.drag_coeffs = c;
            EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(o)), "drag_coeffs") << "axis " << axis << " value " << bad;
        }
    }
}

TEST(SpawnOverrides, DragCoefficientsNeedAComponentwiseSingleDragBodyModel) {
    VehicleSpawnOverrides o;
    o.drag_coeffs = glm::vec3(0.03f);
    const auto componentwise = LaggedComponentwiseQuad(0.02f);
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o, &componentwise).has_value());

    spade::vehicles::QuadrotorParams quadratic;
    quadratic.drag.mode = spade::physics::drag_mode::quadratic;
    quadratic.drag.area = 0.02f;
    quadratic.drag.coeffs = glm::vec3(0.9f, 0.0f, 0.0f);
    const auto q = Quad(quadratic);
    EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(o, &q)), "drag_coeffs");

    auto two = componentwise;
    two.drag_bodies.push_back(two.drag_bodies.front());
    EXPECT_EQ(RefusedField(validate_vehicle_spawn_overrides(o, &two)), "drag_coeffs");
}
