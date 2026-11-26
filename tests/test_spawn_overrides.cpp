// test_spawn_overrides.cpp -- K2 slice 1: vehicles::validate_vehicle_spawn_overrides, the pure check of the spawn-time motor
// overrides (vehicles/spawn_overrides.hpp). Every refusal is by name: Code::invalid_argument, context "spawn override <field>: ...".
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <glm/vec3.hpp>

#include "core/error.hpp"
#include "physics/forces.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "vehicles/model_type.hpp"
#include "vehicles/quadrotor.hpp"
#include "vehicles/rotor.hpp"
#include "vehicles/spawn_overrides.hpp"
#include "world/builder.hpp"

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
    o.command_delay_ticks = 0u;  // the delay ring is not built yet (slice 1b): only 0 is accepted, see the test below
    o.tau_up = spade::vehicles::kMaxRotorTauS;
    o.tau_down = spade::vehicles::kMaxRotorTauS;
    o.drag_coeffs = glm::vec3(1000.0f);
    EXPECT_TRUE(validate_vehicle_spawn_overrides(o).has_value());
}

// SLICE 1a: the delay ring does not exist yet, so a delay above 0 is refused by name rather than accepted and ignored. Unset and 0 are accepted.
// Slice 1b builds the ring and turns this into the ring's own bound (kMaxCommandDelayTicks).
TEST(SpawnOverrides, ADelayAboveZeroIsRefusedByNameUntilTheRingLands) {
    for (const uint32_t ticks : {1u, 10u, spade::vehicles::kMaxCommandDelayTicks}) {
        VehicleSpawnOverrides o;
        o.command_delay_ticks = ticks;
        const auto r = validate_vehicle_spawn_overrides(o);
        EXPECT_EQ(RefusedField(r), "command_delay_ticks") << ticks;
        if (!r) {
            EXPECT_NE(r.error().context.find("not supported until the delay ring lands"), std::string::npos) << r.error().context;
        }
    }
    VehicleSpawnOverrides zero;
    zero.command_delay_ticks = 0u;
    EXPECT_TRUE(validate_vehicle_spawn_overrides(zero).has_value());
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

// ---------------------------------------------------------------------------
// Simulation::spawn applies the overrides (K2 slice 1). One world, room for several vehicles; the rows are read back through the registry walk.
// ---------------------------------------------------------------------------
namespace {

[[nodiscard]] spade::Simulation SpawnSim() {
    spade::Environment env;
    env.gravity = glm::vec3(0.0f, -9.80665f, 0.0f);
    spade::Capacities caps;
    caps.bodies = 8;
    caps.force_elements = 64;
    caps.sensors = 8;
    caps.contacts = 1;
    const auto world = spade::WorldBuilder().name("void").environment(env).capacities(caps).build();
    EXPECT_TRUE(world.has_value());
    spade::WorldInstanceDesc instance;
    instance.world = *world;
    instance.seed = 0x0DAD4070ULL;
    instance.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
    instance.contacts.proxy_radius = 0.1f;
    instance.grid.cell_size = 0.5f;
    auto sim = spade::Simulation::create(spade::WorldSetDesc{{instance}}, 1'000'000, 1);
    EXPECT_TRUE(sim.has_value());
    return std::move(*sim);
}

template <class Row>
[[nodiscard]] std::vector<Row> Rows(const spade::Simulation& sim, const char* array_name, std::size_t count) {
    std::vector<Row> rows;
    sim.arenas().registry().for_each_array([&](const spade::RegisteredArray& array) {
        if (array.name != array_name || array.byte_size() < count * sizeof(Row)) return;
        rows.resize(count);
        std::memcpy(rows.data(), array.data, count * sizeof(Row));
    });
    return rows;
}

// Spawns the model once with `overrides` and returns the four rotor rows and the drag row as raw bytes.
struct Spawned {
    spade::Result<spade::VehicleRef> vehicle = std::unexpected(spade::Error{spade::Code::internal, "not spawned"});
    std::vector<spade::vehicles::RotorRow> rotors;
    std::vector<spade::physics::DragBodyRow> drags;
};

[[nodiscard]] Spawned SpawnWith(const spade::vehicles::ModelType& model, const VehicleSpawnOverrides& overrides) {
    Spawned out;
    spade::Simulation sim = SpawnSim();
    const auto id = sim.register_model(model);
    EXPECT_TRUE(id.has_value());
    if (!id) return out;
    spade::VehicleSpawn where;
    where.pos = glm::vec3(0.0f, 50.0f, 0.0f);
    where.rotor_omega = 100.0f;
    where.overrides = overrides;
    out.vehicle = sim.spawn(0, *id, where);
    if (!out.vehicle) return out;
    EXPECT_TRUE(sim.flush_structural().has_value());
    out.rotors = Rows<spade::vehicles::RotorRow>(sim, "rotors", 4);
    out.drags = Rows<spade::physics::DragBodyRow>(sim, "drag_bodies", 1);
    return out;
}

}  // namespace

TEST(SpawnOverridesSpawn, UnsetIsBitIdenticalToTheModelsOwnValuesWrittenOut) {
    const auto model = LaggedComponentwiseQuad(0.02f);  // rotor tau 0.02, tau_down 0, drag coeffs 0.03 on each axis
    const Spawned plain = SpawnWith(model, VehicleSpawnOverrides{});
    ASSERT_TRUE(plain.vehicle.has_value());
    VehicleSpawnOverrides same;
    same.tau_up = 0.02f;
    same.tau_down = 0.0f;
    same.drag_coeffs = glm::vec3(0.03f, 0.03f, 0.03f);
    const Spawned stated = SpawnWith(model, same);
    ASSERT_TRUE(stated.vehicle.has_value());
    ASSERT_EQ(plain.rotors.size(), 4u);
    ASSERT_EQ(stated.rotors.size(), 4u);
    EXPECT_EQ(std::memcmp(plain.rotors.data(), stated.rotors.data(), 4 * sizeof(spade::vehicles::RotorRow)), 0);
    ASSERT_EQ(plain.drags.size(), 1u);
    ASSERT_EQ(stated.drags.size(), 1u);
    EXPECT_EQ(std::memcmp(plain.drags.data(), stated.drags.data(), sizeof(spade::physics::DragBodyRow)), 0);
}

TEST(SpawnOverridesSpawn, TheTimeConstantsReachEveryRotorRow) {
    const auto model = LaggedComponentwiseQuad(0.02f);
    VehicleSpawnOverrides o;
    o.tau_up = 0.03f;
    o.tau_down = 0.06f;
    const Spawned s = SpawnWith(model, o);
    ASSERT_TRUE(s.vehicle.has_value()) << (s.vehicle ? "" : s.vehicle.error().context);
    ASSERT_EQ(s.rotors.size(), 4u);
    for (const auto& row : s.rotors) {
        EXPECT_EQ(row.tau, 0.03f);
        EXPECT_EQ(row.tau_down, 0.06f);
    }
}

TEST(SpawnOverridesSpawn, TheDragCoefficientsReachTheDragRow) {
    const auto model = LaggedComponentwiseQuad(0.02f);
    VehicleSpawnOverrides o;
    o.drag_coeffs = glm::vec3(0.1f, 0.2f, 0.3f);
    const Spawned s = SpawnWith(model, o);
    ASSERT_TRUE(s.vehicle.has_value()) << (s.vehicle ? "" : s.vehicle.error().context);
    ASSERT_EQ(s.drags.size(), 1u);
    EXPECT_EQ(s.drags[0].coeffs, glm::vec3(0.1f, 0.2f, 0.3f));
    EXPECT_EQ(s.drags[0].mode, spade::physics::drag_mode::componentwise);
}

TEST(SpawnOverridesSpawn, ABadOverrideIsRefusedByNameAndNothingIsReserved) {
    const auto model = LaggedComponentwiseQuad(0.02f);
    spade::Simulation sim = SpawnSim();
    const auto id = sim.register_model(model);
    ASSERT_TRUE(id.has_value());
    spade::VehicleSpawn bad;
    bad.overrides.tau_up = 11.0f;
    const auto refused = sim.spawn(0, *id, bad);
    EXPECT_EQ(RefusedField(refused.has_value() ? spade::Result<void>{} : spade::Result<void>(std::unexpected(refused.error()))), "tau_up");
    spade::VehicleSpawn bad_drag;
    bad_drag.overrides.drag_coeffs = glm::vec3(-1.0f, 0.0f, 0.0f);
    const auto refused_drag = sim.spawn(0, *id, bad_drag);
    EXPECT_FALSE(refused_drag.has_value());
    // nothing reserved: eight vehicles' worth of room is still all there (the world holds 8 bodies)
    for (int i = 0; i < 8; ++i) {
        EXPECT_TRUE(sim.spawn(0, *id, spade::VehicleSpawn{}).has_value()) << "vehicle " << i;
    }
}
