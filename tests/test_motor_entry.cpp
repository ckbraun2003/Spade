// test_motor_entry.cpp -- the manual-flight slice: the motor entry as MODEL DATA (throttle_table, idle_thrust_n, omega_max), then
// set_motor_commands / set_armed. Each test names the bars (tests Test/Docs' bars-1-3 section 3, M1..M9) it covers on its first line.
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <glm/vec3.hpp>

#include "core/error.hpp"
#include "sim/simulation.hpp"
#include "sim/world_set.hpp"
#include "testing/replay.hpp"
#include "vehicles/model_identity.hpp"
#include "vehicles/model_type.hpp"
#include "vehicles/quadrotor.hpp"
#include "vehicles/rotor.hpp"
#include "vehicles/spawn_overrides.hpp"
#include "vehicles/throttle_point.hpp"
#include "world/builder.hpp"

namespace {

using spade::vehicles::ModelIssue;
using spade::vehicles::ModelType;
using spade::vehicles::QuadrotorParams;
using spade::vehicles::ThrottlePoint;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

[[nodiscard]] QuadrotorParams QuadWithATable() {
    QuadrotorParams p;
    for (auto& rotor : p.rotors) {
        rotor.tau = 0.02f;
        rotor.radius = 0.1f;
        rotor.thrust_coeff = 1.0e-5f;
        rotor.torque_coeff = 1.0e-7f;
    }
    p.throttle_table = {{0.0f, 0.0f}, {0.5f, 2.0f}, {1.0f, 8.0f}};
    return p;
}

[[nodiscard]] ModelType Build(const QuadrotorParams& p) {
    auto model = spade::vehicles::make_quadrotor(p);
    EXPECT_TRUE(model.has_value()) << (model ? "" : model.error().context);
    return model ? *model : ModelType{};
}

// A model whose table is `table`, built by hand so a bad table reaches validate() rather than the builder's own refusal.
[[nodiscard]] ModelType WithTable(std::vector<ThrottlePoint> table) {
    ModelType m = Build(QuadWithATable());
    m.throttle_table = std::move(table);
    return m;
}

[[nodiscard]] bool HasIssue(const ModelType& m, ModelIssue::Element element, const char* field) {
    for (const ModelIssue& issue : m.issues()) {
        if (issue.element == element && issue.field == field) return true;
    }
    return false;
}

}  // namespace

// M1 (data half), M2: the builder copies the table and the per-rotor constants onto the model.
TEST(MotorEntryModel, MakeQuadrotorCopiesTheTableAndThePerRotorConstants) {
    QuadrotorParams p = QuadWithATable();
    for (std::size_t i = 0; i < p.rotors.size(); ++i) {
        p.rotors[i].idle_thrust_n = 0.17f + 0.01f * static_cast<float>(i);
        p.rotors[i].omega_max = 1032.0f + static_cast<float>(i);
    }
    const ModelType m = Build(p);
    ASSERT_EQ(m.throttle_table.size(), 3u);
    EXPECT_EQ(m.throttle_table[1].throttle, 0.5f);
    EXPECT_EQ(m.throttle_table[1].thrust_n, 2.0f);
    ASSERT_EQ(m.rotors.size(), 4u);
    for (std::size_t i = 0; i < m.rotors.size(); ++i) {
        EXPECT_EQ(m.rotors[i].idle_thrust_n, p.rotors[i].idle_thrust_n) << "rotor " << i;
        EXPECT_EQ(m.rotors[i].omega_max, p.rotors[i].omega_max) << "rotor " << i;
    }
}

// M2 (the control half): a valid table, idle and cap pass validate().
TEST(MotorEntryModel, AValidTableAndConstantsPassValidate) {
    QuadrotorParams p = QuadWithATable();
    p.rotors[0].idle_thrust_n = 0.17f;
    p.rotors[0].omega_max = 1032.0f;
    const ModelType m = Build(p);
    EXPECT_TRUE(m.validate().has_value());
    EXPECT_TRUE(WithTable({}).validate().has_value());                         // none is fine
    EXPECT_TRUE(WithTable({{0.3f, 4.0f}}).validate().has_value());             // one point is fine
    EXPECT_TRUE(WithTable({{0.0f, 0.0f}, {1.0f, 0.0f}}).validate().has_value());  // a flat table is fine
}

// M9 (the model's half): a table that is not strictly increasing in [0, 1] with finite, non-negative thrusts is refused, by field name.
TEST(MotorEntryModel, ABadTableIsRefusedByName) {
    const std::vector<std::vector<ThrottlePoint>> bad = {
        {{0.5f, 1.0f}, {0.5f, 2.0f}},             // equal throttles
        {{0.6f, 1.0f}, {0.4f, 2.0f}},             // decreasing
        {{-0.1f, 1.0f}, {0.5f, 2.0f}},            // below 0
        {{0.5f, 1.0f}, {1.1f, 2.0f}},             // above 1
        {{kNaN, 1.0f}},                           // NaN throttle
        {{0.0f, kInf}},                           // infinite thrust
        {{0.0f, -1.0f}},                          // negative thrust
        {{0.0f, kNaN}},                           // NaN thrust
    };
    for (std::size_t i = 0; i < bad.size(); ++i) {
        const ModelType m = WithTable(bad[i]);
        EXPECT_FALSE(m.validate().has_value()) << "table " << i;
        EXPECT_TRUE(HasIssue(m, ModelIssue::Element::model, "throttle_table")) << "table " << i;
    }
    std::vector<ThrottlePoint> too_many;
    for (std::size_t i = 0; i <= spade::vehicles::kMaxThrottlePoints; ++i) {
        too_many.push_back({static_cast<float>(i) / 64.0f, 1.0f});
    }
    const ModelType m = WithTable(too_many);
    EXPECT_FALSE(m.validate().has_value());
    EXPECT_TRUE(HasIssue(m, ModelIssue::Element::model, "throttle_table"));
}

// M4, M5 (data): idle_thrust_n and omega_max must be finite and >= 0 on every rotor.
TEST(MotorEntryModel, ABadIdleOrCapIsRefusedByNameOnItsRotor) {
    for (const float bad : {-1.0f, kNaN, kInf}) {
        ModelType m = Build(QuadWithATable());
        m.rotors[2].idle_thrust_n = bad;
        EXPECT_FALSE(m.validate().has_value()) << "idle " << bad;
        EXPECT_TRUE(HasIssue(m, ModelIssue::Element::rotor, "idle_thrust_n")) << "idle " << bad;
        ModelType n = Build(QuadWithATable());
        n.rotors[1].omega_max = bad;
        EXPECT_FALSE(n.validate().has_value()) << "cap " << bad;
        EXPECT_TRUE(HasIssue(n, ModelIssue::Element::rotor, "omega_max")) << "cap " << bad;
    }
}

// M2: nothing set folds exactly what it folded before; every new field moves the identity when set, and two different fields with the same
// value do not collide.
TEST(MotorEntryModel, TheIdentityMovesOnlyWhenTheNewFieldsAreSet) {
    QuadrotorParams none = QuadWithATable();
    none.throttle_table.clear();
    const uint64_t base = spade::vehicles::model_identity(Build(none));
    EXPECT_EQ(spade::vehicles::model_identity(Build(none)), base);  // deterministic

    QuadrotorParams with_table = none;
    with_table.throttle_table = {{0.0f, 0.0f}, {1.0f, 8.0f}};
    EXPECT_NE(spade::vehicles::model_identity(Build(with_table)), base);

    QuadrotorParams other_table = none;
    other_table.throttle_table = {{0.0f, 0.0f}, {1.0f, 9.0f}};
    EXPECT_NE(spade::vehicles::model_identity(Build(other_table)), spade::vehicles::model_identity(Build(with_table)));

    QuadrotorParams idle = none;
    idle.rotors[0].idle_thrust_n = 1.0f;
    QuadrotorParams cap = none;
    cap.rotors[0].omega_max = 1.0f;
    const uint64_t i_idle = spade::vehicles::model_identity(Build(idle));
    const uint64_t i_cap = spade::vehicles::model_identity(Build(cap));
    EXPECT_NE(i_idle, base);
    EXPECT_NE(i_cap, base);
    EXPECT_NE(i_idle, i_cap);
}

// ---------------------------------------------------------------------------
// The Simulation entries: set_armed and set_motor_commands (bars M1 M3 M4 M5 M8 M9).
// ---------------------------------------------------------------------------
namespace {

using spade::vehicles::MotorCommandKind;

constexpr float kKT = 1.0e-5f;          // k_T of the test quad, N s^2
constexpr float kIdleN = 0.17f;         // the armed idle floor's thrust
constexpr float kCap = 1032.0f;         // omega_max, rad/s

// A quad with the full motor entry: the table 0 -> 0 N, 0.5 -> 2 N, 1 -> 8 N, an idle floor and a cap on every rotor.
[[nodiscard]] ModelType FlightQuad(float idle = kIdleN) {
    QuadrotorParams p = QuadWithATable();
    p.name = "flight_quad";
    p.param_schema_id = 7;
    p.visual_ref = "meshes/flight_quad";
    p.mass = 1.0f;
    p.inertia_diag = glm::vec3(0.01f, 0.02f, 0.01f);
    p.arm_length = 0.2f;
    p.proxy_radius = 0.18f;
    p.imu.rate_divider = 1;
    for (auto& rotor : p.rotors) {
        rotor.thrust_coeff = kKT;
        rotor.idle_thrust_n = idle;
        rotor.omega_max = kCap;
    }
    return Build(p);
}

struct Flight {
    spade::Simulation sim;
    spade::ModelTypeId model;
    spade::VehicleRef a{};
    spade::VehicleRef b{};
};

[[nodiscard]] Flight MakeFlight(const ModelType& model, bool flush = true) {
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
    instance.seed = 0x0F11647ULL;
    instance.turbulence = spade::dryden_params(spade::TurbulenceLevel::none);
    instance.contacts.proxy_radius = 0.1f;
    instance.grid.cell_size = 0.5f;
    auto created = spade::Simulation::create(spade::WorldSetDesc{{instance}}, 1'000'000, 1);
    EXPECT_TRUE(created.has_value());
    Flight f{std::move(*created), {}, {}, {}};
    const auto id = f.sim.register_model(model);
    EXPECT_TRUE(id.has_value());
    f.model = *id;
    spade::VehicleSpawn where;
    where.pos = glm::vec3(0.0f, 50.0f, 0.0f);
    const auto a = f.sim.spawn(0, f.model, where);
    where.pos = glm::vec3(5.0f, 50.0f, 0.0f);
    const auto b = f.sim.spawn(0, f.model, where);
    EXPECT_TRUE(a.has_value());
    EXPECT_TRUE(b.has_value());
    if (a) f.a = *a;
    if (b) f.b = *b;
    if (flush) {
        EXPECT_TRUE(f.sim.flush_structural().has_value());
    }
    return f;
}

// One vehicle's four rotor rows, copied out through the registry walk.
[[nodiscard]] std::vector<spade::vehicles::RotorRow> RowsOf(const spade::Simulation& sim, const spade::VehicleRef& ref) {
    std::vector<spade::vehicles::RotorRow> all;
    sim.arenas().registry().for_each_array([&](const spade::RegisteredArray& array) {
        if (array.name != "rotors") return;
        const std::size_t n = array.byte_size() / sizeof(spade::vehicles::RotorRow);
        all.resize(n);
        std::memcpy(all.data(), array.data, n * sizeof(spade::vehicles::RotorRow));
    });
    std::vector<spade::vehicles::RotorRow> rows;
    for (uint32_t i = 0; i < ref.rotor_count; ++i) {
        if (ref.rotor_slots[i] < all.size()) rows.push_back(all[ref.rotor_slots[i]]);
    }
    return rows;
}

[[nodiscard]] float IdleOmega() { return std::sqrt(kIdleN / kKT); }

}  // namespace

// M3, M8: set_armed writes the lane on every rotor row of THAT vehicle and no other; a spawned vehicle is disarmed.
TEST(MotorEntrySim, SetArmedWritesTheLaneOnEveryRotorOfThatVehicleOnly) {
    Flight f = MakeFlight(FlightQuad());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_EQ(row.armed, 0u);
    ASSERT_TRUE(f.sim.set_armed(f.a, true).has_value());
    ASSERT_EQ(RowsOf(f.sim, f.a).size(), 4u);
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_EQ(row.armed, 1u);
    for (const auto& row : RowsOf(f.sim, f.b)) EXPECT_EQ(row.armed, 0u);
    ASSERT_TRUE(f.sim.set_armed(f.a, false).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_EQ(row.armed, 0u);
}

// M4: arming lifts the command to the idle floor (and leaves a higher one), disarming zeroes it, an airframe with no idle floor shows no
// difference.
TEST(MotorEntrySim, ArmingLiftsTheCommandToTheIdleFloorAndDisarmingZeroesIt) {
    Flight f = MakeFlight(FlightQuad());
    ASSERT_TRUE(f.sim.set_armed(f.a, true).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_NEAR(row.omega_cmd, IdleOmega(), IdleOmega() * 4e-7f);
    const float up[4] = {500.0f, 500.0f, 500.0f, 500.0f};
    ASSERT_TRUE(f.sim.set_rotor_commands(f.b, up).has_value());
    ASSERT_TRUE(f.sim.set_armed(f.b, true).has_value());
    for (const auto& row : RowsOf(f.sim, f.b)) EXPECT_EQ(row.omega_cmd, 500.0f);  // above the floor: unchanged
    ASSERT_TRUE(f.sim.set_armed(f.a, false).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_EQ(row.omega_cmd, 0.0f);

    Flight none = MakeFlight(FlightQuad(0.0f));
    ASSERT_TRUE(none.sim.set_armed(none.a, true).has_value());
    for (const auto& row : RowsOf(none.sim, none.a)) EXPECT_EQ(row.omega_cmd, 0.0f);
}

// M9: asking for the state a vehicle already has changes nothing (the whole state digest is equal, including a raw command below the floor).
TEST(MotorEntrySim, AskingForTheStateItAlreadyHasChangesNothing) {
    Flight f = MakeFlight(FlightQuad());
    ASSERT_TRUE(f.sim.set_armed(f.a, true).has_value());
    const float low[4] = {10.0f, 10.0f, 10.0f, 10.0f};
    ASSERT_TRUE(f.sim.set_rotor_commands(f.a, low).has_value());  // the raw door applies no floor
    const uint64_t armed_digest = spade::testing::state_digest(f.sim);
    ASSERT_TRUE(f.sim.set_armed(f.a, true).has_value());
    EXPECT_EQ(spade::testing::state_digest(f.sim), armed_digest);
    ASSERT_TRUE(f.sim.set_armed(f.b, false).has_value());  // already disarmed
    EXPECT_EQ(spade::testing::state_digest(f.sim), armed_digest);
}

// M8, M9: every refusal is by code, the same as set_rotor_commands gives for the same bad ref, and changes nothing.
TEST(MotorEntrySim, ARefusedSetArmedChangesNothing) {
    Flight f = MakeFlight(FlightQuad());
    const uint64_t before = spade::testing::state_digest(f.sim);
    const spade::VehicleRef null_ref{};
    const float four[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    const auto raw = f.sim.set_rotor_commands(null_ref, four);
    const auto armed = f.sim.set_armed(null_ref, true);
    ASSERT_FALSE(raw.has_value());
    ASSERT_FALSE(armed.has_value());
    EXPECT_EQ(armed.error().code, raw.error().code);
    EXPECT_EQ(spade::testing::state_digest(f.sim), before);

    Flight unflushed = MakeFlight(FlightQuad(), /*flush=*/false);
    const uint64_t before_u = spade::testing::state_digest(unflushed.sim);
    const auto raw_u = unflushed.sim.set_rotor_commands(unflushed.a, four);
    const auto armed_u = unflushed.sim.set_armed(unflushed.a, true);
    ASSERT_FALSE(raw_u.has_value());
    ASSERT_FALSE(armed_u.has_value());
    EXPECT_EQ(armed_u.error().code, raw_u.error().code);
    EXPECT_EQ(spade::testing::state_digest(unflushed.sim), before_u);

    // a vehicle with no rotors: refused by name (the flag lives on the rotor rows)
    ModelType rotorless = FlightQuad();
    rotorless.rotors.clear();
    rotorless.throttle_table.clear();
    Flight none = MakeFlight(rotorless);
    const uint64_t before_n = spade::testing::state_digest(none.sim);
    const auto refused = none.sim.set_armed(none.a, true);
    ASSERT_FALSE(refused.has_value());
    EXPECT_NE(refused.error().context.find("no rotors"), std::string::npos) << refused.error().context;
    EXPECT_EQ(spade::testing::state_digest(none.sim), before_n);
}

// M3: the flag is in the snapshot bytes: arming changes the digest; a snapshot taken disarmed restores disarmed, armed restores armed, and two
// continuations from one snapshot are bit-equal.
TEST(MotorEntrySim, TheArmedFlagRidesTheSnapshot) {
    Flight f = MakeFlight(FlightQuad());
    const uint64_t disarmed_digest = spade::testing::state_digest(f.sim);
    const auto disarmed_blob = f.sim.snapshot();
    ASSERT_TRUE(disarmed_blob.has_value());
    ASSERT_TRUE(f.sim.set_armed(f.a, true).has_value());
    EXPECT_NE(spade::testing::state_digest(f.sim), disarmed_digest);  // negative control: the flag is state
    ASSERT_TRUE(f.sim.step(5).has_value());
    const auto armed_blob = f.sim.snapshot();
    ASSERT_TRUE(armed_blob.has_value());
    EXPECT_EQ(armed_blob->bytes().size(), disarmed_blob->bytes().size());  // M3: the flag lives in an existing lane, the blob does not grow
    const uint64_t armed_digest = spade::testing::state_digest(f.sim);

    ASSERT_TRUE(f.sim.restore(*disarmed_blob).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_EQ(row.armed, 0u);
    EXPECT_EQ(spade::testing::state_digest(f.sim), disarmed_digest);

    ASSERT_TRUE(f.sim.restore(*armed_blob).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_EQ(row.armed, 1u);
    EXPECT_EQ(spade::testing::state_digest(f.sim), armed_digest);
    ASSERT_TRUE(f.sim.step(20).has_value());
    const uint64_t first = spade::testing::state_digest(f.sim);
    ASSERT_TRUE(f.sim.restore(*armed_blob).has_value());
    ASSERT_TRUE(f.sim.step(20).has_value());
    EXPECT_EQ(spade::testing::state_digest(f.sim), first);
}

// M1, M5: the entry maps each kind to the shaft speed, then the cap; the four rotors take four different values.
TEST(MotorEntrySim, TheEntryMapsEveryKindThroughTheTableAndTheCap) {
    Flight f = MakeFlight(FlightQuad());
    const auto speed_of = [&](double thrust) { return static_cast<float>(std::sqrt(thrust / static_cast<double>(kKT))); };
    const float throttle[4] = {0.0f, 0.25f, 0.5f, 1.0f};  // 0 N, 1 N (between points), 2 N, 8 N
    ASSERT_TRUE(f.sim.set_motor_commands(f.a, MotorCommandKind::throttle, throttle).has_value());
    const auto rows = RowsOf(f.sim, f.a);
    ASSERT_EQ(rows.size(), 4u);
    EXPECT_EQ(rows[0].omega_cmd, 0.0f);  // disarmed: no floor
    EXPECT_NEAR(rows[1].omega_cmd, speed_of(1.0), speed_of(1.0) * 4e-7);
    EXPECT_NEAR(rows[2].omega_cmd, speed_of(2.0), speed_of(2.0) * 4e-7);
    EXPECT_NEAR(rows[3].omega_cmd, speed_of(8.0), speed_of(8.0) * 4e-7);

    const float thrust[4] = {2.0f, 2.0f, 2.0f, 2.0f};
    ASSERT_TRUE(f.sim.set_motor_commands(f.a, MotorCommandKind::thrust_n, thrust).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_NEAR(row.omega_cmd, speed_of(2.0), speed_of(2.0) * 4e-7);

    const float speed[4] = {300.0f, 5000.0f, 0.0f, kCap};  // the cap bites only the one above it
    ASSERT_TRUE(f.sim.set_motor_commands(f.a, MotorCommandKind::rotor_speed, speed).has_value());
    const auto capped = RowsOf(f.sim, f.a);
    EXPECT_EQ(capped[0].omega_cmd, 300.0f);
    EXPECT_EQ(capped[1].omega_cmd, kCap);
    EXPECT_EQ(capped[2].omega_cmd, 0.0f);
    EXPECT_EQ(capped[3].omega_cmd, kCap);

    const float over[4] = {1.5f, 1.5f, 1.5f, 1.5f};  // a throttle above 1 is accepted and saturates at the last point
    ASSERT_TRUE(f.sim.set_motor_commands(f.a, MotorCommandKind::throttle, over).has_value());
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_NEAR(row.omega_cmd, speed_of(8.0), speed_of(8.0) * 4e-7);
}

// M4: an armed rotor never commands below the idle floor, in any kind; disarmed has no floor; the other vehicle is untouched (M8).
TEST(MotorEntrySim, ArmedFloorsEveryKindAtIdleAndTheOtherVehicleIsUntouched) {
    Flight f = MakeFlight(FlightQuad());
    ASSERT_TRUE(f.sim.set_armed(f.a, true).has_value());
    const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (const MotorCommandKind kind : {MotorCommandKind::rotor_speed, MotorCommandKind::thrust_n, MotorCommandKind::throttle}) {
        ASSERT_TRUE(f.sim.set_motor_commands(f.a, kind, zero).has_value());
        for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_NEAR(row.omega_cmd, IdleOmega(), IdleOmega() * 4e-7f) << static_cast<int>(kind);
    }
    for (const auto& row : RowsOf(f.sim, f.b)) {
        EXPECT_EQ(row.omega_cmd, 0.0f);
        EXPECT_EQ(row.armed, 0u);
    }
}

// M8, M9: every refusal names its cause and changes nothing: the state digest is compared after EACH refused call, for every kind.
TEST(MotorEntrySim, ARefusedSetMotorCommandsChangesNothing) {
    Flight f = MakeFlight(FlightQuad());
    const float good[4] = {0.5f, 0.5f, 0.5f, 0.5f};
    ASSERT_TRUE(f.sim.set_motor_commands(f.a, MotorCommandKind::throttle, good).has_value());
    const uint64_t before = spade::testing::state_digest(f.sim);
    const auto unchanged = [&](const char* what) { EXPECT_EQ(spade::testing::state_digest(f.sim), before) << what; };

    const float three[3] = {0.5f, 0.5f, 0.5f};
    for (const MotorCommandKind kind : {MotorCommandKind::rotor_speed, MotorCommandKind::thrust_n, MotorCommandKind::throttle}) {
        const auto count = f.sim.set_motor_commands(f.a, kind, three);
        ASSERT_FALSE(count.has_value());
        EXPECT_EQ(count.error().code, spade::Code::invalid_argument);
        EXPECT_NE(count.error().context.find("set_motor_commands: expected 4"), std::string::npos) << count.error().context;
        EXPECT_NE(count.error().context.find("got 3"), std::string::npos) << count.error().context;
        unchanged("wrong count");
    }

    const auto unknown = f.sim.set_motor_commands(f.a, static_cast<MotorCommandKind>(7), good);
    ASSERT_FALSE(unknown.has_value());
    EXPECT_EQ(unknown.error().code, spade::Code::invalid_argument);
    unchanged("unknown kind");

    for (const MotorCommandKind kind : {MotorCommandKind::rotor_speed, MotorCommandKind::thrust_n, MotorCommandKind::throttle}) {
        for (const float bad : {kNaN, -0.1f, kInf}) {
            for (std::size_t at = 0; at < 4; ++at) {  // the bad value in each of the four places: nothing of the other three is written
                float values[4] = {0.5f, 0.5f, 0.5f, 0.5f};
                values[at] = bad;
                const auto refused = f.sim.set_motor_commands(f.a, kind, values);
                ASSERT_FALSE(refused.has_value()) << static_cast<int>(kind) << " " << bad << " at " << at;
                EXPECT_EQ(refused.error().code, spade::Code::invalid_argument);
                EXPECT_NE(refused.error().context.find("every value must be finite and >= 0"), std::string::npos) << refused.error().context;
                unchanged("bad value");
            }
        }
    }

    const spade::VehicleRef null_ref{};
    const float four[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    const auto raw = f.sim.set_rotor_commands(null_ref, four);
    ASSERT_FALSE(raw.has_value());
    for (const MotorCommandKind kind : {MotorCommandKind::rotor_speed, MotorCommandKind::thrust_n, MotorCommandKind::throttle}) {
        const auto motor = f.sim.set_motor_commands(null_ref, kind, good);
        ASSERT_FALSE(motor.has_value());
        EXPECT_EQ(motor.error().code, raw.error().code);
        unchanged("null ref");
    }
}

// M8: an unflushed vehicle and a stale ref (a despawned vehicle) are refused by set_motor_commands and set_armed with the SAME code as
// set_rotor_commands gives, and nothing changes after each refused call.
TEST(MotorEntrySim, AnUnflushedVehicleAndAStaleRefAreRefusedLikeSetRotorCommands) {
    const float four[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    {
        Flight f = MakeFlight(FlightQuad(), /*flush=*/false);
        const uint64_t before = spade::testing::state_digest(f.sim);
        const auto raw = f.sim.set_rotor_commands(f.a, four);
        ASSERT_FALSE(raw.has_value());
        for (const MotorCommandKind kind : {MotorCommandKind::rotor_speed, MotorCommandKind::thrust_n, MotorCommandKind::throttle}) {
            const auto motor = f.sim.set_motor_commands(f.a, kind, four);
            ASSERT_FALSE(motor.has_value());
            EXPECT_EQ(motor.error().code, raw.error().code);
            EXPECT_EQ(spade::testing::state_digest(f.sim), before);
        }
    }
    Flight f = MakeFlight(FlightQuad());
    const spade::VehicleRef stale = f.b;
    ASSERT_TRUE(f.sim.despawn(stale.body).has_value());
    ASSERT_TRUE(f.sim.flush_structural().has_value());
    const uint64_t before = spade::testing::state_digest(f.sim);
    const auto raw = f.sim.set_rotor_commands(stale, four);
    ASSERT_FALSE(raw.has_value());
    for (const MotorCommandKind kind : {MotorCommandKind::rotor_speed, MotorCommandKind::thrust_n, MotorCommandKind::throttle}) {
        const auto motor = f.sim.set_motor_commands(stale, kind, four);
        ASSERT_FALSE(motor.has_value());
        EXPECT_EQ(motor.error().code, raw.error().code);
        EXPECT_EQ(spade::testing::state_digest(f.sim), before);
    }
    for (const bool on : {true, false}) {
        const auto armed = f.sim.set_armed(stale, on);
        ASSERT_FALSE(armed.has_value());
        EXPECT_EQ(armed.error().code, raw.error().code);
        EXPECT_EQ(spade::testing::state_digest(f.sim), before);
    }
}

// M4: disarming sets the command to 0 and the REAL shaft speed then decays with tau_down, not tau (tau 20 ms up, 100 ms down, one 1 ms tick a step):
// from the full-throttle speed, 50 ticks after the disarm it is w0 * exp(-50 ms / 100 ms), not w0 * exp(-50 ms / 20 ms).
TEST(MotorEntrySim, DisarmingLetsTheShaftDecayWithTauDown) {
    Flight f = MakeFlight(FlightQuad());
    spade::VehicleSpawn where;
    where.pos = glm::vec3(10.0f, 50.0f, 0.0f);
    where.overrides.tau_up = 0.02f;
    where.overrides.tau_down = 0.1f;
    const auto c = f.sim.spawn(0, f.model, where);
    ASSERT_TRUE(c.has_value());
    ASSERT_TRUE(f.sim.flush_structural().has_value());
    ASSERT_TRUE(f.sim.set_armed(*c, true).has_value());
    const float full[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    ASSERT_TRUE(f.sim.set_motor_commands(*c, MotorCommandKind::throttle, full).has_value());
    ASSERT_TRUE(f.sim.step(300).has_value());  // 15 rise time constants: at the 8 N speed
    const double w0 = static_cast<double>(RowsOf(f.sim, *c)[0].omega);
    EXPECT_NEAR(w0, std::sqrt(8.0 / static_cast<double>(kKT)), w0 * 1e-3);
    ASSERT_TRUE(f.sim.set_armed(*c, false).has_value());
    for (const auto& row : RowsOf(f.sim, *c)) {
        EXPECT_EQ(row.armed, 0u);
        EXPECT_EQ(row.omega_cmd, 0.0f);
    }
    ASSERT_TRUE(f.sim.step(50).has_value());
    for (const auto& row : RowsOf(f.sim, *c)) {
        EXPECT_NEAR(static_cast<double>(row.omega), w0 * std::exp(-0.05 / 0.1), w0 * 2e-4);
    }
}

// M9: throttle 0 is a real command: with the table's first point above 0 N the entry gives that point's speed, not 0 (disarmed: no floor to hide it).
TEST(MotorEntrySim, ThrottleZeroIsARealCommandWhenTheFirstPointIsAboveZero) {
    QuadrotorParams p = QuadWithATable();
    p.throttle_table = {{0.0f, 1.0f}, {0.5f, 2.0f}, {1.0f, 8.0f}};
    for (auto& rotor : p.rotors) {
        rotor.thrust_coeff = kKT;
        rotor.omega_max = kCap;
    }
    p.name = "first_point_quad";
    p.param_schema_id = 7;
    p.visual_ref = "meshes/first_point_quad";
    p.mass = 1.0f;
    p.inertia_diag = glm::vec3(0.01f, 0.02f, 0.01f);
    p.arm_length = 0.2f;
    p.proxy_radius = 0.18f;
    p.imu.rate_divider = 1;
    Flight f = MakeFlight(Build(p));
    const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(f.sim.set_motor_commands(f.a, MotorCommandKind::throttle, zero).has_value());
    const float want = static_cast<float>(std::sqrt(1.0 / static_cast<double>(kKT)));
    for (const auto& row : RowsOf(f.sim, f.a)) EXPECT_NEAR(row.omega_cmd, want, want * 4e-7f);
}
