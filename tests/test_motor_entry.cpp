// test_motor_entry.cpp -- the manual-flight slice: the motor entry as MODEL DATA (throttle_table, idle_thrust_n, omega_max), then
// set_motor_commands / set_armed. Each test names the bars (tests Test/Docs' bars-1-3 section 3, M1..M9) it covers on its first line.
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "vehicles/model_identity.hpp"
#include "vehicles/model_type.hpp"
#include "vehicles/quadrotor.hpp"
#include "vehicles/rotor.hpp"
#include "vehicles/throttle_point.hpp"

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
