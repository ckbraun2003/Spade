// test_snapshot_old_row.cpp -- an old blob is refused BY NAME (Oversight's gap, 2026-11-24).
//
// The IMU's interval mean grew ImuSensorRow from 128 to 160 bytes, so every array that holds it has a different schema hash. This test restores a REAL blob
// written by the commit before the change (tests/golden/snapshots/quad_hover_t450_imu128.snap, with its provenance beside it) into the new build and expects the
// refusal by schema hash, not a restore of wrong bytes and not a refusal for some other reason. Simulation::restore checks, in this order: the world count, the
// replay config (dt, substeps, config_hash), the module-set identity, the model-registry identity, and only then the arrays' schema hash. So the test also states
// that the earlier checks PASS for this blob: if one of them fired first, the refusal would be by that check and this test would say so rather than pass.
//
//   SnapshotOldRow.TheFixtureIsTheBlobItsProvenanceNames        its size and header: tick 450, 2 worlds, 22 arrays, the old schema hash and identities
//   SnapshotOldRow.TheNewBuildRefusesItBySchemaHashAndWritesNothing   schema_mismatch, "schema hash mismatch", the state digest unchanged, the new hash differs
#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <string>

#include "core/error.hpp"
#include "sim/simulation.hpp"
#include "state/snapshot.hpp"
#include "testing/replay.hpp"
#include "testing/scenario_file.hpp"

namespace {

namespace fs = std::filesystem;

constexpr std::size_t kBlobBytes = 16'852;
constexpr uint64_t kOldSchemaHash = 0x76acf3164f4c2dacULL;
constexpr uint64_t kOldConfigurationIdentity = 0x3303cfc86821f502ULL;
constexpr uint64_t kOldModelRegistryIdentity = 0x05e0a9bc086b7d16ULL;

[[nodiscard]] fs::path fixture_path() { return fs::path(SPADE_GOLDEN_DIR) / "snapshots" / "quad_hover_t450_imu128.snap"; }

[[nodiscard]] spade::Result<spade::testing::LoadedScenario> quad_hover() {
    return spade::testing::scenario_from_yaml(fs::path(SPADE_GOLDEN_DIR) / "scenarios" / "quad_hover.scenario.yaml");
}

}  // namespace

TEST(SnapshotOldRow, TheFixtureIsTheBlobItsProvenanceNames) {
    const spade::Result<spade::SnapshotBlob> blob = spade::SnapshotBlob::read_file(fixture_path());
    ASSERT_TRUE(blob.has_value()) << blob.error().context;
    EXPECT_EQ(blob->size(), kBlobBytes) << "the committed bytes are not the ones the provenance names (an eol conversion would change the size)";
    EXPECT_EQ(blob->tick().value, 450u);
    EXPECT_EQ(blob->world_count(), 2u);
    EXPECT_EQ(blob->array_count(), 22u);
    EXPECT_EQ(blob->schema_hash(), kOldSchemaHash);
    EXPECT_EQ(blob->configuration_identity(), kOldConfigurationIdentity);
    EXPECT_EQ(blob->model_registry_identity(), kOldModelRegistryIdentity);
}

TEST(SnapshotOldRow, TheNewBuildRefusesItBySchemaHashAndWritesNothing) {
    const spade::Result<spade::SnapshotBlob> blob = spade::SnapshotBlob::read_file(fixture_path());
    ASSERT_TRUE(blob.has_value()) << blob.error().context;
    const spade::Result<spade::testing::LoadedScenario> scenario = quad_hover();
    ASSERT_TRUE(scenario.has_value()) << scenario.error().context;
    spade::Result<spade::Simulation> sim = spade::testing::start_scenario(scenario->scenario);
    ASSERT_TRUE(sim.has_value()) << sim.error().context;

    // The checks BEFORE the schema hash must pass for this blob, or the refusal below would be a different one: same world count, same module set and
    // schedule, same model registry. (Their identities are what the new build's own blob of the same scenario carries.)
    const spade::Result<spade::SnapshotBlob> mine = sim->snapshot();
    ASSERT_TRUE(mine.has_value()) << mine.error().context;
    EXPECT_EQ(mine->world_count(), blob->world_count());
    EXPECT_EQ(mine->configuration_identity(), blob->configuration_identity()) << "the module set or schedule differs: the refusal would be by identity, not by schema hash";
    EXPECT_EQ(mine->model_registry_identity(), blob->model_registry_identity()) << "the model registry differs: the refusal would be by identity, not by schema hash";

    // The reason: the arrays that hold the IMU row changed size, so the schema hash is not the old one.
    EXPECT_NE(mine->schema_hash(), blob->schema_hash());

    const uint64_t digest_before = spade::testing::state_digest(*sim);
    const spade::Result<void> restored = sim->restore(*blob);
    ASSERT_FALSE(restored.has_value()) << "an old-row blob was restored into a build whose IMU row is 160 bytes";
    EXPECT_EQ(restored.error().code, spade::Code::schema_mismatch);
    EXPECT_EQ(restored.error().context, "snapshot: schema hash mismatch: blob describes a different set of arrays");
    EXPECT_EQ(spade::testing::state_digest(*sim), digest_before) << "a refused restore wrote something";
}
