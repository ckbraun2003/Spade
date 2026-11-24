# tests/golden/snapshots -- committed snapshot blobs

A blob here is a real `spade::SnapshotBlob` written by an OLDER build, kept so a test can prove the current build refuses it by name. It is binary
(`.gitattributes`: `*.snap binary`): never converted, never diffed as text. Do not regenerate one: a regenerated blob is a blob of the new build and
proves nothing.

## quad_hover_t450_imu128.snap

The last blob with the IMU sensor row at **128 bytes** (before the interval mean grew `ImuSensorRow` to 160 bytes). It is what a host that saved a
snapshot before the IMU change would hold.

| | |
|---|---|
| Size | 16,852 bytes |
| sha256 | `c4dae3d77898d253ddccc836caa1ded7e685a6ed31401bb677ba040257fa9cf9` |
| Written by | Spade commit `ba66a3e6` (the commit before the IMU interval mean), a CPU-only build of that commit's own engine |
| Scenario | `tests/golden/scenarios/quad_hover.scenario.yaml` (two worlds from one world file, one quadrotor with an IMU mount in each) |
| Step | tick 450 (the scenario's own snapshot point), run with the scenario's scripted inputs |
| Header | 2 worlds, 22 arrays, `schema_hash` 0x76acf3164f4c2dac, `configuration_identity` 0x3303cfc86821f502, `model_registry_identity` 0x05e0a9bc086b7d16 |
| The old build's state digest at that tick | 0x59c89665d02baa80 |

HOW IT WAS MADE, so it can be checked: a `git archive` export of `ba66a3e6` (no `.git`), configured CPU-only with the dependency fetch disconnected (no
network), and one throwaway executable that exists only in that export: it calls `scenario_from_yaml`, `start_scenario`, `advance_scenario` (the
replay primitives every golden uses), `Simulation::snapshot()` and `SnapshotBlob::write_file()`. No engine code was added or changed.

WHAT THE TEST PROVES (`tests/test_snapshot_old_row.cpp`): the new build, running the same scenario, refuses this blob with `schema_mismatch`, "schema
hash mismatch: blob describes a different set of arrays", before it writes a byte, and its own blob's schema hash differs from the old one.
