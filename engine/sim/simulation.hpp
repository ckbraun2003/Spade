#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include "compute/backend.hpp"
#include "compute/grid_entry.hpp"
#include "compute/step_params.hpp"
#include "core/error.hpp"
#include "core/geodesy.hpp"
#include "core/time.hpp"
#include "physics/forces.hpp"
#include "physics/grid.hpp"
#include "physics/rigid_contact.hpp"
#include "physics/schedule.hpp"
#include "sensors/gnss.hpp"
#include "sensors/imu.hpp"
#include "sensors/rings.hpp"
#include "sim/design_frame.hpp"
#include "sim/module.hpp"
#include "sim/world_set.hpp"
#include "state/arenas.hpp"
#include "state/snapshot.hpp"
#include "state/state_view.hpp"
#include "vehicles/model_type.hpp"
#include "vehicles/rotor.hpp"
#include "vehicles/spawn_overrides.hpp"

// VulkanBackend (S6 Task 5) -- forward-declared, deliberately never fully
// #included here. Simulation holds one behind a unique_ptr (private member,
// below) and its destructor/move special members are DECLARED here but
// DEFINED out-of-line in simulation.cpp, where
// compute/vulkan/backend.hpp -- the Vulkan-FREE seam header a unique_ptr's
// implicit special members can be instantiated against -- is actually
// included. This is what lets sim/simulation.hpp itself stay exactly as
// Vulkan-free as it always was: nothing here names a Vulkan type, only this
// incomplete class.
namespace spade::compute {
class VulkanBackend;
}  // namespace spade::compute

// ---------------------------------------------------------------------------
// Simulation -- the engine's integration point (engine design spec §3 "The step
// model": "v1 has no concept of a step -- the substep loop lives in the
// sandbox. v2 makes the step the engine's central object: deterministic,
// declared, inspectable").
//
// It owns exactly four things and nothing else:
//
//   1. the ArenaSet -- ALL authoritative state, and therefore the whole
//      snapshot (state/registry.hpp's "no unregistered state" invariant);
//   2. the per-world CONFIGURATION the passes read (SDF program, material,
//      grid and turbulence records) -- values, not state, copied from the
//      WorldSetDesc at create();
//   3. the tick counter and the fixed dt/substep decomposition;
//   4. the structural queue.
//
// Everything else -- the pass order, the physics -- lives below it, and the
// step loop here is deliberately trivial: flush the structural queue, run the
// declared schedule `substeps` times, tick. If this file ever grows physics,
// something has gone wrong.
//
// ---------------------------------------------------------------------------
// DETERMINISM, WHICH IS THE POINT (charter P2/P4, spec §3)
//
// A Simulation's entire future is a function of (WorldSetDesc, dt_ns,
// substeps, the sequence of API calls). Concretely, the properties this class
// is responsible for:
//
//   * NO WALL CLOCK. Nothing under engine/ reads one; Tick is the only
//     notion of time and it advances by exactly one per step().
//   * NO UNORDERED CONTAINERS anywhere in the step path or the structural
//     queue. The queue is a std::vector applied front to back; worlds are
//     iterated by index; slot allocation is ArenaSet's lowest-free-first.
//   * ALL RANDOMNESS through spade::rng streams derived from the per-world
//     seed. The only stochastic system in v1 is Dryden, whose stream lives in
//     a registered array and therefore rides every snapshot.
//   * FIXED CAPACITY. Nothing reallocates mid-run; a spawn past capacity is
//     capacity_exceeded, never a silent grow (which would move state and
//     change nothing observable today but everything at S6).
//
// THE REPLAY GUARANTEE, stated as the property the corpus tests:
//
//     snapshot at tick k, restore into a FRESH Simulation created from the
//     same (WorldSetDesc, dt_ns, substeps), replay the same API calls from
//     tick k -- and every registered byte at tick N matches the uninterrupted
//     run's, exactly.
//
// "Created from the same WorldSetDesc" is load-bearing and is the one part of
// the state that the blob does NOT carry: material records, grid cell sizes,
// turbulence parameters and the SDF program are CONFIGURATION. The schema hash
// catches a shape mismatch (different arrays, different capacities, different
// world count); it cannot catch a restore into a set with a different
// restitution, and that would replay the same state forward under different
// physics. Callers own that pairing.
//
// ---------------------------------------------------------------------------
// THREADING. Externally synchronized to one caller thread, like the rest of the
// engine. No pass is threaded and none may become threaded without answering
// the Gauss-Seidel sweep-order question physics/grid.hpp raises.
// ---------------------------------------------------------------------------

namespace spade {

// ---------------------------------------------------------------------------
// A reference to one spawned body.
//
// `slot` is the GLOBAL arena slot -- an index into the whole bodies array, not
// into a world's partition -- which is what makes it directly usable with
// ArenaSet::array() and with the slot->world map.
//
// `world_index` is REDUNDANT (partitions are contiguous and equal sized, so
// world == slot / body_capacity) and is carried anyway for two reasons: call
// sites read better, and validate() cross-checks the two, which catches a
// hand-built or foreign ref before it indexes anything.
//
// `generation` is the guard. It counts SLOT LIFECYCLE EVENTS: bumped on spawn
// and bumped again on despawn, so a ref is live only between them, a
// double-despawn is rejected rather than silently freeing a reused slot, and a
// ref held across a despawn/respawn of the same slot -- which is the LIKELY
// case, since allocation is lowest-free-first -- does not silently address the
// new body. Generation 0 means "never issued", matching core/ids.hpp's
// convention, so a default-constructed BodyRef is null and matches nothing.
//
// ITS PARITY IS LOAD-BEARING: **ODD MEANS LIVE, EVEN MEANS DEAD.** A free slot
// starts at 0 (even), spawn takes it to odd, despawn takes it back to even.
// That is what covers the window a lone "bump on despawn" does not: between
// despawn() and the step boundary the slot is still ALLOCATED (its release is
// queued), so the slot->world map still says "live" and only the parity knows
// better. Both validate_ref() and body_ref_at() honour it, which is what makes
// despawn()'s "the ref is dead the moment this returns" true for every way of
// obtaining a ref rather than only for the one the caller already held --
// without it, body_ref_at() would re-mint the reference despawn just killed.
//
// The bumps preserve parity across the (unreachable) uint32 wrap in both
// directions; see the notes at the two call sites.
//
// Generations live in a REGISTERED array ("body_generation"), not in a plain
// member, so that they survive a snapshot/restore round trip like every other
// piece of engine state. A generation counter outside the registry walk would
// be exactly the "state the snapshot misses" the state layer exists to prevent.
// ---------------------------------------------------------------------------
struct BodyRef {
    uint32_t world_index = 0;
    uint32_t slot = 0;
    uint32_t generation = 0;

    [[nodiscard]] constexpr bool is_null() const noexcept { return generation == 0; }

    friend constexpr bool operator==(const BodyRef&, const BodyRef&) noexcept = default;
};

// A reference to one drag element. No generation: elements are not addressable
// state (nothing reads one back), and their lifetime is strictly contained in
// their body's -- despawning a body frees every element attached to it. A ref
// held past that point names a free slot and is rejected by nothing; it is
// returned for completeness and for a caller that wants to count them.
struct DragElementRef {
    uint32_t world_index = 0;
    uint32_t slot = 0;  // global slot in the drag-element array

    friend constexpr bool operator==(const DragElementRef&, const DragElementRef&) noexcept = default;
};

// ---------------------------------------------------------------------------
// A reference to one IMU sensor. Same shape as DragElementRef and, like it, NO
// GENERATION -- but the reasoning has to be different, so it is spelled out.
//
// DragElementRef's argument is "nothing reads one back". That is false here:
// poll_imu() reads a sensor back, which is the sensor's entire purpose. What
// makes a generation unnecessary anyway is the LIFETIME: a sensor is attached
// to a body at setup and lives exactly as long as that body (despawning a body
// frees its sensors, and freeing a sensor CLEARS ITS RING -- see
// Simulation::despawn), so a ref outlives its sensor only if the caller keeps
// using it after despawning the body it was bolted to. poll_imu() reports
// not_found for a freed slot; what it cannot detect is a ref used after that
// slot was recycled by a LATER add_imu_sensor(), which would read the new
// sensor's samples.
//
// That is the same contract DragElementRef carries, stated honestly rather than
// argued away. If sensors ever outlive or migrate between bodies, the answer is
// a registered generation array and `body_generation` is the template.
// ---------------------------------------------------------------------------
struct ImuSensorRef {
    uint32_t world_index = 0;
    uint32_t slot = 0;  // global slot in the sensor array

    friend constexpr bool operator==(const ImuSensorRef&, const ImuSensorRef&) noexcept = default;
};

// What a poll_imu() call returns: samples in the caller's buffer, the index to
// resume from, and how many were lost to the ring's wrap. See
// sensors/rings.hpp for the full poll semantics.
using ImuPoll = sensors::PollResult<sensors::ImuSample>;

// ---------------------------------------------------------------------------
// GnssSensorRef -- a receiver, and a DISTINCT TYPE rather than an alias for
// ImuSensorRef.
//
// The two are structurally identical (a world index and a global slot) and
// that is exactly why they must not be interchangeable: they index DIFFERENT
// ARRAYS. A ref built from add_imu_sensor() and passed to poll_gnss() would
// name a real, allocated slot in the GNSS partition -- a type confusion
// reached through a perfectly VALID ref, which no validation can catch
// because there is nothing wrong with the value. Only the type can.
//
// THE LIFETIME CONTRACT IS ImuSensorRef'S, UNCHANGED: a receiver is attached
// to a body and lives exactly as long as it (despawning frees its sensors and
// freeing a sensor clears its ring), so a ref outlives its sensor only if the
// caller keeps using it after despawning the body. poll_gnss() reports
// not_found for a freed slot; what it cannot detect is a ref used after that
// slot was recycled by a LATER add_gnss_sensor(). Stated honestly rather than
// argued away, same as there.
// ---------------------------------------------------------------------------
struct GnssSensorRef {
    uint32_t world_index = 0;
    uint32_t slot = 0;  // global slot in the GNSS sensor array

    friend constexpr bool operator==(const GnssSensorRef&, const GnssSensorRef&) noexcept = default;
};

// What a poll_gnss() call returns. sensors::PollResult and ring_poll<T> are
// already generic over the payload, so this is the template doing its job
// rather than a second mechanism.
using GnssPoll = sensors::PollResult<sensors::GnssFix>;

// ---------------------------------------------------------------------------
// A reference to one attached row of a module's array (Simulation::
// attach_row()). `slot` is the GLOBAL row: an index into the whole array, as
// ArenaSet::bytes() lays it out. For a per_body array it is the body's own
// slot. Same shape, and the same lifetime contract, as DragElementRef: the row
// lives exactly as long as its body, and a ref held past the despawn names a
// free (zeroed) row or, once recycled, another body's.
// ---------------------------------------------------------------------------
struct RowRef {
    uint32_t world_index = 0;
    uint32_t slot = 0;

    friend constexpr bool operator==(const RowRef&, const RowRef&) noexcept = default;
};

// ---------------------------------------------------------------------------
// A registered ModelType's identity (Task 18).
//
// ONE-BASED, so that a default-constructed id is null and names nothing --
// core/ids.hpp's convention for generation 0, applied to an index. There is no
// generation counter because there is no lifecycle to track: models are
// registered and never removed (see Simulation::register_model), so an id,
// once minted, is valid for the life of the Simulation and can never name a
// different model than it did when it was issued.
//
// NOT PORTABLE ACROSS Simulations, and not part of any snapshot. It is an
// index into THIS object's registration order, which is configuration --
// exactly like the world index is an index into THIS object's WorldSetDesc.
// ---------------------------------------------------------------------------
struct ModelTypeId {
    uint32_t value = 0;

    [[nodiscard]] constexpr bool is_null() const noexcept { return value == 0; }

    friend constexpr bool operator==(const ModelTypeId&, const ModelTypeId&) noexcept = default;
};

// ---------------------------------------------------------------------------
// A reference to one spawned VEHICLE: its body, plus the slots of every
// element and sensor the model type asked for.
//
// WHY THE SLOTS RIDE INLINE RATHER THAN BEING LOOKED UP. The obvious
// alternative -- carry only the BodyRef and find a vehicle's rotors by
// scanning the world's rotor partition for rows whose body_slot matches --
// works, but it makes ROTOR INDEX mean "position in ascending slot order",
// which is only the model's declaration order while the arena happens to be
// unfragmented. After any despawn/respawn churn the free list can hand a
// vehicle's four rotors slots {0, 3, 7, 8}, and the mapping from
// `model.rotors[i]` to a row would silently depend on allocation history.
// Carrying the slots makes rotor i rotor i, forever, by construction -- and
// makes set_rotor_commands() an O(1) array write.
//
// THE SIZE THAT COSTS: kMaxModelRotors + kMaxModelImuMounts slots, inline, so
// a VehicleRef is around eighty bytes and is passed by const reference. That
// is the price of the bound; see vehicles/model_type.hpp for why the bounds
// exist and what raising one costs.
//
// STALENESS IS THE BodyRef's. The generation guard, the parity rule and the
// "a ref captured before a snapshot is stale after a restore" caveat are all
// BodyRef's (see above) and are inherited unchanged: every entry point that
// takes a VehicleRef validates `body` first, so a dead vehicle is rejected
// exactly where a dead body would be.
// ---------------------------------------------------------------------------
struct VehicleRef {
    BodyRef body{};
    ModelTypeId model{};

    // GLOBAL arena slots, in the model's DECLARATION order: rotor_slots[i] is
    // the row built from `model.rotors[i]`.
    uint32_t rotor_count = 0;
    std::array<uint32_t, vehicles::kMaxModelRotors> rotor_slots{};

    // The sensors, likewise in declaration order. Whole refs rather than bare
    // slots because a caller passes these straight to poll_imu().
    uint32_t imu_count = 0;
    std::array<ImuSensorRef, vehicles::kMaxModelImuMounts> imu_sensors{};

    [[nodiscard]] constexpr bool is_null() const noexcept { return body.is_null(); }
};

// ---------------------------------------------------------------------------
// Where and how a vehicle enters the world.
//
// The same shape as BodySpawn minus everything the ModelType already says
// (mass, inertia, elements, sensors) and plus the one piece of instance state
// a model type cannot know:
//
// `rotor_omega` IS THE SHAFT SPEED EVERY ROTOR SPAWNS AT *AND* THE COMMAND IT
// SPAWNS HOLDING. Both, and that is the point: a vehicle inserted mid-flight
// starts IN TRIM rather than spinning its rotors up from rest under gravity.
// The alternative -- spawn at zero and let the caller command hover -- costs
// several rotor time constants of unrecoverable descent (hover thrust cancels
// gravity, it does not cancel the velocity already accumulated), which is not
// a state any hover, hold or trim test can start from.
//
// ONE SCALAR FOR EVERY ROTOR, not one per rotor. A symmetric airframe's trim
// IS a single common speed (vehicles/quadrotor.hpp's hover_command()), and an
// asymmetric one has no common-speed trim to spawn into anyway. A caller that
// wants unequal initial speeds spawns at rest and commands them, paying the
// lag.
// ---------------------------------------------------------------------------
// THE DESIGN FRAME (drone-builder DBP-46). pos, orient, vel and omega_body are
// the state of the model's DESIGN origin, in its design axes: spawn() converts
// them into the body row (centre of mass, principal axes) through the model's
// design_to_principal and com_offset (sim/design_frame.hpp). For a model whose
// frames coincide -- every model with the default identity and zero -- they are
// the body's own state, bit for bit.
struct VehicleSpawn {
    glm::vec3 pos{0.0f};
    glm::quat orient{1.0f, 0.0f, 0.0f, 0.0f};  // (w, x, y, z) at construction; normalized by spawn
    glm::vec3 vel{0.0f};                       // world frame, m/s
    glm::vec3 omega_body{0.0f};                // body frame, rad/s
    float rotor_omega = 0.0f;                  // rad/s, >= 0; see above
    vehicles::VehicleSpawnOverrides overrides;  // K2: per-vehicle motor overrides, unset = the model's own (vehicles/spawn_overrides.hpp)
};

// ---------------------------------------------------------------------------
// What Simulation::spawn() needs to fully initialize a BodyState.
//
// DELIBERATELY BODY-ONLY (no force elements, no sensors, no model type), and
// it STAYS that way now that the model-type layer exists (Task 18): a bare
// body is what a projectile, a prop or a test fixture is, and the composed
// object -- body plus elements plus sensors, manufactured from one description
// -- is spawn(world, ModelTypeId, VehicleSpawn). Two entry points, two honest
// shapes; widening this one would have built half the model-type layer here.
//
// UNITS AND FRAMES follow state/layout.hpp's BodyState exactly: pos/vel are
// world frame, omega_body and inv_inertia_diag are body frame, mass is kg.
// `orient` is (w, x, y, z) at construction (the GLM constructor order; see
// layout.hpp's quaternion caveat) and is normalized by spawn().
// ---------------------------------------------------------------------------
struct BodySpawn {
    glm::vec3 pos{0.0f};
    glm::quat orient{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 vel{0.0f};
    glm::vec3 omega_body{0.0f};
    float mass = 1.0f;
    glm::vec3 inv_inertia_diag{1.0f};
    // L87: the body takes no part in dynamic (body-body) contact: no other body is tested against it or pushed by it
    // (physics::body_flags::no_body_contact). Static contact with the world is unchanged. Off by default.
    bool no_body_contact = false;
};

// One drag element's parameters. `body_slot` is not here -- it comes from the
// BodyRef add_drag_element() is given, which is the only way to guarantee the
// world-local index physics/forces.hpp requires.
struct DragElementSpawn {
    uint32_t mode = physics::drag_mode::quadratic;
    float area = 0.0f;                                 // m^2, quadratic mode only
    glm::vec3 coeffs{0.0f};                            // see drag_mode:: for the per-mode meaning
    glm::vec3 local_pos{0.0f};                         // body-frame offset from COM, m
    glm::quat local_orient{1.0f, 0.0f, 0.0f, 0.0f};    // local -> body
};

// ---------------------------------------------------------------------------
// One IMU's parameters. Same shape and same reasoning as DragElementSpawn: the
// body it attaches to comes from the BodyRef, not from a field here.
//
// The DEFAULT IS AN IDEAL SENSOR at the body's COM sampling every substep --
// all four sigmas zero, identity mount pose, rate_divider 1. That default is
// deliberately the one a test or a bring-up scenario wants; a realistic sensor
// is a fully specified one.
//
// UNITS AND FRAMES follow sensors/imu.hpp exactly. In particular the four
// sigmas are PER-SAMPLE standard deviations, NOT spectral densities -- see that
// header's section 4 for the datasheet conversion, which is the caller's job.
// ---------------------------------------------------------------------------
struct ImuSensorSpawn {
    glm::vec3 mount_pos{0.0f};                       // body-frame offset from COM, m
    glm::quat mount_orient{1.0f, 0.0f, 0.0f, 0.0f};  // mount -> body
    uint32_t rate_divider = 1;                       // emit one sample every N substeps
    float sigma_a = 0.0f;                            // accel white noise, m/s^2 per sample
    float sigma_g = 0.0f;                            // gyro white noise, rad/s per sample
    float sigma_ba = 0.0f;                           // accel bias walk step, m/s^2 per sample
    float sigma_bg = 0.0f;                           // gyro bias walk step, rad/s per sample
    // THE CONVERTER AND THE TURN-ON OFFSET (sensors/imu.hpp), all off at zero. CPU only for the converter: a Vulkan world
    // refuses a non-zero range_a, range_g or adc_bits (Code::unavailable, naming the field).
    float range_a = 0.0f;                            // accel full scale, +-m/s^2; 0 = unlimited
    float range_g = 0.0f;                            // gyro full scale, +-rad/s; 0 = unlimited
    float adc_bits = 0.0f;                           // converter resolution, an integer 1..24; 0 = no quantization
    float turn_on_sigma_a = 0.0f;                    // accel turn-on offset stddev per axis, m/s^2, redrawn at every reseed
    float turn_on_sigma_g = 0.0f;                    // gyro turn-on offset stddev per axis, rad/s, redrawn at every reseed
};

// ---------------------------------------------------------------------------
// GnssSensorSpawn -- what a caller states about a receiver. The row's two
// DERIVED constants (bias_retention, bias_drive) are deliberately absent:
// they are computed at the step boundary from these fields plus the run's
// substep, and a caller who could set them could set them inconsistently with
// bias_tau_s and sigma_bias.
//
// NO mount_orient, UNLIKE ImuSensorSpawn, AND THAT IS NOT AN OMISSION. An IMU
// measures in its own axes, so its orientation changes what it reports. An
// antenna reports a POSITION -- a point, not a frame -- so only the lever arm
// matters and an orientation would be a field nothing could read.
// ---------------------------------------------------------------------------
struct GnssSensorSpawn {
    glm::vec3 mount_pos{0.0f};  // antenna lever arm, body-frame offset from COM, m
    uint32_t rate_divider = 1;  // emit one fix every N substeps; normally >> 1 here
    float sigma_h = 0.0f;       // horizontal white noise, per-fix stddev, m
    float sigma_v = 0.0f;       // vertical white noise, per-fix stddev, m
    float sigma_vel = 0.0f;     // velocity white noise, per-axis per-fix stddev, m/s
    float bias_tau_s = 0.0f;    // Gauss-Markov correlation time, s; <= 0 disables the bias
    float sigma_bias = 0.0f;    // stationary stddev of the correlated bias, m
    uint32_t turn_on_bias = 0;  // 1: start the bias from a stationary draw (sigma_bias per axis) at spawn and at every reseed, not from 0.
                                // A uint32_t, not a bool: the spawn travels as raw bytes (the structural queue), so no padding is allowed
};

// ---------------------------------------------------------------------------
// ReplayConfig -- the run's identity, as registered state (ticket M-1).
//
// WHAT PROBLEM THIS SOLVES. A snapshot blob is a registry walk: it carries
// STATE and, deliberately, no configuration at all. So until this record
// existed, `sim.restore(blob)` accepted any blob whose ARRAY SHAPES matched --
// and two Simulations built from world sets that disagree about restitution,
// about turbulence, about the SDF geometry, or running at a different substep
// h, have byte-identical shapes. The blob loaded, the state was correct, and
// every subsequent step ran different physics. restore()'s own doc comment used
// to name that hole and hand it to the caller as a contract ("pairing a blob
// with the (WorldSetDesc, dt_ns, substeps) it came from is the caller's
// contract"). This record is that contract made ENFORCEABLE: the three numbers
// below ride in the walk, so they are in every blob, and restore() compares
// them before it writes a byte.
//
// IT IS CONFIGURATION LIVING IN STATE, WHICH IS THE POINT. Other registered
// arrays hold per-element parameters too (physics::DragBodyRow's coefficients,
// vehicles::RotorRow's curves), but those belong to a spawned thing and change
// with its lifecycle; this one is a WHOLE-RUN CONSTANT, and it is the only
// array in the walk that is. It is written EXACTLY ONCE, by create(), and
// thereafter read-only to the whole engine; no pass touches it, and the only
// other write in its life is restore() copying back bytes it has already proven
// identical. So it is a constant in every run, which is precisely what makes it
// a usable identity: it is the same in the blob and in the target, or the
// pairing is wrong.
//
// 32 BYTES, std430-safe, laid out with the same battery discipline as
// physics::ContactParams: every byte belongs to a named field, so the record
// hashes and compares byte-wise with nothing left to reason about. `_pad` and
// `anchor_identity` are that discipline, not decoration -- `_pad` keeps
// `config_hash` on its natural 8-byte boundary, and `anchor_identity` is the
// growth slot a version-2 field took without moving anything (L85 SP-2: the
// world anchor's identity, 0 for a world without one).
//
// WHY THE HASH AND NOT THE DESC ITSELF. Storing the WorldSetDesc would mean
// serializing SDF programs into every blob -- unbounded, and a format to
// version. A 64-bit identity answers the only question restore() asks ("is this
// the same configuration?") in eight bytes. It cannot say WHAT differs, which
// is why the error message says which of the three FIELDS diverged and leaves
// the diffing of two world sets to the caller who has both.
// ---------------------------------------------------------------------------
struct ReplayConfig {
    uint64_t dt_ns;        // Simulation::dt_ns() -- the STEP duration, ns
    uint32_t substeps;     // Simulation::substeps() -- substeps per step
    uint32_t _pad;         // keeps config_hash 8-byte aligned; must stay 0
    uint64_t config_hash;  // config_hash(WorldSetDesc) -- see sim/world_set.hpp
    uint64_t anchor_identity;  // this world's anchor identity (geo::anchor_identity, L85 SP-2): 0 when it has none, so an anchor-less
                               // row is byte-identical to what it always was. A restore under another anchor differs here, by name.
};

// The layout battery, in physics/contacts.hpp's style and for its stated
// reason: these asserts are the enforcement, not decoration. This record is
// registered state, so its byte image is part of every snapshot blob and every
// committed golden digest -- a layout change a human would have missed becomes
// a build error here rather than a corpus-wide digest move nobody can explain.
static_assert(std::is_standard_layout_v<ReplayConfig>,
              "ReplayConfig must be standard-layout for offsetof to be meaningful");
static_assert(std::is_trivially_copyable_v<ReplayConfig>,
              "ReplayConfig must be memcpy-able: snapshots copy it byte-wise");
static_assert(std::is_trivially_destructible_v<ReplayConfig>,
              "registered array slots are never individually destroyed");
static_assert(sizeof(ReplayConfig) == 32, "ReplayConfig layout is a snapshot contract");
// std430 gives a struct the alignment of its largest member -- 8 here, since
// nothing in it is a vec3/vec4. Asserted rather than assumed because ArenaSet
// requires alignof(T) <= 16 and because a stray glm member would silently
// change both this and the stride.
static_assert(alignof(ReplayConfig) == 8, "ReplayConfig layout is a snapshot contract");
static_assert(offsetof(ReplayConfig, dt_ns) == 0);
static_assert(offsetof(ReplayConfig, substeps) == 8);
static_assert(offsetof(ReplayConfig, _pad) == 12);
static_assert(offsetof(ReplayConfig, config_hash) == 16);
static_assert(offsetof(ReplayConfig, anchor_identity) == 24);
static_assert(offsetof(ReplayConfig, dt_ns) % 8 == 0, "uint64 needs 8-byte alignment in std430 too");
static_assert(offsetof(ReplayConfig, config_hash) % 8 == 0, "uint64 needs 8-byte alignment in std430 too");
// Named fields account for every byte: no IMPLICIT padding anywhere in
// ReplayConfig. Without this the two `_` lanes would be indistinguishable from
// compiler padding, and a byte-wise comparison of two rows -- which is what a
// snapshot restore performs -- could differ on bytes no field owns.
static_assert(sizeof(ReplayConfig::dt_ns) + sizeof(ReplayConfig::substeps) + sizeof(ReplayConfig::_pad) +
                      sizeof(ReplayConfig::config_hash) + sizeof(ReplayConfig::anchor_identity) ==
                  sizeof(ReplayConfig),
              "ReplayConfig has implicit padding: every byte must belong to a named field");

// The registered name of the ReplayConfig array. PUBLIC, unlike the core's
// other three array names (private constants in sim/simulation.cpp; a module's
// arrays are spelt by its declarations), because two
// things outside this file key on it by name: a caller inspecting a blob's
// configuration without restoring it (find_section(), state/snapshot.hpp), and
// the per-world replay digest, which must SKIP it -- see the normalization note
// in engine/testing/replay.hpp.
inline constexpr std::string_view kReplayConfigArray = "replay_config";

// The registered walk's shape for the GPU mirror (module-API stage 4): one
// entry per registry walk entry -- each array, then its `.slot_to_world` map --
// in the order create() registers them, for a Simulation whose capacities are
// `shape`'s. The core's four arrays have their own sizes; every module array
// takes its declared row size and its extent's capacity (sim/module.hpp's
// Extent), exactly as create() registers it. create() hands the result to the
// Vulkan backend as StepShape::arrays, so compute/ keeps no list of its own.
//
// capacity_exceeded, naming the array, if a per_row array's capacity (its
// owner's rows times its depth, taken in 64 bits) would not fit a uint32 --
// the same refusal create() makes when it registers one.
[[nodiscard]] Result<std::vector<compute::StateArrayShape>> state_array_shapes(
    const modules::CompiledSchedule& schedule, const compute::StepShape& shape);

// Every declared scratch's shape for the GPU mirror (module-API stage 4, Task
// 7b; sim/module.hpp's ScratchDecl), in the order schedule.scratch tables them:
// its name, its declared row size, its extent's rows per world (per_body: the
// shape's body capacity; per_world: 1) and its binding as declared. create()
// hands the list to the Vulkan backend as StepShape::scratch, every scratch
// included; the mirror makes a buffer for each one that names a binding and
// for none that does not. create() sizes the CPU rows by the same rule.
[[nodiscard]] std::vector<compute::ScratchShape> scratch_shapes(const modules::CompiledSchedule& schedule,
                                                                const compute::StepShape& shape);

// Every BOUND configuration table's shape for the GPU mirror (L10;
// sim/module.hpp's ConfigTableDecl), in the order schedule.tables lists them:
// "<module>.<table>", its capacity in floats and its binding. A CPU-only table
// (kNoBinding) is left out, so an entry's index is the device table's index
// VulkanBackend::upload_table() and read_table() take. create() hands the list
// to the Vulkan backend as StepShape::tables.
[[nodiscard]] std::vector<compute::TableShape> table_shapes(const modules::CompiledSchedule& schedule);

// The PassParams::switches bits of a compiled schedule (module API stage 6): for each row of
// compute/optional_bindings.hpp's kOptionalBindings, its bit when the schedule holds that array. The standard set is 0.
// Simulation::create() hands it to the backend in StepShape::switches.
[[nodiscard]] uint32_t optional_switches(const modules::CompiledSchedule& schedule) noexcept;

// ---------------------------------------------------------------------------
// PublishedPoses (camera design section 11 item 5) -- THE HOST-SIDE, READ-ONLY VIEW OF THE BODY POSES AT A TICK BOUNDARY, for a
// consumer that draws from them (the CPU reference camera, the editor's single views) and needs the previous tick's poses too, for
// camera-motion blur. Simulation::published_poses() is the door; compute/vulkan/pose_view.hpp is the same contract on the device.
//
// THE CONTRACT (the device one's, word for word where it can be):
//   * `tick` is the LAST tick step() ran (0-based, the value StepParams carried) and `stepped` is false until a tick has run since
//     create() or restore(). `current` is the state at the END of that tick; `previous` is the state at the END of tick - 1, which
//     is the state that tick started from (for the first tick of a run, the state the world was created or restored with).
//     "Previous" is per TICK: a step(n) with n > 1 keeps one tick of history, not n.
//   * `previous` is EMPTY until keep_previous_poses(true) was called and a tick has run since. It is a copy the step makes at the
//     start of each tick, outside the registered state: no snapshot, digest or replay hash sees it, and a world that never asks for
//     it pays nothing (cadence invariance, L5: reading changes no result).
//   * Both spans use the arena layout: world w's slots are [w * capacity_per_world, (w + 1) * capacity_per_world) and a slot is
//     live iff slot_to_world[slot] != kInvalidWorld; a dead slot's row is stale bytes, not a pose.
//   * The view is valid until the next call that steps, restores or structurally changes the Simulation. Read it, do not keep it.
// ---------------------------------------------------------------------------
struct PublishedPoses {
    uint64_t tick = 0;
    bool stepped = false;
    std::span<const BodyState> current;
    std::span<const BodyState> previous;
    std::span<const uint32_t> slot_to_world;
    uint32_t world_count = 0;
    uint32_t capacity_per_world = 0;
};

class Simulation {
public:
    // ---------------------------------------------------------------------
    // create -- validate the world set, allocate every arena, seed every
    // world, and pin the step decomposition.
    //
    // FIXED dt, IMMUTABLE AT CREATION (L1; engine design §3). `dt_ns` is the STEP
    // duration in nanoseconds and `substeps` the per-step substep count; the
    // effective substep duration is dt_ns / substeps. Nanoseconds because the
    // step rate is an integer fact that must not accumulate float error over a
    // million steps, and because it is what the host-side rate contracts (25 Hz
    // vision, 200 Hz supervisor) are expressed in.
    //
    // THE ns -> s CONVERSION IS EXACT WHERE IT CAN BE AND CORRECTLY ROUNDED
    // WHERE IT CANNOT, and the distinction matters enough to spell out:
    //
    //   * dt_ns must be divisible by `substeps` (invalid_argument otherwise).
    //     So the substep duration in NANOSECONDS, h_ns = dt_ns / substeps, is
    //     an exact integer -- no truncation, no drift, no "1000000/3" silently
    //     becoming 333333.
    //   * substep_h() is then static_cast<float>(h_ns) / 1.0e9f. Both operands
    //     are EXACTLY representable in fp32 for every rate this engine runs at
    //     -- h_ns below 2^24 ns (16.7 ms, i.e. every substep rate at or above
    //     60 Hz) converts exactly, and 1e9 is exactly representable because
    //     1e9 / 2^9 = 1953125 fits in 21 bits. A single IEEE-754 division of
    //     two exact operands is correctly rounded, so every conformant build
    //     computes the SAME float. That -- reproducibility -- is what
    //     determinism needs.
    //   * What is NOT true, and is worth saying because it is the natural thing
    //     to assume: the RESULT is generally not exact. 1 ms is not
    //     representable in binary fp32; h for a 1 kHz substep is the nearest
    //     float to 0.001 (0x3A83126F, about 1.00000005e-3). The engine's
    //     substep duration is that float, identically, everywhere -- which is
    //     the property the goldens pin. A caller who needs the exact rate reads
    //     dt_ns(), not substep_h().
    //
    // Codes: invalid_argument (the world set does not validate -- see
    // validate_world_set(); dt_ns == 0; substeps == 0; dt_ns not divisible by
    // substeps), capacity_exceeded (the arena allocation does not fit), plus
    // (S6 Task 5) `backend`'s own failure taxonomy when
    // backend.kind == compute::BackendKind::vulkan (compute/vulkan/backend.hpp's
    // VulkanBackend::create() doc comment: unavailable, invalid_argument,
    // capacity_exceeded, internal).
    //
    // `backend` (S6 Task 5) -- DEFAULTED TRAILING PARAMETER, so every call
    // site that predates this task compiles UNCHANGED and gets today's
    // behaviour: BackendKind::cpu, the existing host-side schedule, exactly
    // as before. Passing BackendDesc{.kind = vulkan} instead makes this
    // Simulation own a VulkanBackend (see vulkan_backend_ below) and routes
    // step() through it -- see step()'s own doc comment for the split.
    // ---------------------------------------------------------------------
    //
    // `module_set` is the module set this simulation runs (sim/module.hpp); the
    // default is today's engine. It is compiled once here into the schedule
    // every step runs, and refused with invalid_argument if it does not
    // compile -- including a pass that names a GPU recipe (compute::GpuRecipe)
    // with any CPU function but that recipe's own (modules::builtin_cpu_for),
    // on every backend. On Vulkan the GPU records the compiled schedule's
    // passes in its order (module-API plan, stage 2), so any set whose passes
    // all name a recipe runs there; a pass with no recipe is refused with
    // unavailable, naming "<module>.<pass>".
    //
    // The set's module arrays are registered from its declarations (stage 4):
    // the legacy-marked modules' before replay_config, every other module's
    // after it, each in set order, so a module appended to the standard set
    // registers after the standard walk's 22 entries (sim/module.hpp). The
    // engine's own calls use the seven arrays the standard set declares, so a
    // set that omits one, or declares one with another row size, extent, owner,
    // depth or spawn size, is refused with invalid_argument, naming the array;
    // so is a set that drops or retags the stream on dryden, imu_sensors or
    // gnss_sensors, naming the module, the array and the tag. A Vulkan set in
    // which a pass declares a CPU-only scratch is refused with unavailable,
    // naming the pass and the scratch.
    //
    // `minimum_grade` (stage 5, Task 5; core/grade.hpp) is the weakest grade the
    // caller will run: best_effort, banded or reference (absent is always refused
    // on its backend, so it asks for nothing: invalid_argument). A module the set
    // holds that is `absent` on this backend is refused with unavailable, naming
    // it and the backend, whatever the minimum; then the first module, in set
    // order, graded below the minimum is refused with unavailable, naming it and
    // its grade. Both come after the Vulkan refusals above and before the world set
    // is validated or any device is touched, so they run without a GPU. A Vulkan
    // set can never meet a `reference` minimum (a Vulkan reference is refused at
    // registration, L4). While a behavior registry is attached, step() under a
    // minimum above best_effort refuses with unavailable and steps nothing
    // (grade() reports best_effort, naming "behaviors").
    [[nodiscard]] static Result<Simulation> create(const WorldSetDesc& desc, uint64_t dt_ns,
                                                   uint32_t substeps,
                                                   const compute::BackendDesc& backend = {},
                                                   const modules::ModuleSet& module_set = modules::standard_modules(),
                                                   Grade minimum_grade = Grade::best_effort);

    // The set's grade on this simulation's backend: the lowest module grade and
    // the first module at it (stage 5, Task 5).
    [[nodiscard]] modules::SetGrade grade() const;

    // The compiled module schedule this simulation steps with.
    [[nodiscard]] const modules::CompiledSchedule& schedule() const noexcept { return schedule_; }

    // A module array by its declared name (sim/module.hpp's ArrayDecl), for
    // ArenaSet's untyped bytes() or typed<T>(). not_found, naming the array, if
    // no module in this set declares it; the core's four arrays are not module
    // arrays.
    [[nodiscard]] Result<ArrayIndex> module_array(std::string_view name) const;

    // Declared here, DEFINED in simulation.cpp (not `= default` inline):
    // vulkan_backend_ is a unique_ptr<compute::VulkanBackend> and
    // VulkanBackend is only forward-declared above this class -- an
    // implicitly-instantiated destructor needs the complete type, which
    // simulation.cpp has (it includes compute/vulkan/backend.hpp) and this
    // header deliberately does not. The four special members below all
    // touch that member, so all four move out-of-line together.
    ~Simulation();

    // Move-only, for the same reason ArenaSet is: copying would have to deep
    // copy every arena. Moving is cheap and safe -- every pointer the registry
    // caches lives in a heap block the arenas only reference, so it survives
    // the move (state/arenas.hpp's move note).
    Simulation(const Simulation&) = delete;
    Simulation& operator=(const Simulation&) = delete;
    // Deliberately NOT spelled `noexcept` here either (same reasoning the
    // pre-Task-5 comment gave for the inline `= default` this replaces): the
    // exception specification is whatever ArenaSet's, the vectors', and now
    // unique_ptr<VulkanBackend>'s all turn out to be, and simulation.cpp's
    // `Simulation::Simulation(Simulation&&) = default;` derives it exactly
    // the same way an inline `= default` would have -- moving the
    // DEFINITION out-of-line does not change what gets derived, only where.
    Simulation(Simulation&&);
    Simulation& operator=(Simulation&&);

    // --- shape and time ---------------------------------------------------
    [[nodiscard]] uint32_t world_count() const noexcept { return layout_.world_count; }
    // The geodetic anchor world `world_index` was created with (WorldDesc::anchor), or an empty optional for a plain world (L85 SP-2).
    // invalid_argument for an index past world_count(), as the other per-world accessors.
    [[nodiscard]] Result<std::optional<geo::Geodetic>> world_anchor(uint32_t world_index) const;
    [[nodiscard]] Tick tick() const noexcept { return tick_; }

    // The body poses at the last tick boundary and, when asked for, the one before (PublishedPoses above). CPU backend only: on a
    // Vulkan Simulation the poses live on the device and the view is compute::pose_view() (compute/vulkan/pose_view.hpp), so this
    // refuses `unavailable` naming it. Also `unavailable` while a device-resident array is stale, as checked_arenas(): it goes
    // through the same door (check_resident_current). No CPU set can reach that refusal today, since an array is only stale after a
    // Vulkan step and this refuses a Vulkan Simulation first, so no test drives it; the call is there so a future resident array
    // on the host path cannot publish stale poses.
    [[nodiscard]] Result<PublishedPoses> published_poses() const;
    // Keep (true) or stop keeping (false) the previous tick's poses: the host copy step() makes at the start of every tick. Default
    // off. Turning it on takes effect at the next tick (`previous` is empty until one has run). CPU backend only, like the view.
    [[nodiscard]] Result<void> keep_previous_poses(bool keep);
    // The behaviors this Simulation runs, or nullptr for none (the default,
    // and what every golden-corpus scenario uses). NOT OWNED: the caller keeps
    // the registry -- and everything its descs' user_data points at -- alive
    // for as long as it is attached.
    //
    // WHY THIS IS ITS OWN CALL RATHER THAN A create() PARAMETER: a registry is
    // authored alongside a scene, which is built after the Simulation, and
    // threading it through create() would put it in WorldSetDesc -- i.e. inside
    // the thing snapshots and the replay config hash are computed from.
    // Behaviors are composition (SL3), not registered state; keeping the
    // attachment out of the descriptor is what keeps that true.
    //
    // NOT A MID-STEP HAZARD: read once per step, where the SubstepContext is
    // built, so swapping registries between steps is well defined and swapping
    // one mid-step is impossible.
    //
    // CPU ONLY TODAY: on a Vulkan Simulation, step(n > 0) with a non-empty
    // registry attached returns Code::unavailable and steps nothing, because
    // the GPU chain cannot run behaviors and must not skip them.
    void set_behaviors(const objects::BehaviorRegistry* registry) noexcept {
        behaviors_ = registry;
    }
    [[nodiscard]] const objects::BehaviorRegistry* behaviors() const noexcept {
        return behaviors_;
    }

    [[nodiscard]] uint64_t dt_ns() const noexcept { return dt_ns_; }
    [[nodiscard]] uint32_t substeps() const noexcept { return substeps_; }
    [[nodiscard]] uint64_t substep_dt_ns() const noexcept { return dt_ns_ / substeps_; }
    [[nodiscard]] float substep_h() const noexcept { return h_; }
    [[nodiscard]] const WorldSetLayout& layout() const noexcept { return layout_; }

    // S6 Task 5 instrumentation: how many times step() has uploaded the
    // vulkan-path device mirror (compute::VulkanBackend::upload_count()),
    // zero on the cpu path or before this Simulation's first step(). This is
    // what tests/test_gpu_state_mirror.cpp's dirty-tracking test reads --
    // "a structural op between steps forces re-upload... assert only the
    // re-upload happened via an instrumentation counter" (this task's
    // brief) -- rather than a test reaching past Simulation's private
    // vulkan_backend_ member. DEFINED in simulation.cpp, not inline here,
    // for the same incomplete-VulkanBackend reason the destructor/move
    // members are: this class body only forward-declares the type.
    [[nodiscard]] uint64_t vulkan_upload_count() const noexcept;

    // Bytes moved across the host/device boundary since create(), and how many descriptor sets the mirror built (1: set 0
    // only; 2 with a set-1 user): `unavailable` on the cpu backend. Diagnostics (stage 7, Task C2).
    [[nodiscard]] Result<compute::TransferBytes> vulkan_transfer_bytes() const;
    [[nodiscard]] Result<uint32_t> vulkan_descriptor_set_count() const;

    // How many on-demand recordings (the rebuild hooks', stage 7 Task C3) the Vulkan path has submitted since create():
    // `unavailable` on the cpu backend.
    [[nodiscard]] Result<uint64_t> vulkan_on_demand_count() const;

    // ---------------------------------------------------------------------
    // Device-resident arrays (stage 7, Task C2). An array declared Residency::device lives on the device between steps, so
    // the host copy can be STALE after a Vulkan step. Every host read path either syncs first or refuses by name; none
    // returns stale bytes silently:
    //   - the NON-CONST snapshot(), module_rows<T>() and arenas() sync (a device read per stale array, once);
    //   - the CONST ones refuse `unavailable` naming the array and sync_resident() (module_rows, snapshot), or, for arenas()
    //     which returns a reference, are the CPU/host-only view (see arenas()' note);
    //   - testing::state_digest(Simulation&) syncs; testing::checked_state_digest(const Simulation&) refuses.
    // sync_resident() brings every stale array current; resident_current() says whether none is. A host WRITE of a resident
    // array (write_module_rows) syncs first, writes, then marks the array for upload before the next step.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> sync_resident();
    [[nodiscard]] bool resident_current() const noexcept;
    // `unavailable` naming the first stale device-resident array and sync_resident(), for a reader (`what`) that cannot sync;
    // ok when none is stale. testing::checked_state_digest() is built on it.
    [[nodiscard]] Result<void> check_resident_current(std::string_view what) const;
    [[nodiscard]] Result<void> write_module_rows(std::string_view array, uint32_t world_index, std::span<const std::byte> bytes);

    // ---------------------------------------------------------------------
    // S6 Task 6: the StepWitness the Integrate kernel published on its most
    // recent dispatch -- the tick it READ out of the per-step buffer and the
    // PassParams::substep it was dispatched with. This is what closes S6 Task
    // 5's deliberately-deferred half ("proving a kernel can read it is Task
    // 6's job"); see compute/step_params.hpp for what each field proves and
    // why wave A publishes a witness rather than inventing a physical
    // dependency on a tick none of its four passes needs.
    //
    // Costs a device->host copy and a queue submit, so it is a diagnostic
    // call and not a step-path one. `unavailable` on the cpu path (there is
    // no device to ask), which is a fact about the backend rather than a
    // failure.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<compute::StepWitness> vulkan_step_witness() const;

    // ---------------------------------------------------------------------
    // S6 Task 7: the CollisionDynamic key array, as the most recent
    // CollisionDynamic pass left it -- i.e. SORTED by physics::
    // grid_entry_less()'s exact key, since the sweep is the chain's last
    // dispatch and never reorders it.
    //
    // WHY THIS IS EXPOSED AT ALL. The sorted key array is the one part of the
    // ported pass whose correctness is NOT visible in the trajectory: a sort
    // defect that merely permutes two entries of the same cell changes the
    // Gauss-Seidel sweep order and therefore the answer, but by an amount no
    // tolerance band can distinguish from rounding. Reading the keys out is
    // what lets tests/test_gpu_parity.cpp's GpuGridSort cases compare them
    // ELEMENT FOR ELEMENT against std::sort with the CPU's own comparator --
    // an equality assertion, not a banded one.
    //
    // Same posture as vulkan_step_witness() above: a DIAGNOSTIC (one
    // device->host copy and one queue submit, never on the step path), and
    // `unavailable` on the cpu path, which is a fact about the backend rather
    // than a failure. The vector covers the whole POWER-OF-TWO-PADDED domain,
    // sentinels included (compute/grid_entry.hpp) -- the caller decides where
    // the live prefix ends, because that boundary is part of what the test is
    // checking.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<std::vector<compute::GridEntryRow>> vulkan_grid_entries() const;

    // ---------------------------------------------------------------------
    // A configuration table's DEVICE copy (L10; sim/module.hpp's
    // ConfigTableDecl): all `capacity` floats of the buffer a bound table has
    // on the device, read back -- the table's floats, then the zeros the
    // upload pads it with. Same diagnostic posture as vulkan_grid_entries():
    // one device->host copy, never on the step path, and `unavailable` on the
    // cpu path. not_found, naming the table, if no module in this set declares
    // it; invalid_argument if it is CPU-only (no binding).
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<std::vector<float>> vulkan_config_table(std::string_view name) const;

    // ---------------------------------------------------------------------
    // S6 Task 10: per-pass GPU timing for the most recently completed step()
    // call (compute/backend.hpp's PassDurationsNs -- see that struct's own
    // doc comment for why it lives in the Vulkan-free compute/backend.hpp
    // rather than compute/step_params.hpp beside StepWitness). Same
    // diagnostic posture as vulkan_step_witness()/vulkan_grid_entries()
    // immediately above: `unavailable` on the cpu backend, never called from
    // step() itself. Unlike those two, this reads no device memory of its
    // own -- PassDurationsNs is already a host-side reduction by the time it
    // reaches here -- so this call costs no extra device round trip beyond
    // whatever the timing query pool's own vkGetQueryPoolResults did.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<compute::PassDurationsNs> vulkan_pass_durations_ns() const;

    // What the Vulkan step recorded (compute/backend.hpp's RecordedChain): the
    // dispatch and barrier counts and the GPU passes by name, in recorded
    // order. A diagnostic, like vulkan_pass_durations_ns(): `unavailable` on
    // the cpu backend. Tests use it to check that the GPU chain is the
    // compiled schedule's.
    [[nodiscard]] Result<compute::RecordedChain> vulkan_recorded_chain() const;

    // Every recording (compute::VulkanBackend::recorded_chains()), and how many pipelines were built
    // (VulkanBackend::pipeline_count()): `unavailable` on the cpu backend. Diagnostics (stage 7 Tasks B1, B2).
    [[nodiscard]] Result<std::vector<compute::RecordedChain>> vulkan_recorded_chains() const;
    [[nodiscard]] Result<uint32_t> vulkan_pipeline_count() const;

    // Each module's name, version and configuration hash, in set order (stage 7 Task C1): what a front end prints beside the
    // schedule identity, which folds the same images.
    [[nodiscard]] std::vector<modules::ConfigurationEntry> configuration_report() const;

    // The configuration image as the device holds it (the bytes at gen::kBinding_airflow_config), read back: a diagnostic,
    // `unavailable` on the cpu backend or when no module binds one (Task C1).
    [[nodiscard]] Result<std::vector<std::byte>> vulkan_config_image() const;

    // Which device and driver this Vulkan run uses, and its fp32 denormal
    // controls (compute/backend.hpp's DeviceReport; compute::describe() gives
    // one line). CORE-5: every Vulkan 1.1 device is admitted, its kernels
    // request no denormal mode, and its results are banded against the CPU
    // (TD-14), so a run announces what produced it (L6). A diagnostic, like
    // vulkan_pass_durations_ns(): `unavailable` on the cpu backend.
    [[nodiscard]] Result<compute::DeviceReport> vulkan_device_report() const;

    // The Vulkan backend this run steps on, or nullptr on the cpu backend. For a consumer that must work on the SAME device
    // as the world set (the camera drawing from the device poses: compute/vulkan/backend.hpp's pose_view()); it includes
    // that header itself, this one stays Vulkan-free. Owned by the Simulation; invalid once it is destroyed.
    [[nodiscard]] compute::VulkanBackend* vulkan_backend() noexcept { return vulkan_backend_.get(); }
    [[nodiscard]] const compute::VulkanBackend* vulkan_backend() const noexcept { return vulkan_backend_.get(); }

    // Every buffer the run created and the host arena's bytes (module API stage 7, Task A3; compute/backend.hpp's
    // MemoryReport). A CPU run lists no device buffers.
    [[nodiscard]] compute::MemoryReport memory_report() const;

    // ---------------------------------------------------------------------
    // step -- advance `n` steps.
    //
    // CPU PATH (backend.kind == cpu at create(), the default -- unchanged
    // from before S6 Task 5): flush the structural queue (the step
    // BOUNDARY), then run the declared schedule `substeps` times, then
    // ++tick. n == 0 is a no-op that still flushes -- "advance zero steps"
    // is a boundary too.
    //
    // VULKAN PATH (S6 Task 5, vulkan_backend_ != nullptr): n == 0 takes the
    // identical early flush-only return the cpu path does (see step()'s
    // definition) -- no GPU work for "advance zero steps" either. For n > 0:
    // flush the structural queue ONCE (not once per step the way the cpu
    // path's loop does -- sound today because nothing queues a structural op
    // from INSIDE a step yet, the same "no reentrant hook exists" fact
    // flush_structural()'s own doc comment already relies on), upload the
    // device mirror if vulkan_dirty_, submit all `n` steps as ONE
    // VulkanBackend::step() call, read the result back into arenas_, and
    // advance tick_ by `n`. Errors are whatever the flush/upload/step/
    // readback stage that failed reports -- see VulkanBackend's own doc
    // comments (compute/vulkan/backend.hpp) for that taxonomy.
    //
    // A MISUSED VIEW (state/state_view.hpp; stage 5, Task 1): a cpu step in
    // which a pass misused one of its views runs to its end, advances the
    // tick, and returns invalid_argument naming the module, the pass and the
    // view; the rest of `n` does not run. It POISONS the Simulation: every
    // later step(), n == 0 and the vulkan path included, refuses at its top
    // with invalid_argument, "step: state invalid since tick N: <that
    // refusal>" (N: the tick the faulting step stamped), stepping nothing,
    // and so does snapshot(). A successful restore() clears it; a fresh
    // create() starts clean. Reads stay open (views, module_rows, digests,
    // readbacks), to inspect the bad state. CORE-1's refusal (a vulkan step
    // with behaviors attached, Code::unavailable) does not poison: it refuses
    // before anything moves.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> step(uint64_t n = 1);

    // ---------------------------------------------------------------------
    // flush_structural -- apply every pending structural change NOW.
    //
    // step() calls this itself, so a caller never has to. It is public for the
    // one case where it matters: making a just-spawned body addressable
    // (apply_wrench, body state reads) before the first step, and making a
    // snapshot legal -- snapshot() refuses a non-empty queue rather than
    // silently dropping it.
    //
    // This does NOT weaken §3's "structural changes are queued and applied only
    // at step boundaries". A caller can only reach this between steps, and
    // between two steps IS a step boundary. The queue's reason to exist is
    // calls made from INSIDE a step (pass callbacks, controller hooks), which
    // do not exist yet and which this design is ready for.
    //
    // S6 Task 5: on the vulkan path (vulkan_backend_ != nullptr), applying a
    // non-empty queue also sets vulkan_dirty_ -- the device mirror now
    // disagrees with arenas_ and the next step() (or an explicit re-upload)
    // must refresh it before trusting a readback. An empty queue changes
    // nothing and leaves the flag as it was.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> flush_structural();

    [[nodiscard]] std::size_t pending_structural_ops() const noexcept { return queue_.size(); }

    // --- structural API (queued; applied at the next boundary) ------------

    // ---------------------------------------------------------------------
    // spawn -- reserve a body slot in `world_index` and queue its
    // initialization.
    //
    // TWO PHASES, AND THE SPLIT IS DELIBERATE:
    //
    //   * SLOT RESERVATION IS IMMEDIATE, in call order, lowest-free-first --
    //     which is exactly spec §4's "Spawn/despawn allocate/free
    //     slots deterministically in call order within capacity". That is what
    //     lets this return a usable BodyRef instead of a promise.
    //   * STATE INITIALIZATION AND ACTIVATION ARE QUEUED and applied at the
    //     next step boundary. Until then the reserved slot holds the zeroes
    //     ArenaSet guarantees, so flags == 0 and every pass skips it
    //     (physics/integrator.hpp's active-high, inert-when-zero contract). A
    //     body therefore never appears mid-step.
    //
    // VALIDATION (all invalid_argument):
    //   * world_index in range;
    //   * pos, vel, omega_body, inv_inertia_diag all finite; mass finite and
    //     > 0 (integrate_bodies divides by it; 0 means degenerate, not
    //     infinite); inv_inertia_diag componentwise >= 0 (0 legitimately means
    //     "this axis cannot be angularly accelerated");
    //   * orient finite with non-zero length (it is normalized here, so the
    //     integrator's unit-quaternion precondition holds from substep 1);
    //   * THE SPAWN IS NOT BURIED IN THE WORLD. phi = eval(world_sdf, pos)
    //     must satisfy phi >= -contacts.proxy_radius -- i.e. the body origin is
    //     no deeper than one proxy radius inside the solid. This is not
    //     fastidiousness: the Baumgarte positional correction is a FRACTION of
    //     the excess penetration per substep and is uncapped, so a body spawned
    //     deep inside geometry is ejected with a correction proportional to its
    //     depth, which reads as a teleport and can tunnel it through the far
    //     side. The predicate is spelled `!(phi >= -r)` so a NaN field value
    //     rejects rather than slipping through.
    //
    // capacity_exceeded when the world already holds its declared
    // `capacities.bodies` (which is the ENFORCED limit even when the arena
    // partition is larger -- see WorldSetLayout). Note that a QUEUED DESPAWN
    // has not yet released its slot, so at a full world a despawn/spawn pair
    // issued in the same window is refused even though the net population is
    // unchanged; flush_structural() between the two makes it succeed. That is
    // deterministic and conservative -- the alternative, reasoning about the
    // queue's net effect on capacity, would make the answer depend on where in
    // a batch the call sits.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<BodyRef> spawn(uint32_t world_index, const BodySpawn& body);

    // ---------------------------------------------------------------------
    // despawn -- queue the release of a body's slot.
    //
    // The generation is bumped IMMEDIATELY, so `ref` is dead the moment this
    // returns: a second despawn is not_found rather than a double free, and
    // nothing can address the body during the window before the boundary. The
    // slot itself is released at the boundary, in queue order.
    //
    // CASCADES TO EVERY ROW ATTACHED TO THE BODY (sim/module.hpp's ATTACHED
    // ROWS), by declaration, in walk order: every drag element, IMU, rotor and
    // GNSS receiver -- and any module's attached row -- in the same world whose
    // body_slot names this body is freed too, in ascending slot order within
    // each array, and every per_body row at the body's slot is zeroed. Without
    // the cascade an element would outlive its body, be inert (apply_drag and
    // synthesize_imu both skip rows whose body is not active) and leak its
    // slot -- so a long run with spawn/despawn churn would exhaust capacity
    // while appearing to work.
    //
    // FREEING A ROW ALSO ZEROES ITS per_row CHILDREN -- a sensor's ring window,
    // or a row a module keeps per rotor.
    // ArenaSet zero-fills a freed slot's own bytes, but a sensor's samples live
    // in a SECOND array that is direct-indexed rather than slot-allocated, so
    // nothing else would clear them. Leaving them would break the engine-wide
    // "a freed slot reads as zeroes" invariant, put dead samples in every
    // subsequent snapshot, and hand the next sensor allocated into that slot a
    // ring full of another sensor's history.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> despawn(BodyRef ref);

    // Reserve a drag-element slot and queue its initialization. Same two-phase
    // shape as spawn(). The element's DragBodyRow::body_slot is derived from
    // `ref` as the WORLD-LOCAL index physics/forces.hpp requires.
    [[nodiscard]] Result<DragElementRef> add_drag_element(BodyRef ref, const DragElementSpawn& elem);

    // ---------------------------------------------------------------------
    // add_imu_sensor -- reserve a sensor slot on `ref`'s body and queue its
    // initialization. Same two-phase shape as spawn() and add_drag_element():
    // the slot is reserved immediately (in call order, lowest-free-first), the
    // row is written at the next step boundary, and until then `kind` is
    // sensor_kind::none so the sensor passes skip it.
    //
    // THE SENSOR'S rng STREAM IS SEEDED AT THE BOUNDARY, from the world's
    // registered WorldParams::seed and the sensor's WORLD-LOCAL slot
    // (sensors::imu_noise_stream). World-local, not global, so a world's noise
    // does not depend on where that world sits in the set -- the same property
    // DragBodyRow::body_slot's world-locality protects.
    //
    // VALIDATION (all invalid_argument): rate_divider >= 1; every sigma finite
    // and >= 0; mount_pos finite; mount_orient finite with non-zero length (it
    // is normalized here, so the pass's unit-quaternion precondition holds from
    // the first substep). not_found for a dead or stale BodyRef;
    // capacity_exceeded when the world already holds its declared
    // `capacities.sensors`.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<ImuSensorRef> add_imu_sensor(BodyRef ref, const ImuSensorSpawn& sensor);

    // ---------------------------------------------------------------------
    // add_gnss_sensor -- reserve a GNSS slot on `ref`'s body and queue its
    // initialization. Identical two-phase shape to add_imu_sensor().
    //
    // ⛔ THE ONE THING THIS CALL DECIDES THAT NOTHING CAN CHECK LATER: the
    // Gauss-Markov coefficients are computed at the boundary from
    //
    //     dt = rate_divider * substep_h()          NOT substep_h()
    //
    // because the bias advances ONCE PER EMITTED FIX, on the receiver's own
    // clock, not once per substep. Both kernels say so at the multiply. A
    // receiver at rate_divider = 200 computed on the substep clock would decay
    // 200x too slowly, and NOTHING IN THIS SUITE WOULD CATCH IT: the digests
    // would be self-consistent, both backends would agree bit for bit, and the
    // corpus would pin the wrong number forever.
    //
    //   A CONSTANT COMPUTED FROM THE WRONG CLOCK IS STILL DETERMINISTIC, AND
    //   DETERMINISM IS WHAT THIS SUITE CHECKS.
    //
    // Both inputs are fixed at spawn (`rate_divider` here, `h_` immutable at
    // creation), so the coefficients stay per-sensor constants.
    //
    // VALIDATION (all invalid_argument): rate_divider >= 1; mount_pos finite;
    // every sigma and bias_tau_s finite and >= 0. Spelled `!(x >= 0)` so a NaN
    // REJECTS rather than comparing false on both sides. not_found for a dead
    // or stale BodyRef; capacity_exceeded when the world already holds its
    // declared `capacities.sensors` -- WHICH IS SHARED WITH THE IMU ARRAY ONLY
    // IN ITS DECLARED SIZE, never in its slots: the two arenas are independent,
    // so a world may hold `sensors` IMUs AND `sensors` receivers.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<GnssSensorRef> add_gnss_sensor(BodyRef ref, const GnssSensorSpawn& sensor);

    // ---------------------------------------------------------------------
    // attach_row -- attach one row of a module's array to `body`: THE ONE DOOR
    // for attached rows (module-API stage 4; sim/module.hpp's ArrayDecl). The
    // typed add_drag_element(), add_imu_sensor() and add_gnss_sensor() are
    // fronts over it, and run exactly this sequence:
    //
    //   1. the body ref is checked (not_found for a dead or stale one);
    //   2. the array must be attached (per_body, per_element or per_sensor)
    //      and `spawn` its declared spawn_size; then the module's `validate`
    //      checks the record (invalid_argument for each, the message prefixed
    //      "attach_row: ");
    //   3. capacity: a per_sensor array counts alone against the world's
    //      declared sensors; a per_element array counts against the force-
    //      element budget it shares with every per_element array, rotors and
    //      drag bodies included (capacity_exceeded);
    //   4. the row is reserved, lowest-free-first, and its body_slot written at
    //      once, so the despawn cascade can never mistake it for body 0's;
    //   5. the module's `init` is queued and runs at the next step boundary.
    //
    // A per_body row needs no reservation: it is the body's own slot, and
    // attaching it again queues its init again. not_found for an array no
    // module in this set declares. Rotors refuse
    // the door (invalid_argument): they arrive only with a vehicle, spawn(world,
    // model, where).
    //
    // Despawning the body frees the row (sim/module.hpp's cascade), and a
    // freed row reads as zeroes.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<RowRef> attach_row(BodyRef body, std::string_view array, std::span<const std::byte> spawn);

    // The same, for a typed spawn record: its bytes.
    template <class Spawn>
        requires(!std::is_convertible_v<const Spawn&, std::span<const std::byte>>)
    [[nodiscard]] Result<RowRef> attach_row(BodyRef body, std::string_view array, const Spawn& spawn) {
        static_assert(std::is_trivially_copyable_v<Spawn>, "a spawn record is carried by value through the queue");
        return attach_row(body, array, std::as_bytes(std::span<const Spawn, 1>(&spawn, 1)));
    }

    // A module array's rows in one world, typed: the world's whole partition,
    // free rows included (they read as zeroes), indexed by world-local slot.
    // not_found for an array no module in this set declares; invalid_argument
    // if T is not the array's row size or the world is outside the set. The
    // span is invalidated by nothing short of destroying the Simulation (the
    // arenas never reallocate); its contents change with every step.
    template <class T>
    [[nodiscard]] Result<std::span<const T>> module_rows(std::string_view array, uint32_t world_index) const {
        const Result<ArrayIndex> index = module_array(array);
        if (!index) return std::unexpected(index.error());
        // A device-resident array whose host copy is stale (stage 7, Task C2): a const reader cannot sync, so it refuses.
        if (Result<void> current = check_array_current(array, "module_rows"); !current) {
            return std::unexpected(current.error());
        }
        const Result<ArrayId<T>> typed = arenas_.typed<T>(*index);
        if (!typed) return std::unexpected(typed.error());
        return arenas_.world_slice(*typed, world_index);
    }

    // The same, non-const: a stale device-resident array is synced first (stage 7, Task C2).
    template <class T>
    [[nodiscard]] Result<std::span<const T>> module_rows(std::string_view array, uint32_t world_index) {
        if (Result<void> synced = sync_resident(); !synced) return std::unexpected(synced.error());
        return static_cast<const Simulation&>(*this).module_rows<T>(array, world_index);
    }

    // A configuration table by its declared name (sim/module.hpp's
    // ConfigTableDecl): its floats as built from every registered model, in
    // registration order -- empty until a model is registered. not_found,
    // naming the table, if no module in this set declares it. The span is
    // invalidated by the next register_model(), which rebuilds every table.
    [[nodiscard]] Result<std::span<const float>> config_table(std::string_view name) const;

    // --- model types (Task 18) --------------------------------------------

    // ---------------------------------------------------------------------
    // register_model -- validate a ModelType and add it to this Simulation's
    // registry, returning the id spawn() takes.
    //
    // THE REGISTRY IS CONFIGURATION, NOT STATE, and that has consequences a
    // caller must know:
    //
    //   * IT IS NOT IN THE SNAPSHOT. restore() does not rebuild it, exactly as
    //     it does not rebuild the SDF programs or the material records. A
    //     replay into a fresh Simulation must register the same models, in the
    //     same order, to obtain the same ids -- one more item on
    //     Simulation::restore()'s "what this does not restore" list. A blob
    //     carries the registry's IDENTITY (snapshot v3): the models' fold
    //     (vehicles::model_registry_identity) while every configuration table
    //     is empty, else that fold and every table's contents (L10/L11), and
    //     restore() refuses another -- except an old blob, taken before L10,
    //     whose every body holds contact_set 0 (the sphere it replays as).
    //   * THERE IS NO UNREGISTER. Models are append-only, so an id can never
    //     name a different model than it did when it was issued, which is what
    //     lets ModelTypeId be a bare one-based index with no generation.
    //   * IT IS NOT A STRUCTURAL CHANGE. Nothing about the arenas moves, so
    //     this is not queued and may be called at any time between steps.
    //   * IT REBUILDS EVERY CONFIGURATION TABLE the module set declares
    //     (sim/module.hpp's ConfigTableDecl), from every registered model in
    //     registration order -- the only place a table changes, so no step
    //     ever allocates for one. A table is configuration too: a replay that
    //     registers the same models in the same order builds the same tables.
    //     ALL OR NOTHING (L10): the tables are built into a copy, checked,
    //     uploaded to the device (a bound table, ConfigTableDecl::binding) and
    //     only then committed, so a refusal leaves the registry, every table
    //     and the device as they were.
    //   * A MODEL WITH A CONTACT SET (physics/contact_sets.hpp) gives the
    //     bodies spawn() makes of it its id in BodyState::contact_set; any
    //     other gives 0, the sphere.
    //
    // Codes: invalid_argument (the model does not validate -- reported
    // verbatim from ModelType::validate()), capacity_exceeded (2^32-1 models,
    // which is not a thing that happens; or a table that would pass its
    // declared capacity, naming it -- L11), internal (the contact sets' build
    // broke their row layout, naming the table).
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<ModelTypeId> register_model(vehicles::ModelType model);

    [[nodiscard]] uint32_t model_count() const noexcept {
        return static_cast<uint32_t>(models_.size());
    }

    // The registered model behind an id. The pointer is invalidated by a later
    // register_model(), like StateRegistry::find()'s and for the same reason.
    [[nodiscard]] Result<const vehicles::ModelType*> model(ModelTypeId id) const;

    // ---------------------------------------------------------------------
    // spawn -- manufacture one instance of a registered model.
    //
    // The composed counterpart of spawn(world, BodySpawn): one body from the
    // model's BodyTemplate at `where`'s pose, plus one arena row for every
    // rotor, drag body and IMU mount the model declares, all attached to that
    // body and all released together when it is despawned.
    //
    // SAME TWO PHASES AS EVERY OTHER STRUCTURAL CALL: every slot is RESERVED
    // immediately, in call order, lowest-free-first -- so the returned
    // VehicleRef is usable straight away -- and every row is WRITTEN at the
    // next step boundary. Until then the body is inactive and every element
    // and sensor row is inert (`enabled`/`kind` are 0), so a half-built
    // vehicle can never be stepped.
    //
    // ALL OR NOTHING. The capacity checks below happen BEFORE the first
    // reservation, so a spawn that starts reserving cannot run out; if one
    // somehow failed anyway, every slot already taken is released and the
    // arenas are left exactly as they were (a reserve/release pair leaves the
    // free SET unchanged, which is all alloc_slot() consults -- see
    // state/arenas.hpp's resync note). A failed spawn never leaks a slot and
    // never leaves a half-attached vehicle.
    //
    // THE FORCE-ELEMENT BUDGET IS SHARED. Rotors and drag bodies live in
    // separate arena arrays but count against ONE declared capacity, the
    // world's Capacities::force_elements, because that is what spec §3 calls
    // them both ("ForceElements // rotors -> drag -> lift surfaces"). A world
    // that declares 4 force elements fits one quadrotor's 4 rotors OR 4 drag
    // bodies OR any mix, never 4 of each.
    //
    // VALIDATION (all invalid_argument): world_index in range; a live model
    // id; pos/vel/omega_body finite; orient finite with non-zero length;
    // rotor_omega finite and >= 0 (rotor.hpp: both curves are even in omega,
    // so a negative shaft speed would produce the thrust of its magnitude
    // while the lag drove it further negative); and the body's CENTRE OF MASS
    // (the design origin's pose converted, where contact ejects from) not
    // buried in the world SDF at the model's effective proxy radius, exactly
    // as spawn(world, BodySpawn) and set_body_state() require (one shared
    // predicate) and for the same Baumgarte reason.
    //
    // not_found for a null or out-of-range ModelTypeId. capacity_exceeded when
    // the world cannot fit the body, the force elements or the sensors.
    //
    // THE MODULES' VEHICLE ROWS (module-API stage 4, Task 7). Once every slot
    // is reserved, each module's vehicle_rows hook is called in set order and
    // asks for rows of its own module: the per_body row at the vehicle's body
    // slot, or rows owned by the vehicle's rotors (sim/module.hpp's
    // VehicleRows). Every request is checked before anything is committed; one
    // outside the vehicle, of another module's array, of the wrong record size
    // or of an array with no init refuses the whole spawn (invalid_argument,
    // naming the module and the array) and releases every slot taken. The
    // checked requests are queued after the built-in rows, so their inits run
    // at the same boundary, and the despawn cascade frees them with the body
    // or the rotor they belong to.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<VehicleRef> spawn(uint32_t world_index, ModelTypeId model,
                                           const VehicleSpawn& where);

    // --- inputs -----------------------------------------------------------

    // ---------------------------------------------------------------------
    // set_rotor_commands -- the vehicle input door (spec S6's "command API").
    //
    // Writes `omega_cmd[i]` into the row behind `ref.rotor_slots[i]`, i.e.
    // into the rotor the model declared at index i. Commands are SHAFT SPEEDS
    // IN RAD/S, not normalized throttles and not RPM: rotor.hpp keeps the
    // engine SI throughout, and turning a controller's (collective, roll,
    // pitch, yaw) into four shaft speeds is a mixer's job, one layer up.
    //
    // PERSISTENT, UNLIKE apply_wrench(). A command stays in force until the
    // next call -- it is a row field, not an accumulator -- which is what
    // makes a vehicle hold trim without being re-commanded every step, and
    // what makes it ride every snapshot (rotor.hpp: "omega_cmd rides in the
    // row ... a replay that dropped it would spin every rotor down").
    //
    // Requires the vehicle to be LIVE AND FLUSHED, and reports (not_found)
    // rather than silently losing the command otherwise -- the queued
    // initialization would overwrite it, exactly as apply_wrench()'s would be
    // zeroed. Call step() or flush_structural() first.
    //
    // `omega_cmd.size()` must equal `ref.rotor_count` (invalid_argument
    // otherwise): a partial command is far more likely to be a mixer bug than
    // an intention. Every entry must be finite and >= 0.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> set_rotor_commands(const VehicleRef& ref, std::span<const float> omega_cmd);

    // ---------------------------------------------------------------------
    // The MOTOR ENTRY (K2, the manual-flight slice), host-side at command time, identical on both backends (the kernel only sees omega_cmd).
    //
    // set_motor_commands: one value per rotor in `kind` (rotor_speed rad/s, thrust_n N, throttle 0..1 through the model's throttle_table, the
    // table then the thrust-to-speed map), written as omega_cmd after the armed idle floor and the omega_max cap (vehicles/rotor.hpp's
    // motor_target_omega). set_rotor_commands stays the raw rotor_speed door (no floor, no cap). Refusals, all-or-nothing, no state change:
    // wrong count (invalid_argument naming both), unknown kind, a NaN/negative/infinite value ("every value must be finite and >= 0"; a throttle
    // above 1 is NOT refused, it saturates), and set_rotor_commands' own ref refusals.
    //
    // set_armed: the armed flag, one 0/1 lane on every rotor row of the vehicle (registered state: it rides every snapshot). Arming lifts the
    // current omega_cmd to the idle floor; disarming sets omega_cmd to 0. Asking for the state it already has changes nothing. A vehicle with no
    // rotors is refused by name (the flag lives on the rotor rows).
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> set_motor_commands(const VehicleRef& ref, vehicles::MotorCommandKind kind, std::span<const float> values);
    [[nodiscard]] Result<void> set_armed(const VehicleRef& ref, bool armed);

    // ---------------------------------------------------------------------
    // apply_wrench -- accumulate an external force and torque onto a body.
    //
    // The v1 input door: the replay corpus's "input script" applies forces
    // through this, and it is what a controller will use until the RotorElement
    // command path (Task 17) exists.
    //
    // FRAMES, per state/layout.hpp's accumulator ruling: `world_force` is WORLD
    // frame, `body_torque` is BODY frame. They do not share a frame and that
    // asymmetry is intentional.
    //
    // CONSUMED BY THE NEXT SUBSTEP ONLY. Integrate clears both accumulators at
    // the end of every substep, so a wrench applied between steps acts for
    // substep 0 of the next step and then is gone. That is the honest reading
    // of an accumulator, and a caller wanting a sustained force applies it each
    // step (or, from Task 17, models it as a force element).
    //
    // Requires the body to be LIVE AND ACTIVE -- i.e. its spawn has been
    // flushed. A wrench on a still-queued body would be written into the slot
    // and then zeroed by the pending initialization, so it is reported
    // (not_found) rather than silently lost.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> apply_wrench(BodyRef ref, glm::vec3 world_force, glm::vec3 body_torque);

    // ---------------------------------------------------------------------
    // set_body_state -- re-pose a live body at a step boundary, without
    // despawning it, so its refs and attached rows survive (a training host's
    // world reset; docs/design/core/2026-10-13-set-body-state-design.md).
    //
    // THE BODY ROW'S OWN FRAME: pos is the centre of mass (world, m), orient is
    // body -> world (principal axes), vel is world (m/s), omega_body is BODY
    // frame (rad/s) -- what body() returns and BodySpawn takes. NOT
    // VehicleSpawn's design frame: for a vehicle, pass `ref.body` and read
    // body(), not vehicle_state(). The setter matches the getter.
    //
    // THE QUATERNION IS STORED AS GIVEN, never normalized (spawn normalizes, and
    // reusing that step would make body() return something other than what was
    // set). It must be finite with |q| = sqrt(dot(q, q)), in fp32, within
    // 1 +/- 2e-6: deliberately looser than Kat's binding double check at
    // 1 +/- 1e-6, so nothing Kat accepts is refused here. One substep runs on a
    // q up to 2e-6 off unit length; Integrate renormalizes on the way out.
    //
    // WHEN: at any step boundary, which is every call a caller can make
    // (flush_structural()'s note). An input, like set_rotor_commands(): a
    // replay applies the same call at the same tick. A mid-run set clears the
    // body's history (below), so it is not promised to be a no-op.
    //
    // WRITES pos, orient, vel and omega_body, and zeroes specific_force, which
    // reads 0 until the next step, as a spawn's does. It CLEARS THE BODY'S
    // CONTACT AND SOLVER HISTORY: today that is specific_force alone (there is
    // no manifold, warm start, sleep counter or CCD state). A later per-body
    // cache owes a clear here, and joins the census beside mark_vulkan_dirty()'s
    // below. A developer module's per-body history is that developer's to
    // clear.
    //
    // KEEPS mass, inv_inertia_diag, proxy_radius and flags, and force_acc and
    // torque_acc: a wrench applied before the set still acts on the next
    // substep (spawn, by contrast, zeroes both). KEEPS EVERY ATTACHED ROW,
    // untouched -- IMU and GNSS rows (stream, bias, phase, last_index) and their
    // rings, drag and rotor rows, any module's rows -- and the generation, the
    // tick and the queue. It draws nothing, advances no stream, writes no
    // sample and queues no op. The next snapshot() carries the set state, and
    // the next step() re-uploads the GPU mirror.
    //
    // ALL OR NOTHING: every check runs before the first write. Refusals, in
    // this order:
    //   invalid_argument  the Simulation is poisoned (see step()), with
    //                     step()'s text verbatim -- the first mutator to refuse
    //                     while poisoned;
    //   not_found         a null, stale, foreign or despawn-queued ref, with
    //                     body()'s messages;
    //   invalid_argument  a non-finite pos, vel or omega_body;
    //   invalid_argument  orient non-finite, or |q| outside 1 +/- 2e-6;
    //   not_found         a body spawned but not yet flushed: its queued init
    //                     would overwrite the set (apply_wrench()'s rule);
    //   invalid_argument  a pose buried in the world SDF: exactly spawn()'s
    //                     predicate and threshold (one shared function), at the
    //                     body's effective proxy radius, with spawn()'s message.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> set_body_state(BodyRef ref, glm::vec3 pos, glm::quat orient, glm::vec3 vel,
                                              glm::vec3 omega_body);

    // lock_translation / unlock -- hold a body's translation on the chosen world axes at the position it has NOW
    // (module API stage 6; spec section 9; sim/module.hpp's lock_module()). `axes` is a mask of physics::kLockAxisX,
    // Y and Z, 1 to 7. The anchor is taken at this call; the lock row is written at the next step boundary, by
    // attach_row's queued init, and Integrate then holds pos at the anchor, vel at 0 and the specific force at -g on
    // those axes, bitwise, on both backends. Rotation stays free. unlock() queues the free row. Refusals, each
    // before any write:
    //   unavailable       the set holds no `lock` module (L6: never left silently unlocked);
    //   invalid_argument  the Simulation is poisoned, or `axes` is outside 1..7;
    //   not_found         a dead, stale or foreign ref, and a body spawned but not yet flushed.
    // set_body_state() refuses a body that is locked, and one whose lock or unlock is still queued, until the
    // boundary: Integrate would snap the pose back (decision 6 of the stage 6 plan).
    [[nodiscard]] Result<void> lock_translation(BodyRef ref, uint32_t axes);
    [[nodiscard]] Result<void> unlock(BodyRef ref);

    // set_body_shape -- give a live body a contact shape (L68; physics/rigid_contact.hpp), or clear it with ShapeDesc{}. The shape row
    // is written at once, resolved and validated before any write. Refusals: unavailable when the set holds no rigid_contact
    // module (sim/module.hpp's rigid_contact_module()); invalid_argument for a description compile_shape() refuses, naming it;
    // not_found for a dead, stale or foreign ref and for a body spawned but not yet flushed. Mass and inertia stay the caller's
    // (BodySpawn; physics::box_inv_inertia() is a helper). A sphere rolls on: there is no rolling resistance.
    [[nodiscard]] Result<void> set_body_shape(BodyRef ref, const physics::ShapeDesc& shape);
    // The body's shape row as the arena holds it (all zero: no shape). A diagnostic: it copies.
    [[nodiscard]] Result<physics::ShapeRow> body_shape_row(BodyRef ref) const;

    // --- snapshot / restore -----------------------------------------------

    // ---------------------------------------------------------------------
    // snapshot -- the registry walk, at the current tick.
    //
    // Refuses (invalid_argument) while the structural queue is non-empty: the
    // queue is not part of the walk (spec §4 makes restore FLUSH it), so
    // snapshotting over pending ops would silently drop them and leave the
    // restored set holding reserved-but-never-initialized slots. Call step() or
    // flush_structural() first.
    //
    // Refuses (invalid_argument) while the Simulation is poisoned by a misused
    // view (see step()), with step()'s text: no blob of the invalid state can
    // exist, so a restore always restores state from before the fault.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<SnapshotBlob> snapshot() const;
    [[nodiscard]] Result<SnapshotBlob> snapshot();  // syncs the resident arrays first (stage 7, Task C2)

    // ---------------------------------------------------------------------
    // restore -- overwrite all state from a blob, and reset the clock to it.
    //
    // Uses the ArenaSet overload of spade::restore(), never the registry-level
    // one: the registry-level primitive leaves each arena's derived free lists
    // and live counts describing the PRE-restore population, so the next
    // allocation silently diverges from the uninterrupted run
    // (state/snapshot.hpp says so, and test_snapshot.cpp pins the divergence).
    //
    // Also, per spec §4's "Restore = reverse + structural-queue flush", the
    // pending queue is DISCARDED: it describes changes to a state that is being
    // replaced.
    //
    // THE ARENA RESTORE IS ALL-OR-NOTHING: every check -- schema hash, section
    // table, every declared length, every section against its registry entry --
    // happens before the first byte is written, so a rejected blob leaves the
    // arenas, the tick and the queue exactly as they were. The bookkeeping that
    // FOLLOWS a successful restore (tick, queue, scratch, view rebuild) is not
    // itself transactional; the view rebuild is the only part that can report an
    // error at all, and only by way of an array lookup that cannot fail on a set
    // this object registered itself. Stated rather than claimed away.
    //
    // ---------------------------------------------------------------------
    // BACKEND IS NOT PART OF REPLAY IDENTITY (S6 Task 9).
    //
    // ReplayConfig (above) pins exactly three numbers into every blob --
    // dt_ns, substeps, config_hash -- and compute::BackendKind is deliberately
    // NOT a fourth. A blob taken from a cpu-backend Simulation restores into a
    // vulkan-backend one, and a blob taken from a vulkan-backend Simulation
    // restores into a cpu-backend one, exactly as freely as either restores
    // into a same-backend Simulation with a matching (dt_ns, substeps,
    // config_hash) -- restore() has no code path that even reads which
    // backend produced a blob, let alone rejects a mismatch.
    //
    // WHY THAT IS THE RIGHT CONTRACT AND NOT A GAP. Registered state (what a
    // blob carries) is backend-independent by construction: BodyState, the
    // rng streams, the sensor rings and every other array in the walk mean
    // the same thing regardless of which schedule wrote them. BackendKind
    // selects an EXECUTION STRATEGY for the steps that follow a restore, not
    // a fact about the state itself -- the same distinction WorldConfig (this
    // class's own private struct, just below) draws between configuration and
    // state, one level down: nothing about "which engine will step this next"
    // belongs in the snapshot any more than the SDF program does.
    //
    // WHAT GOVERNS CONTINUATION ACROSS THE SWITCH, since it is worth being
    // precise about what restore()'s ACCEPTANCE does and does not promise. A
    // same-backend resume is bit-identical to the uninterrupted run (the
    // determinism guarantee this class's own header states). A CROSS-backend
    // resume is not, and is not supposed to be: continuing on the other
    // backend from that point onward is subject to the SAME CPU<->GPU parity
    // bands (engine/testing/parity.hpp) that govern a live comparison of the
    // two backends over the same scenario -- the divergence is the identical
    // <= 2.5-ulp div/sqrt source parity.hpp's header explains, not a new one
    // restore() introduces. tests/test_gpu_invariance.cpp's
    // CpuSnapshotRestoresIntoVulkanAndContinuesWithinBands and
    // VulkanSnapshotRestoresIntoCpuAndContinuesWithinBands are the two
    // directions of that claim, checked.
    //
    // ---------------------------------------------------------------------
    // WHAT THIS DOES NOT RESTORE -- AND WHAT IT NOW DETECTS INSTEAD.
    //
    // CONFIGURATION IS STILL NOT RESTORED, and cannot be: the SDF programs, the
    // material, grid and turbulence records, the environment and the step
    // decomposition all come from the (WorldSetDesc, dt_ns, substeps) THIS
    // Simulation was created with, and a blob carries none of them. Neither is
    // the MODEL REGISTRY (register_model(); the caller re-registers the same
    // models in the same order before restoring -- and since snapshot format
    // v3 that is CHECKED: see the model-registry identity below).
    //
    // WHAT CHANGED (ticket M-1) IS THAT A MISMATCH IS NO LONGER SILENT. The
    // `replay_config` array (see ReplayConfig above) carries this run's
    // (dt_ns, substeps, config_hash) as registered state, so it is in every
    // blob. Before a single arena byte is written, this function locates that
    // section in the blob and compares its WHOLE PAYLOAD, byte for byte,
    // against the LIVE registered array -- every world's row and every reserved
    // lane, not merely the three named fields, because the restore would
    // overwrite all of them. Any difference is invalid_argument, naming which
    // of the three diverged (or saying plainly when the difference lies outside
    // them). The old contract -- "pairing a blob with the (WorldSetDesc,
    // dt_ns, substeps) it came from is the caller's contract" -- has therefore
    // shrunk to "pair the blob with a COMPATIBLE world set", and that is now
    // enforced rather than merely documented.
    //
    // THE LAYERS OF CHECK, and why none of them subsumes another:
    //   * WORLD COUNT and the schema hash catch a SHAPE mismatch -- different
    //     arrays, element sizes, capacities or world count. They say nothing
    //     about VALUES, so two sets differing only in restitution pass them
    //     both, byte for byte.
    //   * The config check catches exactly that: SAME SHAPE, DIFFERENT
    //     PHYSICS. It is a hash comparison, so it names the field, not the
    //     difference. It DEFERS to the shape verdict -- when the schema hash
    //     already disagrees it stands down, because "array 'bodies': shape 2x5
    //     in the blob, 2x4 in the registry" is a more useful sentence than
    //     "you paired the wrong blob". So the only blob it can reject is one
    //     the state layer would have accepted.
    //   * The configuration identity (module-API plan stage 1) catches a blob
    //     taken under another module set, module version or schedule: the
    //     snapshot header's configuration_identity must equal schedule().identity,
    //     or the restore is invalid_argument naming the module set.
    //   * The model-registry identity (snapshot format v3) catches a blob taken
    //     under other models, versions or registration order: the header's
    //     model_registry_identity must equal vehicles/model_identity.hpp's fold of
    //     this Simulation's registry, or the restore is invalid_argument naming
    //     the model registry.
    //   * The blob parse and the section-by-section match catch a corrupt or
    //     foreign blob. All of these run before anything is written.
    //
    // WHAT IT STILL CANNOT CATCH, stated rather than claimed away: a
    // Simulation created from a desc that hashes the same is accepted, which is
    // what a 64-bit identity means (see world_set.hpp's "not cryptographic"
    // note); and the model registry, above.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> restore(const SnapshotBlob& blob);

    // --- reseed -------------------------------------------------------------

    // ---------------------------------------------------------------------
    // reseed -- rewrite every world's rng root from a new SCENE seed, in
    // place, and re-derive everything that had already cached a stream from
    // the old one (engine design Addendum A3's second conformance case).
    //
    // This is what a training loop calls between episodes: same world set,
    // same arenas, same roster, same model registry, same refs -- a fresh
    // draw of every stochastic system. The alternative, destroying the
    // Simulation and create()ing another one from a WorldSetDesc carrying new
    // seeds, reallocates every arena, forgets every registered model and
    // invalidates every BodyRef, which is a great deal of ceremony for "give
    // me different weather".
    //
    // THE DERIVATION IS replicate()'s, VERBATIM:
    //
    //     WorldParams::seed = splitmix64(scene_seed ^ fnv1a64("world") ^ w)
    //
    // -- the same expression sim/world_set.cpp's replicate() computes, under
    // the same pinned kWorldSeedDomainTag, over the same world INDEX. The
    // equality is the point rather than a
    // coincidence: a set reseeded to S is seed-for-seed the set
    // `replicate(prototype, N, S)` would have built, so "reseed this set" and
    // "rebuild it with a new scene seed" cannot drift apart. It also inherits
    // the stream derivation's domain separation unchanged -- adding a fifth world does not
    // perturb the first four's roots.
    //
    // ---------------------------------------------------------------------
    // WHAT IT REWRITES
    //
    // The world seed is NOT read by the step loop. It is read ONCE by each
    // system that derives a stream from it, and from then on the DERIVED
    // STREAM is the live state -- which makes rewriting the seed only half a
    // reseed. Every cached derivation has to be re-derived too:
    //
    //   1. WorldParams::seed itself (state/layout.hpp) -- THE AUTHORITY, and
    //      the only place a seed is stored. WorldConfig deliberately holds no
    //      copy (see its "NO `seed` MEMBER" note below), which is exactly what
    //      makes this a single write rather than a two-place update that could
    //      half-fail. create() is the only other writer.
    //   2. EVERY STREAM THE MODULE SET DECLARES (sim/module.hpp's SEEDED
    //      STREAMS; schedule().streams), re-derived per world AFTER the seed
    //      write by the stream's own reseed function: a per_world stream's
    //      row, and every LIVE row of a slot-allocated stream's array -- live
    //      by the slot->world map, so a free row stays zero -- from
    //      (WorldParams::seed, WORLD-LOCAL slot). So a row that predates the
    //      reseed draws from the new stream exactly like one added after it,
    //      and a world's noise still does not depend on where that world sits
    //      in the set. create() runs the same walk after its seed write. The
    //      standard set declares three, in this order: dryden (dryden_init,
    //      which also places the filter on its stationary distribution, so
    //      the world starts gusty), sensor.imu and sensor.gnss (each live
    //      row's `noise`); sim/standard_modules.cpp has them.
    //
    // THERE IS NO HAND-KEPT LIST. Until 2026-10-02 this comment counted
    // "exactly three" seed sites, and reseed()'s body was one block per site;
    // GNSS was a fourth, and nothing failed (the A3 worlds carry no receiver).
    // Now a module's stream is reseeded because it is declared, with no edit
    // here: compile_schedule refuses a tag declared twice in the set (two
    // modules would draw the same numbers) or the "world" tag, and an init
    // that derives a stream calls the declared reseed function to do it, so
    // the two derive it one way (TD-9). ModuleStreams.* pin both, and
    // Imu.ReseedRederivesALiveSensorsStream... and GnssReseed.Reseed
    // RederivesAReceiversNoiseStream check the built-ins' streams directly.
    //
    // THE ONE WRITE TO A BIAS: a sensor row whose turn-on sigma (IMU `turn_on_sigma_a`/`_g`, per channel) or flag (GNSS `turn_on_bias`) is set starts that
    // bias afresh from the turn-on stream at every reseed, because a reseed is where a batch's next episode begins (genesis blob, replayed spawns, then
    // reseed(scene_seed)) and each episode is to have its own offset. A row with none of them set is as described next.
    //
    // WHAT IT DOES NOT TOUCH: THE PAST. Ring contents, ring cursors
    // (last_index), rate-divider phase and the accumulated bias states all
    // stay exactly as they are. A RESEED CHANGES THE FUTURE DRAWS, NOT THE
    // HISTORY: unpolled samples are readings that genuinely happened and a
    // caller is still entitled to them, and rewinding a bias state would
    // invent a different past for a sensor that is physically the same device.
    // Body state, rotor state, the tick, the model registry and the arenas'
    // shape are untouched for the same reason -- this call is about
    // randomness and nothing else.
    //
    // Refuses (invalid_argument) while the structural queue is non-empty,
    // mirroring snapshot() and for a related reason: a queued op carries its
    // own seeding (init_imu_row derives its stream from the WorldParams row AT
    // FLUSH TIME) while a queued despawn's rows are still allocated, so the
    // outcome of a reseed issued over a pending queue would depend on how the
    // two interleave rather than on the state alone. Requiring an empty queue
    // makes a reseed a function of the FLUSHED state and the scene seed, full
    // stop. Call step() or flush_structural() first.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> reseed(uint64_t scene_seed);

    // ---------------------------------------------------------------------
    // set_world_wind -- set one world's MEAN wind, world frame, m/s, signed (L46). It writes the world's registered WorldParams.wind
    // row (the row every pass reads: the standard set's dryden.sample adds its gust to it) and marks the device mirror dirty, so
    // the next step() uploads it on Vulkan. It takes effect at the NEXT step(): every substep of that step, and of every later
    // one, reads the set value (Dryden still adds its gust on top); nothing already computed is touched.
    //
    // WHAT A SET IS. The live wind is STATE: it is in the arenas, so a snapshot after a set carries it, restore() brings it back,
    // and state_digest() folds it (setting a different value moves the digest, setting the value a world already has moves none).
    // The wind AT CREATION is IDENTITY and stays what it was: config_hash(WorldSetDesc) folds env.wind once, into the
    // replay_config row, and a set does not change it, so a blob taken after a set restores into a set created with the original
    // wind. The engine keeps no input log; a mid-run set is an INPUT the caller applies, and a replay applies it again at the same
    // tick (a Scenario's `input` hook, testing/replay.hpp). A replay resumed from a snapshot taken after the set does not need it
    // again.
    //
    // WHAT IT DOES NOT MOVE. The LBM inflow does not follow: the airflow tier's inlet takes the wind it was configured with, not
    // this row. A body, a rotor, a ring and the tick are untouched.
    //
    // Refuses (invalid_argument), and a refusal changes nothing, not a component of the row: a `world_index` outside the set, and
    // a non-finite component of `wind` ("wind.x", "wind.y" or "wind.z" in the text). Each text opens with "set_world_wind:".
    // No queue rule: unlike reseed(), nothing a queued op does reads the wind at flush time.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<void> set_world_wind(uint32_t world_index, glm::vec3 wind);

    // --- state inspection --------------------------------------------------

    // The whole state, for snapshots, digests and tests. Const protects the
    // arena DESCRIPTORS, not the bytes (state/registry.hpp).
    // HAZARD (stage 7, Task C2): this const form returns the host's bytes as they stand, so on a Vulkan set with a device-resident
    // array it hands out STALE bytes after a step, silently. Use it only where no array is resident; a const reader that might
    // see one calls checked_arenas(), which refuses by name. The non-const arenas() syncs.
    [[nodiscard]] const ArenaSet& arenas() const noexcept { return arenas_; }
    // The non-const form syncs the device-resident arrays first (stage 7, Task C2). It returns a reference, so it cannot report a
    // failed sync: resident_current() says whether the sync happened. The const form is the host's view as it stands.
    [[nodiscard]] const ArenaSet& arenas() noexcept {
        (void)sync_resident();
        return arenas_;
    }
    // The checked door for a const reader (stage 7, Task C2): the arenas, or `unavailable` naming the stale device-resident
    // array and sync_resident() when the host copy is stale. The same shape as testing::checked_state_digest().
    [[nodiscard]] Result<std::reference_wrapper<const ArenaSet>> checked_arenas() const {
        if (Result<void> current = check_resident_current("arenas"); !current) return std::unexpected(current.error());
        return std::cref(arenas_);
    }

    // Handy typed accessors for the two arrays a caller is likely to read back.
    [[nodiscard]] Result<std::span<const BodyState>> world_bodies(uint32_t world_index) const;
    [[nodiscard]] Result<const BodyState*> body(BodyRef ref) const;

    // A vehicle's state in its DESIGN frame (drone-builder DBP-47): the design
    // origin's world position and velocity, the design-to-world orientation, and
    // the angular rate in design axes -- the inverse of the conversion spawn()
    // applies (sim/design_frame.hpp). For a model whose frames coincide this is
    // the body row's pos, orient, vel and omega_body, bit for bit.
    // invalid_argument for a ref with no model (vehicle_ref_at() returns those)
    // or a stale body, with model()'s and body()'s own messages.
    [[nodiscard]] Result<FrameState> vehicle_state(const VehicleRef& vehicle) const;
    [[nodiscard]] Result<uint32_t> live_body_count(uint32_t world_index) const;

    // The world's OWN declared body capacity -- what spawn() enforces, which is
    // NOT the same number as world_bodies(w).size(): that is the arena
    // PARTITION size, and the two are allowed to differ. A caller planning a
    // bulk spawn needs the enforced one, so it is the one exposed.
    // Errors: not_found for an out-of-range world index.
    [[nodiscard]] Result<uint32_t> body_capacity(uint32_t world_index) const;

    // ---------------------------------------------------------------------
    // The live BodyRef occupying a world-local body slot, or not_found if that
    // slot is free.
    //
    // The state-first door to a ref, as opposed to spawn()'s ref-first one. It
    // exists because a ref captured before a snapshot is STALE after a restore
    // -- the restore rewinds the generation counters along with everything else
    // -- so anything that has to work across a replay resume point (an input
    // script, a tool, an editor selection) must be able to re-derive its refs
    // from the state it is looking at rather than from a variable it kept.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<BodyRef> body_ref_at(uint32_t world_index, uint32_t local_slot) const;

    // ---------------------------------------------------------------------
    // vehicle_ref_at -- the VEHICLE analog of body_ref_at(): a live VehicleRef
    // re-derived from the state alone, with no memory of the spawn that
    // produced it (ticket T18-M2).
    //
    // WHY IT HAS TO EXIST. A VehicleRef captured before a snapshot is STALE
    // after a restore, for exactly body_ref_at's reason -- the restore rewinds
    // the generation counters with everything else -- and a vehicle's ref
    // carries MORE than a body's: the rotor and sensor slots its commands are
    // addressed through. So an input script that commands rotors across a
    // replay resume point cannot hold a ref; it has to be able to ask the
    // state which vehicle is which. That is this function.
    //
    // ---------------------------------------------------------------------
    // WHAT `vehicle_ordinal` COUNTS, precisely, because it is NOT a slot.
    //
    // A VEHICLE, IN THE STATE, IS A LIVE BODY THAT OWNS AT LEAST ONE ROTOR
    // ROW. There is no "is a vehicle" flag anywhere -- a model type is
    // configuration, not registered state (see register_model), so the rotor
    // rows naming a body are the only evidence in the walk that the body was
    // manufactured from one. A rotorless model is therefore INVISIBLE here and
    // deliberately so: nothing distinguishes its instance from a bare body
    // with a drag element bolted on, and inventing a distinction would mean
    // inventing state.
    //
    // THE ORDINAL IS THE POSITION IN ASCENDING WORLD-LOCAL BODY SLOT ORDER
    // among those vehicles, 0-based. Slots are allocated lowest-free-first in
    // call order (spawn()), so on an UNFRAGMENTED partition -- one that has
    // seen no despawn -- that is exactly CREATION ORDER, which is the sense in
    // which "vehicle 1" means "the second vehicle this scenario spawned into
    // this world" and survives a restore.
    //
    // WHERE THAT EQUIVALENCE ENDS, stated rather than left to be discovered:
    // a despawn renumbers. The vehicle whose despawn is queued stops being
    // live the moment despawn() returns (the generation parity says so, and
    // this function honours it exactly as body_ref_at does), so every vehicle
    // after it in the world moves down one ordinal, and a later respawn into
    // the freed slot lands wherever that slot sits rather than at the end.
    // body_ref_at's addressing does not renumber, because a SLOT is an
    // address; an ordinal is a census. A caller that despawns vehicles and
    // needs stable addressing wants the body slot, not this.
    //
    // ROTOR AND SENSOR ORDER IS ASCENDING SLOT ORDER, which is the model's
    // DECLARATION order under the same unfragmented-arena condition and for
    // the same reason (spawn() reserves a model's rotors in declaration
    // order). VehicleRef's own header note explains why the spawn path carries
    // the slots inline rather than re-deriving them this way: after churn the
    // free list can hand a vehicle's four rotors non-contiguous slots, and
    // then "ascending slot order" and "declaration order" part company. That
    // caveat is inherited here in full -- this function is the resume door,
    // not a replacement for the ref spawn() returned.
    //
    // `model` IS LEFT NULL, and that is not an oversight. The model registry
    // is configuration: it is not in any blob, restore() does not rebuild it,
    // and no ModelTypeId appears anywhere in the state -- so there is nothing
    // to read it back from, and guessing (by matching live rotor rows against
    // registered models) would hand back a plausible answer that is sometimes
    // wrong. Nothing in the engine reads VehicleRef::model today; every entry
    // point that takes a VehicleRef validates `body` and indexes the slots.
    //
    // COST: O(bodies * elements) in the world's declared capacities. It is a
    // query -- a resume, a tool, an editor selection -- never a step-path
    // call, and it is spelled for clarity accordingly.
    //
    // Codes: invalid_argument for a world index outside the set; not_found
    // when the world holds fewer than `vehicle_ordinal + 1` live vehicles;
    // internal if a body somehow owns more rotors or sensors than a model may
    // declare (vehicles::kMaxModelRotors / kMaxModelImuMounts), which the
    // spawn path makes unreachable.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<VehicleRef> vehicle_ref_at(uint32_t world_index,
                                                    uint32_t vehicle_ordinal) const;

    // This world's runtime parameter row (gravity, wind, density, seed, and the
    // body_count mirror). Read-only: WorldParams is written by create() and by
    // the structural-queue application, nowhere else.
    [[nodiscard]] Result<const WorldParams*> world_params(uint32_t world_index) const;

    // What the air is doing in this world at `pos`, as the ForceElements pass
    // samples it: density from the WorldParams row, wind = the row's mean wind
    // plus the world's current Dryden gust. Position-independent today (Dryden
    // is a point model). A read, never an advance: it reflects the filter as
    // the last completed step left it, on either backend (the Vulkan path reads
    // back into the arenas after every step()). invalid_argument for a world
    // index outside the set.
    [[nodiscard]] Result<MediumSample> sample_medium(uint32_t world_index, glm::vec3 pos) const;

    // A world's field sample row as the last substep left it (module-API stage
    // 3): the compiled schedule's field_stride floats, the built-ins at the
    // offsets in physics/field_row.hpp, every other field at its registry
    // offset. A diagnostic -- it copies -- for tests that check a provider
    // wrote what a reader then read. invalid_argument for a world outside the
    // set. On Vulkan it reads the device's row back: the built-in prefix only.
    [[nodiscard]] Result<std::vector<float>> field_samples(uint32_t world_index) const;

    // --- sensors ----------------------------------------------------------

    // ---------------------------------------------------------------------
    // poll_imu -- the samples this sensor has produced since `since_index`
    // that are still resident in its fixed-depth ring (sensors/rings.hpp has
    // the full semantics).
    //
    // Copies into `out` and returns a span over the filled prefix, oldest
    // first, together with the index to pass back next time and how many
    // samples were LOST to the ring's wrap. Pass `since_index == 0` to mean
    // "everything you have" -- sample indices start at 1.
    //
    // `out` should hold at least sensors::kRingDepth entries to drain the ring
    // in one call; a shorter buffer returns the oldest samples that fit and
    // stops `next_since` there, so nothing is skipped.
    //
    // not_found for a slot that is not allocated. A sensor whose spawn has not
    // been flushed yet is legal and simply has nothing to report.
    //
    // NOTE that a SampleIndex is meaningful only within one uninterrupted run:
    // a snapshot restore rewinds the rings along with everything else, so a
    // caller resuming across one re-polls from 0 (or snapshots its own cursor
    // alongside the blob).
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<ImuPoll> poll_imu(ImuSensorRef ref, sensors::SampleIndex since_index,
                                           std::span<sensors::ImuSample> out) const;

    // This sensor's table row -- its mount pose, its configured sigmas, and its
    // live bias/phase/stream/cursor state. Read-only: the row is written by the
    // structural queue and by the sensor passes, nowhere else.
    [[nodiscard]] Result<const sensors::ImuSensorRow*> imu_sensor(ImuSensorRef ref) const;

    [[nodiscard]] Result<uint32_t> live_imu_sensor_count(uint32_t world_index) const;

    // ---------------------------------------------------------------------
    // poll_gnss -- the fixes this receiver has produced since `since_index`
    // that are still resident in its fixed-depth ring. Same semantics as
    // poll_imu(), over the same generic ring_poll<T>.
    //
    // ⚠ A RECEIVER'S RING COVERS FAR MORE WALL TIME THAN AN IMU'S, and the
    // depth is the same: at rate_divider >> 1 a fix is emitted rarely, so
    // kRingDepth fixes span rate_divider x kRingDepth substeps. A caller that
    // polls on the IMU's schedule will find nothing most of the time, and that
    // is not an error -- `lost` stays 0 and `next_since` does not move.
    // ---------------------------------------------------------------------
    [[nodiscard]] Result<GnssPoll> poll_gnss(GnssSensorRef ref, sensors::SampleIndex since_index,
                                             std::span<sensors::GnssFix> out) const;

    // poll_gnss plus the WGS84 coordinates of each fix (L85 SP-3): geodetic[i] is the latitude and longitude in degrees and the height in
    // metres above the ellipsoid of out[i], for the n fixes the poll returns, converted from the fix's stored (noisy) position by the
    // world's anchor. Nothing is drawn from the noise stream and the ring is not touched. `geodetic` must hold at least out.size()
    // elements (invalid_argument). unavailable, naming the missing anchor, when this receiver's world has none: a plain world never
    // reports coordinates, so zeros cannot be mistaken for a place.
    [[nodiscard]] Result<GnssPoll> poll_gnss_geodetic(GnssSensorRef ref, sensors::SampleIndex since_index,
                                                      std::span<sensors::GnssFix> out,
                                                      std::span<geo::Geodetic> geodetic) const;

    // This receiver's table row -- its lever arm, its configured sigmas, its
    // two derived coefficients, and its live bias/phase/stream/cursor state.
    // Read-only: the row is written by the structural queue and by the
    // sensor passes, nowhere else.
    [[nodiscard]] Result<const sensors::GnssSensorRow*> gnss_sensor(GnssSensorRef ref) const;

    [[nodiscard]] Result<uint32_t> live_gnss_sensor_count(uint32_t world_index) const;

    // --- rotors -----------------------------------------------------------

    // One of a vehicle's rotor rows, by the model's declaration index --
    // its live shaft speed, the command in force, and the parameters the model
    // gave it. Read-only: a rotor row is written by the structural queue, by
    // set_rotor_commands() and by the RotorElement pass, nowhere else.
    //
    // not_found for a dead vehicle or a slot whose spawn is not yet flushed;
    // invalid_argument for an index at or above ref.rotor_count.
    [[nodiscard]] Result<const vehicles::RotorRow*> rotor(const VehicleRef& ref, uint32_t index) const;

    [[nodiscard]] Result<uint32_t> live_rotor_count(uint32_t world_index) const;

    // The array ids, for a caller walking the arenas directly (the replay
    // digest does). Stable for the lifetime of the Simulation.
    [[nodiscard]] ArrayId<BodyState> bodies_array() const noexcept { return bodies_id_; }
    [[nodiscard]] ArrayId<physics::DragBodyRow> drag_elements_array() const noexcept { return drag_id_; }
    [[nodiscard]] ArrayId<sensors::ImuSensorRow> imu_sensors_array() const noexcept { return imu_id_; }
    [[nodiscard]] ArrayId<sensors::ImuSample> imu_ring_array() const noexcept { return imu_ring_id_; }
    [[nodiscard]] ArrayId<vehicles::RotorRow> rotors_array() const noexcept { return rotors_id_; }
    [[nodiscard]] ArrayId<ReplayConfig> replay_config_array() const noexcept { return replay_config_id_; }
    [[nodiscard]] ArrayId<sensors::GnssSensorRow> gnss_sensors_array() const noexcept { return gnss_id_; }
    [[nodiscard]] ArrayId<sensors::GnssFix> gnss_ring_array() const noexcept { return gnss_ring_id_; }

private:
    // What one world's passes read that is not per-body state. Copied from the
    // WorldInstanceDesc at create() and immutable thereafter -- configuration,
    // not state, which is precisely why none of it is in the snapshot.
#if defined(_MSC_VER)
#pragma warning(push)
    // C4324: "structure was padded due to alignment specifier". ContactParams
    // and GridParams are alignas(16) because they are std430 records the S6
    // device buffers mirror, so ANY host aggregate that holds one inherits
    // their alignment and gains tail padding. That is the intended cost of
    // single-sourcing the layout, and it costs nothing here -- this struct is
    // a description, never uploaded, never hashed and never snapshotted. Same
    // disable, same reason, as state/layout.hpp's WorldParams and
    // sim/world_set.hpp's WorldInstanceDesc.
#pragma warning(disable : 4324)
#endif
    struct WorldConfig {
        SdfProgram sdf;
        DrydenParams turbulence{};
        physics::ContactParams contacts{};
        physics::GridParams grid{};
        uint32_t declared_body_capacity = 0;     // the world's OWN capacity, enforced at spawn
        uint32_t declared_element_capacity = 0;  // ditto, for force elements
        uint32_t declared_sensor_capacity = 0;   // ditto, for sensors
        uint32_t declared_camera_capacity = 0;   // ditto, for cameras (Capacities::cameras)
        uint32_t declared_camera_pixels = 0;     // ditto: the pixels all the cameras together may render (Capacities::camera_pixels)
        uint32_t declared_keypoint_groups = 0;   // ditto: whether a camera may carry the keypoint channel (Capacities::keypoint_groups)
        // The regions placed in this world (stage 7 D2), resolved against the schedule's: `region` indexes
        // CompiledSchedule::regions. Empty for every world today.
        struct PlacedRegion {
            uint32_t region = 0;
            glm::vec3 lo{0.0f};
            glm::vec3 hi{0.0f};
        };
        std::vector<PlacedRegion> regions{};

        // NO `seed` MEMBER, deliberately. The world's rng root lives in the
        // registered WorldParams row and nowhere else. A copy here would be
        // written once at create() and then silently disagree with the
        // authority the moment restore() overwrote WorldParams from a blob --
        // a second source of truth for the one value every stochastic system
        // in the world derives from. The declared capacities above have no
        // such problem: they are config with no registered counterpart
        // (WorldParams::body_capacity is the ARENA PARTITION size, which is
        // the set's maximum and deliberately a different number).
    };
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

    // One queued structural change. A plain tagged record in a std::vector:
    // FIFO by construction, with no hashing, no pointer ordering and no
    // container whose iteration order is unspecified anywhere in sight.
    enum class OpKind : uint32_t {
        init_body,  // write the reserved body slot and set body_flags::active
        free_body,  // release a body slot, after the declared cascade frees its attached rows (free_rows_of)
        init_row,   // run a module array's init on one attached row (sim/module.hpp's ATTACHED ROWS)
        init_shape, // L68: write a compiled rigid_contact shape row (288 B, past a spawn record's size) to a new body's row
    };

    struct StructuralOp {
        OpKind kind = OpKind::init_body;
        uint32_t world_index = 0;
        uint32_t slot = 0;        // the reserved global slot this op targets
        uint32_t body_slot = 0;   // init_row: the global body slot the row attaches to
        BodySpawn body{};         // init_body
        // init_body: the per-body contact-proxy radius to write into the new
        // slot's BodyState::proxy_radius (D-S6-2), 0 = sentinel ("use the
        // world's ContactParams::proxy_radius"). NOT a BodySpawn field --
        // BodySpawn is the public, bare-body entry point and a plain body
        // never gets a custom radius (see state/layout.hpp's BodyState note),
        // so this stays 0.0f for every op a plain spawn() enqueues; only
        // Simulation::spawn(world, ModelTypeId, VehicleSpawn) sets it, from
        // the model's own ModelType::proxy_radius.
        float body_proxy_radius = 0.0f;
        // init_body: the BodyState::contact_set to write (L10), by the same
        // rule: 0 (the sphere) for every plain spawn(), and the model's id
        // when Simulation::spawn(world, ModelTypeId, VehicleSpawn) finds its
        // model a non-empty contact set (contact_set_of()).
        uint32_t body_contact_set = 0;
        // init_shape: the compiled shape row (a model's ModelType::shape, compiled at spawn so a bad one refuses before anything is
        // reserved), and `array` is the shape array's index; the row goes to the per_body slot `slot`.
        std::array<std::byte, sizeof(physics::ShapeRow)> shape{};  // bytes: a ShapeRow member would align (and pad) every op
        // init_row: the array (its index in schedule_.arrays) and the module's
        // spawn record, by value -- its first spawn_size bytes.
        uint32_t array = modules::kNoArray;
        uint32_t spawn_size = 0;
        std::array<std::byte, modules::kMaxSpawnBytes> spawn{};
    };

    Simulation(ArenaSet arenas, WorldSetLayout layout, std::vector<WorldConfig> configs,
               uint64_t dt_ns, uint32_t substeps, float h);

    // Rebuilds the per-world views, and refills every pass's declared-state
    // views in place, from the arenas. Called at the top of every step rather
    // than cached across steps: the cost is O(worlds + declared accesses) and
    // it makes a stale view -- the classic way a restore silently keeps
    // pointing at the wrong thing -- structurally impossible.
    [[nodiscard]] Result<void> rebuild_views();

    // The pre-apply half of restore(): "was this blob produced under the same
    // (dt_ns, substeps, config_hash) this Simulation runs?". Reads the blob and
    // this object's own registered row; writes nothing, so a failure leaves the
    // whole tree untouched. See its definition for why it can only ever ADD a
    // rejection, never mask one of the state layer's.
    [[nodiscard]] Result<void> check_replay_config(const SnapshotBlob& blob) const;

    // ---------------------------------------------------------------------
    // THE UNPORTED-PASS GATE IS GONE (S6 Task 8), AND ITS REMOVAL IS THE
    // HEADLINE RATHER THAN A SIDE EFFECT.
    //
    // From S6 Task 6 through Task 7 this class carried a two-halved refusal --
    // check_vulkan_unported_config() (turbulence, known at create()) and
    // check_vulkan_unported_state() (a live rotor or a live IMU, which arrive
    // with spawns and so were scanned at the step boundary). Its purpose was to
    // make a MISSING PASS loud: a world set that exercised an un-ported pass
    // would otherwise have stepped on the vulkan backend with that pass
    // silently absent, which is a wrong trajectory rather than a last-bit
    // divergence, and nothing in a digest or a band would have named the cause.
    // Each wave deleted its own clause as it landed (Task 7 removed the
    // CollisionDynamic one, a "more than one active body in a world" scan).
    //
    // Task 8 ports MediumUpdate, the RotorElement half of ForceElements and
    // SensorSynthesis -- ALL EIGHT schedule slots now have a kernel or are
    // inert by design on both backends -- so there is nothing left to be
    // silently absent and the refusal would now reject correct configurations.
    // What REPLACED it is stronger than what it forbade:
    // tests/test_gpu_parity.cpp runs the FULL committed corpus, `quad_hover`
    // (rotors + IMU + turbulence) and `two_world_isolation` (turbulence)
    // included, against the CPU within measured bands, and compares the
    // `dryden`, `rotors`, `imu_sensors` and `imu_ring` arrays rather than only
    // `bodies`. It measures the passes instead of forbidding the state that
    // would exercise them.
    // ---------------------------------------------------------------------

    // ---------------------------------------------------------------------
    // mark_vulkan_dirty -- "the arenas just changed under the device mirror".
    // A no-op on the cpu path.
    //
    // THE CENSUS THIS FUNCTION EXISTS TO MAKE CHECKABLE (S6 Task 6 review
    // round 1, finding C1). The vulkan path uploads `arenas_` only when it
    // believes them stale, so EVERY way the arenas can change between two
    // step() calls owes a call to this. Round 1 shipped with two of the four
    // non-queue writers marked and two not -- and the two that were missed,
    // restore() and reseed(), are the two that rewrite the MOST state. The
    // complete inventory of this class's public, non-const entry points, and
    // how each is covered, is therefore written down HERE, once, rather than
    // rediscovered at each site:
    //
    //   step()                      owns the upload itself; not a caller.
    //   flush_structural()          MARKS, on a non-empty queue (the original
    //                               and, before this fix, the only site).
    //   spawn(world, BodySpawn)     COVERED TRANSITIVELY. Both overloads
    //   spawn(world, model, where)  reserve slots immediately (alloc_slot
    //   despawn()                   writes the slot->world map; despawn also
    //   add_drag_element()          bumps a generation; attach_row and its
    //   add_imu_sensor()            fronts write the body_slot) AND ALWAYS
    //   add_gnss_sensor()           queue a matching op, so the next
    //   attach_row()                boundary's flush_structural() sees a
    //                               non-empty queue
    //                               and marks. There is no reserve-without-
    //                               queue path: a failed vehicle spawn
    //                               releases every slot it took, and a
    //                               reserve/release pair restores the map
    //                               bytes it touched (a free slot's row reads
    //                               as zeroes either way). Verified by the
    //                               census test, not merely argued here.
    //   apply_wrench()              MARKS (round 1). Writes force_acc/
    //                               torque_acc straight into the arena with
    //                               no queue involved.
    //   set_rotor_commands()        MARKS (round 1). Same shape.
    //   set_body_state()            MARKS. Writes the body row's pos, orient,
    //                               vel, omega_body and specific_force
    //                               straight into the arena. Same shape.
    //   restore()                   MARKS (round 1 REVIEW, C1). Rewrites
    //                               EVERY registered array.
    //   reseed()                    MARKS (round 1 REVIEW, C1). Rewrites
    //                               WorldParams::seed and every declared
    //                               stream (DrydenState, live IMU and GNSS
    //                               noise in the standard set).
    //   register_model()            touches no arena at all -- the model
    //                               registry is configuration, held in a
    //                               plain vector outside the walk, and so
    //                               are the configuration tables it
    //                               rebuilds. A bound table's device copy
    //                               (L10) it uploads itself, so it owes no
    //                               mark (GpuContactSets pins the upload).
    //
    // A future public method that writes an arena outside step() belongs in
    // that list and owes this call; tests/test_gpu_parity.cpp's
    // VulkanDirtyTracking suite is the enforcement, one case per row.
    // ---------------------------------------------------------------------
    void mark_vulkan_dirty() noexcept;

    // ---------------------------------------------------------------------
    // set_body_state()'S HISTORY CENSUS (the lead's Q4 guard). "A body set to
    // S evolves like a body spawned at S" needs every piece of the body's
    // history cleared, so every per-body array of the standard set is listed
    // here with what the setter does to the body's rows in it:
    //
    //   bodies            WRITES pos, orient, vel, omega_body; CLEARS
    //                     specific_force; KEEPS proxy_radius, mass,
    //                     inv_inertia_diag, flags, force_acc, torque_acc.
    //   body_generation   KEPT: refs survive.
    //   drag_bodies       KEPT.
    //   rotors            KEPT: omega and omega_cmd are not body state.
    //   imu_sensors       KEPT: stream, bias, phase, last_index.
    //   imu_ring          KEPT.
    //   gnss_sensors      KEPT: stream, bias, phase, last_index.
    //   gnss_ring         KEPT.
    //   integrate.contact_dv (per-body SCRATCH)  nothing to clear: zero at
    //                     every boundary by integrate's own invariant.
    //   lock_rows         (the lock module, when the set holds it) KEPT, and a
    //                     locked body is not re-posed at all: set_body_state()
    //                     REFUSES a body that is locked, or whose lock or
    //                     unlock is queued, because Integrate would snap the
    //                     pose back (module API stage 6). A free body's row is
    //                     zero and stays so.
    //
    // There is no contact manifold, warm start, sleep counter or CCD state
    // (physics/contacts.hpp), so nothing else holds history today. A NEW
    // per-body array or scratch -- a cache, a module's history -- joins this
    // list, kept or cleared (a clear goes in set_body_state()); tests/
    // test_set_body_state.cpp's SetBodyState.CensusClassifiesEveryPerBodyArray-
    // AndTheSetHonoursIt enumerates them from the registry walk and fails by
    // name until it does. A developer module's per-body history is that
    // developer's to classify.
    // ---------------------------------------------------------------------

    [[nodiscard]] Result<void> apply_op(const StructuralOp& op);

    // THE DESPAWN CASCADE (sim/module.hpp's ATTACHED ROWS): every attached row
    // of the body at global `body_slot`, freed by walking schedule_.arrays in
    // walk order. A slot-allocated (per_element, per_sensor) row is freed when
    // its map names the world and its body_slot is the body's, in ascending
    // slot order; the per_body row at the body's slot is zeroed; and each freed
    // or zeroed row's per_row children are cleared.
    void free_rows_of(uint32_t world_index, uint32_t body_slot);
    // Zeroes every per_row array's window owned by row `slot` (GLOBAL) of
    // table array `array`: rows [slot * depth, (slot + 1) * depth), which land
    // in the right world's partition by construction (global owner slot
    // w * capacity + local, times depth, is that world's offset plus the local
    // row's window).
    void clear_children(uint32_t array, uint32_t slot);
    // THE STREAM WALK (sim/module.hpp's SEEDED STREAMS): re-derives every
    // declared stream of world `world_index` from its registered WorldParams
    // row, in schedule_.streams order -- a per_world stream's one row, and
    // every LIVE row (by the slot->world map) of a slot-allocated stream's
    // array, in ascending slot order, handing each its WORLD-LOCAL slot. A free
    // row is never written. create() runs it per world after writing the seed,
    // and reseed() after rewriting it.
    [[nodiscard]] Result<void> derive_streams(uint32_t world_index);
    void publish_body_counts();

    // attach_row()'s sequence, for a table array; `what` prefixes every
    // refusal ("attach_row", "add_imu_sensor", ...).
    [[nodiscard]] Result<RowRef> attach_row_impl(BodyRef body, uint32_t array, std::span<const std::byte> spawn,
                                                 std::string_view what);
    // Queues one init_row: the spawn record by value.
    void queue_init_row(uint32_t array, uint32_t world_index, uint32_t slot, uint32_t body_slot,
                        std::span<const std::byte> spawn);
    // One vehicle-hook request, checked against the vehicle it was made for
    // (sim/module.hpp's VEHICLE-SPAWN HOOK): its array's index in
    // schedule_.arrays, or invalid_argument naming `module` and the array.
    [[nodiscard]] Result<uint32_t> check_row_request(std::string_view module, const modules::VehicleRows& vehicle,
                                                     const modules::RowInitRequest& request) const;
    // Every configuration table, built from models_ in registration order
    // (sim/module.hpp's ConfigTableDecl) into `out` -- one vector per
    // schedule_.tables entry -- then checked: each against its capacity
    // (capacity_exceeded), and the contact sets against their row layout
    // (internal: a build that breaks it). create() and register_model() only;
    // `out` is the caller's to commit or discard, so a refusal changes nothing.
    [[nodiscard]] Result<void> build_config_tables(std::vector<std::vector<float>>& out) const;
    // Every bound table in `tables` to its device buffer (L10): no-op on the
    // cpu backend.
    [[nodiscard]] Result<void> upload_config_tables(const std::vector<std::vector<float>>& tables);
    // The snapshot's registry identity (L10/L11): the models' fold
    // (vehicles::model_registry_identity) while every table is empty, else
    // that fold and every table's contents -- see restore().
    [[nodiscard]] uint64_t registry_identity() const;
    // What spawn() writes into BodyState::contact_set for a body of `model`:
    // its id when the contact sets give it a non-empty range, else 0. 0 as well
    // for a model with a contact shape (L82b): the shape replaces the set.
    [[nodiscard]] uint32_t contact_set_of(ModelTypeId model) const noexcept;
    // The table index (schedule_.arrays) of a module array's arena id;
    // modules::kNoArray if it is not a module array.
    [[nodiscard]] uint32_t table_index(ArrayIndex array) const noexcept;

    [[nodiscard]] Result<uint32_t> checked_world(uint32_t world_index) const;
    [[nodiscard]] Result<void> validate_ref(BodyRef ref) const;

    // The lock module's array (stage 6): its index in schedule_.arrays, or modules::kNoArray when the set holds no
    // `lock` module. lock_translation() and unlock() are fronts over attach_row_impl for it.
    [[nodiscard]] uint32_t lock_array() const noexcept;
    [[nodiscard]] Result<void> lock_front(BodyRef ref, uint32_t axes, bool lock, std::string_view what);
    [[nodiscard]] Result<void> validate_imu_ref(ImuSensorRef ref) const;
    [[nodiscard]] Result<void> validate_gnss_ref(GnssSensorRef ref) const;

    // How many force-element slots world `w` currently holds: the live rows of
    // every per_element array (rotors and drag bodies in the standard set).
    // The one budget spawn() and every per_element attach_row() check against
    // Capacities::force_elements -- see spawn()'s doc comment.
    [[nodiscard]] Result<uint32_t> live_force_elements(uint32_t world_index) const;
    // The camera's own capacities, checked by attach_row_impl before a slot is reserved: the count, the sum of the pixels, the keypoint channel.
    // Rows still queued (not yet at the boundary) count, so a burst of attaches inside one step cannot pass what a flushed world would refuse.
    [[nodiscard]] Result<void> admit_camera(uint32_t world_index, std::span<const std::byte> spawn, const std::string& prefix) const;

    ArenaSet arenas_;
    WorldSetLayout layout_{};
    std::vector<WorldConfig> configs_;

    // The model-type registry. CONFIGURATION, append-only, not in the snapshot
    // -- see register_model(). A plain vector: ModelTypeId is a one-based
    // index into it, and there is no removal, so nothing can reorder it.
    std::vector<vehicles::ModelType> models_;
    // The configuration tables, parallel to schedule_.tables: each a pure
    // function of models_, built at create() and rebuilt by register_model(),
    // and by nothing else.
    // CONFIGURATION, like models_: not registered, so not walked, digested or
    // snapshotted -- but folded into the snapshot's registry identity while
    // any is non-empty (L10/L11; registry_identity()).
    std::vector<std::vector<float>> config_tables_;
    // static_contact's contact-set table's index in schedule_.tables
    // (physics/contact_sets.hpp), or kNoContactTable when the set declares
    // none; found once, at create().
    static constexpr std::size_t kNoContactTable = static_cast<std::size_t>(-1);
    std::size_t contact_table_ = kNoContactTable;
    // The schedule_.tables index of each BOUND table, in device-table order
    // (table_shapes()' order): device table i is config_tables_[bound_tables_[i]].
    std::vector<std::size_t> bound_tables_;

    // THE DECLARED SCRATCH (module-API stage 4, Task 7b; sim/module.hpp's
    // ScratchDecl), parallel to schedule_.scratch: one allocation per scratch
    // of world_count * capacity_per_world rows, world-contiguous like an arena,
    // 16-byte aligned (row_size<T>()'s bound) and zero-filled in create() --
    // and never touched by the engine again. Not registered, so not walked,
    // digested, snapshotted or restored; keeping it zero at every substep
    // boundary is the declaring module's invariant. Null `bytes` for a scratch
    // with no rows.
    struct ScratchRows {
        std::unique_ptr<std::byte[], detail::AlignedArenaDelete> bytes{};
        uint32_t capacity_per_world = 0;
    };
    std::vector<ScratchRows> scratch_rows_;

    // The core's four arrays, registered by hand in create().
    ArrayId<WorldParams> world_params_id_{};
    ArrayId<BodyState> bodies_id_{};
    ArrayId<uint32_t> body_gen_id_{};
    // REGISTERED AT WALK POSITION 16, and that POSITION is load-bearing rather
    // than incidental -- see the APPEND-ONLY note over create()'s registration
    // block. It is no longer registered LAST: the GNSS arena is appended below
    // it, which is the move that note sanctions and the reason the rule was
    // always about position rather than last-ness.
    ArrayId<ReplayConfig> replay_config_id_{};

    // Every module array, parallel to schedule_.arrays (module-API stage 4),
    // registered from the set's declarations in create().
    std::vector<ArrayIndex> module_array_ids_;
    // The seven built-in module arrays the engine's own calls use, minted from
    // that table with ArenaSet::typed<T>(). create() refuses a set that omits
    // one or declares one with another shape, so each is always valid.
    ArrayId<physics::DragBodyRow> drag_id_{};
    ArrayId<DrydenState> dryden_id_{};
    ArrayId<sensors::ImuSensorRow> imu_id_{};
    ArrayId<sensors::ImuSample> imu_ring_id_{};
    ArrayId<vehicles::RotorRow> rotors_id_{};
    ArrayId<sensors::GnssSensorRow> gnss_id_{};
    ArrayId<sensors::GnssFix> gnss_ring_id_{};
    // The world anchors and their local frames (L85 SP-2, SP-3): configuration set once by create() from WorldDesc::anchor, one slot per
    // world, empty for a plain world. Never state: not in the arenas and not in a snapshot (ReplayConfig carries the identity).
    std::vector<std::optional<geo::Geodetic>> anchors_;
    std::vector<std::optional<geo::LocalFrame>> geo_frames_;

    Tick tick_{};
    uint64_t dt_ns_ = 0;
    uint32_t substeps_ = 1;
    float h_ = 0.0f;

    const objects::BehaviorRegistry* behaviors_ = nullptr;  // borrowed; see set_behaviors()
    Grade minimum_grade_ = Grade::best_effort;                // create()'s minimum (stage 5, Task 5)
    modules::CompiledSchedule schedule_;                       // compiled once, in create()

    std::vector<StructuralOp> queue_;
    std::vector<physics::WorldSubstepView> views_;
    // THE PASSES' DECLARED STATE (module-API stage 4, Task 6): one view per
    // declared access of every compiled pass, pass-major in schedule order --
    // pass p's are [pass_view_begin_[p], pass_view_begin_[p + 1]), bound as
    // schedule_.passes[p].state says. Sized once at create(); rebuild_views()
    // refills them in place and step() hands each pass its window as
    // SubstepContext::state, so a step allocates nothing.
    std::vector<StateView> pass_views_;
    std::vector<uint32_t> pass_view_begin_;  // schedule_.passes.size() + 1 entries
    // The rebuild hooks' views (stage 7, Task C3) follow the passes' in pass_views_: hook h's are
    // [hook_view_begin_[h], hook_view_begin_[h + 1]), for the module hook_modules_[h] of schedule_.modules.
    std::vector<uint32_t> hook_modules_;
    std::vector<uint32_t> hook_view_begin_;  // hook_modules_.size() + 1 entries

    // DEVICE-RESIDENT ARRAYS (stage 7, Task C2): who holds the current bytes. `in_sync` both; `device_newer` after a Vulkan
    // step (the host copy is stale); `host_newer` after a host write or a restore (the device copy is stale, uploaded before
    // the next step). Always `in_sync` on the cpu backend and for a set with no resident array (has_resident_ false).
    enum class ResidentState : uint8_t { in_sync, host_newer, device_newer };
    ResidentState resident_state_ = ResidentState::in_sync;
    bool has_resident_ = false;
    // keep_previous_poses(): the previous-tick copy of the "bodies" array (empty unless kept) and whether it holds a tick's start
    // state (false after create(), restore() and a toggle until the next tick copies it). Not registered: derived, never in a hash.
    bool keep_previous_poses_ = false;
    bool previous_poses_valid_ = false;
    bool stepped_since_start_ = false;  // a cpu tick has run since create() or restore() (PublishedPoses::stepped)
    std::vector<BodyState> previous_poses_;
    [[nodiscard]] Result<void> check_array_current(std::string_view array, std::string_view what) const;
    [[nodiscard]] Result<void> upload_to_device();  // the full upload if dirty, and the resident arrays if host_newer
    [[nodiscard]] Result<void> run_rebuilds();      // the modules' rebuild hooks, in set order (Task C3)
    // Where every one of those views records a misuse (state/state_view.hpp;
    // stage 5, Task 1): a view's StateView::id is its index in pass_views_.
    // step() refuses a recorded fault at the end of the step, clears it, and
    // poisons the Simulation (poisoned_ below). Allocated once at create(), so
    // its address, which every view holds, survives a move of the Simulation.
    std::unique_ptr<ViewFault> view_fault_;
    // POISONED (the lead's ruling on stage 5, Task 1): empty while the state is
    // valid. Once a step has run with a misused view and refused, it holds
    // "step: state invalid since tick N: <that refusal>", N the tick the
    // faulting step stamped, and every later step() and snapshot() refuses
    // with it until a successful restore() clears it. Reads stay open, so the
    // bad state can be inspected. CORE-1's refusal does not poison: it refuses
    // before anything moves.
    std::string poisoned_;
    physics::GridScratch scratch_;
    // Every world's field sample row, world-major, schedule_.field_stride floats
    // each. Scratch like scratch_: not registered, not in any blob or digest,
    // rewritten by the Fields phase's providers every substep before any reader.
    std::vector<float> field_rows_;

    // ---------------------------------------------------------------------
    // S6 Task 5: the vulkan-path backend. Null iff this Simulation was
    // created with backend.kind == compute::BackendKind::cpu (every call
    // site that does not pass `backend` at all, and every existing one that
    // predates this task) -- step() branches on `vulkan_backend_ != nullptr`
    // rather than caching BackendKind separately, so there is exactly one
    // source of truth for which path a Simulation runs.
    //
    // vulkan_dirty_ starts true (not false) so the FIRST step() after
    // create() always uploads once, seeding the device mirror from create()'s
    // freshly seeded arenas, even when nothing has been spawned yet and the
    // structural queue is empty (flush_structural() only ever SETS this
    // true, on a non-empty queue -- see its doc comment -- so something else
    // has to account for "never uploaded at all").
    // ---------------------------------------------------------------------
    std::unique_ptr<compute::VulkanBackend> vulkan_backend_;
    bool vulkan_dirty_ = true;
};

}  // namespace spade
