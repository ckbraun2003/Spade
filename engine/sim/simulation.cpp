#include "sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <utility>

#include <glm/geometric.hpp>

#include "compute/optional_bindings.hpp"
#include "compute/sdf_program.hpp"
#include "compute/set_one_bindings.hpp"
#include "compute/step_params.hpp"
#include "compute/vulkan/backend.hpp"
#include "core/rng.hpp"
#include "core/validate.hpp"
#include "objects/behavior.hpp"
#include "physics/contact_sets.hpp"
#include "physics/integrator.hpp"
#include "physics/lock.hpp"
#include "sensors/camera.hpp"
#include "sim/builtin_state.hpp"
#include "sim/cadence.hpp"
#include "vehicles/model_identity.hpp"
#include "world/medium.hpp"
#include "world/sdf.hpp"

namespace spade {
namespace {

[[nodiscard]] Error invalid(std::string context) {
    return Error{Code::invalid_argument, std::move(context)};
}

[[nodiscard]] Error missing(std::string context) {
    return Error{Code::not_found, std::move(context)};
}

[[nodiscard]] Error internal(std::string context) {
    return Error{Code::internal, std::move(context)};
}

// Where an EMPTY configuration table's view points (rebuild_views), and a
// scratch's with no rows: the view has zero rows, so nothing ever reads or
// writes these bytes. They exist so that the view's data is not null, which
// would read as an absent module.
alignas(float) const std::byte g_no_table_rows[sizeof(float)]{};
// The same for a scratch with no rows that a pass declared a write of: its view
// needs a non-null writable pointer too, or the pass's own (empty) request for
// mutable rows would read as a misuse.
alignas(float) std::byte g_no_scratch_rows[sizeof(float)]{};

// The refusal for a misused view (state/state_view.hpp; stage 5, Task 1): the
// module and pass the view was bound for, the array, table or scratch it views,
// and what the accessor was asked. Pass p's views are
// [pass_view_begin[p], pass_view_begin[p + 1]), so the view's pass is the last
// one whose window starts at or before it; a pass with no views has an empty
// window and is never that pass.
[[nodiscard]] std::string view_fault_message(const ViewFault& fault, const modules::CompiledSchedule& schedule,
                                             std::span<const uint32_t> pass_view_begin,
                                             std::span<const StateView> views, uint32_t world_count) {
    const auto after = std::upper_bound(pass_view_begin.begin(), pass_view_begin.end(), fault.view);
    if (fault.view >= views.size() || after == pass_view_begin.begin() || after == pass_view_begin.end()) {
        return "step: a pass misused a view (view " + std::to_string(fault.view) + "), so the step refuses (L6)";
    }
    const std::size_t p = static_cast<std::size_t>(after - pass_view_begin.begin()) - 1;
    const modules::CompiledPass& pass = schedule.passes[p];
    const std::size_t k = fault.view - pass_view_begin[p];
    const modules::CompiledBinding binding = pass.state[k];
    std::string what;
    switch (binding.kind) {
        case modules::BindingKind::array:
            what = "array '" + schedule.arrays[binding.index].module + "." + schedule.arrays[binding.index].name + "'";
            break;
        case modules::BindingKind::table:
            what = "table '" + schedule.tables[binding.index].module + "." + schedule.tables[binding.index].name + "'";
            break;
        case modules::BindingKind::scratch:
            what = "scratch '" + schedule.scratch[binding.index].module + "." + schedule.scratch[binding.index].name +
                   "'";
            break;
        case modules::BindingKind::absent:
            what = "absent view " + std::to_string(k);  // unreachable: an absent view reads as empty, no fault
            break;
    }
    std::string detail;
    switch (fault.misuse) {
        case ViewMisuse::row_type:
            detail = "was read with a row type of " + std::to_string(fault.row_size) + " bytes; its rows are " +
                     std::to_string(views[fault.view].elem_size) + " bytes";
            break;
        case ViewMisuse::world:
            detail = "was read for world " + std::to_string(fault.world) + ", outside the set of " +
                     std::to_string(world_count) + " worlds";
            break;
        case ViewMisuse::not_table:
            detail = "was read with table_rows, which reads only a configuration table";
            break;
        case ViewMisuse::table:
            detail = "was read with all_rows; a configuration table is one set of rows every world shares, read "
                     "with table_rows or world_rows";
            break;
        case ViewMisuse::read_view:
            detail = "was asked for mutable rows, but the pass declared it as a read, or it is a configuration table; "
                     "a read view yields only const rows (world_rows<const T>)";
            break;
        case ViewMisuse::none:
            detail = "was misused";
            break;
    }
    return "step: module '" + pass.module + "', pass '" + pass.pass + "': its " + what + " " + detail +
           ". A misused view reads as empty, so the step ran to its end and refuses (L6)";
}

// A 64-bit identity, for an error message. Hex because that is how config
// hashes and digests are written everywhere else in this tree
// (the golden corpus's expected_digest, the schema hash) -- a decimal one would
// be ungreppable against them. Hand-rolled rather than via <format>/ostringstream:
// its callers are restore()'s error paths, and neither of those belongs in an
// engine TU that otherwise allocates nothing but the message itself.
[[nodiscard]] std::string hex64(uint64_t value) {
    static constexpr char kDigits[] = "0123456789abcdef";
    std::string out = "0x";
    out.reserve(18);
    for (int shift = 60; shift >= 0; shift -= 4) {
        out += kDigits[(value >> shift) & 0xFu];
    }
    return out;
}

// The array names are the snapshot blob's stable identities (a blob keys
// entries by name, never by walk position), so changing one invalidates every
// recorded blob and every committed digest. The core's are spelled here, except
// "replay_config", which is spelled in sim/simulation.hpp (kReplayConfigArray)
// because callers outside this file key on it -- see the note at that constant.
// A module's arrays are spelled by its declarations (module-API stage 4; the
// built-ins' in sim/standard_modules.cpp).
constexpr const char* kWorldParamsArray = "world_params";
constexpr const char* kBodiesArray = "bodies";
constexpr const char* kBodyGenerationArray = "body_generation";

// ---------------------------------------------------------------------------
// NOT BURIED IN THE WORLD -- the one predicate both spawn() overloads apply to
// a new body's position (TD-9: one function, never a copy). The Baumgarte
// correction is a fraction of the excess penetration per substep and is
// UNCAPPED, so a body placed deep inside geometry is ejected proportionally to
// its depth -- a teleport, and possibly a tunnel through the far side. So the
// body origin may sit no deeper than one proxy radius inside the solid:
// phi = eval(sdf, pos) >= -radius, where `radius` is the body's EFFECTIVE
// proxy radius (physics::effective_proxy_radius: the world's, unless a model
// overrides it). Spelled `!(phi >= -r)` so a NaN field value rejects rather
// than comparing false on both sides. `what` names the caller, as the
// refusal's prefix.
// ---------------------------------------------------------------------------
[[nodiscard]] Result<void> check_not_buried(const SdfProgram& sdf, glm::vec3 pos, float radius,
                                            std::string_view what) {
    const float phi = eval(sdf, pos);
    if (!(phi >= -radius)) {
        return std::unexpected(invalid(std::string(what) +
                                       ": position is deeper than one proxy radius inside the world SDF "
                                       "(uncapped positional correction would eject it)"));
    }
    return {};
}


// ---------------------------------------------------------------------------
// THE SENSOR-FAMILY TEMPLATES -- one implementation per operation, instantiated
// once per sensor family.
//
// WHY TEMPLATES AND NOT A KIND-TAGGED ARENA. The audit that named this
// duplication (a0f81cde) proposed tagging ONE arena so poll() dispatches on the
// tag. That amendment is RETIRED; design-specs/spade/sensor-arena-dedup.md has
// the measurement. The short form: the arena is three things, and the audit was
// written about one of them.
//
//   A CPU CONTAINER   what the audit saw
//   A GPU BINDING     RWStructuredBuffer<ImuSensorRow> @5, <GnssSensorRow> @23
//   A DIGEST SOURCE   state_digest folds elem_size AND the raw bytes
//
// sizeof(ImuSensorRow) is 128 and sizeof(GnssSensorRow) is 112, so one arena
// means one union row: a 128-byte stride with 16 dead bytes per receiver, a
// VARIANT in layouts.slang instead of a concrete struct, and -- disqualifying --
//
//   WITH ONE ARENA, A CHANGE TO THE IMU ROW MOVES EVERY GNSS DIGEST AND VICE
//   VERSA. TWO SENSORS THAT SHARE NOTHING PHYSICALLY WOULD SHARE A CORPUS
//   REGENERATION.
//
// THE SEPARATENESS OF THE ARENAS IS NOT AN ACCIDENT OF HOW THEY WERE BUILT; IT
// IS WHAT KEEPS ONE SENSOR'S LAYOUT CHURN OUT OF THE OTHER'S REPRODUCIBILITY
// RECORD. A runtime tag is the right answer when the set of kinds is OPEN and
// the storage is SHARED; here the storage is deliberately not shared and the
// kinds are a closed compile-time set, which is the shape a template fits.
//
// NOT HERE: adding a sensor and freeing one. Those were never identical -- the
// validation is sensor-specific (mount_orient and four sigmas versus
// bias_tau_s and sigma_bias) and the row's init differs -- and since module-API
// stage 4 neither is a sensor-family operation at all. Each sensor module
// DECLARES its validate and init (sim/builtin_state.cpp), add_imu_sensor() and
// add_gnss_sensor() are thin fronts over the one attach_row() door, and the
// despawn cascade frees every attached row, and its ring, by declaration
// (free_rows_of). What stays here is what is still identical: the ref check,
// the poll and the row read.
// ---------------------------------------------------------------------------

template <class Row>
[[nodiscard]] Result<void> validate_sensor_ref(const ArenaSet& arenas, ArrayId<Row> rows_id,
                                               const WorldSetLayout& layout, uint32_t world_index,
                                               uint32_t slot, std::string_view what) {
    if (world_index >= layout.world_count) {
        return std::unexpected(missing(std::string(what) + " ref names a world outside this set"));
    }
    // The same redundancy check validate_ref() applies to a BodyRef: the world
    // index must agree with the partition the slot falls in, which catches a
    // hand-built ref or one from a differently-shaped set before it indexes.
    if (layout.sensor_capacity == 0 || slot / layout.sensor_capacity != world_index) {
        return std::unexpected(
            missing(std::string(what) + " ref's slot does not lie in its world's partition"));
    }
    const Result<std::span<const uint32_t>> map = arenas.slot_to_world(rows_id);
    if (!map) return std::unexpected(map.error());
    if (slot >= map->size() || (*map)[slot] != world_index) {
        return std::unexpected(missing(std::string(what) + " ref names a slot that is not allocated"));
    }
    return {};
}

template <class Row, class Sample>
[[nodiscard]] Result<sensors::PollResult<Sample>> poll_sensor(
    const ArenaSet& arenas, ArrayId<Row> rows_id, ArrayId<Sample> ring_id, uint32_t slot,
    sensors::SampleIndex since_index, std::span<Sample> out, std::string_view what) {
    const Result<std::span<const Row>> rows = arenas.array(rows_id);
    if (!rows) return std::unexpected(rows.error());
    const Result<std::span<const Sample>> ring = arenas.array(ring_id);
    if (!ring) return std::unexpected(ring.error());

    // The window is the sensor's global slot times the depth -- the implicit
    // ring reference sensors/imu.hpp describes.
    const std::size_t begin = static_cast<std::size_t>(slot) * sensors::kRingDepth;
    if (begin + sensors::kRingDepth > ring->size()) {
        return std::unexpected(internal(std::string(what) + ": ring window is outside the ring array"));
    }

    // A row whose init is still queued has kind == none and last_index == 0, so
    // this reports "nothing yet" rather than an error -- polling a sensor you
    // just added, before the next step, is a legal thing to do, and
    // sensor_kind::poll_permits() is the statement of why.
    return sensors::ring_poll<Sample>(ring->subspan(begin, sensors::kRingDepth),
                                      (*rows)[slot].last_index, since_index, out);
}

template <class Row>
[[nodiscard]] Result<const Row*> sensor_row(const ArenaSet& arenas, ArrayId<Row> rows_id,
                                            uint32_t slot) {
    const Result<std::span<const Row>> rows = arenas.array(rows_id);
    if (!rows) return std::unexpected(rows.error());
    return &(*rows)[slot];
}

// "elem_size 80, per_element, spawn_size 52" or "elem_size 32, per_row: 64 per
// row of 'imu_sensors'".
[[nodiscard]] std::string describe_array(uint32_t elem_size, modules::Extent extent, std::string_view owner,
                                         uint32_t depth, uint32_t spawn_size) {
    std::string out = "elem_size " + std::to_string(elem_size) + ", ";
    const std::string spawn = ", spawn_size " + std::to_string(spawn_size);
    switch (extent) {
        case modules::Extent::per_world: return out + "per_world";
        case modules::Extent::per_body: return out + "per_body" + spawn;
        case modules::Extent::per_element: return out + "per_element" + spawn;
        case modules::Extent::per_sensor: return out + "per_sensor" + spawn;
        case modules::Extent::per_point: return out + "per_point";
        case modules::Extent::per_row:
            return out + "per_row: " + std::to_string(depth) + " per row of '" + std::string(owner) + "'";
    }
    return out + "an unknown extent";
}

// THE BUILT-IN ARRAYS (module-API stage 4; open question 1, approved). The
// engine's own calls -- spawn()'s rotors, add_drag_element(), add_imu_sensor(),
// add_gnss_sensor(), the polls, the step's views -- use the
// seven arrays the standard set declares, through typed ids minted from the
// table. So a set must declare each of them exactly as the standard set does:
// the same row size, extent, owner and depth, and the same spawn size, the
// record its typed front hands attach_row(). One that omits or reshapes one is
// refused here, before anything is registered, naming the array. (Where it sits
// in the walk is compile_schedule's: only the legacy marker registers before
// replay_config, and only the legacy arrays carry it.)
//
// THE BUILT-IN STREAMS (L6). A streamed built-in array (dryden, imu_sensors,
// gnss_sensors) must also keep its stream: declared on that array under the
// standard set's tag (compile_schedule already requires a reseed function).
// One whose module dropped it, or retagged it, would hold noise reseed() never
// reaches -- silently -- so it is refused too, naming the module, the array and
// the tag.
[[nodiscard]] Result<void> check_builtin_arrays(const modules::CompiledSchedule& schedule) {
    for (const modules::ModuleDesc& standard : modules::standard_modules()) {
        for (const modules::ArrayDecl& want : standard.state) {
            const auto have = std::ranges::find(schedule.arrays, want.name, &modules::CompiledArray::name);
            if (have == schedule.arrays.end()) {
                return std::unexpected(invalid("module set: no module declares the built-in array '" +
                                               std::string(want.name) + "' (the standard set's module '" +
                                               std::string(standard.name) +
                                               "' does); the engine's own calls use it, so a set must keep it"));
            }
            const std::string_view owner = have->owner == modules::kNoArray
                                               ? std::string_view{}
                                               : std::string_view(schedule.arrays[have->owner].name);
            if (have->elem_size != want.elem_size || have->extent != want.extent || have->depth != want.depth ||
                owner != want.owner || have->spawn_size != want.spawn_size) {
                return std::unexpected(invalid(
                    "module set: the built-in array '" + have->name + "' (module '" + have->module +
                    "') is declared as " +
                    describe_array(have->elem_size, have->extent, owner, have->depth, have->spawn_size) +
                    "; the engine's is " +
                    describe_array(want.elem_size, want.extent, want.owner, want.depth, want.spawn_size)));
            }
        }
    }
    for (const modules::ModuleDesc& standard : modules::standard_modules()) {
        for (const modules::StreamDecl& want : standard.streams) {
            const bool kept = std::ranges::any_of(schedule.streams, [&](const modules::CompiledStream& s) {
                return s.tag == want.tag && s.reseed != nullptr && schedule.arrays[s.array].name == want.array;
            });
            if (kept) continue;
            // The loop above found every built-in array, so `have` is real.
            const auto have = std::ranges::find(schedule.arrays, want.array, &modules::CompiledArray::name);
            return std::unexpected(invalid(
                "module set: the built-in array '" + std::string(want.array) + "' (module '" + have->module +
                "') has no stream declared under the tag '" + std::string(want.tag) +
                "'; its rows hold noise that reseed() would never re-derive, so a set must keep the stream"));
        }
    }
    return {};
}

// The per-world rows the three capacity extents resolve to: a WorldSetLayout's
// when create() registers an array, a StepShape's when state_array_shapes()
// sizes its device buffer -- the same three numbers, read from either.
struct ExtentRows {
    uint32_t body = 0;
    uint32_t element = 0;
    uint32_t sensor = 0;
};

// A module array's per-world capacity: its extent's formula, as create()
// sized the built-ins by hand before stage 4 (sim/module.hpp's Extent). A
// per_row array's owner holds rows itself (never per_world or per_row;
// compile_schedule checked), and the product is taken in 64 bits so an
// overflow is refused rather than wrapped.
[[nodiscard]] Result<uint32_t> array_capacity(const modules::CompiledSchedule& schedule, std::size_t index,
                                              const ExtentRows& rows) {
    const auto extent_rows = [&rows](modules::Extent extent) -> uint32_t {
        switch (extent) {
            case modules::Extent::per_world: return 1u;
            case modules::Extent::per_body: return rows.body;
            case modules::Extent::per_element: return rows.element;
            case modules::Extent::per_sensor: return rows.sensor;
            case modules::Extent::per_row:
            case modules::Extent::per_point: break;
        }
        return 0u;  // unreachable: compile_schedule refused an unknown extent, and per_row is handled below
    };
    const modules::CompiledArray& a = schedule.arrays[index];
    if (a.extent == modules::Extent::per_point) {
        // POINT SAMPLES (stage 7 D1): every body slot, every force-element slot k times, every sensor slot, then the host's rows.
        const uint64_t points = uint64_t{rows.body} + uint64_t{rows.element} * schedule.points.k + rows.sensor +
                                schedule.points.host_requests;
        if (points > std::numeric_limits<uint32_t>::max()) {
            return std::unexpected(Error{Code::capacity_exceeded, "array '" + a.name + "' (module '" + a.module +
                                                                      "'): its point rows exceed 2^32-1 per world"});
        }
        return static_cast<uint32_t>(points);
    }
    if (a.extent != modules::Extent::per_row) return extent_rows(a.extent);
    const uint64_t owned = uint64_t{extent_rows(schedule.arrays[a.owner].extent)} * a.depth;
    if (owned > std::numeric_limits<uint32_t>::max()) {
        return std::unexpected(Error{Code::capacity_exceeded, "array '" + a.name + "' (module '" + a.module +
                                                                  "'): its owner's rows times its depth exceed "
                                                                  "2^32-1 per world"});
    }
    return static_cast<uint32_t>(owned);
}

// A scratch's rows per world (Task 7b): per_body has the world's body capacity,
// per_world one row. compile_schedule allows no other extent.
[[nodiscard]] uint32_t scratch_rows_per_world(const modules::CompiledScratch& scratch,
                                              uint32_t body_capacity) noexcept {
    return scratch.extent == modules::Extent::per_body ? body_capacity : 1u;
}

// The set's grades against the backend it will run on (stage 5, Task 5), before
// any device is touched: a module absent on the backend is refused, then the
// first module below the requested minimum, each by name. Two refusals, one rule
// (L3, L6): nothing is skipped, and a set never runs below what was asked.
[[nodiscard]] Result<void> check_grades(const modules::CompiledSchedule& schedule, compute::BackendKind kind,
                                        Grade minimum) {
    const bool vulkan = kind == compute::BackendKind::vulkan;
    const std::string backend = vulkan ? "vulkan" : "cpu";
    const auto grade_of = [vulkan](const modules::CompiledModule& m) { return vulkan ? m.grade.vulkan : m.grade.cpu; };
    for (const modules::CompiledModule& m : schedule.modules) {
        if (grade_of(m) == Grade::absent) {
            return std::unexpected(Error{Code::unavailable, "module set: module '" + m.name + "' is absent on the " +
                                                                backend + " backend (it declares no implementation there)"});
        }
    }
    for (const modules::CompiledModule& m : schedule.modules) {
        if (grade_of(m) < minimum) {
            return std::unexpected(Error{Code::unavailable,
                                         "module set: module '" + m.name + "' is " + std::string(grade_name(grade_of(m))) +
                                             " on the " + backend + " backend, below the requested minimum of " +
                                             std::string(grade_name(minimum))});
        }
    }
    return {};
}

}  // namespace

// The walk create() registers, as data for the GPU mirror. walk_order() is the
// registration order. The core's four arrays are sized as create() registers
// them by hand, and every module array by array_capacity(), the function
// create() registers it with; ModuleState.TheMirrorsShapesAreTheRegistryWalk
// EntryForEntry holds this list to the registry on every box.
Result<std::vector<compute::StateArrayShape>> state_array_shapes(const modules::CompiledSchedule& schedule,
                                                                 const compute::StepShape& shape) {
    const ExtentRows rows{shape.body_capacity, shape.element_capacity, shape.sensor_capacity};
    std::vector<compute::StateArrayShape> out;
    out.reserve(2 * (std::size(modules::kCoreArrays) + schedule.arrays.size()));
    const auto add = [&out](const std::string& name, uint32_t elem_size, uint32_t capacity_per_world,
                            bool resident = false) {
        out.push_back({name, elem_size, capacity_per_world, resident});
        out.push_back({name + std::string(kSlotToWorldSuffix), static_cast<uint32_t>(sizeof(uint32_t)),
                       capacity_per_world});
    };
    for (const std::string& name : modules::walk_order(schedule)) {
        if (name == kWorldParamsArray) {
            add(name, static_cast<uint32_t>(sizeof(WorldParams)), 1u);
        } else if (name == kBodiesArray) {
            add(name, static_cast<uint32_t>(sizeof(BodyState)), shape.body_capacity);
        } else if (name == kBodyGenerationArray) {
            add(name, static_cast<uint32_t>(sizeof(uint32_t)), shape.body_capacity);
        } else if (name == kReplayConfigArray) {
            add(name, static_cast<uint32_t>(sizeof(ReplayConfig)), 1u);
        } else {
            const auto it = std::ranges::find(schedule.arrays, name, &modules::CompiledArray::name);
            if (it == schedule.arrays.end()) {
                // walk_order() spells only the core's four and the table's names.
                return std::unexpected(internal("state_array_shapes: '" + name + "' is in the walk but not the table"));
            }
            const auto index = static_cast<std::size_t>(it - schedule.arrays.begin());
            const Result<uint32_t> capacity = array_capacity(schedule, index, rows);
            if (!capacity) return std::unexpected(capacity.error());
            add(name, it->elem_size, *capacity, it->residency == modules::Residency::device);
        }
    }
    return out;
}

// The scratch the GPU mirror makes buffers from (Task 7b): every declared one,
// sized by scratch_rows_per_world(), the rule create() sizes the CPU rows by.
std::vector<compute::ScratchShape> scratch_shapes(const modules::CompiledSchedule& schedule,
                                                  const compute::StepShape& shape) {
    std::vector<compute::ScratchShape> out;
    out.reserve(schedule.scratch.size());
    for (const modules::CompiledScratch& s : schedule.scratch) {
        out.push_back(compute::ScratchShape{.name = s.name,
                                            .elem_size = s.elem_size,
                                            .capacity_per_world = scratch_rows_per_world(s, shape.body_capacity),
                                            .binding = s.binding});
    }
    return out;
}

// The bound tables the GPU mirror makes buffers from (L10), CPU-only ones left
// out: an entry's index is its device table index.
uint32_t optional_switches(const modules::CompiledSchedule& schedule) noexcept {
    uint32_t bits = 0u;
    for (const compute::OptionalBinding& optional : compute::kOptionalBindings) {
        const bool held = std::ranges::any_of(
            schedule.arrays, [&optional](const modules::CompiledArray& array) { return array.name == optional.name; });
        if (held) bits |= optional.switch_bit;
    }
    return bits;
}

std::vector<compute::TableShape> table_shapes(const modules::CompiledSchedule& schedule) {
    std::vector<compute::TableShape> out;
    for (const modules::CompiledTable& t : schedule.tables) {
        if (t.binding == compute::kNoBinding) continue;
        out.push_back(compute::TableShape{.name = t.module + "." + t.name, .capacity = t.capacity, .binding = t.binding});
    }
    return out;
}

// ---------------------------------------------------------------------------
// create
// ---------------------------------------------------------------------------

Simulation::Simulation(ArenaSet arenas, WorldSetLayout layout, std::vector<WorldConfig> configs,
                       uint64_t dt_ns, uint32_t substeps, float h)
    : arenas_(std::move(arenas)),
      layout_(layout),
      configs_(std::move(configs)),
      dt_ns_(dt_ns),
      substeps_(substeps),
      h_(h) {}

// S6 Task 5: declared (not `= default`) in the header because
// unique_ptr<compute::VulkanBackend>'s implicit special members need
// VulkanBackend COMPLETE, and simulation.hpp only forward-declares it.
// compute/vulkan/backend.hpp, included above, makes it complete HERE, which
// is what lets `= default` be used at last -- these four definitions are
// exactly what an inline `= default` would have generated, just placed
// where the type they need is actually visible.
Simulation::~Simulation() = default;
Simulation::Simulation(Simulation&&) = default;
Simulation& Simulation::operator=(Simulation&&) = default;

Result<Simulation> Simulation::create(const WorldSetDesc& desc, uint64_t dt_ns, uint32_t substeps,
                                      const compute::BackendDesc& backend, const modules::ModuleSet& module_set,
                                      Grade minimum_grade) {
    if (dt_ns == 0) {
        return std::unexpected(invalid("Simulation::create: dt_ns must be > 0"));
    }
    if (minimum_grade < Grade::best_effort || grade_name(minimum_grade).empty()) {
        // absent is always refused on its backend, so it asks for nothing (and a value outside the enum is no grade)
        return std::unexpected(invalid("Simulation::create: minimum_grade must be best-effort, banded or reference"));
    }
    if (substeps == 0) {
        return std::unexpected(invalid("Simulation::create: substeps must be > 0"));
    }
    if (dt_ns % substeps != 0) {
        // Rejected rather than truncated: a 1e6 ns step over 3 substeps would
        // silently become 333333 ns each and lose a nanosecond per step, which
        // is a drift no digest could distinguish from a physics change.
        return std::unexpected(invalid("Simulation::create: dt_ns must be divisible by substeps "
                                       "(the substep duration must be an exact integer of ns)"));
    }

    Result<modules::CompiledSchedule> compiled = modules::compile_schedule(module_set);
    if (!compiled) return std::unexpected(compiled.error());
    if (Result<void> builtins = check_builtin_arrays(*compiled); !builtins) return std::unexpected(builtins.error());
    if (Result<void> roles = modules::check_required_roles(*compiled); !roles) return std::unexpected(roles.error());
    if (backend.kind == compute::BackendKind::vulkan) {
        // A pass with no GPU kernel would be missing from the GPU chain: the
        // GPU would run a different experiment from the CPU (L6). Refuse it by
        // name. (A recipe can only be named with its own CPU function --
        // compile_schedule checked that.)
        for (const modules::CompiledPass& pass : compiled->passes) {
            if (pass.gpu == compute::GpuRecipe::none && pass.recipe == nullptr) {
                return std::unexpected(Error{Code::unavailable, "module set: pass '" + pass.module + "." +
                                                                    pass.pass +
                                                                    "' has no GPU kernel; it runs only on the CPU"});
            }
        }
        // Every other pass has a kernel, and the GPU records the schedule's own
        // order (VulkanBackend::create() below is handed gpu_passes()), so any
        // set whose passes all name a recipe runs the same experiment on both
        // backends.
        //
        // A KERNEL BINDS ITS BUFFERS STATICALLY (Task 7b), so a scratch a pass
        // declares reaches the device only at the binding its declaration
        // names. One with none is CPU-only (sim/module.hpp's ScratchDecl), and
        // the kernel would run without it: refused, by pass and scratch.
        for (const modules::CompiledPass& pass : compiled->passes) {
            for (const modules::CompiledBinding& binding : pass.state) {
                if (binding.kind != modules::BindingKind::scratch) continue;
                const modules::CompiledScratch& scratch = compiled->scratch[binding.index];
                // A scratch whose name is a set-1 binding's (stage 7, Task C2) is bound there by name.
                if (scratch.binding == modules::kNoBinding &&
                    compute::set_one_binding_of(scratch.name) == compute::kNoBinding) {
                    return std::unexpected(Error{
                        Code::unavailable, "module set: pass '" + pass.module + "." + pass.pass +
                                               "' declares scratch '" + scratch.module + "." + scratch.name +
                                               "', which names no GPU binding; a kernel binds its buffers "
                                               "statically, so the set runs only on the CPU"});
                }
            }
        }
    }

    // GRADES (stage 5, Task 5), after the Vulkan refusals above so their tests keep
    // their messages, and before the world set is validated or a backend made.
    if (Result<void> graded = check_grades(*compiled, backend.kind, minimum_grade); !graded) {
        return std::unexpected(graded.error());
    }

    const Result<WorldSetLayout> layout = validate_world_set(desc);
    if (!layout) {
        return std::unexpected(layout.error());
    }

    // ns -> s. See the create() doc comment for the exactness argument: h_ns is
    // an exact integer, both operands of the division are exactly representable
    // in fp32 for every rate this engine runs at, and a single IEEE-754
    // division of exact operands is correctly rounded -- hence bit-identical on
    // every conformant build, which is what determinism requires.
    const uint64_t substep_ns = dt_ns / substeps;
    const float h = static_cast<float>(substep_ns) / 1.0e9f;
    if (!(h > 0.0f) || !std::isfinite(h)) {
        return std::unexpected(invalid("Simulation::create: substep duration underflows fp32"));
    }

    std::vector<WorldConfig> configs;
    configs.reserve(desc.worlds.size());
    for (const WorldInstanceDesc& instance : desc.worlds) {
        WorldConfig config;
        config.sdf = instance.world.sdf;
        config.turbulence = instance.turbulence;
        config.contacts = instance.contacts;
        config.grid = instance.grid;
        // instance.seed is NOT copied here -- it goes straight into the
        // registered WorldParams row below and lives only there. See WorldConfig.
        config.declared_body_capacity = instance.world.capacities.bodies;
        config.declared_element_capacity = instance.world.capacities.force_elements;
        config.declared_sensor_capacity = instance.world.capacities.sensors;
        config.declared_camera_capacity = instance.world.capacities.cameras;
        config.declared_camera_pixels = instance.world.capacities.camera_pixels;
        config.declared_keypoint_groups = instance.world.capacities.keypoint_groups;
        // PLACED REGIONS (stage 7 D2): resolved against the set's, and checked here because only here are both known.
        for (const RegionPlacement& placed : instance.regions) {
            const auto region = std::find_if(compiled->regions.begin(), compiled->regions.end(),
                                             [&placed](const modules::CompiledRegion& r) { return r.name == placed.region; });
            if (region == compiled->regions.end()) {
                return std::unexpected(invalid("Simulation::create: world '" + instance.world.name + "' places region '" +
                                               placed.region + "', which no module in the set declares"));
            }
            const bool ordered = std::isfinite(placed.lo.x) && std::isfinite(placed.lo.y) && std::isfinite(placed.lo.z) &&
                                 std::isfinite(placed.hi.x) && std::isfinite(placed.hi.y) && std::isfinite(placed.hi.z) &&
                                 placed.lo.x <= placed.hi.x && placed.lo.y <= placed.hi.y && placed.lo.z <= placed.hi.z;
            if (!ordered) {
                return std::unexpected(invalid("Simulation::create: world '" + instance.world.name + "' places region '" +
                                               placed.region + "' with a box that is not finite with lo <= hi"));
            }
            config.regions.push_back({static_cast<uint32_t>(region - compiled->regions.begin()), placed.lo, placed.hi});
        }
        for (std::size_t a = 0; a < config.regions.size(); ++a) {
            for (std::size_t b = a + 1; b < config.regions.size(); ++b) {
                const WorldConfig::PlacedRegion& ra = config.regions[a];
                const WorldConfig::PlacedRegion& rb = config.regions[b];
                const modules::CompiledRegion& na = compiled->regions[ra.region];
                const modules::CompiledRegion& nb = compiled->regions[rb.region];
                const bool overlap = ra.lo.x <= rb.hi.x && rb.lo.x <= ra.hi.x && ra.lo.y <= rb.hi.y && rb.lo.y <= ra.hi.y &&
                                     ra.lo.z <= rb.hi.z && rb.lo.z <= ra.hi.z;
                if (overlap && na.priority == nb.priority) {
                    return std::unexpected(invalid("Simulation::create: world '" + instance.world.name + "': regions '" + na.name +
                                                   "' and '" + nb.name + "' overlap at the same priority " +
                                                   std::to_string(na.priority) + "; the highest priority resolves a point, so "
                                                   "equal ones are ambiguous"));
                }
            }
        }
        configs.push_back(std::move(config));
    }

    // THE POINTS GUARD, the sensor half (stage 7 D1, L43): sensor rows are sized here, and Core's positions pass writes body
    // rows only, so a set with sensor slots and no writer of points.airflow_points would read them as points at the origin.
    if (compiled->points.present && layout->sensor_capacity > 0 && !compiled->points.writer) {
        return std::unexpected(invalid("Simulation::create: module '" + compiled->points.module + "' declares point samples and the set has " +
                                       std::to_string(layout->sensor_capacity) +
                                       " sensor slots a world, but no pass declares a write of points.airflow_points: the sensor rows "
                                       "would be read unfilled"));
    }
    Simulation sim(ArenaSet(layout->world_count), *layout, std::move(configs), dt_ns, substeps, h);
    sim.schedule_ = std::move(*compiled);
    sim.minimum_grade_ = minimum_grade;

    // -----------------------------------------------------------------------
    // REGISTRATION ORDER IS THE WALK ORDER IS THE SCHEMA. schema_hash() folds
    // each array's name, element size and extents in registration order, and
    // restore() rejects a blob whose hash differs -- so reordering the
    // registrations below (the core's calls, or the standard set's module
    // order), or renaming an array, invalidates every recorded snapshot and
    // every committed digest. That is the intended cost of a layout change; it
    // is not a thing to do casually.
    //
    // Each registration contributes TWO registry entries (the elements and the
    // slot->world map), atomically.
    //
    // APPEND-ONLY. A new array belongs AFTER every existing one, never between
    // two: FOUR of the five golden scenario headers
    // (tests/golden/scenarios/*.scenario.yaml) carry an
    // `old + suffix = actual, match=YES` line, and a mid-list insertion would
    // silently invalidate that argument for every one of them at once rather
    // than merely adding a new digest to check. (quad_hover carries no such
    // line: it is the fifth scenario, generated after that regeneration
    // rather than continued through it -- which is the "not merely add a
    // fifth to check" the test's own comment refers to.)
    //
    // A module's arrays are placed by its declarations, not by a call here:
    // only the legacy marker (below) registers any before replay_config, and
    // compile_schedule allows the marker on the five legacy arrays alone, so a
    // module appended to a set can only append to the walk.
    //
    // AND IT IS ENFORCED BY A TEST, NOT BY THIS COMMENT -- which is what this
    // paragraph used to claim. test_determinism.cpp's
    // ReplayConfig.OccupiesItsPinnedWalkPosition asserts replay_config's
    // elements sit at walk INDEX 16 and its slot->world map at 17. Read that
    // test before appending: it pins the POSITION and deliberately NOT the
    // last-ness, because an assertion that replay_config is LAST would fail on
    // the very move that is sanctioned (appending), and its failure message
    // would then recommend registering the new array BEFORE it -- the exact
    // mid-list insertion the rule forbids, arrived at by obeying the test.
    //
    // Appending is therefore SILENT here: the index does not move, the test
    // stays green, and the cost is regenerating the corpus for the new suffix.
    //
    // HISTORICAL NOTE, because this comment carried it wrongly until 2026-09-21:
    // the structural argument it quoted was "rotors registered LAST -> pure
    // walk suffix". That premise was superseded at S5 Task 3, when
    // replay_config joined the walk after rotors; no golden has argued it
    // since. The rule the paragraph states was never wrong -- only its
    // citation and its claim to be the sole guard.
    // -----------------------------------------------------------------------
    Result<ArrayId<WorldParams>> world_params_id =
        sim.arenas_.register_array<WorldParams>(kWorldParamsArray, 1);
    if (!world_params_id) return std::unexpected(world_params_id.error());
    sim.world_params_id_ = *world_params_id;

    Result<ArrayId<BodyState>> bodies_id =
        sim.arenas_.register_array<BodyState>(kBodiesArray, layout->body_capacity);
    if (!bodies_id) return std::unexpected(bodies_id.error());
    sim.bodies_id_ = *bodies_id;

    // Per-slot generation counters. DIRECT-INDEXED, NEVER SLOT-ALLOCATED --
    // see the note above rebuild_views() for why, and why its slot->world map
    // is uniformly "free".
    Result<ArrayId<uint32_t>> body_gen_id =
        sim.arenas_.register_array<uint32_t>(kBodyGenerationArray, layout->body_capacity);
    if (!body_gen_id) return std::unexpected(body_gen_id.error());
    sim.body_gen_id_ = *body_gen_id;

    // THE MODULE ARRAYS (module-API stage 4) are registered from the set's
    // declarations. compile_schedule tabled them in registration order
    // (schedule_.arrays), and each registers exactly what its hand-written
    // register_array<T>(name, capacity) call registered before stage 4: the
    // elements and the map, the same element size, the same per-world capacity
    // (array_capacity() above), zero-filled. Each built-in array's own
    // rationale -- why it is registered, why a ring is direct-indexed, why
    // rotors share the force-element budget -- sits beside its declaration in
    // sim/standard_modules.cpp.
    //
    // THE LEGACY MARKER is what keeps the goldens' walk. Five module arrays
    // predate replay_config: drag_bodies, dryden, imu_sensors, imu_ring and
    // rotors. The four modules that declare them (drag, dryden, imu, rotor)
    // carry the marker, so their arrays register HERE, before replay_config,
    // in set order -- and the standard set's order is the order these arrays
    // were registered in by hand. compile_schedule lets no other array carry
    // the marker and no legacy array go without it, so nothing else can
    // register at or before replay_config's position.
    sim.module_array_ids_.assign(sim.schedule_.arrays.size(), ArrayIndex{});
    const ExtentRows rows{layout->body_capacity, layout->element_capacity, layout->sensor_capacity};
    const auto register_module_arrays = [&sim, &rows](bool legacy) -> Result<void> {
        for (std::size_t i = 0; i < sim.schedule_.arrays.size(); ++i) {
            const modules::CompiledArray& array = sim.schedule_.arrays[i];
            if (array.legacy_walk != legacy) continue;
            const Result<uint32_t> capacity = array_capacity(sim.schedule_, i, rows);
            if (!capacity) return std::unexpected(capacity.error());
            const Result<ArrayIndex> index = sim.arenas_.register_bytes(array.name, array.elem_size, *capacity);
            if (!index) return std::unexpected(index.error());
            sim.module_array_ids_[i] = *index;
        }
        return {};
    };
    if (Result<void> legacy = register_module_arrays(true); !legacy) return std::unexpected(legacy.error());

    // THE RUN'S IDENTITY (ticket M-1): (dt_ns, substeps, config_hash), as
    // registered state so that it rides every blob and restore() can refuse a
    // blob produced under a different one. See ReplayConfig in
    // sim/simulation.hpp for what problem that solves; see restore() below for
    // the check itself.
    //
    // REGISTERED HERE, AT WALK POSITION 16, AND THAT POSITION IS WHAT IS
    // PINNED. The committed goldens' provenance blocks argue that this array
    // joined the walk as a pure SUFFIX -- every earlier array kept its position,
    // so every earlier digest is the new one's prefix -- and that argument
    // survives exactly as long as nothing is registered at or before this call.
    //
    // The rule is therefore about POSITION, not about being LAST. An array
    // APPENDED BELOW this one is the sanctioned move (gnss_sensors and
    // gnss_ring took it first): every existing entry keeps its index, the
    // corpus regenerates once for the new suffix, and this paragraph stays
    // true. Registering one ABOVE this one -- anywhere among the eight arrays
    // before it -- shifts every later entry and invalidates the continuation
    // argument for all four digests at once, which is a different and much more
    // expensive act. ReplayConfig.OccupiesItsPinnedWalkPosition
    // (tests/test_determinism.cpp) enforces precisely that and nothing more: it
    // asserts this array's INDEX, so appending below is silent and only an
    // insertion at or before it can fail.
    //
    // ONE ROW PER WORLD, holding the same set-wide record N times, and that
    // deserves a word because it is a real cost (32 bytes and one map entry per
    // world) paid for a real reason. ArenaSet is the ONLY door to registered
    // storage (state/arenas.hpp), and it partitions every array it registers by
    // world -- there is no "one global row" shape. The alternative is a
    // non-arena registration of a Simulation MEMBER, which the state registry
    // does support (state/registry.hpp) and which is unusable here: the
    // registry would cache a pointer INTO this object, and this object is moved
    // out of create() by value. Duplicating a constant is the cheap, safe
    // version of that trade; every row is written identically below, a test
    // pins that they stay identical, and restore()'s cross-check compares the
    // WHOLE array's bytes rather than row 0 -- so the duplication is checked,
    // not merely assumed.
    Result<ArrayId<ReplayConfig>> replay_config_id =
        sim.arenas_.register_array<ReplayConfig>(std::string(kReplayConfigArray), 1);
    if (!replay_config_id) return std::unexpected(replay_config_id.error());
    sim.replay_config_id_ = *replay_config_id;

    // EVERY OTHER MODULE ARRAY, APPENDED BELOW replay_config: the move the
    // paragraph above sanctions, in set order. In the standard set that is
    // gnss_sensors and gnss_ring, the first time the append was taken: every
    // earlier entry keeps its index, replay_config stays at 16, and each
    // golden's continuation argument extends by a new suffix instead of being
    // invalidated. GoldenCorpus.TheDataScenariosReproduceTheRetiredBuilderCorpus (retired 2026-11-23)
    // checks that claim over precisely those entries. A module appended to the
    // standard set registers after them, so the standard walk's 22 entries
    // keep their indices too.
    if (Result<void> appended = register_module_arrays(false); !appended) {
        return std::unexpected(appended.error());
    }

    // THE BUILT-INS' TYPED IDS, minted from the table by name.
    // check_builtin_arrays() above refused a set that omits one of these or
    // declares it with another shape, so each lookup finds its array with its
    // row's size; a misspelt name here fails every create(), never silently.
    const auto mint = [&sim]<class Row>(ArrayId<Row>& id, std::string_view name) -> Result<void> {
        const Result<ArrayIndex> index = sim.module_array(name);
        if (!index) return std::unexpected(index.error());
        const Result<ArrayId<Row>> typed = sim.arenas_.typed<Row>(*index);
        if (!typed) return std::unexpected(typed.error());
        id = *typed;
        return {};
    };
    for (const Result<void>& minted :
         {mint(sim.drag_id_, "drag_bodies"), mint(sim.dryden_id_, "dryden"), mint(sim.imu_id_, "imu_sensors"),
          mint(sim.imu_ring_id_, "imu_ring"), mint(sim.rotors_id_, "rotors"), mint(sim.gnss_id_, "gnss_sensors"),
          mint(sim.gnss_ring_id_, "gnss_ring")}) {
        if (!minted) return std::unexpected(minted.error());
    }

    // -----------------------------------------------------------------------
    // Seed the per-world rows.
    // -----------------------------------------------------------------------
    Result<std::span<WorldParams>> params = sim.arenas_.array(sim.world_params_id_);
    if (!params) return std::unexpected(params.error());

    for (uint32_t w = 0; w < layout->world_count; ++w) {
        const Environment& env = desc.worlds[w].world.environment;
        WorldParams& row = (*params)[w];

        // FIELD-WISE, NOT WHOLE-OBJECT. WorldParams has eight bytes of real,
        // addressable TAIL PADDING (layout.hpp: named fields end at 56, the
        // std430 stride is 64). ArenaSet zero-fills arena storage, and
        // test_state.cpp pins that those bytes read as zero in a snapshot;
        // assigning a stack temporary over the row would copy that temporary's
        // indeterminate padding instead, and two otherwise identical runs could
        // then differ byte-wise. Every write to an arena row in this file is
        // field-wise for that reason.
        row.gravity = env.gravity;
        row.air_density = env.air_density;
        row.wind = env.wind;
        row._p = 0.0f;
        // The ARENA PARTITION size, which is the set's maximum -- this is the
        // bound a dispatch range-checks against. The world's own declared
        // capacity is the smaller number spawn() enforces; see WorldSetLayout.
        row.body_capacity = layout->body_capacity;
        row.body_count = 0;
        row.seed = desc.worlds[w].seed;
        row._reserved0 = 0;

        // THE DECLARED STREAMS (sim/module.hpp's SEEDED STREAMS), derived from
        // row.seed, so this must come AFTER the seed is written. No attached
        // row is live yet, so this derives the per_world ones: in the standard
        // set, dryden's, whose dryden_init also places the filter on its
        // stationary distribution so the world starts gusty rather than
        // burning off a spin-up transient. reseed() runs the same walk.
        if (Result<void> derived = sim.derive_streams(w); !derived) return std::unexpected(derived.error());
    }

    // -----------------------------------------------------------------------
    // The run's identity, written ONCE and never again by anything in this
    // engine. Read the ReplayConfig doc comment in the header for why a
    // constant lives in the state arenas at all.
    //
    // config_hash() is computed from the DESC, here, at the only moment the
    // desc is in scope: Simulation does not retain it (WorldConfig is a lossy
    // projection of it, by design), so this is the one and only chance to take
    // its identity. Which also means the hash covers the CREATING desc for the
    // life of the object -- reseed() rewrites WorldParams::seed rows without
    // touching the desc, so it deliberately does not touch this row either.
    // See sim/world_set.hpp's fold-order contract.
    // -----------------------------------------------------------------------
    Result<std::span<ReplayConfig>> replay_config = sim.arenas_.array(sim.replay_config_id_);
    if (!replay_config) return std::unexpected(replay_config.error());
    const uint64_t hash = config_hash(desc);
    for (uint32_t w = 0; w < layout->world_count; ++w) {
        // FIELD-WISE, like every other arena write in this file. ReplayConfig
        // has no implicit padding (the battery in the header pins that), so a
        // whole-object assignment would in fact be safe here -- but the
        // discipline is uniform on purpose: the day a field is added, the safe
        // form is already the form in use.
        ReplayConfig& row = (*replay_config)[w];
        row.dt_ns = dt_ns;
        row.substeps = substeps;
        row._pad = 0;
        row.config_hash = hash;
        // The anchor's identity, 0 for a plain world (L85 SP-2): see ReplayConfig.
        const std::optional<geo::Geodetic>& anchor = desc.worlds[w].world.anchor;
        row.anchor_identity = anchor ? geo::anchor_identity(*anchor) : uint64_t{0};
    }

    // The anchors and their local frames, once (L85 SP-2, SP-3): configuration read at poll time, never state.
    sim.anchors_.assign(layout->world_count, std::nullopt);
    sim.geo_frames_.assign(layout->world_count, std::nullopt);
    for (uint32_t w = 0; w < layout->world_count; ++w) {
        if (const std::optional<geo::Geodetic>& anchor = desc.worlds[w].world.anchor) {
            sim.anchors_[w] = geo::canonical_anchor(*anchor);
            sim.geo_frames_[w] = geo::make_local_frame(*sim.anchors_[w]);
        }
    }

    sim.views_.resize(layout->world_count);
    // Every pass's declared-state views (module-API stage 4, Task 6), sized
    // once; rebuild_views() below fills them.
    sim.pass_view_begin_.reserve(sim.schedule_.passes.size() + 1);
    sim.pass_view_begin_.push_back(0);
    for (const modules::CompiledPass& pass : sim.schedule_.passes) {
        sim.pass_view_begin_.push_back(sim.pass_view_begin_.back() + static_cast<uint32_t>(pass.state.size()));
    }
    // The rebuild hooks' views (stage 7, Task C3) follow the passes', one range per module with a hook.
    sim.hook_view_begin_.push_back(sim.pass_view_begin_.back());
    for (uint32_t m = 0; m < sim.schedule_.modules.size(); ++m) {
        const modules::CompiledModule& mod = sim.schedule_.modules[m];
        if (mod.rebuild_cpu == nullptr && mod.rebuild_gpu == nullptr) continue;
        sim.hook_modules_.push_back(m);
        sim.hook_view_begin_.push_back(sim.hook_view_begin_.back() + static_cast<uint32_t>(mod.rebuild_state.size()));
    }
    sim.pass_views_.assign(sim.hook_view_begin_.back(), StateView{});
    sim.has_resident_ = std::any_of(sim.schedule_.arrays.begin(), sim.schedule_.arrays.end(),
                                    [](const modules::CompiledArray& a) { return a.residency == modules::Residency::device; });
    sim.view_fault_ = std::make_unique<ViewFault>();
    // The field sample rows, sized once and zero-filled (module-API stage 3).
    sim.field_rows_.assign(static_cast<std::size_t>(layout->world_count) * sim.schedule_.field_stride, 0.0f);
    // The configuration tables (module-API stage 4, Task 7), built here from
    // no models -- so a pass that reads one before any model is registered
    // sees an empty table -- and rebuilt by register_model().
    // The contact sets' table and the bound tables (L10) are found here, once.
    for (std::size_t i = 0; i < sim.schedule_.tables.size(); ++i) {
        if (sim.schedule_.tables[i].name == physics::kContactSetsTable) sim.contact_table_ = i;
        if (sim.schedule_.tables[i].binding != compute::kNoBinding) sim.bound_tables_.push_back(i);
    }
    sim.config_tables_.assign(sim.schedule_.tables.size(), std::vector<float>{});
    if (Result<void> built = sim.build_config_tables(sim.config_tables_); !built) {
        return std::unexpected(built.error());
    }
    // THE DECLARED SCRATCH (module-API stage 4, Task 7b; sim/module.hpp's
    // ScratchDecl): allocated and zero-filled HERE, once, and never cleared by
    // the engine again -- zero at every substep boundary is the declaring
    // module's invariant. Not registered, so nothing here moves the walk, the
    // schema hash, a digest or a blob. Aligned like an arena (row_size<T>()
    // allows a 16-byte row alignment), and nothrow like one, so a failed
    // allocation is capacity_exceeded rather than an exception. The row count
    // cannot overflow: world_count * body_capacity already sized `bodies`.
    sim.scratch_rows_.resize(sim.schedule_.scratch.size());
    for (std::size_t i = 0; i < sim.schedule_.scratch.size(); ++i) {
        const modules::CompiledScratch& scratch = sim.schedule_.scratch[i];
        ScratchRows& storage = sim.scratch_rows_[i];
        storage.capacity_per_world = scratch_rows_per_world(scratch, layout->body_capacity);
        const std::size_t byte_size =
            std::size_t{layout->world_count} * storage.capacity_per_world * scratch.elem_size;
        if (byte_size == 0) continue;
        void* raw = ::operator new[](byte_size, std::align_val_t{kStd430StructAlignment}, std::nothrow);
        if (raw == nullptr) {
            return std::unexpected(Error{Code::capacity_exceeded, "Simulation::create: scratch '" + scratch.module +
                                                                      "." + scratch.name + "': allocation failed"});
        }
        std::memset(raw, 0, byte_size);
        storage.bytes.reset(static_cast<std::byte*>(raw));
    }
    // One-shot sizing so the broad phase never allocates in the steady state
    // (physics/grid.hpp's GridScratch note). Worst case is one entry and one
    // run per body slot in the whole set.
    sim.scratch_.reserve(static_cast<std::size_t>(layout->world_count) *
                         static_cast<std::size_t>(layout->body_capacity));

    if (Result<void> views = sim.rebuild_views(); !views) {
        return std::unexpected(views.error());
    }

    // -----------------------------------------------------------------------
    // S6 Task 5: the vulkan-path backend. StepShape mirrors the VALIDATED
    // layout this function already derived above (`*layout`) plus the two
    // scalars (substeps, h) and the config flag this function also already
    // has in scope, the two SDF extents, and, as data, the registered walk and
    // the declared scratch -- see compute/backend.hpp's StepShape doc comment
    // for why it carries these and nothing else.
    // -----------------------------------------------------------------------
    if (backend.kind == compute::BackendKind::vulkan) {
        // NO UNPORTED-PASS GATE HERE ANY MORE (S6 Task 8). Through Task 7 this
        // was where check_vulkan_unported_config() refused a TURBULENT world
        // set, because MediumUpdate was a stub and its gusts would have been
        // silently absent from the trajectory. All eight schedule slots now
        // have a kernel or are inert by design on both backends, so there is
        // nothing left to refuse -- see simulation.hpp's note where that
        // function and its state-time twin used to be declared.

        // The SDF extents ARE shape (compute/backend.hpp's StepShape note):
        // they size two device buffers and are fixed for this Simulation's
        // life, because the per-world SdfProgram is configuration.
        uint32_t sdf_node_count = 0;
        uint32_t sdf_transform_count = 0;
        for (const WorldConfig& config : sim.configs_) {
            sdf_node_count += static_cast<uint32_t>(config.sdf.nodes.size());
            sdf_transform_count += static_cast<uint32_t>(config.sdf.transforms.size());
        }

        compute::StepShape shape{};
        shape.world_count = layout->world_count;
        shape.body_capacity = layout->body_capacity;
        shape.element_capacity = layout->element_capacity;
        shape.sensor_capacity = layout->sensor_capacity;
        shape.substeps = substeps;
        shape.h = h;
        shape.batch_dynamic_collision = layout->uniform_dynamic_params;
        shape.sdf_node_count = sdf_node_count;
        shape.sdf_transform_count = sdf_transform_count;

        // The registered walk, as data (module-API stage 4): the mirror makes
        // one device buffer per entry, so every module array -- a developer's
        // included -- reaches the device from its declaration. Registration
        // above already refused any capacity this refuses.
        Result<std::vector<compute::StateArrayShape>> arrays = state_array_shapes(sim.schedule_, shape);
        if (!arrays) return std::unexpected(arrays.error());
        shape.arrays = std::move(*arrays);
        // The declared scratch, as data (Task 7b): the mirror makes, zero-fills
        // and binds a derived buffer for each one that names a binding, and
        // never uploads or reads one back.
        shape.scratch = scratch_shapes(sim.schedule_, shape);
        // The bound configuration tables (L10): a buffer each, at its capacity.
        shape.tables = table_shapes(sim.schedule_);
        // The optional bindings this set holds (module API stage 6): the recorder bakes the bits into every
        // dispatch, and the mirror binds a zeroed buffer at each one whose array the walk above does not carry.
        shape.switches = optional_switches(sim.schedule_);
        if (sim.schedule_.points.present) {
            const auto points = std::ranges::find(sim.schedule_.arrays, modules::kPointsArray, &modules::CompiledArray::name);
            if (points != sim.schedule_.arrays.end()) {
                const ExtentRows shape_rows{shape.body_capacity, shape.element_capacity, shape.sensor_capacity};
                const Result<uint32_t> capacity = array_capacity(sim.schedule_, static_cast<std::size_t>(points - sim.schedule_.arrays.begin()), shape_rows);
                if (!capacity) return std::unexpected(capacity.error());
                shape.point_rows = *capacity;
            }
        }
        // The one module configuration image that names the config buffer (stage 7, Task C1): the mirror uploads these bytes.
        for (const modules::CompiledModule& mod : sim.schedule_.modules) {
            if (mod.config_binding == compute::kNoBinding) continue;
            shape.config_image = mod.config;
            shape.config_binding = mod.config_binding;
        }
        // The rebuild hooks (Task C3): on the device each module's hook is its GPU recipe, an on-demand recording. A module
        // with only a CPU hook has no device meaning for its derived buffers, so Vulkan refuses it rather than skip it.
        std::vector<compute::GpuPass> rebuild_chain;
        for (const modules::CompiledModule& mod : sim.schedule_.modules) {
            if (mod.rebuild_cpu != nullptr && mod.rebuild_gpu == nullptr) {
                return std::unexpected(Error{Code::unavailable,
                                             "module '" + mod.name + "' has a rebuild_cpu hook but no rebuild_gpu; the Vulkan "
                                             "backend cannot rebuild its derived buffers and refuses rather than skip it"});
            }
            if (mod.rebuild_gpu != nullptr) {
                rebuild_chain.push_back(compute::GpuPass{.name = mod.name + ".rebuild", .custom = mod.rebuild_gpu});
            }
        }

        // NO RunParams ARGUMENT AS OF S6 TASK 6b (checkpoint-1 ruling):
        // PassParams no longer carries a per-batch ContactParams/GridParams
        // (compute/vulkan/step_recorder.hpp's PassParams doc comment has the
        // ruling), so VulkanBackend::create() takes the shape and the GPU chain
        // -- the compiled schedule's passes, in order (module-API plan, stage
        // 2). Per-world material still reaches the device -- see the
        // contact_params and grid_params uploads a few lines further down.
        const std::vector<compute::GpuPass> gpu_chain = modules::gpu_passes(sim.schedule_);
        Result<std::unique_ptr<compute::VulkanBackend>> vulkan_backend =
            compute::VulkanBackend::create(backend, shape, gpu_chain, rebuild_chain);
        if (!vulkan_backend) return std::unexpected(vulkan_backend.error());
        sim.vulkan_backend_ = std::move(*vulkan_backend);

        // dryden_params (binding 13): uploaded exactly ONCE, here, not on
        // every step() -- it is per-world CONFIGURATION
        // (WorldConfig::turbulence, immutable for a Simulation's lifetime),
        // not registered state, so it never appears in the ArenaSet
        // upload()/readback() exchange step() drives. `sim.configs_` is
        // used (not the local `configs` above, already moved-from into
        // `sim` by this point) and copied into a CONTIGUOUS buffer first:
        // WorldConfig interleaves turbulence with sdf/contacts/grid, so a
        // span directly over sim.configs_ would have the wrong stride.
        std::vector<DrydenParams> dryden_params_upload;
        dryden_params_upload.reserve(layout->world_count);
        for (uint32_t w = 0; w < layout->world_count; ++w) {
            dryden_params_upload.push_back(sim.configs_[w].turbulence);
        }
        const std::span<const std::byte> dryden_bytes =
            std::as_bytes(std::span<const DrydenParams>(dryden_params_upload));
        if (Result<void> uploaded = sim.vulkan_backend_->upload_dryden_params(
                dryden_bytes, static_cast<uint32_t>(sizeof(DrydenParams)), layout->world_count);
            !uploaded) {
            return std::unexpected(uploaded.error());
        }

        // -----------------------------------------------------------------
        // S6 Task 6: the same once-only, config-not-state upload, for the two
        // records CollisionStatic reads.
        //
        // THE SDF PROGRAMS (bindings 14-16). Flattened -- every world's nodes
        // and transforms concatenated, plus a per-world range record -- by
        // compute/sdf_program.hpp, which is also where the "why three buffers"
        // and "why the node's transform index stays world-local" reasoning
        // lives. A pointer vector is built first because flatten_sdf_programs()
        // takes a span of programs and WorldConfig interleaves the SdfProgram
        // with three other members, so a span over configs_ would have the
        // wrong stride -- the identical reason the dryden upload above copies
        // into a contiguous buffer.
        // -----------------------------------------------------------------
        std::vector<const SdfProgram*> programs;
        programs.reserve(layout->world_count);
        for (uint32_t w = 0; w < layout->world_count; ++w) {
            programs.push_back(&sim.configs_[w].sdf);
        }
        const compute::SdfUpload sdf =
            compute::flatten_sdf_programs(std::span<const SdfProgram* const>(programs));
        if (Result<void> uploaded = sim.vulkan_backend_->upload_sdf_program(
                std::as_bytes(std::span<const compute::SdfNodeRow>(sdf.nodes)),
                std::as_bytes(std::span<const compute::SdfTransformRow>(sdf.transforms)),
                std::as_bytes(std::span<const compute::SdfWorldRange>(sdf.ranges)));
            !uploaded) {
            return std::unexpected(uploaded.error());
        }

        // THE PER-WORLD CONTACT MATERIAL (binding 19). Per world, not per run:
        // tests/golden/scenarios/bounce.scenario.yaml is a restitution ladder
        // whose four worlds carry four different records, and CollisionStatic
        // reads its own world's row exactly as the cpu pass reads `w.contacts`.
        std::vector<physics::ContactParams> contacts_upload;
        contacts_upload.reserve(layout->world_count);
        for (uint32_t w = 0; w < layout->world_count; ++w) {
            contacts_upload.push_back(sim.configs_[w].contacts);
        }
        if (Result<void> uploaded = sim.vulkan_backend_->upload_contact_params(
                std::as_bytes(std::span<const physics::ContactParams>(contacts_upload)),
                static_cast<uint32_t>(sizeof(physics::ContactParams)), layout->world_count);
            !uploaded) {
            return std::unexpected(uploaded.error());
        }

        // THE PER-WORLD GRID CONFIG (binding 20, S6 Task 6b -- checkpoint-1
        // ruling). Same per-world reasoning as contact_params immediately
        // above, and the direct closure of that task: a world set may be
        // heterogeneous, so a single per-dispatch cell_size cannot serve
        // every world. No kernel reads this buffer yet (T7's CollisionDynamic
        // is the first consumer -- see bindings.slang binding 20's comment),
        // but it is uploaded now, unconditionally, so a world set built today
        // is already correct once that kernel lands.
        std::vector<physics::GridParams> grid_upload;
        grid_upload.reserve(layout->world_count);
        for (uint32_t w = 0; w < layout->world_count; ++w) {
            grid_upload.push_back(sim.configs_[w].grid);
        }
        if (Result<void> uploaded = sim.vulkan_backend_->upload_grid_params(
                std::as_bytes(std::span<const physics::GridParams>(grid_upload)),
                static_cast<uint32_t>(sizeof(physics::GridParams)), layout->world_count);
            !uploaded) {
            return std::unexpected(uploaded.error());
        }

        // THE BOUND CONFIGURATION TABLES (L10), as built from no models above;
        // register_model() uploads them again each time it rebuilds them.
        if (Result<void> uploaded = sim.upload_config_tables(sim.config_tables_); !uploaded) {
            return std::unexpected(uploaded.error());
        }
    }

    // The device-resident arrays start zero on the device; the host rows are what the first step must see (Task C2).
    if (sim.vulkan_backend_ && sim.has_resident_) sim.resident_state_ = ResidentState::host_newer;
    // The rebuild hooks (stage 7, Task C3): what is derived from the configuration and the initial rows, before the first step.
    if (Result<void> rebuilt = sim.run_rebuilds(); !rebuilt) return std::unexpected(rebuilt.error());
    return sim;
}

// A linear scan in set order: the table is a handful of rows, and a lookup
// happens at create() and in host calls, never in a step.
Result<ArrayIndex> Simulation::module_array(std::string_view name) const {
    for (std::size_t i = 0; i < schedule_.arrays.size(); ++i) {
        if (schedule_.arrays[i].name == name) return module_array_ids_[i];
    }
    return std::unexpected(
        missing("module_array: no module in this set declares an array '" + std::string(name) + "'"));
}

// A linear scan, like module_array(): a host call, never in a step.
Result<std::span<const float>> Simulation::config_table(std::string_view name) const {
    for (std::size_t i = 0; i < schedule_.tables.size(); ++i) {
        if (schedule_.tables[i].name == name) return std::span<const float>(config_tables_[i]);
    }
    return std::unexpected(
        missing("config_table: no module in this set declares a table '" + std::string(name) + "'"));
}

namespace {

// An exact non-negative integer below 2^24, as the contact sets' range rows
// spell first and count (physics/contact_sets.hpp).
[[nodiscard]] bool exact_index(float f) noexcept {
    return f >= 0.0f && f < 16777216.0f && static_cast<float>(static_cast<uint32_t>(f)) == f;
}

// The contact sets' row layout, checked once per build so neither the CPU
// pass nor the kernel can read past the table (L10). "" when it holds.
[[nodiscard]] std::string contact_layout_fault(std::span<const float> t, std::size_t model_count) {
    if (t.empty()) return {};
    if (t.size() % physics::kContactSetRowFloats != 0) return "its floats are not whole float4 rows";
    const std::size_t rows = t.size() / physics::kContactSetRowFloats;
    if (rows < model_count) {
        return std::to_string(rows) + " rows cannot hold " + std::to_string(model_count) + " models' range rows";
    }
    for (std::size_t m = 0; m < model_count; ++m) {
        const float first = t[m * physics::kContactSetRowFloats];
        const float count = t[m * physics::kContactSetRowFloats + 1];
        const std::string which = "model " + std::to_string(m + 1) + "'s range row";
        if (!exact_index(first) || !exact_index(count)) return which + " is not two exact integers";
        const auto f = static_cast<std::size_t>(first);
        const auto c = static_cast<std::size_t>(count);
        if (c == 0 && f != 0) return which + " has no points but starts at row " + std::to_string(f);
        if (c != 0 && (f < model_count || f + c > rows)) {
            return which + " names rows [" + std::to_string(f) + ", " + std::to_string(f + c) +
                   "), outside the point rows [" + std::to_string(model_count) + ", " + std::to_string(rows) + ")";
        }
    }
    return {};
}

}  // namespace

Result<void> Simulation::build_config_tables(std::vector<std::vector<float>>& out) const {
    out.resize(schedule_.tables.size());
    for (std::size_t i = 0; i < schedule_.tables.size(); ++i) {
        const modules::CompiledTable& table = schedule_.tables[i];
        // EMPTY, then built: ConfigBuildFn's contract. clear() keeps the
        // capacity, so a table that does not grow is rebuilt in place.
        out[i].clear();
        table.build(std::span<const vehicles::ModelType>(models_), out[i]);
        const std::string name = table.module + "." + table.name;
        // L11: a fixed capacity, on both backends, so a registration the
        // device could not take is refused on the CPU too.
        if (table.capacity != 0 && out[i].size() > table.capacity) {
            return std::unexpected(Error{Code::capacity_exceeded,
                                         "register_model: table '" + name + "' would hold " +
                                             std::to_string(out[i].size()) + " floats, past its capacity of " +
                                             std::to_string(table.capacity) + " (" + std::to_string(models_.size()) +
                                             " models)"});
        }
        if (i == contact_table_) {
            if (const std::string fault = contact_layout_fault(out[i], models_.size()); !fault.empty()) {
                return std::unexpected(internal("register_model: table '" + name +
                                                "' breaks physics/contact_sets.hpp's row layout: " + fault));
            }
        }
    }
    return {};
}

Result<void> Simulation::upload_config_tables(const std::vector<std::vector<float>>& tables) {
    if (!vulkan_backend_) return {};
    for (std::size_t d = 0; d < bound_tables_.size(); ++d) {
        const std::vector<float>& t = tables[bound_tables_[d]];
        if (Result<void> up = vulkan_backend_->upload_table(static_cast<uint32_t>(d),
                                                              std::as_bytes(std::span<const float>(t)));
            !up) {
            return up;
        }
    }
    return {};
}

// THE REGISTRY IDENTITY (L10/L11), spelt byte by byte so it is the same on
// every platform. While every configuration table is empty it IS
// vehicles::model_registry_identity(models_), so such a registry's blobs are
// master's. Otherwise FNV-1a 64 (core/rng.hpp's constants) over: the byte 0xFE
// and the 13 ASCII bytes "config_tables"; the models' fold as 8 bytes
// little-endian; the table count (u32); then per table in schedule order its
// module, 0x00, its name, 0x00, its float count (u32) and each float's 32-bit
// pattern (u32), all little-endian.
uint64_t Simulation::registry_identity() const {
    const uint64_t models = vehicles::model_registry_identity(models_);
    bool any = false;
    for (const std::vector<float>& t : config_tables_) any = any || !t.empty();
    uint64_t result = models;
    if (any) {
        uint64_t h = rng::kFnv1aOffsetBasis;
        const auto byte = [&h](uint8_t b) {
            h ^= b;
            h *= rng::kFnv1aPrime;
        };
        const auto u32 = [&byte](uint32_t v) {
            for (int i = 0; i < 4; ++i) byte(static_cast<uint8_t>(v >> (8 * i)));
        };
        const auto text = [&byte](std::string_view s) {
            for (const char c : s) byte(static_cast<uint8_t>(c));
            byte(0);
        };
        byte(0xFE);
        for (const char c : std::string_view("config_tables")) byte(static_cast<uint8_t>(c));
        for (int i = 0; i < 8; ++i) byte(static_cast<uint8_t>(models >> (8 * i)));
        u32(static_cast<uint32_t>(config_tables_.size()));
        for (std::size_t i = 0; i < config_tables_.size(); ++i) {
            text(schedule_.tables[i].module);
            text(schedule_.tables[i].name);
            u32(static_cast<uint32_t>(config_tables_[i].size()));
            for (const float f : config_tables_[i]) u32(std::bit_cast<uint32_t>(f));
        }
        result = h;
    }

    // THE PARTS TAIL (stage 7, Task C1; L35 question 1). Only a schedule that declares a part table (a configuration table named
    // modules::kPartTableName) folds the models' parts, and only the models that have some: FNV-1a 64 over 0xFD, the ASCII bytes
    // "parts", the identity so far as 8 bytes little-endian, the count of models with parts (u32), then per such model, in
    // registration order, its registration index (u32) and vehicles::parts_identity() as 8 bytes little-endian. A set without
    // a part table, which is every set today, and a registry with no parts anywhere, keep the value they have.
    const bool part_table = std::any_of(schedule_.tables.begin(), schedule_.tables.end(),
                                        [](const modules::CompiledTable& t) { return t.name == modules::kPartTableName; });
    if (part_table) {
        uint32_t with_parts = 0;
        for (const vehicles::ModelType& m : models_) with_parts += m.parts.empty() ? 0u : 1u;
        if (with_parts != 0) {
            uint64_t h = rng::kFnv1aOffsetBasis;
            const auto byte = [&h](uint8_t b) {
                h ^= b;
                h *= rng::kFnv1aPrime;
            };
            const auto u32 = [&byte](uint32_t v) {
                for (int i = 0; i < 4; ++i) byte(static_cast<uint8_t>(v >> (8 * i)));
            };
            const auto u64 = [&byte](uint64_t v) {
                for (int i = 0; i < 8; ++i) byte(static_cast<uint8_t>(v >> (8 * i)));
            };
            byte(0xFD);
            for (const char c : std::string_view("parts")) byte(static_cast<uint8_t>(c));
            u64(result);
            u32(with_parts);
            for (std::size_t i = 0; i < models_.size(); ++i) {
                if (models_[i].parts.empty()) continue;
                u32(static_cast<uint32_t>(i));
                u64(vehicles::parts_identity(models_[i]));
            }
            result = h;
        }
    }
    return result;
}

uint32_t Simulation::contact_set_of(ModelTypeId model) const noexcept {
    if (contact_table_ == kNoContactTable || model.is_null()) return 0;
    // L82b: a model with a contact shape takes the shape's points as its ground response, not its L9 set. The lane is 0, so
    // static_contact.resolve (not edited) takes the proxy sphere for the body and rigid_contact.resolve answers for the points.
    if (model.value <= models_.size() && models_[model.value - 1u].shape.has_value()) return 0;
    const std::vector<float>& t = config_tables_[contact_table_];
    const std::size_t at = (static_cast<std::size_t>(model.value) - 1u) * physics::kContactSetRowFloats + 1u;
    if (at >= t.size()) return 0;
    return t[at] > 0.0f ? model.value : 0u;
}

// ---------------------------------------------------------------------------
// views
// ---------------------------------------------------------------------------
//
// SIX ARRAYS ARE DIRECT-INDEXED RATHER THAN SLOT-ALLOCATED: world_params,
// dryden and replay_config (one row per world, indexed by world id -- they have
// no lifecycle, so alloc_slot/free_slot would be ceremony around a constant),
// body_generation (one row per BODY slot, indexed by that slot -- it must
// SURVIVE its slot being freed, and free_slot zero-fills, which would erase the
// very counter it exists to preserve), and imu_ring and gnss_ring (kRingDepth
// rows per SENSOR slot, indexed by that slot -- a ring's lifetime IS its
// sensor's, so a second alloc/free lifecycle would only be a thing to keep in
// step; the despawn cascade, free_rows_of(), zeroes a sensor's window when it
// frees the sensor's row). Every per_world, per_body and per_row module array
// is direct-indexed the same way.
//
// The consequence is that those arrays' slot->world maps stay uniformly
// kInvalidWorld. They are still carried by the registry walk, still snapshotted
// and still resynced on restore -- an all-free map resyncs to an all-free set,
// which is consistent -- and they cost four bytes a slot for the uniformity of
// having exactly one way to obtain arena storage.
// ---------------------------------------------------------------------------

Result<void> Simulation::rebuild_views() {
    Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    Result<std::span<const uint32_t>> body_map = arenas_.slot_to_world(bodies_id_);
    if (!body_map) return std::unexpected(body_map.error());
    Result<std::span<physics::DragBodyRow>> drag = arenas_.array(drag_id_);
    if (!drag) return std::unexpected(drag.error());
    Result<std::span<WorldParams>> params = arenas_.array(world_params_id_);
    if (!params) return std::unexpected(params.error());
    Result<std::span<DrydenState>> dryden = arenas_.array(dryden_id_);
    if (!dryden) return std::unexpected(dryden.error());
    Result<std::span<sensors::ImuSensorRow>> imu = arenas_.array(imu_id_);
    if (!imu) return std::unexpected(imu.error());
    Result<std::span<sensors::ImuSample>> imu_ring = arenas_.array(imu_ring_id_);
    if (!imu_ring) return std::unexpected(imu_ring.error());
    Result<std::span<sensors::GnssSensorRow>> gnss = arenas_.array(gnss_id_);
    if (!gnss) return std::unexpected(gnss.error());
    Result<std::span<sensors::GnssFix>> gnss_ring = arenas_.array(gnss_ring_id_);
    if (!gnss_ring) return std::unexpected(gnss_ring.error());
    Result<std::span<vehicles::RotorRow>> rotors = arenas_.array(rotors_id_);
    if (!rotors) return std::unexpected(rotors.error());

    const std::size_t ring_per_world =
        static_cast<std::size_t>(layout_.sensor_capacity) * sensors::kRingDepth;

    for (uint32_t w = 0; w < layout_.world_count; ++w) {
        const std::size_t body_begin = static_cast<std::size_t>(w) * layout_.body_capacity;
        const std::size_t elem_begin = static_cast<std::size_t>(w) * layout_.element_capacity;
        const std::size_t sensor_begin = static_cast<std::size_t>(w) * layout_.sensor_capacity;

        // THE PAIRING POINT. Every per-world binding a pass reads -- the param
        // row, the body/element partitions, the turbulence filter state AND its
        // parameters -- is subscripted by the SAME `w` here, and this is the
        // only place any of them is bound. That is the whole guarantee that
        // dryden.sample writes world w's field row from world w's filter
        // alongside world w's WorldParams row: one world's air with another's
        // gusts is not expressible, rather than being a runtime assert away.
        //
        // A cheap runtime cross-check on WorldParams::seed was considered and
        // is not possible: DrydenState's stream is derived from the seed but
        // advances with every draw, so after the first substep the seed is not
        // recoverable from the row. The property is covered instead by the
        // batching-invariance test -- a crossed pairing would make world w
        // inside a four-world set diverge from the same world run alone, which
        // is precisely what that test asserts cannot happen.
        physics::WorldSubstepView& view = views_[w];
        view.params = &(*params)[w];
        view.bodies = bodies->subspan(body_begin, layout_.body_capacity);
        view.drag_elements =
            std::span<const physics::DragBodyRow>(drag->subspan(elem_begin, layout_.element_capacity));
        view.body_slot_to_world = body_map->subspan(body_begin, layout_.body_capacity);
        view.dryden = &(*dryden)[w];
        view.dryden_params = &configs_[w].turbulence;
        view.fields = std::span<float>(field_rows_).subspan(static_cast<std::size_t>(w) * schedule_.field_stride,
                                                            schedule_.field_stride);
        view.sdf = &configs_[w].sdf;
        view.contacts = configs_[w].contacts;
        view.grid = configs_[w].grid;
        view.imu_sensors = imu->subspan(sensor_begin, layout_.sensor_capacity);
        // Subscripted by the SAME `w` as everything above -- the pairing point
        // again. A world's sensors and its ring storage are bound together
        // here and nowhere else, which is what makes
        // "imu_ring.subspan(i * kRingDepth, kRingDepth) is sensor i's window"
        // true inside the pass without the pass knowing a world id.
        view.imu_ring = imu_ring->subspan(static_cast<std::size_t>(w) * ring_per_world, ring_per_world);
        // The second sensor kind, bound by the SAME `w` and the SAME
        // sensor_capacity -- so a receiver's world-local body_slot agrees with
        // the `bodies` span above exactly as an IMU's does, and its ring window
        // arithmetic is the same expression. The two arenas are separate but
        // their partitioning is not: one sensor_capacity sizes both.
        view.gnss_sensors = gnss->subspan(sensor_begin, layout_.sensor_capacity);
        view.gnss_ring =
            gnss_ring->subspan(static_cast<std::size_t>(w) * ring_per_world, ring_per_world);
        // Subscripted by the SAME `w` and, crucially, by the SAME
        // element_capacity as `drag_elements` above -- which is what makes
        // RotorRow::body_slot (a WORLD-LOCAL body index, exactly like
        // DragBodyRow's) agree with the `bodies` span bound three lines up.
        view.rotors = rotors->subspan(elem_begin, layout_.element_capacity);
    }

    // THE PASSES' DECLARED STATE (module-API stage 4, Task 6), refilled in
    // place: each declared access's view is the array its binding names --
    // all worlds' rows, world-contiguous, which world_rows() slices by the
    // same `w` the views above use -- or absent. The arenas never move, so
    // this rewrites the same values every step; refilling rather than caching
    // keeps the one rule this function exists for.
    //
    // A CONFIGURATION TABLE (Task 7) is one row of floats that every world
    // SHARES (stage 5, Task 1): elem_size 4, as many rows as it has floats, the
    // set's world_count and `shared`, so world_rows() returns the whole table
    // for every world in the set and table_rows() reads it with no world. Its
    // storage moves only in register_model(), which never runs inside a step,
    // and this runs at the top of every step. An empty table -- no model
    // registered yet -- still reads as present(), since its module is in the
    // set: its view points at g_no_table_rows and has no rows.
    //
    // Every present view holds `data`, const. Only a declared write or
    // accumulation of an array or a scratch also holds `writable` (stage 5,
    // Task 2); a read and every table leave it null, so a pass that declared a
    // read cannot get mutable rows through its view (state/state_view.hpp).
    //
    // Every view, absent ones included, carries its index here as its id and
    // points at view_fault_, where an accessor records a misuse for step() to
    // refuse (state/state_view.hpp).
    const std::size_t pass_count = schedule_.passes.size();
    for (std::size_t p = 0; p < pass_count + hook_modules_.size(); ++p) {
        const bool is_pass = p < pass_count;
        const std::vector<modules::CompiledBinding>& bindings =
            is_pass ? schedule_.passes[p].state : schedule_.modules[hook_modules_[p - pass_count]].rebuild_state;
        const uint32_t first_view = is_pass ? pass_view_begin_[p] : hook_view_begin_[p - pass_count];
        for (std::size_t k = 0; k < bindings.size(); ++k) {
            const uint32_t view_id = first_view + static_cast<uint32_t>(k);
            StateView& view = pass_views_[view_id];
            view = StateView{.id = view_id, .fault = view_fault_.get()};
            if (bindings[k].kind == modules::BindingKind::table) {
                std::vector<float>& table = config_tables_[bindings[k].index];
                view.data = table.empty() ? g_no_table_rows : reinterpret_cast<const std::byte*>(table.data());
                view.elem_size = static_cast<uint32_t>(sizeof(float));
                view.world_count = layout_.world_count;
                view.capacity_per_world = static_cast<uint32_t>(table.size());
                view.shared = true;
                continue;
            }
            // A SCRATCH (Task 7b) is viewed like an array -- every world's rows,
            // world-contiguous -- from storage create() allocated, which never
            // moves. One with no rows is still present(), like an empty table.
            if (bindings[k].kind == modules::BindingKind::scratch) {
                const ScratchRows& rows = scratch_rows_[bindings[k].index];
                view.data = rows.bytes ? rows.bytes.get() : g_no_table_rows;
                if (bindings[k].writable) view.writable = rows.bytes ? rows.bytes.get() : g_no_scratch_rows;
                view.elem_size = schedule_.scratch[bindings[k].index].elem_size;
                view.world_count = layout_.world_count;
                view.capacity_per_world = rows.capacity_per_world;
                continue;
            }
            if (bindings[k].kind != modules::BindingKind::array) continue;
            const ArrayIndex id = module_array_ids_[bindings[k].index];
            const Result<std::span<std::byte>> bytes = arenas_.bytes(id);
            if (!bytes) return std::unexpected(bytes.error());
            const Result<WorldRange> world0 = arenas_.range(id, 0);  // its count is the per-world capacity
            if (!world0) return std::unexpected(world0.error());
            view.data = bytes->data();
            if (bindings[k].writable) view.writable = bytes->data();
            view.elem_size = schedule_.arrays[bindings[k].index].elem_size;
            view.world_count = layout_.world_count;
            view.capacity_per_world = world0->count;
        }
    }
    return {};
}

// ---------------------------------------------------------------------------
// step
// ---------------------------------------------------------------------------

Result<void> Simulation::step(uint64_t n) {
    // POISONED (the lead's ruling on stage 5, Task 1): a step ran with a
    // misused view and refused (the cpu loop's end, below), so the state is
    // invalid from that step on. Refused here, before anything -- the flush,
    // n == 0 and the vulkan branch included -- with the original fault; the
    // tick stays. Only a successful restore() clears it.
    if (!poisoned_.empty()) [[unlikely]] {
        return std::unexpected(invalid(poisoned_));
    }
    if (n == 0) {
        // "Advance zero steps" is still a step boundary, so the queue is still
        // applied. Anything else would make step(0) observably different from
        // step(1) minus the physics. Shared by both paths: the vulkan branch
        // below never runs for n == 0 either.
        return flush_structural();
    }

    // -------------------------------------------------------------------
    // S6 Task 5: the vulkan path. Flush ONCE (not per-step the way the cpu
    // loop below does -- see step()'s header doc comment for why that is
    // sound today), upload the device mirror if the flush (or create()'s
    // initial vulkan_dirty_ == true) made it stale, submit all `n` steps in
    // one VulkanBackend::step() call, read the result back, and advance the
    // tick by `n`. The cpu schedule (schedule_, the compiled modules) never runs on
    // this path -- the GPU is authoritative for these `n` steps.
    // -------------------------------------------------------------------
    if (vulkan_backend_) {
        // Behaviors run only in the cpu schedule; their GPU recipes record
        // nothing (CORE-1). So an attached registry is refused here, before
        // anything moves, rather than skipped (SL6: a refusal, never a silent
        // fallback). Any non-empty registry counts, including one whose
        // behaviors all declare a record_gpu half, because nothing calls that
        // half yet. step(0) above is unaffected: it runs no behaviors. This
        // refusal does NOT poison the Simulation, unlike a misused view's
        // (below): it refuses before anything moves, so the state is still
        // valid, and detaching the registry lets the same Simulation step.
        if (behaviors_ != nullptr && behaviors_->size() > 0) {
            return std::unexpected(Error{Code::unavailable,
                                         "behaviors are CPU-only today; the Vulkan step cannot run "
                                         "them and refuses rather than skipping them (SL6)"});
        }
        if (Result<void> flushed = flush_structural(); !flushed) {
            return flushed;
        }
        // NO STATE-TIME GATE HERE ANY MORE (S6 Task 8). Through Task 7 this was where check_vulkan_unported_state() scanned
        // for a live rotor or a live IMU sensor and refused the step, because the RotorElement half of ForceElements and
        // SensorSynthesis were stubs. Both are ported; see simulation.hpp for the full note. The upload is the dirty mirror's,
        // and the device-resident arrays' when the host holds newer bytes (stage 7, Task C2).
        if (Result<void> uploaded = upload_to_device(); !uploaded) {
            return uploaded;
        }
        if (Result<void> stepped = vulkan_backend_->step(n, tick_.value); !stepped) {
            return stepped;
        }
        if (Result<void> read_back = vulkan_backend_->readback(arenas_); !read_back) {
            return read_back;
        }
        // A device-resident array is neither uploaded nor read back by the step: the device holds the current bytes now.
        if (has_resident_) resident_state_ = ResidentState::device_newer;
        tick_ = Tick{tick_.value + n};
        return {};
    }

    // Beside CORE-1's refusal above (stage 5, Task 5): attached behaviors are
    // best-effort, so a simulation that asked for more refuses to step them rather
    // than run ungraded code under a stronger claim (L3). Nothing moves, so it does
    // not poison; detaching the registry lets the same Simulation step.
    if (minimum_grade_ > Grade::best_effort && behaviors_ != nullptr && behaviors_->size() > 0) {
        return std::unexpected(Error{Code::unavailable,
                                     "step: the attached behaviors are best-effort (developer code with no declared "
                                     "grade), below the minimum of " + std::string(grade_name(minimum_grade_)) +
                                         " this simulation was created with; detach them to step"});
    }

    Result<std::span<BodyState>> all_bodies = arenas_.array(bodies_id_);
    if (!all_bodies) return std::unexpected(all_bodies.error());
    Result<std::span<const uint32_t>> all_map = arenas_.slot_to_world(bodies_id_);
    if (!all_map) return std::unexpected(all_map.error());

    for (uint64_t i = 0; i < n; ++i) {
        // THE STEP BOUNDARY. Structural changes land here and nowhere else.
        if (Result<void> flushed = flush_structural(); !flushed) {
            return flushed;
        }
        // Rebuilt every step rather than cached: O(worlds), and it makes a view
        // that outlived a restore impossible to hold.
        if (Result<void> views = rebuild_views(); !views) {
            return views;
        }
        // The previous-tick poses (keep_previous_poses): the state this tick starts from, copied before any pass writes. Outside the
        // registered state, so no hash, digest or snapshot sees it.
        if (keep_previous_poses_) {
            std::memcpy(previous_poses_.data(), all_bodies->data(), all_bodies->size_bytes());
            previous_poses_valid_ = true;
        }

        physics::SubstepContext ctx;
        ctx.worlds = std::span<const physics::WorldSubstepView>(views_);
        ctx.all_bodies = *all_bodies;
        ctx.all_slot_to_world = *all_map;
        ctx.batch_dynamic_collision = layout_.uniform_dynamic_params;
        ctx.dynamic_contacts = configs_[0].contacts;
        ctx.dynamic_grid = configs_[0].grid;
        ctx.scratch = &scratch_;
        ctx.h = h_;
        // dt, not h: Tick counts STEPS, and a behavior deriving a pose from the
        // tick needs what one tick is worth. Same ns -> s conversion as
        // substep_h(), so the two agree by construction.
        ctx.dt_s = static_cast<float>(dt_ns_) / 1.0e9f;
        ctx.behaviors = behaviors_;  // nullptr unless set_behaviors() was called
        // The step being executed -- what SensorSynthesis stamps samples with.
        // Taken BEFORE the increment below, so every substep of step k stamps
        // k (Tick counts steps, not substeps).
        ctx.tick = tick_;

        // The compiled module schedule (sim/module.hpp), in order, every
        // substep. The order is the parity contract; create() fixed it. Each
        // pass sees its own declared state, and only that (Task 6).
        const std::span<const StateView> pass_views(pass_views_);
        for (uint32_t s = 0; s < substeps_; ++s) {
            ctx.substep = s;
            for (std::size_t p = 0; p < schedule_.passes.size(); ++p) {
                // The cadence (stage 7 Task B2): a pass with every_steps > 1 runs in substep 0 of every j-th step.
                if (!modules::due(ctx.tick.value, s, schedule_.passes[p].every_steps)) continue;
                ctx.state = pass_views.subspan(pass_view_begin_[p], pass_view_begin_[p + 1] - pass_view_begin_[p]);
                schedule_.passes[p].cpu(ctx);
            }
        }

        // Tick counts STEPS, not substeps (engine A9). One increment, after the
        // last substep.
        ++tick_;
        stepped_since_start_ = true;

        // A MISUSED VIEW (state/state_view.hpp; stage 5, Task 1, L6). A pass
        // that asked an accessor for a row type of another size, a world
        // outside the set, table_rows of an array or all_rows of a table got
        // an empty span, and its view recorded the first such misuse here. The
        // step has run to its end, its tick included; it refuses now, through
        // the same error return as CORE-1's refusal above, rather than return
        // as if the pass had read what it asked for. The rest of `n` does not
        // run. The record is cleared, and the Simulation is POISONED: the
        // state is invalid from this step on, so every later step() and
        // snapshot() refuses, naming this step's tick and this refusal, until
        // a restore() replaces the state.
        if (view_fault_->misuse != ViewMisuse::none) [[unlikely]] {
            const ViewFault fault = std::exchange(*view_fault_, ViewFault{});
            std::string refusal =
                view_fault_message(fault, schedule_, pass_view_begin_, pass_views_, layout_.world_count);
            poisoned_ = "step: state invalid since tick " + std::to_string(ctx.tick.value) + ": " + refusal;
            return std::unexpected(invalid(std::move(refusal)));
        }
    }

    return {};
}

// ---------------------------------------------------------------------------
// structural queue
// ---------------------------------------------------------------------------

uint64_t Simulation::vulkan_upload_count() const noexcept {
    return vulkan_backend_ ? vulkan_backend_->upload_count() : 0;
}

// See simulation.hpp for the CENSUS this function exists to make checkable --
// every public entry point that can change `arenas_` between two step() calls,
// and how each one is covered.
void Simulation::mark_vulkan_dirty() noexcept {
    if (vulkan_backend_) {
        vulkan_dirty_ = true;
    }
}

Result<compute::StepWitness> Simulation::vulkan_step_witness() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_step_witness: this Simulation runs on the cpu backend"});
    }
    compute::StepWitness witness{};
    std::byte bytes[sizeof(compute::StepWitness)];
    if (Result<void> read = vulkan_backend_->read_step_witness(std::span<std::byte>(bytes, sizeof(bytes)));
        !read) {
        return std::unexpected(read.error());
    }
    std::memcpy(&witness, bytes, sizeof(witness));
    return witness;
}

Result<std::vector<compute::GridEntryRow>> Simulation::vulkan_grid_entries() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_grid_entries: this Simulation runs on the cpu backend"});
    }
    const std::size_t bytes = vulkan_backend_->grid_entries_byte_size();
    std::vector<compute::GridEntryRow> rows(bytes / sizeof(compute::GridEntryRow));
    if (Result<void> read = vulkan_backend_->read_grid_entries(
            std::span<std::byte>(reinterpret_cast<std::byte*>(rows.data()), bytes));
        !read) {
        return std::unexpected(read.error());
    }
    return rows;
}

Result<std::vector<float>> Simulation::vulkan_config_table(std::string_view name) const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_config_table: this Simulation runs on the cpu backend"});
    }
    for (std::size_t i = 0; i < schedule_.tables.size(); ++i) {
        if (schedule_.tables[i].name != name) continue;
        const auto bound = std::ranges::find(bound_tables_, i);
        if (bound == bound_tables_.end()) {
            return std::unexpected(invalid("vulkan_config_table: table '" + std::string(name) +
                                           "' names no binding, so it has no device copy"));
        }
        const auto device = static_cast<uint32_t>(bound - bound_tables_.begin());
        std::vector<float> out(schedule_.tables[i].capacity);
        if (Result<void> read = vulkan_backend_->read_table(device, std::as_writable_bytes(std::span<float>(out)));
            !read) {
            return std::unexpected(read.error());
        }
        return out;
    }
    return std::unexpected(
        missing("vulkan_config_table: no module in this set declares a table '" + std::string(name) + "'"));
}

Result<compute::PassDurationsNs> Simulation::vulkan_pass_durations_ns() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_pass_durations_ns: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->read_pass_durations_ns();
}

Result<std::vector<compute::RecordedChain>> Simulation::vulkan_recorded_chains() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_recorded_chains: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->recorded_chains();
}

// Each module's configuration image as the schedule folded it (stage 7, Task C1). schedule_.modules is in set order and the
// images are the ModuleDescs' own, kept by schedule_.config_images (compile_schedule copies them, the spans may not outlive
// the set).
std::vector<modules::ConfigurationEntry> Simulation::configuration_report() const {
    std::vector<modules::ConfigurationEntry> out;
    out.reserve(schedule_.modules.size());
    for (const modules::CompiledModule& m : schedule_.modules) {
        uint64_t h = rng::kFnv1aOffsetBasis;
        for (const std::byte b : m.config) {
            h ^= static_cast<uint8_t>(b);
            h *= rng::kFnv1aPrime;
        }
        out.push_back(modules::ConfigurationEntry{.module = m.name,
                                                  .version = m.version,
                                                  .bytes = static_cast<uint32_t>(m.config.size()),
                                                  .hash = h});
    }
    return out;
}

Result<compute::TransferBytes> Simulation::vulkan_transfer_bytes() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable, "vulkan_transfer_bytes: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->transfer_bytes();
}

Result<uint32_t> Simulation::vulkan_descriptor_set_count() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable, "vulkan_descriptor_set_count: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->descriptor_set_count();
}

Result<uint64_t> Simulation::vulkan_on_demand_count() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable, "vulkan_on_demand_count: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->on_demand_count();
}

Result<std::vector<std::byte>> Simulation::vulkan_config_image() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable, "vulkan_config_image: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->read_config_image();
}

// ---------------------------------------------------------------------------
// Device-resident arrays (stage 7, Task C2) and the rebuild hooks (Task C3)
// ---------------------------------------------------------------------------

bool Simulation::resident_current() const noexcept { return resident_state_ != ResidentState::device_newer; }

// The first device-resident array, for a message: the one a reader would have got stale bytes of.
static std::string first_resident_array(const modules::CompiledSchedule& schedule) {
    for (const modules::CompiledArray& a : schedule.arrays) {
        if (a.residency == modules::Residency::device) return a.name;
    }
    return {};
}

Result<void> Simulation::check_resident_current(std::string_view what) const {
    if (resident_current()) return {};
    return std::unexpected(Error{Code::unavailable,
                                 std::string(what) + ": the device-resident array '" + first_resident_array(schedule_) +
                                     "' is stale on the host after a Vulkan step; call sync_resident() first (the non-const "
                                     "forms do it for you)"});
}

Result<void> Simulation::check_array_current(std::string_view array, std::string_view what) const {
    if (resident_current()) return {};
    for (const modules::CompiledArray& a : schedule_.arrays) {
        if (a.name == array && a.residency == modules::Residency::device) {
            return std::unexpected(Error{Code::unavailable,
                                         std::string(what) + ": the device-resident array '" + std::string(array) +
                                             "' is stale on the host after a Vulkan step; call sync_resident() first (the "
                                             "non-const forms do it for you)"});
        }
    }
    return {};
}

Result<void> Simulation::sync_resident() {
    if (resident_state_ != ResidentState::device_newer) return {};
    if (Result<void> read = vulkan_backend_->readback_resident(arenas_); !read) return read;
    resident_state_ = ResidentState::in_sync;
    return {};
}

Result<void> Simulation::upload_to_device() {
    if (!vulkan_backend_) return {};
    if (vulkan_dirty_) {
        if (Result<void> uploaded = vulkan_backend_->upload(arenas_); !uploaded) return uploaded;
        vulkan_dirty_ = false;
    }
    if (resident_state_ == ResidentState::host_newer) {
        if (Result<void> uploaded = vulkan_backend_->upload_resident(arenas_); !uploaded) return uploaded;
        resident_state_ = ResidentState::in_sync;
    }
    return {};
}

Result<void> Simulation::write_module_rows(std::string_view array, uint32_t world_index, std::span<const std::byte> bytes) {
    const Result<ArrayIndex> index = module_array(array);
    if (!index) return std::unexpected(index.error());
    const auto compiled = std::ranges::find(schedule_.arrays, array, &modules::CompiledArray::name);
    if (compiled == schedule_.arrays.end()) return std::unexpected(missing("write_module_rows: no such array"));
    if (world_index >= layout_.world_count) {
        return std::unexpected(invalid("write_module_rows: world " + std::to_string(world_index) + " is outside the set"));
    }
    // A device-resident array is brought current first, so the other worlds' device bytes are not lost to the write.
    if (Result<void> synced = sync_resident(); !synced) return synced;
    const Result<WorldRange> range = arenas_.range(*index, world_index);
    if (!range) return std::unexpected(range.error());
    const std::size_t row_bytes = compiled->elem_size;
    if (bytes.size() != static_cast<std::size_t>(range->count) * row_bytes) {
        return std::unexpected(invalid("write_module_rows: array '" + std::string(array) + "' holds " +
                                       std::to_string(static_cast<std::size_t>(range->count) * row_bytes) +
                                       " bytes a world; " + std::to_string(bytes.size()) + " were given"));
    }
    const Result<std::span<std::byte>> all = arenas_.bytes(*index);
    if (!all) return std::unexpected(all.error());
    std::memcpy(all->data() + static_cast<std::size_t>(range->begin) * row_bytes, bytes.data(), bytes.size());
    if (vulkan_backend_) {
        if (compiled->residency == modules::Residency::device) {
            resident_state_ = ResidentState::host_newer;  // uploaded before the next step
        } else {
            mark_vulkan_dirty();
        }
    }
    return {};
}

// The rebuild hooks, in set order (Task C3). On the cpu backend each module's rebuild_cpu sees its declared views; on Vulkan the
// state goes up first (the hook reads the restored rows) and the modules' GPU recordings are submitted once.
Result<void> Simulation::run_rebuilds() {
    if (hook_modules_.empty()) return {};
    if (vulkan_backend_) {
        if (Result<void> uploaded = upload_to_device(); !uploaded) return uploaded;
        return vulkan_backend_->submit_rebuild();
    }
    if (Result<void> views = rebuild_views(); !views) return views;
    Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    Result<std::span<const uint32_t>> map = arenas_.slot_to_world(bodies_id_);
    if (!map) return std::unexpected(map.error());
    physics::SubstepContext ctx;
    ctx.worlds = std::span<const physics::WorldSubstepView>(views_);
    ctx.all_bodies = *bodies;
    ctx.all_slot_to_world = *map;
    ctx.batch_dynamic_collision = layout_.uniform_dynamic_params;
    ctx.dynamic_contacts = configs_[0].contacts;
    ctx.dynamic_grid = configs_[0].grid;
    ctx.scratch = &scratch_;
    ctx.h = h_;
    ctx.dt_s = static_cast<float>(dt_ns_) / 1.0e9f;
    ctx.tick = tick_;
    const std::span<const StateView> views(pass_views_);
    for (std::size_t h = 0; h < hook_modules_.size(); ++h) {
        const modules::CompiledModule& mod = schedule_.modules[hook_modules_[h]];
        if (mod.rebuild_cpu == nullptr) {
            return std::unexpected(Error{Code::unavailable, "module '" + mod.name + "' has a rebuild_gpu hook but no rebuild_cpu; "
                                                            "its cpu run would never rebuild what the device does"});
        }
        ctx.state = views.subspan(hook_view_begin_[h], hook_view_begin_[h + 1] - hook_view_begin_[h]);
        mod.rebuild_cpu(ctx);
    }
    if (view_fault_->misuse != ViewMisuse::none) [[unlikely]] {
        const ViewFault fault = std::exchange(*view_fault_, ViewFault{});
        return std::unexpected(invalid("rebuild: a hook misused a view (" + std::to_string(static_cast<int>(fault.misuse)) + ")"));
    }
    return {};
}

Result<uint32_t> Simulation::vulkan_pipeline_count() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable, "vulkan_pipeline_count: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->pipeline_count();
}

Result<compute::RecordedChain> Simulation::vulkan_recorded_chain() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_recorded_chain: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->recorded_chain();
}

modules::SetGrade Simulation::grade() const {
    // A behavior is developer code with no declared grade (SL6): while a non-empty
    // registry is attached the simulation is best-effort, whatever the set is.
    if (behaviors_ != nullptr && behaviors_->size() > 0) return {Grade::best_effort, "behaviors"};
    return modules::set_grade(schedule_, vulkan_backend_ ? compute::BackendKind::vulkan : compute::BackendKind::cpu);
}

Result<compute::DeviceReport> Simulation::vulkan_device_report() const {
    if (!vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "vulkan_device_report: this Simulation runs on the cpu backend"});
    }
    return vulkan_backend_->device_report();
}

compute::MemoryReport Simulation::memory_report() const {
    compute::MemoryReport report = vulkan_backend_ ? vulkan_backend_->memory_report() : compute::MemoryReport{};
    // The host rows of the registered walk, whichever backend runs.
    report.host_arena_bytes = 0;
    arenas_.registry().for_each_array(
        [&report](const RegisteredArray& array) { report.host_arena_bytes += array.byte_size(); });
    return report;
}

Result<void> Simulation::flush_structural() {
    if (queue_.empty()) {
        return {};
    }

    // S6 Task 5: a non-empty queue is about to mutate arenas_, which makes
    // the vulkan-path device mirror stale the moment it does. Set
    // unconditionally before applying (not after) -- apply_op() below can
    // fail partway, and a partially-applied queue is still a mutation the
    // mirror does not yet reflect.
    mark_vulkan_dirty();

    // FIFO over a std::vector: insertion order, front to back, no hashing, no
    // pointer ordering, nothing whose iteration order is unspecified. This loop
    // IS the "deterministic slot order" the brief asks for -- slot order follows
    // from call order because ArenaSet hands out the lowest free slot and the
    // reservations happened in call order.
    for (const StructuralOp& op : queue_) {
        if (Result<void> applied = apply_op(op); !applied) {
            // Every op was validated when it was queued and every slot it
            // touches was reserved then, so reaching here means an invariant of
            // this class is broken rather than a caller error. The queue is
            // cleared regardless: leaving half-applied ops queued would make the
            // next step apply them twice.
            queue_.clear();
            publish_body_counts();
            return applied;
        }
    }
    queue_.clear();
    publish_body_counts();
    return {};
}

Result<void> Simulation::apply_op(const StructuralOp& op) {
    switch (op.kind) {
        case OpKind::init_body: {
            Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
            if (!bodies) return std::unexpected(bodies.error());
            if (op.slot >= bodies->size()) {
                return std::unexpected(internal("structural queue: body slot out of range"));
            }
            BodyState& b = (*bodies)[op.slot];

            // FIELD-WISE, NOT WHOLE-OBJECT -- same reason as create(): the
            // slot is zero-filled (ArenaSet zeroes at registration and again on
            // free), so writing fields one by one leaves BodyState's std430
            // pads at zero, whereas assigning a stack temporary over the row
            // would copy that temporary's padding instead.
            //
            // The three accumulators and specific_force are written explicitly
            // even though the slot is already zero. They are not redundant: the
            // spawn contract is "initializes BodyState FULLY", and a body must
            // start a step with no inherited wrench regardless of how its slot
            // came to be free. Relying on the zero-fill for state that has a
            // meaning would make this correct by coincidence. `proxy_radius`
            // (D-S6-2) is the same discipline: op.body_proxy_radius is 0.0f for
            // a plain spawn() and the model's own value for a vehicle spawn, and
            // writing it explicitly here -- rather than trusting the zero-fill
            // for the common (plain-body) case -- is what keeps the field's
            // value a stated fact of every spawn rather than an accident of two
            // of its callers happening to agree.
            b.pos = op.body.pos;
            b.proxy_radius = op.body_proxy_radius;  // D-S6-2; see StructuralOp's field comment
            b.contact_set = op.body_contact_set;    // L10; likewise
            b.orient = glm::normalize(op.body.orient);
            b.vel = op.body.vel;
            b.mass = op.body.mass;
            b.omega_body = op.body.omega_body;
            b.inv_inertia_diag = op.body.inv_inertia_diag;
            b.force_acc = glm::vec3(0.0f);
            b.torque_acc = glm::vec3(0.0f);
            b.specific_force = glm::vec3(0.0f);
            // WITHOUT THIS THE BODY NEVER MOVES. body_flags::active is
            // active-high precisely so a zeroed slot is inert, which makes
            // setting it the spawn path's non-negotiable job
            // (physics/integrator.hpp).
            b.flags = physics::body_flags::active |
                      (op.body.no_body_contact ? physics::body_flags::no_body_contact : 0u);  // L87
            return {};
        }

        case OpKind::free_body: {
            // Cascade first: the attached rows are addressed relative to the
            // body that is about to stop existing.
            free_rows_of(op.world_index, op.slot);
            if (Result<void> freed = arenas_.free_slot(bodies_id_, op.slot); !freed) {
                return std::unexpected(internal("structural queue: freeing a body slot failed: " +
                                                freed.error().context));
            }
            return {};
        }

        case OpKind::init_row: {
            if (op.array >= schedule_.arrays.size()) {
                return std::unexpected(internal("structural queue: init_row names no module array"));
            }
            const modules::CompiledArray& array = schedule_.arrays[op.array];
            const ArrayIndex id = module_array_ids_[op.array];
            Result<std::span<std::byte>> bytes = arenas_.bytes(id);
            if (!bytes) return std::unexpected(bytes.error());
            const std::size_t row_bytes = array.elem_size;
            if (std::size_t{op.slot} >= bytes->size() / row_bytes) {
                return std::unexpected(internal("structural queue: row slot out of range in array '" + array.name +
                                                "'"));
            }
            // DEFENCE IN DEPTH: if this row's slot -- for a per_body row, its
            // body's -- was released earlier in this same flush, its body no
            // longer exists and there is nothing to initialize. With `body_slot`
            // written at reservation time (see attach_row_impl) the cascade
            // cannot reach a row belonging to a DIFFERENT body, and a row
            // belonging to the SAME body is always initialized before that
            // body's free is applied (a ref for a body whose despawn is queued
            // is rejected, so the row can only have been reserved first). So
            // this is unreachable today -- and it is cheap insurance that a
            // future queue reordering degrades to a no-op rather than to a live
            // row in a free slot.
            //
            // WHOSE MAP SAYS A ROW IS LIVE. A slot-allocated row's own; a
            // per_body row's BODY's, at the same slot; and a per_row row's
            // OWNER's, at row slot / depth (Task 7), read by the owner's own
            // rule -- the body map for a per_body owner, else the owner's map.
            // A per_row array's own map is never written (it is direct-indexed,
            // like the rings), so reading it would skip every such row in
            // silence: Task 4's check did, for every row a rotor owns.
            uint32_t live_array = op.array;
            uint32_t live_slot = op.slot;
            if (array.extent == modules::Extent::per_row) {
                live_array = array.owner;
                live_slot = op.slot / array.depth;
            }
            const ArrayIndex liveness = schedule_.arrays[live_array].extent == modules::Extent::per_body
                                            ? ArrayIndex(bodies_id_)
                                            : module_array_ids_[live_array];
            const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(liveness);
            if (!map) return std::unexpected(map.error());
            if (live_slot >= map->size() || (*map)[live_slot] != op.world_index) return {};

            const Result<std::span<const WorldParams>> params = arenas_.array(world_params_id_);
            if (!params) return std::unexpected(params.error());
            const Result<WorldRange> range = arenas_.range(id, op.world_index);
            if (!range) return std::unexpected(range.error());
            // The module's init writes the row (sim/builtin_state.cpp has the
            // built-ins'): field-wise, every field, its liveness flag last.
            // Both slots it is handed are WORLD-LOCAL, so a world's rows -- and
            // the noise streams seeded from them -- do not depend on where that
            // world sits in the set.
            array.init(modules::RowInit{
                .row = bytes->subspan(std::size_t{op.slot} * row_bytes, row_bytes),
                .spawn = std::span<const std::byte>(op.spawn.data(), op.spawn_size),
                .params = &(*params)[op.world_index],
                .local_slot = op.slot - range->begin,
                .local_body = op.body_slot - op.world_index * layout_.body_capacity,
                .h = h_,
            });
            return {};
        }

        case OpKind::init_shape: {
            // The body is written by the init_body op queued just before this one; the shape row is the body's own (direct-indexed).
            const modules::CompiledArray& array = schedule_.arrays[op.array];
            Result<std::span<std::byte>> bytes = arenas_.bytes(module_array_ids_[op.array]);
            if (!bytes) return std::unexpected(bytes.error());
            const std::size_t at = std::size_t{op.slot} * array.elem_size;
            if (at + sizeof(physics::ShapeRow) > bytes->size() || array.elem_size != sizeof(physics::ShapeRow)) {
                return std::unexpected(internal("structural queue: init_shape row is outside the shape array"));
            }
            std::memcpy(bytes->data() + at, op.shape.data(), sizeof(physics::ShapeRow));
            return {};
        }
    }
    return std::unexpected(internal("structural queue: unknown op kind"));
}

void Simulation::free_rows_of(uint32_t world_index, uint32_t body_slot) {
    const uint32_t local_body = body_slot - world_index * layout_.body_capacity;
    // WALK ORDER (schedule_.arrays' order), so the cascade is a function of the
    // declarations alone. It frees rotors before gnss_sensors, where the hand
    // cascade it replaced freed them after; the bytes and every later
    // allocation are the same, because each free touches only its own array's
    // bytes, map and free list, and alloc_slot() consults only that array's
    // free set (state/arenas.hpp). ModuleRows.InterleavedChurnLeavesTodaysSlots
    // AndBytes pins it against the hand cascade's digests.
    for (uint32_t i = 0; i < schedule_.arrays.size(); ++i) {
        const modules::CompiledArray& array = schedule_.arrays[i];
        const ArrayIndex id = module_array_ids_[i];
        if (array.extent == modules::Extent::per_body) {
            // The body's own row, direct-indexed by body slot: nothing to
            // release, only to zero, as free_slot zeroes a released row.
            Result<std::span<std::byte>> bytes = arenas_.bytes(id);
            if (!bytes) continue;
            const std::size_t begin = std::size_t{body_slot} * array.elem_size;
            if (begin + array.elem_size > bytes->size()) continue;
            std::memset(bytes->data() + begin, 0, array.elem_size);
            clear_children(i, body_slot);
            continue;
        }
        if (array.extent != modules::Extent::per_element && array.extent != modules::Extent::per_sensor) continue;

        const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(id);
        const Result<std::span<std::byte>> bytes = arenas_.bytes(id);
        const Result<WorldRange> range = arenas_.range(id, world_index);
        if (!map || !bytes || !range) continue;

        // Ascending slot order, so the free sequence -- and therefore every
        // future allocation out of the rebuilt free list -- is a function of
        // the slot indices alone. Liveness comes from the slot->world map and
        // NOT from the row's contents: a freed row is zero-filled, and
        // body_slot 0 is a perfectly legitimate world-local index, so trusting
        // the row would free live rows attached to body 0.
        //
        // `map` and `bytes` stay valid across the free_slot() calls below: they
        // span storage that is sized once at registration and never moves, so
        // only the VALUES change (to kInvalidWorld and zeroes, for slots this
        // loop has already passed).
        for (uint32_t slot = range->begin; slot < range->begin + range->count; ++slot) {
            if ((*map)[slot] != world_index) continue;
            // An attached row's body_slot is its first four bytes
            // (modules::attached_row_size), copied out rather than read through
            // a cast: the loop knows the row only as bytes.
            uint32_t owner = 0;
            std::memcpy(&owner, bytes->data() + std::size_t{slot} * array.elem_size, sizeof(owner));
            if (owner != local_body) continue;
            if (Result<void> freed = arenas_.free_slot(id, slot); freed) {
                // free_slot zeroes the ROW; a ring's samples live in a second,
                // direct-indexed array that nothing else would clear. See
                // Simulation::despawn's contract.
                clear_children(i, slot);
            }
        }
    }
}

void Simulation::clear_children(uint32_t array, uint32_t slot) {
    for (uint32_t j = 0; j < schedule_.arrays.size(); ++j) {
        const modules::CompiledArray& child = schedule_.arrays[j];
        if (child.extent != modules::Extent::per_row || child.owner != array) continue;
        Result<std::span<std::byte>> bytes = arenas_.bytes(module_array_ids_[j]);
        if (!bytes) continue;
        const std::size_t window = std::size_t{child.depth} * child.elem_size;
        const std::size_t begin = std::size_t{slot} * window;
        if (begin + window > bytes->size()) continue;
        // EVERY BYTE, BY memset. A freed slot reads as zeroes, padding
        // included, because snapshot digests fold raw bytes; a value-initialized
        // assignment (`row = Row{}`) would zero every MEMBER and leave padding
        // unspecified. For the built-in rings this writes exactly the bytes the
        // field-wise clears it replaced wrote: ImuSample and GnssFix have no
        // implicit padding (sensors/imu.hpp and sensors/gnss.hpp assert it), so
        // naming all six fields of each zeroed every byte.
        std::memset(bytes->data() + begin, 0, window);
    }
}

void Simulation::publish_body_counts() {
    Result<std::span<WorldParams>> params = arenas_.array(world_params_id_);
    if (!params) return;
    for (uint32_t w = 0; w < layout_.world_count; ++w) {
        // ArenaSet::live_count() is the authority; WorldParams::body_count is
        // the mirror the param buffer publishes (layout.hpp says exactly that).
        // Republished for every world rather than only for the ones the queue
        // touched: it is O(worlds), and "the mirror is correct after every
        // flush" is a much easier invariant to keep than "the mirror is correct
        // for the worlds we remembered to update".
        const Result<uint32_t> live = arenas_.live_count(bodies_id_, w);
        if (live) (*params)[w].body_count = *live;
    }
}

// ---------------------------------------------------------------------------
// structural API
// ---------------------------------------------------------------------------

Result<uint32_t> Simulation::checked_world(uint32_t world_index) const {
    if (world_index >= layout_.world_count) {
        return std::unexpected(invalid("world index " + std::to_string(world_index) +
                                       " is out of range (world_count = " +
                                       std::to_string(layout_.world_count) + ")"));
    }
    return world_index;
}

Result<void> Simulation::validate_ref(BodyRef ref) const {
    if (ref.is_null()) {
        return std::unexpected(missing("body ref is null"));
    }
    if (ref.world_index >= layout_.world_count) {
        return std::unexpected(missing("body ref names a world outside this set"));
    }
    // The redundancy check: `world_index` must agree with the partition `slot`
    // falls in. Catches a hand-built ref, and a ref from a differently-shaped
    // world set, before it indexes anything.
    if (layout_.body_capacity == 0 || ref.slot / layout_.body_capacity != ref.world_index) {
        return std::unexpected(missing("body ref's slot does not lie in its world's partition"));
    }

    const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(bodies_id_);
    if (!map) return std::unexpected(map.error());
    if (ref.slot >= map->size() || (*map)[ref.slot] != ref.world_index) {
        return std::unexpected(missing("body ref names a slot that is not allocated"));
    }

    const Result<std::span<const uint32_t>> generations = arenas_.array(body_gen_id_);
    if (!generations) return std::unexpected(generations.error());
    if ((*generations)[ref.slot] != ref.generation) {
        return std::unexpected(missing("body ref is stale: its slot has been recycled"));
    }
    // Parity: an EVEN generation means the slot is allocated but its release is
    // already queued. spawn() only ever hands out odd generations, so a ref that
    // gets this far with an even one came from body_ref_at() reading a slot
    // between despawn() and the step boundary. Rejecting it here is what makes
    // despawn()'s "the ref is dead the moment this returns" true for EVERY way
    // of obtaining a ref, not just for the one the caller already held.
    if ((ref.generation & 1u) == 0u) {
        return std::unexpected(missing("body ref names a body whose despawn is already queued"));
    }
    return {};
}

Result<BodyRef> Simulation::spawn(uint32_t world_index, const BodySpawn& body) {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    const WorldConfig& config = configs_[world_index];

    if (!finite(body.pos) || !finite(body.vel) || !finite(body.omega_body) ||
        !finite(body.inv_inertia_diag)) {
        return std::unexpected(invalid("spawn: pos/vel/omega/inv_inertia must all be finite"));
    }
    if (!(body.mass > 0.0f) || !finite(body.mass)) {
        // mass is stored directly, not as an inverse, so 0 means "degenerate",
        // never "infinite" -- integrate_bodies divides by it.
        return std::unexpected(invalid("spawn: mass must be finite and > 0"));
    }
    if (!(body.inv_inertia_diag.x >= 0.0f) || !(body.inv_inertia_diag.y >= 0.0f) ||
        !(body.inv_inertia_diag.z >= 0.0f)) {
        return std::unexpected(invalid("spawn: inv_inertia_diag must be componentwise >= 0"));
    }
    if (!finite(body.orient)) {
        return std::unexpected(invalid("spawn: orientation must be finite"));
    }
    if (!(glm::dot(body.orient, body.orient) > 0.0f)) {
        return std::unexpected(invalid("spawn: orientation must have non-zero length"));
    }

    // NOT BURIED IN THE WORLD (check_not_buried), at the world's radius: a
    // bare body has no per-body override.
    if (Result<void> placed = check_not_buried(config.sdf, body.pos, config.contacts.proxy_radius, "spawn");
        !placed) {
        return std::unexpected(placed.error());
    }

    // The world's OWN declared capacity, not the arena partition's -- see
    // WorldSetLayout. live_count() already includes slots reserved by earlier
    // spawns in this same window, which is what makes the check conservative and
    // correct without consulting the queue.
    const Result<uint32_t> live = arenas_.live_count(bodies_id_, world_index);
    if (!live) return std::unexpected(live.error());
    if (*live >= config.declared_body_capacity) {
        return std::unexpected(Error{Code::capacity_exceeded,
                                     "spawn: world " + std::to_string(world_index) +
                                         " is at its declared body capacity (" +
                                         std::to_string(config.declared_body_capacity) + ")"});
    }

    const Result<uint32_t> slot = arenas_.alloc_slot(bodies_id_, world_index);
    if (!slot) return std::unexpected(slot.error());

    // Takes the counter from even (free / never issued) to ODD (live) -- see
    // the parity note on BodyRef. The wrap guard preserves that: a free slot's
    // counter is even, so `++` can only reach 0 from 0xFFFFFFFF, which is odd
    // and therefore not a free slot; if it somehow did, 1 is odd and live.
    Result<std::span<uint32_t>> generations = arenas_.array(body_gen_id_);
    if (!generations) return std::unexpected(generations.error());
    uint32_t& generation = (*generations)[*slot];
    ++generation;
    if (generation == 0) generation = 1;  // 0 means "never issued" (core/ids.hpp)

    StructuralOp op;
    op.kind = OpKind::init_body;
    op.world_index = world_index;
    op.slot = *slot;
    op.body = body;
    queue_.push_back(op);

    return BodyRef{world_index, *slot, generation};
}

Result<void> Simulation::despawn(BodyRef ref) {
    if (Result<void> valid = validate_ref(ref); !valid) {
        return valid;
    }

    // Bumped NOW, not at the boundary: `ref` must be dead the moment this
    // returns, so a second despawn is rejected instead of double-freeing a slot
    // that a spawn in the same window may already have re-reserved.
    //
    // The bump takes the counter from odd to EVEN, which is what marks the slot
    // "allocated but pending release" -- see the parity note on BodyRef. No
    // wrap guard here, deliberately: `++` reaching 0 lands on an even value,
    // which is exactly the dead state, so the parity invariant survives the
    // (unreachable) overflow on its own. A guard forcing 1 would mark a dead
    // slot LIVE.
    Result<std::span<uint32_t>> generations = arenas_.array(body_gen_id_);
    if (!generations) return std::unexpected(generations.error());
    ++(*generations)[ref.slot];

    StructuralOp op;
    op.kind = OpKind::free_body;
    op.world_index = ref.world_index;
    op.slot = ref.slot;
    queue_.push_back(op);
    return {};
}

// ---------------------------------------------------------------------------
// attached rows: the one door, and its typed fronts
// ---------------------------------------------------------------------------

Result<RowRef> Simulation::attach_row(BodyRef body, std::string_view array, std::span<const std::byte> spawn) {
    for (uint32_t i = 0; i < schedule_.arrays.size(); ++i) {
        if (schedule_.arrays[i].name == array) return attach_row_impl(body, i, spawn, "attach_row");
    }
    return std::unexpected(
        missing("attach_row: no module in this set declares an array '" + std::string(array) + "'"));
}

Result<RowRef> Simulation::attach_row_impl(BodyRef body, uint32_t array, std::span<const std::byte> spawn,
                                           std::string_view what) {
    if (Result<void> valid = validate_ref(body); !valid) {
        return std::unexpected(valid.error());
    }
    const std::string prefix = std::string(what) + ": ";
    if (array >= schedule_.arrays.size()) {
        // The typed fronts pass the arrays create() minted, which always exist.
        return std::unexpected(internal(prefix + "the array is not in this set's table"));
    }
    const modules::CompiledArray& decl = schedule_.arrays[array];
    const bool slot_allocated =
        decl.extent == modules::Extent::per_element || decl.extent == modules::Extent::per_sensor;
    if (!slot_allocated && decl.extent != modules::Extent::per_body) {
        return std::unexpected(invalid(prefix + "array '" + decl.name + "' (module '" + decl.module +
                                       "') is not attached to a body; only a per_body, per_element or "
                                       "per_sensor array is"));
    }
    if (spawn.size() != decl.spawn_size) {
        return std::unexpected(invalid(prefix + "array '" + decl.name + "' takes a " +
                                       std::to_string(decl.spawn_size) + "-byte spawn record, not " +
                                       std::to_string(spawn.size())));
    }
    if (decl.validate != nullptr) {
        if (Result<void> checked = decl.validate(spawn); !checked) {
            return std::unexpected(Error{checked.error().code, prefix + checked.error().context});
        }
    }

    const WorldConfig& config = configs_[body.world_index];
    const ArrayIndex id = module_array_ids_[array];
    uint32_t slot = body.slot;  // per_body: the body's own row
    if (slot_allocated) {
        if (decl.extent == modules::Extent::per_element) {
            // THE SHARED FORCE-ELEMENT BUDGET (Task 18): rotors and drag
            // bodies -- and every other per_element array -- live in separate
            // arena arrays but count against ONE declared capacity, because
            // spec §3 calls them all force elements and a world file declares
            // how many force elements a world holds, not how many of each kind.
            // A world with rotors in it therefore has fewer drag slots
            // available than it has drag STORAGE, which is the honest reading
            // of its own declaration.
            const Result<uint32_t> live = live_force_elements(body.world_index);
            if (!live) return std::unexpected(live.error());
            if (*live >= config.declared_element_capacity) {
                return std::unexpected(Error{Code::capacity_exceeded,
                                             prefix + "world " + std::to_string(body.world_index) +
                                                 " is at its declared force-element capacity (" +
                                                 std::to_string(config.declared_element_capacity) +
                                                 ", shared between drag bodies and rotors)"});
            }
        } else {
            // A per_sensor array counts ALONE: the declared sensor capacity
            // bounds each sensor array's live rows, never their sum, so a world
            // may hold `sensors` IMUs AND `sensors` receivers.
            const Result<uint32_t> live = arenas_.live_count(id, body.world_index);
            if (!live) return std::unexpected(live.error());
            if (*live >= config.declared_sensor_capacity) {
                return std::unexpected(Error{Code::capacity_exceeded,
                                             prefix + "world " + std::to_string(body.world_index) +
                                                 " is at its declared sensor capacity (" +
                                                 std::to_string(config.declared_sensor_capacity) + ")"});
            }
        }

        if (decl.name == "camera_sensors") {  // the camera's own capacities, on top of the sensor count above
            if (Result<void> admitted = admit_camera(body.world_index, spawn, prefix); !admitted) return std::unexpected(admitted.error());
        }

        const Result<uint32_t> reserved = arenas_.alloc_slot(id, body.world_index);
        if (!reserved) return std::unexpected(reserved.error());
        slot = *reserved;

        // -------------------------------------------------------------------
        // THE ROW'S IDENTITY IS WRITTEN AT RESERVATION TIME; ONLY ITS
        // PARAMETERS AND ITS LIVENESS FLAG WAIT FOR THE BOUNDARY. This is not
        // an optimization, it closes an aliasing hole:
        //
        // a reserved row is otherwise the arena's zeroes, i.e. `body_slot == 0`
        // -- and 0 is a perfectly legitimate world-local body index. The
        // despawn cascade (free_rows_of) identifies a body's rows by exactly
        // that field, so a row reserved while a despawn of world-local body 0
        // was already queued would be mistaken for one of body 0's rows and
        // freed, after which the queued init_row would write a live row into a
        // slot the arena considers free -- breaking the "a freed slot reads as
        // zeroes" invariant, under-counting live_count, letting a later
        // reservation alias the same row, and leaving an orphan element that
        // applies drag (say) to whatever body next occupies that body slot.
        // Every one of those is silent.
        //
        // Writing `body_slot` here makes the reserved row TRUTHFUL about which
        // body it belongs to from the instant it exists, so the cascade's test
        // is exact. The liveness flag stays 0 (the arena's zero-fill), so the
        // row is still inert to its pass until the boundary -- the same
        // "reserved but not yet live" posture spawn() gives a body slot via
        // body_flags::active.
        // -------------------------------------------------------------------
        Result<std::span<std::byte>> bytes = arenas_.bytes(id);
        if (!bytes) return std::unexpected(bytes.error());
        const uint32_t local_body = body.slot - body.world_index * layout_.body_capacity;
        std::memcpy(bytes->data() + std::size_t{slot} * decl.elem_size, &local_body, sizeof(local_body));
    }

    queue_init_row(array, body.world_index, slot, body.slot, spawn);
    return RowRef{body.world_index, slot};
}

void Simulation::queue_init_row(uint32_t array, uint32_t world_index, uint32_t slot, uint32_t body_slot,
                                std::span<const std::byte> spawn) {
    StructuralOp op;
    op.kind = OpKind::init_row;
    op.world_index = world_index;
    op.slot = slot;
    op.body_slot = body_slot;
    op.array = array;
    // compile_schedule bounded every declared spawn_size by kMaxSpawnBytes,
    // and attach_row_impl and spawn(vehicle) hand over exactly that many.
    op.spawn_size = static_cast<uint32_t>(std::min<std::size_t>(spawn.size(), op.spawn.size()));
    std::memcpy(op.spawn.data(), spawn.data(), op.spawn_size);
    queue_.push_back(op);
}

// THE RULES A VEHICLE HOOK'S REQUEST KEEPS (sim/module.hpp's VEHICLE-SPAWN
// HOOK). Each is what makes the queued init safe without a reservation of its
// own: the row is one this vehicle owns outright (its body's, or one in a
// rotor window it just reserved), so no other body's row can be written, and
// the despawn cascade frees it with that body or rotor.
Result<uint32_t> Simulation::check_row_request(std::string_view module, const modules::VehicleRows& vehicle,
                                               const modules::RowInitRequest& request) const {
    const std::string who = "spawn(vehicle): module '" + std::string(module) + "' asks for a row of '" +
                            std::string(request.array) + "'";
    const auto it = std::ranges::find(schedule_.arrays, request.array, &modules::CompiledArray::name);
    if (it == schedule_.arrays.end()) {
        return std::unexpected(invalid(who + ", which no module in this set declares"));
    }
    const modules::CompiledArray& array = *it;
    if (array.module != module) {
        return std::unexpected(invalid(who + ", an array of module '" + array.module +
                                       "'; a vehicle hook initializes only its own module's rows"));
    }
    if (array.init == nullptr) {
        return std::unexpected(invalid(who + ", which declares no init to run"));
    }
    if (request.spawn_size != array.spawn_size) {
        return std::unexpected(invalid(who + " with a " + std::to_string(request.spawn_size) +
                                       "-byte record; the array takes " + std::to_string(array.spawn_size)));
    }
    if (array.extent == modules::Extent::per_body) {
        if (request.slot != vehicle.body_slot) {
            return std::unexpected(invalid(who + " at slot " + std::to_string(request.slot) +
                                           "; the vehicle's per_body row is its body's, slot " +
                                           std::to_string(vehicle.body_slot)));
        }
    } else if (array.extent == modules::Extent::per_row) {
        if (array.owner != table_index(rotors_id_)) {
            return std::unexpected(invalid(who + ", whose rows are owned by '" + schedule_.arrays[array.owner].name +
                                           "'; a vehicle's per_row rows are its rotors'"));
        }
        // Row g of the owner owns rows [g * depth, (g + 1) * depth).
        if (std::ranges::find(vehicle.rotor_slots, request.slot / array.depth) == vehicle.rotor_slots.end()) {
            return std::unexpected(invalid(who + " at slot " + std::to_string(request.slot) +
                                           ", which lies in none of the vehicle's rotor windows"));
        }
    } else {
        return std::unexpected(invalid(who + ", which is neither per_body nor owned by rotors; a vehicle hook "
                                             "initializes those, and attach_row() reserves the rest"));
    }
    return static_cast<uint32_t>(it - schedule_.arrays.begin());
}

uint32_t Simulation::table_index(ArrayIndex array) const noexcept {
    for (uint32_t i = 0; i < module_array_ids_.size(); ++i) {
        if (module_array_ids_[i] == array) return i;
    }
    return modules::kNoArray;
}

Result<DragElementRef> Simulation::add_drag_element(BodyRef ref, const DragElementSpawn& elem) {
    const Result<RowRef> row = attach_row_impl(ref, table_index(drag_id_), std::as_bytes(std::span(&elem, 1)),
                                               "add_drag_element");
    if (!row) return std::unexpected(row.error());
    return DragElementRef{row->world_index, row->slot};
}

Result<GnssSensorRef> Simulation::add_gnss_sensor(BodyRef ref, const GnssSensorSpawn& sensor) {
    const Result<RowRef> row = attach_row_impl(ref, table_index(gnss_id_), std::as_bytes(std::span(&sensor, 1)),
                                               "add_gnss_sensor");
    if (!row) return std::unexpected(row.error());
    return GnssSensorRef{row->world_index, row->slot};
}

namespace {
// A spawn field the GPU twin does not carry is refused on a Vulkan world, naming the call and the field (Code::unavailable: the same posture as a module
// absent on a backend, L6). Core's rotor `tau_down` refusal takes the same helper: whichever branch lands first defines it, the other uses it.
[[nodiscard]] Result<void> refuse_on_vulkan(bool vulkan, const char* call, const char* field, const char* why) {
    if (!vulkan) return {};
    return std::unexpected(Error{Code::unavailable, std::string(call) + ": '" + field + "' is not available on a Vulkan world (" + why + ")"});
}
}  // namespace

Result<ImuSensorRef> Simulation::add_imu_sensor(BodyRef ref, const ImuSensorSpawn& sensor) {
    // The converter (range and quantum) is CPU-only: the Slang twin does not read these fields. The turn-on offset is only an initial state: no refusal.
    const bool vulkan = vulkan_backend_ != nullptr;
    const char* const why = "the GPU twin has no converter";
    if (sensor.range_a != 0.0f) {
        if (Result<void> r = refuse_on_vulkan(vulkan, "add_imu_sensor", "range_a", why); !r) return std::unexpected(r.error());
    }
    if (sensor.range_g != 0.0f) {
        if (Result<void> r = refuse_on_vulkan(vulkan, "add_imu_sensor", "range_g", why); !r) return std::unexpected(r.error());
    }
    if (sensor.adc_bits != 0.0f) {
        if (Result<void> r = refuse_on_vulkan(vulkan, "add_imu_sensor", "adc_bits", why); !r) return std::unexpected(r.error());
    }
    const Result<RowRef> row = attach_row_impl(ref, table_index(imu_id_), std::as_bytes(std::span(&sensor, 1)),
                                               "add_imu_sensor");
    if (!row) return std::unexpected(row.error());
    return ImuSensorRef{row->world_index, row->slot};
}

Result<void> Simulation::admit_camera(uint32_t world_index, std::span<const std::byte> spawn, const std::string& prefix) const {
    const WorldConfig& config = configs_[world_index];
    sensors::CameraSensorSpawn asked{};
    std::memcpy(&asked, spawn.data(), std::min(spawn.size(), sizeof(asked)));  // the size was checked against the declaration by the caller

    // A keypoint channel with no declared keypoint_groups would write nothing: refused naming both, as the row's own rules name a field.
    if ((asked.channels & sensors::camera_channel::keypoints) != 0u && config.declared_keypoint_groups == 0u) {
        return std::unexpected(invalid(prefix + "channels asks for keypoints and world " + std::to_string(world_index) +
                                       " declares no keypoint_groups"));
    }

    // What the world already holds: the live rows, then the attaches still queued for this array and world (a queued row is not yet a camera in the arena).
    uint64_t cameras = 0;
    uint64_t pixels = 0;
    const Result<std::span<const sensors::CameraSensorRow>> rows = module_rows<sensors::CameraSensorRow>("camera_sensors", world_index);
    if (!rows) return std::unexpected(rows.error());
    for (const sensors::CameraSensorRow& row : *rows) {
        if (row.kind != sensors::sensor_kind::camera) continue;
        cameras += 1u;
        pixels += uint64_t{row.width} * row.height;
    }
    const auto array = std::ranges::find(schedule_.arrays, std::string_view("camera_sensors"), &modules::CompiledArray::name);
    const uint32_t array_index = static_cast<uint32_t>(array - schedule_.arrays.begin());
    for (const StructuralOp& op : queue_) {
        if (op.kind != OpKind::init_row || op.world_index != world_index || op.array != array_index) continue;
        sensors::CameraSensorSpawn queued{};
        std::memcpy(&queued, op.spawn.data(), std::min<std::size_t>(op.spawn_size, sizeof(queued)));
        cameras += 1u;
        pixels += uint64_t{queued.width} * queued.height;
    }

    if (cameras >= config.declared_camera_capacity) {
        return std::unexpected(Error{Code::capacity_exceeded, prefix + "world " + std::to_string(world_index) + " is at its declared camera capacity (cameras: " +
                                                                  std::to_string(config.declared_camera_capacity) + ")"});
    }
    const uint64_t asks = uint64_t{asked.width} * asked.height;
    if (pixels + asks > config.declared_camera_pixels) {
        return std::unexpected(Error{Code::capacity_exceeded,
                                     prefix + "a " + std::to_string(asked.width) + " x " + std::to_string(asked.height) + " camera asks for " +
                                         std::to_string(asks) + " pixels; with the " + std::to_string(pixels) + " world " + std::to_string(world_index) +
                                         " already holds that is " + std::to_string(pixels + asks) + ", past its declared camera_pixels (" +
                                         std::to_string(config.declared_camera_pixels) + ")"});
    }
    return {};
}

Result<uint32_t> Simulation::live_force_elements(uint32_t world_index) const {
    uint32_t live = 0;
    for (uint32_t i = 0; i < schedule_.arrays.size(); ++i) {
        if (schedule_.arrays[i].extent != modules::Extent::per_element) continue;
        const Result<uint32_t> rows = arenas_.live_count(module_array_ids_[i], world_index);
        if (!rows) return std::unexpected(rows.error());
        live += *rows;
    }
    return live;
}

// ---------------------------------------------------------------------------
// model types
// ---------------------------------------------------------------------------

Result<ModelTypeId> Simulation::register_model(vehicles::ModelType model) {
    // Validated HERE, once, at registration -- so a bad model is an error the
    // moment it is offered rather than at the first spawn, or (worse) as a
    // plausible-looking wrong trajectory. ModelType::validate()'s message is
    // returned verbatim.
    if (Result<void> valid = model.validate(); !valid) {
        return std::unexpected(valid.error());
    }
    // q and -q are one rotation; stored normalized with a fixed sign, two models
    // that differ only there spawn identical rows. Not on the step path.
    model.design_to_principal = vehicles::canonical_design_rotation(model.design_to_principal);
    if (models_.size() >= std::numeric_limits<uint32_t>::max() - 1u) {
        return std::unexpected(Error{Code::capacity_exceeded, "register_model: model id space is full"});
    }
    models_.push_back(std::move(model));
    // Every configuration table is a function of the whole registry, in
    // registration order, so all of them are rebuilt -- here and only here,
    // never in a step (sim/module.hpp's ConfigTableDecl). ALL OR NOTHING
    // (L10): built into a copy, checked against the capacities and the
    // contact sets' layout, uploaded to the device, and only then committed;
    // a refusal pops the model and leaves every table as it was.
    std::vector<std::vector<float>> next;
    if (Result<void> built = build_config_tables(next); !built) {
        models_.pop_back();
        return std::unexpected(built.error());
    }
    if (Result<void> uploaded = upload_config_tables(next); !uploaded) {
        models_.pop_back();
        // Best effort: the device holds the old tables again, or is lost.
        (void)upload_config_tables(config_tables_);
        return std::unexpected(uploaded.error());
    }
    config_tables_ = std::move(next);
    // ONE-BASED: id 0 is the null id (see ModelTypeId), so the first model
    // registered is 1.
    return ModelTypeId{static_cast<uint32_t>(models_.size())};
}

Result<const vehicles::ModelType*> Simulation::model(ModelTypeId id) const {
    if (id.is_null() || id.value > models_.size()) {
        return std::unexpected(missing("model id " + std::to_string(id.value) +
                                       " is not registered with this simulation"));
    }
    return &models_[id.value - 1u];
}

// ---------------------------------------------------------------------------
// vehicle spawn
// ---------------------------------------------------------------------------
//
// THE UNWIND. Everything below reserves slots across FOUR arenas before a
// single queue op is pushed, so the failure story has to be stated: the
// capacity checks all happen before the first reservation, which makes a
// mid-reservation failure unreachable, and if one happened anyway every slot
// already taken is released here. ONE UNWIND IS REACHABLE (module-API stage 4,
// Task 7): a module's vehicle hook asks for its rows only once the slots are
// reserved, and a request that breaks a rule is refused here, before the
// generation bump. A reserve/release pair leaves the arena's
// free SET exactly as it was (state/arenas.hpp: the bump-cursor/free-list pair
// is canonical-equivalent, and alloc_slot only ever consults the free set), so
// an unwound spawn is invisible to every future allocation -- which is what
// keeps a failed spawn from perturbing a determinism replay.
// ModuleVehicleRows.ARequestOutsideTheVehicleIsRefusedAndUnwinds pins it.
// ---------------------------------------------------------------------------

// L68: the rigid_contact module's shape array (its index in schedule_.arrays), or kNoArray when the set holds no such module.
namespace {
[[nodiscard]] uint32_t shape_array_index(const modules::CompiledSchedule& schedule) noexcept {
    for (uint32_t i = 0; i < schedule.arrays.size(); ++i) {
        if (schedule.arrays[i].module == "rigid_contact" && schedule.arrays[i].name == "contact_shapes") return i;
    }
    return modules::kNoArray;
}
}  // namespace

Result<VehicleRef> Simulation::spawn(uint32_t world_index, ModelTypeId model_id,
                                     const VehicleSpawn& where) {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    const Result<const vehicles::ModelType*> found = this->model(model_id);
    if (!found) return std::unexpected(found.error());
    const vehicles::ModelType& model = **found;
    const WorldConfig& config = configs_[world_index];

    // --- validation, before anything is reserved ----------------------------
    // L68: a model with a shape needs the rigid_contact module (else unavailable, naming it) and a shape that compiles. Both refuse here, so
    // nothing is reserved; a model with no shape is not asked anything.
    physics::ShapeRow model_shape{};
    uint32_t model_shape_array = modules::kNoArray;
    if (model.shape.has_value()) {
        model_shape_array = shape_array_index(schedule_);
        if (model_shape_array == modules::kNoArray) {
            return std::unexpected(Error{Code::unavailable,
                                         "spawn(vehicle): model '" + model.name +
                                             "' carries a shape, but this module set holds no 'rigid_contact' module "
                                             "(add modules::rigid_contact_module() to the set)"});
        }
        const Result<physics::ShapeRow> compiled = physics::compile_shape(*model.shape);
        if (!compiled) return std::unexpected(Error{compiled.error().code, "spawn(vehicle): model '" + model.name + "': " + compiled.error().context});
        model_shape = *compiled;
    }
    // K2: the spawn-time motor overrides, checked by the pure function an adapter calls before it stores a descriptor (the same rules, one place).
    if (Result<void> r = vehicles::validate_vehicle_spawn_overrides(where.overrides, &model); !r) return std::unexpected(r.error());
    if (!finite(where.pos) || !finite(where.vel) || !finite(where.omega_body)) {
        return std::unexpected(invalid("spawn(vehicle): pos/vel/omega must all be finite"));
    }
    if (!finite(where.orient)) {
        return std::unexpected(invalid("spawn(vehicle): orientation must be finite"));
    }
    if (!(glm::dot(where.orient, where.orient) > 0.0f)) {
        return std::unexpected(invalid("spawn(vehicle): orientation must have non-zero length"));
    }
    if (!(where.rotor_omega >= 0.0f) || !finite(where.rotor_omega)) {
        // Both rotor curves are EVEN in omega, so a negative shaft speed would
        // produce the thrust and torque of its magnitude while the lag drove
        // it further negative -- not a configuration this model has meaning
        // for (vehicles/rotor.hpp's preconditions). `spin_dir`, not the sign
        // of omega, is what says which way a rotor turns.
        return std::unexpected(invalid("spawn(vehicle): rotor_omega must be finite and >= 0"));
    }
    // D-S6-2 fix-loop (I2+M3, coordinator review): both preconditions below
    // test the VEHICLE's own EFFECTIVE radius -- the model's own proxy_radius
    // when it overrides the default, else the world's contacts.proxy_radius
    // -- rather than unconditionally the world default. A model whose own
    // radius disagrees with the world's (either direction) would otherwise be
    // validated against the wrong number, the same bug the collision passes
    // themselves had before this task.
    // L82d: a model with a shape has the inert proxy (rigid_contact.hpp), so the checks and the lane below use it.
    const float model_proxy_radius = model.shape.has_value() ? physics::kInertProxyRadius : model.proxy_radius;
    const float effective_radius =
        physics::effective_proxy_radius(model_proxy_radius, config.contacts.proxy_radius);

    // MIRRORS sim/world_set.cpp's validate_grid_against_contacts() -- same
    // invariant (physics/grid.hpp's cell_size >= 2*radius footgun: the
    // resolve step only gathers the 27 cells around a body, so a contact
    // diameter larger than one cell silently loses pairs that straddle a
    // gap), same failure mode, but checked against THIS MODEL's own declared
    // radius rather than the world's default -- exactly the gap the
    // world-level check cannot see, since it runs at world-set creation,
    // before any vehicle model even exists to register. Only checked when the
    // model overrides the default (proxy_radius != 0); the sentinel case
    // (0, i.e. "use the world's default") is already covered by the
    // world-level check that ran when this world was built.
    if (model_proxy_radius != 0.0f && config.grid.cell_size < 2.0f * model_proxy_radius) {
        return std::unexpected(invalid("spawn(vehicle): grid.cell_size must be >= 2 * the model's "
                                       "proxy_radius (smaller silently misses contacts across cell "
                                       "boundaries)"));
    }

    // THE DESIGN FRAME (DBP-46): `where` is the design origin's state; the body
    // row holds the centre of mass in principal axes. A model whose frames
    // coincide passes `where` through untouched (sim/design_frame.hpp). The
    // finite and non-zero checks above make the conversion safe here.
    const FrameState start = to_body_state(FrameState{where.pos, where.orient, where.vel, where.omega_body},
                                           model.design_to_principal, model.com_offset);

    // NOT BURIED IN THE WORLD -- the same predicate spawn(world, BodySpawn)
    // and set_body_state() apply (check_not_buried), at `effective_radius`
    // above rather than unconditionally the world default -- see the D-S6-2
    // note. Tested at the CENTRE OF MASS this spawn creates (start.pos), the
    // point contact ejects from and the one set_body_state() tests, not at the
    // design origin: a model whose centre of mass is offset is refused by both
    // or by neither (the lead's follow-up, 2026-10-13).
    if (Result<void> placed = check_not_buried(config.sdf, start.pos, effective_radius, "spawn(vehicle)");
        !placed) {
        return std::unexpected(placed.error());
    }

    // --- capacity, also before anything is reserved -------------------------
    const Result<uint32_t> live_bodies = arenas_.live_count(bodies_id_, world_index);
    if (!live_bodies) return std::unexpected(live_bodies.error());
    if (*live_bodies >= config.declared_body_capacity) {
        return std::unexpected(Error{Code::capacity_exceeded,
                                     "spawn(vehicle): world " + std::to_string(world_index) +
                                         " is at its declared body capacity (" +
                                         std::to_string(config.declared_body_capacity) + ")"});
    }
    const Result<uint32_t> live_elements = live_force_elements(world_index);
    if (!live_elements) return std::unexpected(live_elements.error());
    if (*live_elements + model.force_element_count() > config.declared_element_capacity) {
        return std::unexpected(
            Error{Code::capacity_exceeded,
                  "spawn(vehicle): world " + std::to_string(world_index) + " cannot fit the model's " +
                      std::to_string(model.force_element_count()) +
                      " force elements in its declared capacity (" +
                      std::to_string(config.declared_element_capacity) +
                      ", shared between drag bodies and rotors)"});
    }
    const Result<uint32_t> live_sensors = arenas_.live_count(imu_id_, world_index);
    if (!live_sensors) return std::unexpected(live_sensors.error());
    if (*live_sensors + model.imu_mounts.size() > config.declared_sensor_capacity) {
        return std::unexpected(Error{Code::capacity_exceeded,
                                     "spawn(vehicle): world " + std::to_string(world_index) +
                                         " cannot fit the model's " +
                                         std::to_string(model.imu_mounts.size()) +
                                         " sensors in its declared capacity (" +
                                         std::to_string(config.declared_sensor_capacity) + ")"});
    }

    // --- reservation --------------------------------------------------------
    const Result<uint32_t> body_slot = arenas_.alloc_slot(bodies_id_, world_index);
    if (!body_slot) return std::unexpected(body_slot.error());

    std::array<uint32_t, vehicles::kMaxModelRotors> rotor_slots{};
    std::array<uint32_t, vehicles::kMaxModelDragBodies> drag_slots{};
    std::array<uint32_t, vehicles::kMaxModelImuMounts> sensor_slots{};
    std::size_t rotors_taken = 0;
    std::size_t drags_taken = 0;
    std::size_t sensors_taken = 0;

    // Releases everything taken so far, in the reverse order it was taken, and
    // returns `error`. Reached by a refused vehicle-hook request; otherwise
    // unreachable given the checks above. See the unwind note.
    const auto unwind = [&](Error error) -> std::unexpected<Error> {
        for (std::size_t i = sensors_taken; i-- > 0;) (void)arenas_.free_slot(imu_id_, sensor_slots[i]);
        for (std::size_t i = drags_taken; i-- > 0;) (void)arenas_.free_slot(drag_id_, drag_slots[i]);
        for (std::size_t i = rotors_taken; i-- > 0;) (void)arenas_.free_slot(rotors_id_, rotor_slots[i]);
        (void)arenas_.free_slot(bodies_id_, *body_slot);
        return std::unexpected(std::move(error));
    };

    for (std::size_t i = 0; i < model.rotors.size(); ++i) {
        const Result<uint32_t> slot = arenas_.alloc_slot(rotors_id_, world_index);
        if (!slot) return unwind(slot.error());
        rotor_slots[i] = *slot;
        ++rotors_taken;
    }
    for (std::size_t i = 0; i < model.drag_bodies.size(); ++i) {
        const Result<uint32_t> slot = arenas_.alloc_slot(drag_id_, world_index);
        if (!slot) return unwind(slot.error());
        drag_slots[i] = *slot;
        ++drags_taken;
    }
    for (std::size_t i = 0; i < model.imu_mounts.size(); ++i) {
        const Result<uint32_t> slot = arenas_.alloc_slot(imu_id_, world_index);
        if (!slot) return unwind(slot.error());
        sensor_slots[i] = *slot;
        ++sensors_taken;
    }

    // --- the modules' vehicle rows (module-API stage 4, Task 7) -------------
    //
    // Each module's hook, in set order, asks for rows of its own module. Every
    // request is checked HERE, before the generation bump, so one that breaks
    // a rule unwinds exactly like a failed reservation: nothing is committed
    // and every slot taken above is released. Each hook fills a vector of its
    // own, so it sees -- and can disturb -- only its own requests. A set with
    // no hook allocates nothing here.
    const modules::VehicleRows vehicle{.model = &model,
                                       .models = std::span<const vehicles::ModelType>(models_),
                                       .model_index = model_id.value - 1u,
                                       .world_index = world_index,
                                       .body_slot = *body_slot,
                                       .rotor_slots = std::span<const uint32_t>(rotor_slots.data(), rotors_taken)};
    std::vector<modules::RowInitRequest> requests;
    std::vector<uint32_t> request_arrays;  // parallel to `requests`: each one's index in schedule_.arrays
    std::vector<modules::RowInitRequest> asked;
    for (const modules::CompiledVehicleRows& hook : schedule_.vehicle_rows) {
        asked.clear();
        hook.rows(vehicle, asked);
        for (const modules::RowInitRequest& request : asked) {
            const Result<uint32_t> array = check_row_request(hook.module, vehicle, request);
            if (!array) return unwind(array.error());
            requests.push_back(request);
            request_arrays.push_back(*array);
        }
    }

    // Every reservation succeeded; from here nothing can fail, so the
    // generation bump and the queue pushes are safe to commit.
    Result<std::span<uint32_t>> generations = arenas_.array(body_gen_id_);
    if (!generations) return unwind(generations.error());
    uint32_t& generation = (*generations)[*body_slot];
    // Even (free) -> ODD (live), with the same unreachable-wrap guard spawn()
    // uses; see the parity note on BodyRef.
    ++generation;
    if (generation == 0) generation = 1;

    // -----------------------------------------------------------------------
    // THE ROWS' IDENTITY IS WRITTEN AT RESERVATION TIME -- the Task 13 lesson,
    // spelled out at length in attach_row_impl(). A reserved row is otherwise
    // the arena's zeroes, i.e. `body_slot == 0`, and 0 is a perfectly
    // legitimate world-local body index; the despawn cascade identifies a
    // body's rows by exactly that field, so a row reserved while a despawn of
    // world-local body 0 was already queued would be mistaken for one of body
    // 0's and freed out from under its own pending init. `enabled`/`kind` stay
    // 0, so every row is still inert until the boundary.
    // -----------------------------------------------------------------------
    const uint32_t local_body = *body_slot - world_index * layout_.body_capacity;
    Result<std::span<vehicles::RotorRow>> rotor_rows = arenas_.array(rotors_id_);
    if (!rotor_rows) return unwind(rotor_rows.error());
    Result<std::span<physics::DragBodyRow>> drag_rows = arenas_.array(drag_id_);
    if (!drag_rows) return unwind(drag_rows.error());
    Result<std::span<sensors::ImuSensorRow>> sensor_rows = arenas_.array(imu_id_);
    if (!sensor_rows) return unwind(sensor_rows.error());
    for (std::size_t i = 0; i < rotors_taken; ++i) (*rotor_rows)[rotor_slots[i]].body_slot = local_body;
    for (std::size_t i = 0; i < drags_taken; ++i) (*drag_rows)[drag_slots[i]].body_slot = local_body;
    for (std::size_t i = 0; i < sensors_taken; ++i) (*sensor_rows)[sensor_slots[i]].body_slot = local_body;

    // --- queue --------------------------------------------------------------
    //
    // BODY FIRST, THEN ELEMENTS, THEN SENSORS, in declaration order within
    // each kind. The order does not matter to correctness (each op writes its
    // own reserved slot), and it is fixed anyway because the queue IS the
    // determinism contract: a flush applies ops front to back, so the sequence
    // a spawn contributes must be a function of the model alone. The body row
    // takes `start`, the design-frame conversion made before the burial check.
    StructuralOp body_op;
    body_op.kind = OpKind::init_body;
    body_op.world_index = world_index;
    body_op.slot = *body_slot;
    body_op.body.pos = start.pos;
    // D-S6-2: the model OWNS its bodies' contact-proxy radius. Left at the
    // model's own 0.0f default, this writes 0 -- the sentinel that defers to
    // the world's ContactParams::proxy_radius, i.e. exactly what a model that
    // never customized its proxy produced before this field was consumed.
    body_op.body_proxy_radius = model_proxy_radius;  // L82d: the inert radius for a model with a shape
    // L10: the model's contact set when it has one, else 0 (the sphere).
    body_op.body_contact_set = contact_set_of(model_id);
    body_op.body.orient = start.orient;
    body_op.body.vel = start.vel;
    body_op.body.omega_body = start.omega;
    body_op.body.mass = model.body.mass;
    // The model carries the INERTIA; BodyState stores its inverse. Inverted
    // here, in one place. Validated componentwise > 0 by ModelType::validate(),
    // so no division guard is needed and none is written -- a guard here would
    // silently admit the model the validator exists to refuse.
    body_op.body.inv_inertia_diag = glm::vec3(1.0f / model.body.inertia_diag.x,
                                              1.0f / model.body.inertia_diag.y,
                                              1.0f / model.body.inertia_diag.z);
    queue_.push_back(body_op);
    if (model_shape_array != modules::kNoArray) {
        StructuralOp shape_op;
        shape_op.kind = OpKind::init_shape;
        shape_op.world_index = world_index;
        shape_op.slot = *body_slot;
        shape_op.body_slot = *body_slot;
        shape_op.array = model_shape_array;
        std::memcpy(shape_op.shape.data(), &model_shape, sizeof(physics::ShapeRow));
        queue_.push_back(shape_op);
    }

    // Each row is an init_row of its module's array, with that module's spawn
    // record -- the records attach_row() takes -- and no validate: the model
    // was validated once, by register_model(), and the rows were reserved
    // above. The body_slot of each is already written.
    const uint32_t rotor_table = table_index(rotors_id_);
    const uint32_t drag_table = table_index(drag_id_);
    const uint32_t imu_table = table_index(imu_id_);
    for (std::size_t i = 0; i < rotors_taken; ++i) {
        // The overrides replace the model's own time constants on every rotor (per vehicle: one value for all of them).
        vehicles::RotorDesc rotor_desc = model.rotors[i];
        if (where.overrides.tau_up.has_value()) rotor_desc.tau = *where.overrides.tau_up;
        if (where.overrides.tau_down.has_value()) rotor_desc.tau_down = *where.overrides.tau_down;
        const modules::builtin::RotorSpawn spawn{rotor_desc, where.rotor_omega};
        queue_init_row(rotor_table, world_index, rotor_slots[i], *body_slot, std::as_bytes(std::span(&spawn, 1)));
    }
    for (std::size_t i = 0; i < drags_taken; ++i) {
        // The desc -> spawn-record mapping vehicles/model_type.hpp promises
        // lives in exactly one place. This is it, for drag bodies.
        const vehicles::DragBodyDesc& desc = model.drag_bodies[i];
        DragElementSpawn spawn;
        spawn.mode = desc.mode;
        spawn.area = desc.area;
        spawn.coeffs = where.overrides.drag_coeffs.has_value() ? *where.overrides.drag_coeffs : desc.coeffs;  // K2 override: the model has exactly one drag body then
        spawn.local_pos = desc.local_pos;
        spawn.local_orient = desc.local_orient;
        queue_init_row(drag_table, world_index, drag_slots[i], *body_slot, std::as_bytes(std::span(&spawn, 1)));
    }
    for (std::size_t i = 0; i < sensors_taken; ++i) {
        // ... and this is it for IMU mounts.
        const vehicles::ImuMountDesc& desc = model.imu_mounts[i];
        ImuSensorSpawn spawn;
        spawn.mount_pos = desc.mount_pos;
        spawn.mount_orient = desc.mount_orient;
        spawn.rate_divider = desc.rate_divider;
        spawn.sigma_a = desc.sigma_a;
        spawn.sigma_g = desc.sigma_g;
        spawn.sigma_ba = desc.sigma_ba;
        spawn.sigma_bg = desc.sigma_bg;
        queue_init_row(imu_table, world_index, sensor_slots[i], *body_slot, std::as_bytes(std::span(&spawn, 1)));
    }
    // THEN THE MODULES' ROWS, checked above: hook order, then each hook's
    // request order, so this too is a function of the model and the set.
    for (std::size_t r = 0; r < requests.size(); ++r) {
        queue_init_row(request_arrays[r], world_index, requests[r].slot, *body_slot,
                       std::span<const std::byte>(requests[r].spawn.data(), requests[r].spawn_size));
    }

    VehicleRef ref;
    ref.body = BodyRef{world_index, *body_slot, generation};
    ref.model = model_id;
    ref.rotor_count = static_cast<uint32_t>(rotors_taken);
    ref.rotor_slots = rotor_slots;
    ref.imu_count = static_cast<uint32_t>(sensors_taken);
    for (std::size_t i = 0; i < sensors_taken; ++i) {
        ref.imu_sensors[i] = ImuSensorRef{world_index, sensor_slots[i]};
    }
    return ref;
}

Result<void> Simulation::set_rotor_commands(const VehicleRef& ref, std::span<const float> omega_cmd) {
    if (Result<void> valid = validate_ref(ref.body); !valid) {
        return valid;
    }
    if (omega_cmd.size() != ref.rotor_count) {
        return std::unexpected(invalid("set_rotor_commands: expected " +
                                       std::to_string(ref.rotor_count) + " commands, got " +
                                       std::to_string(omega_cmd.size())));
    }
    for (const float w : omega_cmd) {
        if (!(w >= 0.0f) || !finite(w)) {
            // Spelled `!(w >= 0)` so a NaN rejects. See spawn(vehicle) for why
            // a negative shaft speed is not a configuration this model has a
            // meaning for.
            return std::unexpected(invalid("set_rotor_commands: every command must be finite and >= 0"));
        }
    }

    Result<std::span<vehicles::RotorRow>> rows = arenas_.array(rotors_id_);
    if (!rows) return std::unexpected(rows.error());
    const uint32_t local_body = ref.body.slot - ref.body.world_index * layout_.body_capacity;

    // Two passes: check every row is writable, THEN write. A partially applied
    // command is a mixer output nobody asked for -- three rotors at the new
    // setpoint and one at the old is a vehicle that yaws for no reason -- so
    // this call is all-or-nothing like every other structural-adjacent API
    // here.
    for (uint32_t i = 0; i < ref.rotor_count; ++i) {
        const uint32_t slot = ref.rotor_slots[i];
        if (slot >= rows->size()) {
            return std::unexpected(internal("set_rotor_commands: rotor slot is outside the array"));
        }
        const vehicles::RotorRow& row = (*rows)[slot];
        if (row.enabled == 0u) {
            // The slot is reserved but its initialization is still queued, and
            // that initialization writes omega_cmd from the spawn -- so the
            // command would be silently discarded. Reported instead, exactly
            // as apply_wrench() reports a wrench on an unflushed body.
            return std::unexpected(missing("set_rotor_commands: the vehicle is spawned but not yet "
                                           "flushed (call step() or flush_structural() first)"));
        }
        if (row.body_slot != local_body) {
            // The ref names slots that now belong to someone else. Reachable
            // only by using a VehicleRef whose body was despawned and whose
            // slots were recycled -- which validate_ref() already rejects via
            // the generation -- so this is the belt to that braces.
            return std::unexpected(missing("set_rotor_commands: rotor slot no longer belongs to this "
                                           "vehicle (stale VehicleRef)"));
        }
    }
    for (uint32_t i = 0; i < ref.rotor_count; ++i) {
        (*rows)[ref.rotor_slots[i]].omega_cmd = omega_cmd[i];
    }

    // The device mirror is now stale -- the identical statement, for the
    // identical reason, as apply_wrench()'s (see the long note there). A rotor
    // command is a between-steps arena write that no structural queue knows
    // about. It was written by Task 6 in advance of being REACHABLE on the
    // vulkan path -- a live rotor was refused outright until Task 8 ported the
    // pass -- and Task 8 is what makes it live: tests/test_gpu_parity.cpp's
    // RotorCommandsForceReupload now issues a real command to a real rotor and
    // watches the upload counter, where through Task 7 it could only reach this
    // line with a rotorless model.
    mark_vulkan_dirty();
    return {};
}

namespace {

// The motor entry's two-pass precondition, as set_rotor_commands states it: every named rotor row is enabled (its spawn is flushed) and still
// belongs to this body. Nothing is written until every row passes, so a refusal changes nothing.
Result<void> motor_rows_writable(std::span<vehicles::RotorRow> rows, const VehicleRef& ref, uint32_t local_body, const char* who) {
    for (uint32_t i = 0; i < ref.rotor_count; ++i) {
        const uint32_t slot = ref.rotor_slots[i];
        if (slot >= rows.size()) {
            return std::unexpected(internal(std::string(who) + ": rotor slot is outside the array"));
        }
        if (rows[slot].enabled == 0u) {
            return std::unexpected(missing(std::string(who) + ": the vehicle is spawned but not yet flushed (call step() or flush_structural() first)"));
        }
        if (rows[slot].body_slot != local_body) {
            return std::unexpected(missing(std::string(who) + ": rotor slot no longer belongs to this vehicle (stale VehicleRef)"));
        }
    }
    return {};
}

}  // namespace

Result<void> Simulation::set_motor_commands(const VehicleRef& ref, vehicles::MotorCommandKind kind, std::span<const float> values) {
    if (Result<void> valid = validate_ref(ref.body); !valid) {
        return valid;
    }
    if (values.size() != ref.rotor_count) {
        return std::unexpected(invalid("set_motor_commands: expected " + std::to_string(ref.rotor_count) + " values, got " +
                                       std::to_string(values.size())));
    }
    if (static_cast<uint32_t>(kind) > static_cast<uint32_t>(vehicles::MotorCommandKind::throttle)) {
        return std::unexpected(invalid("set_motor_commands: unknown command kind " + std::to_string(static_cast<uint32_t>(kind))));
    }
    for (const float v : values) {
        if (!(v >= 0.0f) || !finite(v)) {  // spelled so a NaN refuses; a throttle above 1 is fine (it saturates)
            return std::unexpected(invalid("set_motor_commands: every value must be finite and >= 0"));
        }
    }
    const Result<const vehicles::ModelType*> model_result = model(ref.model);
    if (!model_result) return std::unexpected(model_result.error());
    const vehicles::ModelType& type = **model_result;
    if (type.rotors.size() < ref.rotor_count) {
        return std::unexpected(internal("set_motor_commands: the model has fewer rotors than the ref names"));
    }

    Result<std::span<vehicles::RotorRow>> rows = arenas_.array(rotors_id_);
    if (!rows) return std::unexpected(rows.error());
    const uint32_t local_body = ref.body.slot - ref.body.world_index * layout_.body_capacity;
    if (Result<void> writable = motor_rows_writable(*rows, ref, local_body, "set_motor_commands"); !writable) return writable;

    for (uint32_t i = 0; i < ref.rotor_count; ++i) {
        vehicles::RotorRow& row = (*rows)[ref.rotor_slots[i]];
        const vehicles::RotorDesc& desc = type.rotors[i];
        const vehicles::MotorEntry entry{row.thrust_coeff, desc.idle_thrust_n, desc.omega_max, std::span<const vehicles::ThrottlePoint>(type.throttle_table)};
        row.omega_cmd = vehicles::motor_target_omega(entry, kind, values[i], row.armed != 0u);
    }
    mark_vulkan_dirty();  // the device mirror is stale, as for set_rotor_commands
    return {};
}

Result<void> Simulation::set_armed(const VehicleRef& ref, bool armed) {
    if (Result<void> valid = validate_ref(ref.body); !valid) {
        return valid;
    }
    if (ref.rotor_count == 0) {
        return std::unexpected(invalid("set_armed: the vehicle has no rotors (the armed flag lives on the rotor rows)"));
    }
    const Result<const vehicles::ModelType*> model_result = model(ref.model);
    if (!model_result) return std::unexpected(model_result.error());
    const vehicles::ModelType& type = **model_result;
    if (type.rotors.size() < ref.rotor_count) {
        return std::unexpected(internal("set_armed: the model has fewer rotors than the ref names"));
    }

    Result<std::span<vehicles::RotorRow>> rows = arenas_.array(rotors_id_);
    if (!rows) return std::unexpected(rows.error());
    const uint32_t local_body = ref.body.slot - ref.body.world_index * layout_.body_capacity;
    if (Result<void> writable = motor_rows_writable(*rows, ref, local_body, "set_armed"); !writable) return writable;

    const uint32_t want = armed ? 1u : 0u;
    bool already = true;
    for (uint32_t i = 0; i < ref.rotor_count; ++i) already = already && (*rows)[ref.rotor_slots[i]].armed == want;
    if (already) return {};  // the state it already has: nothing is written, not even a floor

    for (uint32_t i = 0; i < ref.rotor_count; ++i) {
        vehicles::RotorRow& row = (*rows)[ref.rotor_slots[i]];
        const vehicles::RotorDesc& desc = type.rotors[i];
        row.armed = want;
        if (armed) {
            const vehicles::MotorEntry entry{row.thrust_coeff, desc.idle_thrust_n, desc.omega_max, {}};
            row.omega_cmd = vehicles::motor_target_omega(entry, vehicles::MotorCommandKind::rotor_speed, row.omega_cmd, true);
        } else {
            row.omega_cmd = 0.0f;
        }
    }
    mark_vulkan_dirty();
    return {};
}

Result<void> Simulation::apply_wrench(BodyRef ref, glm::vec3 world_force, glm::vec3 body_torque) {
    if (Result<void> valid = validate_ref(ref); !valid) {
        return valid;
    }
    if (!finite(world_force) || !finite(body_torque)) {
        return std::unexpected(invalid("apply_wrench: force and torque must be finite"));
    }

    Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    BodyState& b = (*bodies)[ref.slot];
    if ((b.flags & physics::body_flags::active) == 0u) {
        // The slot is reserved but its initialization is still queued, and that
        // initialization zeroes the accumulators -- so the wrench would be
        // silently discarded. Reported instead. flush_structural() first.
        return std::unexpected(missing("apply_wrench: body is spawned but not yet flushed "
                                       "(call step() or flush_structural() first)"));
    }

    b.force_acc += world_force;
    b.torque_acc += body_torque;

    // ---------------------------------------------------------------------
    // S6 Task 6: THE DEVICE MIRROR IS NOW STALE, and saying so here closes a
    // real hole rather than being belt-and-braces.
    //
    // Before this line, `vulkan_dirty_` was set by exactly one thing:
    // flush_structural() applying a NON-EMPTY queue. apply_wrench() is not a
    // structural op -- it writes straight into the arena, between steps, with
    // no queue involved -- so a wrench applied on the vulkan path landed in
    // arenas_ and was then never uploaded, because the next step() found the
    // mirror "clean" and skipped the upload. The GPU kept its own force_acc
    // (which its own Integrate had just zeroed) and the input silently did
    // nothing.
    //
    // That is not hypothetical: the golden corpus's `ballistic` scenario
    // applies a wrench on EVERY ONE of its 200 ticks, so a parity run of it
    // would have compared a CPU trajectory driven by 200 inputs against a GPU
    // trajectory driven by none. Found while building this task's parity
    // harness; the fix is the same statement flush_structural() already makes
    // about its own mutation, at the other place state is mutated between
    // steps.
    // ---------------------------------------------------------------------
    mark_vulkan_dirty();
    return {};
}

namespace {
// set_body_state's |q| bound (design note section 1): 1 +/- 2e-6 in fp32,
// deliberately looser than Kat's binding double check at 1 +/- 1e-6.
constexpr float kSetOrientNormTolerance = 2.0e-6f;
}  // namespace

Result<void> Simulation::set_body_state(BodyRef ref, glm::vec3 pos, glm::quat orient, glm::vec3 vel,
                                        glm::vec3 omega_body) {
    // EVERY CHECK BEFORE THE FIRST WRITE, in the design note's order (section
    // 2), so a refusal leaves the state exactly as it was.
    //
    // POISONED FIRST: the state is invalid since the faulting step, so no
    // input may land in it. step()'s text verbatim, as snapshot() returns it.
    if (!poisoned_.empty()) {
        return std::unexpected(invalid(poisoned_));
    }
    if (Result<void> valid = validate_ref(ref); !valid) {
        return valid;
    }
    if (!finite(pos) || !finite(vel) || !finite(omega_body)) {
        return std::unexpected(invalid("set_body_state: pos/vel/omega_body must all be finite"));
    }
    // |q| in fp32, as the note fixes it: sqrt is IEEE-exact (TD-3 allows it).
    // Spelled `!(n >= lo && n <= hi)` so a NaN refuses. The quaternion is NOT
    // normalized here or anywhere below: body() returns what was set.
    const float norm = std::sqrt(glm::dot(orient, orient));
    if (!finite(orient) ||
        !(norm >= 1.0f - kSetOrientNormTolerance && norm <= 1.0f + kSetOrientNormTolerance)) {
        char text[32];
        const std::to_chars_result shown = std::to_chars(text, text + sizeof(text), norm);
        return std::unexpected(invalid("set_body_state: orientation must be finite with |q| within 1 \xC2\xB1 2e-6 "
                                       "(got |q| = " +
                                       std::string(text, shown.ptr) + ")"));
    }

    Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    BodyState& b = (*bodies)[ref.slot];
    if ((b.flags & physics::body_flags::active) == 0u) {
        // apply_wrench()'s rule: the queued init would overwrite the set.
        return std::unexpected(missing("set_body_state: body is spawned but not yet flushed "
                                       "(call step() or flush_structural() first)"));
    }
    // THE LOCK (module API stage 6, plan decision 6). Integrate holds a locked body's axes at the anchor, so a
    // re-pose along one would be skipped, never honoured: refused, not skipped (L6). A lock or unlock still QUEUED is
    // refused too: the anchor was taken at the lock call and the row init cannot see a BodyState, so a set before the
    // boundary would be followed by the old anchor, and the body snapped back.
    if (const uint32_t array = lock_array(); array != modules::kNoArray) {
        const auto pending = std::ranges::find_if(queue_, [&](const StructuralOp& op) {
            return op.kind == OpKind::init_row && op.array == array && op.body_slot == ref.slot;
        });
        if (pending != queue_.end()) {
            return std::unexpected(invalid("set_body_state: a lock change is pending on this body; flush first "
                                           "(it applies at the next boundary)"));
        }
        Result<std::span<std::byte>> rows = arenas_.bytes(module_array_ids_[array]);
        if (!rows) return std::unexpected(rows.error());
        physics::LockRow row{};
        std::memcpy(&row, rows->data() + std::size_t{ref.slot} * sizeof(physics::LockRow), sizeof(row));
        if (row.axes != 0u) {
            std::string held;
            for (const auto& [bit, name] : {std::pair{physics::kLockAxisX, "x"}, std::pair{physics::kLockAxisY, "y"},
                                            std::pair{physics::kLockAxisZ, "z"}}) {
                if ((row.axes & bit) != 0u) held += (held.empty() ? "" : " ") + std::string(name);
            }
            return std::unexpected(invalid("set_body_state: body is locked on axes " + held +
                                           "; Integrate would snap the pose back. unlock() applies at the next "
                                           "boundary, so flush after it, then re-pose"));
        }
    }
    // spawn()'s predicate and threshold, the one shared function (TD-9), at
    // this body's EFFECTIVE radius: the world's for a bare body, the model's
    // own for a vehicle that overrides it -- what spawn tested it against.
    const WorldConfig& config = configs_[ref.world_index];
    const float radius = physics::effective_proxy_radius(b.proxy_radius, config.contacts.proxy_radius);
    if (Result<void> placed = check_not_buried(config.sdf, pos, radius, "set_body_state"); !placed) {
        return placed;
    }

    // THE WRITES, field-wise, so the row's pads stay as they are. Kept:
    // proxy_radius, mass, inv_inertia_diag, flags, and force_acc/torque_acc (a
    // wrench applied before the set still acts on the next substep). Cleared:
    // the body's contact and solver history, which today is specific_force
    // alone -- the census beside mark_vulkan_dirty()'s (simulation.hpp) says
    // what a later per-body cache owes here.
    b.pos = pos;
    b.orient = orient;
    b.vel = vel;
    b.omega_body = omega_body;
    b.specific_force = glm::vec3(0.0f);

    // A between-steps arena write no queue knows about, like apply_wrench():
    // the device mirror is stale until the next step() uploads it.
    mark_vulkan_dirty();
    return {};
}

// ---------------------------------------------------------------------------
// the translation lock's typed calls (module API stage 6; sim/module.hpp's lock_module())
// ---------------------------------------------------------------------------

uint32_t Simulation::lock_array() const noexcept {
    for (uint32_t i = 0; i < schedule_.arrays.size(); ++i) {
        if (schedule_.arrays[i].module == "lock" && schedule_.arrays[i].name == "lock_rows") return i;
    }
    return modules::kNoArray;
}

// The one sequence both calls run, every refusal before the first write: unavailable without the module (L6: a world
// that asks for a lock and cannot provide one is never left silently unlocked), the poison, the axes, the ref, a body
// not yet flushed (its position is not final and a queued row init would not reach it, set_body_state's rule). Then
// the typed record through the one door, attach_row: the anchor is the body's position NOW (a RowInit cannot see a
// BodyState), and the row is written at the next boundary.
Result<void> Simulation::lock_front(BodyRef ref, uint32_t axes, bool lock, std::string_view what) {
    const std::string prefix = std::string(what) + ": ";
    const uint32_t array = lock_array();
    if (array == modules::kNoArray) {
        return std::unexpected(Error{Code::unavailable,
                                     prefix + "this module set holds no 'lock' module, so it cannot hold a body "
                                              "(add modules::lock_module() to the set)"});
    }
    if (!poisoned_.empty()) {
        return std::unexpected(invalid(poisoned_));
    }
    if (lock && (axes == 0u || axes > physics::kLockAllAxes)) {
        return std::unexpected(invalid(prefix + "axes must be a mask of x (1), y (2) and z (4), 1 to 7, not " +
                                       std::to_string(axes)));
    }
    if (Result<void> valid = validate_ref(ref); !valid) {
        return std::unexpected(Error{valid.error().code, prefix + valid.error().context});
    }
    Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    const BodyState& b = (*bodies)[ref.slot];
    if ((b.flags & physics::body_flags::active) == 0u) {
        return std::unexpected(missing(prefix + "body is spawned but not yet flushed "
                                                "(call step() or flush_structural() first)"));
    }
    physics::LockSpawn record{};
    if (lock) {
        record.anchor[0] = b.pos.x;
        record.anchor[1] = b.pos.y;
        record.anchor[2] = b.pos.z;
        record.axes = axes;
    }
    const Result<RowRef> row = attach_row_impl(ref, array, std::as_bytes(std::span(&record, 1)), what);
    if (!row) return std::unexpected(row.error());
    return {};
}

Result<void> Simulation::lock_translation(BodyRef ref, uint32_t axes) {
    return lock_front(ref, axes, true, "lock_translation");
}

Result<void> Simulation::unlock(BodyRef ref) { return lock_front(ref, 0u, false, "unlock"); }


// Every refusal before the write (unavailable without the module, the poison, the description, the ref, a body not yet flushed), then the
// row is compiled and written whole, and the mirror is marked dirty (the row is a registered array the device uploads and reads back).
Result<void> Simulation::set_body_shape(BodyRef ref, const physics::ShapeDesc& shape) {
    const uint32_t array = shape_array_index(schedule_);
    if (array == modules::kNoArray) {
        return std::unexpected(Error{Code::unavailable,
                                     "set_body_shape: this module set holds no 'rigid_contact' module, so it cannot shape a body "
                                     "(add modules::rigid_contact_module() to the set)"});
    }
    if (!poisoned_.empty()) return std::unexpected(invalid(poisoned_));
    const Result<physics::ShapeRow> row = physics::compile_shape(shape);
    if (!row) return std::unexpected(row.error());
    if (Result<void> valid = validate_ref(ref); !valid) {
        return std::unexpected(Error{valid.error().code, "set_body_shape: " + valid.error().context});
    }
    Result<std::span<BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    if (((*bodies)[ref.slot].flags & physics::body_flags::active) == 0u) {
        return std::unexpected(missing("set_body_shape: body is spawned but not yet flushed (call step() or flush_structural() first)"));
    }
    const Result<std::span<std::byte>> bytes = arenas_.bytes(module_array_ids_[array]);
    if (!bytes) return std::unexpected(bytes.error());
    const std::size_t at = std::size_t{ref.slot} * sizeof(physics::ShapeRow);
    if (at + sizeof(physics::ShapeRow) > bytes->size()) return std::unexpected(internal("set_body_shape: the body's row is outside the shape array"));
    std::memcpy(bytes->data() + at, &*row, sizeof(physics::ShapeRow));
    mark_vulkan_dirty();
    return {};
}

Result<physics::ShapeRow> Simulation::body_shape_row(BodyRef ref) const {
    const uint32_t array = shape_array_index(schedule_);
    if (array == modules::kNoArray) {
        return std::unexpected(Error{Code::unavailable, "body_shape_row: this module set holds no 'rigid_contact' module"});
    }
    if (Result<void> valid = validate_ref(ref); !valid) {
        return std::unexpected(Error{valid.error().code, "body_shape_row: " + valid.error().context});
    }
    const Result<std::span<const std::byte>> bytes = std::as_const(arenas_).bytes(module_array_ids_[array]);
    if (!bytes) return std::unexpected(bytes.error());
    const std::size_t at = std::size_t{ref.slot} * sizeof(physics::ShapeRow);
    if (at + sizeof(physics::ShapeRow) > bytes->size()) return std::unexpected(internal("body_shape_row: the body's row is outside the shape array"));
    physics::ShapeRow row;
    std::memcpy(&row, bytes->data() + at, sizeof(physics::ShapeRow));
    return row;
}

// ---------------------------------------------------------------------------
// snapshot / restore
// ---------------------------------------------------------------------------

Result<SnapshotBlob> Simulation::snapshot() {
    if (Result<void> synced = sync_resident(); !synced) return std::unexpected(synced.error());
    return static_cast<const Simulation&>(*this).snapshot();
}

Result<SnapshotBlob> Simulation::snapshot() const {
    // Poisoned by a misused view (step()): the state is invalid, so no blob of
    // it may exist, and any blob a restore() reads is from before the fault.
    if (!poisoned_.empty()) {
        return std::unexpected(invalid(poisoned_));
    }
    // A stale device-resident array would put stale bytes in the blob (stage 7, Task C2): a const snapshot cannot sync.
    if (Result<void> current = check_resident_current("snapshot"); !current) {
        return std::unexpected(current.error());
    }
    if (!queue_.empty()) {
        return std::unexpected(invalid("snapshot: the structural queue is not empty; pending "
                                       "spawn/despawn ops are not part of the registry walk. Call "
                                       "step() or flush_structural() first."));
    }
    return save(arenas_, tick_, schedule_.identity, registry_identity());
}

// ---------------------------------------------------------------------------
// The pre-apply configuration cross-check (ticket M-1).
//
// RUNS BEFORE ANY ARENA BYTE IS WRITTEN, which is what keeps restore()
// all-or-nothing: it reads the blob and this object's own registered row, and
// writes nothing. On rejection the tree is untouched, and a digest taken before
// the failed call equals one taken after it (test_determinism.cpp pins exactly
// that).
//
// IT ONLY EVER ADDS A REJECTION, AND NEVER MASKS ONE. Every way this function
// can fail to find something to compare -- a schema that already disagrees, no
// such section, a wrong element size, no rows -- is a blob spade::restore() is
// about to reject anyway on schema grounds (the schema hash covers array names,
// element sizes and extents), so all of those FALL THROUGH deliberately rather
// than inventing an error of their own. That keeps the state layer's own, more
// precise diagnostics reachable instead of burying them under a config message,
// and it means the ONLY blob this function can reject is one that the state
// layer would have accepted.
//
// THE COMPARISON SOURCE IS THE LIVE REGISTERED ROW, not dt_ns_/substeps_. The
// row is the only home config_hash has -- Simulation does not retain the desc
// -- so taking two of the three values from one place and the third from
// another would be exactly the second source of truth WorldConfig's "NO seed
// MEMBER" note forbids. That the row still agrees with dt_ns_/substeps_ is an
// induction, not a hope: create() writes both from the same two arguments, and
// the only other write to the row is the restore this function has just proven
// carries identical values. The internal check below is that induction's
// tripwire -- if it ever fires, something wrote arena bytes behind Simulation's
// back (the registry-level spade::restore() overload takes a CONST registry and
// can be called on arenas().registry() by anyone), and continuing would compare
// a corrupted authority against a blob.
//
// THE TRIPWIRE REACHES TWO OF THE THREE FIELDS, AND THAT IS ALL IT CAN REACH.
// dt_ns and substeps have a second, independent copy in this object to be
// checked against; config_hash does not -- the row IS its only home, by design
// (there is no desc to recompute it from). So a bypass that corrupted ONLY
// config_hash is undetectable here, and the check would then compare a blob
// against a corrupted authority and reject a sound pairing. That is the
// residual cost of having one source of truth, stated rather than papered over:
// the alternative -- caching the hash in a member -- would trade an
// undetectable corruption for a second value that can silently disagree with
// the registered one on every restore.
// ---------------------------------------------------------------------------
Result<void> Simulation::check_replay_config(const SnapshotBlob& blob) const {
    const Result<std::span<const ReplayConfig>> live = arenas_.array(replay_config_id_);
    if (!live) return std::unexpected(live.error());
    if (live->empty()) {
        return std::unexpected(internal("restore: this simulation has no replay_config row"));
    }
    const ReplayConfig& mine = (*live)[0];

    if (mine.dt_ns != dt_ns_ || mine.substeps != substeps_) {
        return std::unexpected(internal(
            "restore: the registered replay_config row (dt_ns " + std::to_string(mine.dt_ns) + ", substeps " +
            std::to_string(mine.substeps) + ") disagrees with this simulation's step decomposition (dt_ns " +
            std::to_string(dt_ns_) + ", substeps " + std::to_string(substeps_) +
            "); arena bytes were written behind Simulation's back"));
    }

    // A SHAPE MISMATCH IS NOT THIS CHECK'S TO REPORT. A blob from a set with a
    // different capacity has a different schema hash AND a different
    // config_hash (capacities are folded into both), and of the two verdicts
    // the state layer's is the more specific one -- "array 'bodies': shape 2x5
    // in the blob, 2x4 in the registry" tells a caller what to fix; "you paired
    // the wrong blob" does not. So whenever the schema already disagrees, this
    // function stands down and lets spade::restore() speak. What is left is
    // exactly the case this check exists for and the schema hash is blind to:
    // SAME SHAPE, DIFFERENT PHYSICS.
    if (blob.schema_hash() != schema_hash(arenas_.registry())) {
        return {};
    }

    const Result<BlobSection> section = find_section(blob, kReplayConfigArray);
    if (!section) {
        // not_found (no such section) or io_error (the blob does not parse).
        // Both are spade::restore()'s to report, in its own words.
        return {};
    }
    if (section->elem_size != sizeof(ReplayConfig) || section->payload.size() < sizeof(ReplayConfig)) {
        return {};  // a shape spade::restore() will reject; see above.
    }

    // ---------------------------------------------------------------------
    // THE ACCEPT TEST IS THE WHOLE PAYLOAD, BYTE FOR BYTE -- not the three
    // named fields, and not row 0 alone.
    //
    // The three fields are 24 of the 32 bytes of ONE row, and restore() is
    // about to overwrite ALL of them, in every world. Accepting on a
    // field-wise comparison would mean restoring the remainder on trust: the
    // the reserved `_pad` lane today, a further field the day one is added, and
    // real, and every world's row above index 0. Comparing the bytes closes
    // all three at once and needs no maintenance when a field is added -- the
    // opposite of a comment promising that a future author will remember to
    // grow a loop here.
    //
    // The length equality is checked first rather than assumed from the schema
    // hash agreeing: a hash is never trusted for correctness in this tree
    // (state/snapshot.cpp's match_registry says so), and a length mismatch is a
    // shape fault that belongs to spade::restore().
    // ---------------------------------------------------------------------
    const std::span<const std::byte> mine_bytes = std::as_bytes(*live);
    if (section->payload.size() != mine_bytes.size()) {
        return {};  // a shape spade::restore() will reject; see above.
    }
    if (std::memcmp(section->payload.data(), mine_bytes.data(), mine_bytes.size()) == 0) {
        return {};
    }

    // Past here the payloads DIFFER and the blob is refused. Everything below
    // exists only to say WHY in the caller's terms, so it reads row 0's three
    // named fields -- the ones a caller can act on. memcpy, never a
    // reinterpret_cast: blob sections are tightly packed, so a payload can
    // start at any offset (state/snapshot.hpp).
    ReplayConfig theirs{};
    std::memcpy(&theirs, section->payload.data(), sizeof(ReplayConfig));

    std::string diverged;
    const auto note = [&diverged](const std::string& text) {
        if (!diverged.empty()) diverged += ", ";
        diverged += text;
    };
    if (theirs.dt_ns != mine.dt_ns) {
        note("dt_ns (blob " + std::to_string(theirs.dt_ns) + ", this simulation " + std::to_string(mine.dt_ns) + ")");
    }
    if (theirs.substeps != mine.substeps) {
        note("substeps (blob " + std::to_string(theirs.substeps) + ", this simulation " +
             std::to_string(mine.substeps) + ")");
    }
    if (theirs.config_hash != mine.config_hash) {
        note("config_hash (blob " + hex64(theirs.config_hash) + ", this simulation " + hex64(mine.config_hash) + ")");
    }
    // The bytes differ somewhere the three named fields do not reach: a
    // reserved lane, or a row above index 0. Refused all the same -- the whole
    // record is the identity -- but named honestly rather than reported as a
    // field divergence that a caller would go looking for and not find.
    if (diverged.empty()) {
        diverged = "the replay_config bytes differ outside (dt_ns, substeps, config_hash) -- a "
                   "reserved lane or a row above world 0";
    }

    // "COULD", not "would": for the one pairing whose only difference is the
    // per-world seeds, the replay would in fact be identical (seeds are
    // registered state and arrive with the blob) -- config_hash covers the
    // creating desc's seeds, so that pairing is refused fail-closed. The
    // diagnostic has to stay true of every case it prints on.
    //
    // THE ANCHOR, NAMED (L85 SP-2). A blob taken under another world anchor (or none) differs in config_hash, which folds the anchor,
    // AND in the row's anchor-identity lane; the hash cannot say what differs, so the lane names it. Only when both differ: a lane
    // that differs alone is a tampered blob and keeps the generic "reserved lane" text above.
    std::string anchor_detail;
    if (theirs.config_hash != mine.config_hash) {
        const std::size_t rows = std::min(live->size(), section->payload.size() / sizeof(ReplayConfig));
        for (std::size_t w = 0; w < rows && anchor_detail.empty(); ++w) {
            ReplayConfig row{};
            std::memcpy(&row, section->payload.data() + w * sizeof(ReplayConfig), sizeof(ReplayConfig));
            if (row.anchor_identity != (*live)[w].anchor_identity) {
                anchor_detail = "world " + std::to_string(w) + ": blob " + hex64(row.anchor_identity) + ", this simulation " +
                                hex64((*live)[w].anchor_identity) + "; 0 means no anchor, and the identity is a hash of the three coordinates";
            }
        }
    }
    const std::string head =
        anchor_detail.empty()
            ? std::string("restore: blob was produced under a different (dt_ns, substeps, config_hash)")
            : "restore: world anchor differs (" + anchor_detail + "); the blob was produced under a different (dt_ns, substeps, config_hash)";
    return std::unexpected(invalid(head + " -- restoring it here could replay different physics. Diverged: " + diverged));
}

Result<void> Simulation::restore(const SnapshotBlob& blob) {
    if (blob.world_count() != layout_.world_count) {
        return std::unexpected(Error{Code::schema_mismatch,
                                     "restore: blob describes " + std::to_string(blob.world_count()) +
                                         " worlds, this simulation has " +
                                         std::to_string(layout_.world_count)});
    }

    // BEFORE the restore, never after: see check_replay_config() above. This is
    // the only path from a Simulation into spade::restore(), so there is no
    // second door a blob could come through unchecked.
    // L2: a blob taken under another module set, module version or schedule
    // would replay different physics here. The identity rides in the snapshot
    // header (module-API plan Ruling 1), not in the digested replay_config row.
    if (blob.configuration_identity() != schedule_.identity) {
        return std::unexpected(invalid("restore: blob was taken under a different module set or schedule "
                                       "(identity " + hex64(blob.configuration_identity()) +
                                       ", this simulation runs " + hex64(schedule_.identity) +
                                       "); restoring it here could replay different physics"));
    }
    // Snapshot format v3: the model registry, in registration order (L2). The
    // rows a vehicle spawned carry its model's values; the registry is what a
    // later spawn, vehicle_state() or a viewer consults, so a blob is only
    // meaningful beside the registry it was taken under.
    //
    // L10/L11: the identity folds every non-empty configuration table too
    // (registry_identity()), so a blob restores only beside the same tables.
    // AN OLD BLOB -- taken before L10, whose identity folds the models alone --
    // is accepted when every body in it holds contact_set 0: no build before
    // L10 wrote another value (the lane was a zeroed pad), and a 0 lane is
    // the sphere, which replays as it always did. A non-zero lane beside the
    // old fold is no blob any build wrote, and is refused.
    if (const uint64_t registry = registry_identity(); blob.model_registry_identity() != registry) {
        const uint64_t models_only = vehicles::model_registry_identity(models_);
        const bool old_blob = blob.model_registry_identity() == models_only && [&blob] {
            const Result<BlobSection> bodies = find_section(blob, kBodiesArray);
            if (!bodies || bodies->elem_size != sizeof(BodyState)) return false;
            for (std::size_t at = offsetof(BodyState, contact_set); at + sizeof(uint32_t) <= bodies->payload.size();
                 at += sizeof(BodyState)) {
                uint32_t lane = 0;
                std::memcpy(&lane, bodies->payload.data() + at, sizeof lane);
                if (lane != 0) return false;
            }
            return true;
        }();
        if (!old_blob) {
            return std::unexpected(invalid(
                "restore: blob was taken under a different model registry or configuration tables (identity " +
                std::to_string(blob.model_registry_identity()) + ", this simulation's is " +
                std::to_string(registry) + ", its models alone " + std::to_string(models_only) +
                "); register the same models, in the same order, under the same module set, before restoring"));
        }
    }
    if (Result<void> config = check_replay_config(blob); !config) {
        return config;
    }

    // THE ArenaSet OVERLOAD, never the registry-level one: the latter leaves the
    // free lists describing the pre-restore population, which is a silent
    // divergence on the very next allocation (state/snapshot.hpp; test_snapshot
    // pins it). All-or-nothing, so nothing below runs on failure.
    if (Result<void> restored = spade::restore(arenas_, blob); !restored) {
        return restored;
    }

    // -----------------------------------------------------------------------
    // THE DEVICE MIRROR NOW DISAGREES WITH EVERY REGISTERED BYTE (S6 Task 6
    // review round 1, finding C1). This is the largest arena mutation in the
    // whole API -- spade::restore() above rewrote every registered array, its
    // map and its free list -- and it is not a structural-queue op, so
    // flush_structural() never sees it. Without this call, a restore followed
    // by a step() on the vulkan path would submit the STALE PRE-RESTORE state
    // to the device and then have the readback overwrite the freshly restored
    // arenas with the result: the restore would be silently discarded, and the
    // run would continue from a state the caller had explicitly replaced.
    //
    // Marked AFTER the restore succeeds, not before, and the ordering is a
    // deliberate match to this function's own all-or-nothing contract: a
    // REJECTED blob leaves the arenas untouched (every check runs before the
    // first byte is written), so it leaves the mirror valid too and must not
    // force a pointless re-upload. flush_structural() marks BEFORE applying
    // for the opposite reason -- apply_op() can fail partway, and a
    // partially-applied queue IS a mutation.
    // -----------------------------------------------------------------------
    mark_vulkan_dirty();
    if (vulkan_backend_ && has_resident_) resident_state_ = ResidentState::host_newer;

    tick_ = blob.tick();
    // The poses of a timeline that no longer exists: nothing has run on this one yet.
    stepped_since_start_ = false;
    previous_poses_valid_ = false;

    // Spec §4: "Restore = reverse + structural-queue flush." The queue describes
    // changes to a state that has just been replaced -- including reservations
    // of slots the restored free lists now consider free -- so it is discarded,
    // not replayed.
    queue_.clear();

    // Transient by construction (rebuilt from body positions every substep), but
    // cleared so a restore cannot be observed through leftover scratch.
    scratch_.entries.clear();
    scratch_.runs.clear();

    if (Result<void> views = rebuild_views(); !views) {
        return views;
    }
    // The state a misused view invalidated (step()) has been replaced by the
    // blob's, and a poisoned Simulation writes no blob, so the poison is
    // cleared -- by a successful restore only.
    poisoned_.clear();
    // What is DERIVED from the restored rows and the configuration is not in the blob: rebuilt now, before the next step
    // (stage 7, Task C3).
    return run_rebuilds();
}

// ---------------------------------------------------------------------------
// reseed
// ---------------------------------------------------------------------------
//
// See the doc comment in simulation.hpp for the full argument. What it
// re-derives is no longer a list here: it is every stream the module set
// declares (sim/module.hpp's SEEDED STREAMS), walked by derive_streams().
// ---------------------------------------------------------------------------

Result<void> Simulation::reseed(uint64_t scene_seed) {
    if (!queue_.empty()) {
        return std::unexpected(invalid("reseed: the structural queue is not empty; a pending op "
                                       "carries its own seeding, so the result would depend on how "
                                       "the two interleave. Call step() or flush_structural() "
                                       "first."));
    }

    // RESOLVE FIRST, WRITE SECOND, as the hand-written body did: every array
    // the walk touches is resolved before any seed is written, so a refusal
    // leaves every seed and every stream as it was.
    Result<std::span<WorldParams>> params = arenas_.array(world_params_id_);
    if (!params) return std::unexpected(params.error());
    for (const modules::CompiledStream& stream : schedule_.streams) {
        const ArrayIndex id = module_array_ids_[stream.array];
        if (const Result<std::span<std::byte>> bytes = arenas_.bytes(id); !bytes) {
            return std::unexpected(bytes.error());
        }
        if (const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(id); !map) {
            return std::unexpected(map.error());
        }
    }

    // Worlds in INDEX order; within a world, derive_streams() walks the
    // streams in declaration order and each array's rows in ascending slot
    // order. Nothing here depends on the iteration order (each write is a pure
    // function of the new world seed and the slot index), but the engine's
    // determinism posture is that an ordered walk is the only kind there is.
    // For the standard set the order is the hand-written body's: per world,
    // dryden, then the live IMU rows, then the live GNSS rows.
    for (uint32_t w = 0; w < layout_.world_count; ++w) {
        WorldParams& row = (*params)[w];

        // replicate()'s formula, verbatim (sim/world_set.cpp's replicate()).
        // Written field-wise into the registered row, which is the world's
        // sole rng authority -- there is no cached copy anywhere to keep in
        // step.
        row.seed = rng::splitmix64(scene_seed ^ rng::fnv1a64(kWorldSeedDomainTag) ^ uint64_t{w});

        // AFTER the seed write, exactly as create() does it. Every array was
        // resolved above, so this cannot fail part-way.
        if (Result<void> derived = derive_streams(w); !derived) return std::unexpected(derived.error());
    }

    // The device mirror is stale (S6 Task 6 review round 1, finding C1). Every
    // write above lands in a REGISTERED array -- WorldParams and every declared
    // stream's array are part of the walk the mirror uploads (a developer's
    // too: the mirror holds every module array, bound or not) -- and none of
    // them goes through the structural queue, so
    // nothing else would say so. Unmarked, a reseed on the vulkan path would
    // be a call that appeared to succeed and changed nothing about the run:
    // the next step() would submit the OLD seeds and the readback would put
    // them straight back into `arenas_`, erasing the reseed.
    //
    // It was already true when Task 6 wrote it, even though the two systems the
    // new seeds feed (Dryden gusts, IMU noise) were then REFUSED outright on
    // this backend: WorldParams::seed is uploaded and read back regardless of
    // whether any pass consumes it, so the erasure would have been observable
    // in a snapshot or a digest immediately. S6 Task 8 ports both systems, so
    // the mark is now load-bearing for the trajectory as well as for the bytes.
    mark_vulkan_dirty();

    return {};
}

Result<void> Simulation::set_world_wind(uint32_t world_index, glm::vec3 wind) {
    // RESOLVE AND CHECK FIRST, WRITE LAST, as reseed() does: a refusal leaves the row, the digest and the mirror as they were.
    if (world_index >= layout_.world_count) {
        return std::unexpected(invalid("set_world_wind: world_index " + std::to_string(world_index) +
                                       " is outside the set, which has " + std::to_string(layout_.world_count) + " world(s)"));
    }
    constexpr const char* kComponent[3] = {"wind.x", "wind.y", "wind.z"};
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(wind[i])) {
            return std::unexpected(invalid(std::string("set_world_wind: ") + kComponent[i] + " is not finite; a wind is a finite "
                                           "vector in m/s (world index " + std::to_string(world_index) + ")"));
        }
    }
    Result<std::span<WorldParams>> params = arenas_.array(world_params_id_);
    if (!params) return std::unexpected(params.error());
    (*params)[world_index].wind = wind;

    // The device mirror is stale for the same reason reseed()'s note gives: WorldParams is a registered array the mirror uploads
    // and reads back, so an unmarked write would be erased by the next step's readback.
    mark_vulkan_dirty();
    return {};
}

Result<void> Simulation::derive_streams(uint32_t world_index) {
    Result<std::span<WorldParams>> params = arenas_.array(world_params_id_);
    if (!params) return std::unexpected(params.error());
    const WorldParams& world = (*params)[world_index];
    for (const modules::CompiledStream& stream : schedule_.streams) {
        const modules::CompiledArray& array = schedule_.arrays[stream.array];
        const ArrayIndex id = module_array_ids_[stream.array];
        const Result<std::span<std::byte>> bytes = arenas_.bytes(id);
        if (!bytes) return std::unexpected(bytes.error());
        const Result<WorldRange> range = arenas_.range(id, world_index);
        if (!range) return std::unexpected(range.error());
        const std::size_t row_bytes = array.elem_size;
        const auto row = [&bytes, row_bytes](uint32_t slot) {
            return bytes->subspan(std::size_t{slot} * row_bytes, row_bytes);
        };

        if (array.extent == modules::Extent::per_world) {
            // The world's one row, always live (compile_schedule allows a
            // stream only here or in a slot-allocated array).
            stream.reseed(row(range->begin), world, 0);
            continue;
        }

        // LIVENESS COMES FROM THE SLOT->WORLD MAP, never from the row's
        // contents -- the same discipline free_rows_of() states and for the
        // same reason: a free row is zero-filled, and writing a fresh stream
        // into one would break the engine-wide "a freed slot reads as zeroes"
        // invariant and put non-zero bytes into every later snapshot of a slot
        // nothing owns. The slot handed over is WORLD-LOCAL, as init_row's is.
        const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(id);
        if (!map) return std::unexpected(map.error());
        for (uint32_t slot = range->begin; slot < range->begin + range->count; ++slot) {
            if ((*map)[slot] != world_index) continue;
            stream.reseed(row(slot), world, slot - range->begin);
        }
    }
    return {};
}

// ---------------------------------------------------------------------------
// inspection
// ---------------------------------------------------------------------------

Result<PublishedPoses> Simulation::published_poses() const {
    if (vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "published_poses: this Simulation runs on the Vulkan backend, where the poses live on the "
                                     "device; use compute::pose_view() (compute/vulkan/pose_view.hpp)"});
    }
    if (Result<void> current = check_resident_current("published_poses"); !current) return std::unexpected(current.error());
    const Result<std::span<const BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(bodies_id_);
    if (!map) return std::unexpected(map.error());
    PublishedPoses view;
    view.stepped = stepped_since_start_;
    view.tick = stepped_since_start_ ? tick_.value - 1u : tick_.value;
    view.current = *bodies;
    if (keep_previous_poses_ && previous_poses_valid_) view.previous = std::span<const BodyState>(previous_poses_);
    view.slot_to_world = *map;
    view.world_count = layout_.world_count;
    view.capacity_per_world = layout_.body_capacity;
    return view;
}

Result<void> Simulation::keep_previous_poses(bool keep) {
    if (vulkan_backend_) {
        return std::unexpected(Error{Code::unavailable,
                                     "keep_previous_poses: this Simulation runs on the Vulkan backend; the device keeps its own "
                                     "previous poses (BackendDesc::device_pose_view)"});
    }
    previous_poses_valid_ = false;
    keep_previous_poses_ = keep;
    if (!keep) {
        std::vector<BodyState>().swap(previous_poses_);
        return {};
    }
    const Result<std::span<const BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    previous_poses_.assign(bodies->size(), BodyState{});
    return {};
}

Result<std::span<const BodyState>> Simulation::world_bodies(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    return arenas_.world_slice(bodies_id_, world_index);
}

Result<FrameState> Simulation::vehicle_state(const VehicleRef& vehicle) const {
    const Result<const vehicles::ModelType*> found = model(vehicle.model);
    if (!found) return std::unexpected(found.error());
    const Result<const BodyState*> row = body(vehicle.body);
    if (!row) return std::unexpected(row.error());
    const FrameState state{(*row)->pos, (*row)->orient, (*row)->vel, (*row)->omega_body};
    return to_design_state(state, (*found)->design_to_principal, (*found)->com_offset);
}

Result<const BodyState*> Simulation::body(BodyRef ref) const {
    if (Result<void> valid = validate_ref(ref); !valid) {
        return std::unexpected(valid.error());
    }
    const Result<std::span<const BodyState>> bodies = arenas_.array(bodies_id_);
    if (!bodies) return std::unexpected(bodies.error());
    return &(*bodies)[ref.slot];
}

Result<uint32_t> Simulation::live_body_count(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    return arenas_.live_count(bodies_id_, world_index);
}

Result<uint32_t> Simulation::body_capacity(uint32_t world_index) const {
    if (world_index >= configs_.size()) {
        return std::unexpected(Error{Code::not_found, "world index " + std::to_string(world_index) +
                                                          " is out of range"});
    }
    return configs_[world_index].declared_body_capacity;
}

Result<BodyRef> Simulation::body_ref_at(uint32_t world_index, uint32_t local_slot) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    if (local_slot >= layout_.body_capacity) {
        return std::unexpected(invalid("body_ref_at: local slot is outside the world's partition"));
    }
    const uint32_t slot = world_index * layout_.body_capacity + local_slot;

    const Result<std::span<const uint32_t>> map = arenas_.slot_to_world(bodies_id_);
    if (!map) return std::unexpected(map.error());
    if ((*map)[slot] != world_index) {
        return std::unexpected(missing("body_ref_at: slot is not allocated"));
    }

    const Result<std::span<const uint32_t>> generations = arenas_.array(body_gen_id_);
    if (!generations) return std::unexpected(generations.error());
    const uint32_t generation = (*generations)[slot];

    // The slot->world map says "allocated", but an EVEN generation says the
    // release is already queued (see the parity note on BodyRef). Handing back a
    // ref here would re-mint exactly the reference despawn() just killed, and
    // every check in validate_ref() would pass it: a second despawn would queue
    // a second free of the same slot, an add_drag_element would attach an
    // element to a body that stops existing at the same boundary, and an
    // apply_wrench would be zeroed by free_slot's memset without a word.
    if ((generation & 1u) == 0u) {
        return std::unexpected(missing("body_ref_at: slot's despawn is already queued"));
    }
    return BodyRef{world_index, slot, generation};
}

Result<VehicleRef> Simulation::vehicle_ref_at(uint32_t world_index, uint32_t vehicle_ordinal) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());

    const Result<std::span<const uint32_t>> body_map = arenas_.slot_to_world(bodies_id_);
    if (!body_map) return std::unexpected(body_map.error());
    const Result<std::span<const uint32_t>> generations = arenas_.array(body_gen_id_);
    if (!generations) return std::unexpected(generations.error());
    const Result<std::span<const uint32_t>> rotor_map = arenas_.slot_to_world(rotors_id_);
    if (!rotor_map) return std::unexpected(rotor_map.error());
    const Result<std::span<const vehicles::RotorRow>> rotor_rows = arenas_.array(rotors_id_);
    if (!rotor_rows) return std::unexpected(rotor_rows.error());
    const Result<std::span<const uint32_t>> sensor_map = arenas_.slot_to_world(imu_id_);
    if (!sensor_map) return std::unexpected(sensor_map.error());
    const Result<std::span<const sensors::ImuSensorRow>> sensor_rows = arenas_.array(imu_id_);
    if (!sensor_rows) return std::unexpected(sensor_rows.error());

    const uint32_t element_begin = world_index * layout_.element_capacity;
    const uint32_t sensor_begin = world_index * layout_.sensor_capacity;

    uint32_t seen = 0;
    for (uint32_t local = 0; local < layout_.body_capacity; ++local) {
        const uint32_t body_slot = world_index * layout_.body_capacity + local;
        if ((*body_map)[body_slot] != world_index) continue;
        const uint32_t generation = (*generations)[body_slot];
        // Parity, exactly as body_ref_at applies it: an even generation means
        // the release is queued, so this vehicle is already dead and is not
        // counted. See the renumbering note in the header.
        if ((generation & 1u) == 0u) continue;

        // The rotor rows this body owns, in ascending slot order. A row's
        // body_slot is written at RESERVATION time (see spawn(vehicle)), so a
        // spawned-but-unflushed vehicle is discoverable here -- which mirrors
        // body_ref_at handing back a ref for a body whose init is still
        // queued, and leaves the "not yet flushed" verdict to the call the
        // caller then makes (set_rotor_commands reports it by name).
        VehicleRef ref;
        uint32_t rotor_count = 0;
        for (uint32_t i = 0; i < layout_.element_capacity; ++i) {
            const uint32_t slot = element_begin + i;
            if ((*rotor_map)[slot] != world_index) continue;
            if ((*rotor_rows)[slot].body_slot != local) continue;
            if (rotor_count >= vehicles::kMaxModelRotors) {
                return std::unexpected(internal(
                    "vehicle_ref_at: body owns more rotors than a model type may declare"));
            }
            ref.rotor_slots[rotor_count] = slot;
            ++rotor_count;
        }
        // No rotors, no vehicle. See the header: a rotor row naming this body
        // is the only evidence in the STATE that it was manufactured from a
        // model type.
        if (rotor_count == 0) continue;
        if (seen != vehicle_ordinal) {
            ++seen;
            continue;
        }

        uint32_t imu_count = 0;
        for (uint32_t i = 0; i < layout_.sensor_capacity; ++i) {
            const uint32_t slot = sensor_begin + i;
            if ((*sensor_map)[slot] != world_index) continue;
            if ((*sensor_rows)[slot].body_slot != local) continue;
            if (imu_count >= vehicles::kMaxModelImuMounts) {
                return std::unexpected(internal(
                    "vehicle_ref_at: body owns more IMU sensors than a model type may declare"));
            }
            ref.imu_sensors[imu_count] = ImuSensorRef{world_index, slot};
            ++imu_count;
        }

        ref.body = BodyRef{world_index, body_slot, generation};
        // ref.model stays null -- there is no ModelTypeId anywhere in the
        // state to read it back from. See the header.
        ref.rotor_count = rotor_count;
        ref.imu_count = imu_count;
        return ref;
    }

    return std::unexpected(missing("vehicle_ref_at: world " + std::to_string(world_index) +
                                   " holds fewer than " + std::to_string(vehicle_ordinal + 1) +
                                   " live vehicles"));
}

// ---------------------------------------------------------------------------
// sensors
// ---------------------------------------------------------------------------

Result<void> Simulation::validate_gnss_ref(GnssSensorRef ref) const {
    return validate_sensor_ref(arenas_, gnss_id_, layout_, ref.world_index, ref.slot,
                               "gnss sensor");
}

Result<GnssPoll> Simulation::poll_gnss(GnssSensorRef ref, sensors::SampleIndex since_index,
                                       std::span<sensors::GnssFix> out) const {
    if (Result<void> valid = validate_gnss_ref(ref); !valid) {
        return std::unexpected(valid.error());
    }
    return poll_sensor(arenas_, gnss_id_, gnss_ring_id_, ref.slot, since_index, out, "poll_gnss");
}

Result<GnssPoll> Simulation::poll_gnss_geodetic(GnssSensorRef ref, sensors::SampleIndex since_index,
                                                std::span<sensors::GnssFix> out, std::span<geo::Geodetic> geodetic) const {
    if (Result<void> valid = validate_gnss_ref(ref); !valid) {
        return std::unexpected(valid.error());
    }
    if (ref.world_index >= geo_frames_.size() || !geo_frames_[ref.world_index]) {
        return std::unexpected(Error{Code::unavailable, "poll_gnss_geodetic: world " + std::to_string(ref.world_index) +
                                                            " has no anchor (WorldDesc::anchor), so its fixes have no coordinates; use poll_gnss"});
    }
    if (geodetic.size() < out.size()) {
        return std::unexpected(invalid("poll_gnss_geodetic: geodetic holds " + std::to_string(geodetic.size()) + " elements and out holds " +
                                       std::to_string(out.size()) + "; it needs at least as many"));
    }
    Result<GnssPoll> poll = poll_sensor(arenas_, gnss_id_, gnss_ring_id_, ref.slot, since_index, out, "poll_gnss");
    if (!poll) {
        return poll;
    }
    // THE SAME STORED POSITION, widened to double: nothing is drawn, nothing is written back (REQ-G19, REQ-G01b).
    const geo::LocalFrame& frame = *geo_frames_[ref.world_index];
    for (std::size_t i = 0; i < poll->samples.size(); ++i) {
        const glm::vec3& p = poll->samples[i].position;
        geodetic[i] = geo::world_to_geodetic(frame, glm::dvec3(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z)));
    }
    return poll;
}

Result<std::optional<geo::Geodetic>> Simulation::world_anchor(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    return anchors_[world_index];
}

Result<const sensors::GnssSensorRow*> Simulation::gnss_sensor(GnssSensorRef ref) const {
    if (Result<void> valid = validate_gnss_ref(ref); !valid) {
        return std::unexpected(valid.error());
    }
    return sensor_row(arenas_, gnss_id_, ref.slot);
}

Result<uint32_t> Simulation::live_gnss_sensor_count(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    return arenas_.live_count(gnss_id_, world_index);
}

Result<void> Simulation::validate_imu_ref(ImuSensorRef ref) const {
    return validate_sensor_ref(arenas_, imu_id_, layout_, ref.world_index, ref.slot, "imu sensor");
}

Result<ImuPoll> Simulation::poll_imu(ImuSensorRef ref, sensors::SampleIndex since_index,
                                     std::span<sensors::ImuSample> out) const {
    if (Result<void> valid = validate_imu_ref(ref); !valid) {
        return std::unexpected(valid.error());
    }
    return poll_sensor(arenas_, imu_id_, imu_ring_id_, ref.slot, since_index, out, "poll_imu");
}

Result<const sensors::ImuSensorRow*> Simulation::imu_sensor(ImuSensorRef ref) const {
    if (Result<void> valid = validate_imu_ref(ref); !valid) {
        return std::unexpected(valid.error());
    }
    return sensor_row(arenas_, imu_id_, ref.slot);
}

Result<uint32_t> Simulation::live_imu_sensor_count(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    return arenas_.live_count(imu_id_, world_index);
}

// ---------------------------------------------------------------------------
// rotors
// ---------------------------------------------------------------------------

Result<const vehicles::RotorRow*> Simulation::rotor(const VehicleRef& ref, uint32_t index) const {
    if (Result<void> valid = validate_ref(ref.body); !valid) {
        return std::unexpected(valid.error());
    }
    if (index >= ref.rotor_count) {
        return std::unexpected(invalid("rotor: index " + std::to_string(index) +
                                       " is at or above the vehicle's rotor count (" +
                                       std::to_string(ref.rotor_count) + ")"));
    }
    const Result<std::span<const vehicles::RotorRow>> rows = arenas_.array(rotors_id_);
    if (!rows) return std::unexpected(rows.error());
    const uint32_t slot = ref.rotor_slots[index];
    if (slot >= rows->size()) {
        return std::unexpected(internal("rotor: slot is outside the array"));
    }
    if ((*rows)[slot].enabled == 0u) {
        return std::unexpected(missing("rotor: the vehicle is spawned but not yet flushed "
                                       "(call step() or flush_structural() first)"));
    }
    return &(*rows)[slot];
}

Result<uint32_t> Simulation::live_rotor_count(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    return arenas_.live_count(rotors_id_, world_index);
}

Result<const WorldParams*> Simulation::world_params(uint32_t world_index) const {
    const Result<uint32_t> world = checked_world(world_index);
    if (!world) return std::unexpected(world.error());
    const Result<std::span<const WorldParams>> params = arenas_.array(world_params_id_);
    if (!params) return std::unexpected(params.error());
    return &(*params)[world_index];
}

Result<MediumSample> Simulation::sample_medium(uint32_t world_index, glm::vec3 pos) const {
    const Result<const WorldParams*> params = world_params(world_index);
    if (!params) return std::unexpected(params.error());
    // REGIONS (stage 7 D2): inside a placed region the highest priority's provider answers (create() refused equal-priority
    // overlaps, so there is one). On the CPU its host function; on Vulkan there is no device region row, so the call refuses
    // naming the region. Outside every region the answer is today's, below.
    const modules::CompiledRegion* inside = nullptr;
    for (const WorldConfig::PlacedRegion& placed : configs_[world_index].regions) {
        if (pos.x < placed.lo.x || pos.x > placed.hi.x || pos.y < placed.lo.y || pos.y > placed.hi.y || pos.z < placed.lo.z ||
            pos.z > placed.hi.z) {
            continue;
        }
        const modules::CompiledRegion& candidate = schedule_.regions[placed.region];
        if (inside == nullptr || candidate.priority > inside->priority) inside = &candidate;
    }
    if (inside != nullptr) {
        if (vulkan_backend_) {
            return std::unexpected(Error{Code::unavailable, "sample_medium: the point lies in region '" + inside->name + "' (module '" +
                                                                inside->module + "'), whose provider runs on the host; the "
                                                                "vulkan backend has no device row for a region"});
        }
        return inside->sample(pos);
    }
    const Result<std::span<const DrydenState>> dryden = arenas_.array(dryden_id_);
    if (!dryden) return std::unexpected(dryden.error());
    // Paired by the same world index rebuild_views() uses, so this is the
    // expression dryden.sample writes into this world's wind field.
    const DrydenMedium medium((*dryden)[world_index], configs_[world_index].turbulence);
    return medium.sample(**params, pos);
}

Result<std::vector<float>> Simulation::field_samples(uint32_t world_index) const {
    if (world_index >= layout_.world_count) {
        return std::unexpected(invalid("field_samples: world " + std::to_string(world_index) +
                                       " is outside a set of " + std::to_string(layout_.world_count)));
    }
    if (vulkan_backend_) {
        // The device rows hold the built-in prefix only (no developer field
        // can run on Vulkan: its provider has no recipe), one FieldSampleRow
        // per world. A diagnostic read: one device->host copy.
        const std::size_t bytes = vulkan_backend_->field_samples_byte_size();
        std::vector<physics::FieldSampleRow> rows(bytes / sizeof(physics::FieldSampleRow));
        if (Result<void> read = vulkan_backend_->read_field_samples(
                std::span<std::byte>(reinterpret_cast<std::byte*>(rows.data()), bytes));
            !read) {
            return std::unexpected(read.error());
        }
        std::vector<float> out(physics::kFieldBuiltinFloats);
        std::memcpy(out.data(), &rows[world_index], sizeof(physics::FieldSampleRow));
        return out;
    }
    const std::size_t stride = schedule_.field_stride;
    const auto begin = field_rows_.begin() + static_cast<std::ptrdiff_t>(world_index * stride);
    return std::vector<float>(begin, begin + static_cast<std::ptrdiff_t>(stride));
}

}  // namespace spade
