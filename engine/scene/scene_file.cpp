#include "scene/scene_file.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cstddef>
#include <exception>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <glm/common.hpp>
#include <yaml-cpp/yaml.h>

#include "core/rng.hpp"
#include "core/validate.hpp"
#include "physics/airflow/fluid_step.hpp"  // check_grid
#include "physics/forces.hpp"              // drag_mode
#include "scene/detail/asset_block.hpp"
#include "scene/detail/model_block.hpp"
#include "scene/group_generators.hpp"
#include "physics/rigid_contact.hpp"
#include "world/detail/yaml_text.hpp"
#include "world/mesh.hpp"
#include "world/mesh_file.hpp"
#include "world/mesh_ref.hpp"
#include "world/world_file.hpp"

namespace spade::scene {
namespace {

// The text primitives and the world file's SDF and material encodings are
// world/detail/yaml_text.hpp's, shared with the world file: one encoding of
// an SDF program or a material, wherever it appears.
using yaml_text::append_sdf_nodes;
using yaml_text::append_sdf_transforms;
using yaml_text::at;
using yaml_text::dec;
using yaml_text::double_field;
using yaml_text::field;
using yaml_text::float_field;
using yaml_text::float_list;
using yaml_text::format_double;
using yaml_text::format_float;
using yaml_text::has;
using yaml_text::mark_of;
using yaml_text::material_flow;
using yaml_text::parse_double;
using yaml_text::parse_float;
using yaml_text::parse_uint;
using yaml_text::path_text;
using yaml_text::quat_field;
using yaml_text::quote_yaml;
using yaml_text::scalar;
using yaml_text::string_field;
using yaml_text::uint_field;
using yaml_text::vec3_field;

[[nodiscard]] Error invalid(std::string context) {
    return Error{Code::invalid_argument, std::move(context)};
}

// The first scene version that carries a model's parts (CORE-7), the first
// that carries a mesh part's `shape: {mesh: {file, hash}}` (CORE-6), the
// first that carries a model's `propulsion` chain (N5a), the first that
// carries the scene's `airflow` regions (N5b), and the first that carries a
// model's `collision` shape (L82).
constexpr uint32_t kPartsVersion = 2;
constexpr uint32_t kMeshPartsVersion = 3;
constexpr uint32_t kPropulsionVersion = 4;
constexpr uint32_t kAirflowVersion = 5;
constexpr uint32_t kCollisionVersion = 6;
constexpr uint32_t kGroupsVersion = 7;     // groups, views, an asset's layer, source, source_hash and source_pose (A2)
constexpr uint32_t kMaterialsVersion = 8;  // a material's pattern and pbr (realistic materials)
static_assert(kSceneFileOldestVersion < kPartsVersion && kPartsVersion < kMeshPartsVersion &&
                  kMeshPartsVersion < kPropulsionVersion && kPropulsionVersion < kAirflowVersion &&
                  kAirflowVersion < kCollisionVersion && kCollisionVersion < kGroupsVersion && kGroupsVersion < kMaterialsVersion &&
                  kMaterialsVersion <= kSceneFileVersion,
              "this build reads the versions that carry parts, mesh parts, chains, airflow regions and shapes");

// The schema a diagnostic blames: the file's OWN declared version wherever
// the reader has one, because a key set is version-gated (a model's `parts`),
// so "unknown in the current version" would blame the wrong one (the world
// file's check_map note has the case that taught it).
[[nodiscard]] std::string schema(uint32_t version) {
    return "scene schema v" + dec(version);
}

[[nodiscard]] Result<void> check_map(const YAML::Node& node, std::string_view what,
                                     std::initializer_list<std::string_view> allowed, std::string_view schema) {
    return yaml_text::check_map(node, what, allowed, schema);
}

// The world file's unit-quaternion test (validate_world_desc): 1e-3 on the
// squared length, so a value that went through text at 9 digits still passes,
// and nothing is re-normalized (that would move a loaded value's last bit).
[[nodiscard]] bool unit(const glm::quat& q) {
    const float q2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    return glm::abs(q2 - 1.0f) <= 1e-3f;
}

// Drag modes by NAME, the scenario reader's spelling; index into this table IS
// the physics::drag_mode value.
constexpr std::string_view kDragModeNames[] = {"quadratic", "componentwise"};
static_assert(physics::drag_mode::quadratic == 0 && physics::drag_mode::componentwise == 1,
              "kDragModeNames is indexed by physics::drag_mode");

// A part's attachment and surface kind by NAME; index into each table IS the
// enumerator's value.
constexpr std::string_view kPartAttachNames[] = {"body", "rotor"};
static_assert(static_cast<uint32_t>(vehicles::PartAttach::body) == 0 &&
                  static_cast<uint32_t>(vehicles::PartAttach::rotor) == 1,
              "kPartAttachNames is indexed by PartAttach");
constexpr std::string_view kPartSurfaceNames[] = {"wall", "porous"};
static_assert(static_cast<uint32_t>(vehicles::PartSurface::Kind::wall) == 0 &&
                  static_cast<uint32_t>(vehicles::PartSurface::Kind::porous) == 1,
              "kPartSurfaceNames is indexed by PartSurface::Kind");

// An airflow region's kind, its coupling and its faces by NAME; index into
// each table IS the enumerator's value (the faces': physics::airflow::Side).
constexpr std::string_view kAirflowKindNames[] = {"follow", "fixed"};
static_assert(static_cast<uint32_t>(AirflowKind::follow) == 0 && static_cast<uint32_t>(AirflowKind::fixed) == 1,
              "kAirflowKindNames is indexed by AirflowKind");
constexpr std::string_view kAirflowCouplingNames[] = {"one_way", "two_way"};
static_assert(static_cast<uint32_t>(AirflowCoupling::one_way) == 0 &&
                  static_cast<uint32_t>(AirflowCoupling::two_way) == 1,
              "kAirflowCouplingNames is indexed by AirflowCoupling");
constexpr std::string_view kAirflowFaceKeys[] = {"x_minus", "x_plus", "y_minus", "y_plus", "z_minus", "z_plus"};
static_assert(physics::airflow::kXMinus == 0 && physics::airflow::kXPlus == 1 && physics::airflow::kYMinus == 2 &&
                  physics::airflow::kYPlus == 3 && physics::airflow::kZMinus == 4 && physics::airflow::kZPlus == 5,
              "kAirflowFaceKeys is indexed by physics::airflow::Side");

// The version a scene is written as: the oldest that carries everything in it
// (scene_file.hpp, property 3). Every model is looked at: a chain on the last
// model makes the scene version 4 however early a mesh part appears, a
// region makes it version 5 whatever its models hold, and a shape on any
// model makes it version 6.
[[nodiscard]] bool has_v7_asset_keys(const SceneAsset& a) {
    return a.layer.has_value() || !a.source.empty() || !a.source_hash.empty() || a.source_pose.has_value();
}

// A group, a view, or any asset (top-level or a member) with a v7 key makes the scene version 7, whatever else it holds.
[[nodiscard]] bool uses_groups_version(const SceneDesc& scene) {
    if (!scene.groups.empty() || !scene.views.empty()) return true;
    for (const SceneAsset& a : scene.assets) {
        if (has_v7_asset_keys(a)) return true;
    }
    return false;
}

// A material with a pattern or a pbr makes the scene version 8, whatever else it holds.
[[nodiscard]] bool uses_material_keys(const SceneDesc& scene) {
    for (const MaterialDesc& m : scene.materials) {
        if (m.pattern || m.pbr) return true;
    }
    return false;
}

[[nodiscard]] uint32_t written_version(const SceneDesc& scene) {
    if (uses_material_keys(scene)) return kMaterialsVersion;
    if (uses_groups_version(scene)) return kGroupsVersion;
    for (const vehicles::ModelType& m : scene.models) {
        if (m.shape) return kCollisionVersion;
    }
    if (!scene.airflow.empty()) return kAirflowVersion;
    uint32_t version = kSceneFileOldestVersion;
    for (const vehicles::ModelType& m : scene.models) {
        if (m.propulsion) return kPropulsionVersion;
        for (const vehicles::PartDesc& p : m.parts) {
            version = std::max(version, p.mesh ? kMeshPartsVersion : kPartsVersion);
        }
    }
    return version;
}

}  // namespace

// The model block's helpers and the block itself (detail/model_block.hpp) are
// defined in this file, outside the anonymous namespace, where they sit:
// shared with the model file (scene/model_file.cpp).
std::string detail::relative_path_problem(std::string_view file, std::string_view kind) {
    if (file.find('\\') != std::string_view::npos) return "must use forward slashes";
    if (file.front() == '/' || file.find(':') != std::string_view::npos) {
        return "must be relative to the " + std::string(kind) + " file";
    }
    return {};
}

namespace {

// ===========================================================================
// Emission
// ===========================================================================

// The header's first two lines are the rule and "-- schema version N.", the
// version written; the rest follows.
constexpr std::string_view kHeaderRule =
    "# =============================================================================\n";
constexpr std::string_view kFileHeader = R"YAML(#
# WHAT THIS IS: a world reference plus the objects placed in it -- materials,
# vehicle models, static assets, and vehicles with their start states.
# spade::scene::compose() turns it into one runnable world.
#
# GENERATED by spade::scene::scene_to_yaml(). Hand editing is supported: every
# field is validated on load, and re-saving normalizes the file back to this
# canonical form (fixed key order, fixed float spelling, these comments).
#
# UNITS are SI -- metres, kilograms, seconds, radians -- in a right-handed,
# Y-up frame. FLOATS carry 9 significant digits, so every value survives a
# load and a save bit for bit. Quaternions are [w, x, y, z].
#
# NAMES, NEVER INDICES: a visual and a collider's nodes name their materials.
# Names are unique within materials, within models, and across assets and
# vehicles together.
# =============================================================================
)YAML";

[[nodiscard]] std::string vec3_list(const glm::vec3& v) {
    return float_list({v.x, v.y, v.z});
}

[[nodiscard]] std::string quat_list(const glm::quat& q) {
    return float_list({q.w, q.x, q.y, q.z});
}

// "0x" and 16 lowercase hex digits, as the scenario files write digests.
[[nodiscard]] std::string pose_flow(const SdfPose& p) {
    return "{position: " + vec3_list(p.position) + ", orientation: " + quat_list(p.rotation) + ", scale: " + format_float(p.scale) + "}";
}

[[nodiscard]] std::string hex64(uint64_t value) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out = "0x";
    for (int shift = 60; shift >= 0; shift -= 4) {
        out += kHex[(value >> shift) & 0xfu];
    }
    return out;
}

// An SDF program's `transforms` and `nodes` keys at `indent`, each list's
// items two spaces deeper: the world file's encoding, shared by an asset's
// collider and a part's shape.
void emit_sdf_lists(std::string& out, const SdfProgram& program, const std::string& indent) {
    const std::string items = indent + "  ";
    if (program.transforms.empty()) {
        out += indent + "transforms: []\n";
    } else {
        out += indent + "transforms:\n";
        append_sdf_transforms(out, program.transforms, items);
    }
    if (program.nodes.empty()) {
        out += indent + "nodes: []\n";
    } else {
        out += indent + "nodes:\n";
        append_sdf_nodes(out, program.nodes, items);
    }
}

// One part, in PartDesc's field order. The shape is `{sdf: {transforms,
// nodes}}`, the world file's encoding with no node_materials (render data,
// which validate_scene() has already refused on a part), or, for a mesh part
// (version 3), `{mesh: {file, hash}}`: the sidecar's path and the mesh's
// content hash, never the mesh.
// `indent` is the model's (emit_model), so the part's list item sits two
// spaces deeper and its keys four.
void emit_part(std::string& out, const vehicles::PartDesc& p, const std::string& indent) {
    out += indent + "  - name: " + quote_yaml(p.name) + "\n";
    out += indent + "    role: " + quote_yaml(p.role) + "\n";
    out += indent + "    attach: " + quote_yaml(kPartAttachNames[static_cast<uint32_t>(p.attach)]) + "\n";
    out += indent + "    rotor: " + dec(p.rotor) + "\n";
    out += indent + "    mount: {position: " + vec3_list(p.mount_pos) + ", orientation: " +
           quat_list(p.mount_orient) + "}\n";
    out += indent + "    surface: {kind: " +
           quote_yaml(kPartSurfaceNames[static_cast<uint32_t>(p.surface.kind)]) +
           ", inv_permeability: " + format_float(p.surface.inv_permeability) +
           ", inertial_coeff: " + format_float(p.surface.inertial_coeff) + "}\n";
    out += indent + "    min_feature: " + format_float(p.min_feature) + "\n";
    out += indent + "    shape:\n";
    if (p.mesh) {
        out += indent + "      mesh: {file: " + quote_yaml(p.mesh_file) +
               ", hash: " + quote_yaml(hex64(p.mesh->content_hash())) + "}\n";
        return;
    }
    out += indent + "      sdf:\n";
    emit_sdf_lists(out, p.shape, indent + "        ");
}

// A model's `collision` (L82), physics::ShapeDesc by its own names: `kind`, then the keys the kind uses, then the optional ones. A
// sphere or capsule has a `radius`; a box or hull a `skin`. `friction` and `restitution` are written only when the shape sets
// them (a negative value is "this world's"), `rest_speed` and `iterations` only when not 0 (the default). Floats are format_float's.
constexpr std::string_view kShapeKindNames[] = {"", "sphere", "capsule", "box", "hull"};
static_assert(static_cast<uint32_t>(physics::ShapeKind::sphere) == 1 && static_cast<uint32_t>(physics::ShapeKind::capsule) == 2 &&
                  static_cast<uint32_t>(physics::ShapeKind::box) == 3 && static_cast<uint32_t>(physics::ShapeKind::hull) == 4,
              "kShapeKindNames is indexed by physics::ShapeKind");

void emit_collision(std::string& out, const physics::ShapeDesc& d, const std::string& indent) {
    out += indent + "kind: " + quote_yaml(kShapeKindNames[static_cast<uint32_t>(d.kind)]) + "\n";
    switch (d.kind) {
        case physics::ShapeKind::sphere:
            out += indent + "radius: " + format_float(d.radius) + "\n";
            break;
        case physics::ShapeKind::capsule:
            out += indent + "radius: " + format_float(d.radius) + "\n";
            out += indent + "a: " + vec3_list(d.a) + "\n";
            out += indent + "b: " + vec3_list(d.b) + "\n";
            break;
        case physics::ShapeKind::box:
            out += indent + "skin: " + format_float(d.radius) + "\n";
            out += indent + "half_extents: " + vec3_list(d.half_extents) + "\n";
            break;
        case physics::ShapeKind::hull: {
            out += indent + "skin: " + format_float(d.radius) + "\n";
            out += indent + "points: [";
            for (std::size_t i = 0; i < d.points.size(); ++i) {
                if (i != 0) out += ", ";
                out += vec3_list(d.points[i]);
            }
            out += "]\n";
            break;
        }
        case physics::ShapeKind::none:
            break;
    }
    if (d.friction >= 0.0f) out += indent + "friction: " + format_float(d.friction) + "\n";
    if (d.restitution >= 0.0f) out += indent + "restitution: " + format_float(d.restitution) + "\n";
    if (d.rest_speed != 0.0f) out += indent + "rest_speed: " + format_float(d.rest_speed) + "\n";
    if (d.iterations != 0) out += indent + "iterations: " + dec(d.iterations) + "\n";
}

}  // namespace

void detail::emit_model(std::string& out, const vehicles::ModelType& m, std::string_view lead,
                        std::string_view indent) {
    const std::string in(indent);
    out += std::string(lead) + "name: " + quote_yaml(m.name) + "\n";
    out += in + "version: " + dec(m.version) + "\n";
    out += in + "param_schema_id: " + dec(m.param_schema_id) + "\n";
    out += in + "visual_ref: " + quote_yaml(m.visual_ref) + "\n";
    out += in + "design_to_principal: " + quat_list(m.design_to_principal) + "\n";
    out += in + "com_offset: " + vec3_list(m.com_offset) + "\n";
    out += in + "body: {mass: " + format_float(m.body.mass) +
           ", inertia_diag: " + vec3_list(m.body.inertia_diag) + "}\n";
    out += in + "proxy_radius: " + format_float(m.proxy_radius) + "\n";

    if (m.rotors.empty()) {
        out += in + "rotors: []\n";
    } else {
        out += in + "rotors:\n";
        for (const vehicles::RotorDesc& r : m.rotors) {
            out += in + "  - {local_pos: " + vec3_list(r.local_pos) +
                   ", local_orient: " + quat_list(r.local_orient) +
                   ", spin_dir: " + format_float(r.spin_dir) + ", tau: " + format_float(r.tau) +
                   (r.tau_down != 0.0f ? ", tau_down: " + format_float(r.tau_down) : std::string()) +
                   ", radius: " + format_float(r.radius) +
                   ", thrust_coeff: " + format_float(r.thrust_coeff) +
                   ", torque_coeff: " + format_float(r.torque_coeff) + "}\n";
        }
    }

    if (m.drag_bodies.empty()) {
        out += in + "drag_bodies: []\n";
    } else {
        out += in + "drag_bodies:\n";
        for (const vehicles::DragBodyDesc& d : m.drag_bodies) {
            out += in + "  - {mode: " + quote_yaml(kDragModeNames[d.mode]) +
                   ", area: " + format_float(d.area) + ", coeffs: " + vec3_list(d.coeffs) +
                   ", local_pos: " + vec3_list(d.local_pos) +
                   ", local_orient: " + quat_list(d.local_orient) + "}\n";
        }
    }

    if (m.imu_mounts.empty()) {
        out += in + "imu_mounts: []\n";
    } else {
        out += in + "imu_mounts:\n";
        for (const vehicles::ImuMountDesc& i : m.imu_mounts) {
            out += in + "  - {mount_pos: " + vec3_list(i.mount_pos) +
                   ", mount_orient: " + quat_list(i.mount_orient) +
                   ", rate_divider: " + dec(i.rate_divider) + ", sigma_a: " + format_float(i.sigma_a) +
                   ", sigma_g: " + format_float(i.sigma_g) + ", sigma_ba: " + format_float(i.sigma_ba) +
                   ", sigma_bg: " + format_float(i.sigma_bg) + "}\n";
        }
    }

    // Parts (version 2, CORE-7): written only when there are any, so a model
    // without them is the text it always was. No `parts: []`.
    if (!m.parts.empty()) {
        out += in + "parts:\n";
        for (const vehicles::PartDesc& p : m.parts) {
            emit_part(out, p, in);
        }
    }

    // The propulsion chain (version 4, N5a), the model's last key, as it is
    // ModelType's last member: written only when set, so a model without one
    // is the text it always was. Its keys sit two spaces deeper.
    if (m.propulsion) {
        out += in + "propulsion:\n";
        detail::emit_propulsion(out, *m.propulsion, in + "  ");
    }

    // The contact shape (version 6, L82), the model's last key, as ModelType::shape is its last member: written only
    // when set, so a model without one is the text it always was.
    if (m.shape) {
        out += in + "collision:\n";
        emit_collision(out, *m.shape, in + "  ");
    }
}

void detail::emit_propulsion(std::string& out, const vehicles::PropulsionChain& c, std::string_view indent) {
    const std::string in(indent);
    const auto number = [&](const char* key, double value) { out += in + key + ": " + format_double(value) + "\n"; };
    const auto count = [&](const char* key, uint32_t value) { out += in + key + ": " + dec(value) + "\n"; };
    // Motor and ESC.
    number("kv", c.kv);
    number("resistance", c.resistance);
    number("no_load_current", c.no_load_current);
    number("current_min", c.current_min);
    number("current_max", c.current_max);
    number("esc_current_total_max", c.esc_current_total_max);
    number("pole_pairs", c.pole_pairs);
    number("inductance", c.inductance);
    // Propeller.
    number("diameter", c.diameter);
    const std::string table = in + "  ";
    out += in + "table:\n";
    out += table + "j_min: " + format_float(c.table.j_min) + "\n";
    out += table + "j_max: " + format_float(c.table.j_max) + "\n";
    out += table + "ct: " + float_list(c.table.ct) + "\n";
    out += table + "cq: " + float_list(c.table.cq) + "\n";
    // Battery.
    count("cells_series", c.cells_series);
    count("cells_parallel", c.cells_parallel);
    number("cell_resistance", c.cell_resistance);
    number("cell_cutoff_voltage", c.cell_cutoff_voltage);
    number("pack_polarization_resistance", c.pack_polarization_resistance);
    number("pack_current_max", c.pack_current_max);
    out += in + "ocv_table: " + float_list(c.ocv_table) + "\n";
    // The bus.
    count("motors_on_bus", c.motors_on_bus);
}

// The asset block (detail/asset_block.hpp), shared with the object file
// (scene/object_file.cpp).
void detail::emit_asset(std::string& out, const SceneAsset& a, std::string_view lead, std::string_view indent) {
    const std::string in(indent);
    out += std::string(lead) + "name: " + quote_yaml(a.name) + "\n";
    out += in + "pose: {position: " + vec3_list(a.pose.position) +
           ", orientation: " + quat_list(a.pose.rotation) +
           ", scale: " + format_float(a.pose.scale) + "}\n";

    // The world file's SDF encoding, nested; its node_materials by name.
    out += in + "collider:\n";
    out += in + "  sdf:\n";
    emit_sdf_lists(out, a.collider, in + "    ");
    out += in + "    node_materials: [";
    for (std::size_t i = 0; i < a.collider_materials.size(); ++i) {
        if (i != 0) out += ", ";
        out += quote_yaml(a.collider_materials[i]);
    }
    out += "]\n";

    out += in + "visual: {mesh_ref: " + quote_yaml(a.visual.mesh_ref) +
           ", material: " + quote_yaml(a.visual.material) + "}\n";

    // Scene v7's keys, each only when set (an object file never sets one).
    if (a.layer) out += in + "layer: " + dec(*a.layer) + "\n";
    if (!a.source.empty()) out += in + "source: " + quote_yaml(a.source) + "\n";
    if (!a.source_hash.empty()) out += in + "source_hash: " + quote_yaml(a.source_hash) + "\n";
    if (a.source_pose) out += in + "source_pose: " + pose_flow(*a.source_pose) + "\n";
}

namespace {

void emit_vehicle(std::string& out, const SceneVehicle& v) {
    out += "  - name: " + quote_yaml(v.name) + "\n";
    out += "    model: " + quote_yaml(v.model) + "\n";
    out += "    start: {position: " + vec3_list(v.start.pos) +
           ", orientation: " + quat_list(v.start.orient) + ", velocity: " + vec3_list(v.start.vel) +
           ", omega_body: " + vec3_list(v.start.omega_body) +
           ", rotor_omega: " + format_float(v.start.rotor_omega) + "}\n";
}

// A table's name for an enumerator, or its number when it is none of them
// (region_identity() names regions the validator has not seen).
template <std::size_t N, class E>
[[nodiscard]] std::string name_of(const std::string_view (&names)[N], E value) {
    const auto i = static_cast<uint32_t>(value);
    return i < N ? std::string(names[i]) : dec(i);
}

[[nodiscard]] std::string face_text(const physics::airflow::DomainBc& bc, std::size_t side) {
    switch (bc.face[side]) {
        case physics::airflow::FaceBc::open: return "open";
        case physics::airflow::FaceBc::periodic: return "periodic";
        case physics::airflow::FaceBc::wall: return "{wall: " + vec3_list(bc.wall_velocity[side]) + "}";
    }
    return dec(static_cast<uint32_t>(bc.face[side]));
}

// One region item (scene_file.hpp, AN AIRFLOW REGION'S TEXT). A follow
// region's faces are not written: they are open, from its flight.
void emit_region(std::string& out, const SceneAirflowRegion& r) {
    const bool fixed = r.kind == AirflowKind::fixed;
    out += "  - name: " + quote_yaml(r.name) + "\n";
    out += "    kind: " + name_of(kAirflowKindNames, r.kind) + "\n";
    if (fixed) {
        out += "    min_corner: " + vec3_list(r.min_corner) + "\n";
    } else {
        out += "    follows: " + quote_yaml(r.follows) + "\n";
    }
    out += "    cells: [" + dec(r.cells.nx) + ", " + dec(r.cells.ny) + ", " + dec(r.cells.nz) + "]\n";
    out += "    dx: " + format_float(r.cells.dx) + "\n";
    if (fixed) {
        out += "    faces: {";
        for (std::size_t s = 0; s < 6; ++s) {
            if (s > 0) out += ", ";
            out += std::string(kAirflowFaceKeys[s]) + ": " + face_text(r.faces, s);
        }
        out += "}\n";
    }
    out += "    wind: " + vec3_list(r.faces.ambient) + "\n";
    out += "    fluid: {density: " + format_float(r.density) +
           ", kinematic_viscosity: " + format_float(r.kinematic_viscosity) + "}\n";
    out += "    coupling: " + name_of(kAirflowCouplingNames, r.coupling) + "\n";
    if (!fixed && r.floor) out += "    floor: {height: " + format_float(*r.floor) + "}\n";
}

void emit_group(std::string& out, const SceneGroup& g) {
    out += "  - name: " + quote_yaml(g.name) + "\n";
    if (!g.source.empty()) out += "    source: " + quote_yaml(g.source) + "\n";
    if (!g.source_hash.empty()) out += "    source_hash: " + quote_yaml(g.source_hash) + "\n";
    out += "    pose: " + pose_flow(g.pose) + "\n";
    if (g.generator) {
        out += "    generator: {name: " + quote_yaml(g.generator->name) + ", params: {";
        for (std::size_t i = 0; i < g.generator->params.size(); ++i) {
            if (i != 0) out += ", ";
            out += g.generator->params[i].first + ": " + format_double(g.generator->params[i].second);
        }
        out += "}}\n";
    }
    out += "    members:\n";
    for (const SceneAsset& m : g.members) {
        detail::emit_asset(out, m, "      - ", "        ");
    }
    if (!g.spawns.empty()) {
        out += "    spawns:\n";
        for (const SceneSpawn& sp : g.spawns) {
            out += "      - {name: " + quote_yaml(sp.name) + ", pose: " + pose_flow(sp.pose) + "}\n";
        }
    }
}

void emit_view(std::string& out, const SceneView& v) {
    out += "  - name: " + quote_yaml(v.name) + "\n";
    out += "    pose: {position: " + vec3_list(v.pose.position) + ", orientation: " + quat_list(v.pose.rotation) + "}\n";
    out += "    fov_y: " + format_float(v.fov_y) + "\n";
    if (v.follow) {
        out += "    follow: {vehicle: " + quote_yaml(v.follow->vehicle) + ", offset: {position: " + vec3_list(v.follow->offset.position) +
               ", orientation: " + quat_list(v.follow->offset.rotation) + "}}\n";
    }
}

[[nodiscard]] std::string emit(const SceneDesc& scene) {
    const uint32_t version = written_version(scene);
    std::string out;
    out.reserve(4096);
    out += kHeaderRule;
    out += "# Spade scene file -- schema version " + dec(version) + ".\n";
    out += kFileHeader;

    out += "\nscene_version: " + dec(version);
    out += "\nname: " + quote_yaml(scene.name) + "\n";

    out +=
        "\n"
        "# The world this scene is placed in: a path relative to this file, and\n"
        "# FNV-1a 64 of the world file's canonical text of that world. Another\n"
        "# world is refused.\n"
        "world:\n";
    out += "  file: " + quote_yaml(scene.world.file) + "\n";
    out += "  hash: " + quote_yaml(hex64(scene.world.hash)) + "\n";

    out +=
        "\n"
        "# Appended after the world's material palette. A name the world already\n"
        "# uses is refused.\n";
    if (scene.materials.empty()) {
        out += "materials: []\n";
    } else {
        out += "materials:\n";
        for (const MaterialDesc& m : scene.materials) {
            out += "  - " + material_flow(m) + "\n";
        }
    }

    out +=
        "\n"
        "# Vehicle models, registered in this order. `design_to_principal` turns the\n"
        "# design frame into the principal-axis body frame; `com_offset` is the\n"
        "# centre of mass from the design origin, in the design frame. Rotor, drag\n"
        "# and IMU mounts are in the body frame.\n";
    if (version >= kPartsVersion) {
        out +=
            "# Parts (scene version 2): a part's mount is in the body frame, or, on a\n"
            "# rotor, in that rotor's hub frame at azimuth 0. Its shape is the world\n"
            "# file's SDF encoding, in the part's own frame.\n";
    }
    if (version >= kMeshPartsVersion) {
        out +=
            "# A mesh part (scene version 3) names its .spmesh sidecar: a path\n"
            "# relative to this file, and FNV-1a 64 of the mesh's content. Another\n"
            "# mesh is refused.\n";
    }
    if (version >= kPropulsionVersion) {
        out +=
            "# A model's last key, `propulsion` (scene version 4), is its propulsion\n"
            "# chain, as a model file writes it: every field of\n"
            "# vehicles::PropulsionChain by its own name, kv in rad/(s V).\n";
    }
    if (version >= kCollisionVersion) {
        out +=
            "# A model's `collision` (scene version 6), after `propulsion`, is its contact shape: `kind` (sphere,\n"
            "# capsule, box or hull), then its `radius` (sphere, capsule) or `skin` (box, hull), its `a` and `b`\n"
            "# (capsule), `half_extents` (box) or `points` (hull, at most 16), in the body's principal frame; then, when\n"
            "# not the default, `friction` and `restitution` (absent: the world's), `rest_speed` and `iterations`.\n";
    }
    if (scene.models.empty()) {
        out += "models: []\n";
    } else {
        out += "models:\n";
        for (const vehicles::ModelType& m : scene.models) {
            detail::emit_model(out, m, "  - ", "    ");
        }
    }

    out +=
        "\n"
        "# Static scenery, in scene order. `collider.sdf` is the world file's SDF\n"
        "# encoding in the asset's frame, with node_materials by name; no nodes means\n"
        "# no collision. An empty visual means none.\n";
    if (scene.assets.empty()) {
        out += "assets: []\n";
    } else {
        out += "assets:\n";
        for (const SceneAsset& a : scene.assets) {
            detail::emit_asset(out, a, "  - ", "    ");
        }
    }

    if (!scene.groups.empty()) {
        out +=
            "\n"
            "# Groups (scene version 7), in scene order, joined after the assets above. A group owns its\n"
            "# members: each is an asset block whose `pose` is RELATIVE to the group's. `source_pose` marks a\n"
            "# member moved since it was placed; `generator` names the starter that made the group and its\n"
            "# parameters. Its start points (`spawns`) are relative too.\n"
            "groups:\n";
        for (const SceneGroup& g : scene.groups) {
            emit_group(out, g);
        }
    }

    out +=
        "\n"
        "# Vehicles, in scene order. A start is in its model's design frame.\n";
    if (scene.vehicles.empty()) {
        out += "vehicles: []\n";
    } else {
        out += "vehicles:\n";
        for (const SceneVehicle& v : scene.vehicles) {
            emit_vehicle(out, v);
        }
    }

    if (!scene.airflow.empty()) {
        out +=
            "\n"
            "# Airflow regions (scene version 5): world-aligned boxes of cubic cells\n"
            "# in which the airflow runs one way. A follow region holds the vehicle it\n"
            "# follows and takes its faces from its flight; a fixed region states its\n"
            "# minimum corner and its six faces. Wind and wall velocities in m/s.\n"
            "airflow:\n";
        for (const SceneAirflowRegion& r : scene.airflow) {
            emit_region(out, r);
        }
    }

    if (!scene.views.empty()) {
        out +=
            "\n"
            "# Saved cameras (scene version 7): a pose, a vertical field of view in radians, and optionally the\n"
            "# vehicle it follows, with an offset in that vehicle's design frame. Compose does not read them.\n"
            "views:\n";
        for (const SceneView& v : scene.views) {
            emit_view(out, v);
        }
    }

    out +=
        "\n"
        "# Slots reserved for objects that appear at runtime, added to the world's\n"
        "# capacities when the scene is composed.\n";
    out += "spare: {bodies: " + dec(scene.spare.bodies) +
           ", force_elements: " + dec(scene.spare.force_elements) +
           ", sensors: " + dec(scene.spare.sensors) + ", contacts: " + dec(scene.spare.contacts) +
           "}\n";
    return out;
}

// ===========================================================================
// Parsing
// ===========================================================================

[[nodiscard]] Result<YAML::Node> sequence_field(const YAML::Node& map, const char* key,
                                                std::string_view what) {
    Result<YAML::Node> node = field(map, key, what);
    if (!node) return std::unexpected(node.error());
    if (!node->IsSequence()) {
        return std::unexpected(at(*node, std::string(what) + "." + key + " must be a sequence"));
    }
    return node;
}

[[nodiscard]] Result<YAML::Node> map_field(const YAML::Node& map, const char* key, std::string_view what,
                                           std::initializer_list<std::string_view> allowed, std::string_view schema) {
    Result<YAML::Node> node = field(map, key, what);
    if (!node) return std::unexpected(node.error());
    if (Result<void> r = check_map(*node, std::string(what) + "." + key, allowed, schema); !r) {
        return std::unexpected(r.error());
    }
    return node;
}

// A pose block `key: {position, orientation, scale}` of `map`, the asset block's own reading.
[[nodiscard]] Result<SdfPose> parse_pose_at(const YAML::Node& map, const char* key, const std::string& what, std::string_view schema) {
    const std::string pose_what = what + "." + key;
    const Result<YAML::Node> pose = map_field(map, key, what, {"position", "orientation", "scale"}, schema);
    if (!pose) return std::unexpected(pose.error());
    const Result<glm::vec3> position = vec3_field(*pose, "position", pose_what);
    if (!position) return std::unexpected(position.error());
    const Result<glm::quat> orientation = quat_field(*pose, "orientation", pose_what);
    if (!orientation) return std::unexpected(orientation.error());
    const Result<float> scale = float_field(*pose, "scale", pose_what);
    if (!scale) return std::unexpected(scale.error());
    SdfPose out;
    out.position = *position;
    out.rotation = *orientation;
    out.scale = *scale;
    return out;
}

// A view's pose: position and orientation only.
[[nodiscard]] Result<SdfPose> parse_pose_no_scale(const YAML::Node& map, const char* key, const std::string& what, std::string_view schema) {
    const std::string pose_what = what + "." + key;
    const Result<YAML::Node> pose = map_field(map, key, what, {"position", "orientation"}, schema);
    if (!pose) return std::unexpected(pose.error());
    const Result<glm::vec3> position = vec3_field(*pose, "position", pose_what);
    if (!position) return std::unexpected(position.error());
    const Result<glm::quat> orientation = quat_field(*pose, "orientation", pose_what);
    if (!orientation) return std::unexpected(orientation.error());
    SdfPose out;
    out.position = *position;
    out.rotation = *orientation;
    return out;
}

[[nodiscard]] Result<uint64_t> parse_hash(const YAML::Node& node, std::string_view what) {
    const Result<std::string> text = scalar(node, what);
    if (!text) return std::unexpected(text.error());
    const std::string_view body(*text);
    const auto refuse = [&] {
        return std::unexpected(
            at(node, std::string(what) + ": '" + *text + "' must be \"0x\" followed by 16 hex digits"));
    };
    if (body.size() != 18 || body[0] != '0' || body[1] != 'x') return refuse();
    uint64_t value = 0;
    const std::from_chars_result r = std::from_chars(body.data() + 2, body.data() + body.size(), value, 16);
    if (r.ec != std::errc{} || r.ptr != body.data() + body.size()) return refuse();
    return value;
}

// One of `names` by name, at `map[key]`: the index is the enumerator's value.
template <std::size_t N>
[[nodiscard]] Result<uint32_t> named_field(const YAML::Node& map, const char* key, const std::string& what,
                                           const std::string_view (&names)[N], std::string_view kind) {
    const Result<YAML::Node> node = field(map, key, what);
    if (!node) return std::unexpected(node.error());
    const std::string where = what + "." + key;
    const Result<std::string> name = scalar(*node, where);
    if (!name) return std::unexpected(name.error());
    const std::string_view* found = std::find(std::begin(names), std::end(names), std::string_view(*name));
    if (found != std::end(names)) return static_cast<uint32_t>(found - std::begin(names));
    std::string expected;
    for (std::size_t i = 0; i < N; ++i) {
        expected += (i == 0) ? "" : (i + 1 == N) ? " or " : ", ";
        expected += names[i];
    }
    return std::unexpected(
        at(*node, where + ": unknown " + std::string(kind) + " '" + *name + "' (expected " + expected + ")"));
}

[[nodiscard]] Result<vehicles::RotorDesc> parse_rotor(const YAML::Node& node, const std::string& what,
                                                      std::string_view schema) {
    if (Result<void> r = check_map(node, what,
                                   {"local_pos", "local_orient", "spin_dir", "tau", "tau_down", "radius",
                                    "thrust_coeff", "torque_coeff"},
                                   schema);
        !r) {
        return std::unexpected(r.error());
    }
    vehicles::RotorDesc out{};
    const Result<glm::vec3> local_pos = vec3_field(node, "local_pos", what);
    if (!local_pos) return std::unexpected(local_pos.error());
    const Result<glm::quat> local_orient = quat_field(node, "local_orient", what);
    if (!local_orient) return std::unexpected(local_orient.error());
    const Result<float> spin_dir = float_field(node, "spin_dir", what);
    if (!spin_dir) return std::unexpected(spin_dir.error());
    const Result<float> tau = float_field(node, "tau", what);
    if (!tau) return std::unexpected(tau.error());
    // tau_down is optional, as the writer omits it when 0 (= tau).
    float tau_down = 0.0f;
    if (has(node, "tau_down")) {
        const Result<float> parsed = float_field(node, "tau_down", what);
        if (!parsed) return std::unexpected(parsed.error());
        tau_down = *parsed;
    }
    const Result<float> radius = float_field(node, "radius", what);
    if (!radius) return std::unexpected(radius.error());
    const Result<float> thrust_coeff = float_field(node, "thrust_coeff", what);
    if (!thrust_coeff) return std::unexpected(thrust_coeff.error());
    const Result<float> torque_coeff = float_field(node, "torque_coeff", what);
    if (!torque_coeff) return std::unexpected(torque_coeff.error());
    out.local_pos = *local_pos;
    out.local_orient = *local_orient;
    out.spin_dir = *spin_dir;
    out.tau = *tau;
    out.tau_down = tau_down;
    out.radius = *radius;
    out.thrust_coeff = *thrust_coeff;
    out.torque_coeff = *torque_coeff;
    return out;
}

[[nodiscard]] Result<vehicles::DragBodyDesc> parse_drag_body(const YAML::Node& node, const std::string& what,
                                                             std::string_view schema) {
    if (Result<void> r = check_map(node, what, {"mode", "area", "coeffs", "local_pos", "local_orient"}, schema); !r) {
        return std::unexpected(r.error());
    }
    vehicles::DragBodyDesc out{};
    const Result<YAML::Node> mode_node = field(node, "mode", what);
    if (!mode_node) return std::unexpected(mode_node.error());
    const Result<std::string> mode = scalar(*mode_node, what + ".mode");
    if (!mode) return std::unexpected(mode.error());
    const std::string_view* found =
        std::find(std::begin(kDragModeNames), std::end(kDragModeNames), std::string_view(*mode));
    if (found == std::end(kDragModeNames)) {
        return std::unexpected(at(*mode_node, what + ".mode: unknown drag mode '" + *mode +
                                                  "' (expected quadratic or componentwise)"));
    }
    out.mode = static_cast<uint32_t>(found - std::begin(kDragModeNames));
    const Result<float> area = float_field(node, "area", what);
    if (!area) return std::unexpected(area.error());
    const Result<glm::vec3> coeffs = vec3_field(node, "coeffs", what);
    if (!coeffs) return std::unexpected(coeffs.error());
    const Result<glm::vec3> local_pos = vec3_field(node, "local_pos", what);
    if (!local_pos) return std::unexpected(local_pos.error());
    const Result<glm::quat> local_orient = quat_field(node, "local_orient", what);
    if (!local_orient) return std::unexpected(local_orient.error());
    out.area = *area;
    out.coeffs = *coeffs;
    out.local_pos = *local_pos;
    out.local_orient = *local_orient;
    return out;
}

[[nodiscard]] Result<vehicles::ImuMountDesc> parse_imu_mount(const YAML::Node& node, const std::string& what,
                                                             std::string_view schema) {
    if (Result<void> r = check_map(node, what,
                                   {"mount_pos", "mount_orient", "rate_divider", "sigma_a", "sigma_g",
                                    "sigma_ba", "sigma_bg"},
                                   schema);
        !r) {
        return std::unexpected(r.error());
    }
    vehicles::ImuMountDesc out{};
    const Result<glm::vec3> mount_pos = vec3_field(node, "mount_pos", what);
    if (!mount_pos) return std::unexpected(mount_pos.error());
    const Result<glm::quat> mount_orient = quat_field(node, "mount_orient", what);
    if (!mount_orient) return std::unexpected(mount_orient.error());
    const Result<uint32_t> rate_divider = uint_field<uint32_t>(node, "rate_divider", what);
    if (!rate_divider) return std::unexpected(rate_divider.error());
    const Result<float> sigma_a = float_field(node, "sigma_a", what);
    if (!sigma_a) return std::unexpected(sigma_a.error());
    const Result<float> sigma_g = float_field(node, "sigma_g", what);
    if (!sigma_g) return std::unexpected(sigma_g.error());
    const Result<float> sigma_ba = float_field(node, "sigma_ba", what);
    if (!sigma_ba) return std::unexpected(sigma_ba.error());
    const Result<float> sigma_bg = float_field(node, "sigma_bg", what);
    if (!sigma_bg) return std::unexpected(sigma_bg.error());
    out.mount_pos = *mount_pos;
    out.mount_orient = *mount_orient;
    out.rate_divider = *rate_divider;
    out.sigma_a = *sigma_a;
    out.sigma_g = *sigma_g;
    out.sigma_ba = *sigma_ba;
    out.sigma_bg = *sigma_bg;
    return out;
}

// An SDF program's `transforms` and `nodes` lists, in the mapping `sdf` (whose
// keys the caller has checked): the world file's encoding, shared by an
// asset's collider and a part's shape.
[[nodiscard]] Result<SdfProgram> parse_sdf_lists(const YAML::Node& sdf, const std::string& sdf_what,
                                                 std::string_view schema) {
    SdfProgram out{};
    const Result<YAML::Node> transforms = sequence_field(sdf, "transforms", sdf_what);
    if (!transforms) return std::unexpected(transforms.error());
    for (std::size_t i = 0; i < transforms->size(); ++i) {
        const Result<SdfTransform> t =
            yaml_text::parse_sdf_transform((*transforms)[i], sdf_what + ".transforms[" + dec(i) + "]", schema);
        if (!t) return std::unexpected(t.error());
        out.transforms.push_back(*t);
    }
    const Result<YAML::Node> nodes = sequence_field(sdf, "nodes", sdf_what);
    if (!nodes) return std::unexpected(nodes.error());
    for (std::size_t i = 0; i < nodes->size(); ++i) {
        const Result<SdfNode> n = yaml_text::parse_sdf_node((*nodes)[i], sdf_what + ".nodes[" + dec(i) + "]", schema);
        if (!n) return std::unexpected(n.error());
        out.nodes.push_back(*n);
    }
    return out;
}

// A mesh part's geometry, as its shape names it.
struct PartMesh {
    std::shared_ptr<const TriangleMesh> mesh{};
    std::string file{};
};

// A mesh part's shape (version 3, CORE-6): `shape.mesh` is {file, hash}, the
// sidecar's path relative to the <kind> file and the mesh's content hash
// (SCN-001's form). The sidecar is read from base_dir / file, against the
// hash, by load_mesh_file(), whose refusals keep their own code and message,
// after the dotted path and with the line. Nothing here repairs a mesh.
[[nodiscard]] Result<PartMesh> parse_part_mesh(const YAML::Node& shape, const std::string& shape_what,
                                               std::string_view schema, std::string_view kind,
                                               const std::filesystem::path& base_dir) {
    const std::string what = shape_what + ".mesh";
    const Result<YAML::Node> node = map_field(shape, "mesh", shape_what, {"file", "hash"}, schema);
    if (!node) return std::unexpected(node.error());
    const Result<YAML::Node> file_node = field(*node, "file", what);
    if (!file_node) return std::unexpected(file_node.error());
    const Result<std::string> file = scalar(*file_node, what + ".file");
    if (!file) return std::unexpected(file.error());
    if (file->empty()) {
        return std::unexpected(at(*file_node, what + ".file must name the mesh's sidecar"));
    }
    if (const std::string problem = detail::relative_path_problem(*file, kind); !problem.empty()) {
        return std::unexpected(at(*file_node, what + ".file '" + *file + "' " + problem));
    }
    const Result<YAML::Node> hash_node = field(*node, "hash", what);
    if (!hash_node) return std::unexpected(hash_node.error());
    const Result<uint64_t> hash = parse_hash(*hash_node, what + ".hash");
    if (!hash) return std::unexpected(hash.error());

    if (base_dir.empty()) {
        const std::string k(kind);
        return std::unexpected(at(*node, what + ": a sidecar's path is relative to the " + k +
                                             " file, and this text came with no directory: read a " + k +
                                             " with mesh parts with load_" + k +
                                             "_file, or give a base directory"));
    }
    std::filesystem::path sidecar;
    try {
        // The file is UTF-8 text; path(std::string) would read it in the
        // ANSI code page on Windows.
        std::u8string utf8;
        utf8.reserve(file->size());
        for (const char c : *file) utf8.push_back(static_cast<char8_t>(c));
        sidecar = base_dir / std::filesystem::path(utf8);
    } catch (const std::exception& e) {
        return std::unexpected(
            at(*file_node, what + ".file '" + *file + "' is not a path this platform can open: " + e.what()));
    }
    Result<LoadedMesh> loaded = load_mesh_file(sidecar, *hash);
    if (!loaded) {
        return std::unexpected(Error{loaded.error().code, what + ": " + loaded.error().context + mark_of(*node)});
    }
    return PartMesh{std::move(loaded->mesh), *file};
}

// One part (version 2, CORE-7). Only the text's shape is checked here; the
// part's rules are ModelType::issues()'s, which validate_scene() runs (TD-9).
// `reads_mesh`: the key set is version 3 or later, so a shape may be a mesh.
[[nodiscard]] Result<vehicles::PartDesc> parse_part(const YAML::Node& node, const std::string& what,
                                                    std::string_view schema, bool reads_mesh,
                                                    std::string_view file_kind,
                                                    const std::filesystem::path& base_dir) {
    if (Result<void> r = check_map(node, what,
                                   {"name", "role", "attach", "rotor", "mount", "surface", "min_feature", "shape"},
                                   schema);
        !r) {
        return std::unexpected(r.error());
    }
    vehicles::PartDesc out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    const Result<std::string> role = string_field(node, "role", what);
    if (!role) return std::unexpected(role.error());
    const Result<uint32_t> attach = named_field(node, "attach", what, kPartAttachNames, "part attachment");
    if (!attach) return std::unexpected(attach.error());
    const Result<uint32_t> rotor = uint_field<uint32_t>(node, "rotor", what);
    if (!rotor) return std::unexpected(rotor.error());

    const std::string mount_what = what + ".mount";
    const Result<YAML::Node> mount = map_field(node, "mount", what, {"position", "orientation"}, schema);
    if (!mount) return std::unexpected(mount.error());
    const Result<glm::vec3> position = vec3_field(*mount, "position", mount_what);
    if (!position) return std::unexpected(position.error());
    const Result<glm::quat> orientation = quat_field(*mount, "orientation", mount_what);
    if (!orientation) return std::unexpected(orientation.error());

    const std::string surface_what = what + ".surface";
    const Result<YAML::Node> surface =
        map_field(node, "surface", what, {"kind", "inv_permeability", "inertial_coeff"}, schema);
    if (!surface) return std::unexpected(surface.error());
    const Result<uint32_t> kind = named_field(*surface, "kind", surface_what, kPartSurfaceNames, "part surface");
    if (!kind) return std::unexpected(kind.error());
    const Result<float> inv_permeability = float_field(*surface, "inv_permeability", surface_what);
    if (!inv_permeability) return std::unexpected(inv_permeability.error());
    const Result<float> inertial_coeff = float_field(*surface, "inertial_coeff", surface_what);
    if (!inertial_coeff) return std::unexpected(inertial_coeff.error());

    const Result<float> min_feature = float_field(node, "min_feature", what);
    if (!min_feature) return std::unexpected(min_feature.error());

    // shape: {sdf: {transforms, nodes}} -- no node_materials, which is render
    // data a part never carries, so it is an unknown key here -- or, from
    // version 3, {mesh: {file, hash}}: exactly one of the two. A version-2
    // file's key set stays as it was, so `mesh` there is an unknown key.
    const std::string shape_what = what + ".shape";
    const Result<YAML::Node> shape = reads_mesh ? map_field(node, "shape", what, {"sdf", "mesh"}, schema)
                                                : map_field(node, "shape", what, {"sdf"}, schema);
    if (!shape) return std::unexpected(shape.error());
    SdfProgram program{};
    PartMesh mesh{};
    if (reads_mesh && has(*shape, "sdf") == has(*shape, "mesh")) {
        return std::unexpected(at(*shape, shape_what + ": exactly one of sdf and mesh, and " +
                                              (has(*shape, "sdf") ? "both are given" : "neither is given")));
    }
    if (reads_mesh && has(*shape, "mesh")) {
        Result<PartMesh> m = parse_part_mesh(*shape, shape_what, schema, file_kind, base_dir);
        if (!m) return std::unexpected(m.error());
        mesh = std::move(*m);
    } else {
        const Result<YAML::Node> sdf = map_field(*shape, "sdf", shape_what, {"transforms", "nodes"}, schema);
        if (!sdf) return std::unexpected(sdf.error());
        Result<SdfProgram> parsed = parse_sdf_lists(*sdf, shape_what + ".sdf", schema);
        if (!parsed) return std::unexpected(parsed.error());
        program = std::move(*parsed);
    }

    out.name = *name;
    out.role = *role;
    out.attach = static_cast<vehicles::PartAttach>(*attach);
    out.rotor = *rotor;
    out.mount_pos = *position;
    out.mount_orient = *orientation;
    out.shape = std::move(program);
    out.mesh = std::move(mesh.mesh);
    out.mesh_file = std::move(mesh.file);
    out.surface.kind = static_cast<vehicles::PartSurface::Kind>(*kind);
    out.surface.inv_permeability = *inv_permeability;
    out.surface.inertial_coeff = *inertial_coeff;
    out.min_feature = *min_feature;
    return out;
}

// A list of floats of any length, at `map[key]`: a propulsion chain's tables.
[[nodiscard]] Result<std::vector<float>> float_sequence(const YAML::Node& map, const char* key,
                                                        const std::string& what) {
    const Result<YAML::Node> node = sequence_field(map, key, what);
    if (!node) return std::unexpected(node.error());
    const std::string where = what + "." + key;
    std::vector<float> out;
    out.reserve(node->size());
    for (std::size_t i = 0; i < node->size(); ++i) {
        const Result<float> value = parse_float((*node)[i], where + "[" + dec(i) + "]");
        if (!value) return std::unexpected(value.error());
        out.push_back(*value);
    }
    return out;
}

// A model's `collision` (version 6, L82). The keys a kind uses are required; `friction`, `restitution`, `rest_speed` and `iterations` are
// optional (absent: the world's, the world's, 0, 0). A key another kind owns is unknown here, blamed as an unknown key is. The shape
// is then compiled as set_body_shape() compiles it, so a description the engine refuses is refused here, by that text, at the line.
[[nodiscard]] Result<physics::ShapeDesc> parse_collision(const YAML::Node& node, const std::string& what, std::string_view schema) {
    if (Result<void> r = check_map(node, what,
                                   {"kind", "radius", "skin", "a", "b", "half_extents", "points", "friction", "restitution",
                                    "rest_speed", "iterations"},
                                   schema);
        !r) {
        return std::unexpected(r.error());
    }
    const Result<YAML::Node> kind_node = field(node, "kind", what);
    if (!kind_node) return std::unexpected(kind_node.error());
    const Result<std::string> kind_text = scalar(*kind_node, what + ".kind");
    if (!kind_text) return std::unexpected(kind_text.error());
    uint32_t kind = 0;
    for (uint32_t k = 1; k < std::size(kShapeKindNames); ++k) {
        if (kShapeKindNames[k] == *kind_text) kind = k;
    }
    if (kind == 0) {
        return std::unexpected(at(*kind_node, what + ".kind: unknown shape kind '" + *kind_text +
                                                  "' (expected sphere, capsule, box or hull)"));
    }
    const auto shape_kind = static_cast<physics::ShapeKind>(kind);

    // The keys this kind uses, besides `kind` and the four optional ones.
    const auto owns = [&](std::string_view key) {
        switch (shape_kind) {
            case physics::ShapeKind::sphere: return key == "radius";
            case physics::ShapeKind::capsule: return key == "radius" || key == "a" || key == "b";
            case physics::ShapeKind::box: return key == "skin" || key == "half_extents";
            case physics::ShapeKind::hull: return key == "skin" || key == "points";
            case physics::ShapeKind::none: return false;
        }
        return false;
    };
    for (YAML::const_iterator it = node.begin(); it != node.end(); ++it) {
        const std::string key = it->first.Scalar();
        const bool optional = key == "kind" || key == "friction" || key == "restitution" || key == "rest_speed" ||
                              key == "iterations";
        if (!optional && !owns(key)) {
            return std::unexpected(at(it->first, "unknown key '" + key + "' in " + what + " -- " + std::string(schema) +
                                                     " does not define it"));
        }
    }

    physics::ShapeDesc out{};
    out.kind = shape_kind;
    if (shape_kind == physics::ShapeKind::sphere || shape_kind == physics::ShapeKind::capsule) {
        const Result<float> radius = float_field(node, "radius", what);
        if (!radius) return std::unexpected(radius.error());
        out.radius = *radius;
    } else {
        const Result<float> skin = float_field(node, "skin", what);
        if (!skin) return std::unexpected(skin.error());
        out.radius = *skin;
    }
    if (shape_kind == physics::ShapeKind::capsule) {
        const Result<glm::vec3> a = vec3_field(node, "a", what);
        if (!a) return std::unexpected(a.error());
        const Result<glm::vec3> b = vec3_field(node, "b", what);
        if (!b) return std::unexpected(b.error());
        out.a = *a;
        out.b = *b;
    }
    if (shape_kind == physics::ShapeKind::box) {
        const Result<glm::vec3> half = vec3_field(node, "half_extents", what);
        if (!half) return std::unexpected(half.error());
        out.half_extents = *half;
    }
    if (shape_kind == physics::ShapeKind::hull) {
        const Result<YAML::Node> points = field(node, "points", what);
        if (!points) return std::unexpected(points.error());
        if (!points->IsSequence()) {
            return std::unexpected(at(*points, what + ".points must be a sequence of [x, y, z] points"));
        }
        for (std::size_t i = 0; i < points->size(); ++i) {
            const Result<std::array<float, 3>> p = yaml_text::parse_floats<3>((*points)[i], what + ".points[" + dec(i) + "]");
            if (!p) return std::unexpected(p.error());
            out.points.emplace_back((*p)[0], (*p)[1], (*p)[2]);
        }
    }
    if (has(node, "friction")) {
        const Result<float> v = float_field(node, "friction", what);
        if (!v) return std::unexpected(v.error());
        out.friction = *v;
    }
    if (has(node, "restitution")) {
        const Result<float> v = float_field(node, "restitution", what);
        if (!v) return std::unexpected(v.error());
        out.restitution = *v;
    }
    if (has(node, "rest_speed")) {
        const Result<float> v = float_field(node, "rest_speed", what);
        if (!v) return std::unexpected(v.error());
        out.rest_speed = *v;
    }
    if (has(node, "iterations")) {
        const Result<uint32_t> v = uint_field<uint32_t>(node, "iterations", what);
        if (!v) return std::unexpected(v.error());
        out.iterations = *v;
    }
    if (const Result<physics::ShapeRow> compiled = physics::compile_shape(out); !compiled) {
        return std::unexpected(at(node, what + ": " + compiled.error().context));
    }
    return out;
}

}  // namespace

// `format.key_version` gates the key set (`parts` from scene version 2, a
// part's mesh from version 3, `propulsion` from version 4, `collision` from version 6), and every
// diagnostic blames `format.schema`, the file's own. `base_dir` resolves a
// mesh part's sidecar.
Result<vehicles::ModelType> detail::parse_model(const YAML::Node& node, const std::string& what,
                                                const ModelBlockFormat& format,
                                                const std::filesystem::path& base_dir) {
    const std::string file_schema(format.schema);
    const bool reads_parts = format.key_version >= kPartsVersion;
    const bool reads_propulsion = format.key_version >= kPropulsionVersion;
    const bool reads_collision = format.key_version >= kCollisionVersion;
    const Result<void> keys =
        reads_collision
            ? check_map(node, what,
                        {"name", "version", "param_schema_id", "visual_ref", "design_to_principal", "com_offset",
                         "body", "proxy_radius", "rotors", "drag_bodies", "imu_mounts", "parts", "propulsion",
                         "collision"},
                        file_schema)
        : reads_propulsion
            ? check_map(node, what,
                        {"name", "version", "param_schema_id", "visual_ref", "design_to_principal", "com_offset",
                         "body", "proxy_radius", "rotors", "drag_bodies", "imu_mounts", "parts", "propulsion"},
                        file_schema)
        : reads_parts
            ? check_map(node, what,
                        {"name", "version", "param_schema_id", "visual_ref", "design_to_principal", "com_offset",
                         "body", "proxy_radius", "rotors", "drag_bodies", "imu_mounts", "parts"},
                        file_schema)
            : check_map(node, what,
                        {"name", "version", "param_schema_id", "visual_ref", "design_to_principal", "com_offset",
                         "body", "proxy_radius", "rotors", "drag_bodies", "imu_mounts"},
                        file_schema);
    if (!keys) return std::unexpected(keys.error());
    vehicles::ModelType out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    const Result<uint32_t> version = uint_field<uint32_t>(node, "version", what);
    if (!version) return std::unexpected(version.error());
    const Result<uint32_t> schema_id = uint_field<uint32_t>(node, "param_schema_id", what);
    if (!schema_id) return std::unexpected(schema_id.error());
    const Result<std::string> visual_ref = string_field(node, "visual_ref", what);
    if (!visual_ref) return std::unexpected(visual_ref.error());
    const Result<glm::quat> design_to_principal = quat_field(node, "design_to_principal", what);
    if (!design_to_principal) return std::unexpected(design_to_principal.error());
    const Result<glm::vec3> com_offset = vec3_field(node, "com_offset", what);
    if (!com_offset) return std::unexpected(com_offset.error());

    const Result<YAML::Node> body = map_field(node, "body", what, {"mass", "inertia_diag"}, file_schema);
    if (!body) return std::unexpected(body.error());
    const Result<float> mass = float_field(*body, "mass", what + ".body");
    if (!mass) return std::unexpected(mass.error());
    const Result<glm::vec3> inertia = vec3_field(*body, "inertia_diag", what + ".body");
    if (!inertia) return std::unexpected(inertia.error());
    const Result<float> proxy_radius = float_field(node, "proxy_radius", what);
    if (!proxy_radius) return std::unexpected(proxy_radius.error());

    out.name = *name;
    out.version = *version;
    out.param_schema_id = *schema_id;
    out.visual_ref = *visual_ref;
    out.design_to_principal = *design_to_principal;
    out.com_offset = *com_offset;
    out.body.mass = *mass;
    out.body.inertia_diag = *inertia;
    out.proxy_radius = *proxy_radius;

    const Result<YAML::Node> rotors = sequence_field(node, "rotors", what);
    if (!rotors) return std::unexpected(rotors.error());
    for (std::size_t i = 0; i < rotors->size(); ++i) {
        const Result<vehicles::RotorDesc> r =
            parse_rotor((*rotors)[i], what + ".rotors[" + dec(i) + "]", file_schema);
        if (!r) return std::unexpected(r.error());
        out.rotors.push_back(*r);
    }
    const Result<YAML::Node> drag = sequence_field(node, "drag_bodies", what);
    if (!drag) return std::unexpected(drag.error());
    for (std::size_t i = 0; i < drag->size(); ++i) {
        const Result<vehicles::DragBodyDesc> d =
            parse_drag_body((*drag)[i], what + ".drag_bodies[" + dec(i) + "]", file_schema);
        if (!d) return std::unexpected(d.error());
        out.drag_bodies.push_back(*d);
    }
    const Result<YAML::Node> imus = sequence_field(node, "imu_mounts", what);
    if (!imus) return std::unexpected(imus.error());
    for (std::size_t i = 0; i < imus->size(); ++i) {
        const Result<vehicles::ImuMountDesc> m =
            parse_imu_mount((*imus)[i], what + ".imu_mounts[" + dec(i) + "]", file_schema);
        if (!m) return std::unexpected(m.error());
        out.imu_mounts.push_back(*m);
    }

    // parts: optional, as the writer omits it for a model without them; an
    // empty list is no parts.
    if (reads_parts && has(node, "parts")) {
        const Result<YAML::Node> parts = sequence_field(node, "parts", what);
        if (!parts) return std::unexpected(parts.error());
        for (std::size_t i = 0; i < parts->size(); ++i) {
            Result<vehicles::PartDesc> p = parse_part((*parts)[i], what + ".parts[" + dec(i) + "]", file_schema,
                                                      format.key_version >= kMeshPartsVersion, format.kind, base_dir);
            if (!p) return std::unexpected(p.error());
            out.parts.push_back(std::move(*p));
        }
    }

    // propulsion: optional, as the writer omits it for a model without one;
    // the model file's encoding (parse_propulsion), its rules the model's.
    if (reads_propulsion && has(node, "propulsion")) {
        Result<vehicles::PropulsionChain> chain =
            detail::parse_propulsion(node["propulsion"], what + ".propulsion", file_schema);
        if (!chain) return std::unexpected(chain.error());
        out.propulsion = std::move(*chain);
    }

    // collision: optional, as the writer omits it for a model without a shape (version 6, L82).
    if (reads_collision && has(node, "collision")) {
        Result<physics::ShapeDesc> shape = parse_collision(node["collision"], what + ".collision", file_schema);
        if (!shape) return std::unexpected(shape.error());
        out.shape = std::move(*shape);
    }
    return out;
}

// Every key is required, and read in declaration order, so the first missing
// one named is the first the struct declares.
Result<vehicles::PropulsionChain> detail::parse_propulsion(const YAML::Node& node, const std::string& what,
                                                           std::string_view schema) {
    if (Result<void> r = check_map(node, what,
                                   {"kv", "resistance", "no_load_current", "current_min", "current_max",
                                    "esc_current_total_max", "pole_pairs", "inductance", "diameter", "table",
                                    "cells_series", "cells_parallel", "cell_resistance", "cell_cutoff_voltage",
                                    "pack_polarization_resistance", "pack_current_max", "ocv_table",
                                    "motors_on_bus"},
                                   schema);
        !r) {
        return std::unexpected(r.error());
    }
    vehicles::PropulsionChain out{};
    const auto doubles = [&](std::initializer_list<std::pair<const char*, double*>> fields) -> Result<void> {
        for (const auto& [key, slot] : fields) {
            const Result<double> value = double_field(node, key, what);
            if (!value) return std::unexpected(value.error());
            *slot = *value;
        }
        return {};
    };
    const auto count = [&](const char* key, uint32_t& slot) -> Result<void> {
        const Result<uint32_t> value = uint_field<uint32_t>(node, key, what);
        if (!value) return std::unexpected(value.error());
        slot = *value;
        return {};
    };

    // Motor and ESC, then the propeller.
    if (Result<void> r = doubles({{"kv", &out.kv},
                                  {"resistance", &out.resistance},
                                  {"no_load_current", &out.no_load_current},
                                  {"current_min", &out.current_min},
                                  {"current_max", &out.current_max},
                                  {"esc_current_total_max", &out.esc_current_total_max},
                                  {"pole_pairs", &out.pole_pairs},
                                  {"inductance", &out.inductance},
                                  {"diameter", &out.diameter}});
        !r) {
        return std::unexpected(r.error());
    }
    const std::string table_what = what + ".table";
    const Result<YAML::Node> table = map_field(node, "table", what, {"j_min", "j_max", "ct", "cq"}, schema);
    if (!table) return std::unexpected(table.error());
    const Result<float> j_min = float_field(*table, "j_min", table_what);
    if (!j_min) return std::unexpected(j_min.error());
    const Result<float> j_max = float_field(*table, "j_max", table_what);
    if (!j_max) return std::unexpected(j_max.error());
    Result<std::vector<float>> ct = float_sequence(*table, "ct", table_what);
    if (!ct) return std::unexpected(ct.error());
    Result<std::vector<float>> cq = float_sequence(*table, "cq", table_what);
    if (!cq) return std::unexpected(cq.error());
    out.table.j_min = *j_min;
    out.table.j_max = *j_max;
    out.table.ct = std::move(*ct);
    out.table.cq = std::move(*cq);

    // The battery, then the bus.
    if (Result<void> r = count("cells_series", out.cells_series); !r) return std::unexpected(r.error());
    if (Result<void> r = count("cells_parallel", out.cells_parallel); !r) return std::unexpected(r.error());
    if (Result<void> r = doubles({{"cell_resistance", &out.cell_resistance},
                                  {"cell_cutoff_voltage", &out.cell_cutoff_voltage},
                                  {"pack_polarization_resistance", &out.pack_polarization_resistance},
                                  {"pack_current_max", &out.pack_current_max}});
        !r) {
        return std::unexpected(r.error());
    }
    Result<std::vector<float>> ocv = float_sequence(node, "ocv_table", what);
    if (!ocv) return std::unexpected(ocv.error());
    out.ocv_table = std::move(*ocv);
    if (Result<void> r = count("motors_on_bus", out.motors_on_bus); !r) return std::unexpected(r.error());
    return out;
}

// Every diagnostic blames `schema`, the file's own.
Result<SceneAsset> detail::parse_asset(const YAML::Node& node, const std::string& what, std::string_view schema, uint32_t key_version) {
    const bool v7 = key_version >= kGroupsVersion;
    if (Result<void> r = v7 ? check_map(node, what, {"name", "pose", "collider", "visual", "layer", "source", "source_hash", "source_pose"}, schema)
                            : check_map(node, what, {"name", "pose", "collider", "visual"}, schema);
        !r) {
        return std::unexpected(r.error());
    }
    SceneAsset out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    out.name = *name;

    const Result<SdfPose> pose = parse_pose_at(node, "pose", what, schema);
    if (!pose) return std::unexpected(pose.error());
    out.pose = *pose;

    // collider: {sdf: {transforms, nodes, node_materials}} -- the world file's
    // transform and node encodings; node_materials holds NAMES here.
    const std::string collider_what = what + ".collider";
    const Result<YAML::Node> collider = map_field(node, "collider", what, {"sdf"}, schema);
    if (!collider) return std::unexpected(collider.error());
    const std::string sdf_what = collider_what + ".sdf";
    const Result<YAML::Node> sdf =
        map_field(*collider, "sdf", collider_what, {"transforms", "nodes", "node_materials"}, schema);
    if (!sdf) return std::unexpected(sdf.error());

    Result<SdfProgram> program = parse_sdf_lists(*sdf, sdf_what, schema);
    if (!program) return std::unexpected(program.error());
    out.collider = std::move(*program);
    const Result<YAML::Node> names = sequence_field(*sdf, "node_materials", sdf_what);
    if (!names) return std::unexpected(names.error());
    for (std::size_t i = 0; i < names->size(); ++i) {
        const Result<std::string> n = scalar((*names)[i], sdf_what + ".node_materials[" + dec(i) + "]");
        if (!n) return std::unexpected(n.error());
        out.collider_materials.push_back(*n);
    }

    const std::string visual_what = what + ".visual";
    const Result<YAML::Node> visual = map_field(node, "visual", what, {"mesh_ref", "material"}, schema);
    if (!visual) return std::unexpected(visual.error());
    const Result<std::string> mesh_ref = string_field(*visual, "mesh_ref", visual_what);
    if (!mesh_ref) return std::unexpected(mesh_ref.error());
    const Result<std::string> material = string_field(*visual, "material", visual_what);
    if (!material) return std::unexpected(material.error());
    out.visual.mesh_ref = *mesh_ref;
    out.visual.material = *material;

    if (v7) {
        if (has(node, "layer")) {
            const YAML::Node layer_node = node["layer"];
            const Result<uint32_t> layer = parse_uint<uint32_t>(layer_node, what + ".layer");
            if (!layer) return std::unexpected(layer.error());
            if (*layer < 1 || *layer > 31) {
                return std::unexpected(at(layer_node, what + ".layer must be an integer from 1 to 31 (0 is the ground grid's layer: leave the key out)"));
            }
            out.layer = *layer;
        }
        if (has(node, "source")) {
            const Result<std::string> source = string_field(node, "source", what);
            if (!source) return std::unexpected(source.error());
            out.source = *source;
        }
        if (has(node, "source_hash")) {
            const Result<std::string> source_hash = string_field(node, "source_hash", what);
            if (!source_hash) return std::unexpected(source_hash.error());
            out.source_hash = *source_hash;
        }
        if (has(node, "source_pose")) {
            const Result<SdfPose> source_pose = parse_pose_at(node, "source_pose", what, schema);
            if (!source_pose) return std::unexpected(source_pose.error());
            out.source_pose = *source_pose;
        }
    }
    return out;
}

namespace {

[[nodiscard]] Result<SceneVehicle> parse_vehicle(const YAML::Node& node, const std::string& what,
                                                 std::string_view schema) {
    if (Result<void> r = check_map(node, what, {"name", "model", "start"}, schema); !r) {
        return std::unexpected(r.error());
    }
    SceneVehicle out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    const Result<std::string> model = string_field(node, "model", what);
    if (!model) return std::unexpected(model.error());
    out.name = *name;
    out.model = *model;

    const std::string start_what = what + ".start";
    const Result<YAML::Node> start = map_field(
        node, "start", what, {"position", "orientation", "velocity", "omega_body", "rotor_omega"}, schema);
    if (!start) return std::unexpected(start.error());
    const Result<glm::vec3> position = vec3_field(*start, "position", start_what);
    if (!position) return std::unexpected(position.error());
    const Result<glm::quat> orientation = quat_field(*start, "orientation", start_what);
    if (!orientation) return std::unexpected(orientation.error());
    const Result<glm::vec3> velocity = vec3_field(*start, "velocity", start_what);
    if (!velocity) return std::unexpected(velocity.error());
    const Result<glm::vec3> omega_body = vec3_field(*start, "omega_body", start_what);
    if (!omega_body) return std::unexpected(omega_body.error());
    const Result<float> rotor_omega = float_field(*start, "rotor_omega", start_what);
    if (!rotor_omega) return std::unexpected(rotor_omega.error());
    out.start.pos = *position;
    out.start.orient = *orientation;
    out.start.vel = *velocity;
    out.start.omega_body = *omega_body;
    out.start.rotor_omega = *rotor_omega;
    return out;
}

// spare is optional, and so is each of its counts (SCN-007): absent means 0.
// Its keys are still accounted for, unknown and duplicate alike.
[[nodiscard]] Result<SceneSpare> parse_spare(const YAML::Node& node, std::string_view schema) {
    constexpr std::string_view kWhat = "scene.spare";
    if (Result<void> r = check_map(node, kWhat, {"bodies", "force_elements", "sensors", "contacts"}, schema); !r) {
        return std::unexpected(r.error());
    }
    SceneSpare out{};
    const std::pair<const char*, uint32_t*> counts[] = {{"bodies", &out.bodies},
                                                        {"force_elements", &out.force_elements},
                                                        {"sensors", &out.sensors},
                                                        {"contacts", &out.contacts}};
    for (const auto& [key, slot] : counts) {
        if (!has(node, key)) continue;
        const Result<uint32_t> n = uint_field<uint32_t>(node, key, kWhat);
        if (!n) return std::unexpected(n.error());
        *slot = *n;
    }
    return out;
}

// An enumerator by its name in `names` (a scalar), or a refusal at the node.
template <std::size_t N, class E>
[[nodiscard]] Result<E> enum_field(const YAML::Node& map, const char* key, const std::string& what,
                                   const std::string_view (&names)[N], std::string_view expected) {
    const Result<YAML::Node> node = field(map, key, what);
    if (!node) return std::unexpected(node.error());
    if (node->IsScalar()) {
        for (std::size_t i = 0; i < N; ++i) {
            if (node->Scalar() == names[i]) return static_cast<E>(i);
        }
    }
    return std::unexpected(at(*node, what + "." + key + " must be " + std::string(expected)));
}

// One face of a fixed region: `open`, `periodic` or `{wall: [vx, vy, vz]}`.
[[nodiscard]] Result<void> parse_face(const YAML::Node& faces, std::size_t side, const std::string& what,
                                      physics::airflow::DomainBc& bc, std::string_view schema) {
    const char* const key = kAirflowFaceKeys[side].data();
    const Result<YAML::Node> node = field(faces, key, what);
    if (!node) return std::unexpected(node.error());
    const std::string face_what = what + "." + key;
    if (node->IsScalar() && node->Scalar() == "open") {
        bc.face[side] = physics::airflow::FaceBc::open;
        return {};
    }
    if (node->IsScalar() && node->Scalar() == "periodic") {
        bc.face[side] = physics::airflow::FaceBc::periodic;
        return {};
    }
    if (node->IsMap()) {
        if (Result<void> r = check_map(*node, face_what, {"wall"}, schema); !r) return r;
        const Result<glm::vec3> velocity = vec3_field(*node, "wall", face_what);
        if (!velocity) return std::unexpected(velocity.error());
        bc.face[side] = physics::airflow::FaceBc::wall;
        bc.wall_velocity[side] = *velocity;
        return {};
    }
    return std::unexpected(at(*node, face_what + " must be open, periodic or {wall: [vx, vy, vz]}"));
}

// One airflow region (scene version 5). A key only the other kind takes is
// refused by name, before the rest is read.
[[nodiscard]] Result<SceneAirflowRegion> parse_region(const YAML::Node& node, const std::string& what,
                                                      std::string_view schema) {
    if (Result<void> r = check_map(node, what,
                                   {"name", "kind", "follows", "min_corner", "cells", "dx", "faces", "wind", "fluid",
                                    "coupling", "floor"},
                                   schema);
        !r) {
        return std::unexpected(r.error());
    }
    SceneAirflowRegion out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    out.name = *name;
    const Result<AirflowKind> kind = enum_field<2, AirflowKind>(node, "kind", what, kAirflowKindNames, "follow or fixed");
    if (!kind) return std::unexpected(kind.error());
    out.kind = *kind;

    if (out.kind == AirflowKind::follow) {
        if (has(node, "min_corner")) {
            return std::unexpected(at(node["min_corner"], what + ".min_corner: a follow region's box goes with its "
                                                                 "vehicle; only a fixed region states its corner"));
        }
        if (has(node, "faces")) {
            return std::unexpected(at(node["faces"], what + ".faces: a follow region's faces come from its flight "
                                                            "(Physics' resolve()); only a fixed region states them"));
        }
        const Result<std::string> follows = string_field(node, "follows", what);
        if (!follows) return std::unexpected(follows.error());
        out.follows = *follows;
    } else {
        if (has(node, "follows")) {
            return std::unexpected(at(node["follows"], what + ".follows: a fixed region follows no vehicle"));
        }
        if (has(node, "floor")) {
            return std::unexpected(
                at(node["floor"], what + ".floor: a fixed region has no floor; its y_minus face is one, as a wall"));
        }
        const Result<glm::vec3> corner = vec3_field(node, "min_corner", what);
        if (!corner) return std::unexpected(corner.error());
        out.min_corner = *corner;
    }

    const Result<YAML::Node> cells = field(node, "cells", what);
    if (!cells) return std::unexpected(cells.error());
    if (!cells->IsSequence() || cells->size() != 3) {
        return std::unexpected(at(*cells, what + ".cells must be [nx, ny, nz]"));
    }
    uint32_t* const counts[] = {&out.cells.nx, &out.cells.ny, &out.cells.nz};
    for (std::size_t i = 0; i < 3; ++i) {
        const Result<uint32_t> n = parse_uint<uint32_t>((*cells)[i], what + ".cells[" + dec(i) + "]");
        if (!n) return std::unexpected(n.error());
        *counts[i] = *n;
    }
    const Result<float> dx = float_field(node, "dx", what);
    if (!dx) return std::unexpected(dx.error());
    out.cells.dx = *dx;

    if (out.kind == AirflowKind::fixed) {
        const Result<YAML::Node> faces = map_field(node, "faces", what,
                                                   {"x_minus", "x_plus", "y_minus", "y_plus", "z_minus", "z_plus"},
                                                   schema);
        if (!faces) return std::unexpected(faces.error());
        for (std::size_t side = 0; side < 6; ++side) {
            if (Result<void> r = parse_face(*faces, side, what + ".faces", out.faces, schema); !r) {
                return std::unexpected(r.error());
            }
        }
    }
    const Result<glm::vec3> wind = vec3_field(node, "wind", what);
    if (!wind) return std::unexpected(wind.error());
    out.faces.ambient = *wind;

    const std::string fluid_what = what + ".fluid";
    const Result<YAML::Node> fluid = map_field(node, "fluid", what, {"density", "kinematic_viscosity"}, schema);
    if (!fluid) return std::unexpected(fluid.error());
    const Result<float> density = float_field(*fluid, "density", fluid_what);
    if (!density) return std::unexpected(density.error());
    const Result<float> viscosity = float_field(*fluid, "kinematic_viscosity", fluid_what);
    if (!viscosity) return std::unexpected(viscosity.error());
    out.density = *density;
    out.kinematic_viscosity = *viscosity;

    const Result<AirflowCoupling> coupling =
        enum_field<2, AirflowCoupling>(node, "coupling", what, kAirflowCouplingNames, "one_way or two_way");
    if (!coupling) return std::unexpected(coupling.error());
    out.coupling = *coupling;

    // floor: optional, a follow region's only.
    if (has(node, "floor")) {
        const Result<YAML::Node> floor = map_field(node, "floor", what, {"height"}, schema);
        if (!floor) return std::unexpected(floor.error());
        const Result<float> height = float_field(*floor, "height", what + ".floor");
        if (!height) return std::unexpected(height.error());
        out.floor = *height;
    }
    return out;
}

[[nodiscard]] Result<SceneGroup> parse_group(const YAML::Node& node, const std::string& what, std::string_view schema, uint32_t version) {
    if (Result<void> r = check_map(node, what, {"name", "source", "source_hash", "pose", "generator", "members", "spawns"}, schema); !r) {
        return std::unexpected(r.error());
    }
    SceneGroup out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    out.name = *name;
    if (has(node, "source")) {
        const Result<std::string> source = string_field(node, "source", what);
        if (!source) return std::unexpected(source.error());
        out.source = *source;
    }
    if (has(node, "source_hash")) {
        const Result<std::string> source_hash = string_field(node, "source_hash", what);
        if (!source_hash) return std::unexpected(source_hash.error());
        out.source_hash = *source_hash;
    }
    const Result<SdfPose> pose = parse_pose_at(node, "pose", what, schema);
    if (!pose) return std::unexpected(pose.error());
    out.pose = *pose;

    if (has(node, "generator")) {
        const std::string gen_what = what + ".generator";
        const Result<YAML::Node> gen = map_field(node, "generator", what, {"name", "params"}, schema);
        if (!gen) return std::unexpected(gen.error());
        SceneGeneratorRef ref{};
        const Result<std::string> gen_name = string_field(*gen, "name", gen_what);
        if (!gen_name) return std::unexpected(gen_name.error());
        ref.name = *gen_name;
        const Result<YAML::Node> params = field(*gen, "params", gen_what);
        if (!params) return std::unexpected(params.error());
        if (!params->IsMap()) return std::unexpected(at(*params, gen_what + ".params must be a mapping"));
        for (YAML::const_iterator it = params->begin(); it != params->end(); ++it) {
            if (!it->first.IsScalar()) return std::unexpected(at(it->first, "non-scalar key in " + gen_what + ".params"));
            const std::string key = it->first.Scalar();
            for (const auto& seen : ref.params) {
                if (seen.first == key) return std::unexpected(at(it->first, "duplicate key '" + key + "' in " + gen_what + ".params"));
            }
            const Result<double> value = parse_double(it->second, gen_what + ".params." + key);
            if (!value) return std::unexpected(value.error());
            ref.params.emplace_back(key, *value);
        }
        out.generator = std::move(ref);
    }

    const Result<YAML::Node> members = sequence_field(node, "members", what);
    if (!members) return std::unexpected(members.error());
    for (std::size_t i = 0; i < members->size(); ++i) {
        Result<SceneAsset> m = detail::parse_asset((*members)[i], what + ".members[" + dec(i) + "]", schema, version);
        if (!m) return std::unexpected(m.error());
        out.members.push_back(std::move(*m));
    }
    if (has(node, "spawns")) {
        const Result<YAML::Node> spawns = sequence_field(node, "spawns", what);
        if (!spawns) return std::unexpected(spawns.error());
        for (std::size_t i = 0; i < spawns->size(); ++i) {
            const std::string sp_what = what + ".spawns[" + dec(i) + "]";
            if (Result<void> r = check_map((*spawns)[i], sp_what, {"name", "pose"}, schema); !r) return std::unexpected(r.error());
            SceneSpawn sp{};
            const Result<std::string> sp_name = string_field((*spawns)[i], "name", sp_what);
            if (!sp_name) return std::unexpected(sp_name.error());
            sp.name = *sp_name;
            const Result<SdfPose> sp_pose = parse_pose_at((*spawns)[i], "pose", sp_what, schema);
            if (!sp_pose) return std::unexpected(sp_pose.error());
            sp.pose = *sp_pose;
            out.spawns.push_back(std::move(sp));
        }
    }
    return out;
}

[[nodiscard]] Result<SceneView> parse_view(const YAML::Node& node, const std::string& what, std::string_view schema) {
    if (Result<void> r = check_map(node, what, {"name", "pose", "fov_y", "follow"}, schema); !r) {
        return std::unexpected(r.error());
    }
    SceneView out{};
    const Result<std::string> name = string_field(node, "name", what);
    if (!name) return std::unexpected(name.error());
    out.name = *name;
    const Result<SdfPose> pose = parse_pose_no_scale(node, "pose", what, schema);
    if (!pose) return std::unexpected(pose.error());
    out.pose = *pose;
    const Result<float> fov = float_field(node, "fov_y", what);
    if (!fov) return std::unexpected(fov.error());
    out.fov_y = *fov;
    if (has(node, "follow")) {
        const std::string follow_what = what + ".follow";
        const Result<YAML::Node> follow = map_field(node, "follow", what, {"vehicle", "offset"}, schema);
        if (!follow) return std::unexpected(follow.error());
        SceneViewFollow f{};
        const Result<std::string> vehicle = string_field(*follow, "vehicle", follow_what);
        if (!vehicle) return std::unexpected(vehicle.error());
        f.vehicle = *vehicle;
        const Result<SdfPose> offset = parse_pose_no_scale(*follow, "offset", follow_what, schema);
        if (!offset) return std::unexpected(offset.error());
        f.offset = *offset;
        out.follow = std::move(f);
    }
    return out;
}

[[nodiscard]] Result<SceneDesc> parse_scene(const YAML::Node& root, const std::filesystem::path& base_dir) {
    if (!root.IsMap()) {
        return std::unexpected(at(root, "a scene file's top level must be a mapping with a 'scene_version' key"));
    }

    // VERSION FIRST, before the unknown-key sweep -- the world file's rule: a
    // later version's keys would otherwise be reported as unknown, a true but
    // useless answer to "this build does not read that version".
    const Result<YAML::Node> version_node = field(root, "scene_version", "scene");
    if (!version_node) return std::unexpected(version_node.error());
    const Result<uint32_t> version = parse_uint<uint32_t>(*version_node, "scene.scene_version");
    if (!version) return std::unexpected(version.error());
    if (*version < kSceneFileOldestVersion || *version > kSceneFileVersion) {
        return std::unexpected(Error{Code::schema_mismatch,
                                     "scene file is schema version " + dec(*version) + ", this build reads versions " +
                                         dec(kSceneFileOldestVersion) + " to " + dec(kSceneFileVersion) +
                                         " only" + mark_of(*version_node)});
    }
    // Every diagnostic below blames the file's own version.
    const std::string file_schema = schema(*version);

    // The top level gains `airflow` in version 5 (in an older file it is an
    // unknown key, blamed on that file's version); a model's key set changes
    // too (parse_model).
    const bool reads_airflow = *version >= kAirflowVersion;
    const bool reads_groups = *version >= kGroupsVersion;
    const Result<void> top =
        reads_groups ? check_map(root, "scene",
                                 {"scene_version", "name", "world", "materials", "models", "assets", "groups", "vehicles",
                                  "airflow", "views", "spare"},
                                 file_schema)
        : reads_airflow ? check_map(root, "scene",
                                  {"scene_version", "name", "world", "materials", "models", "assets", "vehicles",
                                   "airflow", "spare"},
                                  file_schema)
                      : check_map(root, "scene",
                                  {"scene_version", "name", "world", "materials", "models", "assets", "vehicles",
                                   "spare"},
                                  file_schema);
    if (!top) return std::unexpected(top.error());

    SceneDesc out{};
    const Result<std::string> name = string_field(root, "name", "scene");
    if (!name) return std::unexpected(name.error());
    out.name = *name;

    const Result<YAML::Node> world = map_field(root, "world", "scene", {"file", "hash"}, file_schema);
    if (!world) return std::unexpected(world.error());
    const Result<std::string> file = string_field(*world, "file", "scene.world");
    if (!file) return std::unexpected(file.error());
    const Result<YAML::Node> hash_node = field(*world, "hash", "scene.world");
    if (!hash_node) return std::unexpected(hash_node.error());
    const Result<uint64_t> hash = parse_hash(*hash_node, "scene.world.hash");
    if (!hash) return std::unexpected(hash.error());
    out.world.file = *file;
    out.world.hash = *hash;

    const Result<YAML::Node> materials = sequence_field(root, "materials", "scene");
    if (!materials) return std::unexpected(materials.error());
    for (std::size_t i = 0; i < materials->size(); ++i) {
        const Result<MaterialDesc> m =
            yaml_text::parse_material((*materials)[i], "scene.materials[" + dec(i) + "]", file_schema,
                                      yaml_text::MaterialKeys{*version >= kMaterialsVersion, *version >= kMaterialsVersion, *version >= kMaterialsVersion});
        if (!m) return std::unexpected(m.error());
        out.materials.push_back(*m);
    }

    const Result<YAML::Node> models = sequence_field(root, "models", "scene");
    if (!models) return std::unexpected(models.error());
    for (std::size_t i = 0; i < models->size(); ++i) {
        Result<vehicles::ModelType> m = detail::parse_model(
            (*models)[i], "scene.models[" + dec(i) + "]", detail::ModelBlockFormat{*version, file_schema, "scene"},
            base_dir);
        if (!m) return std::unexpected(m.error());
        out.models.push_back(std::move(*m));
    }

    const Result<YAML::Node> assets = sequence_field(root, "assets", "scene");
    if (!assets) return std::unexpected(assets.error());
    for (std::size_t i = 0; i < assets->size(); ++i) {
        const Result<SceneAsset> a = detail::parse_asset((*assets)[i], "scene.assets[" + dec(i) + "]", file_schema, *version);
        if (!a) return std::unexpected(a.error());
        out.assets.push_back(*a);
    }

    if (reads_groups && has(root, "groups")) {
        const Result<YAML::Node> groups = sequence_field(root, "groups", "scene");
        if (!groups) return std::unexpected(groups.error());
        for (std::size_t i = 0; i < groups->size(); ++i) {
            Result<SceneGroup> g = parse_group((*groups)[i], "scene.groups[" + dec(i) + "]", file_schema, *version);
            if (!g) return std::unexpected(g.error());
            out.groups.push_back(std::move(*g));
        }
    }

    const Result<YAML::Node> vehicle_list = sequence_field(root, "vehicles", "scene");
    if (!vehicle_list) return std::unexpected(vehicle_list.error());
    for (std::size_t i = 0; i < vehicle_list->size(); ++i) {
        const Result<SceneVehicle> v =
            parse_vehicle((*vehicle_list)[i], "scene.vehicles[" + dec(i) + "]", file_schema);
        if (!v) return std::unexpected(v.error());
        out.vehicles.push_back(*v);
    }

    // airflow: optional, as the writer omits it for a scene without regions.
    if (reads_airflow && has(root, "airflow")) {
        const Result<YAML::Node> regions = sequence_field(root, "airflow", "scene");
        if (!regions) return std::unexpected(regions.error());
        for (std::size_t i = 0; i < regions->size(); ++i) {
            Result<SceneAirflowRegion> r = parse_region((*regions)[i], "scene.airflow[" + dec(i) + "]", file_schema);
            if (!r) return std::unexpected(r.error());
            out.airflow.push_back(std::move(*r));
        }
    }

    if (reads_groups && has(root, "views")) {
        const Result<YAML::Node> views = sequence_field(root, "views", "scene");
        if (!views) return std::unexpected(views.error());
        for (std::size_t i = 0; i < views->size(); ++i) {
            Result<SceneView> v = parse_view((*views)[i], "scene.views[" + dec(i) + "]", file_schema);
            if (!v) return std::unexpected(v.error());
            out.views.push_back(std::move(*v));
        }
    }

    if (has(root, "spare")) {
        const Result<SceneSpare> spare = parse_spare(root["spare"], file_schema);
        if (!spare) return std::unexpected(spare.error());
        out.spare = *spare;
    }
    return out;
}

// yaml-cpp reports every syntax failure by throwing; nothing may leave a Spade
// API that way (world_from_yaml's rule). YAML::Exception::what() carries the
// mark.
[[nodiscard]] Result<SceneDesc> parse_text(std::string_view yaml_text, const std::filesystem::path& base_dir) {
    try {
        const YAML::Node root = YAML::Load(std::string(yaml_text));
        return parse_scene(root, base_dir);
    } catch (const YAML::Exception& e) {
        return std::unexpected(Error{Code::invalid_argument, std::string(e.what())});
    } catch (const std::exception& e) {
        return std::unexpected(Error{Code::internal, std::string("scene file parse failed: ") + e.what()});
    }
}

}  // namespace

// ===========================================================================
// The model block's rules (detail/model_block.hpp)
// ===========================================================================

Result<void> detail::validate_model(const vehicles::ModelType& m, std::string_view schema, std::string_view kind) {
    if (Result<void> r = m.validate(); !r) {
        return r;
    }
    // ModelType accepts any orientable rotation, because registration
    // normalizes it. A FILE carries a unit quaternion (SCN-009), as it does
    // every other orientation.
    if (!unit(m.design_to_principal)) {
        return std::unexpected(invalid("model '" + m.name + "': design_to_principal must be a unit quaternion"));
    }
    // The contact shape (L82) is compiled as set_body_shape() compiles it, so a file never holds one the engine would refuse.
    if (m.shape) {
        if (const Result<physics::ShapeRow> compiled = physics::compile_shape(*m.shape); !compiled) {
            return std::unexpected(invalid("model '" + m.name + "': collision: " + compiled.error().context));
        }
    }
    // A part's shape must be expressible as its file (SCN-002), as an
    // asset's collider must. Every other part rule is the model's, above.
    for (const vehicles::PartDesc& p : m.parts) {
        if (Result<void> r = yaml_text::check_sdf_representable(
                p.shape, "model '" + m.name + "' part '" + p.name + "' shape", schema);
            !r) {
            return r;
        }
        // A mesh part's sidecar name (CORE-6): relative, forward slashes,
        // and only beside a mesh. Empty is fine in memory; the writer
        // needs it (check_model_writable).
        if (!p.mesh_file.empty()) {
            const std::string who = "model '" + m.name + "' part '" + p.name + "': mesh_file '" + p.mesh_file + "' ";
            if (const std::string problem = relative_path_problem(p.mesh_file, kind); !problem.empty()) {
                return std::unexpected(invalid(who + problem));
            }
            if (!p.mesh) {
                return std::unexpected(invalid(who + "names a sidecar, but the part holds no mesh"));
            }
        }
    }
    return {};
}

Result<void> detail::check_model_writable(const vehicles::ModelType& m, std::string_view kind) {
    for (const vehicles::PartDesc& p : m.parts) {
        if (p.mesh && p.mesh_file.empty()) {
            return std::unexpected(invalid("model '" + m.name + "' part '" + p.name +
                                           "': a mesh part needs mesh_file, its sidecar's path relative to the " +
                                           std::string(kind) +
                                           " file; the writer names the sidecar and never writes it (save the "
                                           "mesh with save_mesh_file, then name it)"));
        }
    }
    return {};
}

// ===========================================================================
// The asset block's rules and a material list's (detail/asset_block.hpp)
// ===========================================================================

Result<void> detail::validate_asset(const SceneAsset& a, std::string_view unnamed, std::string_view schema, uint32_t key_version) {
    if (a.name.empty()) {
        return std::unexpected(invalid(std::string(unnamed) + " has no name"));
    }
    const std::string where = "asset '" + a.name + "': ";
    if (key_version < kGroupsVersion && has_v7_asset_keys(a)) {
        return std::unexpected(invalid(where + "layer, source, source_hash and source_pose are scene keys (scene schema v7), not part of this file's asset block"));
    }

    if (!finite(a.pose.position) || !finite(a.pose.rotation) || !finite(a.pose.scale)) {
        return std::unexpected(invalid(where + "pose must be finite"));
    }
    if (!(a.pose.scale > 0.0f)) {
        return std::unexpected(invalid(where + "pose scale must be > 0 (uniform scale only)"));
    }
    if (!unit(a.pose.rotation)) {
        return std::unexpected(invalid(where + "pose orientation must be a unit quaternion"));
    }

    const SdfProgram& collider = a.collider;
    if (!collider.node_materials.empty()) {
        return std::unexpected(invalid(where +
                                       "collider node materials are given by name, in "
                                       "collider_materials, never by index"));
    }
    if (collider.nodes.empty() && !collider.transforms.empty()) {
        return std::unexpected(invalid(where + "a collider with no nodes must have no transforms"));
    }
    if (const Result<uint32_t> depth = collider.validate(); !depth) {
        return std::unexpected(Error{depth.error().code, where + "collider: " + depth.error().context});
    }
    // A file must be expressible as itself (SCN-002), or a save and reload
    // composes to another config_hash.
    if (Result<void> r = yaml_text::check_sdf_representable(collider, where + "collider SDF", schema); !r) {
        return r;
    }
    if (!a.collider_materials.empty() && a.collider_materials.size() != collider.nodes.size()) {
        return std::unexpected(invalid(where + "collider_materials must be empty or name one material per "
                                               "collider node (" +
                                       dec(collider.nodes.size()) + " nodes, " +
                                       dec(a.collider_materials.size()) + " names)"));
    }
    for (std::size_t k = 0; k < a.collider_materials.size(); ++k) {
        if (a.collider_materials[k].empty()) {
            return std::unexpected(invalid(where + "node material " + dec(k) + " is an empty name"));
        }
    }

    const bool has_mesh = !a.visual.mesh_ref.empty();
    if (has_mesh != !a.visual.material.empty()) {
        return std::unexpected(invalid(where + "a visual needs both a mesh_ref and a material name, or neither"));
    }
    // The mesh_ref rule (N3): world/mesh_ref.hpp's, the one rule every reader
    // of a ref applies (TD-9), so a ref names one file under the renderer's
    // roots on every platform.
    if (has_mesh) {
        if (const std::string_view problem = mesh_ref_problem(a.visual.mesh_ref); !problem.empty()) {
            return std::unexpected(invalid(where + "visual mesh_ref '" + a.visual.mesh_ref +
                                           "' is not a valid mesh_ref: " + std::string(problem)));
        }
    }
    if (collider.nodes.empty() && !has_mesh) {
        return std::unexpected(invalid(where + "has neither a collider nor a visual"));
    }
    return {};
}

Result<void> detail::validate_materials(std::span<const MaterialDesc> materials, std::string_view label) {
    for (std::size_t i = 0; i < materials.size(); ++i) {
        const MaterialDesc& m = materials[i];
        if (Result<void> r = validate_material(m, std::string(label) + " " + dec(i)); !r) {
            return r;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (materials[j].name == m.name) {
                return std::unexpected(invalid("duplicate material name '" + m.name + "'"));
            }
        }
    }
    return {};
}

// ===========================================================================
// Public API
// ===========================================================================

namespace {

// Whether every component is +0 by its bits. A zero the text does not carry
// must be: a -0 would read back +0 (scene_file.hpp, property 1).
[[nodiscard]] bool is_plus_zero(const glm::vec3& v) noexcept {
    return std::bit_cast<uint32_t>(v.x) == 0u && std::bit_cast<uint32_t>(v.y) == 0u &&
           std::bit_cast<uint32_t>(v.z) == 0u;
}

// Region `index`'s own rules, after its name (validate_scene's list): the
// earlier regions are checked, so a second follow region of one vehicle is the
// one refused.
[[nodiscard]] Result<void> validate_region(const SceneDesc& scene, std::size_t index) {
    namespace af = physics::airflow;
    const SceneAirflowRegion& r = scene.airflow[index];
    const std::string where = "airflow region '" + r.name + "': ";
    const auto refuse = [&where](const std::string& what) { return std::unexpected(invalid(where + what)); };

    if (static_cast<uint32_t>(r.kind) >= std::size(kAirflowKindNames)) {
        return refuse("kind " + dec(static_cast<uint32_t>(r.kind)) + " is not follow or fixed");
    }
    if (static_cast<uint32_t>(r.coupling) >= std::size(kAirflowCouplingNames)) {
        return refuse("coupling " + dec(static_cast<uint32_t>(r.coupling)) + " is not one_way or two_way");
    }
    if (r.coupling == AirflowCoupling::two_way) {
        return refuse("two_way coupling waits for Physics' D4; a region couples one_way");
    }

    // The faces the grid is checked with: a follow region's are open, its
    // flight's to set (resolve()), around its wind.
    af::DomainBc bc = r.faces;
    if (r.kind == AirflowKind::follow) {
        bool vehicle = false;
        for (const SceneVehicle& v : scene.vehicles) vehicle = vehicle || v.name == r.follows;
        if (!vehicle) return refuse("follows '" + r.follows + "', which is no vehicle of the scene");
        for (std::size_t j = 0; j < index; ++j) {
            const SceneAirflowRegion& other = scene.airflow[j];
            if (other.kind == AirflowKind::follow && other.follows == r.follows) {
                return refuse("vehicle '" + r.follows + "' is followed by '" + other.name +
                              "' already; a vehicle has one follow region");
            }
        }
        if (!is_plus_zero(r.min_corner)) {
            return refuse("a follow region's box goes with its vehicle; its min_corner must be 0 0 0");
        }
        for (std::size_t s = 0; s < 6; ++s) {
            if (r.faces.face[s] != af::FaceBc::open || !is_plus_zero(r.faces.wall_velocity[s])) {
                return refuse(
                    "a follow region's faces come from its flight (Physics' resolve()); they must all be open, with "
                    "no wall velocity");
            }
        }
        if (r.floor && !finite(*r.floor)) return refuse("floor height must be finite");
        bc = af::DomainBc{};
        bc.ambient = r.faces.ambient;
    } else {
        if (!r.follows.empty()) return refuse("a fixed region follows no vehicle");
        if (r.floor) return refuse("a fixed region has no floor; its y_minus face is one, as a wall");
        if (!finite(r.min_corner)) return refuse("min_corner must be finite");
        for (std::size_t s = 0; s < 6; ++s) {
            const std::string face(kAirflowFaceKeys[s]);
            const auto kind = static_cast<uint32_t>(r.faces.face[s]);
            if (kind > static_cast<uint32_t>(af::FaceBc::periodic)) {
                return refuse("face " + face + " is " + dec(kind) + ", not open, wall or periodic");
            }
            if (!finite(r.faces.wall_velocity[s])) return refuse("wall velocities must be finite");
            if (r.faces.face[s] != af::FaceBc::wall && !is_plus_zero(r.faces.wall_velocity[s])) {
                return refuse("face " + face + " is not a wall, so it takes no wall velocity");
            }
        }
    }
    if (!finite(r.faces.ambient)) return refuse("wind must be finite");
    if (!(r.density > 0.0f) || !finite(r.density)) return refuse("fluid density must be positive and finite");
    if (!(r.kinematic_viscosity >= 0.0f) || !finite(r.kinematic_viscosity)) {
        return refuse("fluid kinematic_viscosity must be finite and >= 0");
    }
    // The grid: Physics' one rule (TD-9), with the solids' bytes, as a region
    // always holds a vehicle or an object.
    if (Result<void> grid = af::check_grid(r.cells, bc, true); !grid) {
        return std::unexpected(Error{grid.error().code, where + grid.error().context});
    }
    return {};
}

// Whether two fixed regions share any volume (touching faces do not), in
// double: each box is [min_corner, min_corner + n dx] per axis.
[[nodiscard]] bool overlap(const SceneAirflowRegion& a, const SceneAirflowRegion& b) {
    const uint32_t na[3] = {a.cells.nx, a.cells.ny, a.cells.nz};
    const uint32_t nb[3] = {b.cells.nx, b.cells.ny, b.cells.nz};
    for (std::size_t k = 0; k < 3; ++k) {
        const double lo_a = a.min_corner[static_cast<glm::length_t>(k)];
        const double lo_b = b.min_corner[static_cast<glm::length_t>(k)];
        const double hi_a = lo_a + static_cast<double>(na[k]) * static_cast<double>(a.cells.dx);
        const double hi_b = lo_b + static_cast<double>(nb[k]) * static_cast<double>(b.cells.dx);
        if (!(lo_a < hi_b && lo_b < hi_a)) return false;
    }
    return true;
}

}  // namespace

namespace {

// A v7 refusal: the dotted path of the offending key, then why. The path is the message's prefix, so a caller (the compose op) can name the field.
[[nodiscard]] Error at_path(const std::string& path, const std::string& why) { return invalid(path + ": " + why); }

[[nodiscard]] bool finite_double(double v) { return v - v == 0.0; }  // false for a NaN and for an infinity

// "sha256:" and 64 lowercase hex digits, the library's entry hash.
[[nodiscard]] bool sha256_text(const std::string& t) {
    if (t.size() != 7 + 64 || t.compare(0, 7, "sha256:") != 0) return false;
    for (std::size_t i = 7; i < t.size(); ++i) {
        const char c = t[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}

[[nodiscard]] Result<void> check_source(const std::string& source, const std::string& source_hash, const std::string& path) {
    if (!source_hash.empty() && source.empty()) return std::unexpected(at_path(path + ".source_hash", "a source_hash needs the source it hashes"));
    if (!source_hash.empty() && !sha256_text(source_hash)) {
        return std::unexpected(at_path(path + ".source_hash", "must be \"sha256:\" and 64 lowercase hex digits, got '" + source_hash + "'"));
    }
    return {};
}

// A pose's rules at `path` (".pose" is part of it): finite, scale > 0 (and exactly 1 for a start point), a unit orientation.
[[nodiscard]] Result<void> check_pose_at(const SdfPose& p, const std::string& path, bool scale_one) {
    if (!finite(p.position) || !finite(p.rotation) || !finite(p.scale)) return std::unexpected(at_path(path, "must be finite"));
    if (!(p.scale > 0.0f)) return std::unexpected(at_path(path + ".scale", "must be > 0 (uniform scale only)"));
    if (scale_one && p.scale != 1.0f) return std::unexpected(at_path(path + ".scale", "must be 1: a start point has no size"));
    if (!unit(p.rotation)) return std::unexpected(at_path(path + ".orientation", "must be a unit quaternion"));
    return {};
}

// The v7 keys of an asset block at `path` ("assets[2]", "groups[0].members[1]").
[[nodiscard]] Result<void> check_asset_keys(const SceneAsset& a, const std::string& path, bool member) {
    if (a.layer && (*a.layer < 1 || *a.layer > 31)) {
        return std::unexpected(at_path(path + ".layer", "must be an integer from 1 to 31, got " + dec(*a.layer) + " (0 is the ground grid's layer: leave the key out)"));
    }
    if (Result<void> r = check_source(a.source, a.source_hash, path); !r) return r;
    if (a.source_pose) {
        if (!member) return std::unexpected(at_path(path + ".source_pose", "only a group member has one (the pose it was placed with)"));
        if (Result<void> r = check_pose_at(*a.source_pose, path + ".source_pose", false); !r) return r;
        if (a.source_pose->position == a.pose.position && a.source_pose->rotation == a.pose.rotation && a.source_pose->scale == a.pose.scale) {
            return std::unexpected(at_path(path + ".source_pose", "equals the member's pose: leave the key out (a member is edited only while they differ)"));
        }
    }
    return {};
}

struct GeneratorInfo {
    const char* name;   // the record's name
    const char* words;  // the make_* refusal's words
    const char* first;  // the parameters, in the generator's order
    const char* second;
};
constexpr GeneratorInfo kGenerators[] = {
    {"gate_ring", "ring", "count", "radius"},
    {"figure_eight", "figure-eight", "count", "radius"},
    {"slalom", "slalom", "count", "spacing"},
    {"wall_corridor", "wall corridor", "segments", "width"},
};

// A group's generator record: a known generator, its two parameters in order, a whole count, and the make_* call's own refusal for the values.
[[nodiscard]] Result<void> validate_generator(const SceneGeneratorRef& g, const std::string& path) {
    const GeneratorInfo* info = nullptr;
    for (const GeneratorInfo& candidate : kGenerators) {
        if (g.name == candidate.name) info = &candidate;
    }
    if (info == nullptr) {
        return std::unexpected(at_path(path + ".name", "unknown generator '" + g.name + "'; the generators are gate_ring, figure_eight, slalom and wall_corridor"));
    }
    if (g.params.size() != 2 || g.params[0].first != info->first || g.params[1].first != info->second) {
        return std::unexpected(at_path(path + ".params", std::string("'") + info->name + "' takes " + info->first + " and " + info->second + ", in that order"));
    }
    const double count = g.params[0].second;
    if (!finite_double(count) || count < 0.0 || count > 4294967295.0 || static_cast<double>(static_cast<uint32_t>(count)) != count) {
        return std::unexpected(at_path(path + ".params." + info->first, std::string(info->words) + " " + info->first + ": must be a whole number"));
    }
    const uint32_t n = static_cast<uint32_t>(count);
    const double v = g.params[1].second;
    (void)n;
    (void)v;
    const Result<GroupFile> made = make_generated(g);
    if (!made) {
        const std::string& text = made.error().context;
        const std::string first_words = std::string(info->words) + " " + info->first;
        const char* which = text.compare(0, first_words.size(), first_words) == 0 ? info->first : info->second;
        return std::unexpected(Error{made.error().code, path + ".params." + which + ": " + text});
    }
    return {};
}

[[nodiscard]] Result<void> validate_groups(const SceneDesc& scene, const std::vector<std::string_view>& objects) {
    std::vector<std::string> world_names;
    for (std::size_t gi = 0; gi < scene.groups.size(); ++gi) {
        const SceneGroup& g = scene.groups[gi];
        const std::string gp = "groups[" + dec(gi) + "]";
        if (g.name.empty()) return std::unexpected(at_path(gp + ".name", "must not be empty"));
        if (g.name.find('/') != std::string::npos) return std::unexpected(at_path(gp + ".name", "'" + g.name + "' must not contain '/': a member's world name is <group>/<member>"));
        for (std::size_t j = 0; j < gi; ++j) {
            if (scene.groups[j].name == g.name) return std::unexpected(at_path(gp + ".name", "'" + g.name + "' is used twice; group names are unique"));
        }
        for (const std::string_view seen : objects) {
            if (seen == g.name) {
                return std::unexpected(at_path(gp + ".name", "'" + g.name + "' is already the name of an asset or a vehicle; the hierarchy names each object once"));
            }
        }
        if (Result<void> r = check_pose_at(g.pose, gp + ".pose", false); !r) return r;
        if (Result<void> r = check_source(g.source, g.source_hash, gp); !r) return r;
        if (g.generator) {
            if (Result<void> r = validate_generator(*g.generator, gp + ".generator"); !r) return r;
        }
        if (g.members.empty()) return std::unexpected(at_path(gp + ".members", "a group needs at least one member"));

        for (std::size_t mi = 0; mi < g.members.size(); ++mi) {
            const SceneAsset& m = g.members[mi];
            const std::string mp = gp + ".members[" + dec(mi) + "]";
            if (m.name.empty()) return std::unexpected(at_path(mp + ".name", "must not be empty"));
            if (m.name.find('/') != std::string::npos) return std::unexpected(at_path(mp + ".name", "'" + m.name + "' must not contain '/'"));
            for (std::size_t j = 0; j < mi; ++j) {
                if (g.members[j].name == m.name) return std::unexpected(at_path(mp + ".name", "'" + m.name + "' is used twice in the group"));
            }
            const std::string world = g.name + "/" + m.name;
            bool taken = false;
            for (const std::string_view seen : objects) taken = taken || seen == world;
            for (const std::string& seen : world_names) taken = taken || seen == world;
            if (taken) return std::unexpected(at_path(mp + ".name", "the world name '" + world + "' is already taken"));
            world_names.push_back(world);
            if (Result<void> r = check_pose_at(m.pose, mp + ".pose", false); !r) return r;
            if (Result<void> r = check_asset_keys(m, mp, true); !r) return r;
            if (Result<void> r = detail::validate_asset(m, mp + " (a group member)", schema(kGroupsVersion)); !r) {
                return std::unexpected(Error{r.error().code, mp + ": " + r.error().context});
            }
        }
        for (std::size_t si = 0; si < g.spawns.size(); ++si) {
            const SceneSpawn& sp = g.spawns[si];
            const std::string sp_path = gp + ".spawns[" + dec(si) + "]";
            if (sp.name.empty()) return std::unexpected(at_path(sp_path + ".name", "must not be empty"));
            if (sp.name.find('/') != std::string::npos) return std::unexpected(at_path(sp_path + ".name", "'" + sp.name + "' must not contain '/'"));
            for (std::size_t j = 0; j < si; ++j) {
                if (g.spawns[j].name == sp.name) return std::unexpected(at_path(sp_path + ".name", "'" + sp.name + "' is used twice in the group"));
            }
            if (Result<void> r = check_pose_at(sp.pose, sp_path + ".pose", true); !r) return r;
        }
    }
    return {};
}

[[nodiscard]] Result<void> validate_views(const SceneDesc& scene) {
    constexpr float kPiF = 3.14159265f;
    for (std::size_t vi = 0; vi < scene.views.size(); ++vi) {
        const SceneView& v = scene.views[vi];
        const std::string vp = "views[" + dec(vi) + "]";
        if (v.name.empty()) return std::unexpected(at_path(vp + ".name", "must not be empty"));
        for (std::size_t j = 0; j < vi; ++j) {
            if (scene.views[j].name == v.name) return std::unexpected(at_path(vp + ".name", "'" + v.name + "' is used twice; view names are unique"));
        }
        if (!finite(v.pose.position) || !finite(v.pose.rotation)) return std::unexpected(at_path(vp + ".pose", "must be finite"));
        if (!unit(v.pose.rotation)) return std::unexpected(at_path(vp + ".pose.orientation", "must be a unit quaternion"));
        if (!(v.fov_y > 0.0f && v.fov_y < kPiF)) return std::unexpected(at_path(vp + ".fov_y", "must be in (0, pi) radians"));
        if (v.follow) {
            bool known = false;
            for (const SceneVehicle& veh : scene.vehicles) known = known || veh.name == v.follow->vehicle;
            if (!known) return std::unexpected(at_path(vp + ".follow.vehicle", "unknown vehicle '" + v.follow->vehicle + "'"));
            if (!finite(v.follow->offset.position) || !finite(v.follow->offset.rotation)) return std::unexpected(at_path(vp + ".follow.offset", "must be finite"));
            if (!unit(v.follow->offset.rotation)) return std::unexpected(at_path(vp + ".follow.offset.orientation", "must be a unit quaternion"));
        }
    }
    return {};
}

}  // namespace

Result<void> validate_scene(const SceneDesc& scene) {
    if (scene.name.empty()) {
        return std::unexpected(invalid("scene name must not be empty"));
    }

    // --- the world reference (SCN-001) -------------------------------------
    const std::string& file = scene.world.file;
    if (file.empty()) {
        return std::unexpected(invalid("scene world.file must name the world file"));
    }
    if (const std::string problem = detail::relative_path_problem(file, "scene"); !problem.empty()) {
        return std::unexpected(invalid("scene world.file '" + file + "' " + problem));
    }

    // --- materials: the world palette's rules (validate_material, the one
    // definition), plus unique names (SCN-004), shared with the object file --
    if (Result<void> r = detail::validate_materials(scene.materials, "scene material"); !r) {
        return r;
    }

    // --- models (SCN-009): the model block's rules, shared with the model
    // file, then unique names -------------------------------------------------
    for (std::size_t i = 0; i < scene.models.size(); ++i) {
        const vehicles::ModelType& m = scene.models[i];
        if (Result<void> r = detail::validate_model(m, schema(kPartsVersion), "scene"); !r) {
            return r;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (scene.models[j].name == m.name) {
                return std::unexpected(invalid("duplicate model name '" + m.name + "'"));
            }
        }
    }

    // Asset and vehicle names share one namespace (SCN-004): both are objects
    // in the editor's hierarchy.
    std::vector<std::string_view> objects;
    objects.reserve(scene.assets.size() + scene.vehicles.size());
    const auto claim = [&](const std::string& name) -> Result<void> {
        for (const std::string_view seen : objects) {
            if (seen == name) {
                return std::unexpected(invalid("name '" + name +
                                               "' is used twice; names are unique across assets and "
                                               "vehicles together"));
            }
        }
        objects.push_back(name);
        return {};
    };

    // --- assets: the asset block's rules, shared with the object file. A
    // name is claimed before them, so a scene names a reused name first, as
    // it always has; an empty one is validate_asset()'s to refuse. -----------
    for (std::size_t i = 0; i < scene.assets.size(); ++i) {
        const SceneAsset& a = scene.assets[i];
        if (!a.name.empty()) {
            if (Result<void> r = claim(a.name); !r) {
                return r;
            }
        }
        if (Result<void> r = detail::validate_asset(a, "scene asset " + dec(i), schema(kSceneFileOldestVersion)); !r) {
            return r;
        }
        if (Result<void> r = check_asset_keys(a, "assets[" + dec(i) + "]", false); !r) {
            return r;
        }
    }

    // --- vehicles ----------------------------------------------------------
    for (std::size_t i = 0; i < scene.vehicles.size(); ++i) {
        const SceneVehicle& v = scene.vehicles[i];
        if (v.name.empty()) {
            return std::unexpected(invalid("scene vehicle " + dec(i) + " has no name"));
        }
        if (Result<void> r = claim(v.name); !r) {
            return r;
        }
        const std::string where = "vehicle '" + v.name + "': ";

        bool declared = false;
        for (const vehicles::ModelType& m : scene.models) {
            declared = declared || m.name == v.model;
        }
        if (!declared) {
            return std::unexpected(
                invalid(where + "unknown model '" + v.model + "'; the scene declares no model of that name"));
        }

        const VehicleSpawn& s = v.start;
        if (!finite(s.pos) || !finite(s.orient) || !finite(s.vel) || !finite(s.omega_body)) {
            return std::unexpected(invalid(where + "start must be finite"));
        }
        if (!unit(s.orient)) {
            return std::unexpected(invalid(where + "start orientation must be a unit quaternion"));
        }
        if (!finite(s.rotor_omega) || !(s.rotor_omega >= 0.0f)) {
            return std::unexpected(invalid(where + "start rotor_omega must be finite and >= 0"));
        }
    }

    // --- groups (scene v7): after the assets and vehicles, whose names they may not take -------
    if (Result<void> r = validate_groups(scene, objects); !r) {
        return r;
    }

    // --- airflow regions (N5b): each one's rules, then no two fixed regions
    // sharing volume ("nothing couples two grids"). Follow regions move with
    // their vehicles: their meeting is resolve()'s. --------------------------
    for (std::size_t i = 0; i < scene.airflow.size(); ++i) {
        const SceneAirflowRegion& r = scene.airflow[i];
        if (r.name.empty()) {
            return std::unexpected(invalid("airflow region " + dec(i) + " has no name"));
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (scene.airflow[j].name == r.name) {
                return std::unexpected(invalid("duplicate airflow region name '" + r.name + "'"));
            }
        }
        if (Result<void> ok = validate_region(scene, i); !ok) {
            return ok;
        }
    }
    for (std::size_t i = 0; i < scene.airflow.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            const SceneAirflowRegion& a = scene.airflow[j];
            const SceneAirflowRegion& b = scene.airflow[i];
            if (a.kind == AirflowKind::fixed && b.kind == AirflowKind::fixed && overlap(a, b)) {
                return std::unexpected(invalid("airflow regions '" + a.name + "' and '" + b.name +
                                               "' overlap; nothing couples two grids"));
            }
        }
    }

    // --- views (scene v7), last: a follow view names a vehicle -----------------------------
    return validate_views(scene);
}

Result<SceneDesc> scene_from_yaml(std::string_view yaml_text, const std::filesystem::path& base_dir) {
    Result<SceneDesc> scene = parse_text(yaml_text, base_dir);
    if (!scene) return scene;
    if (Result<void> r = validate_scene(*scene); !r) {
        return std::unexpected(r.error());
    }
    return scene;
}

Result<std::string> scene_to_yaml(const SceneDesc& scene) {
    if (Result<void> r = validate_scene(scene); !r) {
        return std::unexpected(r.error());
    }
    // The text names a mesh part's sidecar and never holds the mesh, so a
    // mesh part needs its name here (CORE-6). save_mesh_file() writes it.
    for (const vehicles::ModelType& m : scene.models) {
        if (Result<void> r = detail::check_model_writable(m, "scene"); !r) {
            return std::unexpected(r.error());
        }
    }
    try {
        return emit(scene);
    } catch (const std::exception& e) {
        return std::unexpected(Error{Code::internal, std::string("scene file emission failed: ") + e.what()});
    }
}

Result<SceneDesc> load_scene_file(const std::filesystem::path& path) {
    std::string text;
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            return std::unexpected(Error{Code::io_error, "cannot open scene file '" + path_text(path) + "'"});
        }
        text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        if (in.bad()) {
            return std::unexpected(Error{Code::io_error, "failed reading scene file '" + path_text(path) + "'"});
        }
    } catch (const std::exception& e) {
        return std::unexpected(
            Error{Code::io_error, "failed reading scene file '" + path_text(path) + "': " + e.what()});
    }

    // A mesh part's sidecar is relative to the scene file's directory, "."
    // for a bare file name.
    const std::filesystem::path base_dir = path.has_parent_path() ? path.parent_path() : std::filesystem::path(".");
    Result<SceneDesc> scene = scene_from_yaml(text, base_dir);
    if (!scene) {
        return std::unexpected(Error{scene.error().code, path_text(path) + ": " + scene.error().context});
    }
    return scene;
}

Result<uint64_t> world_hash(const WorldDesc& world) {
    const Result<std::string> text = world_to_yaml(world);
    if (!text) return std::unexpected(text.error());
    return rng::fnv1a64(*text);
}

Result<uint64_t> region_identity(const SceneAirflowRegion& region) {
    try {
        std::string text = "region_identity\n";
        emit_region(text, region);
        return rng::fnv1a64(text);
    } catch (const std::exception& e) {
        return std::unexpected(Error{Code::internal, std::string("region_identity failed: ") + e.what()});
    }
}

}  // namespace spade::scene
