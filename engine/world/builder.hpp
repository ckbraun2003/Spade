#pragma once

// ---------------------------------------------------------------------------
// WorldBuilder and WorldDesc (engine design D7, spec section 8 "Worlds & the
// file format").
//
// WorldBuilder is the authoring path for a static world: fluent SDF adds, named
// spawn points, the environment, and per-world capacities. build() validates
// and returns an immutable-by-convention WorldDesc -- a plain value struct with
// no engine state and no I/O attached. The versioned YAML world file (S5)
// serializes exactly this product and loads back through the same validation.
//
// FLUENT + ERRORS: the adders return *this so a world reads as one expression,
// which leaves nowhere to return an Error mid-chain. The builder therefore
// records the FIRST authoring error it sees (a degenerate rotation, a
// non-positive scale) and every validation failure is reported by build().
// Nothing is thrown -- no exceptions cross a Spade boundary.
//
// SDF ADDS ARE POSTFIX: a primitive adder pushes one node; an operator adder
// pops two and pushes one. A gate is
//     .torus(1.5f, 0.15f, ring_pose).box(post, left).union_().box(post, right).union_()
// and build() rejects any sequence that does not reduce to exactly one value.
// ---------------------------------------------------------------------------

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "core/error.hpp"
#include "core/geodesy.hpp"
#include "world/sdf.hpp"

namespace spade {

// Authoring-side pose for an SDF node: rigid + UNIFORM scale. Non-uniform
// scale is deliberately unrepresentable -- it destroys the metric of a distance
// field (see SdfTransform in sdf.hpp).
struct SdfPose {
    glm::vec3 position{0.0f};
    glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};  // (w, x, y, z); normalized by the builder
    float scale = 1.0f;
};

// The SdfTransform a primitive placed at `pose` gets: WorldBuilder's own
// arithmetic, public so the scene composer (spade::scene) poses an asset bit for
// bit as the builder poses a primitive.
//
// THE IDENTITY POSE IS SdfTransform{} EXACTLY -- the builder's transform 0, whose
// translation is +0. The analytic path below would give -(m * 0) = -0 there, and
// config_hash folds those bytes, so the identity (compared with ==, so a -0
// position counts) is returned before any arithmetic.
//
// Otherwise, in this order: invalid_argument for a non-finite position, scale or
// quaternion length; for a scale <= 0 (uniform scale only); for a zero-length
// quaternion. Then the transform is built analytically, never via glm::inverse:
// inv(T * R * S) = (1/s) R^T * translate(-position), with the rotation divided by
// its length first. Compiled under spade_fp_strict, so no product is contracted.
[[nodiscard]] Result<SdfTransform> transform_of(const SdfPose& pose);

// Moved down from scene/compose.hpp, verbatim (CORE-7): vehicles/ poses a
// model's parts with it, and vehicles/ may not include scene/. spade::scene
// still names it through a using-declaration, so every qualified call compiles
// unchanged.
//
// Poses an asset's collider transform by the asset's own transform, as
// transform_of(asset.pose) gives it. A world point goes into the asset's frame
// and then into the collider's, so world_to_local is collider x asset, and
// the distance scales multiply.
//
// Two exact short-cuts, because a 4x4 product is not bitwise
// identity-preserving ((-0)*1 + (+0) is +0, and config_hash folds bytes):
//   (a) an asset transform that is exactly the identity returns the collider
//       unchanged;
//   (b) a collider transform that is exactly the identity returns the asset's
//       transform verbatim, so a one-primitive asset gets exactly the bytes
//       WorldBuilder gives that primitive at the asset's pose.
// "Exactly the identity" compares values, so a -0 entry counts as 0, as it
// does in a transform built analytically from a zero position.
[[nodiscard]] SdfTransform compose_transform(const SdfTransform& collider, const SdfTransform& asset_pose);

// A named pose in the world. Spawn points are how a scenario says "put the
// vehicle here" without hard-coding coordinates in the caller.
struct SpawnPoint {
    std::string name;
    glm::vec3 position{0.0f};
    glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
};

// Per-world environment (spec D6). Y-up, metres, SI -- the same frame the SDF
// primitives' local axes assume. The Dryden turbulence state that rides on
// `seed` lives in the Medium implementation (S4), not here.
struct Environment {
    glm::vec3 gravity{0.0f, -9.80665f, 0.0f};
    glm::vec3 wind{0.0f};
    float air_density = 1.225f;    // kg/m^3
    float temperature_k = 288.15f; // K
    uint64_t seed = 0;
};

// Fixed per-world capacities (spec section 4). Allocation is done once at world
// creation and never grows mid-run, so these must all be stated up front and
// must all be > 0.
struct Capacities {
    uint32_t bodies = 0;
    uint32_t force_elements = 0;
    uint32_t sensors = 0;
    uint32_t contacts = 0;
    // The camera sensor kind's declarations (rendering/camera-sensor-design section 11 item 2): how many cameras the world holds and the pixels a frame of them may
    // total. Both default to 0 and 0 means none: a world that does not use a camera allocates nothing for it, its file does not mention them, and its config
    // hash does not fold them. They come as a pair (cameras without a pixel budget, or a budget without cameras, is refused).
    uint32_t cameras = 0;
    uint32_t camera_pixels = 0;
    // The camera's keypoint channel (section 11a): G groups of P points a camera frame carries (4 for KAT's gates). Both default to 0 and allocate nothing; they
    // come as a pair like the two above, and the config hash folds them only when either is non-zero.
    uint32_t keypoint_groups = 0;
    uint32_t keypoints_per_group = 0;
};

// ---------------------------------------------------------------------------
// Materials, lighting and props (schema v2, S7a task W1). All three are
// RENDER-ONLY -- like visual_refs above, physics never reads them, no pass,
// no digest (sim/world_set.cpp's config_hash), no snapshot touches them, and
// two worlds differing only here replay a restored blob identically.
// ---------------------------------------------------------------------------

// Named shading model for a material, so a consumer (S7a task R6) branches on
// a name rather than inventing its own spelling for an integer. Underlying
// type fixed at uint32_t for the same reason SdfPrim/SdfOp are: it round-trips
// through a file and a validated-enum check rather than being UB to cast back.
enum class MaterialShading : uint32_t {
    lambert = 0,   // diffuse, lit by LightingDesc's sun + ambient
    unlit = 1,     // base_color verbatim, no lighting applied
    emissive = 2,  // base_color treated as emitted radiance
};
inline constexpr uint32_t kMaterialShadingCount = 3;

// One named surface appearance. `name` must be non-empty -- the same rule
// visual_refs entries and PropDesc::mesh_ref already carry, for the same
// reason (an empty string names nothing and is always a mistake); it is NOT
// required to be unique, since materials are referenced by INDEX
// (node_materials, PropDesc::material), never looked up by name the way a
// spawn point is. `base_color`'s alpha lane counts only on a draw item flagged
// `DrawItem::see_through` (RND-11, L47): the renderer blends that item src-over with
// the resolved alpha. An unflagged item is opaque whatever its alpha. materials[0]
// -- the default -- always exists once a WorldDesc has passed validate_world_desc() (WorldBuilder::build() and the world-file
// loader both guarantee it, inserting this very default when the caller never
// added one), so `node_materials`/`PropDesc::material`'s default value of 0
// always resolves to something.
//
// `base_color` DEFAULTS TO A LIGHT NEUTRAL GREY, NOT WHITE (Task VQ-A,
// rulings SR-33/SR-35 -- the user's CK-2 verdict, "the rendering is pretty
// horrible", measured as 70.6-79.9% of a shipped frame clipping to pure
// (255,255,255)). shade_vertex_color()'s (render/scene.hpp) lambert term is
// `base * (ambient + sun*N.L)`: a WHITE base has zero headroom, because
// `ambient(0.1) + sun(1.0)*N.L` alone exceeds 1.0 the instant `N.L > 0.9` --
// every near-vertical-to-the-sun surface clips, independent of how the sun
// is angled. 0.8 leaves the same worst case (`N.L == 1`, the sun directly
// aligned with a surface's normal) at `0.8 * 1.1 = 0.88`, comfortably under
// 1.0 -- headroom that survives regardless of what LightingDesc::sun_color/
// sun_intensity/ambient_color a world author later dials in, not merely
// under today's values. DO NOT "fix" this back to white: a white default
// is what produced the blown-out look CK-2 flagged, and raising
// ambient_color instead (the OTHER tempting fix) would lift the shadow
// floor without touching this ceiling, flattening contrast further rather
// than restoring headroom -- see task-VQ-A-brief.md and LightingDesc::
// sun_direction's own comment below for the matching light-angle half of
// this fix.
// A procedural surface pattern on a material (world file schema v5, O168): the world file's `pattern:` mapping, by world position, RENDER-ONLY like the rest
// of MaterialDesc. The kinds' order is the file's and Rendering's (checker, stripes, asphalt, grass). `contrast` and `seed` apply to asphalt and grass,
// `axis` (0 x, 1 y, 2 z) to stripes and grass; a kind a field does not apply to holds that field's default, which the file reader enforces by refusing the
// key and validate_material() by refusing the value. Colours are linear 0..1, no alpha. Rendering copies this into its own render::SurfacePattern.
// The highest render layer a prop can be put on (layer 0 is the ground grid's and is not a prop's).
inline constexpr uint32_t kMaxPropLayer = 31;

enum class SurfacePatternKind : uint8_t { checker = 0, stripes = 1, asphalt = 2, grass = 3, carbon = 4 };

inline constexpr uint32_t kSurfacePatternKindCount = 5;

struct SurfacePatternDesc {
    SurfacePatternKind kind = SurfacePatternKind::checker;
    glm::vec3 colour_a{0.0f};
    glm::vec3 colour_b{0.0f};
    float scale_m = 1.0f;    // metres, finite, > 0
    float contrast = 1.0f;   // 0..1; asphalt and grass only
    uint32_t seed = 0;       // asphalt and grass only
    uint32_t axis = 0;       // 0 x, 1 y, 2 z; stripes and grass only
};

// PBR-lite (world file schema v6): metallic 0..1 and roughness 0.04..1, both finite. Render-only: nothing here reaches a collider, a digest or a snapshot.
struct PbrDesc {
    float metallic = 0.0f;
    float roughness = 1.0f;
};

// The lowest roughness a PbrDesc may hold.
inline constexpr float kMinRoughness = 0.04f;

struct MaterialDesc {
    std::string name = "default";
    glm::vec4 base_color{0.800000012f, 0.800000012f, 0.800000012f, 1.0f};
    MaterialShading shading = MaterialShading::lambert;
    std::optional<SurfacePatternDesc> pattern{};  // schema v5; absent is every world before it, to the byte
    std::optional<PbrDesc> pbr{};                 // schema v6; absent is every world before it, to the byte
};

// Per-world lighting: one directional sun plus a flat ambient term and a two-
// colour sky gradient (R6 draws the sky as a vertical zenith->horizon blend
// and an analytic ground from these fields; a lighting struct without them
// would force R6 to hardcode a look no world file could ever change).
// `sun_direction` points FROM the scene TOWARD the sun (the direction light
// arrives from, not the direction it travels); need not be pre-normalized --
// R6 normalizes it, the same convention SdfPose's rotation already uses for
// authoring convenience.
//
// DEFAULTS TO AN ELEVATED, OFF-AXIS SUN, NOT STRAIGHT OVERHEAD (Task VQ-A --
// see MaterialDesc::base_color's own comment for the matching exposure half
// of this fix). A straight-overhead sun (the old `(0,1,0)` default) is the
// worst possible angle for a single directional light: it maximises N.L on
// every horizontal (ground) surface to exactly 1 -- the clipping case
// above, at its worst -- while simultaneously flattening every VERTICAL
// surface to N.L == 0 everywhere, so every wall in a shipped world sat on
// the bare ambient floor with no shading gradient at all, regardless of
// which way it faced. `(0.4, 0.8, 0.6)` keeps the sun high (a ground plane
// still reads as clearly "lit from above", not raking or dim) while giving
// it real horizontal components on TWO axes -- unequal (0.4 vs 0.6) so two
// vertical faces at different angles to the sun shade to genuinely
// different values instead of only ever discriminating one cardinal
// direction. DO NOT move this back to straight overhead: that is the exact
// authoring choice CK-2's verdict is about.
struct LightingDesc {
    glm::vec3 sun_direction{0.400000006f, 0.800000012f, 0.600000024f};
    glm::vec3 sun_color{1.0f, 1.0f, 1.0f};
    float sun_intensity = 1.0f;
    glm::vec3 ambient_color{0.100000001f, 0.100000001f, 0.100000001f};
    glm::vec3 sky_zenith{0.300000012f, 0.5f, 0.800000012f};
    glm::vec3 sky_horizon{0.800000012f, 0.850000024f, 0.899999976f};
};

// A render-only mesh placement: not part of the collision SDF (spawns and SDF
// nodes cover physics), just a mesh reference, a pose (SdfPose -- the same
// authoring-side pose type an SDF primitive uses) and a material index.
struct PropDesc {
    std::string mesh_ref;
    SdfPose pose;
    uint32_t material = 0;
    // The render layer (world file schema v5, H1b): 0 is UNSET, a prop on no layer, drawn whatever the render call's layer mask says (every world before v5,
    // written as nothing). 1..31 is explicit: the prop draws iff that bit of the mask is set. Layer 0 is the ground grid's (Spade-reserved), so a prop cannot
    // be put on it: validate_world_desc() refuses a value above 31 and the file reader refuses `layer: 0`, both by path.
    uint8_t layer = 0;
};

// The builder's product: everything needed to instantiate one world, and
// nothing else. Pure value semantics -- copyable, movable, no owned resources
// (so rule-of-zero, not rule-of-five).
struct WorldDesc {
    std::string name;
    SdfProgram sdf;
    std::vector<SpawnPoint> spawns;
    Environment environment{};
    Capacities capacities{};

    // RENDER-ONLY references (meshes the presentation layer resolves).
    // Physics never reads these -- no pass, no digest, no snapshot touches
    // them -- and validation asks only that each one is a mesh_ref
    // (world/mesh_ref.hpp, N3), as a prop's mesh_ref and a scene visual's are:
    // Rendering's resolver looks every one up as a mesh. Before N3 any
    // non-empty string passed. They live here rather than in a parallel side
    // table because the world file is one document: a world's visuals travel
    // with the world that owns them, and a loader that dropped them would not
    // round-trip.
    std::vector<std::string> visual_refs;

    // Material palette, world lighting and mesh props (schema v2). See the
    // struct comments above; all three are render-only, same as visual_refs.
    // validate_world_desc() guarantees materials is never empty once this
    // WorldDesc has been validated.
    std::vector<MaterialDesc> materials;
    LightingDesc lighting{};
    std::vector<PropDesc> props;

    // The world's geodetic ANCHOR (L85 SP-2): the WGS84 latitude, longitude and ellipsoid height of world (0, 0, 0), with the axes x east,
    // y up, z south. Empty (every world today) means a plain world: nothing about it changes, in its file, its config_hash or its
    // snapshots. A set anchor is world configuration, validated by validate_world_desc() (core/geodesy.hpp's limits), written to the
    // world file as `anchor:` (schema version 3, only when set), folded into config_hash and into ReplayConfig's anchor identity only
    // when set, and read back by Simulation::world_anchor() and poll_gnss_geodetic().
    std::optional<geo::Geodetic> anchor;

    // Spawn names are unique in a validated WorldDesc, so this is unambiguous.
    // Returns nullptr when there is no such spawn point.
    [[nodiscard]] const SpawnPoint* find_spawn(std::string_view spawn_name) const noexcept;
};

// ---------------------------------------------------------------------------
// THE ONE VALIDATION. Everything that can produce a WorldDesc runs exactly
// this function -- WorldBuilder::build() (construct, then validate, then move
// out) and the YAML loader (world/world_file.hpp: parse, then validate). The
// engine design's "parse -> same validation -> WorldDesc" is a fact about this
// call, not a promise two code paths make separately and drift apart on.
//
// A THIRD call site exists for the same reason: world/world_ref.hpp's
// resolve_world() accepts a WorldRef whose desc alternative may hold a
// WorldDesc that reached the caller some OTHER way -- a test fixture, a
// generated scene, a hand-assembled aggregate -- and did not necessarily
// pass through either producer above. resolve_world() validates that copy
// itself (S5 final-review fix wave, I5) before handing it on, which is what
// keeps "one validation" true for every WorldDesc an engine consumer can
// actually reach through the sanctioned WorldRef path, not only the two that
// build one from scratch.
//
// On success returns the SDF program's peak evaluation-stack depth, exactly as
// SdfProgram::validate() does (0 for a program with no nodes).
//
// Codes:
//   invalid_argument  -- capacity == 0, unnamed/duplicate spawn point,
//                        non-finite or non-unit spawn pose, non-finite
//                        environment, an empty visual reference or one that
//                        is not a mesh_ref (world/mesh_ref.hpp), malformed SDF
//                        postfix, bad node parameters, an empty materials
//                        palette, a material with an empty name or an
//                        unknown shading value, a non-finite material/
//                        lighting value, a zero lighting.sun_direction, a
//                        prop with an empty mesh_ref, one that is not a
//                        mesh_ref, or a non-finite/non-unit/non-positive
//                        pose, or a materials/node_materials/prop material
//                        index out of range
//   capacity_exceeded -- SDF program deeper than kMaxSdfDepth
//
// It does NOT normalize anything. A loader that re-normalized a spawn
// quaternion would perturb its last bit and break the file's round trip; the
// builder normalizes at authoring time instead, and this only checks.
// ---------------------------------------------------------------------------
[[nodiscard]] Result<uint32_t> validate_world_desc(const WorldDesc& desc);

// One material's own rules, the single definition validate_world_desc() and
// the scene file's validate_scene() both apply (TD-9): a non-empty name, a
// finite base_color, a known shading. invalid_argument whose context starts
// with `label` ("material 3", "scene material 0"). Uniqueness is the caller's:
// a world indexes its palette, a scene names its materials.
[[nodiscard]] Result<void> validate_material(const MaterialDesc& material, std::string_view label);

// ---------------------------------------------------------------------------
// WorldBuilder
// ---------------------------------------------------------------------------
class WorldBuilder {
public:
    WorldBuilder();

    // --- world-level -------------------------------------------------------
    WorldBuilder& name(std::string world_name);
    WorldBuilder& environment(const Environment& env);
    WorldBuilder& capacities(const Capacities& caps);
    WorldBuilder& spawn(std::string spawn_name, glm::vec3 position,
                        glm::quat orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f));

    // A render-only reference carried with the world (WorldDesc::visual_refs):
    // a mesh_ref (world/mesh_ref.hpp). Rejected empty here; build() refuses one
    // the rule does not accept, as it does a prop's.
    WorldBuilder& visual(std::string ref);

    // --- SDF primitives (each pushes one node) -----------------------------
    // `normal` is normalized here; the plane is the half-space dot(p,n) <= offset.
    WorldBuilder& plane(glm::vec3 normal, float offset, const SdfPose& pose = {});
    WorldBuilder& sphere(float radius, const SdfPose& pose = {});
    WorldBuilder& box(glm::vec3 half_extents, const SdfPose& pose = {});
    WorldBuilder& cylinder(float radius, float half_height, const SdfPose& pose = {});
    WorldBuilder& capsule(float radius, float half_height, const SdfPose& pose = {});
    WorldBuilder& torus(float major_radius, float minor_radius, const SdfPose& pose = {});
    WorldBuilder& heightfield(float amplitude, glm::vec2 frequency, float base_height,
                              const SdfPose& pose = {});

    // --- SDF operators (each pops two nodes, pushes one) -------------------
    WorldBuilder& union_();      // trailing underscore: `union` is a keyword
    WorldBuilder& intersect();
    WorldBuilder& subtract();    // "a minus b": the operand added SECOND is removed
    WorldBuilder& smooth_union(float k);

    // --- materials, lighting, props (schema v2) -----------------------------
    // Appends a material and returns *this; its index is materials().size()-1
    // on the desc build() would produce (i.e. one past every material() call
    // so far), which is what material_for_last_node()/prop() take.
    WorldBuilder& material(MaterialDesc m);
    WorldBuilder& lighting(const LightingDesc& light);
    // Rejected empty mesh_ref; `pose` is normalized the same way an SDF
    // primitive's pose is (see plane()/sphere()/... above).
    WorldBuilder& prop(std::string mesh_ref, const SdfPose& pose, uint32_t material = 0);
    // Sets the material index of the SDF node most recently pushed by a
    // primitive or operator adder above. Growing node_materials to
    // nodes.size() lazily (filling earlier slots with the default, index 0)
    // is this call's job, not build()'s -- see sdf.hpp's node_materials note.
    WorldBuilder& material_for_last_node(uint32_t material_index);
    // Sets the object label (sdf.hpp's node_labels) of the SDF node most recently pushed, 0 = unlabelled. Grows node_labels to nodes.size() lazily,
    // as material_for_last_node does, and later pushes keep it in lockstep. A composed object (a union of primitives) labels every primitive of it
    // with the one label; an operator's own label is accepted and never read (sdf_hit_label resolves a hit to a leaf).
    WorldBuilder& label_for_last_node(uint16_t label);

    // --- product -----------------------------------------------------------
    // Construct, then validate_world_desc(), then hand the world over. The
    // first recorded authoring error (if any) is reported ahead of validation,
    // because it names the offending CALL, which a check on the finished
    // product no longer can. See validate_world_desc() above for the codes.
    [[nodiscard]] Result<WorldDesc> build() const;

private:
    uint32_t add_transform(const SdfPose& pose);
    void push_primitive(SdfPrim kind, const glm::vec4& params, const SdfPose& pose);
    void push_op(SdfOp op, const glm::vec4& params);
    void fail(std::string context);

    WorldDesc desc_{};
    std::optional<Error> error_{};
};

}  // namespace spade
