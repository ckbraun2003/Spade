#pragma once

// ---------------------------------------------------------------------------
// The render target/camera contract (S7a Task 0). Every later task in the
// Spade Rendering & Scene Representation program depends on these exact
// names -- this header is the seam between whatever drives a frame (the
// viewer, a training harness, a future headless renderer) and the module
// that draws into a caller-owned pixel buffer.
//
// PA-1: RenderTarget never owns its pixel memory. `pixels` is a non-owning
// view over a buffer the CALLER allocates and keeps alive for the call --
// no allocation, no lifetime surprise, on the render module's side.
//
// PA-4: RenderOptions::overlays gates presentation-only annotations (ground
// grid, world bounds, spawn markers) that are never part of the physics
// digest and never feed anything downstream of a frame.
// ---------------------------------------------------------------------------

#include <cmath>
#include <string_view>
#include <cstdint>
#include <span>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include "core/error.hpp"
#include "render/transfer_function.hpp"  // ColourMapId, for DepthRange

namespace spade::render {

enum class PixelFormat : uint32_t { bgrx8 = 1 };

struct RenderTarget {                 // caller owns the memory (PA-1)
    std::span<uint8_t> pixels;        // exactly stride * height bytes
    uint32_t width = 0, height = 0, stride = 0;   // stride == width * 4
    PixelFormat format = PixelFormat::bgrx8;
};

struct Camera {
    glm::vec3 position{0.0f};
    glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};  // local->world, wxyz
    float fov_y_radians = 1.0471975511965976f;      // 60 deg
    float near_plane = 0.1f, far_plane = 1000.0f;
};

// `velocity` (24th spec SL9c, Plan A Task 10) closes the v1 RenderVelocity /
// Velocity.frag row of the transfer register. APPENDED, never renumbered: the
// three existing values are what every render golden and every saved
// RenderOptions already means by 0/1/2.
//
// `depth` and `normals` are SENSOR modes (N13; docs/design/rendering/plans/
// 2026-10-20-sensor-views-design.md), appended the same way. They draw the
// scene's geometry as DATA -- no lighting, shadow, atmosphere, sky, grid or
// overlay -- and a pixel no surface covers is black. depth: each surface's
// view-space depth in metres (the planar depth an RGB-D camera reports)
// through RenderOptions::depth. normals: its unit world-space outward normal
// n as RGB (n + 1) / 2. segmentation: each item flat in its label's colour
// (render/segmentation.hpp), by RenderOptions::segment_by.
enum class DrawMode : uint32_t {
    shaded = 0,
    wireframe = 1,
    raymarch = 2,
    velocity = 3,
    depth = 4,
    normals = 5,
    segmentation = 6,
};

// DrawMode::segmentation's grain: each object one colour, or each part its
// own (an item with no part label takes its object's).
enum class SegmentBy : uint32_t { objects = 0, parts = 1 };

// DrawMode::depth's colours: view-space depth over [near_m, far_m] through a
// colour map, clamped to the range's ends. Not the camera's clip planes.
struct DepthRange {
    float near_m = 0.1f;
    float far_m = 20.0f;
    ColourMapId colours = ColourMapId::viridis;
};

// Whether `mode` draws the geometry as data (depth, normals, segmentation).
[[nodiscard]] constexpr bool is_sensor_mode(DrawMode mode) noexcept {
    return mode == DrawMode::depth || mode == DrawMode::normals || mode == DrawMode::segmentation;
}

// A sensor mode's name, as both backends' refusals give it; "" for any other.
[[nodiscard]] constexpr std::string_view sensor_mode_name(DrawMode mode) noexcept {
    switch (mode) {
        case DrawMode::depth: return "depth";
        case DrawMode::normals: return "normals";
        case DrawMode::segmentation: return "segmentation";
        default: return "";
    }
}

// Whether `range` can colour depth: finite, from 0 m, and not empty. The one
// rule (TD-9): both backends and apply_view() refuse in its words.
[[nodiscard]] inline Result<void> validate_depth_range(const DepthRange& range) {
    if (!(std::isfinite(range.near_m) && std::isfinite(range.far_m) && range.near_m >= 0.0f &&
          range.far_m > range.near_m)) {
        return std::unexpected(Error{Code::invalid_argument,
                                     "the depth range must be finite, start at 0 m or more, and end past its start"});
    }
    if (static_cast<uint32_t>(range.colours) >= kColourMapCount) {
        return std::unexpected(Error{Code::invalid_argument, "the depth range's colours are not a ColourMapId"});
    }
    return {};
}

// Parameters for the INFINITE ANALYTIC ground grid (Phase C). The functions
// that consume these live in scene.hpp, beside sky_gradient_color, because
// both render paths must call ONE of them on the ONE ray each reconstructs.
struct GroundGridParams {
    float spacing = 1.0f;            // metres between lines
    float line_half_width = 0.012f;  // half-width at the camera, world units
    float width_growth = 0.04f;      // per metre; keeps lines ~constant on screen
    float fade_distance = 60.0f;     // metres at which the grid is half faded
    glm::vec3 color{0.353f, 0.353f, 0.353f};  // the v1 overlay grid's 90/255
};

struct RenderOptions {
    DrawMode mode = DrawMode::shaded;
    bool shadows = true;
    bool overlays = true;             // ground grid, bounds, spawn markers (PA-4)

    // THE INFINITE ANALYTIC GROUND GRID. ⚠ DISTINCT FROM `overlays`'s +/-10 m
    // SEGMENT GRID, WHICH STAYS: that one is drawn as line segments after
    // geometry and is the ONLY grid wireframe mode has, because wireframe has
    // no analytic ground for this one to sit on. Two mechanisms, one word --
    // say which you mean.
    //
    // Gated to DrawMode::shaded by the same argument ruling SR-22 makes about
    // the analytic ground itself: a filled surface under wireframe is a
    // mode-contract violation.
    // ⚠⚠ DEFAULT OFF, AND THE DEFAULT IS THE DECISION -- MEASURED, NOT CHOSEN.
    // Turning it on by default moved three tests, and two of them are a real
    // invariant rather than a stale golden:
    //
    //   RenderShading.TessellatedAndAnalyticGroundAgreeAcrossTheHardHorizonSeam
    //   ShadowPerspectiveCorrectness.MeshReceiverMatchesExactAnalyticGround...
    //
    // Both assert the ANALYTIC ground agrees with a TESSELLATED MESH ground.
    // The grid is analytic-only, so gridding it makes the two disagree BY
    // CONSTRUCTION -- correctly. That is not a golden to regenerate; it is a
    // genuine gap, and closing it means deciding whether a tessellated ground
    // carries the grid too. That decision is not this task's.
    //
    // The third (RasterGolden.ShadowedGroundWithCasterMatchesCommittedManifest)
    // IS just a golden -- and it cannot be promoted tonight: regeneration
    // requires the gcc cross-check (standing rule 4) and Docker is down. A
    // default that leaves goldens red with NO PATH TO GREEN is not a default.
    //
    // So the ENGINE ships it off and the SANDBOX turns it on. That is also the
    // better reading of the ask: "the default render WORLD" is the scene the
    // reference application opens into, not every consumer's RenderOptions.
    // Every other consumer keeps the pixels it has.
    bool ground_grid = false;
    GroundGridParams ground_grid_params{};

    // SR-17a's atmospheric horizon term. DEFAULT 0 = OFF, and that is not a
    // preference: SR-17 CLAUSE 5 ("hard horizon, no fog") IS THE RULE IN FORCE
    // until section 16 of design-specs/spade/03-world-and-render.md supersedes
    // it. At 0, horizon_blend() returns the ground colour EXACTLY -- by its
    // blend form, not approximately -- so shipping this field changes no pixel
    // and moves no golden. The supersession is what turns it on.
    float horizon_blend_strength = 0.0f;
    float horizon_blend_onset = 45.0f;  // metres; where the term reaches half

    // F3: spawn markers are an AUTHORING affordance -- the editor picks them
    // (pickSpawnMarkerAt) to place a start position. Useful while authoring,
    // clutter while flying, and the user named them: a 0.3 m marker under a
    // 0.27 m aircraft is most of what "a big circle" meant, since from a
    // ground-level camera a flat quad foreshortens into a disc.
    //
    // Defaulted TRUE so every existing caller -- all of spade's own render
    // tests included -- keeps its current behaviour and its current goldens.
    // Only a caller that knows the sim is running turns it off; today that is
    // kathost_render, which uses tick != 0, because the editor's AUTHORING
    // handle is created disarmed and never stepped while the flying handle
    // steps every frame. That predicate is a property of how the editor
    // drives the host, so it is stated here rather than left implicit: if an
    // authoring handle ever starts stepping, this goes wrong quietly and
    // this comment is where to look.
    bool spawn_markers = true;

    // The speed, in m/s, that DrawMode::velocity paints as the top of its
    // ramp. Speeds above it clamp rather than wrap, so a fast outlier reads as
    // "at least this fast" instead of looping back through the slow colours.
    //
    // A DISPLAY NORMALISATION AND NOTHING ELSE. It never reaches physics, is
    // never registered state, and changing it cannot move a digest -- the
    // renderer reads simulation output, never the reverse.
    float velocity_scale_mps = 20.0f;

    DepthRange depth{};  // DrawMode::depth only
    SegmentBy segment_by = SegmentBy::objects;  // DrawMode::segmentation only

    // SOFT AND TIGHT SHADOWS (rendering/soft-shadows, after "the shadow is pixelated"). `shadows` still means on or
    // off; these two say how, and their defaults are the fix, so a host that leaves RenderOptions untouched gets it.
    // Last in the struct, so no existing designated initialiser moves.
    //   shadow_filter_texels: the width, in texels, of the area-weighted box a shadow edge is filtered with (a fixed
    //     number of taps in a fixed order, so it is deterministic): 0 is one texel, unfiltered, as before; 1 is
    //     bilinear (4 taps); 2 is 9. The result is a smooth fraction, not a step.
    //   dynamic_shadow_size: the side of the map the dynamic casters get of their own, fitted to their light-space
    //     footprint (shadow.hpp's build_focus_shadow_map()), so a drone's shadow keeps millimetre texels on a
    //     170 m world. 0: dynamics are folded into the world-fitted map's per-frame copy, as before. Bodies so far
    //     apart that their own map would be no finer than the world's fall back to folding, by themselves.
    float shadow_filter_texels = 1.0f;
    uint32_t dynamic_shadow_size = 1024;

    // D182 S1 (the lead approved the header, 2026-11-18). Last in the struct, so no designated initialiser moves; the defaults draw what was drawn before.
    //   slot: which of a scene's polyline slots this render draws (FlowPolyline::slots); 0 to 31, else invalid_argument by name. A host gives a policy
    //     camera a slot no overlay mask includes, so the camera sees the scene without the editor's lines.
    //   ui_scale: multiplies every capsule polyline's width and glow (a HiDPI display's scale): 0.25 to 8, else invalid_argument by name. A width of 0
    //     (the one-pixel line) stays one pixel; a scaled width over 64 px is refused by name.
    uint32_t slot = 0;
    float ui_scale = 1.0f;
    // H1: the layers this render draws, one bit a layer 0 to 31 (HudElement::layer; layer 0 is the ground grid). The host sets it in the options of the next call, one call being one camera
    // slot, so there is no renderer state. All bits (the default) draw everything, as before.
    uint32_t layer_mask = 0xFFFFFFFFu;
};

// invalid_argument, by name: a slot of 32 or more, a ui_scale that is not finite or not 0.25 to 8.
[[nodiscard]] Result<void> validate_line_options(const RenderOptions& options);

// Shared vocabulary lives HERE, not in scene.hpp: tessellate.hpp and csg_mesh.hpp
// both need Aabb, and scene.cpp includes both -- putting Aabb in scene.hpp would
// be an include cycle. Sentinels likewise precede every struct that defaults to them.
struct Aabb { glm::vec3 min{0.0f}, max{0.0f}; };
inline constexpr uint32_t kNoMaterial = 0xFFFFFFFFu;
inline constexpr uint32_t kNoMesh     = 0xFFFFFFFFu;
inline constexpr uint32_t kNoLabel    = 0xFFFFFFFFu;  // a DrawItem's, GroundPlane's or BodyPose's label: none

// Codes:
//   invalid_argument -- stride != width * 4, pixels.size() != stride * height,
//                       width == 0, height == 0, or an unrecognized format
[[nodiscard]] Result<void> validate_target(const RenderTarget&);  // stride/size/format sanity

}  // namespace spade::render
