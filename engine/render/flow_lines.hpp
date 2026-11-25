#pragma once

// ---------------------------------------------------------------------------
// flow_lines -- streamlines through a flow volume (airflow visualization
// plan section 4), the CPU reference.
//
// CLASSIC RK4 IN ARC LENGTH, dx/ds = u / |u|, at a fixed step: a quarter
// cell by default (the lead's Q4). Never adaptive, so every backend takes
// the same steps; adaptive stepping can come later as an opt-in. Points
// are evenly spaced along the line, whatever the speed. Velocity is
// sampled by render/flow_sample.hpp's one rule (cell-centred trilinear).
//
// Each seed traces backward and forward. Each direction ENDS FOR A REASON
// IT RECORDS (L6): leaving the volume's box, stagnation (|u| under the
// floor at any RK4 stage), a no-data sample at any stage, or the step
// budget. A seed outside the box is a line of one point that left the box
// both ways.
// ---------------------------------------------------------------------------

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <glm/vec3.hpp>

#include "core/error.hpp"
#include "core/flow_volume.hpp"
#include "render/transfer_function.hpp"

namespace spade::render {

enum class LineEnd : uint8_t { left_box, stagnation, no_data, step_budget };

struct StreamlineOptions {
    float step_cells = 0.25f;          // the RK4 step, in cells (0, 4]
    uint32_t max_steps = 4096;         // per direction, 1 to 2^20
    float stagnation_speed = 1.0e-4f;  // m/s, >= 0
    bool forward = true;
    bool backward = true;
    // A cap on each direction's length, in the volume's box diagonals (finite,
    // >= 0; 0 is no cap). Whichever of it and max_steps is fewer steps ends
    // the line, as step_budget. The default has none: the films and goldens.
    float max_length_diagonals = 0.0f;

    // For a live view (the editor, the tour): one box diagonal each way, so a
    // line on a closed orbit costs one crossing of the box, not its whole step
    // budget (the lead, 2026-10-19); the rest as the default.
    [[nodiscard]] static StreamlineOptions live() noexcept;

    [[nodiscard]] bool operator==(const StreamlineOptions&) const = default;
};

struct Streamline {
    std::vector<glm::vec3> points;  // the backward end first, through the seed, to the forward end
    std::vector<float> speeds;      // |u| at each point
    std::size_t seed_point = 0;     // the seed's index in points
    LineEnd backward_end = LineEnd::step_budget;
    LineEnd forward_end = LineEnd::step_budget;
};

// invalid_argument, by name: a volume that fails validate_flow_volume(), a
// seed that is not finite, a step outside (0, 4] cells, a step budget
// outside 1 to 2^20, a negative or non-finite stagnation floor, or neither
// direction asked for.
[[nodiscard]] Result<std::vector<Streamline>> trace_streamlines(const FlowVolume& volume,
                                                                std::span<const glm::vec3> seeds,
                                                                const StreamlineOptions& options = {});

// Seeds. A rake: n points evenly from a to b (n = 1 is the midpoint).
[[nodiscard]] std::vector<glm::vec3> seed_rake(glm::vec3 a, glm::vec3 b, uint32_t n);

// A ring: n points evenly around `axis` (unit) at `radius` from `centre`,
// in the plane through centre normal to the axis. sin32/cos32 (TD-3).
[[nodiscard]] std::vector<glm::vec3> seed_ring(glm::vec3 centre, glm::vec3 axis, float radius, uint32_t n);

// ---------------------------------------------------------------------------
// TRACERS (streaklines, the smoke the eye knows): particles the published
// field carries, dx/dt = u, by classic RK4 in time at the caller's dt.
// Each source emits one tracer at every multiple of its interval of
// simulated time, k * interval for k = 0, 1, ...: a fixed schedule, no RNG.
// A tracer emitted inside a step is carried for the rest of that step, so
// how a run is cut into steps does not change when tracers appear.
//
// A tracer RETIRES, counted by reason (L6), when a step ends outside the
// box, when any stage meets no-data, or when it passes max_age_s. The
// state is the caller's, passed in and out, so the technique stays a pure
// function of its inputs. Capacity is fixed: an emission past it is
// dropped and counted, never a silent grow.
// ---------------------------------------------------------------------------

struct TracerSource {
    glm::vec3 position{0.0f};
    float interval_s = 0.1f;  // one tracer per interval, > 0
};

struct TracerOptions {
    uint32_t capacity = 4096;  // live tracers, 1 to 2^24
    float max_age_s = 10.0f;   // > 0
};

struct TracerState {
    std::vector<glm::vec3> positions;
    std::vector<float> ages;        // seconds since emission
    std::vector<uint32_t> sources;  // the emitting source's index
    double clock_s = 0.0;           // simulated time advanced so far
    uint64_t dropped = 0;           // emissions refused at capacity
    uint64_t retired_left_box = 0;
    uint64_t retired_no_data = 0;
    uint64_t retired_aged = 0;
};

// Advances every live tracer by dt, retires those that must, then emits
// what the schedule holds in [clock, clock + dt), and advances the clock.
// invalid_argument, by name, before any change: a volume that fails
// validate_flow_volume(), dt not finite and > 0, a capacity outside 1 to
// 2^24, max_age_s not finite and > 0, a source not finite or whose interval
// is not finite and > 0, a source that would emit more than 2^20 tracers in
// one step, or a state whose arrays disagree in length or exceed capacity.
[[nodiscard]] Result<void> advance_tracers(TracerState& state, const FlowVolume& volume,
                                           std::span<const TracerSource> sources, float dt,
                                           const TracerOptions& options = {});

// ---------------------------------------------------------------------------
// DRAWING. A streamline becomes a polyline with a colour per point; tracers
// become points. The raster modes draw both after the flow layers and
// before the overlays, depth-tested and unlit. A segment takes the mean of
// its two points' colours; a point is a square of size_px pixels. GL
// refuses them until its pass lands (plan step 7).
// ---------------------------------------------------------------------------

// D182 S1 (KAT's drawing spec, P1; the lead approved the header, 2026-11-18). How a capsule polyline takes its colour and alpha:
//   as_before  today's rule: the segment's colour is the mean of its two ends' (the float mean, then one byte), the same all along it; alphas, if any,
//              are interpolated along the segment.
//   gradient   the colour AND the alpha are interpolated along the segment, end to end.
//   flat_mean  both channels' mean in WHOLE 8-bit channels, (a + b + 1) / 2, the same all along the segment: a stroke of one flat colour that is
//              exactly what a host's own 8-bit mean would be.
enum class LineShading : uint8_t { as_before = 0, gradient, flat_mean };

// How a polyline ENDS (its two ends; the joins between its segments stay round). round: the capsule's half-disc, as before. flat: it stops square at the
// end point (a pixel whose centre is past the end is not drawn, with half a pixel of anti-aliasing at the edge). A polyline with a flat cap draws no glow
// (the glow is a round halo).
enum class LineCap : uint8_t { round = 0, flat };

// One scene draws at most this many polyline vertices in all (KAT's host total); render() refuses more by name (validate_flow_line_budget).
inline constexpr uint32_t kMaxFlowLineVertices = 262144u;

struct FlowPolyline {
    std::vector<glm::vec3> points;
    std::vector<glm::vec3> colours;  // one per point, in [0, 1]
    // This polyline's own width, pixels (the lead, 2026-11-10, `L49`): 0 inherits the scene's flow_line_style
    // width, and 0 there is the one-pixel line, byte for byte; above 0 it is drawn as a capsule of this width
    // (FlowLineStyle, below) on both backends, whatever the scene's width. The glow stays the scene's.
    float width_px = 0.0f;  // 0, or 0.5 to 64
    // PER-POINT ALPHA (the lead, 2026-11-17). Empty: every point is opaque, byte for byte as before. Else one
    // per point, each 0 to 1: the capsule's coverage and glow are multiplied by the alpha interpolated along each segment,
    // so a streak fades from tail to head and a streamline fades by transparency, not toward black. It needs a capsule
    // (an effective width above 0). BOTH backends draw it (D182 S1; the CPU refused it before).
    std::vector<float> alphas{};
    // D182 S1. All of these are capsule looks, so a polyline whose effective width is 0 (the one-pixel line) must leave them at their defaults, or it is
    // refused by name; the defaults draw exactly what was drawn before.
    LineShading shading = LineShading::as_before;
    LineCap cap = LineCap::round;
    // false: drawn over the frame whatever is nearer, in a last pass in submission order, reading no depth and writing none.
    bool depth_test = true;
    // false: a hard edge, a pixel is covered (coverage 1) when its coverage is 0.5 or more and not otherwise, and no glow is drawn.
    bool aa = true;
    // The slots this polyline is drawn in: it draws iff (slots >> RenderOptions::slot) & 1. Every slot by default. One scene can then hold lines for
    // several cameras (a view's own overlays) and each render picks its own. Applies to the one-pixel line too.
    uint32_t slots = 0xFFFFFFFFu;
    // H4: the layer gate. Unset: always drawn, whatever RenderOptions::layer_mask is. Set (1 to 31): drawn iff bit `layer` of the mask is set (bit 0 is the ground grid's, so
    // 0 is refused, and so is 32 or more, by name). An item draws iff its slot bit AND this rule pass. STUB (RED): nothing reads it yet.
    std::optional<uint8_t> layer{};
};

struct FlowPoints {
    std::vector<glm::vec3> positions;
    std::vector<glm::vec3> colours;  // one per position, in [0, 1]
    uint32_t size_px = 3;            // 1 to 16
};

// STYLED LINES (the lead, 2026-11-10; RenderScene::flow_line_style). OFF BY DEFAULT: width_px 0 is the one-pixel
// line above, byte for byte, so every pinned frame stays. With a width, a polyline's segments are CAPSULES: the
// set of points within width_px / 2 of the segment, in pixels, drawn with coverage anti-aliasing (a pixel whose
// centre is d from the segment has coverage clamp(width_px / 2 + 0.5 - d, 0, 1)), blended over what is behind,
// out = behind (1 - a) + colour a, in submission order. A GLOW is a halo past the edge: alpha
// glow_strength (1 - (d - width_px / 2) / glow_px)^2 out to glow_px from the edge, combined with the coverage as
// a = c + (1 - c) g. Pixels with coverage 0.5 or more are drawn last and are the only ones that write depth, so a
// halo never hides a line behind it; all are depth-tested against what is drawn before them. A segment with an
// end outside the near and far planes is clipped to them, as the one-pixel line is. Points (tracers) are not
// styled. Segment colour is the mean of its two ends', as for the one-pixel line.
struct FlowLineStyle {
    float width_px = 0.0f;        // 0 is off, else 0.5 to 64
    float glow_px = 0.0f;         // 0 to 64; round the capsules only
    float glow_strength = 0.35f;  // 0 to 1: the halo's alpha at the edge
    // ADDITIVE (GL only; the lead, 2026-11-17): the capsules are LIGHT, out = behind + colour a, in any order, depth-tested and
    // writing no depth, so overlapping streaks add as sparks and smoke do. Off by default: the over-blend above, byte for byte.
    bool additive = false;

    [[nodiscard]] bool operator==(const FlowLineStyle&) const = default;
    [[nodiscard]] bool on() const noexcept { return width_px > 0.0f; }
};

// THE GLOW belongs to the capsules: it is drawn round every polyline drawn as a capsule (the scene's width or its
// own), and a frame with no capsule draws none, so a glow set on a style whose polylines are all at width 0 renders
// the one-pixel lines, byte for byte (the lead, 2026-11-10, `L49`: a host keeps one scene style while a layer of
// lines comes and goes, and a frame's content must never decide whether it renders).
//
// invalid_argument, by name: a width that is not 0 or 0.5 to 64, a glow outside 0 to 64, a strength outside
// 0 to 1, or a value that is not finite.
[[nodiscard]] Result<void> validate_flow_line_style(const FlowLineStyle& style);

// The width a polyline is drawn at: its own, else the scene's; 0 is the one-pixel line.
[[nodiscard]] inline float effective_width_px(const FlowPolyline& line, const FlowLineStyle& style) noexcept {
    return line.width_px > 0.0f ? line.width_px : style.width_px;
}


// invalid_argument, by name: not one colour per point, a point that is not
// finite, a colour outside [0, 1], a polyline width that is not finite, negative or 0.5 to 64, or (points) a
// size outside 1 to 16.
[[nodiscard]] Result<void> validate_flow_polyline(const FlowPolyline& line);

// validate_flow_polyline(), and: alphas and the capsule looks (shading, cap, depth_test, aa) need a capsule, so a polyline that has them whose effective
// width (its own, else the style's) is 0 is refused, naming the width; and the width drawn is the effective width times `ui_scale`
// (RenderOptions::ui_scale), which must not exceed 64 px, refused by name.
[[nodiscard]] Result<void> validate_flow_line_draw(const FlowPolyline& line, const FlowLineStyle& style, float ui_scale = 1.0f);

// One scene's polylines together: at most kMaxFlowLineVertices points, else invalid_argument,
// "flow lines: <n> vertices exceed the 262144 one scene draws; draw fewer or shorter lines".
[[nodiscard]] Result<void> validate_flow_line_budget(std::span<const FlowPolyline> lines);

// H4: every polyline's layer, hidden or not (a mask changes what draws, never what is accepted), the first bad one named by its index:
// invalid_argument, "flow_polylines[i].layer: 0 is the ground grid's; use 1 to 31 or leave it unset" (or "32 is above 31; ..."). The same words from both renderers.
[[nodiscard]] Result<void> validate_flow_polyline_layers(std::span<const FlowPolyline> lines);

// Why the CPU renderer cannot draw these lines: additive blending is GL's alone (per-point alpha is drawn by both since D182 S1). "" when it can.
[[nodiscard]] std::string flow_lines_gl_only_reason(std::span<const FlowPolyline> lines, const FlowLineStyle& style);
[[nodiscard]] Result<void> validate_flow_points(const FlowPoints& points);

// A streamline coloured by its speeds through `by_speed`'s colours.
[[nodiscard]] FlowPolyline colour_streamline(const Streamline& line, const PreparedTransfer& by_speed);

// Live tracers as points of one colour (smoke).
[[nodiscard]] FlowPoints tracer_points(const TracerState& state, glm::vec3 colour, uint32_t size_px = 3);

}  // namespace spade::render
