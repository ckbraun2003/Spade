#pragma once
// scene/group_generators.hpp -- the starter groups as pure functions of their parameters (A3b of the builder spec; BLD-702: "the Inspector sets count and radius;
// the group regenerates"). Each returns a GroupFile of the library's own objects (default:object.gate, .pole, .wall) at RELATIVE poses, deterministic and libm-free
// (+ - * / and sqrt, the angles through core's atan2_arith and sincos_deg_arith): the same parameters give the same bytes on every compiler. The files under
// assets/library/groups/ are these functions at their defaults, text for text (tests/test_library_starters.cpp holds that), so a shipped starter and a regenerated one
// can never drift apart.
//
// REFUSALS. A parameter out of range is Code::invalid_argument and its message begins "<generator> <parameter>: " with the generator one of "ring", "figure-eight",
// "slalom", "wall corridor" and the parameter its field name below ("ring count: ..."); nothing is made before every parameter is checked. A parameter is refused when
// it is not finite, outside its range, or (ring, figure-eight) when two gates would be closer than kMinGateSpacing.
//
// A LAP (ring, figure-eight) is a closed list of gates gate_1..gate_N: each gate faces along the lap, its local +z along the mean of its incoming and outgoing chords
// (for the ring, the tangent); and the group's one start point, named "start", sits at the middle of the chord that arrives at gate_1, 0.3 m up, facing gate_1.
// Slalom and wall corridor have a start point at their open end (z = 0 and z = -1), facing +z, 0.3 m up.
//
// THE OBJECTS' SIZES the generators rely on (tests/test_group_generators.cpp pins them against the object files): a gate is a 1.7 m square frame (half extents 0.85)
// flown through along its local +z, centre 0.85 m up; a pole is 2 m tall, centre 1 m up; a wall is 3 m wide (local x), 2 m tall and 0.2 m thick (local z), centre 1 m up.
// Y is up, metres. Every pose's scale is 1.
#include <cstdint>

#include "core/error.hpp"
#include "scene/group_file.hpp"
#include "scene/scene_file.hpp"  // SceneGeneratorRef

namespace spade::scene {

inline constexpr double kGateHalfHeight = 0.85;     // a gate's centre height: it stands on the ground
inline constexpr double kGateWidth = 1.7;
inline constexpr double kGateClearance = 0.5;       // the least air between two gates' edges
inline constexpr double kMinGateSpacing = kGateWidth + kGateClearance;  // closest two gate centres may be: 2.2 m
inline constexpr double kPoleHalfHeight = 1.0;
inline constexpr double kWallWidth = 3.0;           // along the corridor; a wall segment's length
inline constexpr double kWallThickness = 0.2;
inline constexpr double kWallHalfHeight = 1.0;
inline constexpr double kStartHeight = 0.3;         // a start point's y
inline constexpr uint32_t kMaxGenerated = 64;       // the most gates, poles or wall pairs one generator makes

// A closed lap of `count` gates on a circle of `radius` about the group origin. Gate k (k = 0..count-1, named gate_<k+1>) is at angle 360 k / count degrees:
// (radius cos, 0.85, radius sin) in (x, y, z), so gate_1 is at (radius, 0.85, 0) and the lap runs through increasing angle. Each gate faces along the lap (see below).
// Range: count 3..64, radius > 0 and at most 500 m, and the chord 2 radius sin(pi / count) at least kMinGateSpacing.
struct RingParams {
    uint32_t count = 8;
    double radius = 8.0;  // m
};
[[nodiscard]] Result<GroupFile> make_gate_ring(const RingParams& params = {});

// A closed lap of `count` gates on a figure-eight (a Gerono lemniscate): gate k is at t = 360 (k + 0.5) / count degrees, (radius cos t, 0.85, 0.5 radius sin 2t).
// The path crosses itself once, at the origin, at right angles. SYMMETRY: the gate set is mirrored by x -> -x and by z -> -z (and so turned into itself by half a
// turn about the origin); a gate's y and a start point's y do not scale with the radius. Range: count a multiple of 4 from 8 to 64 (so no gate sits on the crossing),
// radius > 0 and at most 500 m, no two gates closer than kMinGateSpacing.
struct FigureEightParams {
    uint32_t count = 12;
    double radius = 8.0;  // m, the half length of the figure
};
[[nodiscard]] Result<GroupFile> make_figure_eight(const FigureEightParams& params = {});

// `count` poles on two lines either side of the centre line x = 0, alternating: pole_1 at x = -1.5, pole_2 at x = +1.5, ...; pole_i at z = 4 + spacing (i - 1).
// Changing the spacing changes only z. Range: count 1..64, spacing from 1 to 50 m.
struct SlalomParams {
    uint32_t count = 8;
    double spacing = 3.0;  // m along the course
};
[[nodiscard]] Result<GroupFile> make_slalom(const SlalomParams& params = {});

// `segments` pairs of walls facing each other across `width` of clear air, tiling segments * 3 m of corridor from z = 0 with no gap: wall pair i (i = 1..segments) is
// left_<i> at x = -(width / 2 + 0.1) and right_<i> at x = +(width / 2 + 0.1), both centred at z = 3 (i - 0.5) and turned a quarter turn so a wall's width runs along z.
// Range: segments 1..64, width from 0.5 to 50 m.
struct WallCorridorParams {
    uint32_t segments = 4;  // pairs; the corridor is 3 m per pair long
    double width = 4.0;     // m, the clear width between the wall faces
};
[[nodiscard]] Result<GroupFile> make_wall_corridor(const WallCorridorParams& params = {});

// The generator a group record names (scene v7's `generator: {name, params}`): the same four functions, by name, with the parameters in their order (a count a
// whole number). A name it does not know, parameters out of order, a count that is not whole, or the generator's own refusal is Code::invalid_argument, the generator's
// refusal with its "<generator> <parameter>: " words.
[[nodiscard]] Result<GroupFile> make_generated(const SceneGeneratorRef& generator);

}  // namespace spade::scene
