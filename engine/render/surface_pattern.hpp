#pragma once
// ---------------------------------------------------------------------------
// surface_pattern.hpp -- O168: procedural surface patterns (docs/design/rendering/plans/2026-11-21-surface-patterns.md). A pattern is the albedo of a surface as a function of its
// position: a checker, stripes, asphalt grain, grass. Both rasters evaluate it per pixel at the pixel's WORLD position, in place of the material's base colour, through the hook
// the planar texture (SP-4) already has; the GL fragment shader holds the same maths in GLSL.
//
// NO LIBM, no clock, no allocation (SR-14): + - * /, floor on exact floats and 32-bit unsigned integer maths. Every integer part (the hash, the lattice noise, the smoothstep) is
// bit-equal on the CPU and in GLSL; the colour that comes out of the float parts is held to one 8-bit level between them.
//
// These are STUBS: the tests are written first and fail.
// ---------------------------------------------------------------------------

#include <cstdint>

#include <glm/vec3.hpp>

#include "core/error.hpp"

namespace spade::render {

enum class PatternKind : uint8_t { none, checker, stripes, asphalt, grass };

struct SurfacePattern {
    PatternKind kind = PatternKind::none;
    glm::vec3 colour_a{0.0f}, colour_b{1.0f};  // linear light, 0..1: the pattern mixes between them
    float scale_m = 1.0f;                      // metres: a checker square, a stripe's width, an asphalt or grass noise cell
    float contrast = 1.0f;                     // 0..1: how far the noise takes the mix from colour_a toward colour_b (asphalt, grass)
    uint32_t seed = 0;                         // the noise's own seed: the same seed, the same surface (asphalt, grass)
    uint8_t axis = 0;                          // 0 x, 1 y, 2 z. stripes: the axis the colour ALTERNATES along. grass: the axis the blades are stretched along
};

// The integer parts, public so a test can hold GLSL to them bit for bit.
[[nodiscard]] inline uint32_t pattern_hash32(uint32_t v) {  // PCG output hash
    (void)v;
    return 0;
}
[[nodiscard]] inline uint32_t pattern_cell_hash(int32_t ix, int32_t iy, int32_t iz, uint32_t seed) {
    (void)ix, (void)iy, (void)iz, (void)seed;
    return 0;
}
[[nodiscard]] inline uint32_t pattern_smooth(uint32_t t) {  // t in 0..4096 (a fraction in 12 bits): smoothstep, 0..4096
    (void)t;
    return 0;
}
[[nodiscard]] inline uint32_t pattern_lerp16(uint32_t a, uint32_t b, uint32_t s) {  // a, b 16-bit values, s in 0..4096
    (void)a, (void)b, (void)s;
    return 0;
}
[[nodiscard]] inline uint32_t pattern_octave_seed(uint32_t seed, uint32_t k) {
    (void)seed, (void)k;
    return 0;
}
// Value noise on the integer lattice at lattice coordinates (ux, uy, uz) (the position times 1 / the cell size): 16 bits, 0..65535.
[[nodiscard]] inline uint32_t pattern_noise16(uint32_t seed, float ux, float uy, float uz) {
    (void)seed, (void)ux, (void)uy, (void)uz;
    return 0;
}
// How much of a feature of size `feature_m` a pixel of world size `footprint_m` keeps: 1 when the feature is at least the footprint, 0 when it is half of it or less, linear between;
// a footprint of 0 or less means no filtering (1).
[[nodiscard]] inline float pattern_filter_weight(float feature_m, float footprint_m) {
    (void)feature_m, (void)footprint_m;
    return 0.0f;
}

// Refused by name before anything is drawn: a kind out of range, a colour outside 0..1 or not finite, scale_m not finite and > 0, contrast outside 0..1, an axis above 2.
[[nodiscard]] inline Result<void> validate_surface_pattern(const SurfacePattern& p) {
    (void)p;
    return {};
}

// The albedo of a surface point: `position` in world metres, `footprint_m` the world size of one pixel there (0: no filtering). PatternKind::none gives colour_a.
[[nodiscard]] inline glm::vec3 pattern_albedo(const SurfacePattern& p, const glm::vec3& position, float footprint_m) {
    (void)position, (void)footprint_m;
    return p.colour_a;
}

}  // namespace spade::render
