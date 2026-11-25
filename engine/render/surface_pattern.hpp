#pragma once
// ---------------------------------------------------------------------------
// surface_pattern.hpp -- O168: procedural surface patterns (docs/design/rendering/plans/2026-11-21-surface-patterns.md). A pattern is the albedo of a surface as a function of its
// position: a checker, stripes, asphalt grain, grass. Both rasters evaluate it per pixel at the pixel's WORLD position, in place of the material's base colour, through the hook
// the planar texture (SP-4) already has; the GL fragment shader holds the same maths in GLSL.
//
// NO LIBM, no clock, no allocation (SR-14): + - * /, floor on exact floats and 32-bit unsigned integer maths. Every integer part (the hash, the lattice noise, the smoothstep) is
// bit-equal on the CPU and in GLSL; the colour that comes out of the float parts is held to one 8-bit level between them.
//
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <expected>
#include <string>
#include <utility>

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
[[nodiscard]] inline uint32_t pattern_hash32(uint32_t v) {  // PCG output hash: unsigned wrap only
    const uint32_t state = v * 747796405u + 2891336453u;
    const uint32_t word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}
[[nodiscard]] inline uint32_t pattern_cell_hash(int32_t ix, int32_t iy, int32_t iz, uint32_t seed) {
    return pattern_hash32(static_cast<uint32_t>(ix) ^ pattern_hash32(static_cast<uint32_t>(iy) ^ pattern_hash32(static_cast<uint32_t>(iz) ^ pattern_hash32(seed))));
}
[[nodiscard]] inline uint32_t pattern_smooth(uint32_t t) {  // t in 0..4096 (a fraction in 12 bits): 3 t^2 - 2 t^3, 0..4096
    const uint32_t u = (t * (12288u - 2u * t)) >> 12u;  // t (3 - 2 t / 4096), in units of 1/4096: nondecreasing in t, and so is its product with t: the result is monotone
    return (u * t) >> 12u;
}
[[nodiscard]] inline uint32_t pattern_lerp16(uint32_t a, uint32_t b, uint32_t s) {  // a, b 16-bit values, s in 0..4096; unsigned throughout, so the shift has no sign to disagree on
    return (a * (4096u - s) + b * s) >> 12u;
}
[[nodiscard]] inline uint32_t pattern_octave_seed(uint32_t seed, uint32_t k) { return pattern_hash32(seed ^ (0x9E3779B9u * (k + 1u))); }

inline constexpr float kPatternLimit = 1.0e9f;
// The checker and the stripes take a cell as floor(u + kPatternEdge): a plane that lies ON a lattice plane (the ground at y = 0 under a 3D checker is the common case) gets its y from the
// raster as 0 plus rounding noise of either sign, and without the offset floor(+-1e-7) flips the parity from pixel to pixel. 1e-3 of a cell moves no visible edge and is far above the noise.
inline constexpr float kPatternEdge = 1.0e-3f;  // a position this far out is no pattern: it is clamped so the float to int conversion stays defined

// Value noise on the integer lattice at lattice coordinates (ux, uy, uz) (the position times 1 / the cell size): 16 bits, 0..65535. A float enters only as floor(u) and the exact
// fraction u - floor(u); that, times 4096 and truncated, is the 12-bit fraction the integer smoothstep and lerps take.
[[nodiscard]] inline uint32_t pattern_noise16(uint32_t seed, float ux, float uy, float uz) {
    const auto lattice = [](float u, int32_t& cell, uint32_t& frac) {
        u = std::min(kPatternLimit, std::max(-kPatternLimit, u));
        const float f = std::floor(u);
        cell = static_cast<int32_t>(f);
        frac = static_cast<uint32_t>((u - f) * 4096.0f);
    };
    int32_t ix, iy, iz;
    uint32_t tx, ty, tz;
    lattice(ux, ix, tx);
    lattice(uy, iy, ty);
    lattice(uz, iz, tz);
    const uint32_t sx = pattern_smooth(tx), sy = pattern_smooth(ty), sz = pattern_smooth(tz);
    const auto corner = [&](int32_t i, int32_t j, int32_t k) { return pattern_cell_hash(ix + i, iy + j, iz + k, seed) >> 16u; };
    const uint32_t l00 = pattern_lerp16(corner(0, 0, 0), corner(1, 0, 0), sx);
    const uint32_t l10 = pattern_lerp16(corner(0, 1, 0), corner(1, 1, 0), sx);
    const uint32_t l01 = pattern_lerp16(corner(0, 0, 1), corner(1, 0, 1), sx);
    const uint32_t l11 = pattern_lerp16(corner(0, 1, 1), corner(1, 1, 1), sx);
    return pattern_lerp16(pattern_lerp16(l00, l10, sy), pattern_lerp16(l01, l11, sy), sz);
}

// How much of a feature of size `feature_m` a pixel of world size `footprint_m` keeps: 1 when the feature is at least the footprint, 0 when it is half of it or less, linear between;
// a footprint of 0 or less means no filtering (1). The analytic version of a mip chain: a function of the footprint alone, no storage.
[[nodiscard]] inline float pattern_filter_weight(float feature_m, float footprint_m) {
    if (!(footprint_m > 0.0f)) return 1.0f;
    return std::min(1.0f, std::max(0.0f, 2.0f * feature_m / footprint_m - 1.0f));
}

// Refused by name before anything is drawn: a kind out of range, a colour outside 0..1 or not finite, scale_m not finite and > 0, contrast outside 0..1, an axis above 2.
[[nodiscard]] inline Result<void> validate_surface_pattern(const SurfacePattern& p) {
    const auto refuse = [](std::string why) { return Result<void>(std::unexpected(Error{Code::invalid_argument, "surface pattern: " + std::move(why)})); };
    const auto colour_ok = [](const glm::vec3& c) {
        return std::isfinite(c.x) && std::isfinite(c.y) && std::isfinite(c.z) && c.x >= 0.0f && c.x <= 1.0f && c.y >= 0.0f && c.y <= 1.0f && c.z >= 0.0f && c.z <= 1.0f;
    };
    if (static_cast<uint8_t>(p.kind) > static_cast<uint8_t>(PatternKind::grass)) return refuse("kind " + std::to_string(static_cast<int>(p.kind)) + " is not one of none, checker, stripes, asphalt, grass");
    if (!colour_ok(p.colour_a)) return refuse("colour_a must be finite, each component 0 to 1");
    if (!colour_ok(p.colour_b)) return refuse("colour_b must be finite, each component 0 to 1");
    if (!(std::isfinite(p.scale_m) && p.scale_m > 0.0f)) return refuse("scale_m must be finite and > 0");
    if (!(p.contrast >= 0.0f && p.contrast <= 1.0f)) return refuse("contrast must be 0 to 1");
    if (p.axis > 2u) return refuse("axis " + std::to_string(static_cast<int>(p.axis)) + " is not 0 (x), 1 (y) or 2 (z)");
    return {};
}

// The albedo of a surface point: `position` in world metres, `footprint_m` the world size of one pixel there (0: no filtering). PatternKind::none gives colour_a. The two-colour kinds
// (checker, stripes) fade to the mean of the two colours as the feature drops under the footprint; asphalt and grass are value noise at three octaves (the cell, half, a quarter; weights
// 1/2, 1/4, 1/8) plus a 1 mm grain (1/8), each fading to its own mean as its feature drops under the footprint, then mixed from colour_a toward colour_b by contrast x the noise.
[[nodiscard]] inline glm::vec3 pattern_albedo(const SurfacePattern& p, const glm::vec3& position, float footprint_m) {
    if (p.kind == PatternKind::none) return p.colour_a;
    const float inv = 1.0f / p.scale_m;
    if (p.kind == PatternKind::checker || p.kind == PatternKind::stripes) {
        const float u[3] = {position.x * inv, position.y * inv, position.z * inv};
        const auto cell = [](float v) { return static_cast<int32_t>(std::floor(std::min(kPatternLimit, std::max(-kPatternLimit, v)) + kPatternEdge)); };
        const int32_t parity = p.kind == PatternKind::checker ? ((cell(u[0]) + cell(u[1]) + cell(u[2])) & 1) : (cell(u[p.axis > 2u ? 0u : p.axis]) & 1);
        const float w = pattern_filter_weight(p.scale_m, footprint_m);
        const glm::vec3 mean = 0.5f * (p.colour_a + p.colour_b);
        return mean + w * ((parity != 0 ? p.colour_b : p.colour_a) - mean);
    }
    constexpr float kWeight[3] = {0.5f, 0.25f, 0.125f};
    float v = 0.0f;
    for (uint32_t k = 0; k < 3u; ++k) {
        const float mul = static_cast<float>(1u << k);
        float u[3] = {position.x * inv * mul, position.y * inv * mul, position.z * inv * mul};
        if (p.kind == PatternKind::grass && k == 2u) u[p.axis > 2u ? 0u : p.axis] *= 0.25f;  // the finest octave stretched 4:1 along the blades' axis
        const float n = static_cast<float>(pattern_noise16(pattern_octave_seed(p.seed, k), u[0], u[1], u[2])) * (1.0f / 65536.0f);
        const float w = pattern_filter_weight(p.scale_m / mul, footprint_m);
        v += kWeight[k] * (0.5f + w * (n - 0.5f));
    }
    {  // the 1 mm grain: a hash per cell, no smoothing
        const auto cell = [](float c) { return static_cast<int32_t>(std::floor(std::min(1.0e9f, std::max(-1.0e9f, c)))); };
        const uint32_t h = pattern_cell_hash(cell(position.x * 1000.0f), cell(position.y * 1000.0f), cell(position.z * 1000.0f), pattern_octave_seed(p.seed, 3u)) >> 16u;
        const float g = static_cast<float>(h) * (1.0f / 65536.0f);
        const float w = pattern_filter_weight(0.001f, footprint_m);
        v += 0.125f * (0.5f + w * (g - 0.5f));
    }
    const float m = std::min(1.0f, std::max(0.0f, p.contrast * v));
    return p.colour_a + (p.colour_b - p.colour_a) * m;
}

}  // namespace spade::render
