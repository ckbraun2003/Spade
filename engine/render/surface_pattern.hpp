#pragma once
// ---------------------------------------------------------------------------
// surface_pattern.hpp -- O168: procedural surface patterns (docs/design/rendering/plans/2026-11-21-surface-patterns.md). A pattern is the albedo of a surface as a function of its
// position: a checker, stripes, asphalt grain, grass, a carbon-fibre twill. Both rasters evaluate it per pixel at the pixel's WORLD position, in place of the material's base colour, through the hook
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

#include <glm/geometric.hpp>
#include <glm/vec3.hpp>

#include "core/error.hpp"

namespace spade::render {

enum class PatternKind : uint8_t { none, checker, stripes, asphalt, grass, carbon };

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

// How much of a feature of size `feature_m` a pixel of world size `footprint_m` keeps: 1 when the feature is at least TWICE the footprint (two pixels to a feature: the sampling limit, below which a point sample of it aliases),
// 0 when it is the footprint or less, linear between; a footprint of 0 or less means no filtering (1). The analytic version of a mip chain: a function of the footprint alone, no storage.
// (Before the realistic-materials slice A the band was [half the footprint, the footprint], which left a feature of one to two pixels unfiltered: a 0.25 m checker seen from 30 m showed a mean error of 61 levels.)
[[nodiscard]] inline float pattern_filter_weight(float feature_m, float footprint_m) {
    if (!(footprint_m > 0.0f)) return 1.0f;
    return std::min(1.0f, std::max(0.0f, feature_m / footprint_m - 1.0f));
}

// The pixel's FOOTPRINT on a surface, the one every path that draws a pattern hands to pattern_albedo: the extent, along each world axis, of the box that holds the pixel's diamond on the plane (the differential of the
// ray-plane hit, as the ground grid's own filter takes it). `ray` is the pixel's ray scaled so its planar depth is 1 (the hit is eye + ray * depth), `step_x` and `step_y` what that ray changes by one pixel right and one pixel
// down, `normal` the surface's (any non-zero length): d hit = depth (d ray - ray (n . d ray) / (n . ray)), and the extent is |d hit_x| + |d hit_y| per axis. A surface seen nearly edge-on would have an unbounded extent: the
// cosine of the angle between the normal and the ray is floored at 1 / 16 (an extent at most 16 times the square-on one). Square-on, the extent is the pixel's size at that depth along each in-plane axis and 0 along the normal.
inline constexpr float kPatternObliqueFloor = 0.0625f;
[[nodiscard]] inline glm::vec3 pattern_footprint(float depth, const glm::vec3& ray, const glm::vec3& step_x, const glm::vec3& step_y, const glm::vec3& normal) {
    const float nn = glm::dot(normal, normal), rr = glm::dot(ray, ray);
    if (!(nn > 0.0f) || !(rr > 0.0f)) return glm::vec3(0.0f);
    const float nr = glm::dot(normal, ray);
    const float limit = kPatternObliqueFloor * std::sqrt(nn * rr);  // |n . r| is never taken below this
    const float denom = std::abs(nr) < limit ? (nr < 0.0f ? -limit : limit) : nr;
    const glm::vec3 dx = (step_x - ray * (glm::dot(normal, step_x) / denom)) * depth;
    const glm::vec3 dy = (step_y - ray * (glm::dot(normal, step_y) / denom)) * depth;
    return glm::abs(dx) + glm::abs(dy);
}

// A one-dimensional square wave (+1 on [0, 1), -1 on [1, 2), period 2) BOX-FILTERED over a width of `a` cells centred at `u` (cells): the exact average, from the wave's antiderivative (a triangle wave). With `a` 0 it is the
// wave itself (the lattice cell taken as floor(u + kPatternEdge), as the hard checker does); at a whole number of periods (`a` = 2, 4, ...) it is exactly 0, the mean, and in between it is the leftover of the part
// period (at most 1 / a): the true value of a box that wide, which is what a supersampled reference converges to. Beyond 10000 cells it is 0 (the float antiderivative has no digits left there).
[[nodiscard]] inline float pattern_square_filtered(float u, float a) {
    u = std::min(kPatternLimit, std::max(-kPatternLimit, u)) + kPatternEdge;
    if (!(a > 1.0e-5f)) return (static_cast<int32_t>(std::floor(u)) & 1) != 0 ? -1.0f : 1.0f;
    if (a >= 1.0e4f) return 0.0f;
    const auto tri = [](float t) {
        const float m = t - 2.0f * std::floor(0.5f * t);
        return m <= 1.0f ? m : 2.0f - m;
    };
    return (tri(u + 0.5f * a) - tri(u - 0.5f * a)) / a;
}

// The CARBON weave's one-dimensional factor: the phase i^floor(u) (1, i, -1, -i for floor(u) = 0, 1, 2, 3 mod 4) BOX-FILTERED exactly over a width of `a` cells centred at `u` (cells), as a complex number (re, im). The
// antiderivative of i^floor(u) is periodic (its four cell sums are 0, 1, 1 + i, i, and a whole period adds 0), so the average over [u - a / 2, u + a / 2] is (G(u + a / 2) - G(u - a / 2)) / a with
// G(t) = S[floor(t) mod 4] + i^(floor(t) mod 4) (t - floor(t)). With `a` 0 it is the phase of the lattice cell floor(u + kPatternEdge), as the hard checker takes it; at 4, 8, ... cells it is exactly 0.
inline void pattern_phase_filtered(float u, float a, float& re, float& im) {
    constexpr float kEr[4] = {1.0f, 0.0f, -1.0f, 0.0f}, kEi[4] = {0.0f, 1.0f, 0.0f, -1.0f};
    constexpr float kSr[4] = {0.0f, 1.0f, 1.0f, 0.0f}, kSi[4] = {0.0f, 0.0f, 1.0f, 1.0f};
    u = std::min(kPatternLimit, std::max(-kPatternLimit, u)) + kPatternEdge;
    if (!(a > 1.0e-5f)) {
        const int32_t n = static_cast<int32_t>(std::floor(u)) & 3;
        re = kEr[n];
        im = kEi[n];
        return;
    }
    if (a >= 1.0e4f) {
        re = 0.0f;
        im = 0.0f;
        return;
    }
    const auto antiderivative = [&](float t, float& gr, float& gi) {
        const float f = std::floor(t);
        const int32_t m = static_cast<int32_t>(f) & 3;
        const float r = t - f;
        gr = kSr[m] + kEr[m] * r;
        gi = kSi[m] + kEi[m] * r;
    };
    float hr, hi, lr, li;
    antiderivative(u + 0.5f * a, hr, hi);
    antiderivative(u - 0.5f * a, lr, li);
    re = (hr - lr) / a;
    im = (hi - li) / a;
}

// Refused by name before anything is drawn: a kind out of range, a colour outside 0..1 or not finite, scale_m not finite and > 0, contrast outside 0..1, an axis above 2.
[[nodiscard]] inline Result<void> validate_surface_pattern(const SurfacePattern& p) {
    const auto refuse = [](std::string why) { return Result<void>(std::unexpected(Error{Code::invalid_argument, "surface pattern: " + std::move(why)})); };
    const auto colour_ok = [](const glm::vec3& c) {
        return std::isfinite(c.x) && std::isfinite(c.y) && std::isfinite(c.z) && c.x >= 0.0f && c.x <= 1.0f && c.y >= 0.0f && c.y <= 1.0f && c.z >= 0.0f && c.z <= 1.0f;
    };
    if (static_cast<uint8_t>(p.kind) > static_cast<uint8_t>(PatternKind::carbon)) return refuse("kind " + std::to_string(static_cast<int>(p.kind)) + " is not one of none, checker, stripes, asphalt, grass, carbon");
    if (!colour_ok(p.colour_a)) return refuse("colour_a must be finite, each component 0 to 1");
    if (!colour_ok(p.colour_b)) return refuse("colour_b must be finite, each component 0 to 1");
    if (!(std::isfinite(p.scale_m) && p.scale_m > 0.0f)) return refuse("scale_m must be finite and > 0");
    if (!(p.contrast >= 0.0f && p.contrast <= 1.0f)) return refuse("contrast must be 0 to 1");
    if (p.axis > 2u) return refuse("axis " + std::to_string(static_cast<int>(p.axis)) + " is not 0 (x), 1 (y) or 2 (z)");
    return {};
}

// The albedo of a surface point: `position` in world metres, `footprint` the extent of one pixel along each world axis there (pattern_footprint; a zero vector: no filtering). PatternKind::none gives colour_a. The two-colour
// kinds (checker, stripes) are BOX-FILTERED exactly: a checker is the product of three square waves, one per axis, and the average of a product of separable functions over a box is the product of the averages, so each
// wave is filtered over its own axis' extent (pattern_square_filtered) and the colour is the mean plus that filtered wave times the half difference: hard edges become smooth over the pixel, and a cell under the pixel fades
// to the mean. Asphalt and grass are value noise at three octaves (the cell, half, a quarter; weights 1/2, 1/4, 1/8) plus a 1 mm grain (1/8), each fading to its own mean as its feature drops under the footprint's longest
// extent, then mixed from colour_a toward colour_b by contrast x the noise.
[[nodiscard]] inline glm::vec3 pattern_albedo(const SurfacePattern& p, const glm::vec3& position, const glm::vec3& footprint) {
    if (p.kind == PatternKind::none) return p.colour_a;
    const float inv = 1.0f / p.scale_m;
    if (p.kind == PatternKind::checker || p.kind == PatternKind::stripes) {
        float wave;
        if (p.kind == PatternKind::checker) {
            wave = pattern_square_filtered(position.x * inv, footprint.x * inv) * pattern_square_filtered(position.y * inv, footprint.y * inv) * pattern_square_filtered(position.z * inv, footprint.z * inv);
        } else {
            const uint32_t axis = p.axis > 2u ? 0u : p.axis;
            wave = pattern_square_filtered(position[static_cast<int>(axis)] * inv, footprint[static_cast<int>(axis)] * inv);
        }
        const glm::vec3 mean = 0.5f * (p.colour_a + p.colour_b);
        return mean + std::abs(wave) * ((wave >= 0.0f ? p.colour_a : p.colour_b) - mean);
    }
    if (p.kind == PatternKind::carbon) {
        // A 2/2 twill on cubic tow cells (scale_m wide): colour_a where (i + j + k) mod 4 is 0 or 1, colour_b where it is 2 or 3. With the phase i^n the wave is s(n) = Re(i^n) + Im(i^n) (1, 1, -1, -1), so the
        // wave of the three axes' cells is Re(P) + Im(P) for P the product of the three filtered phases, and the filtered wave is the exact average over the pixel's box, as the checker's.
        float xr, xi, yr, yi, zr, zi;
        pattern_phase_filtered(position.x * inv, footprint.x * inv, xr, xi);
        pattern_phase_filtered(position.y * inv, footprint.y * inv, yr, yi);
        pattern_phase_filtered(position.z * inv, footprint.z * inv, zr, zi);
        const float pr = xr * yr - xi * yi, pi = xr * yi + xi * yr;
        const float qr = pr * zr - pi * zi, qi = pr * zi + pi * zr;
        const float wave = std::min(1.0f, std::max(-1.0f, qr + qi));
        const glm::vec3 mean = 0.5f * (p.colour_a + p.colour_b);
        return mean + std::abs(wave) * ((wave >= 0.0f ? p.colour_a : p.colour_b) - mean);
    }
    const float footprint_m = std::max(footprint.x, std::max(footprint.y, footprint.z));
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

// A footprint of the same size along every axis (a pixel of `footprint_m` metres: the isotropic case, and 0 for no filtering).
[[nodiscard]] inline glm::vec3 pattern_albedo(const SurfacePattern& p, const glm::vec3& position, float footprint_m) { return pattern_albedo(p, position, glm::vec3(footprint_m)); }

}  // namespace spade::render
