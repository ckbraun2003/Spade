#pragma once
// ---------------------------------------------------------------------------
// pattern_glsl.hpp -- O168 stage 3: the procedural surface pattern (render/surface_pattern.hpp) in GLSL, one function for one, in the module's own order. The fragment shader includes this string
// and tests/test_gpu_pattern_glsl.cpp builds a compute pass from the same string, so what the test holds to the CPU is what the renderer runs.
//
// The integer parts are bit-equal to the CPU's (unsigned wrap throughout; a float enters only as floor(u) and the exact fraction). The float parts are written with `precise`, so the
// compiler may not fuse a multiply into the add after it (the CPU rounds each operation): the position times the reciprocal, the edge offset and the lattice fraction are the same floats on
// both sides. The reciprocal of the scale is the CPU's own, passed in (a GLSL division is not required to be correctly rounded; the CPU's is).
// ---------------------------------------------------------------------------

namespace spade::render_gl {

inline constexpr const char* kPatternGlsl = R"GLSL(
// One material's pattern, 64 bytes (std430). kind: 0 none, 1 checker, 2 stripes, 3 asphalt, 4 grass (render::PatternKind).
struct PatternParams {
    vec4 colour_a;
    vec4 colour_b;
    uint kind;
    uint seed;
    uint axis;
    float inv_scale;  // 1 / scale, rounded by the CPU
    float scale;
    float contrast;
    uint pad0;
    uint pad1;
};

const float PATTERN_LIMIT = 1.0e9;
const float PATTERN_EDGE = 1.0e-3;

uint pattern_hash32(uint v) {
    uint state = v * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

uint pattern_cell_hash(int ix, int iy, int iz, uint seed) {
    return pattern_hash32(uint(ix) ^ pattern_hash32(uint(iy) ^ pattern_hash32(uint(iz) ^ pattern_hash32(seed))));
}

uint pattern_smooth(uint t) {
    uint u = (t * (12288u - 2u * t)) >> 12u;
    return (u * t) >> 12u;
}

uint pattern_lerp16(uint a, uint b, uint s) { return (a * (4096u - s) + b * s) >> 12u; }

uint pattern_octave_seed(uint seed, uint k) { return pattern_hash32(seed ^ (0x9E3779B9u * (k + 1u))); }

void pattern_lattice(float u, out int cell, out uint frac) {
    precise float c = min(PATTERN_LIMIT, max(-PATTERN_LIMIT, u));
    precise float f = floor(c);
    cell = int(f);
    precise float rest = (c - f) * 4096.0;
    frac = uint(rest);
}

uint pattern_noise16(uint seed, float ux, float uy, float uz) {
    int ix, iy, iz;
    uint tx, ty, tz;
    pattern_lattice(ux, ix, tx);
    pattern_lattice(uy, iy, ty);
    pattern_lattice(uz, iz, tz);
    uint sx = pattern_smooth(tx), sy = pattern_smooth(ty), sz = pattern_smooth(tz);
    uint c000 = pattern_cell_hash(ix, iy, iz, seed) >> 16u;
    uint c100 = pattern_cell_hash(ix + 1, iy, iz, seed) >> 16u;
    uint c010 = pattern_cell_hash(ix, iy + 1, iz, seed) >> 16u;
    uint c110 = pattern_cell_hash(ix + 1, iy + 1, iz, seed) >> 16u;
    uint c001 = pattern_cell_hash(ix, iy, iz + 1, seed) >> 16u;
    uint c101 = pattern_cell_hash(ix + 1, iy, iz + 1, seed) >> 16u;
    uint c011 = pattern_cell_hash(ix, iy + 1, iz + 1, seed) >> 16u;
    uint c111 = pattern_cell_hash(ix + 1, iy + 1, iz + 1, seed) >> 16u;
    uint l00 = pattern_lerp16(c000, c100, sx);
    uint l10 = pattern_lerp16(c010, c110, sx);
    uint l01 = pattern_lerp16(c001, c101, sx);
    uint l11 = pattern_lerp16(c011, c111, sx);
    return pattern_lerp16(pattern_lerp16(l00, l10, sy), pattern_lerp16(l01, l11, sy), sz);
}

float pattern_filter_weight(float feature, float footprint) {
    if (!(footprint > 0.0)) return 1.0;
    return min(1.0, max(0.0, 2.0 * feature / footprint - 1.0));
}

int pattern_cell(float v) {
    precise float c = min(PATTERN_LIMIT, max(-PATTERN_LIMIT, v));
    precise float shifted = c + PATTERN_EDGE;
    return int(floor(shifted));
}

vec3 pattern_albedo(PatternParams p, vec3 position, float footprint) {
    if (p.kind == 0u) return p.colour_a.rgb;
    precise float inv = p.inv_scale;
    if (p.kind == 1u || p.kind == 2u) {
        precise float ux = position.x * inv;
        precise float uy = position.y * inv;
        precise float uz = position.z * inv;
        int parity;
        if (p.kind == 1u) {
            parity = (pattern_cell(ux) + pattern_cell(uy) + pattern_cell(uz)) & 1;
        } else {
            float u = p.axis == 1u ? uy : (p.axis == 2u ? uz : ux);
            parity = pattern_cell(u) & 1;
        }
        float w = pattern_filter_weight(p.scale, footprint);
        vec3 mean = 0.5 * (p.colour_a.rgb + p.colour_b.rgb);
        return mean + w * ((parity != 0 ? p.colour_b.rgb : p.colour_a.rgb) - mean);
    }
    float weight[3] = float[3](0.5, 0.25, 0.125);
    float v = 0.0;
    for (uint k = 0u; k < 3u; ++k) {
        precise float mul = float(1u << k);
        precise float ux = position.x * inv * mul;
        precise float uy = position.y * inv * mul;
        precise float uz = position.z * inv * mul;
        if (p.kind == 4u && k == 2u) {  // the finest octave stretched 4:1 along the blades' axis
            if (p.axis == 1u) uy *= 0.25; else if (p.axis == 2u) uz *= 0.25; else ux *= 0.25;
        }
        float n = float(pattern_noise16(pattern_octave_seed(p.seed, k), ux, uy, uz)) * (1.0 / 65536.0);
        float w = pattern_filter_weight(p.scale / mul, footprint);
        v += weight[k] * (0.5 + w * (n - 0.5));
    }
    {  // the 1 mm grain: a hash per cell, no smoothing
        precise float gx = min(1.0e9, max(-1.0e9, position.x * 1000.0));
        precise float gy = min(1.0e9, max(-1.0e9, position.y * 1000.0));
        precise float gz = min(1.0e9, max(-1.0e9, position.z * 1000.0));
        uint h = pattern_cell_hash(int(floor(gx)), int(floor(gy)), int(floor(gz)), pattern_octave_seed(p.seed, 3u)) >> 16u;
        float g = float(h) * (1.0 / 65536.0);
        float w = pattern_filter_weight(0.001, footprint);
        v += 0.125 * (0.5 + w * (g - 0.5));
    }
    float m = min(1.0, max(0.0, p.contrast * v));
    return p.colour_a.rgb + (p.colour_b.rgb - p.colour_a.rgb) * m;
}
)GLSL";

}  // namespace spade::render_gl
