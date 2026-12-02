// ---------------------------------------------------------------------------
// surface_pattern.slang -- render/surface_pattern.hpp's procedural surface pattern in Slang, one function for one, in the CPU module's own order and the GLSL twin's (render_gl/pattern_glsl.hpp), which
// tests/test_gpu_pattern_glsl.cpp holds to the CPU within one 8-bit level over a million positions. THIS FILE IS A TEXT MIRROR: it is in no build graph yet (raster_background.slang is not either), so it has
// been compiled once with slangc and nothing has run it. The integer parts are bit-equal to the CPU's (unsigned wrap throughout; a float enters only as floor(u) and the exact fraction); the float parts are
// `precise`, and the kernel build's -fp-mode precise (cmake/SpadeSlang.cmake) keeps a multiply from fusing into the add after it.
// ---------------------------------------------------------------------------

// One material's pattern, 64 bytes. kind: 0 none, 1 checker, 2 stripes, 3 asphalt, 4 grass (render::PatternKind). inv_scale is the CPU's own 1 / scale, passed in.
struct PatternParams {
    float4 colour_a;
    float4 colour_b;
    uint   kind;
    uint   seed;
    uint   axis;
    float  inv_scale;
    float  scale;
    float  contrast;
    uint   pad0;
    uint   pad1;
};

static const float PATTERN_LIMIT = 1.0e9f;
static const float PATTERN_EDGE = 1.0e-3f;

uint pattern_hash32(uint v) {
    const uint state = v * 747796405u + 2891336453u;
    const uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

uint pattern_cell_hash(int ix, int iy, int iz, uint seed) {
    return pattern_hash32(uint(ix) ^ pattern_hash32(uint(iy) ^ pattern_hash32(uint(iz) ^ pattern_hash32(seed))));
}

uint pattern_smooth(uint t) {
    const uint u = (t * (12288u - 2u * t)) >> 12u;
    return (u * t) >> 12u;
}

uint pattern_lerp16(uint a, uint b, uint s) { return (a * (4096u - s) + b * s) >> 12u; }

uint pattern_octave_seed(uint seed, uint k) { return pattern_hash32(seed ^ (0x9E3779B9u * (k + 1u))); }

void pattern_lattice(float u, out int cell, out uint frac) {
    precise float c = min(PATTERN_LIMIT, max(-PATTERN_LIMIT, u));
    precise float f = floor(c);
    cell = int(f);
    precise float rest = (c - f) * 4096.0f;
    frac = uint(rest);
}

uint pattern_noise16(uint seed, float ux, float uy, float uz) {
    int ix, iy, iz;
    uint tx, ty, tz;
    pattern_lattice(ux, ix, tx);
    pattern_lattice(uy, iy, ty);
    pattern_lattice(uz, iz, tz);
    const uint sx = pattern_smooth(tx), sy = pattern_smooth(ty), sz = pattern_smooth(tz);
    const uint c000 = pattern_cell_hash(ix, iy, iz, seed) >> 16u;
    const uint c100 = pattern_cell_hash(ix + 1, iy, iz, seed) >> 16u;
    const uint c010 = pattern_cell_hash(ix, iy + 1, iz, seed) >> 16u;
    const uint c110 = pattern_cell_hash(ix + 1, iy + 1, iz, seed) >> 16u;
    const uint c001 = pattern_cell_hash(ix, iy, iz + 1, seed) >> 16u;
    const uint c101 = pattern_cell_hash(ix + 1, iy, iz + 1, seed) >> 16u;
    const uint c011 = pattern_cell_hash(ix, iy + 1, iz + 1, seed) >> 16u;
    const uint c111 = pattern_cell_hash(ix + 1, iy + 1, iz + 1, seed) >> 16u;
    const uint l00 = pattern_lerp16(c000, c100, sx);
    const uint l10 = pattern_lerp16(c010, c110, sx);
    const uint l01 = pattern_lerp16(c001, c101, sx);
    const uint l11 = pattern_lerp16(c011, c111, sx);
    return pattern_lerp16(pattern_lerp16(l00, l10, sy), pattern_lerp16(l01, l11, sy), sz);
}

// How much of a feature of size `feature` a pixel of world size `footprint` keeps: 1 at twice the footprint or more, 0 at the footprint or less, linear between; a footprint of 0 or less means no filtering.
float pattern_filter_weight(float feature, float footprint) {
    if (!(footprint > 0.0f)) return 1.0f;
    return min(1.0f, max(0.0f, feature / footprint - 1.0f));
}

// surface_pattern.hpp's pattern_footprint(): the extent, along each world axis, of the box that holds the pixel's diamond on the surface (the differential of the ray-plane hit). `ray` has planar depth 1, `step_x`
// and `step_y` are what it changes by one pixel right and down; the cosine between the normal and the ray is floored at 1 / 16.
float3 pattern_footprint(float depth, float3 ray, float3 step_x, float3 step_y, float3 normal) {
    const float nn = dot(normal, normal);
    const float rr = dot(ray, ray);
    if (!(nn > 0.0f) || !(rr > 0.0f)) return float3(0.0f);
    const float nr = dot(normal, ray);
    const float lim = 0.0625f * sqrt(nn * rr);
    const float denom = abs(nr) < lim ? (nr < 0.0f ? -lim : lim) : nr;
    const float3 dx = (step_x - ray * (dot(normal, step_x) / denom)) * depth;
    const float3 dy = (step_y - ray * (dot(normal, step_y) / denom)) * depth;
    return abs(dx) + abs(dy);
}

float pattern_tri(float t) {
    const float m = t - 2.0f * floor(0.5f * t);
    return m <= 1.0f ? m : 2.0f - m;
}

// pattern_square_filtered(): a +1/-1 square wave of period 2, box-filtered exactly over `a` cells.
float pattern_square_filtered(float u, float a) {
    precise float c = min(PATTERN_LIMIT, max(-PATTERN_LIMIT, u));
    precise float shifted = c + PATTERN_EDGE;
    if (!(a > 1.0e-5f)) return ((int)floor(shifted) & 1) != 0 ? -1.0f : 1.0f;
    if (a >= 1.0e4f) return 0.0f;
    return (pattern_tri(shifted + 0.5f * a) - pattern_tri(shifted - 0.5f * a)) / a;
}

// pattern_phase_filtered(): the phase i^floor(u) (the carbon weave's factor), box-filtered exactly over `a` cells, as a complex number in a float2 (re, im).
float2 pattern_phase_filtered(float u, float a) {
    const float2 E[4] = { float2(1.0f, 0.0f), float2(0.0f, 1.0f), float2(-1.0f, 0.0f), float2(0.0f, -1.0f) };
    const float2 S[4] = { float2(0.0f, 0.0f), float2(1.0f, 0.0f), float2(1.0f, 1.0f), float2(0.0f, 1.0f) };
    precise float c = min(PATTERN_LIMIT, max(-PATTERN_LIMIT, u));
    precise float shifted = c + PATTERN_EDGE;
    if (!(a > 1.0e-5f)) return E[(int)floor(shifted) & 3];
    if (a >= 1.0e4f) return float2(0.0f, 0.0f);
    precise float th = shifted + 0.5f * a;
    precise float tl = shifted - 0.5f * a;
    const float fh = floor(th);
    const float fl = floor(tl);
    const int mh = (int)fh & 3;
    const int ml = (int)fl & 3;
    const float2 gh = S[mh] + E[mh] * (th - fh);
    const float2 gl = S[ml] + E[ml] * (tl - fl);
    return (gh - gl) / a;
}

float3 pattern_albedo(PatternParams p, float3 position, float3 footprint) {
    if (p.kind == 0u) return p.colour_a.rgb;
    precise float inv = p.inv_scale;
    if (p.kind == 1u || p.kind == 2u) {
        precise float ux = position.x * inv;
        precise float uy = position.y * inv;
        precise float uz = position.z * inv;
        float wave;
        if (p.kind == 1u) {
            wave = pattern_square_filtered(ux, footprint.x * inv) * pattern_square_filtered(uy, footprint.y * inv) * pattern_square_filtered(uz, footprint.z * inv);
        } else if (p.axis == 1u) {
            wave = pattern_square_filtered(uy, footprint.y * inv);
        } else if (p.axis == 2u) {
            wave = pattern_square_filtered(uz, footprint.z * inv);
        } else {
            wave = pattern_square_filtered(ux, footprint.x * inv);
        }
        const float3 mean = 0.5f * (p.colour_a.rgb + p.colour_b.rgb);
        return mean + abs(wave) * ((wave >= 0.0f ? p.colour_a.rgb : p.colour_b.rgb) - mean);
    }
    if (p.kind == 5u) {
        // the carbon weave: Re(P) + Im(P) of the product of the three axes' filtered phases (see surface_pattern.hpp)
        const float2 px = pattern_phase_filtered(position.x * inv, footprint.x * inv);
        const float2 py = pattern_phase_filtered(position.y * inv, footprint.y * inv);
        const float2 pz = pattern_phase_filtered(position.z * inv, footprint.z * inv);
        const float2 pxy = float2(px.x * py.x - px.y * py.y, px.x * py.y + px.y * py.x);
        const float2 q = float2(pxy.x * pz.x - pxy.y * pz.y, pxy.x * pz.y + pxy.y * pz.x);
        const float wave = min(1.0f, max(-1.0f, q.x + q.y));
        const float3 mean = 0.5f * (p.colour_a.rgb + p.colour_b.rgb);
        return mean + abs(wave) * ((wave >= 0.0f ? p.colour_a.rgb : p.colour_b.rgb) - mean);
    }
    const float footprint_m = max(footprint.x, max(footprint.y, footprint.z));
    const float weight[3] = { 0.5f, 0.25f, 0.125f };
    float v = 0.0f;
    for (uint k = 0u; k < 3u; ++k) {
        precise float mul = (float)(1u << k);
        precise float ux = position.x * inv * mul;
        precise float uy = position.y * inv * mul;
        precise float uz = position.z * inv * mul;
        if (p.kind == 4u && k == 2u) {  // the finest octave stretched 4:1 along the blades' axis
            if (p.axis == 1u) uy *= 0.25f; else if (p.axis == 2u) uz *= 0.25f; else ux *= 0.25f;
        }
        const float n = (float)pattern_noise16(pattern_octave_seed(p.seed, k), ux, uy, uz) * (1.0f / 65536.0f);
        const float w = pattern_filter_weight(p.scale / mul, footprint_m);
        v += weight[k] * (0.5f + w * (n - 0.5f));
    }
    {  // the 1 mm grain: a hash per cell, no smoothing
        precise float gx = min(1.0e9f, max(-1.0e9f, position.x * 1000.0f));
        precise float gy = min(1.0e9f, max(-1.0e9f, position.y * 1000.0f));
        precise float gz = min(1.0e9f, max(-1.0e9f, position.z * 1000.0f));
        const uint h = pattern_cell_hash((int)floor(gx), (int)floor(gy), (int)floor(gz), pattern_octave_seed(p.seed, 3u)) >> 16u;
        const float g = (float)h * (1.0f / 65536.0f);
        const float w = pattern_filter_weight(0.001f, footprint_m);
        v += 0.125f * (0.5f + w * (g - 0.5f));
    }
    const float m = min(1.0f, max(0.0f, p.contrast * v));
    return p.colour_a.rgb + (p.colour_b.rgb - p.colour_a.rgb) * m;
}
