#pragma once
// ---------------------------------------------------------------------------
// pattern_glsl.hpp -- O168 stage 3: the procedural surface pattern (render/surface_pattern.hpp) in GLSL. STUB (RED): the functions exist and return zero until the port is written.
// ---------------------------------------------------------------------------

namespace spade::render_gl {

inline constexpr const char* kPatternGlsl = R"GLSL(
struct PatternParams {
    vec4 colour_a;
    vec4 colour_b;
    uint kind;
    uint seed;
    uint axis;
    float inv_scale;
    float scale;
    float contrast;
    uint pad0;
    uint pad1;
};

uint pattern_hash32(uint v) { return 0u; }
uint pattern_cell_hash(int ix, int iy, int iz, uint seed) { return 0u; }
uint pattern_smooth(uint t) { return 0u; }
uint pattern_lerp16(uint a, uint b, uint s) { return 0u; }
uint pattern_octave_seed(uint seed, uint k) { return 0u; }
uint pattern_noise16(uint seed, float ux, float uy, float uz) { return 0u; }
float pattern_filter_weight(float feature, float footprint) { return 0.0; }
vec3 pattern_albedo(PatternParams p, vec3 position, float footprint) { return vec3(0.0); }
)GLSL";

}  // namespace spade::render_gl
