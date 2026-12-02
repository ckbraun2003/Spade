#pragma once
// ---------------------------------------------------------------------------
// pbr_glsl.hpp -- realistic-materials slice C: PBR-lite (render/pbr_lite.hpp) in GLSL, one function for one, in the CPU module's own order and with its constants. gl_renderer.cpp's mesh, ground and marched-subtree
// programs include this string, so what tests/test_gpu_gl_renderer.cpp holds to the CPU is what the renderer runs.
//
// THE FUNCTION IS PURE: the lighting comes in as arguments (each program has its own uniforms for it), and the result comes back as the two parts a shadow treats differently: `combined` (diffuse + the sun's lobe +
// the sky reflection) and `sun` (the diffuse sun term + the lobe): a shadowed pixel is combined - sun * (1 - lit), as the CPU's `shaded.combined() - shaded.sun() * (1.0f - lit)`. It needs kCommonSrc before it, for
// sky_gradient_color(), the one sky the CPU's sky_gradient_color(lighting, dir) is.
//
// fp32 throughout, as the CPU's. No `precise`: unlike the pattern twin, nothing here is an integer or a lattice position that a fused multiply-add could move across a cell edge; the model is smooth in every
// input, and the two renderers agree to the band the lit paths already agree to (tests/test_gpu_gl_renderer.cpp, MC1).
// ---------------------------------------------------------------------------

namespace spade::render_gl {

inline constexpr const char* kPbrGlsl = R"GLSL(
const float PBR_PI = 3.14159265;
const float PBR_DIELECTRIC_F0 = 0.04;

float pbr_x5(float cos_theta) {
    float x = 1.0 - min(max(cos_theta, 0.0), 1.0);
    float x2 = x * x;
    return x2 * x2 * x;
}

vec3 pbr_fresnel_schlick(vec3 f0, float cos_theta) {
    float x5 = pbr_x5(cos_theta);
    return vec3(x5) + f0 * (1.0 - x5);
}

vec3 pbr_fresnel_rough(vec3 f0, float cos_theta, float roughness) {
    float x5 = pbr_x5(cos_theta);
    return max(vec3(1.0 - roughness), f0) * x5 + f0 * (1.0 - x5);
}

// D from the half-vector's two parts: sin2_h = |H along the surface|^2 and cos2_h = (N.H)^2 (render/pbr_lite.hpp's pbr_ggx_d_parts).
float pbr_ggx_d_parts(float sin2_h, float cos2_h, float alpha) {
    float alpha2 = alpha * alpha;
    float d = sin2_h + cos2_h * alpha2;
    return alpha2 / (PBR_PI * d * d);
}

// Height-correlated Smith GGX visibility; needs N.L > 0 and N.V > 0.
float pbr_visibility(float n_dot_l, float n_dot_v, float alpha) {
    float alpha2 = alpha * alpha;
    float ggx_v = n_dot_l * sqrt(n_dot_v * n_dot_v * (1.0 - alpha2) + alpha2);
    float ggx_l = n_dot_v * sqrt(n_dot_l * n_dot_l * (1.0 - alpha2) + alpha2);
    return 0.5 / (ggx_v + ggx_l);
}

// shade_pixel_pbr(): `normal` and `to_eye` unit, in world space; `base` the material's (or its pattern's) colour; l the unit direction toward the sun. `sun_color` already carries nothing of the intensity: it is
// multiplied here, as the CPU does (lighting.sun_color * lighting.sun_intensity).
void shade_pixel_pbr(vec3 base, float metallic, float roughness, vec3 l, vec3 sun_color, float sun_intensity, vec3 ambient, vec3 normal, vec3 to_eye, out vec3 combined, out vec3 sun) {
    float n_dot_l = max(dot(normal, l), 0.0);
    vec3 sun_term = sun_color * (sun_intensity * n_dot_l);
    vec3 diffuse_base = base * (1.0 - metallic);
    vec3 diffuse = diffuse_base * (sun_term + ambient);
    vec3 diffuse_sun = diffuse_base * sun_term;

    float n_dot_v_signed = dot(normal, to_eye);
    float n_dot_v = min(max(n_dot_v_signed, 0.0), 1.0);
    vec3 f0 = base * metallic + vec3(PBR_DIELECTRIC_F0) * (1.0 - metallic);
    vec3 specular_sun = vec3(0.0);
    if (n_dot_l > 0.0 && n_dot_v > 0.0) {
        vec3 half_sum = l + to_eye;
        float length2 = dot(half_sum, half_sum);
        if (length2 > 0.0) {
            vec3 h = half_sum * (1.0 / sqrt(length2));
            float n_dot_h = max(dot(normal, h), 0.0);
            vec3 h_along = h - normal * dot(normal, h);  // H's part along the surface: |h_along|^2 = 1 - (N.H)^2 without the cancellation
            float l_dot_h = max(dot(l, h), 0.0);
            float alpha = roughness * roughness;
            float lobe = PBR_PI * pbr_ggx_d_parts(dot(h_along, h_along), n_dot_h * n_dot_h, alpha) * pbr_visibility(n_dot_l, n_dot_v, alpha) * n_dot_l;
            specular_sun = sun_color * (sun_intensity * lobe) * pbr_fresnel_schlick(f0, l_dot_h);
        }
    }

    vec3 mirror = normal * (2.0 * n_dot_v_signed) - to_eye;
    float r2 = roughness * roughness;
    vec3 sky = sky_gradient_color(mirror) * (1.0 - r2) + ambient * r2;
    vec3 reflection = sky * pbr_fresnel_rough(f0, n_dot_v, roughness);

    combined = diffuse + specular_sun + reflection;
    sun = diffuse_sun + specular_sun;
}
)GLSL";

}  // namespace spade::render_gl
