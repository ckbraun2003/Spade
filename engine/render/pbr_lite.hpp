#pragma once
// ---------------------------------------------------------------------------
// pbr_lite.hpp -- realistic-materials slice B (docs/design/rendering/plans/2026-12-01-realistic-materials.md section 2): the PBR-lite shading model as PURE functions of a metallic, a roughness, a
// unit normal, a unit direction to the eye and the scene's Lighting. No Material field, no format, no raster hook yet: wiring it to a material (and the per-pixel fill, the ground, the marcher)
// comes after Core's MaterialDesc::pbr. fp32; + - * / and sqrt only (no libm: the source scans hold it), the fifth power as multiplies.
//
// THE MODEL, every constant (a test written from this table in double is TD's MB3; tests/test_render_pbr_lite.cpp holds each line to a closed form):
//
//   N unit normal, V unit direction to the eye, L = lighting.sun_direction (unit, toward the sun), H = normalize(L + V), N.L, N.V, N.H, L.H dot products (N.L, N.H, L.H clamped to >= 0, N.V to [0, 1]).
//   metallic m in [0, 1]; roughness r in [0.04, 1] (Core's validator refuses outside it; nothing here clamps). alpha = r * r.
//   base = the material's base colour (linear RGB).
//
//   F0          = base * m + 0.04 * (1 - m)                                    (0.04: a dielectric reflects 4% at normal incidence, whatever its colour)
//   Schlick     F(c)  = 1 * x5 + F0 * (1 - x5),            x = 1 - c, x5 = x^5   (F0 at c = 1, exactly 1 at c = 0)
//   damped      Fr(c) = max(1 - r, F0) * x5 + F0 * (1 - x5)                       (the sky reflection's: a rough surface has no rim; per channel)
//   D (GGX)     D(N.H) = alpha^2 / (pi * ((1 - (N.H)^2) + (N.H)^2 alpha^2)^2)     (= alpha^2 / (pi ((N.H)^2 (alpha^2 - 1) + 1)^2) without the cancellation at the peak; normalised: the
//                                                                                   integral of D (N.H) over the hemisphere is 1)
//   V (visib.)  V = 0.5 / (N.L sqrt((N.V)^2 (1 - alpha^2) + alpha^2) + N.V sqrt((N.L)^2 (1 - alpha^2) + alpha^2))
//                                                                                 (height-correlated Smith GGX, Heitz 2014, the form Filament ships; no tuned constant; 1/4 at N.L = N.V = 1)
//
//   diffuse        = base * (1 - m) * (sun_color * sun_intensity * N.L + ambient_color)          (exactly shade_vertex_color's for m = 0)
//   diffuse_sun    = base * (1 - m) *  sun_color * sun_intensity * N.L
//   specular_sun   = sun_color * sun_intensity * pi * D(N.H) * V(N.L, N.V) * F(L.H) * N.L        when N.L > 0 and N.V > 0, else 0
//                    (pi because this engine's Lambert has no 1 / pi: radiance = albedo * sun * N.L, so a lobe whose BRDF integrates to F must carry the pi to sit on the same scale)
//   reflection     = ( sky(R) * (1 - r^2) + ambient_color * r^2 ) * Fr(N.V),     R = 2 (N.V) N - V,  sky() = sky_gradient_color(lighting, R)
//   combined       = diffuse + specular_sun + reflection;     sun = diffuse_sun + specular_sun       (a shadow removes `sun` and nothing else: the ambient diffuse and the reflection stay)
//
// Unlit and emissive materials never reach this (the caller keeps today's path for them). No point lights, no IBL, no clear coat, no anisotropy, no subsurface, no normal maps (RS6).
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "core/error.hpp"
#include "render/scene.hpp"

namespace spade::render {

inline constexpr float kPbrDielectricF0 = 0.04f;
inline constexpr float kPbrRoughnessFloor = 0.04f;

// Refused by name before anything is drawn: a metallic outside 0..1 or not finite, a roughness outside 0.04..1 or not finite. (Core's validator refuses the same in a world; a hand-built scene is held to it here.)
[[nodiscard]] inline Result<void> validate_pbr(const PbrParams& p) {
    const auto refuse = [](std::string why) { return Result<void>(std::unexpected(Error{Code::invalid_argument, "pbr: " + std::move(why)})); };
    if (!(std::isfinite(p.metallic) && p.metallic >= 0.0f && p.metallic <= 1.0f)) return refuse("metallic must be finite, 0 to 1");
    if (!(std::isfinite(p.roughness) && p.roughness >= kPbrRoughnessFloor && p.roughness <= 1.0f)) return refuse("roughness must be finite, 0.04 to 1");
    return {};
}

// Every material of a scene held to what the renderers can draw: a pattern kind out of range (carbon, until slice D), a pattern field outside its range, a pbr outside its range. Refused by name
// ("materials[i].pattern: ..." / "materials[i].pbr: ..."), before any pixel, by EVERY path that shades a material: render() and render_camera_frame() both call this one function.
[[nodiscard]] inline Result<void> validate_material_surfaces(const std::vector<Material>& materials) {
    for (size_t i = 0; i < materials.size(); ++i) {
        if (materials[i].pattern) {
            if (Result<void> valid = validate_surface_pattern(*materials[i].pattern); !valid) {
                return std::unexpected(Error{valid.error().code, "materials[" + std::to_string(i) + "].pattern: " + valid.error().context});
            }
        }
        if (materials[i].pbr) {
            if (Result<void> valid = validate_pbr(*materials[i].pbr); !valid) {
                return std::unexpected(Error{valid.error().code, "materials[" + std::to_string(i) + "]." + valid.error().context});
            }
        }
    }
    return {};
}

inline constexpr float kPbrPi = 3.14159265f;

// What one pixel's shading is made of; the parts a shadow touches are kept apart (a shadow removes diffuse_sun and specular_sun, never the rest).
struct PbrShaded {
    glm::vec3 diffuse{0.0f};       // base * (1 - metallic) * (sun N.L + ambient): today's Lambert for metallic 0
    glm::vec3 diffuse_sun{0.0f};   // the sun part of diffuse
    glm::vec3 specular_sun{0.0f};  // the sun's GGX lobe
    glm::vec3 reflection{0.0f};    // the sky reflection
    [[nodiscard]] glm::vec3 combined() const { return diffuse + specular_sun + reflection; }
    [[nodiscard]] glm::vec3 sun() const { return diffuse_sun + specular_sun; }
};

[[nodiscard]] inline float pbr_alpha(float roughness) { return roughness * roughness; }

// D from the half-vector's two parts: sin2_h = 1 - (N.H)^2 (the squared length of H's part along the surface) and cos2_h = (N.H)^2. Taking sin2_h from the tangential part of H, not from 1 - nh * nh, keeps the
// peak accurate at the roughness floor: there the lobe is 0.0016 rad wide, and a float N.H near 1 carries about 5% error in 1 - nh * nh.
[[nodiscard]] inline float pbr_ggx_d_parts(float sin2_h, float cos2_h, float alpha) {
    const float alpha2 = alpha * alpha;
    const float d = sin2_h + cos2_h * alpha2;  // (N.H)^2 (alpha^2 - 1) + 1 without the cancellation at the peak
    return alpha2 / (kPbrPi * d * d);
}

[[nodiscard]] inline float pbr_ggx_d(float n_dot_h, float alpha) { return pbr_ggx_d_parts(1.0f - n_dot_h * n_dot_h, n_dot_h * n_dot_h, alpha); }

// Height-correlated Smith GGX visibility (Heitz 2014): needs N.L > 0 and N.V > 0 (alpha >= 0.0016, so the denominator is never 0).
[[nodiscard]] inline float pbr_visibility(float n_dot_l, float n_dot_v, float alpha) {
    const float alpha2 = alpha * alpha;
    const float ggx_v = n_dot_l * std::sqrt(n_dot_v * n_dot_v * (1.0f - alpha2) + alpha2);
    const float ggx_l = n_dot_v * std::sqrt(n_dot_l * n_dot_l * (1.0f - alpha2) + alpha2);
    return 0.5f / (ggx_v + ggx_l);
}

[[nodiscard]] inline glm::vec3 pbr_f0(const glm::vec3& base, float metallic) { return base * metallic + glm::vec3(kPbrDielectricF0) * (1.0f - metallic); }

namespace pbr_detail {
[[nodiscard]] inline float fifth_power_of_complement(float cos_theta) {
    const float x = 1.0f - std::min(std::max(cos_theta, 0.0f), 1.0f);
    const float x2 = x * x;
    return x2 * x2 * x;
}
}  // namespace pbr_detail

[[nodiscard]] inline glm::vec3 pbr_fresnel_schlick(const glm::vec3& f0, float cos_theta) {
    const float x5 = pbr_detail::fifth_power_of_complement(cos_theta);
    return glm::vec3(x5) + f0 * (1.0f - x5);
}

[[nodiscard]] inline glm::vec3 pbr_fresnel_rough(const glm::vec3& f0, float cos_theta, float roughness) {
    const float x5 = pbr_detail::fifth_power_of_complement(cos_theta);
    return glm::max(glm::vec3(1.0f - roughness), f0) * x5 + f0 * (1.0f - x5);
}

// `normal` and `to_eye` unit, in world space; `base` the material's colour. Pure and deterministic: the same inputs give the same bytes.
[[nodiscard]] inline PbrShaded shade_pixel_pbr(const glm::vec3& base, const PbrParams& params, const Lighting& lighting, const glm::vec3& normal, const glm::vec3& to_eye) {
    const glm::vec3& l = lighting.sun_direction;
    const float n_dot_l = std::max(glm::dot(normal, l), 0.0f);
    const glm::vec3 sun_term = lighting.sun_color * (lighting.sun_intensity * n_dot_l);
    const glm::vec3 diffuse_base = base * (1.0f - params.metallic);
    PbrShaded out;
    out.diffuse = diffuse_base * (sun_term + lighting.ambient_color);
    out.diffuse_sun = diffuse_base * sun_term;

    const float n_dot_v_signed = glm::dot(normal, to_eye);
    const float n_dot_v = std::min(std::max(n_dot_v_signed, 0.0f), 1.0f);
    const glm::vec3 f0 = pbr_f0(base, params.metallic);
    if (n_dot_l > 0.0f && n_dot_v > 0.0f) {
        const glm::vec3 sum = l + to_eye;
        const float length2 = glm::dot(sum, sum);
        if (length2 > 0.0f) {
            const glm::vec3 h = sum * (1.0f / std::sqrt(length2));
            const float n_dot_h = std::max(glm::dot(normal, h), 0.0f);
            const glm::vec3 h_along = h - normal * glm::dot(normal, h);  // H's part along the surface: |h_along|^2 = 1 - (N.H)^2 without the cancellation
            const float l_dot_h = std::max(glm::dot(l, h), 0.0f);
            const float alpha = pbr_alpha(params.roughness);
            const float lobe = kPbrPi * pbr_ggx_d_parts(glm::dot(h_along, h_along), n_dot_h * n_dot_h, alpha) * pbr_visibility(n_dot_l, n_dot_v, alpha) * n_dot_l;
            out.specular_sun = lighting.sun_color * (lighting.sun_intensity * lobe) * pbr_fresnel_schlick(f0, l_dot_h);
        }
    }

    const glm::vec3 mirror = normal * (2.0f * n_dot_v_signed) - to_eye;
    const float r2 = params.roughness * params.roughness;
    const glm::vec3 sky = sky_gradient_color(lighting, mirror) * (1.0f - r2) + lighting.ambient_color * r2;
    out.reflection = sky * pbr_fresnel_rough(f0, n_dot_v, params.roughness);
    return out;
}

}  // namespace spade::render
