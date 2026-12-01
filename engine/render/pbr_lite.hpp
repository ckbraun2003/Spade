#pragma once
// ---------------------------------------------------------------------------
// pbr_lite.hpp -- realistic-materials slice B (docs/design/rendering/plans/2026-12-01-realistic-materials.md section 2): the PBR-lite shading model as PURE functions of a metallic, a roughness, a
// unit normal, a unit direction to the eye and the scene's Lighting. No Material field, no format, no raster hook yet: wiring it to a material (and the per-pixel fill, the ground, the marcher) comes
// after Core's MaterialDesc::pbr.
//
// RED STUB: every function returns zero, so tests/test_render_pbr_lite.cpp builds and fails on its analytic values. The model table and the real bodies arrive with the GREEN commit.
// ---------------------------------------------------------------------------

#include <glm/glm.hpp>

#include "render/scene.hpp"

namespace spade::render {

struct PbrParams {
    float metallic = 0.0f;   // 0 dielectric .. 1 metal
    float roughness = 1.0f;  // 0.04 .. 1
};

inline constexpr float kPbrDielectricF0 = 0.04f;
// Kelemen's visibility 1 / (4 L.H^2) has L.H^2 floored here, so the visibility never exceeds 1 / (4 x 0.8) = 0.3125: with 1/2 (a right angle between the sun and the eye) a white metal seen at a grazing
// angle reflected 1.35 of the light it receives at roughness 1 (a numeric sum, in the test); with 0.8 it never reflects more than 0.969, at any eye angle.
inline constexpr float kPbrVisibilityFloorLh2 = 0.8f;

// What one pixel's shading is made of; the parts a shadow touches are kept apart (a shadow removes diffuse_sun and specular_sun, never the rest).
struct PbrShaded {
    glm::vec3 diffuse{0.0f};       // base * (1 - metallic) * (sun N.L + ambient): today's Lambert for metallic 0
    glm::vec3 diffuse_sun{0.0f};   // the sun part of diffuse
    glm::vec3 specular_sun{0.0f};  // the sun's GGX lobe
    glm::vec3 reflection{0.0f};    // the sky reflection
    [[nodiscard]] glm::vec3 combined() const { return diffuse + specular_sun + reflection; }
    [[nodiscard]] glm::vec3 sun() const { return diffuse_sun + specular_sun; }
};

[[nodiscard]] inline float pbr_alpha(float roughness) { (void)roughness; return 0.0f; }
[[nodiscard]] inline float pbr_ggx_d(float n_dot_h, float alpha) { (void)n_dot_h; (void)alpha; return 0.0f; }
[[nodiscard]] inline float pbr_visibility(float l_dot_h) { (void)l_dot_h; return 0.0f; }
[[nodiscard]] inline glm::vec3 pbr_f0(const glm::vec3& base, float metallic) { (void)base; (void)metallic; return glm::vec3(0.0f); }
[[nodiscard]] inline glm::vec3 pbr_fresnel_schlick(const glm::vec3& f0, float cos_theta) { (void)f0; (void)cos_theta; return glm::vec3(0.0f); }
[[nodiscard]] inline glm::vec3 pbr_fresnel_rough(const glm::vec3& f0, float cos_theta, float roughness) { (void)f0; (void)cos_theta; (void)roughness; return glm::vec3(0.0f); }
[[nodiscard]] inline PbrShaded shade_pixel_pbr(const glm::vec3& base, const PbrParams& params, const Lighting& lighting, const glm::vec3& normal, const glm::vec3& to_eye) {
    (void)base; (void)params; (void)lighting; (void)normal; (void)to_eye;
    return PbrShaded{};
}

}  // namespace spade::render
