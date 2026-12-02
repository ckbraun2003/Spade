#include "render/camera_shade.hpp"

#include "core/srgb.hpp"  // spade::srgb_from_linear: the exact round-to-nearest sRGB byte, no libm
#include "render/pbr_lite.hpp"
#include "render/surface_pattern.hpp"

namespace spade::render {

glm::vec3 shade_ray(const RenderScene& scene, const RayScene& rays, const Ray& ray, const CameraShading& shading) {
    const glm::vec3 dir(ray.direction);
    const RayHit hit = rays.trace(ray);
    const glm::vec3 sky = sky_gradient_color(scene.lighting, dir);
    if (hit.kind == RayHitKind::none) return sky;
    const Material fallback{};
    const Material& material = hit.material < scene.materials.size() ? scene.materials[hit.material] : fallback;
    glm::vec3 surface;
    if (material.shading == 0u && material.pbr.has_value()) {
        // Realistic-materials slice B / MB13: a lambert material that carries pbr takes the one shade_pixel_pbr, as the raster does, at the hit and along the ray (a point sample: the pattern, when there is one, at
        // footprint 0; no shadow, as every sensor frame here). The sensor takes no new field: the material carries the pbr.
        glm::vec3 base = glm::vec3(material.base_color);
        if (material.pattern.has_value() && material.pattern->kind != PatternKind::none) {
            const glm::dvec3 at = ray.origin + ray.direction * hit.t;
            base = pattern_albedo(*material.pattern, glm::vec3(at), 0.0f);
        }
        surface = shade_pixel_pbr(base, *material.pbr, scene.lighting, hit.normal, -dir).combined();
    } else if (material.shading == 0u && material.pattern.has_value() && material.pattern->kind != PatternKind::none) {
        // O168 / realistic-materials slice A: a lambert material that carries a pattern is lit as a white material and takes the pattern's albedo at the hit, as the raster path does. A camera pixel is the
        // ray through its centre (a point sample: this file's own contract), so the footprint is 0 and the pattern is the hard one.
        Material white = material;
        white.base_color = glm::vec4(1.0f, 1.0f, 1.0f, material.base_color.a);
        const glm::dvec3 at = ray.origin + ray.direction * hit.t;
        surface = shade_vertex_color(white, scene.lighting, hit.normal).combined * pattern_albedo(*material.pattern, glm::vec3(at), 0.0f);
    } else {
        surface = shade_vertex_color(material, scene.lighting, hit.normal).combined;
    }
    return horizon_blend(surface, sky, static_cast<float>(hit.t), shading.atmosphere_onset, shading.atmosphere_strength);
}

uint8_t srgb_byte(float linear) { return spade::srgb_from_linear(static_cast<double>(linear)); }

uint32_t channel_count(const CameraShading& shading) { return shading.grey ? 1u : 3u; }

uint32_t encode_pixel(const glm::vec3& linear, const CameraShading& shading, uint8_t* out) {
    const glm::vec3 exposed = linear * shading.exposure;
    if (shading.grey) {
        out[0] = srgb_byte(0.2126f * exposed.x + 0.7152f * exposed.y + 0.0722f * exposed.z);
        return 1u;
    }
    out[0] = srgb_byte(exposed.x);
    out[1] = srgb_byte(exposed.y);
    out[2] = srgb_byte(exposed.z);
    return 3u;
}

}  // namespace spade::render
