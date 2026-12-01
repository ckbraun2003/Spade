// pick.cpp -- pick_at (see pick.hpp): the CPU raster's own camera ray through a continuous pixel, traced on the RayScene. + - * / and sqrt only (tan32 for the field of view), SR-14.

#include "render/pick.hpp"

#include <cmath>
#include <string>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "render/scene.hpp"  // tan32

namespace spade::render {

namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] Error refusal(const std::string& what) { return Error{Code::invalid_argument, "pick_at " + what}; }

[[nodiscard]] bool finite(double v) { return std::isfinite(v); }

// "" when the camera can be one, else the first thing wrong, naming the field.
[[nodiscard]] std::string camera_issue(const Camera& c) {
    const double fov = static_cast<double>(c.fov_y_radians);
    if (!finite(fov) || !(fov > 0.0) || !(fov < kPi)) return "fov_y_radians must be finite and in (0, pi)";
    const double near_p = static_cast<double>(c.near_plane), far_p = static_cast<double>(c.far_plane);
    if (!finite(near_p) || !(near_p > 0.0)) return "near_plane must be finite and above 0";
    if (!finite(far_p) || !(far_p > near_p)) return "far_plane must be finite and above near_plane";
    if (!finite(static_cast<double>(c.position.x)) || !finite(static_cast<double>(c.position.y)) || !finite(static_cast<double>(c.position.z))) return "position must be finite";
    const double qw = static_cast<double>(c.orientation.w), qx = static_cast<double>(c.orientation.x), qy = static_cast<double>(c.orientation.y), qz = static_cast<double>(c.orientation.z);
    if (!finite(qw) || !finite(qx) || !finite(qy) || !finite(qz)) return "orientation must be finite";
    if (!(qw * qw + qx * qx + qy * qy + qz * qz > 0.0)) return "orientation must not be the zero quaternion";
    return {};
}

}  // namespace

Result<RayHit> pick_at(const RayScene& rays, const Camera& camera, uint32_t width, uint32_t height, double x, double y, uint32_t layer_mask) {
    // No RayScene item carries a layer yet (mesh draw items have none), so the mask has nothing to gate: every item is unlayered and always drawn, hence always pickable.
    (void)layer_mask;

    if (width == 0u) return std::unexpected(refusal("width: must be above 0"));
    if (height == 0u) return std::unexpected(refusal("height: must be above 0"));
    const double w = static_cast<double>(width), h = static_cast<double>(height);
    if (!finite(x) || !(x >= 0.0) || !(x < w)) return std::unexpected(refusal("x: must be finite and in [0, width) = [0, " + std::to_string(width) + "), got " + std::to_string(x)));
    if (!finite(y) || !(y >= 0.0) || !(y < h)) return std::unexpected(refusal("y: must be finite and in [0, height) = [0, " + std::to_string(height) + "), got " + std::to_string(y)));
    if (const std::string why = camera_issue(camera); !why.empty()) return std::unexpected(refusal("camera: " + why));

    // The CPU raster's own camera ray (raster_cpu.cpp's ray table): NDC of the pixel, the direction in the camera frame (+x right, +y up, -z forward), turned by the orientation.
    const double f = 1.0 / tan32(static_cast<double>(camera.fov_y_radians) * 0.5);
    const double aspect = w / h;
    const double x_ndc = 2.0 * x / w - 1.0;
    const double y_ndc = 1.0 - 2.0 * y / h;
    const glm::dvec3 cam_dir(x_ndc * aspect / f, y_ndc / f, -1.0);
    const glm::dquat q = glm::normalize(glm::dquat(static_cast<double>(camera.orientation.w), static_cast<double>(camera.orientation.x), static_cast<double>(camera.orientation.y),
                                                   static_cast<double>(camera.orientation.z)));
    const double len = glm::length(cam_dir);  // the planar depth of a hit is t / len (the camera-frame z of the unit direction is -1 / len)

    Ray ray;
    ray.origin = glm::dvec3(static_cast<double>(camera.position.x), static_cast<double>(camera.position.y), static_cast<double>(camera.position.z));
    ray.direction = glm::normalize(q * cam_dir);
    ray.t_min = static_cast<double>(camera.near_plane) * len;  // near and far are PLANE depths, as the raster clips them: a pick agrees with the picture
    ray.t_max = static_cast<double>(camera.far_plane) * len;
    return rays.trace(ray);
}

}  // namespace spade::render
