// The blow-up film's view (O271, Cameron via Oversight): ONE slow orbit about the swirl's axis across the footage, eased at both ends, the axis at the frame's centre at every angle, the readout panel clear of the
// strands at every angle, and a colour key (a log bar, low to high) inside the panel. STUBS (RED): the tests come first.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "blowup_captions.hpp"
#include "blowup_paths.hpp"
#include "recorder.hpp"
#include "render/target.hpp"

namespace flow_movie {

inline constexpr double kBlowupOrbitDegrees = 360.0;
// The key's bar, inside the readout panel below its four readout rows.
inline constexpr PixelRect kBlowupColourKey{40, 222, 740, 240};

// The camera's azimuth about the axis at footage frame `frame` of `frames`: 0 at the first, kBlowupOrbitDegrees at the last, eased (smoothstep) so its rate is zero at both ends. STUB.
[[nodiscard]] inline double blowup_orbit_azimuth(uint32_t frame, uint32_t frames) {
    (void)frame;
    (void)frames;
    return 28.0;
}

// The camera `distance` from the origin, at `azimuth_deg` and `elevation_deg`, looking at the origin (the axis projects to the frame's centre). STUB: the old shifted view.
[[nodiscard]] inline spade::render::Camera blowup_camera(float distance, float azimuth_deg, float elevation_deg) {
    const float az = glm::radians(azimuth_deg), el = glm::radians(elevation_deg);  // as views.cpp's orbit(): azimuth about +y from +z, elevation above the horizontal
    const glm::vec3 from(std::cos(el) * std::sin(az), std::sin(el), std::cos(el) * std::cos(az));
    spade::render::Camera camera;
    camera.position = distance * from;
    camera.orientation = glm::quatLookAt(-from, glm::vec3(0.0f, 1.0f, 0.0f));
    camera.near_plane = 0.01f * distance;
    camera.far_plane = 100.0f * distance;
    return shifted_right_of_panel(camera, 0.1f * distance);  // STUB: the old shift
}

struct PixelPoint {
    float x = 0.0f, y = 0.0f;
    bool ok = false;  // false: behind the camera
};
// Where a world point lands in a width x height picture, by the pinhole the film draws with.
[[nodiscard]] inline PixelPoint project_to_pixel(const spade::render::Camera& camera, const glm::vec3& p, float fov_y_radians, uint32_t width, uint32_t height) {
    const glm::vec3 right = camera.orientation * glm::vec3(1.0f, 0.0f, 0.0f), up = camera.orientation * glm::vec3(0.0f, 1.0f, 0.0f), forward = camera.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
    const glm::vec3 v = p - camera.position;
    const float depth = glm::dot(v, forward);
    if (!(depth > 1.0e-4f)) return {};
    const float tan_half = std::tan(0.5f * fov_y_radians), aspect = static_cast<float>(width) / static_cast<float>(height);
    return {(0.5f + 0.5f * glm::dot(v, right) / (depth * tan_half * aspect)) * static_cast<float>(width), (0.5f - 0.5f * glm::dot(v, up) / (depth * tan_half)) * static_cast<float>(height), true};
}

// The camera distance for a frame's points: the smallest at which every point, with `tube_half_px` of strand around it, is inside the picture and outside the readout panel, at EVERY azimuth of the orbit
// (so it does not depend on the angle and the swirl does not breathe). STUB: the old fit at azimuth 28.
[[nodiscard]] inline float blowup_view_distance(const std::vector<glm::vec3>& points, float elevation_deg, float fov_y_radians, uint32_t width, uint32_t rows, float tube_half_px, float start) {
    (void)tube_half_px;
    const float aspect = static_cast<float>(width) / static_cast<float>(rows);
    return projected_fit_distance(points, [&](float d) { return blowup_camera(d, 28.0f, elevation_deg); }, fov_y_radians, aspect, kBlowupPathsMargin, start);
}

// The key's text under its bar, and the caption that carries it (row 5, inside the panel). STUB.
[[nodiscard]] inline std::string colour_key_label(const OmegaScale& scale) {
    (void)scale;
    return {};
}
[[nodiscard]] inline Caption colour_key_caption(const OmegaScale& scale) { return Caption{.row = 0, .text = colour_key_label(scale)}; }

// Paints the key's bar into an RGBA8 frame: column x of the rect is the scale's colour at (x - x0 + 0.5) / width along the log axis. False, the frame unchanged, when the frame is not width x height RGBA8. STUB.
[[nodiscard]] inline bool draw_colour_key(std::vector<uint8_t>& frame, uint32_t width, uint32_t height, const PixelRect& rect) {
    (void)frame;
    (void)width;
    (void)height;
    (void)rect;
    return false;
}

}  // namespace flow_movie
