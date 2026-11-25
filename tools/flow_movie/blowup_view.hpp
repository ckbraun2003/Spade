// The blow-up film's view (O271, Cameron via Oversight): ONE slow orbit about the swirl's axis across the footage, eased at both ends, the axis at the frame's centre at every angle, the readout panel clear of the
// strands at every angle, and a colour key (a log bar, low to high) inside the panel.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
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

// The camera's azimuth about the axis at footage frame `frame` of `frames`: 0 at the first, kBlowupOrbitDegrees at the last, eased (smoothstep of the frame's place) so its rate is zero at both ends.
[[nodiscard]] inline double blowup_orbit_azimuth(uint32_t frame, uint32_t frames) {
    if (frames < 2u) return 0.0;
    const double s = std::min(1.0, static_cast<double>(frame) / static_cast<double>(frames - 1u));
    return kBlowupOrbitDegrees * s * s * (3.0 - 2.0 * s);
}

// The camera `distance` from the origin, at `azimuth_deg` and `elevation_deg`, looking at the origin: the axis projects to the frame's centre column at every angle and the swirl's centre to its centre row.
[[nodiscard]] inline spade::render::Camera blowup_camera(float distance, float azimuth_deg, float elevation_deg) {
    const float az = glm::radians(azimuth_deg), el = glm::radians(elevation_deg);  // as views.cpp's orbit(): azimuth about +y from +z, elevation above the horizontal
    const glm::vec3 from(std::cos(el) * std::sin(az), std::sin(el), std::cos(el) * std::cos(az));
    spade::render::Camera camera;
    camera.position = distance * from;
    camera.orientation = glm::quatLookAt(-from, glm::vec3(0.0f, 1.0f, 0.0f));
    camera.near_plane = 0.01f * distance;
    camera.far_plane = 100.0f * distance;
    return camera;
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

// The camera distance for a frame's points: the smallest, from `start` growing 4% a step, at which every point, with `tube_half_px` of strand around it, is inside the picture (with the film's margin) and
// outside the readout panel, at EVERY one of eight azimuths 45 degrees apart (so it does not depend on the angle and the swirl does not breathe as it turns).
[[nodiscard]] inline float blowup_view_distance(const std::vector<glm::vec3>& points, float elevation_deg, float fov_y_radians, uint32_t width, uint32_t rows, float tube_half_px, float start) {
    const float keep_x = (1.0f - kBlowupPathsMargin) * 0.5f * static_cast<float>(width), keep_y = (1.0f - kBlowupPathsMargin) * 0.5f * static_cast<float>(rows);
    const float cx = 0.5f * static_cast<float>(width), cy = 0.5f * static_cast<float>(rows);
    const PixelRect panel = kBlowupReadoutPanel;
    float distance = start;
    for (int step = 0; step < 400; ++step) {
        bool clear = true;
        for (int i = 0; i < 8 && clear; ++i) {
            const spade::render::Camera camera = blowup_camera(distance, 45.0f * static_cast<float>(i), elevation_deg);
            for (const glm::vec3& p : points) {
                const PixelPoint px = project_to_pixel(camera, p, fov_y_radians, width, rows);
                const bool in_panel = px.x + tube_half_px > static_cast<float>(panel.x0) && px.x - tube_half_px < static_cast<float>(panel.x1) && px.y + tube_half_px > static_cast<float>(panel.y0) &&
                                      px.y - tube_half_px < static_cast<float>(panel.y1);
                if (!px.ok || std::fabs(px.x - cx) + tube_half_px > keep_x || std::fabs(px.y - cy) + tube_half_px > keep_y || in_panel) {
                    clear = false;
                    break;
                }
            }
        }
        if (clear) return distance;
        distance *= 1.04f;
    }
    return distance;
}

// The key's text under its bar, and the caption that carries it (row 5, inside the panel, below the bar).
[[nodiscard]] inline std::string colour_key_label(const OmegaScale& scale) {
    char buffer[160];
    std::snprintf(buffer, sizeof buffer, "Omega = u_theta / r: %.3g (left) to %.3g (right), log scale", scale.lo, scale.hi);
    return std::string(buffer);
}
[[nodiscard]] inline Caption colour_key_caption(const OmegaScale& scale) { return Caption{.row = 5, .text = colour_key_label(scale)}; }

// Paints the key's bar into an RGBA8 frame: column x of the rect is the map's colour at (x - x0 + 0.5) / width, which is the scale's log axis laid out left to right. False, the frame unchanged, when the frame
// is not width x height RGBA8 or the rect is outside it.
[[nodiscard]] inline bool draw_colour_key(std::vector<uint8_t>& frame, uint32_t width, uint32_t height, const PixelRect& rect) {
    if (frame.size() != std::size_t{width} * height * 4u || rect.x1 <= rect.x0 || rect.y1 <= rect.y0 || rect.x1 > width || rect.y1 > height) return false;
    for (uint32_t x = rect.x0; x < rect.x1; ++x) {
        const glm::vec3 c = omega_colour_unit((static_cast<double>(x - rect.x0) + 0.5) / static_cast<double>(rect.x1 - rect.x0));
        for (uint32_t y = rect.y0; y < rect.y1; ++y) {
            uint8_t* px = &frame[(std::size_t{y} * width + x) * 4u];
            for (int k = 0; k < 3; ++k) px[k] = static_cast<uint8_t>(std::lround(255.0f * c[k]));
            px[3] = 255u;
        }
    }
    return true;
}

}  // namespace flow_movie
