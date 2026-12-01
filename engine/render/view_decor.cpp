// view_decor.cpp -- the world-mode decor (see view_decor.hpp). + - * / and sqrt only (tan32 for the field of view, as pick_at); the pinhole is the CPU raster's own, in double, so project_to_view is the exact inverse of pick_at's ray.

#include "render/view_decor.hpp"

#include <cmath>
#include <string>
#include <utility>

#include "render/scene.hpp"  // tan32

namespace spade::render {

namespace {

constexpr double kPi = 3.14159265358979323846;

// The first thing wrong with a camera, naming the field, or "" (the words of pick_at's check).
[[nodiscard]] std::string camera_issue(const Camera& c) {
    const double fov = static_cast<double>(c.fov_y_radians);
    if (!std::isfinite(fov) || !(fov > 0.0) || !(fov < kPi)) return "fov_y_radians must be finite and in (0, pi)";
    const double near_p = static_cast<double>(c.near_plane), far_p = static_cast<double>(c.far_plane);
    if (!std::isfinite(near_p) || !(near_p > 0.0)) return "near_plane must be finite and above 0";
    if (!std::isfinite(far_p) || !(far_p > near_p)) return "far_plane must be finite and above near_plane";
    if (!std::isfinite(c.position.x) || !std::isfinite(c.position.y) || !std::isfinite(c.position.z)) return "position must be finite";
    return {};
}

// "" when `q` can be normalised (finite, not zero), else what is wrong.
[[nodiscard]] std::string quat_issue(const glm::quat& q) {
    if (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) return "must be finite";
    const double n2 = static_cast<double>(q.w) * q.w + static_cast<double>(q.x) * q.x + static_cast<double>(q.y) * q.y + static_cast<double>(q.z) * q.z;
    if (!std::isfinite(n2) || !(n2 > 0.0)) return "must not be the zero quaternion";
    return {};
}

[[nodiscard]] glm::dquat unit_of(const glm::quat& q) { return glm::normalize(glm::dquat(q.w, q.x, q.y, q.z)); }

[[nodiscard]] Error refuse(const std::string& who, const std::string& field, const std::string& why) { return Error{Code::invalid_argument, who + " " + field + ": " + why}; }

[[nodiscard]] bool finite3(const glm::vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// The camera as the projection reads it: the conjugate turn into the camera frame, the lens, the view size.
struct Pinhole {
    glm::dquat to_camera;
    glm::dvec3 position;
    double f = 1.0;       // 1 / tan(fov_y / 2)
    double aspect = 1.0;  // width / height
    double w = 1.0, h = 1.0;
    double near_m = 0.1;
};

[[nodiscard]] Pinhole pinhole_of(const Camera& c, uint32_t width, uint32_t height) {
    Pinhole p;
    p.to_camera = glm::conjugate(unit_of(c.orientation));
    p.position = glm::dvec3(static_cast<double>(c.position.x), static_cast<double>(c.position.y), static_cast<double>(c.position.z));
    p.f = 1.0 / tan32(static_cast<double>(c.fov_y_radians) * 0.5);
    p.w = static_cast<double>(width);
    p.h = static_cast<double>(height);
    p.aspect = p.w / p.h;
    p.near_m = static_cast<double>(c.near_plane);
    return p;
}

// A world point in the camera frame (+x right, +y up, -z forward).
[[nodiscard]] glm::dvec3 to_camera_frame(const Pinhole& p, const glm::dvec3& world) { return p.to_camera * (world - p.position); }

// The continuous pixel of a camera-frame point of positive depth: the inverse of pick_at's ray (x_ndc = 2 x / w - 1, cam_dir = (x_ndc aspect / f, y_ndc / f, -1)).
[[nodiscard]] glm::dvec2 pixel_of(const Pinhole& p, const glm::dvec3& c) {
    const double depth = -c.z;
    const double x_ndc = c.x / depth * p.f / p.aspect;
    const double y_ndc = c.y / depth * p.f;
    return glm::dvec2((x_ndc + 1.0) * 0.5 * p.w, (1.0 - y_ndc) * 0.5 * p.h);
}

[[nodiscard]] Result<void> view_size_issue(const std::string& who, uint32_t width, uint32_t height) {
    if (width == 0u) return std::unexpected(refuse(who, "width", "must be above 0"));
    if (height == 0u) return std::unexpected(refuse(who, "height", "must be above 0"));
    return {};
}

}  // namespace

Result<std::optional<glm::vec2>> project_to_view(const Camera& camera, const glm::vec3& p, uint32_t width, uint32_t height) {
    if (auto size = view_size_issue("project_to_view", width, height); !size) return std::unexpected(size.error());
    if (const std::string why = camera_issue(camera); !why.empty()) return std::unexpected(refuse("project_to_view", "camera", why));
    if (const std::string why = quat_issue(camera.orientation); !why.empty()) return std::unexpected(refuse("project_to_view", "camera", "orientation " + why));
    if (!finite3(p)) return std::unexpected(refuse("project_to_view", "p", "must be finite"));
    const Pinhole pin = pinhole_of(camera, width, height);
    const glm::dvec3 c = to_camera_frame(pin, glm::dvec3(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z)));
    if (!(-c.z > 0.0)) return std::optional<glm::vec2>{};  // at or behind the camera plane
    const glm::dvec2 px = pixel_of(pin, c);
    if (!std::isfinite(px.x) || !std::isfinite(px.y)) return std::optional<glm::vec2>{};
    return std::optional<glm::vec2>(glm::vec2(static_cast<float>(px.x), static_cast<float>(px.y)));
}

Result<Compass> compass_lines(const Camera& camera, uint32_t width, uint32_t height, const CompassStyle& style) {
    if (auto size = view_size_issue("compass_lines", width, height); !size) return std::unexpected(size.error());
    if (const std::string why = quat_issue(camera.orientation); !why.empty()) return std::unexpected(refuse("compass_lines", "orientation", why));
    const auto positive = [](float v) { return std::isfinite(v) && v > 0.0f; };
    if (!positive(style.margin_px)) return std::unexpected(refuse("compass_lines", "margin_px", "must be finite and above 0"));
    if (!positive(style.length_px)) return std::unexpected(refuse("compass_lines", "length_px", "must be finite and above 0"));
    if (!positive(style.ui_scale)) return std::unexpected(refuse("compass_lines", "ui_scale", "must be finite and above 0"));

    const glm::dquat to_camera = glm::conjugate(unit_of(camera.orientation));
    const double scale = static_cast<double>(style.ui_scale);
    const glm::dvec2 anchor(static_cast<double>(style.margin_px) * scale, static_cast<double>(height) - static_cast<double>(style.margin_px) * scale);
    const double length = static_cast<double>(style.length_px) * scale;
    Compass out;
    for (int i = 0; i < 3; ++i) {
        glm::dvec3 axis(0.0);
        axis[i] = 1.0;
        const glm::dvec3 c = to_camera * axis;               // the world axis in the camera frame
        const glm::dvec2 arm(length * c.x, -length * c.y);   // screen +y is down; no perspective
        const glm::dvec2 tip = anchor + arm;
        const double arm_len = std::sqrt(arm.x * arm.x + arm.y * arm.y);
        glm::dvec2 label;
        if (arm_len > 0.5) {
            label = tip + arm / arm_len * (kCompassLabelGap * scale);
        } else {
            label = anchor + glm::dvec2(kCompassDotLabelOffset.x, kCompassDotLabelOffset.y) * scale;
        }
        out.axes[static_cast<size_t>(i)] = DecorLine{glm::vec2(static_cast<float>(anchor.x), static_cast<float>(anchor.y)), glm::vec2(static_cast<float>(tip.x), static_cast<float>(tip.y)), i};
        out.label_at[static_cast<size_t>(i)] = glm::vec2(static_cast<float>(label.x), static_cast<float>(label.y));
    }
    return out;
}

Result<std::vector<DecorLine>> selection_box_lines(const Camera& camera, uint32_t width, uint32_t height, const ViewBox& box) {
    constexpr const char* kWho = "selection_box_lines";
    if (auto size = view_size_issue(kWho, width, height); !size) return std::unexpected(size.error());
    if (const std::string why = camera_issue(camera); !why.empty()) return std::unexpected(refuse(kWho, "camera", why));
    if (const std::string why = quat_issue(camera.orientation); !why.empty()) return std::unexpected(refuse(kWho, "camera", "orientation " + why));
    for (int k = 0; k < 3; ++k) {
        if (!(std::isfinite(box.half[k]) && box.half[k] > 0.0f)) return std::unexpected(refuse(kWho, "half", std::string("each extent must be finite and above 0 (axis ") + "xyz"[k] + ")"));
    }
    if (!finite3(box.centre)) return std::unexpected(refuse(kWho, "centre", "must be finite"));
    if (const std::string why = quat_issue(box.orientation); !why.empty()) return std::unexpected(refuse(kWho, "orientation", why));

    const Pinhole pin = pinhole_of(camera, width, height);
    const glm::dquat q = unit_of(box.orientation);
    // the 8 corners, as floats (bit 0 = x sign, 1 = y, 2 = z), so a line already in view is exactly the projection of its float corners
    glm::vec3 corner[8];
    for (int i = 0; i < 8; ++i) {
        const glm::dvec3 s((i & 1) != 0 ? 1.0 : -1.0, (i & 2) != 0 ? 1.0 : -1.0, (i & 4) != 0 ? 1.0 : -1.0);
        const glm::dvec3 local(s.x * box.half.x, s.y * box.half.y, s.z * box.half.z);
        const glm::dvec3 w = glm::dvec3(box.centre.x, box.centre.y, box.centre.z) + q * local;
        corner[i] = glm::vec3(static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z));
    }
    glm::dvec3 cam[8];
    for (int i = 0; i < 8; ++i) cam[i] = to_camera_frame(pin, glm::dvec3(corner[i]));

    const double lo_x = -8.0 * pin.w, hi_x = 9.0 * pin.w, lo_y = -8.0 * pin.h, hi_y = 9.0 * pin.h;  // the guard band
    const auto in_band = [&](const glm::dvec2& p) { return p.x >= lo_x && p.x <= hi_x && p.y >= lo_y && p.y <= hi_y; };

    std::vector<DecorLine> out;
    out.reserve(12);
    for (const int bit : {1, 2, 4}) {
        for (int i = 0; i < 8; ++i) {
            if ((i & bit) != 0) continue;
            const int j = i | bit;
            glm::dvec3 a = cam[i], b = cam[j];
            const double da = -a.z, db = -b.z;
            if (da < pin.near_m && db < pin.near_m) continue;  // wholly behind the near plane
            if (da < pin.near_m) a = a + (b - a) * ((pin.near_m - da) / (db - da));  // cut at depth = near
            if (db < pin.near_m) b = b + (a - b) * ((pin.near_m - db) / (da - db));
            glm::dvec2 pa = pixel_of(pin, a), pb = pixel_of(pin, b);
            if (!in_band(pa) || !in_band(pb)) {
                // Liang-Barsky against the guard band: the clipped ends stay on the line, and a band edge is written exactly
                double t0 = 0.0, t1 = 1.0;
                const glm::dvec2 d = pb - pa;
                bool inside = true;
                const double p_[4] = {-d.x, d.x, -d.y, d.y};
                const double q_[4] = {pa.x - lo_x, hi_x - pa.x, pa.y - lo_y, hi_y - pa.y};
                for (int e = 0; e < 4 && inside; ++e) {
                    if (p_[e] == 0.0) {
                        if (q_[e] < 0.0) inside = false;
                    } else {
                        const double r = q_[e] / p_[e];
                        if (p_[e] < 0.0) {
                            if (r > t1) inside = false;
                            else if (r > t0) t0 = r;
                        } else {
                            if (r < t0) inside = false;
                            else if (r < t1) t1 = r;
                        }
                    }
                }
                if (!inside || t0 > t1) continue;  // wholly outside on one side
                const glm::dvec2 na = pa + d * t0, nb = pa + d * t1;
                pa = na;
                pb = nb;
            }
            const glm::vec2 fa(static_cast<float>(pa.x), static_cast<float>(pa.y)), fb(static_cast<float>(pb.x), static_cast<float>(pb.y));
            if (fa == fb) continue;  // a corner exactly on the near plane: no zero-length line
            out.push_back(DecorLine{fa, fb, 3});
        }
    }
    return out;
}

}  // namespace spade::render
