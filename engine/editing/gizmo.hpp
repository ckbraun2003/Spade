// editing/gizmo.hpp -- the transform gizmo: move along an axis or in a plane, turn about an
// axis, or scale uniformly, with snapping (Unity's and Unreal's basic; the lead's ask after editor
// Task 12). Display-free: the session gives it the camera and the view's rays,
// applies the poses it returns through EditorWorkspace::drag() (one undo per
// drag), and draws the lines gizmo_lines() returns.
//
// SHARED WITH KAT'S EDITOR (builder spec 11, item 12; BLD-309). Header-only, no runtime state, no renderer
// header: a host with its own camera fills a GizmoCamera. Spade's editor reaches it through
// sandbox/editor_gizmo.hpp, which carries render::Camera across.
//
// The gizmo is world-aligned and keeps one size on screen. Its handles:
//   move:   three arms (an axis each) and three small squares (a plane each,
//           named by its normal), from the object's centre;
//   rotate: three rings (an axis each) of the arms' length;
//   scale:  three arms (an axis each) ending in a box. An object has ONE scale, so every arm scales the whole object: a drag
//           is the ratio of where the ray now meets the arm to where it first did (twice as far out, twice the size).
// A handle seen edge-on is neither drawn nor hit.

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/fp32_math.hpp"  // sin32, cos32, atan32: no libm under engine/ (BitPortability)

namespace spade::editing {

// The view the gizmo is drawn in and hit through: a plain copy of what it needs of a camera (the same fields as
// render::Camera, so the host's adapter is one line).
struct GizmoCamera {
    glm::vec3 position{0.0f};
    glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};  // local->world, wxyz; looks down its -z
    float fov_y_radians = 1.0471975511965976f;      // 60 deg
    float near_plane = 0.1f;
};

enum class GizmoTool { move, rotate, scale };

struct GizmoHandle {
    enum class Kind { none, axis, plane, ring, scale };
    Kind kind = Kind::none;
    int axis = 0;  // 0 x, 1 y, 2 z: an arm's or a ring's axis, a plane's normal; a scale arm's axis (which only names its colour)

    friend bool operator==(const GizmoHandle&, const GizmoHandle&) = default;
};

// Snapping: a move puts the moved axes on a grid of `move` metres; a turn is
// rounded to `rotate_deg` degrees; a scale to a multiple of `scale` (never below it).
struct Snap {
    bool on = false;
    float move = 0.25f;
    float rotate_deg = 15.0f;
    float scale = 0.1f;
};

// What a drag changes: an asset's pose and scale, or a vehicle's start (which has no scale: the scale tool is for assets).
struct GizmoPose {
    glm::vec3 position{0.0f};
    glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
    float scale = 1.0f;  // uniform, above 0
};

// A segment the view draws, in the view's pixels (+y down), with its axis for
// its colour and whether it belongs to the handle under the cursor or dragged.
struct GizmoLine {
    glm::vec2 a{0.0f};
    glm::vec2 b{0.0f};
    int axis = 0;
    bool hot = false;
};

inline constexpr float kGizmoViewFraction = 0.12f;  // an arm's length on screen, of the view's height
inline constexpr float kHandleTolerance = 0.08f;    // how near a ray must pass, of an arm's length
inline constexpr float kEdgeOn = 0.1f;              // |cos| between the view and a plane below which it is edge-on
inline constexpr float kMinGizmoScale = 0.01f;      // a scale drag never goes below this (a scale is above 0)

namespace detail {

[[nodiscard]] inline glm::vec3 unit(int axis) noexcept {
    glm::vec3 e(0.0f);
    e[axis] = 1.0f;
    return e;
}

// The ring's in-plane basis, u x v = the axis, so a turn of +a moves u toward v.
[[nodiscard]] inline std::array<glm::vec3, 2> ring_basis(int axis) noexcept {
    return {unit((axis + 1) % 3), unit((axis + 2) % 3)};
}

[[nodiscard]] inline glm::vec3 forward(const GizmoCamera& cam) noexcept {
    return glm::normalize(cam.orientation * glm::vec3(0.0f, 0.0f, -1.0f));
}

// Where the ray meets the plane through `point` with normal `n`; none when
// the ray runs along the plane or the meeting is behind the ray's origin.
[[nodiscard]] inline std::optional<float> ray_plane(glm::vec3 o, glm::vec3 d, glm::vec3 point, glm::vec3 n) noexcept {
    const float den = glm::dot(d, n);
    if (std::abs(den) < 1e-6f) return std::nullopt;
    const float t = glm::dot(point - o, n) / den;
    if (t < 0.0f) return std::nullopt;
    return t;
}

// The parameters of the closest points of the ray o + t d (t >= 0) and the
// line c + s e; none when they are parallel.
struct Closest {
    float t = 0.0f;
    float s = 0.0f;
    float distance = 0.0f;
};
[[nodiscard]] inline std::optional<Closest> ray_line(glm::vec3 o, glm::vec3 d, glm::vec3 c, glm::vec3 e) noexcept {
    const glm::vec3 w = o - c;
    const float b = glm::dot(d, e);
    const float den = 1.0f - b * b;  // d and e are unit
    if (den < 1e-8f) return std::nullopt;
    const float dw = glm::dot(d, w);
    const float ew = glm::dot(e, w);
    Closest r;
    r.t = std::max(0.0f, (b * ew - dw) / den);
    r.s = glm::dot(o + r.t * d - c, e);
    r.distance = glm::length(o + r.t * d - (c + r.s * e));
    return r;
}

// The engine's own fp32 trigonometry (core/fp32_math.hpp), so the same bits come out on every platform and nothing
// under engine/ calls libm. tan of the half field of view (0 < x < pi/2, so the cosine is positive).
[[nodiscard]] inline float tan32(float x) noexcept { return math::sin32(x) / math::cos32(x); }

// The angle of the vector (x, y) from the +x axis, in (-pi, pi]; (0, 0) gives 0. atan2's contract over atan32.
[[nodiscard]] inline float angle_of(float y, float x) noexcept {
    constexpr float kPi = std::numbers::pi_v<float>;
    if (x > 0.0f) return math::atan32(y / x);
    if (x < 0.0f) return math::atan32(y / x) + (y >= 0.0f ? kPi : -kPi);
    if (y > 0.0f) return 0.5f * kPi;
    if (y < 0.0f) return -0.5f * kPi;
    return 0.0f;
}

// The rotation of `angle` radians about the unit axis `a` (the angle-axis quaternion, over sin32 and cos32).
[[nodiscard]] inline glm::quat turn_about(int a, float angle) noexcept {
    const float half = 0.5f * angle;
    const float s = math::sin32(half);
    const glm::vec3 u = unit(a);
    return glm::quat(math::cos32(half), s * u.x, s * u.y, s * u.z);
}

[[nodiscard]] inline float snapped(float v, float step) noexcept {
    return step > 0.0f ? std::round(v / step) * step : v;
}

[[nodiscard]] inline bool edge_on(const GizmoCamera& cam, glm::vec3 centre, int normal_axis) noexcept {
    const glm::vec3 view = glm::normalize(centre - cam.position);
    return std::abs(glm::dot(view, unit(normal_axis))) < kEdgeOn;
}

}  // namespace detail

// Where `p` is drawn in a view of `width` x `height` pixels (+y down), the
// inverse of ray_from_screen(); none behind the camera. The pixel is pick_at's
// (render/pick.hpp, the one convention in Spade): continuous framebuffer pixels,
// the origin the top-left CORNER, so (0.5, 0.5) is the first pixel's centre and
// (width / 2, height / 2) the frame's centre.
[[nodiscard]] inline std::optional<glm::vec2> project(const GizmoCamera& cam, glm::vec3 p, uint32_t width,
                                                      uint32_t height) noexcept {
    const float w = static_cast<float>(width == 0u ? 1u : width);
    const float h = static_cast<float>(height == 0u ? 1u : height);
    const glm::vec3 c = glm::conjugate(cam.orientation) * (p - cam.position);
    if (c.z >= -1e-6f) return std::nullopt;
    const float tan_half = detail::tan32(cam.fov_y_radians * 0.5f);
    const float ndc_x = c.x / -c.z / (w / h * tan_half);
    const float ndc_y = c.y / -c.z / tan_half;
    return glm::vec2((ndc_x + 1.0f) * 0.5f * w, (1.0f - ndc_y) * 0.5f * h);
}

// An arm's length in metres, so that the gizmo keeps one size on screen.
[[nodiscard]] inline float gizmo_size(const GizmoCamera& cam, glm::vec3 centre) noexcept {
    const float depth = std::max(glm::dot(centre - cam.position, detail::forward(cam)), cam.near_plane);
    return depth * 2.0f * detail::tan32(cam.fov_y_radians * 0.5f) * kGizmoViewFraction;
}

// The handle the ray from `origin` along `direction` (unit) passes nearest the
// camera, among the tool's; none when it passes none.
[[nodiscard]] inline GizmoHandle gizmo_hit(GizmoTool tool, const GizmoCamera& cam, glm::vec3 centre,
                                           glm::vec3 origin, glm::vec3 direction) noexcept {
    const float l = gizmo_size(cam, centre);
    const float tol = kHandleTolerance * l;
    GizmoHandle best;
    float best_t = INFINITY;
    const auto offer = [&](GizmoHandle h, float t) {
        if (t < best_t) {
            best_t = t;
            best = h;
        }
    };
    for (int a = 0; a < 3; ++a) {
        const glm::vec3 e = detail::unit(a);
        if (tool == GizmoTool::scale) {
            if (const std::optional<detail::Closest> c = detail::ray_line(origin, direction, centre, e)) {
                if (c->distance < tol && c->s > 0.15f * l && c->s < 1.1f * l) offer({GizmoHandle::Kind::scale, a}, c->t);
            }
        } else if (tool == GizmoTool::move) {
            if (const std::optional<detail::Closest> c = detail::ray_line(origin, direction, centre, e)) {
                if (c->distance < tol && c->s > 0.15f * l && c->s < 1.1f * l) offer({GizmoHandle::Kind::axis, a}, c->t);
            }
            if (!detail::edge_on(cam, centre, a)) {
                if (const std::optional<float> t = detail::ray_plane(origin, direction, centre, e)) {
                    const glm::vec3 q = origin + *t * direction - centre;
                    const float u = q[(a + 1) % 3];
                    const float v = q[(a + 2) % 3];
                    if (u > 0.2f * l && u < 0.4f * l && v > 0.2f * l && v < 0.4f * l) {
                        offer({GizmoHandle::Kind::plane, a}, *t);
                    }
                }
            }
        } else if (!detail::edge_on(cam, centre, a)) {
            if (const std::optional<float> t = detail::ray_plane(origin, direction, centre, e)) {
                const float r = glm::length(origin + *t * direction - centre);
                if (std::abs(r - l) < tol) offer({GizmoHandle::Kind::ring, a}, *t);
            }
        }
    }
    return best;
}

// One drag of one handle, from the pose the object had when it was pressed.
class GizmoDrag {
  public:
    // Starts a drag of `handle` by the ray that pressed it; none when that ray
    // cannot hold the handle (it runs along the axis, or misses the plane).
    [[nodiscard]] static std::optional<GizmoDrag> begin(GizmoHandle handle, GizmoPose start, glm::vec3 origin,
                                                        glm::vec3 direction) noexcept {
        GizmoDrag d;
        d.handle_ = handle;
        d.start_ = start;
        const std::optional<float> at = d.measure(origin, direction);
        if (!at && handle.kind != GizmoHandle::Kind::plane) return std::nullopt;
        // A scale is a ratio to where the ray first met the arm: at the centre there is no ratio.
        if (handle.kind == GizmoHandle::Kind::scale && !(*at > kMinPressAlongArm)) return std::nullopt;
        if (handle.kind == GizmoHandle::Kind::plane) {
            const std::optional<glm::vec3> p = d.on_plane(origin, direction);
            if (!p) return std::nullopt;
            d.from_point_ = *p;
        } else {
            d.from_ = *at;
        }
        return d;
    }

    // The pose the ray now asks for. A ray that cannot hold the handle keeps
    // the pose the drag started from.
    [[nodiscard]] GizmoPose update(glm::vec3 origin, glm::vec3 direction, const Snap& snap) const noexcept {
        GizmoPose pose = start_;
        const int a = handle_.axis;
        switch (handle_.kind) {
            case GizmoHandle::Kind::axis: {
                const std::optional<float> s = measure(origin, direction);
                if (!s) return pose;
                pose.position[a] += *s - from_;
                if (snap.on) pose.position[a] = detail::snapped(pose.position[a], snap.move);
                return pose;
            }
            case GizmoHandle::Kind::plane: {
                const std::optional<glm::vec3> p = on_plane(origin, direction);
                if (!p) return pose;
                for (const int b : {(a + 1) % 3, (a + 2) % 3}) {
                    pose.position[b] += (*p)[b] - from_point_[b];
                    if (snap.on) pose.position[b] = detail::snapped(pose.position[b], snap.move);
                }
                return pose;
            }
            case GizmoHandle::Kind::ring: {
                const std::optional<float> angle = measure(origin, direction);
                if (!angle) return pose;
                float turn = *angle - from_;
                constexpr float kPi = std::numbers::pi_v<float>;
                if (turn > kPi) turn -= 2.0f * kPi;
                if (turn < -kPi) turn += 2.0f * kPi;
                if (snap.on) turn = detail::snapped(turn, snap.rotate_deg * kPi / 180.0f);
                pose.rotation = glm::normalize(detail::turn_about(a, turn) * start_.rotation);
                return pose;
            }
            case GizmoHandle::Kind::scale: {
                const std::optional<float> s = measure(origin, direction);
                if (!s) return pose;
                float scale = std::max(start_.scale * (*s / from_), kMinGizmoScale);
                if (snap.on) scale = std::max(detail::snapped(scale, snap.scale), snap.scale > 0.0f ? snap.scale : kMinGizmoScale);
                pose.scale = scale;
                return pose;
            }
            case GizmoHandle::Kind::none: break;
        }
        return pose;
    }

    [[nodiscard]] GizmoHandle handle() const noexcept { return handle_; }
    [[nodiscard]] const GizmoPose& start() const noexcept { return start_; }

  private:
    GizmoDrag() = default;

    // A scale press this near the centre (metres along the arm) holds no ratio.
    static constexpr float kMinPressAlongArm = 1e-3f;

    // An axis's: how far along it the ray passes nearest. A ring's: the
    // ray's angle about it, where it meets the ring's plane.
    [[nodiscard]] std::optional<float> measure(glm::vec3 o, glm::vec3 d) const noexcept {
        const int a = handle_.axis;
        if (handle_.kind == GizmoHandle::Kind::axis || handle_.kind == GizmoHandle::Kind::scale) {
            const std::optional<detail::Closest> c = detail::ray_line(o, d, start_.position, detail::unit(a));
            if (!c) return std::nullopt;
            return c->s;
        }
        if (handle_.kind == GizmoHandle::Kind::ring) {
            const std::optional<glm::vec3> p = on_plane(o, d);
            if (!p) return std::nullopt;
            const std::array<glm::vec3, 2> uv = detail::ring_basis(a);
            const glm::vec3 r = *p - start_.position;
            return detail::angle_of(glm::dot(r, uv[1]), glm::dot(r, uv[0]));
        }
        return std::nullopt;
    }

    // Where the ray meets the handle's plane through the start position.
    [[nodiscard]] std::optional<glm::vec3> on_plane(glm::vec3 o, glm::vec3 d) const noexcept {
        const std::optional<float> t = detail::ray_plane(o, d, start_.position, detail::unit(handle_.axis));
        if (!t) return std::nullopt;
        return o + *t * d;
    }

    GizmoHandle handle_;
    GizmoPose start_;
    float from_ = 0.0f;
    glm::vec3 from_point_{0.0f};
};

// The lines the view draws for the gizmo at `centre`, `hot` marked. A segment
// with an end off the view or behind the camera is left out.
[[nodiscard]] inline std::vector<GizmoLine> gizmo_lines(GizmoTool tool, const GizmoCamera& cam, uint32_t width,
                                                        uint32_t height, glm::vec3 centre, GizmoHandle hot) {
    std::vector<GizmoLine> out;
    const float l = gizmo_size(cam, centre);
    const auto inside = [&](glm::vec2 p) {
        return p.x >= 0.0f && p.y >= 0.0f && p.x <= static_cast<float>(width) && p.y <= static_cast<float>(height);
    };
    const auto add2 = [&](glm::vec2 a, glm::vec2 b, int axis, bool is_hot) {
        if (inside(a) && inside(b)) out.push_back(GizmoLine{a, b, axis, is_hot});
    };
    const auto add = [&](glm::vec3 a, glm::vec3 b, int axis, bool is_hot) {
        const std::optional<glm::vec2> pa = project(cam, a, width, height);
        const std::optional<glm::vec2> pb = project(cam, b, width, height);
        if (pa && pb) add2(*pa, *pb, axis, is_hot);
    };
    for (int a = 0; a < 3; ++a) {
        const glm::vec3 e = detail::unit(a);
        if (tool == GizmoTool::scale) {
            const bool arm_hot = hot == GizmoHandle{GizmoHandle::Kind::scale, a};
            add(centre + 0.15f * l * e, centre + l * e, a, arm_hot);
            // The box at the arm's end, drawn on screen about it: the size of the move arrow's head.
            const std::optional<glm::vec2> tip = project(cam, centre + l * e, width, height);
            const std::optional<glm::vec2> back = project(cam, centre + 0.85f * l * e, width, height);
            if (tip && back && glm::length(*tip - *back) > 1e-3f) {
                const glm::vec2 along = glm::normalize(*tip - *back);
                const glm::vec2 across(-along.y, along.x);
                const float half = 0.5f * glm::length(*tip - *back);
                const glm::vec2 c0 = *tip - along * half - across * half;
                const glm::vec2 c1 = *tip + along * half - across * half;
                const glm::vec2 c2 = *tip + along * half + across * half;
                const glm::vec2 c3 = *tip - along * half + across * half;
                add2(c0, c1, a, arm_hot);
                add2(c1, c2, a, arm_hot);
                add2(c2, c3, a, arm_hot);
                add2(c3, c0, a, arm_hot);
            }
        } else if (tool == GizmoTool::move) {
            const bool arm_hot = hot == GizmoHandle{GizmoHandle::Kind::axis, a};
            add(centre + 0.15f * l * e, centre + l * e, a, arm_hot);
            // The arrowhead, drawn on screen across the arm's end.
            const std::optional<glm::vec2> tip = project(cam, centre + l * e, width, height);
            const std::optional<glm::vec2> back = project(cam, centre + 0.85f * l * e, width, height);
            if (tip && back && glm::length(*tip - *back) > 1e-3f) {
                const glm::vec2 along = glm::normalize(*tip - *back);
                const glm::vec2 across(-along.y, along.x);
                const float size = glm::length(*tip - *back);
                add2(*tip, *tip - along * size + across * size * 0.5f, a, arm_hot);
                add2(*tip, *tip - along * size - across * size * 0.5f, a, arm_hot);
            }
            if (!detail::edge_on(cam, centre, a)) {
                const bool plane_hot = hot == GizmoHandle{GizmoHandle::Kind::plane, a};
                const glm::vec3 u = 0.2f * l * detail::unit((a + 1) % 3);
                const glm::vec3 v = 0.2f * l * detail::unit((a + 2) % 3);
                const glm::vec3 c0 = centre + u + v;  // the square from 0.2 to 0.4 of an arm
                add(c0, c0 + u, a, plane_hot);
                add(c0 + u, c0 + u + v, a, plane_hot);
                add(c0 + u + v, c0 + v, a, plane_hot);
                add(c0 + v, c0, a, plane_hot);
            }
        } else if (!detail::edge_on(cam, centre, a)) {
            const bool ring_hot = hot == GizmoHandle{GizmoHandle::Kind::ring, a};
            const std::array<glm::vec3, 2> uv = detail::ring_basis(a);
            constexpr int kSegments = 48;
            for (int i = 0; i < kSegments; ++i) {
                const float p0 = 2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(kSegments);
                const float p1 = 2.0f * std::numbers::pi_v<float> * static_cast<float>(i + 1) / static_cast<float>(kSegments);
                add(centre + l * (uv[0] * math::cos32(p0) + uv[1] * math::sin32(p0)),
                    centre + l * (uv[0] * math::cos32(p1) + uv[1] * math::sin32(p1)), a, ring_hot);
            }
        }
    }
    return out;
}

}  // namespace spade::editing
