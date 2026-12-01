// group_generators.cpp -- the starter groups as pure functions of their parameters (see group_generators.hpp). + - * / and sqrt only: the angles come from core's
// arithmetic-only kernels (spade::math::sincos_deg_arith in DEGREES, atan2_arith), no libm and no clock (SR-14), so the same parameters give the same bytes on every
// compiler.

#include "scene/group_generators.hpp"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "core/detail/math_ops_f64.hpp"

namespace spade::scene {
namespace {

constexpr double kRadToDeg = 57.295779513082320876798154814105;
constexpr const char* kGate = "default:object.gate";
constexpr const char* kPole = "default:object.pole";
constexpr const char* kWall = "default:object.wall";
constexpr double kMaxRadius = 500.0;

struct Point {
    double x = 0.0;
    double z = 0.0;
};

// a parameter's refusal: "<generator> <parameter>: <why>"
[[nodiscard]] Error refuse(const char* generator, const char* parameter, const std::string& why) {
    return Error{Code::invalid_argument, std::string(generator) + " " + parameter + ": " + why};
}

[[nodiscard]] bool finite(double v) { return v - v == 0.0; }  // false for a NaN and for an infinity

[[nodiscard]] std::string text(double v) { return std::to_string(v); }

// Turned about +y so the object's local +z points along (hx, hz): yaw psi with z -> (sin psi, cos psi), the quaternion (cos psi/2, 0, sin psi/2, 0), w >= 0.
[[nodiscard]] glm::quat facing(double hx, double hz) {
    const double psi_deg = spade::math::atan2_arith(hx, hz) * kRadToDeg;
    double s = 0.0, c = 1.0;
    spade::math::sincos_deg_arith(psi_deg * 0.5, s, c);
    return glm::quat(static_cast<float>(c), 0.0f, static_cast<float>(s), 0.0f);
}

[[nodiscard]] SdfPose pose_at(double x, double y, double z, const glm::quat& q) {
    SdfPose p;
    p.position = glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    p.rotation = q;
    p.scale = 1.0f;
    return p;
}

[[nodiscard]] GroupMember member(std::string name, const char* object, const SdfPose& pose) {
    GroupMember m;
    m.name = std::move(name);
    m.object = object;
    m.pose = pose;
    return m;
}

[[nodiscard]] GroupSpawn start_at(const SdfPose& pose) {
    GroupSpawn s;
    s.name = "start";
    s.pose = pose;
    return s;
}

// The distance between the closest two of the points.
[[nodiscard]] double closest_pair(const std::vector<Point>& p) {
    double best = -1.0;
    for (std::size_t i = 0; i < p.size(); ++i) {
        for (std::size_t j = i + 1; j < p.size(); ++j) {
            const double dx = p[i].x - p[j].x, dz = p[i].z - p[j].z;
            const double d = std::sqrt(dx * dx + dz * dz);
            if (best < 0.0 || d < best) best = d;
        }
    }
    return best;
}

// A closed lap of gates at `at` (gate k named gate_<k+1>): each gate faces along the mean of its incoming and outgoing chords, and one start point sits at the middle of the
// chord that arrives at gate_1, facing gate_1.
[[nodiscard]] Result<GroupFile> lap(const char* name, const std::vector<Point>& at) {
    const std::size_t n = at.size();
    GroupFile g;
    g.name = name;
    g.members.reserve(n);
    for (std::size_t k = 0; k < n; ++k) {
        const Point& next = at[(k + 1) % n];
        const Point& prev = at[(k + n - 1) % n];
        g.members.push_back(member("gate_" + std::to_string(k + 1), kGate, pose_at(at[k].x, kGateHalfHeight, at[k].z, facing(next.x - prev.x, next.z - prev.z))));
    }
    const Point& last = at[n - 1];
    g.spawns.push_back(start_at(pose_at((last.x + at[0].x) * 0.5, kStartHeight, (last.z + at[0].z) * 0.5, facing(at[0].x - last.x, at[0].z - last.z))));
    if (const Result<void> ok = validate_group_file(g); !ok) return std::unexpected(ok.error());
    return g;
}

}  // namespace

Result<GroupFile> make_gate_ring(const RingParams& params) {
    constexpr const char* kName = "ring";
    if (params.count < 3 || params.count > kMaxGenerated) {
        return std::unexpected(refuse(kName, "count", "must be from 3 to " + std::to_string(kMaxGenerated) + " gates, got " + std::to_string(params.count)));
    }
    if (!finite(params.radius) || !(params.radius > 0.0) || params.radius > kMaxRadius) {
        return std::unexpected(refuse(kName, "radius", "must be above 0 and at most " + text(kMaxRadius) + " m, got " + text(params.radius)));
    }
    const double n = static_cast<double>(params.count);
    double half_s = 0.0, half_c = 1.0;
    spade::math::sincos_deg_arith(180.0 / n, half_s, half_c);
    const double chord = 2.0 * params.radius * half_s;
    if (chord < kMinGateSpacing) {
        return std::unexpected(refuse(kName, "radius",
                                      "the gates would overlap: " + std::to_string(params.count) + " gates on " + text(params.radius) + " m are " + text(chord) +
                                          " m apart, at least " + text(kMinGateSpacing) + " m is needed"));
    }
    std::vector<Point> at(params.count);
    for (uint32_t k = 0; k < params.count; ++k) {
        double s = 0.0, c = 1.0;
        spade::math::sincos_deg_arith(360.0 * static_cast<double>(k) / n, s, c);
        at[k] = {params.radius * c, params.radius * s};
    }
    return lap("gate_ring", at);
}

Result<GroupFile> make_figure_eight(const FigureEightParams& params) {
    constexpr const char* kName = "figure-eight";
    if (params.count < 8 || params.count > kMaxGenerated || params.count % 4 != 0) {
        return std::unexpected(refuse(kName, "count", "must be a multiple of 4 from 8 to " + std::to_string(kMaxGenerated) + " gates, got " + std::to_string(params.count)));
    }
    if (!finite(params.radius) || !(params.radius > 0.0) || params.radius > kMaxRadius) {
        return std::unexpected(refuse(kName, "radius", "must be above 0 and at most " + text(kMaxRadius) + " m, got " + text(params.radius)));
    }
    const double n = static_cast<double>(params.count);
    std::vector<Point> at(params.count);
    for (uint32_t k = 0; k < params.count; ++k) {
        double s = 0.0, c = 1.0;
        spade::math::sincos_deg_arith(360.0 * (static_cast<double>(k) + 0.5) / n, s, c);
        at[k] = {params.radius * c, params.radius * (s * c)};  // (r cos t, r sin t cos t) = (r cos t, 0.5 r sin 2t)
    }
    const double closest = closest_pair(at);
    if (closest < kMinGateSpacing) {
        return std::unexpected(refuse(kName, "radius",
                                      "the gates would overlap: the closest two of " + std::to_string(params.count) + " gates on " + text(params.radius) + " m are " +
                                          text(closest) + " m apart, at least " + text(kMinGateSpacing) + " m is needed"));
    }
    return lap("figure_eight", at);
}

Result<GroupFile> make_slalom(const SlalomParams& params) {
    constexpr const char* kName = "slalom";
    if (params.count < 1 || params.count > kMaxGenerated) {
        return std::unexpected(refuse(kName, "count", "must be from 1 to " + std::to_string(kMaxGenerated) + " poles, got " + std::to_string(params.count)));
    }
    if (!finite(params.spacing) || params.spacing < 1.0 || params.spacing > 50.0) {
        return std::unexpected(refuse(kName, "spacing", "must be from 1 to 50 m, got " + text(params.spacing)));
    }
    GroupFile g;
    g.name = "slalom";
    const glm::quat none(1.0f, 0.0f, 0.0f, 0.0f);
    for (uint32_t i = 0; i < params.count; ++i) {
        const double x = (i % 2 == 0) ? -1.5 : 1.5;
        g.members.push_back(member("pole_" + std::to_string(i + 1), kPole, pose_at(x, kPoleHalfHeight, 4.0 + params.spacing * static_cast<double>(i), none)));
    }
    g.spawns.push_back(start_at(pose_at(0.0, kStartHeight, 0.0, none)));
    if (const Result<void> ok = validate_group_file(g); !ok) return std::unexpected(ok.error());
    return g;
}

Result<GroupFile> make_wall_corridor(const WallCorridorParams& params) {
    constexpr const char* kName = "wall corridor";
    if (params.segments < 1 || params.segments > kMaxGenerated) {
        return std::unexpected(refuse(kName, "segments", "must be from 1 to " + std::to_string(kMaxGenerated) + " pairs, got " + std::to_string(params.segments)));
    }
    if (!finite(params.width) || params.width < 0.5 || params.width > 50.0) {
        return std::unexpected(refuse(kName, "width", "must be from 0.5 to 50 m, got " + text(params.width)));
    }
    GroupFile g;
    g.name = "wall_corridor";
    const glm::quat none(1.0f, 0.0f, 0.0f, 0.0f);
    const glm::quat quarter = facing(1.0, 0.0);  // a quarter turn: the wall's width (local x) runs along z
    const double off = params.width * 0.5 + kWallThickness * 0.5;
    for (uint32_t i = 0; i < params.segments; ++i) {
        const double z = kWallWidth * (static_cast<double>(i) + 0.5);
        const std::string id = std::to_string(i + 1);
        g.members.push_back(member("left_" + id, kWall, pose_at(-off, kWallHalfHeight, z, quarter)));
        g.members.push_back(member("right_" + id, kWall, pose_at(off, kWallHalfHeight, z, quarter)));
    }
    g.spawns.push_back(start_at(pose_at(0.0, kStartHeight, -1.0, none)));
    if (const Result<void> ok = validate_group_file(g); !ok) return std::unexpected(ok.error());
    return g;
}

Result<GroupFile> make_generated(const SceneGeneratorRef& g) {
    struct Entry {
        const char* name;
        const char* first;
        const char* second;
    };
    constexpr Entry kEntries[] = {{"gate_ring", "count", "radius"}, {"figure_eight", "count", "radius"}, {"slalom", "count", "spacing"}, {"wall_corridor", "segments", "width"}};
    const Entry* entry = nullptr;
    for (const Entry& e : kEntries) {
        if (g.name == e.name) entry = &e;
    }
    if (entry == nullptr) {
        return std::unexpected(Error{Code::invalid_argument, "generator '" + g.name + "' is not one of gate_ring, figure_eight, slalom, wall_corridor"});
    }
    if (g.params.size() != 2 || g.params[0].first != entry->first || g.params[1].first != entry->second) {
        return std::unexpected(Error{Code::invalid_argument, "generator '" + g.name + "' takes " + entry->first + " and " + entry->second + ", in that order"});
    }
    const double count = g.params[0].second;
    if (!finite(count) || count < 0.0 || count > 4294967295.0 || static_cast<double>(static_cast<uint32_t>(count)) != count) {
        return std::unexpected(Error{Code::invalid_argument, "generator '" + g.name + "' " + entry->first + ": must be a whole number"});
    }
    const uint32_t n = static_cast<uint32_t>(count);
    const double v = g.params[1].second;
    if (g.name == "gate_ring") return make_gate_ring({n, v});
    if (g.name == "figure_eight") return make_figure_eight({n, v});
    if (g.name == "slalom") return make_slalom({n, v});
    return make_wall_corridor({n, v});
}

}  // namespace spade::scene
