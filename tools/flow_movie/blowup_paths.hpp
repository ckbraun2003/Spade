// The blow-up illustration's paths (O186, re-founded on the announcement page's figure): streamlines of the library's leading field at one frame's tau, each point carrying the angular
// rotation Omega = u_theta / r there, drawn as tapered ribbons coloured orange (faster rotation) to blue to teal (slower). A streamline of the FROZEN field at the frame's tau, not a particle path
// of the unsteady flow (that cannot be followed to the singular time).
//
// SEEDS are placed in the similarity coordinates (X, eta), where the field has its form: q = tau / (1 - eta^2) at a seed (q - z^2 q^(2h) = tau with z = eta q^(1/2 - h) gives q (1 - eta^2) = tau), z = eta q^(1/2 - h),
// r = sqrt(2 q X). The inward spiral and the axial flow live only where X < X_v (the field's U and V0 vanish beyond it), so the seeds are at X in (0, x_max) and near the mid-plane; a seed outside
// that circles forever. Their azimuth is the golden angle and X and eta come from the golden-ratio sequence, so the set is the same on every run and every machine (no RNG).
// TRACING is classic RK4 in arc length on dx/ds = u / |u| (the paper's frame (x1, x2, z)), forward and backward from each seed, in steps of a fraction of the local length scale sqrt(q); a leg ends at
// |z| = stop_z core half-heights or r = stop_radius core radii, after max_turns turns about the axis, at max_steps, or where the velocity has no direction. A path keeps every n-th point, so that it has at most max_points.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "../blowup_viz/blowup_viz.hpp"
#include "blowup_frames.hpp"
#include "render/flow_lines.hpp"
#include "render/target.hpp"

namespace flow_movie {

// ITERATION 3 (Oversight, Cameron O240): structured seeding. A RING of seeds sits at one X and one eta (similarity coordinates), `count` of them at equal azimuths, so the strands of a ring are one coherent bundle (the
// figure's inner helices and outer sheets).
struct SeedRing {
    double x = 0.0;
    double eta = 0.0;
    uint32_t count = 0;
    double turns = 0.0;  // this ring's pieces run this many turns each way (0: the options' max_turns)
    double min_inward = 0.0;  // a piece is drawn only if it moves inward by at least this fraction of its starting radius (0: always); the sheet's pieces carry it
};
// The default layout: four inner radii (X < 0.5, the fast core: the figure's orange helices, the visual focus) at three heights, seven strands to a ring; four outer radii at four heights, four strands to a
// ring (the figure's blue and teal sheets). 148 strands.
[[nodiscard]] inline std::vector<SeedRing> default_rings() {
    std::vector<SeedRing> rings;
    for (const double x : {0.06, 0.14, 0.26, 0.42}) {
        for (const double eta : {-0.25, 0.0, 0.25}) rings.push_back({x, eta, 7u});
    }
    for (const double x : {0.9, 1.5, 2.1, 2.7}) {
        for (const double eta : {-0.35, -0.12, 0.12, 0.35}) rings.push_back({x, eta, 4u});
    }
    return rings;
}

// ITERATION 4 (Cameron O253): the page's silhouette is a SPINDLE: a wide inward-spiral sheet at the mid-plane feeding narrow helices that climb the axis above and below. The spindle layout seeds the
// outer strands only in a band at the mid-plane (|eta| = 0.05, X from 1.0 to 3.4: they spiral in and, the field's axial flow carrying them, climb), a middle pair of radii a little off it, and the
// fast inner strands near the axis a little above and below (their own axial flow lifts them out). Nothing is seeded at a large radius away from the mid-plane. It wants the stand-in's own larger
// u_amp and x_v (the construction admits x_v < x_b) and a long axial stop; spindle_options() sets the trace to match.
[[nodiscard]] inline std::vector<SeedRing> spindle_rings() {
    std::vector<SeedRing> rings;
    for (const double x : {1.0, 1.8, 2.6, 3.4}) {
        for (const double eta : {-0.05, 0.05}) rings.push_back({x, eta, 6u});
    }
    for (const double x : {0.5, 0.8}) {
        for (const double eta : {-0.1, 0.1}) rings.push_back({x, eta, 6u});
    }
    for (const double x : {0.06, 0.14, 0.26, 0.4}) {
        for (const double eta : {-0.2, 0.2}) rings.push_back({x, eta, 8u});
    }
    return rings;
}

// ITERATION 4b/4c (Physics, the lead: the page draws FINITE PIECES of true streamlines, tapered at both ends, not curves traced until they leave): the pieces layout has THREE parts, all seeded and
// ended by a rule on the data, none by a crop: (1) the fast core's climbing helices, seeded at small X (< 0.5) at SIX heights (|eta| 0.15 to 0.45) above and below the mid-plane, each ending where its own streamline
// turns outward (u_r > 0) or after the options' turns; (2) the sheet's inward spiral at the mid-plane (X 0.5 to 3.4, |eta| <= 0.1); (3) the wide middle: short arcs of the mid-plane, X 3 to 6, a
// quarter to half a turn each (beyond X_b = 4 the flow is pure swirl, so these are arcs of true streamlines, slow, at the teal end of the scale).
[[nodiscard]] inline std::vector<SeedRing> pieces_rings() {
    std::vector<SeedRing> rings;
    for (const double x : {1.0, 1.8, 2.6, 3.4}) {
        for (const double eta : {-0.05, 0.05}) rings.push_back({x, eta, 6u, 0.0});
    }
    for (const double x : {0.5, 0.8}) {
        for (const double eta : {-0.1, 0.1}) rings.push_back({x, eta, 5u, 0.0});
    }
    for (const double x : {0.06, 0.14, 0.26, 0.4}) {
        for (const double eta : {-0.45, -0.3, -0.15, 0.15, 0.3, 0.45}) rings.push_back({x, eta, 5u, 0.0});  // the flow turns outward between |eta| 0.45 and 0.6: seeds stay inside
    }
    const std::pair<double, double> arcs[] = {{3.0, 0.5}, {3.6, 0.5}, {4.2, 0.375}, {4.8, 0.375}, {5.4, 0.25}, {6.0, 0.25}};
    for (const auto& [x, turns] : arcs) {
        for (const double eta : {-0.05, 0.05}) rings.push_back({x, eta, 6u, turns});
    }
    return rings;
}

struct PathOptions {
    std::vector<SeedRing> rings = default_rings();  // empty: the golden-ratio seeds below (`seeds` of them); else exactly these rings
    uint32_t seeds = 90;          // the figure draws about 100 to 150 ribbons; fewer here so that each helix stays separate
    double x_max = 2.9;           // seeds lie at X in (0, x_max): inside the core (X_v = 3), where the field has an inflow and an axial flow
    double eta_max = 0.45;        // and at |eta| < eta_max: near the mid-plane, so the paths run out along the axis both ways
    double step = 0.02;           // the RK4 step in arc length, in units of the local sqrt(q)
    uint32_t max_steps = 60000;   // per direction
    double stop_z = 1.3;          // a leg ends at |z| = stop_z core half-heights (the envelope's height: a compact silhouette, no strand shoots away)
    double funnel = 0.0;          // the radial limit narrows with height: r <= stop_radius core radii x (1 - funnel x min(1, |z| / stop_z)); 0 is a cylinder, 0.75 a spindle (a crop of true streamlines, said on the card)
    double stop_radius = 1.2;     // or at r = stop_radius core radii (the outflow past the column is a radial streak, not a coil; the envelope's radius)
    double max_turns = 3.0;       // or after this many turns about the axis (each direction)
    bool forward_only = false;    // a piece is the streamline from its seed downstream only (the part that spirals in or climbs), not the upstream part as well
    bool stop_outward = false;    // or where the flow itself turns outward (u_r > 0): a piece shows the part of its streamline that climbs or spirals in, ending where the streamline leaves
    double core_share = 0.35;     // this share of the seeds is placed at X in (0, core_x_max): the fast core gets helices of its own (orange in the figure)
    double core_x_max = 0.5;
    uint32_t max_points = 450;    // a path keeps at most this many points (render's line budget is 262144 vertices in all: 148 strands x 3 tube layers x 450 is 200,000)
};

struct Path {
    std::vector<glm::dvec3> points;  // the paper's (x1, x2, z), the backward end first
    std::vector<double> omega;       // u_theta / r at each point
    std::size_t seed = 0;            // the seed's index in points
    double inward = -1.0;            // how far the piece moves inward: 1 - r_min / r_seed (set only for a seed that carries min_inward; -1 otherwise)
};

// Omega = u_theta / r = q^-(1 + h) F(X, eta): finite at the axis (F is finite at X = 0). The library's own accessor (Physics, pinned against u_theta / r to 1e-13, NaN on bad input).
[[nodiscard]] inline double angular_rotation(const spade::blowup_viz::Field& field, double r, double z, double tau) noexcept { return field.angular_velocity(r, z, tau); }

namespace detail {

[[nodiscard]] inline glm::dvec3 unit_velocity(const spade::blowup_viz::Field& field, const glm::dvec3& p, double tau) noexcept {
    const spade::blowup_viz::Vec3 v = field.velocity(p.x, p.y, p.z, tau);
    const glm::dvec3 u(v.x, v.y, v.z);
    const double n = glm::length(u);
    return n > 0.0 ? u / n : glm::dvec3(0.0);
}

// One RK4 step of length ds (negative: backward) along u / |u|; false when the field has no direction there.
[[nodiscard]] inline bool step(const spade::blowup_viz::Field& field, glm::dvec3& p, double ds, double tau) noexcept {
    const glm::dvec3 k1 = unit_velocity(field, p, tau);
    const glm::dvec3 k2 = unit_velocity(field, p + 0.5 * ds * k1, tau);
    const glm::dvec3 k3 = unit_velocity(field, p + 0.5 * ds * k2, tau);
    const glm::dvec3 k4 = unit_velocity(field, p + ds * k3, tau);
    const glm::dvec3 d = (k1 + 2.0 * k2 + 2.0 * k3 + k4) * (ds / 6.0);
    if (!(glm::dot(d, d) > 0.0)) return false;
    p += d;
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

}  // namespace detail

// The spindle's trace: the spindle rings, a long axial stop (the helices climb well past the sheet), six turns each way.
[[nodiscard]] inline PathOptions spindle_options() {
    PathOptions o;
    o.rings = spindle_rings();
    o.stop_z = 3.0;
    o.max_turns = 6.0;
    o.funnel = 0.75;
    return o;
}

// The pieces layout's trace: no crop (the radial limit is the cylinder's, a safety), pieces of `turns` turns each way, points kept to the renderer's budget (216 strands x 3 layers).
[[nodiscard]] inline PathOptions pieces_options(double turns = 1.0) {
    PathOptions o;
    o.rings = pieces_rings();
    o.stop_z = 3.0;
    o.max_turns = turns;
    o.funnel = 0.0;
    o.stop_radius = 1.8;  // the arcs reach X = 6, which is 1.22 core radii: the safety limit stays outside them
    o.stop_outward = true;
    o.max_points = 300;
    return o;
}

// ITERATION 4d (Cameron O261: "an almost unnatural looking perfect horizontal circular bundle of threads"): the rings stacked at equal radii and heights, and seeds in the pure-swirl exterior traced
// closed circles. The jittered layout seeds from a low-discrepancy sequence (R2, fixed constants: the same picture every run), so no two seeds share a radius, a height or a phase; seeds lie only
// where the flow has an inflow (X below x_v, away from the axis); a sheet piece is the streamline from its seed downstream, half a turn, and is DRAWN ONLY IF it moves inward by at least `min_inward`
// of its starting radius (the flow here must carry it); the fast core's climbing helices are jittered the same way at both signs of height.
[[nodiscard]] inline std::vector<SeedRing> jitter_rings(double x_v, double min_inward) {
    const double a1 = 0.7548776662466927, a2 = 0.5698402909980532;  // the R2 sequence's constants (Roberts): 1 / the plastic number's powers
    const auto frac = [](double v) { return v - std::floor(v); };
    std::vector<SeedRing> rings;
    const double x_hi = x_v - 0.1;
    for (uint32_t i = 0; i < 150u; ++i) {
        const double u = frac(0.5 + a1 * (i + 1.0)), v = frac(0.5 + a2 * (i + 1.0));
        rings.push_back({0.8 + (x_hi - 0.8) * u, 0.1 * (2.0 * v - 1.0), 1u, 0.5, min_inward});
    }
    for (uint32_t i = 0; i < 110u; ++i) {
        const double u = frac(0.25 + a1 * (i + 1.0)), v = frac(0.25 + a2 * (i + 1.0));
        rings.push_back({0.05 + 0.4 * u, (i % 2u == 0u ? 1.0 : -1.0) * (0.12 + 0.33 * v), 1u, 0.0, 0.0});
    }
    return rings;
}

// The jittered layout's trace: downstream pieces, no crop unless `funnel` asks, `turns` turns for the helices (the sheet's are half a turn).
[[nodiscard]] inline PathOptions jitter_options(double x_v, double turns, double min_inward, double funnel) {
    PathOptions o;
    o.rings = jitter_rings(x_v, min_inward);
    o.stop_z = 3.0;
    o.max_turns = turns;
    o.funnel = funnel;
    o.stop_radius = 1.8;
    o.stop_outward = false;
    o.forward_only = true;
    o.max_points = 300;
    return o;
}

// The frame's paths at tau, one per seed.
[[nodiscard]] inline std::vector<Path> blowup_paths(const spade::blowup_viz::Field& field, double tau, const PathOptions& o = {}) {
    const double h = field.params().h;
    const double z_stop = o.stop_z * field.extent(tau).core_half_height;
    const double r_stop = o.stop_radius * field.extent(tau).core_radius;
    const double golden = 0.6180339887498949;
    const double angle = 2.399963229728653;  // the golden angle, radians
    // The seeds: (X, eta, azimuth) of each.
    struct Seed {
        double x, eta, phi, turns, min_inward;
    };
    std::vector<Seed> seeds;
    if (o.rings.empty()) {
        for (uint32_t i = 0; i < o.seeds; ++i) {
            const double a = std::fmod((i + 0.5) * golden, 1.0), b = std::fmod((i + 0.5) * golden * golden + 0.37, 1.0);
            const bool core = static_cast<double>(i % 20u) < o.core_share * 20.0;  // every 20 seeds, the first core_share of them are near the axis
            seeds.push_back({(core ? o.core_x_max : o.x_max) * a, o.eta_max * (2.0 * b - 1.0), angle * i, o.max_turns, 0.0});
        }
    } else {
        for (std::size_t ring = 0; ring < o.rings.size(); ++ring) {
            for (uint32_t j = 0; j < o.rings[ring].count; ++j) {
                seeds.push_back({o.rings[ring].x, o.rings[ring].eta, angle * static_cast<double>(ring) + 6.283185307179586 * j / o.rings[ring].count, o.rings[ring].turns > 0.0 ? o.rings[ring].turns : o.max_turns, o.rings[ring].min_inward});
            }
        }
    }
    std::vector<Path> paths;
    for (const Seed& sd : seeds) {
        const double x = sd.x, eta = sd.eta;
        const double q = tau / (1.0 - eta * eta);
        const double z = eta * std::pow(q, 0.5 - h);
        const double r = std::sqrt(2.0 * q * x);
        const double phi = sd.phi;
        const glm::dvec3 seed(r * std::cos(phi), r * std::sin(phi), z);
        Path path;
        std::vector<glm::dvec3> full;
        if (o.forward_only) {
            full.push_back(seed);
            path.seed = 0;
        }
        for (const double direction : {-1.0, 1.0}) {
            if (o.forward_only && direction < 0.0) continue;
            std::vector<glm::dvec3> leg;
            glm::dvec3 p = seed;
            double turned = 0.0;
            for (uint32_t s = 0; s < o.max_steps; ++s) {
                const spade::blowup_viz::Similarity sim = field.similarity(std::hypot(p.x, p.y), p.z, tau);
                if (!(sim.q > 0.0) || std::fabs(p.z) > z_stop || std::hypot(p.x, p.y) > r_stop * (1.0 - o.funnel * std::min(1.0, std::fabs(p.z) / z_stop))) break;
                if (o.stop_outward && field.velocity_cyl(std::hypot(p.x, p.y), p.z, tau).r > 0.0) break;
                const glm::dvec3 before = p;
                if (!detail::step(field, p, direction * o.step * std::sqrt(sim.q), tau)) break;
                turned += std::fabs(std::atan2(before.x * p.y - before.y * p.x, before.x * p.x + before.y * p.y));
                if (turned > sd.turns * 6.283185307179586) break;
                leg.push_back(p);
            }
            if (direction < 0.0) {
                full.assign(leg.rbegin(), leg.rend());
                full.push_back(seed);
                path.seed = full.size() - 1;
            } else {
                full.insert(full.end(), leg.begin(), leg.end());
            }
        }
        if (full.size() < 2) continue;
        if (sd.min_inward > 0.0) {
            const double r_seed = std::hypot(seed.x, seed.y);
            double r_min = r_seed;
            for (const glm::dvec3& p : full) r_min = std::min(r_min, std::hypot(p.x, p.y));
            path.inward = r_seed > 0.0 ? (r_seed - r_min) / r_seed : 0.0;
            if (path.inward < sd.min_inward) continue;  // the flow here does not carry a piece inward: nothing is drawn
        }
        const std::size_t stride = (full.size() + o.max_points - 1) / o.max_points;
        for (std::size_t k = 0; k < full.size(); k += stride) path.points.push_back(full[k]);
        if ((full.size() - 1) % stride != 0) path.points.push_back(full.back());
        path.seed /= stride;
        for (const glm::dvec3& p : path.points) path.omega.push_back(angular_rotation(field, std::hypot(p.x, p.y), p.z, tau));
        paths.push_back(std::move(path));
    }
    return paths;
}

// ---- colour -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

// The colour scale: Omega on a LOG axis from lo (teal) through blue, violet and magenta to hi (a saturated orange), clamped outside.
struct OmegaScale {
    double lo = 1.0;
    double hi = 10.0;
};

inline constexpr glm::vec3 kBlowupTeal{0.15f, 0.78f, 0.80f};
inline constexpr glm::vec3 kBlowupBlue{0.17f, 0.38f, 0.85f};
inline constexpr glm::vec3 kBlowupViolet{0.55f, 0.25f, 0.90f};
inline constexpr glm::vec3 kBlowupMagenta{0.85f, 0.15f, 0.70f};
inline constexpr glm::vec3 kBlowupRedOrange{0.98f, 0.25f, 0.15f};
inline constexpr glm::vec3 kBlowupOrange{1.0f, 0.5f, 0.0f};  // saturated: the top of the scale (O271: the first orange, 0.96 0.63 0.25, went to pale tan in the last third)

// Omega's place on the scale: 0 at lo, 1 at hi, on a log axis, clamped.
[[nodiscard]] inline double omega_unit(double omega, const OmegaScale& scale) {
    const double span = std::log10(scale.hi) - std::log10(scale.lo);
    const double t = span > 0.0 && omega > 0.0 ? (std::log10(omega) - std::log10(scale.lo)) / span : 0.0;
    return std::min(std::max(t, 0.0), 1.0);
}

// The colour at a place t in [0, 1] on the scale (0 the low end): teal to blue over the first half as it was, then blue through violet, magenta and red-orange to a saturated orange. Each step is between two
// stops of the same family, so no mix passes through grey (a straight blue to orange mix is a grey-lavender at its middle): the last third stays rich (O271).
[[nodiscard]] inline glm::vec3 omega_colour_unit(double t) {
    t = std::min(std::max(t, 0.0), 1.0);
    if (t < 0.5) return kBlowupTeal + (kBlowupBlue - kBlowupTeal) * static_cast<float>(t / 0.5);
    constexpr glm::vec3 stops[5] = {kBlowupBlue, kBlowupViolet, kBlowupMagenta, kBlowupRedOrange, kBlowupOrange};
    const double s = (t - 0.5) / 0.125;  // 0 to 4: the four steps of an eighth each
    const std::size_t i = std::min<std::size_t>(3u, static_cast<std::size_t>(s));
    return stops[i] + (stops[i + 1] - stops[i]) * static_cast<float>(s - static_cast<double>(i));
}

[[nodiscard]] inline glm::vec3 omega_colour(double omega, const OmegaScale& scale) { return omega_colour_unit(omega_unit(omega, scale)); }

// The film's FIXED scale: from the first frame's smallest Omega on any path to the last frame's largest (the axis value at the last tau).
[[nodiscard]] inline OmegaScale film_omega_scale(const BlowupFilm& film, const PathOptions& o = {}) {
    const spade::blowup_viz::Field field{film.params};
    OmegaScale scale;
    if (film.clock.frames == 0u) return scale;
    double lo = 0.0;
    for (const Path& p : blowup_paths(field, film.clock.tau_at(0u), o)) {
        for (const double w : p.omega) lo = lo == 0.0 ? w : std::min(lo, w);
    }
    const double tau_last = film.clock.tau_at(film.clock.frames - 1u);
    double hi = angular_rotation(field, 0.0, 0.0, tau_last);
    for (const Path& p : blowup_paths(field, tau_last, o)) {
        for (const double w : p.omega) hi = std::max(hi, w);
    }
    scale.lo = lo > 0.0 ? lo : 1.0;
    scale.hi = hi > scale.lo ? hi : scale.lo * 10.0;
    return scale;
}

// One frame's own scale: its smallest Omega on a path to its largest.
[[nodiscard]] inline OmegaScale frame_omega_scale(const std::vector<Path>& paths) {
    OmegaScale scale;
    double lo = 0.0, hi = 0.0;
    for (const Path& p : paths) {
        for (const double w : p.omega) {
            if (!(w > 0.0)) continue;
            lo = lo == 0.0 ? w : std::min(lo, w);
            hi = std::max(hi, w);
        }
    }
    scale.lo = lo > 0.0 ? lo : 1.0;
    scale.hi = hi > scale.lo ? hi : scale.lo * 10.0;
    return scale;
}

// ---- drawing ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

// The paths' half-extents about the axis in world metres: how far they reach sideways (largest horizontal distance) and up or down (largest |y|); a frame's camera fits both.
struct PathExtent {
    double horizontal = 0.0;
    double vertical = 0.0;
};
[[nodiscard]] inline PathExtent paths_extent(const std::vector<Path>& paths, double zoom) {
    PathExtent e;
    for (const Path& path : paths) {
        for (const glm::dvec3& p : path.points) {
            e.horizontal = std::max(e.horizontal, std::hypot(p.x, p.y) / zoom);
            e.vertical = std::max(e.vertical, std::fabs(p.z) / zoom);
        }
    }
    return e;
}

// What a camera `elevation_degrees` above the mid-plane sees of that body: its horizontal reach is the same; its vertical reach grows to |y| cos(e) + r sin(e), the near rim of the top coils rising above their height.
[[nodiscard]] inline PathExtent view_extent(const PathExtent& e, double elevation_degrees) {
    const double rad = elevation_degrees * 3.141592653589793 / 180.0;
    return PathExtent{e.horizontal, e.vertical * std::cos(rad) + e.horizontal * std::sin(rad)};
}

// The camera distance at which a body of these half-extents, centred on the target, fits a picture of this vertical field of view and aspect (width / height), with `margin` (a fraction) clear on every side.
[[nodiscard]] inline float camera_distance_for_extent(const PathExtent& e, float fov_y_radians, float aspect, float margin) {
    const double keep = 1.0 - static_cast<double>(margin);
    const double half_height = std::max(e.vertical / keep, e.horizontal / (keep * static_cast<double>(aspect)));
    return static_cast<float>(half_height / std::tan(0.5 * static_cast<double>(fov_y_radians)));
}

// A thin tube's diffuse brightness for a light: sqrt(1 - (t . l)^2) of its unit tangent t, kept to [0.55, 1] so a strand along the light stays visible.
[[nodiscard]] inline float tube_shade(const glm::vec3& tangent, const glm::vec3& light) {
    const float length = glm::length(tangent);
    const float c = length > 0.0f ? glm::dot(tangent / length, light) : 0.0f;
    return 0.55f + 0.45f * std::sqrt(std::max(0.0f, 1.0f - c * c));
}

// The clear fraction round the paths in the picture: the camera looks 18 degrees down, so the near coils are larger than the extent says, and a few long strands reach far.
inline constexpr float kBlowupPathsMargin = 0.12f;

inline const glm::vec3 kBlowupLight = glm::normalize(glm::vec3(-0.4f, 0.7f, 0.6f));  // from the upper left, in front

// The engine's point for the paper's (x1, x2, z): the swirl axis is +y, (x1, x2, z) = (x, -z, y); `zoom` is the physical length per world metre.
[[nodiscard]] inline glm::vec3 blowup_world_point(const glm::dvec3& p, double zoom) { return glm::vec3(static_cast<float>(p.x / zoom), static_cast<float>(p.z / zoom), static_cast<float>(-p.y / zoom)); }

// The radius, in world metres, of the sphere about the origin that holds every point of the paths.
[[nodiscard]] inline double paths_radius(const std::vector<Path>& paths, double zoom) {
    double radius = 0.0;
    for (const Path& path : paths) {
        for (const glm::dvec3& p : path.points) radius = std::max(radius, static_cast<double>(glm::length(blowup_world_point(p, zoom))));
    }
    return radius;
}

inline constexpr uint32_t kBlowupTaperPieces = 9;

// A ribbon's width at t in [0, 1] along the path: pointed at both ends and widest in the middle (sin^0.6), as in the figure; max_px is its widest.
[[nodiscard]] inline float ribbon_width(double t, float max_px) { return std::max(0.5f, max_px * static_cast<float>(std::pow(std::sin(3.141592653589793 * std::min(std::max(t, 0.0), 1.0)), 0.6))); }

// Each path as kBlowupTaperPieces polylines (the renderer draws one width a polyline) of colour per point, joined at shared points, so the stroke tapers. `max_px` of the widest ribbon,
// varied from path to path by the path's index (a fixed rule: 0.5 to 1 of max_px), so the paths read as ribbons of different widths.
[[nodiscard]] inline std::vector<spade::render::FlowPolyline> path_polylines(const std::vector<Path>& paths, const OmegaScale& scale, double zoom, float max_px, const glm::vec3& light = kBlowupLight) {
    std::vector<spade::render::FlowPolyline> lines;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        const Path& path = paths[i];
        const std::size_t n = path.points.size();
        if (n < 2u) continue;
        const float widest = max_px * (0.5f + 0.5f * static_cast<float>(std::fmod(static_cast<double>(i) * 0.6180339887498949, 1.0)));
        for (uint32_t piece = 0; piece < kBlowupTaperPieces; ++piece) {
            const std::size_t first = piece * (n - 1u) / kBlowupTaperPieces, last = (piece + 1u) * (n - 1u) / kBlowupTaperPieces;
            if (last <= first) continue;
            spade::render::FlowPolyline line;
            for (std::size_t k = first; k <= last; ++k) {
                line.points.push_back(blowup_world_point(path.points[k], zoom));
                const glm::vec3 tangent = blowup_world_point(path.points[std::min(k + 1u, n - 1u)], zoom) - blowup_world_point(path.points[k > 0u ? k - 1u : 0u], zoom);
                line.colours.push_back(omega_colour(path.omega[k], scale) * tube_shade(tangent, light));
            }
            line.width_px = ribbon_width((piece + 0.5) / kBlowupTaperPieces, widest);
            line.shading = spade::render::LineShading::gradient;
            lines.push_back(std::move(line));
        }
    }
    return lines;
}

// ITERATION 3: lit tubes. Each path is drawn as three stacked layers (a dark rim, the body, a bright narrow highlight), each tapered like the ribbons, lifted a little toward the eye so the layers do not
// fight in the depth test; fast-rotating strands are thinner; colours fade toward white with depth. The renderer's polylines are flat capsules with no lighting: a real lit tube (a cylinder normal from
// the across-the-line coordinate, soft specular in the fragment shader) would be a shader change in the polyline pass; this builds the look from layers and per-vertex colour (diffuse and a Kajiya-Kay
// highlight from the tangent) instead.
struct TubeLook {
    float max_px = 12.0f;
    glm::vec3 eye{0.0f, 0.0f, 10.0f};  // world
    float depth_near = 5.0f;           // distances from the eye of the nearest and farthest paths' points
    float depth_far = 15.0f;
    float lift = 0.0f;                 // world metres toward the eye per layer
    glm::vec3 light = glm::normalize(glm::vec3(-0.4f, 0.7f, 0.6f));
    float fade = 0.12f;   // the depth cue: the farthest point is this share toward white (0.25 washed the last frame's skirt to lavender-grey; the cue stays, the colour stays saturated)
    uint32_t layers = 3;  // 3: rim, body, highlight; 2: rim, body; 1: the body alone (a diagnostic: --tube-layers)
};
inline constexpr float kBlowupTubeLayerWidth[3] = {1.0f, 0.7f, 0.28f};  // rim, body, highlight, as shares of the strand's width

[[nodiscard]] inline std::vector<spade::render::FlowPolyline> tube_polylines(const std::vector<Path>& paths, const OmegaScale& scale, double zoom, const TubeLook& look) {
    const glm::vec3 white(1.0f);
    const float depth_span = std::max(look.depth_far - look.depth_near, 1.0e-6f);
    std::vector<spade::render::FlowPolyline> lines;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        const Path& path = paths[i];
        const std::size_t n = path.points.size();
        if (n < 2u) continue;
        const double unit = omega_unit(path.omega[n / 2u], scale);
        const float widest = look.max_px * static_cast<float>(1.0 - 0.5 * unit) * (0.85f + 0.15f * static_cast<float>(std::fmod(static_cast<double>(i) * 0.6180339887498949, 1.0)));
        for (uint32_t layer = 0; layer < 3u; ++layer) {
            if (look.layers < 3u && layer == 2u) continue;
            if (look.layers < 2u && layer == 0u) continue;
            for (uint32_t piece = 0; piece < kBlowupTaperPieces; ++piece) {
                const std::size_t first = piece * (n - 1u) / kBlowupTaperPieces, last = (piece + 1u) * (n - 1u) / kBlowupTaperPieces;
                if (last <= first) continue;
                spade::render::FlowPolyline line;
                for (std::size_t k = first; k <= last; ++k) {
                    const glm::vec3 p = blowup_world_point(path.points[k], zoom);
                    const glm::vec3 tangent = blowup_world_point(path.points[std::min(k + 1u, n - 1u)], zoom) - blowup_world_point(path.points[k > 0u ? k - 1u : 0u], zoom);
                    const glm::vec3 to_eye = look.eye - p;
                    const float distance = glm::length(to_eye);
                    const glm::vec3 view = distance > 0.0f ? to_eye / distance : glm::vec3(0.0f, 0.0f, 1.0f);
                    glm::vec3 colour = omega_colour(path.omega[k], scale) * tube_shade(tangent, look.light);
                    if (layer == 0u) {
                        colour *= 0.62f;  // the dark rim
                    } else if (layer == 2u) {
                        const float length = glm::length(tangent);
                        const glm::vec3 half = glm::normalize(look.light + view);
                        const float th = length > 0.0f ? glm::dot(tangent / length, half) : 0.0f;
                        const float spec = std::pow(std::sqrt(std::max(0.0f, 1.0f - th * th)), 24.0f);
                        colour = colour + (white - colour) * (0.4f + 0.5f * spec);  // the light on the ridge
                    }
                    const float fade = look.fade * std::min(std::max((distance - look.depth_near) / depth_span, 0.0f), 1.0f);
                    colour = colour + (white - colour) * fade;
                    line.points.push_back(p + view * (look.lift * static_cast<float>(layer)));
                    line.colours.push_back(colour);
                }
                line.width_px = std::min(ribbon_width((piece + 0.5) / kBlowupTaperPieces, widest * kBlowupTubeLayerWidth[layer]), 64.0f);  // the renderer draws 0.5 to 64 px
                line.shading = spade::render::LineShading::gradient;
                line.aa = false;  // hard edges: the soft edges of overlapping capsules add up at every joint of a strand and bead it; the picture is supersampled instead
                lines.push_back(std::move(line));
            }
        }
    }
    return lines;
}

// The camera distance at which every point lies inside the picture under the REAL perspective (the pinhole's: the body's near rim is magnified, which the orthographic fit above ignores: a wide, flat
// body of long strands came out cut off at both sides), with `margin` clear on every side. `make_camera(distance)` gives the camera for a distance (the shift for the readout panel included); the
// search starts at `start` and grows 4% a step. A camera looks along its orientation's -Z, with +X right and +Y up.
template <class MakeCamera>
[[nodiscard]] inline float projected_fit_distance(const std::vector<glm::vec3>& points, MakeCamera make_camera, float fov_y_radians, float aspect, float margin, float start) {
    const float keep = 1.0f - margin;
    const float tan_half = std::tan(0.5f * fov_y_radians);
    float distance = start;
    for (int i = 0; i < 200; ++i) {
        const spade::render::Camera camera = make_camera(distance);
        const glm::vec3 right = camera.orientation * glm::vec3(1.0f, 0.0f, 0.0f), up = camera.orientation * glm::vec3(0.0f, 1.0f, 0.0f), forward = camera.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
        bool inside = true;
        for (const glm::vec3& p : points) {
            const glm::vec3 v = p - camera.position;
            const float depth = glm::dot(v, forward);
            if (!(depth > 1.0e-3f) || std::fabs(glm::dot(v, right)) > keep * depth * tan_half * aspect || std::fabs(glm::dot(v, up)) > keep * depth * tan_half) {
                inside = false;
                break;
            }
        }
        if (inside) return distance;
        distance *= 1.04f;
    }
    return distance;
}

// The camera moved `amount` of its own right vector to the LEFT, so the scene sits that far to the right in the picture (the readout panel's room).
[[nodiscard]] inline spade::render::Camera shifted_right_of_panel(spade::render::Camera camera, float amount) {
    camera.position -= camera.orientation * glm::vec3(1.0f, 0.0f, 0.0f) * amount;
    return camera;
}

// The axis: a thin grey line along +y from `below` to `above`, with an arrowhead at the top (the figure's axis).
[[nodiscard]] inline std::vector<spade::render::FlowPolyline> axis_polylines(float below, float above, float head) {
    const glm::vec3 grey(0.55f, 0.58f, 0.60f);
    std::vector<spade::render::FlowPolyline> lines;
    spade::render::FlowPolyline shaft;
    shaft.points = {{0.0f, -below, 0.0f}, {0.0f, above, 0.0f}};
    shaft.colours = {grey, grey};
    shaft.width_px = 2.0f;
    lines.push_back(shaft);
    for (const float side : {-1.0f, 1.0f}) {
        spade::render::FlowPolyline barb;
        barb.points = {{0.0f, above, 0.0f}, {side * 0.35f * head, above - head, 0.0f}};
        barb.colours = {grey, grey};
        barb.width_px = 2.0f;
        lines.push_back(barb);
    }
    return lines;
}

}  // namespace flow_movie
