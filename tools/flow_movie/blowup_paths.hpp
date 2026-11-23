// The blow-up illustration's paths (O186): STUB (RED). Declarations only, each returning nothing; the next commit is the implementation.
#pragma once

#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "../blowup_viz/blowup_viz.hpp"
#include "blowup_frames.hpp"
#include "render/flow_lines.hpp"

namespace flow_movie {

struct PathOptions {
    uint32_t seeds = 120;
    double x_max = 2.9;
    double eta_max = 0.45;
    double step = 0.02;
    uint32_t max_steps = 60000;
    double stop_z = 3.5;
    double max_turns = 6.0;
    uint32_t max_points = 1500;
};

struct Path {
    std::vector<glm::dvec3> points;
    std::vector<double> omega;
    std::size_t seed = 0;
};

struct OmegaScale {
    double lo = 1.0;
    double hi = 10.0;
};

inline constexpr uint32_t kBlowupTaperPieces = 9;

[[nodiscard]] inline double angular_rotation(const spade::blowup_viz::Field&, double, double, double) noexcept { return 0.0; }
[[nodiscard]] inline std::vector<Path> blowup_paths(const spade::blowup_viz::Field&, double, const PathOptions& = {}) { return {}; }
[[nodiscard]] inline glm::vec3 omega_colour(double, const OmegaScale&) { return glm::vec3(0.0f); }
[[nodiscard]] inline OmegaScale film_omega_scale(const BlowupFilm&, const PathOptions& = {}) { return {}; }
[[nodiscard]] inline OmegaScale frame_omega_scale(const std::vector<Path>&) { return {}; }
[[nodiscard]] inline glm::vec3 blowup_world_point(const glm::dvec3&, double) { return glm::vec3(0.0f); }
[[nodiscard]] inline double paths_radius(const std::vector<Path>&, double) { return 0.0; }
[[nodiscard]] inline float ribbon_width(double, float) { return 0.0f; }
[[nodiscard]] inline std::vector<spade::render::FlowPolyline> path_polylines(const std::vector<Path>&, const OmegaScale&, double, float) { return {}; }
[[nodiscard]] inline std::vector<spade::render::FlowPolyline> axis_polylines(float, float, float) { return {}; }

}  // namespace flow_movie
