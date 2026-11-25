// spade_blowup_film: the blow-up scaling illustration's film (O186). Frame k is the field of tools/blowup_viz at the clock's tau_k (uniform in s = -ln tau), sampled one frame at a time in a fixed
// world box (a frame is ~113 MB at 192^3, so nothing is cached), drawn as the NASA-look Q-iso tubes on GL at full flow quality with the vorticity colour on a FIXED range (the last frame's
// peak), and the recorder burns the captions in: the readout from the library's own numbers at the top, the card (Physics' record, verbatim) at the bottom.
//
//   spade_blowup_film --out DIR [--frames N] [--stride S] [--count M] [--first-frame F] [--frame-list A,B,C] [--chunk-per N --chunk I | --join] [--card] [--open-pages params|all] [--cells N] [--h H] [--tau-first T] [--tau-last T] [--zoom-exponent E] [--margin M] [--cpu-sample]
//                     [--width W] [--height H] [--fps F] [--ffmpeg EXE]
//
// --stride S films every S-th frame of the N (the ten-frame test render is --frames 300 --stride 30). Exit 0 done, 1 failed, 77 no GL or no ffmpeg.
// What the picture is, and is not: docs/design/physics/records/2026-11-23-blowup-scaling-illustration.md. It is a scaling illustration, not a simulation and not a check of the paper.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

#include "blowup_alias.hpp"
#include "blowup_captions.hpp"
#include "blowup_chunks.hpp"
#include "blowup_frames.hpp"
#include "blowup_gpu.hpp"
#include "blowup_adapter.hpp"
#include "blowup_look.hpp"
#include "blowup_paths.hpp"
#include "blowup_view.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"
#include "recorder.hpp"
#include "render/flow_render.hpp"
#include "views.hpp"
#include "web_masters.hpp"

namespace {

namespace fs = std::filesystem;

struct Options {
    fs::path out;
    flow_movie::BlowupFilm film;
    uint32_t stride = 1;
    uint32_t count = 0;  // 0: every strided frame
    uint32_t first_frame = 0;  // the first frame drawn (not in a chunk run)
    std::vector<uint32_t> frame_list;  // --frame-list a,b,c: exactly these frames (stills), in this order
    uint32_t chunk_per = 0;    // --chunk-per N: the film is cut into chunks of at most N frames (blowup_chunks.hpp)
    int64_t chunk = -1;        // --chunk I: draw chunk I of the plan, to <out>/<its name>.mp4
    bool card = false;         // --card: no drawing; write the opening pages (the record's sections, then the parameters pages) as <out>/card1.mp4, card2.mp4, ..., each held for its own words (blowup_card_hold_seconds)
    bool open_all = false;     // --open-pages params|all: which pages open the joined film: the parameters pages only (default), or the record's pages first (blowup_pages_to_open)
    bool join = false;         // --join: no drawing; join the plan's clips in <out> into <out>/blowup.mp4 without re-encoding, and check the frame count
    bool profile = false;      // --profile: no film; sqrt(Q) along a radial line at the last frame, by two difference steps (a diagnostic for the sheet's ripples)
    bool stats = false;        // --stats: no film; the sampled frames' ranges, for choosing the colour range and the iso levels
    uint32_t seeds = 90;       // --seeds N: the paths drawn
    double turns = 3.0;        // --turns T: the most turns about the axis each way a path makes
    double ribbon_px = 30.0;   // --ribbon-px P: the widest ribbon at 1080 rows
    int stop_outward = -1;     // --stop-outward 0|1: end each leg where the flow turns outward (-1: the layout's own)
    bool jitter = false;       // --layout jitter: low-discrepancy seeds, sheet pieces drawn only if they move inward by --min-inward, no rings (blowup_paths.hpp)
    double min_inward = 0.25;  // --min-inward F: the fraction of its starting radius a sheet piece must move inward to be drawn
    bool pieces = false;       // --layout pieces: finite pieces of --turns turns each way, no crop (blowup_paths.hpp)
    bool turns_given = false;  // --turns was on the command line
    bool spindle = false;      // --layout spindle: the spindle's seeds and long axial stop (blowup_paths.hpp)
    double funnel = -1.0;      // --funnel F: the radial limit narrows with height (-1: the layout's own)
    double shift = 0.1;        // --shift F: the scene is moved right by F of the half-width, off the readout panel
    double tube_lift = 0.02;   // --tube-lift F: each tube layer is lifted toward the eye by F of the paths' radius (a diagnostic)
    uint32_t tube_layers = 3;  // --tube-layers N: 1 the body alone, 2 rim and body, 3 with the highlight (a diagnostic)
    uint32_t ssaa = 2;         // --ssaa N: the picture is drawn N x N times as large and averaged down (smooth thin strands); 1 for none
    bool golden_seeds = false; // --seeds N: the golden-ratio seeds (N of them) instead of the rings
    double elevation = 18.0;   // --elevation E: the camera's degrees above the mid-plane
    bool volume_look = false;  // --volume-look: the earlier look (a sampled volume's Q-iso tubes) in place of the paths
    bool frame_colour = false; // --frame-colour: each frame's colour scale is its own Omega range, not the film's one fixed log scale
    bool cpu_sample = false;   // --cpu-sample: sample every frame on the CPU (the reference) instead of the GPU pass
    bool alias_check = false;  // --alias-check: no film; report the sampled field against the analytic one in the blend region at the last strided frame and the film's last
    uint32_t width = 1920, height = 1080, fps = 30;
    std::string ffmpeg = "ffmpeg";
};

[[nodiscard]] bool parse_number(const char* text, double& out) {
    char* end = nullptr;
    out = std::strtod(text, &end);
    return end != text && *end == '\0';
}

// What the parameters pages say, from the options the film is run with: the field's two parameters, the inward rule, and the seeds of the jittered layout (the sheet's pieces run a stated number of turns, the core's helices do not).
[[nodiscard]] flow_movie::BlowupCardFacts card_facts(const Options& o) {
    flow_movie::BlowupCardFacts facts;
    facts.u_amp = o.film.params.u_amp;
    facts.x_v = o.film.params.x_v;
    facts.min_inward = o.min_inward;
    for (const flow_movie::SeedRing& ring : flow_movie::jitter_rings(o.film.params.x_v, o.min_inward)) (ring.turns > 0.0 ? facts.sheet_seeds : facts.core_seeds) += ring.count;
    return facts;
}

[[nodiscard]] int usage(const char* why) {
    std::fprintf(stderr, "spade_blowup_film: %s\nusage: spade_blowup_film --out DIR [--frames N] [--stride S] [--count M] [--first-frame F] [--frame-list A,B,C] [--chunk-per N --chunk I | --join] [--card] [--open-pages params|all] [--cells N] [--h H] [--tau-first T] [--tau-last T]\n"
                         "                          [--zoom-exponent E] [--margin M] [--cpu-sample] [--width W] [--height H] [--fps F] [--ffmpeg EXE]\n", why);
    return 1;
}

}  // namespace

// The paths look (blowup_paths.hpp): each frame's streamlines as tapered ribbons on white, coloured by Omega = u_theta / r on the film's one fixed log scale (or, with --frame-colour, the frame's own).
// The camera is fixed for the film: it fits the largest world radius of the first and the last frame's paths.
[[nodiscard]] int run_paths(const Options& o, flow_movie::GlStage& stage, flow_movie::Clip& clip, const std::vector<uint32_t>& frames, uint32_t picture_rows) {
    const spade::blowup_viz::Field field{o.film.params};
    flow_movie::PathOptions path_options = o.spindle ? flow_movie::spindle_options() : o.pieces ? flow_movie::pieces_options(1.0) : o.jitter ? flow_movie::jitter_options(o.film.params.x_v, 1.5, o.min_inward, 0.0) : flow_movie::PathOptions{};
    path_options.seeds = o.seeds;
    if (o.golden_seeds) path_options.rings.clear();
    if (o.turns_given || !(o.spindle || o.pieces || o.jitter)) path_options.max_turns = o.turns;
    if (o.funnel >= 0.0) path_options.funnel = o.funnel;
    if (o.stop_outward >= 0) path_options.stop_outward = o.stop_outward == 1;
    const flow_movie::OmegaScale fixed = flow_movie::film_omega_scale(o.film, path_options);
    const float aspect = static_cast<float>(o.width) / static_cast<float>(picture_rows);
    spade::render::Camera probe;
    const float width_px = static_cast<float>(o.ribbon_px) * static_cast<float>(picture_rows) / 1080.0f;
    std::printf("paths look: %zu seeds, up to %.1f turns each way, colour scale %s (Omega %.4g to %.4g), camera fitted to each frame's paths at %.0f degrees elevation\n", static_cast<std::size_t>(path_options.seeds), path_options.max_turns,
                o.frame_colour ? "each frame's own" : "one fixed log scale", fixed.lo, fixed.hi, o.elevation);
    uint32_t drawn = 0;
    const auto t_start = std::chrono::steady_clock::now();
    for (const uint32_t k : frames) {
        const auto t0 = std::chrono::steady_clock::now();
        const double tau = o.film.clock.tau_at(k);
        const double zoom = o.film.clock.zoom_at(tau);
        const std::vector<flow_movie::Path> paths = flow_movie::blowup_paths(field, tau, path_options);
        const flow_movie::OmegaScale scale = o.frame_colour ? flow_movie::frame_omega_scale(paths) : fixed;
        const flow_movie::PathExtent extent = flow_movie::paths_extent(paths, zoom);
        const float start_distance = flow_movie::camera_distance_for_extent(flow_movie::view_extent(extent, o.elevation), probe.fov_y_radians, aspect, flow_movie::kBlowupPathsMargin);
        std::vector<glm::vec3> world_points;
        for (const flow_movie::Path& path : paths) {
            for (const glm::dvec3& p : path.points) world_points.push_back(flow_movie::blowup_world_point(p, zoom));
        }
        // O271: one slow orbit about the axis across the footage (eased at both ends), at the distance that fits the frame at every angle and keeps the strands off the readout panel
        const float distance = flow_movie::blowup_view_distance(world_points, static_cast<float>(o.elevation), probe.fov_y_radians, o.width, picture_rows, 0.5f * width_px, start_distance);
        const float azimuth = static_cast<float>(flow_movie::blowup_orbit_azimuth(k, o.film.clock.frames));
        const auto camera_at = [&](float d) { return flow_movie::blowup_camera(d, azimuth, static_cast<float>(o.elevation)); };
        const float radius = static_cast<float>(std::hypot(extent.horizontal, extent.vertical));
        spade::render::RenderScene scene;
        scene.lighting.sky_zenith = glm::vec3(1.0f);
        scene.lighting.sky_horizon = glm::vec3(1.0f);
        scene.bounds = spade::render::Aabb{.min = glm::vec3(-radius), .max = glm::vec3(radius)};
        const float half_width = distance * std::tan(0.5f * probe.fov_y_radians) * aspect;
        // where the silhouette's bands are, for the measurement: the mid-plane's picture row and one core half-height in pixels (the pinhole's, vertical scale cos(elevation); the camera looks at the origin)
        const double half_height_world = field.extent(tau).core_half_height / zoom;
        const double half_height_px = half_height_world * std::cos(o.elevation * 3.14159265358979323846 / 180.0) * 0.5 * picture_rows / (static_cast<double>(distance) * std::tan(0.5 * static_cast<double>(probe.fov_y_radians)));
        std::printf("silhouette frame %u mid_row %.1f half_height_px %.2f\n", k, 0.5 * picture_rows, half_height_px);
        const spade::render::Camera camera = camera_at(distance);
        (void)half_width;
        {  // the world's reach at each band of |z| / half-height, over the mid-plane band's reach: the silhouette from the data
            const double core_half_height = field.extent(tau).core_half_height;  // once: extent() solves, it is not cheap
            double reach[6] = {0, 0, 0, 0, 0, 0};
            for (const flow_movie::Path& path : paths) {
                for (const glm::dvec3& p : path.points) {
                    const std::size_t b = std::min<std::size_t>(5u, static_cast<std::size_t>(std::fabs(p.z) / core_half_height * 2.0));
                    reach[b] = std::max(reach[b], std::hypot(p.x, p.y));
                }
            }
            {  // the sheet pieces' inward fraction: seeds that carry the rule, drawn, and the distribution of the drawn ones
                std::size_t seeds = 0;
                for (const flow_movie::SeedRing& ring : path_options.rings) seeds += ring.min_inward > 0.0 ? ring.count : 0u;
                std::vector<double> inward;
                for (const flow_movie::Path& path : paths) {
                    if (path.inward >= 0.0) inward.push_back(path.inward);
                }
                std::sort(inward.begin(), inward.end());
                if (seeds > 0u && !inward.empty()) {
                    std::printf("inward frame %u: sheet pieces drawn %zu of %zu seeds (rule: inward >= %.2f of the starting radius); inward fraction min %.2f, quartiles %.2f %.2f %.2f, max %.2f\n", k, inward.size(), seeds, path_options.rings.front().min_inward,
                                inward.front(), inward[inward.size() / 4], inward[inward.size() / 2], inward[3 * inward.size() / 4], inward.back());
                }
            }
            std::printf("reach frame %u: |z|/H 0-.5 %.3g, .5-1 %.3g, 1-1.5 %.3g, 1.5-2 %.3g, 2-2.5 %.3g, 2.5+ %.3g (in the paper's units; ratio to the first band: %.2f %.2f %.2f %.2f %.2f)\n", k, reach[0], reach[1], reach[2], reach[3], reach[4], reach[5], reach[1] / reach[0], reach[2] / reach[0], reach[3] / reach[0], reach[4] / reach[0], reach[5] / reach[0]);
        }
        flow_movie::TubeLook look;
        look.max_px = width_px * static_cast<float>(o.ssaa);
        look.eye = camera.position;
        look.depth_near = std::max(distance - radius, 0.0f);
        look.depth_far = distance + radius;
        look.lift = static_cast<float>(o.tube_lift) * radius;
        look.layers = o.tube_layers;
        scene.flow_polylines = flow_movie::tube_polylines(paths, scale, zoom, look);
        for (spade::render::FlowPolyline& line : flow_movie::axis_polylines(1.04f * static_cast<float>(extent.vertical), 1.04f * static_cast<float>(extent.vertical), 0.08f * static_cast<float>(extent.vertical))) scene.flow_polylines.push_back(std::move(line));
        const auto t1 = std::chrono::steady_clock::now();
        std::vector<uint8_t> picture;
        if (auto ok = stage.draw(scene, camera, picture); !ok) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: %s\n", k, ok.error().context.c_str());
            return 1;
        }
        if (o.ssaa > 1u) picture = flow_movie::box_downsample(picture, o.width * o.ssaa, picture_rows * o.ssaa, o.ssaa);
        const auto t2 = std::chrono::steady_clock::now();
        std::vector<uint8_t> frame = flow_movie::compose_frame(picture, o.width, picture_rows, o.height);
        if (frame.empty() || !flow_movie::dim_rect(frame, o.width, o.height, flow_movie::kBlowupReadoutPanel, 0.1f)) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: the picture is not %ux%u\n", k, o.width, picture_rows);
            return 1;
        }
        std::vector<flow_movie::Caption> captions = flow_movie::frame_captions(o.film.params.h, flow_movie::readout(o.film, k));
        if (!o.frame_colour) {  // the colour key: the fixed scale as a log bar in the panel, labelled with its ends (a frame's own scale has no one key)
            if (!flow_movie::draw_colour_key(frame, o.width, o.height, flow_movie::kBlowupColourKey)) {
                std::fprintf(stderr, "spade_blowup_film: frame %u: the colour key does not fit the frame\n", k);
                return 1;
            }
            captions.push_back(flow_movie::colour_key_caption(fixed));
        }
        if (auto ok = clip.add_frame(frame, captions); !ok) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: %s\n", k, ok.error().context.c_str());
            return 1;
        }
        ++drawn;
        std::printf("frame %u tau %.10e paths %zu (Omega %.4g to %.4g on screen) distance %.3f m, trace %.2f s draw %.2f s\n", k, tau, paths.size(), scale.lo, scale.hi, static_cast<double>(distance), std::chrono::duration<double>(t1 - t0).count(), std::chrono::duration<double>(t2 - t1).count());
        std::fflush(stdout);
    }
    auto finished = clip.finish();
    if (!finished) {
        std::fprintf(stderr, "spade_blowup_film: %s\n", finished.error().context.c_str());
        return 1;
    }
    std::printf("%u frames in %.1f s on %s: %s\n", drawn, std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count(), stage.device().c_str(), finished->filename().string().c_str());
    return 0;
}

int main(int argc, char** argv) {
    Options o;
    o.film.clock.frames = 300;
    o.film.cells = 128;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](double& into) {
            if (i + 1 >= argc || !parse_number(argv[i + 1], into)) return false;
            ++i;
            return true;
        };
        double v = 0.0;
        if (arg == "--out" && i + 1 < argc) {
            o.out = argv[++i];
        } else if (arg == "--ffmpeg" && i + 1 < argc) {
            o.ffmpeg = argv[++i];
        } else if (arg == "--frames" && value(v)) {
            o.film.clock.frames = static_cast<uint32_t>(v);
        } else if (arg == "--frame-list" && i + 1 < argc) {
            const std::string list = argv[++i];
            for (std::size_t at = 0; at < list.size();) {
                const std::size_t comma = std::min(list.find(',', at), list.size());
                double f = 0.0;
                if (!parse_number(list.substr(at, comma - at).c_str(), f) || f < 0.0) return usage("--frame-list wants frame numbers separated by commas");
                o.frame_list.push_back(static_cast<uint32_t>(f));
                at = comma + 1;
            }
        } else if (arg == "--join") {
            o.join = true;
        } else if (arg == "--card") {
            o.card = true;
        } else if (arg == "--open-pages" && i + 1 < argc) {
            const std::string which = argv[++i];
            if (which != "params" && which != "all") return usage("--open-pages wants params or all");
            o.open_all = which == "all";
        } else if (arg == "--first-frame" && value(v)) {
            o.first_frame = static_cast<uint32_t>(v);
        } else if (arg == "--chunk-per" && value(v)) {
            o.chunk_per = static_cast<uint32_t>(v);
        } else if (arg == "--chunk" && value(v)) {
            o.chunk = static_cast<int64_t>(v);
        } else if (arg == "--profile") {
            o.profile = true;
        } else if (arg == "--stats") {
            o.stats = true;
        } else if (arg == "--seeds" && value(v)) {
            o.seeds = static_cast<uint32_t>(v);
            o.golden_seeds = true;
        } else if (arg == "--u-amp" && value(v)) {
            o.film.params.u_amp = v;
        } else if (arg == "--x-v" && value(v)) {
            o.film.params.x_v = v;
        } else if (arg == "--layout" && i + 1 < argc) {
            const std::string layout = argv[++i];
            if (layout != "rings" && layout != "spindle" && layout != "pieces" && layout != "jitter") return usage("--layout wants rings, spindle, pieces or jitter");
            o.jitter = layout == "jitter";
            o.spindle = layout == "spindle";
            o.pieces = layout == "pieces";
        } else if (arg == "--funnel" && value(v)) {
            o.funnel = v;
        } else if (arg == "--stop-outward" && value(v)) {
            o.stop_outward = v > 0.5 ? 1 : 0;
        } else if (arg == "--min-inward" && value(v)) {
            o.min_inward = v;
        } else if (arg == "--shift" && value(v)) {
            o.shift = v;
        } else if (arg == "--tube-lift" && value(v)) {
            o.tube_lift = v;
        } else if (arg == "--tube-layers" && value(v)) {
            if (v < 1.0 || v > 3.0) return usage("--tube-layers wants 1 to 3");
            o.tube_layers = static_cast<uint32_t>(v);
        } else if (arg == "--ssaa" && value(v)) {
            if (v < 1.0 || v > 4.0) return usage("--ssaa wants 1 to 4");
            o.ssaa = static_cast<uint32_t>(v);
        } else if (arg == "--turns" && value(v)) {
            o.turns = v;
            o.turns_given = true;
        } else if (arg == "--ribbon-px" && value(v)) {
            o.ribbon_px = v;
        } else if (arg == "--elevation" && value(v)) {
            o.elevation = v;
        } else if (arg == "--volume-look") {
            o.volume_look = true;
        } else if (arg == "--frame-colour") {
            o.frame_colour = true;
        } else if (arg == "--cpu-sample") {
            o.cpu_sample = true;
        } else if (arg == "--alias-check") {
            o.alias_check = true;
        } else if (arg == "--stride" && value(v)) {
            o.stride = static_cast<uint32_t>(v);
        } else if (arg == "--count" && value(v)) {
            o.count = static_cast<uint32_t>(v);
        } else if (arg == "--cells" && value(v)) {
            o.film.cells = static_cast<uint32_t>(v);
        } else if (arg == "--h" && value(v)) {
            o.film.params.h = v;
        } else if (arg == "--tau-first" && value(v)) {
            o.film.clock.tau_first = v;
        } else if (arg == "--tau-last" && value(v)) {
            o.film.clock.tau_last = v;
        } else if (arg == "--zoom-exponent" && value(v)) {
            o.film.clock.zoom_exponent = v;
        } else if (arg == "--margin" && value(v)) {
            o.film.margin = v;
        } else if (arg == "--width" && value(v)) {
            o.width = static_cast<uint32_t>(v);
        } else if (arg == "--height" && value(v)) {
            o.height = static_cast<uint32_t>(v);
        } else if (arg == "--fps" && value(v)) {
            o.fps = static_cast<uint32_t>(v);
        } else {
            return usage(("unknown or malformed argument " + arg).c_str());
        }
    }
    if (o.out.empty()) return usage("--out DIR is required");
    if (o.stride == 0u) return usage("--stride must be at least 1");
    if (const std::string why = flow_movie::refusal(o.film, 0u); !why.empty()) return usage(why.c_str());

    if (o.profile) {
        const flow_movie::BlowupProvider provider{o.film.params};
        const uint32_t k = o.film.clock.frames - 1u;
        const double tau = o.film.clock.tau_at(k);
        const double zoom = o.film.clock.zoom_at(tau);
        const flow_movie::BlowupBox box = flow_movie::world_box(o.film);
        const flow_movie::ScaledBlowup field(provider, zoom, o.film.value_scale);
        const auto q_hat = [&](const glm::dvec3& p, double step) {
            glm::dmat3 grad(0.0);
            for (int c = 0; c < 3; ++c) {
                glm::dvec3 d(0.0);
                d[c] = step;
                grad[c] = (field.velocity(p + d, tau) - field.velocity(p - d, tau)) / (2.0 * step);
            }
            double trace_g2 = 0.0;
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b < 3; ++b) trace_g2 += grad[b][a] * grad[a][b];
            }
            const double q = -0.5 * trace_g2;
            return q >= 0.0 ? std::sqrt(q) : -std::sqrt(-q);
        };
        const double half_cell = 0.5 * static_cast<double>(box.cell);
        std::printf("tau %.4e zoom %.4f cell %.5f world; x(world) swirl_speed qhat_halfcell qhat_small%s", tau, zoom, static_cast<double>(box.cell), "\n");
        const double x_end = 0.5 * static_cast<double>(box.cell) * static_cast<double>(box.nx);
        for (int i = 1; i <= 400; ++i) {
            const double x = x_end * 0.5 * static_cast<double>(i) / 400.0;
            const glm::dvec3 p(x, 0.0, 0.0);
            std::printf("%.5f %.6g %.6g %.6g%s", x, glm::length(field.velocity(p, tau)), q_hat(p, half_cell), q_hat(p, 0.02 * half_cell), "\n");
        }
        return 0;
    }
    if (o.stats) {
        // CPU only. Per sampled frame: the stored peaks (world units, times value_scale), and for each tube level of the ladder (0.5, 0.25, 0.1 of the frame's peak) the cells above it and the largest
        // vorticity there: how the colour range was chosen.
        uint32_t listed = 0;
        for (uint32_t k = 0; k < o.film.clock.frames; k += o.stride, ++listed) {
            if (o.count > 0u && listed >= o.count) break;
            const auto v = flow_movie::sample_frame(o.film, k);
            if (!v) {
                std::fprintf(stderr, "spade_blowup_film: frame %u: %s%s", k, v.error().context.c_str(), "\n");
                return 1;
            }
            const double tau = o.film.clock.tau_at(k);
            const double zoom = o.film.clock.zoom_at(tau);
            const double q_peak = v->header.channel_max[spade::kFlowQHat];
            std::printf("frame %u tau %.4e zoom %.4f q_peak %.4g vort_peak %.4g (stored, world)%s", k, tau, zoom, q_peak, static_cast<double>(v->header.channel_max[spade::kFlowVorticity]), "\n");
            const std::vector<std::pair<std::string, double>> levels = {{"0.50 q_peak", 0.5 * q_peak}, {"0.25 q_peak", 0.25 * q_peak}, {"0.10 q_peak", 0.1 * q_peak}};
            for (const auto& [name, level] : levels) {
                double vort_max = 0.0;
                std::uint64_t cells = 0;
                const spade::FlowVolumeHeader& h = v->header;
                for (uint32_t kk = 0; kk < h.nz; ++kk) {
                    for (uint32_t jj = 0; jj < h.ny; ++jj) {
                        for (uint32_t ii = 0; ii < h.nx; ++ii) {
                            const std::size_t c = spade::flow_cell_index(h, ii, jj, kk);
                            const double q = static_cast<double>(spade::fp16::to_f32(spade::flow_half(*v, c, spade::kFlowQHat)));
                            if (q < level) continue;
                            ++cells;
                            vort_max = std::max(vort_max, static_cast<double>(spade::fp16::to_f32(spade::flow_half(*v, c, spade::kFlowVorticity))));
                        }
                    }
                }
                std::printf("  level %-15s %.4g: %llu cells above, largest vorticity there %.4g (%.3f of vort_peak)%s", name.c_str(), level, static_cast<unsigned long long>(cells), vort_max,
                            vort_max / static_cast<double>(v->header.channel_max[spade::kFlowVorticity]), "\n");
            }
            std::fflush(stdout);
        }
        return 0;
    }

    if (o.alias_check) {
        // CPU only: Physics' warning is that a voxel coarser than about 0.05 sqrt(tau) aliases the blend region.
        uint32_t last_strided = 0;
        for (uint32_t k = 0; k < o.film.clock.frames; k += o.stride) last_strided = k;
        for (const uint32_t k : {last_strided, o.film.clock.frames - 1u}) {
            const auto r = flow_movie::alias_report(o.film, k);
            if (!r) {
                std::fprintf(stderr, "spade_blowup_film: %s\n", r.error().context.c_str());
                return 1;
            }
            std::printf("alias frame %u tau %.4e cells %u cell(physical) %.4e = %.3f x the 0.05 sqrt(tau) limit; %u points in the blend region; worst speed error %.4f of the peak speed\n", r->frame,
                        r->tau, o.film.cells, r->cell_physical, r->cell_over_limit, r->points, r->worst_speed_error);
        }
        return 0;
    }

    const flow_movie::Encoder encoder{.ffmpeg = o.ffmpeg, .fps = o.fps, .width = o.width, .height = o.height};
    if (auto ok = flow_movie::check_ffmpeg(encoder); !ok) {
        std::fprintf(stderr, "spade_blowup_film: %s\n", ok.error().context.c_str());
        return 77;
    }
    std::error_code made;
    fs::create_directories(o.out, made);

    if (o.card) {  // the opening pages: large type on a dark slate, each held for its own words; no GL
        const std::vector<std::string> pages = flow_movie::blowup_opening_pages(o.film.params.h, card_facts(o));
        for (std::size_t i = 0; i < pages.size(); ++i) {
            if (const std::string why = flow_movie::blowup_card_page_refusal(pages[i]); !why.empty()) return usage(why.c_str());
        }
        for (std::size_t i = 0; i < pages.size(); ++i) {
            const double hold = flow_movie::blowup_card_hold_seconds(pages[i]);
            const auto card = flow_movie::title_card(encoder, o.out, "card" + std::to_string(i + 1u), hold, flow_movie::card_page_captions(pages[i]));
            if (!card) {
                std::fprintf(stderr, "spade_blowup_film: %s\n", card.error().context.c_str());
                return 1;
            }
            std::printf("opening page %zu %s: %zu words, %.0f s, %zu lines at 48 px\n", i + 1u, card->string().c_str(), flow_movie::blowup_word_count(pages[i]), hold, flow_movie::card_page_lines(pages[i]).size());
        }
        return 0;
    }

    // The frames this run draws, and the clip's name.
    const std::vector<flow_movie::Chunk> plan = flow_movie::chunk_plan(o.film.clock.frames, o.chunk_per);
    if (o.join) {
        if (plan.empty()) return usage("--join needs --chunk-per N");
        std::vector<fs::path> clips;
        for (const flow_movie::Chunk& c : plan) {
            clips.push_back(o.out / (flow_movie::chunk_name(c) + ".mp4"));
            if (!fs::exists(clips.back())) {
                std::fprintf(stderr, "spade_blowup_film: the chunk clip %s is missing\n", clips.back().string().c_str());
                return 1;
            }
        }
        // the opening pages first (--open-pages: the parameters pages by default), each a clip of --card in the folder, counted at its own hold; a missing page is refused by name
        const std::vector<std::string> pages = flow_movie::blowup_opening_pages(o.film.params.h, card_facts(o));
        std::vector<fs::path> opening;
        for (const std::size_t page : flow_movie::blowup_pages_to_open(o.film.params.h, o.open_all)) {
            opening.push_back(o.out / ("card" + std::to_string(page + 1u) + ".mp4"));
            if (!fs::exists(opening.back())) {
                std::fprintf(stderr, "spade_blowup_film: the opening page %s is missing (--card writes all %zu)\n", opening.back().string().c_str(), pages.size());
                return 1;
            }
        }
        const uint32_t card_frames = flow_movie::blowup_open_frames(o.film.params.h, card_facts(o), o.open_all, o.fps);
        clips.insert(clips.begin(), opening.begin(), opening.end());
        const bool with_card = !opening.empty();
        const fs::path joined = o.out / "blowup.mp4";
        if (auto ok = flow_movie::concatenate(encoder, clips, joined); !ok) {
            std::fprintf(stderr, "spade_blowup_film: %s\n", ok.error().context.c_str());
            return 1;
        }
        const auto info = flow_movie::probe_video(o.ffmpeg, joined);
        if (!info) {
            std::fprintf(stderr, "spade_blowup_film: %s\n", info.error().context.c_str());
            return 1;
        }
        std::printf("joined %zu clips into %s: %ux%u, %u frames (the film has %u%s)\n", clips.size(), joined.filename().string().c_str(), info->width, info->height, info->frames, o.film.clock.frames + card_frames,
                    with_card ? ", counting the opening card" : "");
        return info->frames == o.film.clock.frames + card_frames ? 0 : 1;
    }
    std::vector<uint32_t> frames;
    std::string clip_name = "blowup";
    if (o.chunk >= 0) {
        if (plan.empty() || o.chunk >= static_cast<int64_t>(plan.size())) return usage("--chunk I needs --chunk-per N and an I inside the plan");
        const flow_movie::Chunk& c = plan[static_cast<std::size_t>(o.chunk)];
        for (uint32_t k = 0; k < c.count; ++k) frames.push_back(c.first + k);
        clip_name = flow_movie::chunk_name(c);
    } else if (!o.frame_list.empty()) {
        for (const uint32_t k : o.frame_list) {
            if (k >= o.film.clock.frames) return usage("a frame in --frame-list is past the film");
            frames.push_back(k);
        }
    } else {
        for (uint32_t k = o.first_frame, n = 0; k < o.film.clock.frames && (o.count == 0u || n < o.count); k += o.stride, ++n) frames.push_back(k);
    }
    if (frames.empty()) return usage("no frames to draw");

    // The picture is drawn above the card's band (blowup_captions.hpp), then padded with black to the frame.
    const uint32_t picture_rows = flow_movie::picture_height(o.height, o.film.params.h);
    if (picture_rows == 0u) return usage("the card does not fit in this frame height");
    const uint32_t ssaa = o.volume_look ? 1u : o.ssaa;
    auto stage = flow_movie::GlStage::create(o.width * ssaa, picture_rows * ssaa);
    if (!stage) {
        std::fprintf(stderr, "spade_blowup_film: %s\n", stage.error().context.c_str());
        return stage.error().code == spade::Code::unavailable ? 77 : 1;
    }
    auto clip = flow_movie::Clip::open(encoder, o.out, clip_name);
    if (!clip) {
        std::fprintf(stderr, "spade_blowup_film: %s\n", clip.error().context.c_str());
        return 1;
    }

    if (!o.volume_look) return run_paths(o, **stage, **clip, frames, picture_rows);

    // The sampling pass: the GPU's, in the stage's own GL context (the CPU library is the reference and stays behind --cpu-sample).
    std::unique_ptr<flow_movie::BlowupGpu> gpu;
    if (!o.cpu_sample) {
        auto made = flow_movie::BlowupGpu::create(reinterpret_cast<flow_movie::GlLoader>(glfwGetProcAddress), flow_movie::BlowupProvider{o.film.params}.field());
        if (!made) {
            std::fprintf(stderr, "spade_blowup_film: the GPU sampling pass: %s (--cpu-sample samples on the CPU)\n", made.error().context.c_str());
            return 1;
        }
        gpu = std::move(*made);
    }
    const flow_movie::BlowupLook look = flow_movie::film_look(o.film);
    const flow_movie::BlowupBox box = flow_movie::world_box(o.film);
    const float box_half = 0.5f * box.cell * static_cast<float>(box.nx);
    const double reach = flow_movie::view_radius(o.film);  // the shape's own reach (first frame, probed at 64 cells), so the picture is filled by the shape, not by the box
    if (!(reach > 0.0)) {
        std::fprintf(stderr, "spade_blowup_film: the first frame has no tube to frame\n");
        return 1;
    }
    const float half = std::min(box_half, static_cast<float>(reach));
    const float aspect = static_cast<float>(o.width) / static_cast<float>(picture_rows);
    spade::render::Camera probe;  // the default fov
    const float distance = flow_movie::blowup_camera_distance(half, probe.fov_y_radians, aspect);

    uint32_t drawn = 0;
    const auto t_start = std::chrono::steady_clock::now();
    for (const uint32_t k : frames) {
        const auto t0 = std::chrono::steady_clock::now();
        auto volume = gpu ? flow_movie::sample_frame_gpu(*gpu, o.film, k) : flow_movie::sample_frame(o.film, k);
        if (!volume) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: %s\n", k, volume.error().context.c_str());
            return 1;
        }
        const auto t1 = std::chrono::steady_clock::now();
        spade::render::RenderScene scene = flow_movie::black_scene(*volume);
        std::vector<spade::render::IsoSurface> isos = flow_movie::blowup_isos(*volume, look);
        if (isos.empty()) {
            std::fprintf(stderr, "spade_blowup_film: frame %u has no Q above zero to draw\n", k);
            return 1;
        }
        if (flow_movie::touches_box_face(*volume, isos.back().value)) {  // never draw a frame the sampled box cuts (O167)
            std::fprintf(stderr, "spade_blowup_film: frame %u: the lowest tube reaches the sampled box's face, so the picture would be cut; the box margin must be larger\n", k);
            return 1;
        }
        scene.flow_layers.push_back(spade::render::FlowLayer{&*volume, {}, std::move(isos)});
        const spade::render::Camera camera = flow_movie::orbit(glm::vec3(0.0f), distance, 28.0f, 14.0f);
        std::vector<uint8_t> picture;
        if (auto ok = (*stage)->draw(scene, camera, picture); !ok) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: %s\n", k, ok.error().context.c_str());
            return 1;
        }
        const auto t2 = std::chrono::steady_clock::now();
        std::vector<uint8_t> frame = flow_movie::compose_frame(picture, o.width, picture_rows, o.height);
        if (frame.empty() || !flow_movie::dim_rect(frame, o.width, o.height, flow_movie::kBlowupReadoutPanel, flow_movie::kBlowupPanelKeep)) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: the picture is not %ux%u\n", k, o.width, picture_rows);
            return 1;
        }
        const flow_movie::BlowupReadout readout = flow_movie::readout(o.film, k);
        if (auto ok = (*clip)->add_frame(frame, flow_movie::frame_captions(o.film.params.h, readout)); !ok) {
            std::fprintf(stderr, "spade_blowup_film: frame %u: %s\n", k, ok.error().context.c_str());
            return 1;
        }
        ++drawn;
        std::printf("frame %u tau %.10e sample %.2f s draw %.2f s\n", k, readout.tau, std::chrono::duration<double>(t1 - t0).count(), std::chrono::duration<double>(t2 - t1).count());
        std::fflush(stdout);
    }
    auto finished = (*clip)->finish();
    if (!finished) {
        std::fprintf(stderr, "spade_blowup_film: %s\n", finished.error().context.c_str());
        return 1;
    }
    std::printf("%u frames in %.1f s on %s: %s\n", drawn, std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count(), (*stage)->device().c_str(),
                finished->filename().string().c_str());
    return 0;
}
