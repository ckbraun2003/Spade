// See live_tour.hpp.
//
// TIME IS COUNTED IN FRAMES. The window reports a fixed 1/60 s per frame
// (GlTargetSink::set_fixed_delta), so the tour steps the drone and moves the
// cameras the same way on any machine, however long a frame really takes.
// The video takes every second frame at 30 fps, so it plays in real time.

#include "live_tour.hpp"
#include "live_ledger.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "analysis/case.hpp"
#include "analysis/live_run.hpp"
#include "core/path_text.hpp"
#include "render/raster_cpu.hpp"
#include "render_parts/render_parts.hpp"
#include "app_about.hpp"
#include "app_paths.hpp"  // the default keymap beside the program
#include "bodies_session.hpp"
#include "editor_drawn_texts.hpp"
#include "editor_session.hpp"
#include "pilot_keys.hpp"
#include "end_goal_checks.hpp"
#include "gl_target_sink.hpp"
#include "key_table.hpp"  // the names the window polls by: the keys step names three of them
#include "png_reader.hpp"
#include "png_writer.hpp"
#include "scene/library.hpp"
#include "scene/model_file.hpp"
#include "scene_sessions.hpp"
#include "sim/design_frame.hpp"
#include "spade_version.hpp"  // Core's generated version: spade::version::kString
#include "vehicles/model_identity.hpp"
#include "vehicles/model_part.hpp"
#include "vehicles/part_pose.hpp"
#include "vehicles/propulsion_steady.hpp"
#include "world/aabb.hpp"
#include "world/mesh_file.hpp"
#include "world/mesh_import.hpp"

#ifdef _WIN32
#define SPADE_POPEN _popen
#define SPADE_PCLOSE _pclose
#define SPADE_POPEN_WRITE "wb"
#define SPADE_POPEN_READ "rb"
#else
#define SPADE_POPEN popen
#define SPADE_PCLOSE pclose
#define SPADE_POPEN_WRITE "w"
#define SPADE_POPEN_READ "r"
#endif

namespace spade::sandbox::live {
namespace {

namespace fs = std::filesystem;

constexpr float kDt = 1.0f / 60.0f;
constexpr uint64_t kVideoEvery = 2;      // 60 frames a second rendered, 30 recorded
constexpr uint32_t kVideoFps = 30;
constexpr uint64_t kFallbackEvery = 15;  // without ffmpeg, a PNG every 15th recorded frame (2 a second)
// The watching stretches (frames with no scripted input) run this many times
// longer than their counts in the steps below, so a person can follow the
// tour. Scripted input is not paced: its counts set how far a key moves the
// camera or the drone, which the checks rely on.
constexpr int kIdlePace = 2;
constexpr int kOpeningFrames = 90;   // paced: 3 s
constexpr int kClosingFrames = 120;  // paced: 4 s
constexpr int kChapterCardFrames = 60;  // paced: 2 s

// THE LEDGER (kSteps, kSnapshots) lives in live_ledger.hpp, so a test can read it.

// The main functions, in tour order. Each has one poster, numbered by its
// place here, so a poster's name never depends on which steps ran.
constexpr std::array<std::string_view, 5> kMains = {"drone_box", "airflow", "editor", "bodies", "batch"};

// Tolerated anomalies, each with why. An entry here must fire on every run:
// one that stops firing fails the run (it has expired, so delete it).
// airflow/not-available went when the chapter went live on the library's
// reference quad (N4). editor.add_drone/placed-at went when the contact pass
// did (L9, 3ed1a95a; the lead, 2026-11-04): a drone rests on its own contact
// points, so Run no longer lifts it, and the editor places it on the same
// points (rest_height()).
const std::vector<KnownOpen> kKnownOpen = {};

[[nodiscard]] std::string fmt(float v) {
    char text[32];
    std::snprintf(text, sizeof text, "%.3f", static_cast<double>(v));
    return text;
}

// N15's tour crate (editor.add_objects): a closed box mesh named `name`,
// `side` m, standing on y = 0 about its origin, as a .gltf whose buffer is a
// .bin beside it (read_gltf() reads a relative buffer file). Built here, so
// assets/ gains nothing. True when both are written.
[[nodiscard]] bool write_box_gltf(const fs::path& gltf, std::string_view name, float side) {
    static constexpr uint32_t kTriangles[12][3] = {
        {0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
        {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5},
    };
    std::string bin;
    for (uint32_t v = 0; v < 8; ++v) {
        const float p[3] = {side * (static_cast<float>(v & 1u) - 0.5f), side * static_cast<float>((v >> 1) & 1u),
                            side * (static_cast<float>((v >> 2) & 1u) - 0.5f)};
        bin.append(reinterpret_cast<const char*>(p), sizeof p);
    }
    for (const auto& t : kTriangles) bin.append(reinterpret_cast<const char*>(t), sizeof t);
    const auto g = [](float v) {
        char text[32];
        std::snprintf(text, sizeof text, "%.9g", static_cast<double>(v));
        return std::string(text);
    };
    const fs::path bin_file = fs::path(gltf).replace_extension(".bin");
    const std::string doc =
        "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}],"
        "\"meshes\":[{\"name\":\"" + std::string(name) + "\",\"primitives\":[{\"attributes\":{\"POSITION\":0},"
        "\"indices\":1}]}],\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":8,\"type\":\"VEC3\","
        "\"min\":[" + g(-0.5f * side) + ",0," + g(-0.5f * side) + "],\"max\":[" + g(0.5f * side) + "," + g(side) +
        "," + g(0.5f * side) + "]},{\"bufferView\":1,\"componentType\":5125,\"count\":36,\"type\":\"SCALAR\"}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":96},{\"buffer\":0,\"byteOffset\":96,"
        "\"byteLength\":144}],\"buffers\":[{\"byteLength\":" + std::to_string(bin.size()) + ",\"uri\":\"" +
        path_text(bin_file.filename()) + "\"}]}";
    std::ofstream b(bin_file, std::ios::binary);
    b.write(bin.data(), static_cast<std::streamsize>(bin.size()));
    std::ofstream j(gltf, std::ios::binary);
    j.write(doc.data(), static_cast<std::streamsize>(doc.size()));
    return b.good() && j.good();
}

[[nodiscard]] float mean_rotor_omega(const DroneReadouts& r) {
    float sum = 0.0f;
    for (const float w : r.rotor_omega) {
        sum += w;
    }
    return sum / static_cast<float>(r.rotor_omega.size());
}

// True when ffmpeg answers on the PATH.
[[nodiscard]] bool ffmpeg_available() {
    std::FILE* p = SPADE_POPEN("ffmpeg -hide_banner -version", SPADE_POPEN_READ);
    if (p == nullptr) {
        return false;
    }
    char buf[256];
    while (std::fread(buf, 1, sizeof buf, p) > 0) {
    }
    return SPADE_PCLOSE(p) == 0;
}

// ---------------------------------------------------------------------------
// The recording: frames read back from the window, streamed raw to ffmpeg, or
// kept as PNG stills when ffmpeg is missing; and one poster per main function.
// ---------------------------------------------------------------------------
class Recorder {
  public:
    Recorder(fs::path out_dir, Smoke& smoke) : out_(std::move(out_dir)), smoke_(smoke) {}
    ~Recorder() { finish(); }
    Recorder(const Recorder&) = delete;
    Recorder& operator=(const Recorder&) = delete;

    void start(uint32_t width, uint32_t height) {
        width_ = width;
        height_ = height;
        if (!ffmpeg_available()) {
            smoke_.anomaly("recording/ffmpeg-missing",
                           "ffmpeg did not answer on the PATH, so there is no tour.mp4; a PNG still is kept "
                           "twice a second instead. Install ffmpeg or put it on the PATH");
            return;
        }
        const fs::path mp4 = out_ / "tour.mp4";
        const std::string cmd = ffmpeg_command("ffmpeg", mp4, width, height, kVideoFps);
        pipe_ = SPADE_POPEN(cmd.c_str(), SPADE_POPEN_WRITE);
        if (pipe_ == nullptr) {
            smoke_.anomaly("recording/ffmpeg-start", "ffmpeg is on the PATH but did not start: " + cmd);
            return;
        }
        piped_ = true;
        smoke_.note("recording " + mp4.string() + " at " + std::to_string(kVideoFps) + " fps, " +
                    std::to_string(width) + "x" + std::to_string(height));
    }

    void want_video_frame() noexcept { video_pending_ = true; }
    void want_poster(fs::path path) {
        poster_ = std::move(path);
        clean_ = false;
    }
    // A still for the user guide: the next captured frame, drawn without the caption and the card, and an anomaly if
    // it still had one.
    void want_still(fs::path path) {
        poster_ = std::move(path);
        clean_ = true;
    }
    [[nodiscard]] bool wants_clean() const noexcept { return clean_ && !poster_.empty(); }
    // The next captured frame, kept for a step to judge (rows bottom-up).
    void want_grab() noexcept {
        grab_pending_ = true;
        grab_.clear();  // a frame that is not captured leaves nothing, never the last one
        grab_w_ = grab_h_ = 0;
    }
    [[nodiscard]] const std::vector<uint8_t>& grabbed() const noexcept { return grab_; }
    [[nodiscard]] uint32_t grabbed_width() const noexcept { return grab_w_; }
    [[nodiscard]] uint32_t grabbed_height() const noexcept { return grab_h_; }
    [[nodiscard]] bool wants_capture() const noexcept { return video_pending_ || !poster_.empty() || grab_pending_; }

    // The window's frame tap: rows bottom-up, as GL reads them.
    void on_frame(const uint8_t* rgba, uint32_t w, uint32_t h, bool had_text) {
        if (grab_pending_) {
            grab_.assign(rgba, rgba + static_cast<std::size_t>(w) * h * 4u);
            grab_w_ = w;
            grab_h_ = h;
            grab_pending_ = false;
        }
        if (!poster_.empty()) {
            if (!png::write_file(poster_, png::encode_rgba(rgba, w, h, /*bottom_up=*/true))) {
                smoke_.anomaly("recording/poster", "could not write " + poster_.string());
            } else {
                smoke_.note("poster " + poster_.string());
            }
            if (clean_ && had_text) {
                smoke_.anomaly("recording/still-not-clean",
                               poster_.filename().string() + " has the tour's caption or a title card on it");
            }
            poster_.clear();
            clean_ = false;
        }
        if (!video_pending_) {
            return;
        }
        video_pending_ = false;
        if (w != width_ || h != height_) {
            if (!size_reported_) {
                smoke_.anomaly("recording/size-changed", "the window became " + std::to_string(w) + "x" +
                                                             std::to_string(h) + "; frames of another size are "
                                                             "left out of the video");
                size_reported_ = true;
            }
            return;
        }
        if (pipe_ != nullptr) {
            const std::size_t n = static_cast<std::size_t>(w) * h * 4u;
            if (std::fwrite(rgba, 1, n, pipe_) != n && !write_failed_) {
                smoke_.anomaly("recording/ffmpeg-write", "a frame did not reach ffmpeg; tour.mp4 is incomplete");
                write_failed_ = true;
            }
        } else if (video_frames_ % kFallbackEvery == 0) {
            if (stills_ < kMaxStills) {
                const fs::path still = out_ / still_name(stills_++);
                if (!png::write_file(still, png::encode_rgba(rgba, w, h, true))) {
                    smoke_.anomaly("recording/still", "could not write " + still.string());
                }
            } else if (!stills_capped_) {
                smoke_.note("stills stop at " + std::to_string(kMaxStills) + ", the names a run owns");
                stills_capped_ = true;
            }
        }
        ++video_frames_;
    }

    // Closes ffmpeg and reports how it ended. Safe to call twice.
    void finish() {
        if (pipe_ == nullptr) {
            return;
        }
        const int status = SPADE_PCLOSE(pipe_);
        pipe_ = nullptr;
        if (status != 0) {
            smoke_.anomaly("recording/ffmpeg-exit",
                           "ffmpeg exited with status " + std::to_string(status) + "; tour.mp4 may be unplayable");
        } else {
            mp4_written_ = true;
        }
    }

    [[nodiscard]] bool mp4_written() const noexcept { return mp4_written_; }
    [[nodiscard]] bool piped() const noexcept { return piped_; }
    [[nodiscard]] uint64_t video_frames() const noexcept { return video_frames_; }

  private:
    fs::path out_;
    Smoke& smoke_;
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    std::FILE* pipe_ = nullptr;
    bool video_pending_ = false;
    fs::path poster_;
    bool clean_ = false;  // poster_ is a still for the guide: no caption, no card
    bool grab_pending_ = false;
    std::vector<uint8_t> grab_;
    uint32_t grab_w_ = 0;
    uint32_t grab_h_ = 0;
    uint64_t video_frames_ = 0;
    uint32_t stills_ = 0;
    bool stills_capped_ = false;
    bool piped_ = false;
    bool size_reported_ = false;
    bool write_failed_ = false;
    bool mp4_written_ = false;
};

// ---------------------------------------------------------------------------
// The tour's frame pump and its step runner.
// ---------------------------------------------------------------------------
using InputFn = std::function<FrameInput(int frame)>;
using DrawFn = std::function<Result<void>(const FrameInput&)>;

class Tour {
  public:
    Tour(const TourOptions& options, GlTargetSink& sink, Smoke& smoke, Recorder& recorder)
        : options_(options), sink_(sink), smoke_(smoke), rec_(recorder) {
        std::vector<std::string> all_steps;
        for (const StepName& st : kSteps) all_steps.push_back(std::string(st.main) + "." + std::string(st.sub));
        run_steps_ = steps_to_run(options.only, all_steps);  // --only: the steps this run runs
        for (const Injection& inj : options.injections) {
            if (inj.kind == Injection::Kind::skip) {
                skip_.push_back(inj.target);
            }
        }
    }

    // Runs one declared step around `body`, unless the run has stopped or an
    // injection skips it. A skipped step never begins, so the ledger fails it.
    void step(std::string_view main, std::string_view sub, const std::function<void()>& body) {
        const std::string name = std::string(main) + "." + std::string(sub);
        if (stopped_) {
            return;
        }
        if (std::find(run_steps_.begin(), run_steps_.end(), name) == run_steps_.end()) {
            return;  // --only: not part of this run, and not declared for it either
        }
        if (std::find(skip_.begin(), skip_.end(), name) != skip_.end()) {
            smoke_.note("skipped by --inject: " + name);
            return;
        }
        ++index_;
        smoke_.begin(name);
        sink_.set_caption(std::string(main) + "  -  " + std::string(sub) + "    (" + std::to_string(index_) + "/" +
                          std::to_string(run_steps_.size()) + ")");
        body();
        watch_screen(name);
        if (!stopped_) {
            smoke_.done();
        }
    }

    // Renders `frames` frames through `draw`, feeding it `input(i)`. The OS
    // events are still pumped every frame so the window stays responsive, but
    // the script drives, not the mouse. False when the window was closed or a
    // frame failed; the tour then stops and the ledger reports what never ran.
    bool pump(int frames, const InputFn& input, const DrawFn& draw) {
        if (!input) {
            frames *= kIdlePace;
        }
        for (int i = 0; i < frames && !stopped_; ++i) {
            const FrameInput real = sink_.poll();
            if (real.want_close) {
                smoke_.anomaly("harness/window-closed", "the window was closed during " +
                                                            (smoke_.current_step().empty() ? std::string("the tour")
                                                                                           : smoke_.current_step()));
                stopped_ = true;
                break;
            }
            const FrameInput in = input ? input(i) : FrameInput{};
            if (frame_ % kVideoEvery == 0) {
                rec_.want_video_frame();
            }
            if (rec_.wants_capture()) {
                sink_.capture_next_present(rec_.wants_clean());
            }
            if (const Result<void> drew = draw(in); !drew) {
                smoke_.anomaly("harness/frame-failed", drew.error().context);
                stopped_ = true;
                break;
            }
            ++frame_;
        }
        return !stopped_;
    }

    // The next captured frame becomes this main function's poster.
    void poster(std::string_view main) {
        const auto it = std::find(kMains.begin(), kMains.end(), main);
        if (it == kMains.end()) {
            smoke_.anomaly("harness/poster-undeclared", main);
            return;
        }
        rec_.want_poster(options_.out_dir /
                         poster_name(static_cast<uint32_t>(std::distance(kMains.begin(), it)) + 1u, main));
    }

    // An extra still beside the posters, <out>/<name>.png: the next captured
    // frame. The editor's panels each get one for the user to review (§13).
    void snapshot(std::string_view name) {
        if (std::find(kSnapshots.begin(), kSnapshots.end(), name) == kSnapshots.end()) {
            smoke_.anomaly("harness/snapshot-undeclared", name);
            return;
        }
        watch_screen("still " + std::string(name));
        rec_.want_still(options_.out_dir / (std::string(name) + ".png"));
    }
    // The texts the editor draws, read by the harness at the end of every step and before every still (PathWatch): a feature video carries no path on
    // this machine. Set while an editor session lives, empty otherwise.
    void set_screen_texts(std::function<std::vector<ScreenText>()> texts) { screen_texts_ = std::move(texts); }
    [[nodiscard]] const PathWatch& path_watch() const noexcept { return watch_; }
    [[nodiscard]] const fs::path& out_dir() const noexcept { return options_.out_dir; }

    [[nodiscard]] bool stopped() const noexcept { return stopped_; }
    [[nodiscard]] uint64_t frames() const noexcept { return frame_; }
    [[nodiscard]] Smoke& smoke() noexcept { return smoke_; }
    [[nodiscard]] GlTargetSink& sink() noexcept { return sink_; }
    [[nodiscard]] Recorder& recorder() noexcept { return rec_; }

  private:
    // One read of the screen texts; each path found is a failed check naming the step and the field, never the text.
    void watch_screen(std::string_view where) {
        if (!screen_texts_) return;
        const std::vector<ScreenText> texts = screen_texts_();
        const std::size_t before = watch_.offences().size();
        watch_.read(where, texts);
        for (std::size_t i = before; i < watch_.offences().size(); ++i) {
            (void)smoke_.check(false, "path-on-screen", watch_.offences()[i]);
        }
    }

    const TourOptions& options_;
    GlTargetSink& sink_;
    Smoke& smoke_;
    Recorder& rec_;
    std::vector<std::string> skip_;
    std::vector<std::string> run_steps_;
    PathWatch watch_;
    std::function<std::vector<ScreenText>()> screen_texts_;
    bool stopped_ = false;
    uint64_t frame_ = 0;
    uint32_t index_ = 0;
};

// A frame with nothing behind the overlay: the title cards.
[[nodiscard]] DrawFn blank_frame(GlTargetSink& sink) {
    return [&sink](const FrameInput&) -> Result<void> {
        sink.begin_gpu_frame();
        sink.present_overlay(0.0f, 0.0f);
        return {};
    };
}

// ---------------------------------------------------------------------------
// MAIN FUNCTION 1: THE DRONE SIM BOX.
// ---------------------------------------------------------------------------
void drone_box(Tour& t, DroneSession& d) {
    Smoke& s = t.smoke();
    const DrawFn draw = [&d](const FrameInput& in) { return d.frame(in, kDt); };
    const auto hold = [](FrameInput in) { return [in](int) { return in; }; };
    const auto idle = InputFn{};

    // OPEN: the stand's readouts are live and the view sits beside the panel; then F1's own path (poll() calls
    // toggle_help() on the key's press): the checks read whether the presented frames drew the HUD's stats line, not
    // the flag (the key legend is a folded section, §13). The guide's still is the HUD drawn again.
    t.step("drone_box", "open", [&] {
        t.pump(45, idle, draw);
        s.check(d.gpu_active(), "gpu-path", d.panel().render_path);
        s.check(d.panel().readouts.tick > 0u, "stepping", "tick " + std::to_string(d.panel().readouts.tick));
        s.check(mean_rotor_omega(d.panel().readouts) > 0.0f, "rotors-turn",
                "mean rotor speed " + fmt(mean_rotor_omega(d.panel().readouts)) + " rad/s");
        // §13: the scene renders only beside the Drone panel, not under it.
        const ViewportRect v = t.sink().viewport();
        const uint32_t whole = t.sink().framebuffer_width();
        s.check(v.x + v.width < whole && !v.empty(), "view-beside-panel",
                "view " + std::to_string(v.width) + "x" + std::to_string(v.height) + " of " + std::to_string(whole));
        const auto drawn = [&t] { return std::string(t.sink().help_drawn() ? "drawn" : "not drawn"); };
        const bool before = t.sink().help_drawn();
        t.sink().toggle_help();
        t.pump(30, idle, draw);
        s.check(before && !t.sink().help_drawn(), "hidden",
                "HUD stats line " + std::string(before ? "drawn" : "not drawn") + " -> " + drawn());
        t.sink().toggle_help();
        t.snapshot("drone_box_hud");  // the HUD drawn again, the backend named on it
        t.pump(30, idle, draw);
        s.check(t.sink().help_drawn(), "shown", "HUD stats line " + drawn());
    });

    // ATTITUDE AND THROTTLE: the stand follows the keys' targets (pitch, roll), and the rotors speed up with the throttle.
    t.step("drone_box", "attitude", [&] {
        const auto attitude = [&d] { return attitude_from_quat(d.panel().readouts.orientation); };
        FrameInput nose;
        nose.attitude_pitch = 1.0f;
        t.pump(20, hold(nose), draw);
        t.pump(40, idle, draw);
        const float target_pitch = d.drone().target.pitch;
        const float pitch = attitude().pitch;
        s.check(target_pitch > 0.3f && pitch * target_pitch > 0.0f && std::abs(pitch) > 0.5f * std::abs(target_pitch),
                "pitch-follows", "target " + fmt(target_pitch) + ", actual " + fmt(pitch));

        FrameInput roll;
        roll.attitude_roll = 1.0f;
        t.pump(20, hold(roll), draw);
        t.pump(40, idle, draw);
        const float target_roll = d.drone().target.roll;
        const float actual_roll = attitude().roll;
        s.check(target_roll > 0.3f && actual_roll * target_roll > 0.0f &&
                    std::abs(actual_roll) > 0.5f * std::abs(target_roll),
                "roll-follows", "target " + fmt(target_roll) + ", actual " + fmt(actual_roll));

        const float omega0 = mean_rotor_omega(d.panel().readouts);
        d.panel().edited.throttle = 1.4f;
        t.pump(60, idle, draw);
        t.poster("drone_box");
        const float omega1 = mean_rotor_omega(d.panel().readouts);
        s.check(omega1 > omega0 * 1.1f, "rotors-speed-up",
                "mean rotor speed " + fmt(omega0) + " -> " + fmt(omega1) + " rad/s");
        d.panel().edited.throttle = 1.0f;
        t.pump(20, idle, draw);
    });

    // The stand on Vulkan beside the live GL window and back (Core's translation lock, L34): the panel's rebuild
    // carries the attitude, and the lock holds pos and vel bitwise. The tour edits the panel's value directly, as the
    // throttle step does, so it does not wait for the Advanced section's backend combo. On a box with no Vulkan
    // device the refusal is the check, and a card says why; the stand stays on the CPU and the tour goes on.
    t.step("drone_box", "backend", [&] {
        for (const bool vulkan : {true, false}) {
            const std::string name = vulkan ? "vulkan" : "cpu";
            const BackendSwitch sw = switch_backend(d.drone(), d.panel(), vulkan);
            if (vulkan && !sw.rebuilt) {
                s.check(!sw.status.empty() && !sw.vulkan, "vulkan-refused-with-reason", sw.status);
                t.sink().set_card("Drone stand, Vulkan\n" + wrap_card_line(sw.status, 70));
                t.pump(kChapterCardFrames, idle, draw);
                t.sink().set_card({});
                return;
            }
            s.check(sw.rebuilt && sw.status.empty() && sw.vulkan == vulkan, "switched-to-" + name,
                    "rebuilt " + std::string(sw.rebuilt ? "yes" : "no") + ", panel status '" + sw.status + "'");
            s.check(sw.attitude_shift_rad <= 1e-6f && sw.rates_carried, "attitude-carried-to-" + name,
                    "shift " + std::format("{:.2e}", sw.attitude_shift_rad) + " rad, rates " +
                        (sw.rates_carried ? "bitwise equal" : "changed"));
            t.pump(30, idle, draw);
            s.check(d.drone().readouts().tick > 0u, "stepping-on-" + name,
                    "tick " + std::to_string(d.drone().readouts().tick));
            s.check(stand_held(d.drone()), "held-on-" + name, "pos and vel bitwise zero");
        }
    });
}

// ---------------------------------------------------------------------------
// MAIN FUNCTION 2: THE AIRFLOW (the storyboard's chapter 2). The library's
// reference quad (N4) flown live at 32^3 through LiveRun under the showcase
// program, its vortex cores, streamlines and a speed slice drawn over it each
// frame (AirflowSession; airflow_live.hpp decides). Test/Docs' live floor,
// downwash-present, judges the hover segment on screen.
// ---------------------------------------------------------------------------
void airflow_chapter(Tour& t, const fs::path& assets, const DrawFn& blank) {
    Smoke& s = t.smoke();
    t.step("airflow", "live", [&] {
        Result<std::unique_ptr<AirflowSession>> made = AirflowSession::create(airflow::chapter_model_file(assets));
        if (!s.check(made.has_value(), "starts", made ? (*made)->run().run_label() : made.error().context)) return;
        AirflowSession& a = **made;
        a.attach(t.sink());

        // What stands in for what, before the run: the rotors are actuator
        // discs, the parts are drawn but not in the air.
        t.sink().set_card("Airflow, live\n" + wrap_card_line(a.run().run_label(), 70) +
                          "\nthe rotors act on the air as discs; the drone's parts are drawn, not simulated"
                          "\nshown at 1/" +
                          std::to_string(static_cast<int>(1.0f / airflow::kPlayback + 0.5f)) + " speed");
        t.pump(45, {}, blank);
        t.sink().set_card({});

        uint32_t refused = 0;
        std::string first_refusal;
        bool poster_asked = false;
        const DrawFn draw = [&](const FrameInput& in) -> Result<void> {
            if (Result<void> f = a.frame(in, kDt); !f) return f;
            if (!a.view_refusal().empty()) {
                if (refused++ == 0) first_refusal = a.view_refusal();
            }
            return {};
        };
        // The poster near the hover's end, the wake developed.
        const double armed = airflow::armed_at(a.quad().program).value_or(0.0);
        while (!a.finished() && !t.stopped()) {
            if (!poster_asked && a.run().state().t_s >= armed + 0.9) {
                t.poster("airflow");
                poster_asked = true;
            }
            t.pump(1, {}, draw);
        }
        if (t.stopped()) return;
        s.check(a.finished(), "ran", a.run().run_line());
        s.check(refused == 0, "views-drawn",
                refused == 0 ? std::to_string(a.legends().size()) + " legends on the last frame"
                             : std::to_string(refused) + " frames drawn shaded: " + first_refusal);

        // Test/Docs' live floor over the frames whose controls are the hover's.
        end_goal::DownwashCase c;
        c.density = a.quad().resolved.spec.fluid.density;
        c.mass = a.quad().run_model.body.mass;
        const end_goal::Verdict verdict = end_goal::downwash(a.downwash_frames(), c, end_goal::kDownwashPresent);
        s.check(verdict.ok, "downwash-present", verdict.detail);
        t.pump(30, {}, draw);  // the last frame held, under the verdict

        // Then the wake's slice on its own, faced.
        a.show_slice();
        const uint32_t before = refused;
        t.pump(60, {}, draw);
        s.check(refused == before, "slice-drawn",
                refused == before ? "speed through the farthest hubs, " + std::to_string(a.legends().size()) + " legend"
                                  : "drawn shaded: " + a.view_refusal());
    });
}

// Vsync on for a scope. The tour runs without it (a fixed step per frame, however fast the frames come), but Run air's
// fluid steps on a worker thread in wall time, so a step that waits for its frames and then shows the air moving
// needs the frames to come at the display's pace: without it the same number of frames would pass in a fraction of
// the wall time and the video would show the air barely started.
class WaitsForAWorker {
public:
    explicit WaitsForAWorker(GlTargetSink& sink) : sink_(sink) { sink_.set_vsync(true); }
    ~WaitsForAWorker() { sink_.set_vsync(false); }
    WaitsForAWorker(const WaitsForAWorker&) = delete;
    WaitsForAWorker& operator=(const WaitsForAWorker&) = delete;

private:
    GlTargetSink& sink_;
};

// ---------------------------------------------------------------------------
// MAIN FUNCTION 3: THE EDITOR (editor plan Task 10). The editor's window on the
// hover scene: the default layout, a vehicle selected, a box placed from the
// library, the world's settings, and a run. The stills are §13's review set.
// Edits stay in memory: nothing is saved into assets/.
// ---------------------------------------------------------------------------
void editor_tour(Tour& t, const fs::path& assets) {
    Smoke& s = t.smoke();
    std::unique_ptr<EditorSession> session;
    t.set_screen_texts([&session]() -> std::vector<ScreenText> {
        if (!session) return {};
        const editor::EditorPanels& p = session->workspace().panels();
        return editor::drawn_texts(p);
    });
    // The lambda above reads `session`, which ends with this function: the harness must not call it afterwards.
    struct ClearScreenTexts {
        Tour& tour;
        ~ClearScreenTexts() { tour.set_screen_texts(nullptr); }
    } clear_screen_texts{t};
    const DrawFn draw = [&session, &t](const FrameInput& in) { return session->frame(in, t.sink().delta_seconds()); };
    const auto idle = InputFn{};
    const auto open = [&]() -> bool { return s.check(session != nullptr, "open", "the editor is open"); };
    // The selection's wire box the last frame drew (BLD-308): its width on the screen in pixels, or nothing when it is not the 12 edges
    // of one box in the selection colour.
    const auto box_width = [&]() -> std::optional<float> {
        const std::vector<editor::GizmoLine>& lines = session->last_view().selection_box;
        if (lines.size() != 12u) return std::nullopt;
        float lo = lines[0].a.x;
        float hi = lo;
        for (const editor::GizmoLine& l : lines) {
            if (l.axis != editor::kSelectionLine) return std::nullopt;
            lo = std::min({lo, l.a.x, l.b.x});
            hi = std::max({hi, l.a.x, l.b.x});
        }
        return hi - lo;
    };
    const auto w = [&]() -> editor::EditorWorkspace& { return session->workspace(); };
    const auto scene_now = [&]() -> const scene::SceneDesc& { return session->workspace().documents().scene.desc(); };
    const auto text_of = [](const scene::SceneDesc& d) {
        const Result<std::string> t = scene::scene_to_yaml(d);
        return t ? *t : std::string("<refused: ") + t.error().context + ">";
    };
    // The panels' queue is applied by the session's next frame, as a click would be.
    const auto then = [&](int frames) { t.pump(frames, idle, draw); };
    const auto command = [&](editor::Command c) {
        w().panels().commands.push_back(c);
        then(5);
    };
    // A click in the view along the ray from the camera's eye to `at`.
    const auto click_towards = [&](glm::vec3 at) {
        const glm::vec3 eye = session->camera().to_render_camera().position;
        w().click(eye, at - eye);
    };
    const auto arm = [&](std::string_view item) {
        for (std::size_t i = 0; i < w().panels().library.size(); ++i) {
            if (w().panels().library[i].name == item) w().panels().armed = i;
        }
    };
    const auto model_of = [&](std::string_view vehicle) -> const vehicles::ModelType* {
        const scene::SceneVehicle* v = editor::EditorWorkspace::find_vehicle(scene_now(), vehicle);
        if (v == nullptr) return nullptr;
        for (const vehicles::ModelType& m : scene_now().models) {
            if (m.name == v->model) return &m;
        }
        return nullptr;
    };
    // THE WORK COPY. Saving writes the world's own file, so the editor works on
    // a copy of assets/scenes and assets/worlds in the run's folder, never on
    // assets/; the copy is removed when the section ends.
    const fs::path work = t.out_dir() / "editor_work";
    std::string drone;

    t.step("editor", "open", [&] {
        std::error_code ec;
        fs::remove_all(work, ec);
        for (const char* dir : {"scenes", "worlds"}) {
            fs::create_directories(work / dir, ec);
            for (fs::directory_iterator it(assets / dir, ec), end; !ec && it != end; it.increment(ec)) {
                if (it->is_regular_file()) {
                    fs::copy_file(it->path(), work / dir / it->path().filename(), fs::copy_options::overwrite_existing,
                                  ec);
                }
            }
        }
        // The library too: the workspace reads it beside the scenes (INT-14).
        if (!ec) {
            fs::copy(assets / "library", work / "library",
                     fs::copy_options::recursive | fs::copy_options::overwrite_existing, ec);
        }
        if (!s.check(!ec, "work-copy", ec ? ec.message() : "assets/scenes, assets/worlds and assets/library copied")) {
            return;
        }
        const fs::path file = work / "scenes" / "hover.scene.yaml";
        Result<editor::OpenedScene> opened = editor::open_scene(file);
        if (!s.check(opened.has_value(), "opens", opened ? file.filename().string() : opened.error().context)) return;
        Result<std::unique_ptr<EditorSession>> made = EditorSession::create(std::move(*opened));
        if (!s.check(made.has_value(), "composes", made ? "hover" : made.error().context)) return;
        session = std::move(*made);
        session->attach(t.sink());
        // THE KEYS FOLLOW THE KEYMAP as the real editor starts (BLD-312): the DEFAULT beside the program, never the developer's own file, so a
        // tour is the same on every machine. A missing default is this failed check naming the file: the run goes red and exits non-zero. The
        // tour never opens a message box (only the interactive editor's own start-up does), because nobody is there to press OK.
        Result<keys::Loaded> keymap = keys::load_keymap_files(app::default_keymap_file(app::executable_dir()), {});
        if (!s.check(keymap.has_value(), "keymap",
                     keymap ? std::string("default.keymap.json, beside the program") : keymap.error().context)) {
            return;
        }
        session->set_keymap(std::move(*keymap));
        drone = scene_now().vehicles.at(0).name;
        then(60);
        s.check(session->gpu_active(), "gpu-path", session->gpu_active() ? "GPU (OpenGL)" : "CPU raster");
        // §13's default layout: the toolbar above, the hierarchy and the
        // inspector at the sides, the library below, and the scene between.
        const ViewportRect v = t.sink().viewport();
        const uint32_t fw = t.sink().framebuffer_width();
        const uint32_t fh = t.sink().framebuffer_height();
        s.check(v.x > 0u && v.y > 0u && v.x + v.width < fw && v.y + v.height < fh && !v.empty(),
                "view-between-panels",
                "view " + std::to_string(v.width) + "x" + std::to_string(v.height) + " at (" + std::to_string(v.x) +
                    ", " + std::to_string(v.y) + ") of " + std::to_string(fw) + "x" + std::to_string(fh));
        t.poster("editor");
        then(30);
    });

    t.step("editor", "picker", [&] {
        if (!open()) return;
        const std::size_t n = w().panels().sources.size();
        s.check(n > 1u, "lists-scenes", std::to_string(n) + " scenes in the File menu");
        w().panels().file_menu = true;
        then(40);
        t.snapshot("editor_picker");
        then(20);
        w().panels().file_menu = false;
        then(10);
    });

    t.step("editor", "select", [&] {
        if (!open()) return;
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        click_towards(at);
        s.check(w().panels().selection == editor::Selection{editor::Selection::Kind::object, drone}, "selects-vehicle",
                "selected '" + w().panels().selection.name + "'");
        // F frames it ("Frame selected"), from wherever the camera was.
        session->camera().target = glm::vec3(0.0f);
        session->camera().distance = 12.0f;
        then(20);
        t.pump(1, [](int) { FrameInput in; in.frame_pressed = true; return in; }, draw);
        const float off = glm::length(session->camera().target - at);
        s.check(off < 1e-4f && session->camera().distance < 2.0f, "frames-selection",
                "camera " + fmt(off) + " m off the drone, " + fmt(session->camera().distance) + " m away");
        then(30);
        t.snapshot("editor_vehicle");
        then(30);
        session->camera().distance = 5.0f;  // back out, so the boxes placed next are in view
    });

    t.step("editor", "place", [&] {
        if (!open()) return;
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        arm("Box");
        click_towards(glm::vec3(at.x + 1.0f, 0.0f, at.z));
        arm("Box");
        click_towards(glm::vec3(at.x - 1.0f, 0.0f, at.z));
        std::string names;
        for (const scene::SceneAsset& a : scene_now().assets) names += (names.empty() ? "" : ", ") + a.name;
        s.check(scene_now().assets.size() == 2u && scene_now().assets[0].name != scene_now().assets[1].name,
                "unique-names", names);
        then(30);
        t.snapshot("editor_place");
        then(20);
    });

    // The gizmo: the box's x arm dragged as a hand drags it (over the arm,
    // press, move, release), one undo step.
    t.step("editor", "move", [&] {
        if (!open()) return;
        // A short run (--only) has not run editor.place: the step places its own box and takes it back, so it never passes on nothing.
        const bool placed_here = scene_now().assets.empty();
        if (placed_here) {
            const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
            arm("Box");
            click_towards(glm::vec3(at.x + 1.0f, 0.0f, at.z));
            w().panels().armed.reset();
        }
        if (!s.check(!scene_now().assets.empty(), "has-asset", placed_here ? w().panels().status : "the scene has a box")) return;
        const scene::SceneAsset box = scene_now().assets[0];
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, box.name};
        w().panels().tool = editor::GizmoTool::move;
        then(10);
        const std::optional<float> shown_width = box_width();
        s.check(shown_width.has_value() && *shown_width > 4.0f, "selection-box",
                shown_width ? "the selection's wire box is drawn, " + fmt(*shown_width) + " px wide" : "no 12-edge box in the selection colour");
        const ViewportRect v = t.sink().viewport();
        const render::Camera cam = session->camera().to_render_camera();
        const glm::vec3 x(1.0f, 0.0f, 0.0f);
        const float arm = editor::gizmo_size(cam, box.pose.position);
        const std::optional<glm::vec2> from = editor::project(cam, box.pose.position + 0.6f * arm * x, v.width, v.height);
        const std::optional<glm::vec2> to =
            editor::project(cam, box.pose.position + (0.6f * arm + 1.0f) * x, v.width, v.height);
        if (!s.check(from.has_value() && to.has_value(), "handle-in-view", "the x arm and 1 m past it are in view")) {
            if (placed_here) command(editor::Command::undo);  // the box placed for this step goes
            return;
        }
        const auto mouse = [](glm::vec2 at, bool click, bool down, bool release) {
            return [=](int) {
                FrameInput in;
                in.mouse_x = at.x;
                in.mouse_y = at.y;
                in.left_click = click;
                in.left_down = down;
                in.left_release = release;
                return in;
            };
        };
        t.pump(5, mouse(*from, false, false, false), draw);  // over the arm: it lights
        t.pump(1, mouse(*from, true, true, false), draw);    // press
        constexpr int kSteps = 30;
        for (int i = 1; i <= kSteps; ++i) {
            const float f = static_cast<float>(i) / static_cast<float>(kSteps);
            t.pump(1, mouse(*from + (*to - *from) * f, false, true, false), draw);
            if (i == kSteps / 2) t.snapshot("editor_gizmo");
        }
        t.pump(1, mouse(*to, false, false, true), draw);  // release
        const scene::SceneAsset* now = editor::EditorWorkspace::find_asset(scene_now(), box.name);
        const glm::vec3 d = now != nullptr ? now->pose.position - box.pose.position : glm::vec3(0.0f);
        s.check(now != nullptr && std::abs(d.x - 1.0f) < 0.05f && d.y == 0.0f && d.z == 0.0f, "drags-along-x",
                "moved " + fmt(d.x) + " m along x, " + fmt(d.y) + " in y, " + fmt(d.z) + " in z");
        command(editor::Command::undo);
        const scene::SceneAsset* back = editor::EditorWorkspace::find_asset(scene_now(), box.name);
        s.check(back != nullptr && back->pose.position == box.pose.position, "one-undo",
                "one undo puts the whole drag back");
        command(editor::Command::redo);
        if (placed_here) {
            // The drag and then the box placed for this step go, so a short run leaves the scene as it found it.
            command(editor::Command::undo);
            command(editor::Command::undo);
            s.check(scene_now().assets.empty(), "box-removed", std::to_string(scene_now().assets.size()) + " assets");
        }
        then(20);
    });

    // The scale tool (BLD-304): the box's x arm dragged out to twice the distance it was pressed at doubles the box's scale and moves and
    // turns nothing, in one undo step.
    t.step("editor", "scale", [&] {
        if (!open()) return;
        // A short run (--only) has not run editor.place: the step places its own box and takes it back, so it never passes on nothing.
        const bool placed_here = scene_now().assets.empty();
        if (placed_here) {
            const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
            arm("Box");
            click_towards(glm::vec3(at.x + 1.0f, 0.0f, at.z));
            w().panels().armed.reset();
        }
        if (!s.check(!scene_now().assets.empty(), "has-asset", placed_here ? w().panels().status : "the scene has a box")) return;
        const auto leave = [&] {
            w().panels().tool = editor::GizmoTool::move;
            if (placed_here) command(editor::Command::undo);
        };
        const scene::SceneAsset box = scene_now().assets[0];
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, box.name};
        w().panels().tool = editor::GizmoTool::scale;
        then(10);
        const std::optional<float> width_before = box_width();
        const ViewportRect v = t.sink().viewport();
        const render::Camera cam = session->camera().to_render_camera();
        const glm::vec3 x(1.0f, 0.0f, 0.0f);
        const float arm = editor::gizmo_size(cam, box.pose.position);
        const std::optional<glm::vec2> from = editor::project(cam, box.pose.position + 0.5f * arm * x, v.width, v.height);
        const std::optional<glm::vec2> to = editor::project(cam, box.pose.position + 1.0f * arm * x, v.width, v.height);
        if (!s.check(from.has_value() && to.has_value(), "handle-in-view", "the x arm at half and at its end is in view")) {
            leave();
            return;
        }
        const auto mouse = [](glm::vec2 at, bool click, bool down, bool release) {
            return [=](int) {
                FrameInput in;
                in.mouse_x = at.x;
                in.mouse_y = at.y;
                in.left_click = click;
                in.left_down = down;
                in.left_release = release;
                return in;
            };
        };
        t.pump(5, mouse(*from, false, false, false), draw);  // over the arm: it lights
        t.pump(1, mouse(*from, true, true, false), draw);    // press
        constexpr int kSteps = 30;
        for (int i = 1; i <= kSteps; ++i) {
            const float f = static_cast<float>(i) / static_cast<float>(kSteps);
            t.pump(1, mouse(*from + (*to - *from) * f, false, true, false), draw);
        }
        t.pump(1, mouse(*to, false, false, true), draw);  // release
        then(3);  // the frame that draws the scaled asset and its box
        const std::optional<float> width_after = box_width();
        s.check(width_before.has_value() && width_after.has_value() && *width_after > 1.5f * *width_before, "box-follows-scale",
                width_before && width_after ? "the wire box " + fmt(*width_before) + " -> " + fmt(*width_after) + " px wide at twice the scale"
                                            : "no 12-edge box in the selection colour");
        const scene::SceneAsset* now = editor::EditorWorkspace::find_asset(scene_now(), box.name);
        s.check(now != nullptr && std::abs(now->pose.scale - 2.0f * box.pose.scale) < 0.05f * box.pose.scale &&
                    now->pose.position == box.pose.position && now->pose.rotation == box.pose.rotation,
                "scales-twice-in-place",
                "scale " + fmt(box.pose.scale) + " -> " + fmt(now != nullptr ? now->pose.scale : 0.0f) + ", position and rotation " +
                    std::string(now != nullptr && now->pose.position == box.pose.position && now->pose.rotation == box.pose.rotation
                                    ? "unchanged"
                                    : "CHANGED"));
        command(editor::Command::undo);
        const scene::SceneAsset* back = editor::EditorWorkspace::find_asset(scene_now(), box.name);
        s.check(back != nullptr && back->pose.scale == box.pose.scale, "one-undo", "one undo puts the whole drag back");
        leave();
        then(10);
    });

    // A parameter edit reaches its vehicle alone (copy on edit, Task 3).
    t.step("editor", "inspect", [&] {
        if (!open()) return;
        w().panels().pending.push_back(editor::DuplicateObject{drone});
        then(5);
        const std::string twin = scene_now().vehicles.back().name;
        const vehicles::ModelType* mine = model_of(drone);
        if (!s.check(mine != nullptr && twin != drone, "duplicated", "'" + twin + "'")) return;
        const float before = mine->rotors.at(0).radius;
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, drone};
        w().panels().pending.push_back(
            editor::SetModelParam{drone, vehicles::ModelIssue::Element::rotor, 0, "radius", before + 0.02f});
        then(5);
        const vehicles::ModelType* edited = model_of(drone);
        const vehicles::ModelType* other = model_of(twin);
        s.check(edited != nullptr && std::abs(edited->rotors.at(0).radius - (before + 0.02f)) < 1e-6f, "edited",
                "rotor 0 radius " + fmt(before) + " -> " + fmt(edited != nullptr ? edited->rotors.at(0).radius : 0.0f));
        s.check(other != nullptr && other->rotors.at(0).radius == before, "other-unchanged",
                "'" + twin + "' keeps " + fmt(other != nullptr ? other->rotors.at(0).radius : 0.0f));
        then(30);
        t.snapshot("editor_inspect");
        then(20);
    });

    t.step("editor", "undo", [&] {
        if (!open()) return;
        const std::string before = text_of(scene_now());
        command(editor::Command::undo);
        const bool changed = text_of(scene_now()) != before;
        t.snapshot("editor_undo");  // undone: Redo is on the bar
        then(2);
        command(editor::Command::redo);
        s.check(changed && text_of(scene_now()) == before, "bytes-equal",
                changed ? "undo changed it; redo restored every byte" : "undo changed nothing");
        then(18);
    });

    // An edit while running rebuilds the run, carrying each vehicle's state.
    t.step("editor", "run", [&] {
        if (!open()) return;
        w().panels().selection = editor::Selection{};
        command(editor::Command::run);
        then(90);
        const editor::EditorRun* run = w().run();
        if (!s.check(run != nullptr && run->tick() > 0u, "runs",
                     "tick " + std::to_string(run != nullptr ? run->tick() : 0u))) {
            return;
        }
        const uint64_t tick = run->tick();
        const glm::vec3 before = run->state_of(drone).value_or(FrameState{}).pos;
        // Queued, then applied as the session's next frame applies it, before it steps.
        SdfPose moved = scene_now().assets.at(0).pose;
        const glm::vec3 box_home = moved.position;  // where the box is taken back to when the run is over
        moved.position.x += 0.5f;
        w().panels().pending.push_back(editor::SetAssetPose{scene_now().assets.at(0).name, moved});
        w().apply_panels();
        run = w().run();
        const glm::vec3 after = run != nullptr ? run->state_of(drone).value_or(FrameState{}).pos : glm::vec3(0.0f);
        s.check(run != nullptr && run->tick() == tick && glm::length(after - before) < 1e-5f, "carries-pose",
                "tick " + std::to_string(tick) + ", drone moved " + fmt(glm::length(after - before)) + " m in the rebuild");
        then(60);
        t.snapshot("editor_running");
        then(20);
        command(editor::Command::stop);
        // The box was moved for the rebuild and is taken back: a step leaves no staging behind for a later one (editor.add_objects clicks past
        // the boxes, and a box moved into its ray is placed against, not under).
        command(editor::Command::undo);
        const scene::SceneAsset* home = scene_now().assets.empty() ? nullptr : &scene_now().assets.front();
        s.check(home != nullptr && home->pose.position == box_home, "box-back",
                home != nullptr ? "the box is at x " + fmt(home->pose.position.x) + ", where it was" : "no box");
    });

    // THE KEYS (BLD-312, BLD-310, BLD-406), through the real path: the window's key names resolved by the keymap. Tab switches the mode and
    // the toolbar's button says so; Play enters Scene and Stop gives back the mode and the camera; the throttle key raises the level at the
    // keymap's 0.6 a second of SIMULATED time and a paused run holds it; Delete removes the selection in World. The step proves the keymap,
    // the mode and the pilot path from the keyboard frame down: the keys are INJECTED into the frame by name, so the OS-to-frame poll
    // (gl_target_sink.cpp, the key table's GLFW codes) and the rule that a panel with the keyboard takes it are not run live here.
    t.step("editor", "keys", [&] {
        if (!open()) return;
        // The camera this step finds is the camera it leaves, on every way out: the step turns it for Play and Stop, and a later step (the
        // objects' clicks) must see the view it was staged for.
        struct RestoreCamera {
            OrbitCamera& cam;
            OrbitCamera found;
            ~RestoreCamera() { cam = found; }
        } restore_camera{session->camera(), session->camera()};
        // The names it injects are the table's: a rename there fails this step, not only the unit tests.
        for (const char* name : {"Tab", "W", "Delete"}) {
            const bool named = std::any_of(keys::kKeyTable.begin(), keys::kKeyTable.end(),
                                           [name](const keys::KeyCode& k) { return k.name == std::string_view(name); });
            if (!s.check(named, "key-named", std::string(name) + (named ? " is in the key table" : " is not in the key table"))) return;
        }
        const keys::EditorInput* input = session->input();
        if (!s.check(input != nullptr, "follows-keymap", "the editor started with the default keymap")) return;
        const auto frame_of = [](std::initializer_list<const char*> names, bool edge) {
            FrameInput in;
            for (const char* n : names) {
                in.keyboard.down.emplace_back(n);
                if (edge) in.keyboard.pressed.emplace_back(n);
            }
            return in;
        };
        // A key pressed this frame (the edge and the level), then a few frames with nothing held.
        const auto press = [&](const char* name) {
            const FrameInput in = frame_of({name}, true);
            t.pump(1, [in](int) { return in; }, draw);
            then(3);
        };
        // A key held for `n` frames.
        const auto hold = [&](const char* name, int n) {
            const FrameInput in = frame_of({name}, false);
            t.pump(n, [in](int) { return in; }, draw);
        };
        const auto mode_text = [&] { return std::string(keys::mode_name(input->mode())); };
        const auto button = [&] { return w().panels().drawn.mode_button; };
        const auto sim_s = [&] {
            const editor::EditorRun* run = w().run();
            return run != nullptr ? static_cast<double>(run->tick()) * static_cast<double>(kBuiltinStepNs) * 1e-9 : 0.0;
        };
        then(3);
        s.check(input->mode() == keys::InputMode::world && button() == "Mode: World", "starts-in-world",
                mode_text() + ", the button reads '" + button() + "'");

        // A drone with a propulsion chain to fly, placed as editor.fly places one (the scene's own has none); taken back at the end.
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        const std::size_t vehicles_before = scene_now().vehicles.size();
        arm("Phantom 3-class quad");
        click_towards(glm::vec3(at.x, 0.0f, at.z + 1.5f));
        w().panels().armed.reset();
        if (!s.check(scene_now().vehicles.size() == vehicles_before + 1, "placed", w().panels().status)) return;
        const std::string quad = scene_now().vehicles.back().name;

        press("Tab");
        s.check(input->mode() == keys::InputMode::scene && button() == "Mode: Scene", "tab-to-scene",
                mode_text() + ", the button reads '" + button() + "'");
        press("Tab");
        s.check(input->mode() == keys::InputMode::world && button() == "Mode: World", "tab-back",
                mode_text() + ", the button reads '" + button() + "'");

        // Play is Scene mode; Stop returns the mode and the camera pose from before it.
        OrbitCamera& camera = session->camera();
        camera.yaw = 0.35f;
        camera.pitch = 0.4f;
        camera.distance = 7.0f;
        camera.target = glm::vec3(0.5f, 0.2f, -0.3f);
        const OrbitCamera before = camera;
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, quad};
        command(editor::Command::run);
        then(10);
        if (!s.check(w().run() != nullptr && input->mode() == keys::InputMode::scene && button() == "Mode: Scene", "play-enters-scene",
                     "run " + std::string(w().run() != nullptr ? "going" : "absent") + ", " + mode_text() + ", the button reads '" +
                         button() + "'")) {
            command(editor::Command::stop);
            command(editor::Command::undo);  // the drone placed for this step goes, as the piloted branch below does
            return;
        }
        const editor::PilotPanel& pilot = w().panels().pilot;
        if (!s.check(pilot.vehicle == quad, "piloted", pilot.vehicle.empty() ? pilot.why_not : "flying " + pilot.vehicle)) {
            command(editor::Command::stop);
            command(editor::Command::undo);
            return;
        }

        // The throttle key, held in Scene: the level rises at the keymap's rate (0.6 a second) of simulated time, measured by the run's
        // ticks, not the wall clock. throttle_step clamps at 1, so the level must start low enough that the hold cannot reach it.
        constexpr double kHoldS = 0.8;
        const double rate = static_cast<double>(editing::keymap::kThrottleRatePerSecond);
        const float level0 = pilot.controls.throttle;
        if (!s.check(static_cast<double>(level0) + rate * kHoldS < 1.0, "throttle-start",
                     std::format("the level starts at {:.3f}; {:.1f} s at {:.1f} a second stays below 1", level0, kHoldS, rate))) {
            command(editor::Command::stop);
            command(editor::Command::undo);
            return;
        }
        const double t0 = sim_s();
        for (int i = 0; i < 4000 && sim_s() - t0 < kHoldS; ++i) hold("W", 1);
        const double simulated = sim_s() - t0;
        const float rose = pilot.controls.throttle - level0;
        s.check(simulated >= kHoldS && std::abs(static_cast<double>(rose) - rate * simulated) < 0.01, "throttle-rate",
                std::format("from {:.3f} the level rose {:.3f} in {:.3f} simulated s = {:.3f} a second (the keymap's rate is {:.1f})", level0,
                            rose, simulated, simulated > 0.0 ? static_cast<double>(rose) / simulated : 0.0, rate));

        // Paused, the same key changes nothing at all.
        command(editor::Command::pause);
        const float held_level = pilot.controls.throttle;
        hold("W", 30);
        s.check(pilot.controls.throttle == held_level, "paused-holds",
                std::format("the level stayed {:.3f} through 30 frames of the key", held_level));
        command(editor::Command::resume);

        // Stop: the mode and the camera pose from before Play, whatever Play and the flying did.
        camera.yaw = -1.1f;
        camera.distance = 3.0f;
        command(editor::Command::stop);
        then(3);
        s.check(input->mode() == keys::InputMode::world && camera.yaw == before.yaw && camera.pitch == before.pitch &&
                    camera.distance == before.distance && camera.target == before.target,
                "stop-restores", mode_text() + ", camera yaw " + std::to_string(camera.yaw) + " distance " + std::to_string(camera.distance));

        // Delete, in World, on a selection: a box is placed (a short run has not run editor.place), Delete removes it, and Undo brings it back.
        const std::size_t assets_before = scene_now().assets.size();
        arm("Box");
        click_towards(glm::vec3(at.x + 1.0f, 0.0f, at.z));
        w().panels().armed.reset();
        const std::size_t assets = scene_now().assets.size();
        if (!s.check(assets == assets_before + 1u, "box-placed", w().panels().status)) {
            command(editor::Command::undo);  // the drone placed for this step goes
            return;
        }
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, scene_now().assets.back().name};
        press("Delete");
        s.check(scene_now().assets.size() == assets - 1u, "delete-key",
                std::to_string(assets) + " assets, " + std::to_string(scene_now().assets.size()) + " after Delete");
        command(editor::Command::undo);
        s.check(scene_now().assets.size() == assets, "delete-undone", std::to_string(scene_now().assets.size()) + " assets after Undo");
        // And the box and the drone placed for this step go.
        command(editor::Command::undo);
        s.check(scene_now().assets.size() == assets_before, "box-removed", std::to_string(scene_now().assets.size()) + " assets");
        command(editor::Command::undo);
        s.check(scene_now().vehicles.size() == vehicles_before, "drone-removed", std::to_string(scene_now().vehicles.size()) + " vehicles");
        w().panels().selection = editor::Selection{};
    });

    // A world edit, saved: the world first, then the scene re-pinned to it.
    t.step("editor", "world", [&] {
        if (!open()) return;
        w().panels().selection = w().panels().hierarchy.at(1).target;  // what the World row does
        Environment windy = w().documents().world.desc().environment;
        windy.wind = glm::vec3(2.0f, 0.0f, 0.0f);
        w().panels().pending_world.push_back(editor::SetEnvironment{windy});
        then(10);
        command(editor::Command::save);
        const Result<uint64_t> hash = scene::world_hash(w().documents().world.desc());
        const bool pinned = hash.has_value() && scene_now().world.hash == *hash;
        s.check(pinned && !w().documents().scene.dirty() && !w().documents().world.dirty(), "re-pinned",
                pinned ? "the scene pins the saved world; both clean" : "status: " + w().panels().status);
        then(20);
        t.snapshot("editor_world");
        then(20);
    });

    // The scene follows its world: a world edit that no longer composes with
    // the scene is shown, by name, and undo resolves it.
    t.step("editor", "conflict", [&] {
        if (!open()) return;
        MaterialDesc red;
        red.name = "red";
        w().panels().pending.push_back(editor::AddMaterial{red});
        w().panels().pending_world.push_back(editor::AddWorldMaterial{red});
        then(10);
        const std::string status = w().panels().status;
        s.check(status.find("'red'") != std::string::npos, "shown", status.empty() ? "no status" : status);
        then(20);
        t.snapshot("editor_conflict");
        then(20);
        command(editor::Command::undo);
        s.check(w().panels().status.empty(), "undo-resolves", "status after undo: '" + w().panels().status + "'");
    });

    // N19: every mode in the View menu, chosen as a click on it chooses, each
    // frame judged by Test/Docs' modes_drawn() (end_goal_checks.hpp): drawn,
    // honoured, not blank and changed from the last mode drawn; a kind this
    // view can't draw shows supports()' why_not, which the menu draws beside it.
    t.step("editor", "views", [&] {
        if (!open()) return;
        const std::vector<editor::ModeEntry> menu = w().panels().modes;  // one snapshot: supported and why_not
        if (!s.check(!menu.empty(), "menu", std::to_string(menu.size()) + " modes in the View menu")) return;
        // The HUD's stats box sits inside the view and changes every frame:
        // hidden for the step, so the grabbed view holds only the scene.
        const bool hud = t.sink().help_drawn();
        if (hud) t.sink().toggle_help();
        then(5);
        // Each mode's whole frames, three per mode (the view, again, and its
        // background); the ModeShown views point into them, so no reallocation.
        std::vector<std::vector<uint8_t>> frames;
        frames.reserve(3u * menu.size());
        std::vector<end_goal::ModeShown> shown;
        bool framed = true;
        // Grabs the next frame and cuts the view out of it, or fails the step:
        // a frame that was not captured, or a view not inside it.
        const auto grab_view = [&](const std::string& what, end_goal::PixelsView& into) -> bool {
            t.recorder().want_grab();
            then(1);
            frames.push_back(t.recorder().grabbed());
            const uint32_t fw = t.recorder().grabbed_width();
            const uint32_t fh = t.recorder().grabbed_height();
            const ViewportRect v = t.sink().viewport();
            if (frames.back().empty()) {
                s.check(false, "grabbed", "absent: no frame captured for " + what);
                return false;
            }
            if (v.x + v.width > fw || v.y + v.height > fh) {
                s.check(false, "view-in-frame", "the view " + std::to_string(v.width) + "x" + std::to_string(v.height) +
                                                    " at (" + std::to_string(v.x) + ", " + std::to_string(v.y) +
                                                    ") is not inside the " + std::to_string(fw) + "x" +
                                                    std::to_string(fh) + " frame (" + what + ")");
                return false;
            }
            // The frame's rows run bottom-up; the viewport's y runs down from the top.
            into = end_goal::region_of(end_goal::pixels(fw, fh, frames.back()), v.x, fh - v.y - v.height, v.width,
                                       v.height);
            return true;
        };
        const std::string refused_prefix = "this view can't draw ";
        for (std::size_t i = 0; i < menu.size() && framed; ++i) {
            w().panels().status.clear();
            w().panels().mode_request = menu[i].base;
            then(15);
            end_goal::ModeShown m;
            m.kind = menu[i].name;
            m.supported = menu[i].drawable;
            m.why_not = menu[i].why_not;
            if (!menu[i].drawable) {
                // The request's refusal, as the status shows it, without its
                // "this view can't draw <kind>: " lead: choose_mode()'s path,
                // judged against the menu's supports().
                const std::string& line = w().panels().status;
                const std::string lead = refused_prefix + menu[i].name + ": ";
                m.shown_text = line.rfind(lead, 0) == 0 ? line.substr(lead.size()) : line;
            }
            // The view; the same view two frames later, with no request between
            // (the still premise); and its background, the items hidden.
            if (!grab_view(menu[i].name, m.frame)) {
                framed = false;
                break;
            }
            if (menu[i].base == render::ViewBase::depth) t.snapshot("editor_views");  // the next frame: this view, again
            // What the judged frame did with the mode (Test/Docs' nit: the
            // facts of the frame grabbed, not of the one before it).
            m.applied = session->last_view().applied && session->last_view().base == menu[i].base;
            m.drawn = session->last_view().drawn;
            m.unhonoured = session->last_view().unhonoured;
            then(2);
            if (!grab_view(menu[i].name + ", again", m.again)) {
                framed = false;
                break;
            }
            session->set_background_only(true);
            then(2);
            const bool background = grab_view(menu[i].name + "'s background", m.background);
            session->set_background_only(false);
            then(2);
            if (!background) {
                framed = false;
                break;
            }
            shown.push_back(std::move(m));
        }
        if (framed) {
            const end_goal::Verdict verdict = end_goal::modes_drawn(shown);
            s.check(verdict.ok, "each-mode-drawn", verdict.detail);
        }
        w().panels().mode_request = render::ViewBase::shaded;
        if (hud) t.sink().toggle_help();
        then(20);
    });

    t.step("editor", "save", [&] {
        if (!open()) return;
        std::error_code ec;
        fs::create_directories(work / "saved", ec);
        const fs::path copy = work / "saved" / "hover_copy.scene.yaml";
        const auto bytes_of = [](const fs::path& f) {
            std::ifstream in(f, std::ios::binary);
            return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        };
        w().panels().path = copy.string();
        command(editor::Command::save_as);
        const std::string mine = text_of(scene_now());
        const Result<editor::OpenedScene> back = editor::open_scene(copy);
        const bool equal = back.has_value() && text_of(back->scene.desc()) == mine &&
                           bytes_of(copy) == mine;
        s.check(equal, "byte-equal",
                back ? (equal ? "saved, reopened, every byte equal" : "differs") : back.error().context);
        t.snapshot("editor_save");  // saved: the title has no mark
        then(20);
    });

    // N14a (INT-14): the Library panel lists the default library's index, in
    // its order (Test/Docs' lists-index). N14b: each entry's tile shows its own
    // thumbnail file's image (thumbnails).
    t.step("editor", "library", [&] {
        if (!open()) return;
        const Result<scene::Library> index = scene::load_library(assets / "library" / "library.yaml");
        if (!s.check(index.has_value(), "index", index ? "read" : index.error().context)) return;
        std::vector<end_goal::LibraryEntry> want;
        for (const scene::LibraryEntry& e : index->entries) want.push_back({e.name, e.category, e.file});
        std::vector<end_goal::LibraryEntry> shown;
        for (const editor::LibraryItem& i : w().panels().library) shown.push_back({i.name, i.category, i.file});
        const end_goal::Verdict listed = end_goal::lists_index(want, shown);
        s.check(listed.ok, "lists-index", listed.detail);

        // thumbnails: each file decoded here, never the panel's copy. The
        // panel scrolls, so the step brings the first tile not yet seen into
        // view, grabs the frame, and cuts out every tile the panel reports
        // wholly visible, until each is seen or a scroll shows nothing new.
        std::vector<png::Image> files;
        for (const scene::LibraryEntry& e : index->entries) {
            Result<png::Image> f = png::read_file(index->dir / e.thumbnail);
            if (!f) {
                s.check(false, "thumbnails", "thumbnails: absent: '" + e.name + "': " + f.error().context);
                return;
            }
            files.push_back(std::move(*f));
        }
        std::vector<std::vector<uint8_t>> cut(files.size());  // each tile as shown, top row first
        std::vector<ViewportRect> where(files.size());
        std::vector<bool> seen(files.size(), false);
        for (std::size_t page = 0; page < files.size(); ++page) {
            const auto next = std::find(seen.begin(), seen.end(), false);
            if (next == seen.end()) break;
            w().panels().library_scroll_to = static_cast<std::size_t>(next - seen.begin());
            then(3);  // the scroll lands, then a frame draws the tiles there
            t.recorder().want_grab();
            then(1);
            const std::vector<uint8_t>& frame = t.recorder().grabbed();
            const uint32_t fw = t.recorder().grabbed_width();
            const uint32_t fh = t.recorder().grabbed_height();
            if (frame.empty()) {
                s.check(false, "grabbed", "absent: no frame captured for the library's tiles");
                return;
            }
            const std::vector<std::optional<ViewportRect>>& tiles = w().panels().library_tiles;
            bool any = false;
            for (std::size_t i = 0; i < files.size() && i < tiles.size(); ++i) {
                const std::optional<ViewportRect>& r = tiles[i];
                if (seen[i] || !r || r->empty() || r->x + r->width > fw || r->y + r->height > fh) continue;
                const std::size_t row_bytes = static_cast<std::size_t>(r->width) * 4u;
                cut[i].resize(row_bytes * r->height);
                for (uint32_t row = 0; row < r->height; ++row) {
                    // The frame's rows run bottom-up; the tile's y runs down from the top.
                    const std::size_t from =
                        (static_cast<std::size_t>(fh - 1u - (r->y + row)) * fw + r->x) * 4u;
                    std::copy_n(frame.begin() + static_cast<std::ptrdiff_t>(from), row_bytes,
                                cut[i].begin() + static_cast<std::ptrdiff_t>(row * row_bytes));
                }
                where[i] = *r;
                seen[i] = true;
                any = true;
            }
            if (!any) break;
        }
        w().panels().library_scroll_to = 0;
        std::vector<end_goal::PixelsView> shown_tiles;
        std::vector<end_goal::PixelsView> decoded;
        for (std::size_t i = 0; i < files.size(); ++i) {
            decoded.push_back(end_goal::PixelsView{files[i].width, files[i].height,
                                                   static_cast<std::size_t>(files[i].width) * 4u, files[i].rgba});
            shown_tiles.push_back(seen[i] ? end_goal::PixelsView{where[i].width, where[i].height,
                                                                 static_cast<std::size_t>(where[i].width) * 4u, cut[i]}
                                          : end_goal::PixelsView{});
        }
        const end_goal::Verdict thumbs = end_goal::thumbnails(shown_tiles, decoded);
        s.check(thumbs.ok, "thumbnails", thumbs.detail);

        // INT-14's grades: the first part with a field assumed is inspected
        // as its tile's click inspects it (inspect_item()) and drawn: the
        // inspector shows it in place of the selection (part-inspected), and
        // each tile is marked assumed exactly when its part has a field
        // assumed, as the panel drew the marks (assumed-marked).
        std::optional<std::size_t> part;
        for (std::size_t i = 0; i < w().panels().library.size() && !part; ++i) {
            const editor::LibraryItem& candidate = w().panels().library[i];
            if (candidate.kind == editor::LibraryItem::Kind::part && editor::any_assumed(candidate)) part = i;
        }
        if (!part) {
            s.check(false, "part-inspected", "absent: no library part has a field assumed");
            return;
        }
        const editor::LibraryItem item = w().panels().library[*part];
        w().panels().selection = editor::Selection{editor::Selection::Kind::scene, ""};
        editor::inspect_item(w().panels(), *part);
        w().panels().library_scroll_to = *part;
        then(3);
        const Result<std::vector<editor::PartRow>> rows = editor::part_rows(*item.part);
        std::size_t assumed_rows = 0;
        if (rows) {
            for (const editor::PartRow& r : *rows) assumed_rows += r.grade == scene::Grade::assumed ? 1u : 0u;
        }
        const bool in_inspector =
            w().panels().inspected == part && w().panels().selection.kind == editor::Selection::Kind::none;
        s.check(in_inspector && rows.has_value(), "part-inspected",
                "'" + item.name + "': " +
                    (rows ? std::to_string(rows->size()) + " fields, " + std::to_string(assumed_rows) + " assumed"
                          : rows.error().context) +
                    (in_inspector ? "; the inspector shows it in place of the selection" : "; NOT shown"));
        t.snapshot("editor_part");
        then(1);  // the still is the next frame drawn: it draws while the part is inspected
        const std::vector<editor::LibraryItem>& lib = w().panels().library;
        const std::vector<bool>& badges = w().panels().library_badges;
        bool match = badges.size() == lib.size();
        std::size_t marked = 0;
        std::string wrong;
        for (std::size_t i = 0; match && i < lib.size(); ++i) {
            const bool want = editor::any_assumed(lib[i]);
            if (badges[i]) ++marked;
            if (badges[i] != want) {
                match = false;
                wrong = "'" + lib[i].name + "' is " + (badges[i] ? "marked" : "not marked") +
                        (want ? " with a field assumed" : " with none assumed");
            }
        }
        s.check(match, "assumed-marked",
                match ? std::to_string(marked) + " of " + std::to_string(lib.size()) +
                            " tiles marked assumed, each a part or drone with a grade assumed"
                      : (wrong.empty() ? std::to_string(badges.size()) + " marks drawn for " +
                                             std::to_string(lib.size()) + " tiles"
                                       : wrong));

        // L5's sidecars (the lead's Q2): the first library drone with an
        // input assumed is inspected as its tile's click inspects it, its
        // inputs' grades in place of the selection (drone-inspected).
        std::optional<std::size_t> drone;
        for (std::size_t i = 0; i < lib.size() && !drone; ++i) {
            if (lib[i].kind == editor::LibraryItem::Kind::model && editor::any_assumed(lib[i])) drone = i;
        }
        if (!drone) {
            s.check(false, "drone-inspected", "absent: no library drone has an input assumed in its sources");
        } else {
            const editor::LibraryItem d = lib[*drone];
            w().panels().selection = editor::Selection{editor::Selection::Kind::scene, ""};
            editor::inspect_item(w().panels(), *drone);
            w().panels().library_scroll_to = *drone;
            then(3);
            const std::vector<editor::PartRow> rows = editor::model_rows(*d.sources);
            const auto assumed_inputs = std::count_if(rows.begin(), rows.end(), [](const editor::PartRow& r) {
                return r.grade == scene::Grade::assumed;
            });
            const bool drone_shown =
                w().panels().inspected == drone && w().panels().selection.kind == editor::Selection::Kind::none;
            s.check(drone_shown && !rows.empty(), "drone-inspected",
                    "'" + d.name + "': " + std::to_string(rows.size()) + " inputs, " +
                        std::to_string(assumed_inputs) + " assumed, built from " +
                        std::to_string(d.sources->parts.size()) + " part files" +
                        (drone_shown ? "; the inspector shows it in place of the selection" : "; NOT shown"));
            t.snapshot("editor_drone");
            then(1);  // the still is the next frame drawn: it draws while the drone is inspected
        }
        w().panels().inspected.reset();
        w().panels().library_scroll_to = 0;
        then(10);
    });

    // N14a: the library's drone, placed by a click, rests on its own lowest
    // part and stays still for 1.0 s of Run (placed-at), and keeps its model,
    // parts and propulsion identities (propulsion-kept). Undone after. The
    // Phantom (the lead, 2026-10-27), its props L7c1's mesh parts, which
    // drawn counts and the close still editor_placed_drone shows.
    t.step("editor", "add_drone", [&] {
        if (!open()) return;
        const Result<scene::ModelFile> file =
            scene::load_model_file(assets / "library" / "drones" / "phantom3_class.model.yaml");
        if (!s.check(file.has_value(), "file", file ? "read" : file.error().context)) return;
        const std::size_t before = scene_now().vehicles.size();
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        const glm::vec3 target(at.x, 0.0f, at.z + 1.5f);  // clear of the boxes placed at x +-1
        const glm::vec3 eye = session->camera().to_render_camera().position;
        const glm::vec3 dir = glm::normalize(target - eye);
        const std::optional<float> hit = editor::detail::march(w().composed().world.sdf, eye, dir);
        arm("Phantom 3-class quad");
        click_towards(target);
        if (!s.check(hit.has_value() && scene_now().vehicles.size() == before + 1, "placed",
                     hit ? w().panels().status : "the click's ray met no surface")) {
            return;
        }
        const scene::SceneVehicle placed = scene_now().vehicles.back();
        const vehicles::ModelType* model = model_of(placed.name);
        if (!s.check(model != nullptr && model->propulsion.has_value() && file->model.propulsion.has_value(),
                     "has-chain", model == nullptr ? "no model" : placed.model)) {
            return;
        }
        const std::vector<end_goal::Identity> ids{
            {"model", vehicles::model_identity(file->model), vehicles::model_identity(*model)},
            {"parts", vehicles::parts_identity(file->model), vehicles::parts_identity(*model)},
            {"propulsion", vehicles::propulsion_identity(*file->model.propulsion),
             vehicles::propulsion_identity(*model->propulsion)}};
        const end_goal::Verdict kept = end_goal::identities_kept("propulsion-kept", ids, end_goal::kDroneIdentities);
        s.check(kept.ok, "propulsion-kept", kept.detail);

        // The rest: its lowest posed part over the surface beneath, by the
        // scene's SDF (the drone is not in it).
        end_goal::Placement p;
        p.pick = eye + dir * *hit;
        p.position = placed.start.pos;
        // The start pose is the design frame's; the body is the sim's
        // to_body_state() of it (design_to_principal, com_offset).
        const FrameState spawn =
            to_body_state(FrameState{placed.start.pos, placed.start.orient, glm::vec3(0.0f), glm::vec3(0.0f)},
                          glm::normalize(model->design_to_principal), model->com_offset);
        BodyState body{};
        body.pos = spawn.pos;
        body.orient = spawn.orient;
        const std::vector<float> still(model->rotors.size(), 0.0f);
        const Result<vehicles::PosedParts> posed =
            vehicles::posed_parts(*model, body, still, still, vehicles::PartFilter::all);
        float low = std::numeric_limits<float>::infinity();
        if (posed) {
            for (const vehicles::PosedPart& part : posed->parts) {
                const Result<Aabb> box = vehicles::part_bounds(model->parts[part.part]);
                if (!box) continue;
                for (uint32_t c = 0; c < 8; ++c) {
                    const glm::vec3 corner((c & 1u) != 0 ? box->max.x : box->min.x,
                                           (c & 2u) != 0 ? box->max.y : box->min.y,
                                           (c & 4u) != 0 ? box->max.z : box->min.z);
                    low = std::min(low, (part.origin + part.orient * corner).y);
                }
            }
        }
        const glm::vec3 above(placed.start.pos.x, placed.start.pos.y + 5.0f, placed.start.pos.z);
        const std::optional<float> down =
            editor::detail::march(w().composed().world.sdf, above, glm::vec3(0.0f, -1.0f, 0.0f));
        p.rest_gap = down ? low - (above.y - *down) : std::numeric_limits<float>::quiet_NaN();
        // placed-at's rest half, a hard check by its own limits: where asked,
        // resting on its own contact points. Its stillness half is the check below.
        const float dx = std::abs(p.position.x - p.pick.x);
        const float dz = std::abs(p.position.z - p.pick.z);
        s.check(dx <= end_goal::kPlaceXZ && dz <= end_goal::kPlaceXZ && p.rest_gap >= end_goal::kRestLo &&
                    p.rest_gap <= end_goal::kRestHi,
                "rests",
                fmt(std::max(dx, dz) * 1000.0f) + " mm from the pick; its lowest part " + fmt(p.rest_gap * 1000.0f) +
                    " mm above the surface (within [-2, +5])");

        // drawn: one drawable per part (render_parts), each at its posed
        // part's transform. Measured against this step's own posing and
        // prepare_parts(), never the session's: a part counts as drawn when
        // the frame holds as many items labelled "<vehicle>/<part>" as the
        // part has pieces, each the posed part's frame times its piece's.
        then(2);  // a frame binds the placed drone
        p.drawables_declared = model->parts.size();
        const Result<render_parts::PreparedParts> prepared = render_parts::prepare_parts(*model);
        if (posed && prepared) {
            const render::RenderScene& frame = session->render_scene();
            const auto label = [&](const std::string& name) -> std::optional<uint32_t> {
                for (uint32_t i = 0; i < frame.labels.size(); ++i) {
                    if (frame.labels[i] == name) return i;
                }
                return std::nullopt;
            };
            const std::optional<uint32_t> object = label(placed.name);
            for (const vehicles::PosedPart& part : posed->parts) {
                const render_parts::PreparedPart& pieces = prepared->parts.at(part.part);
                const std::optional<uint32_t> mine = label(placed.name + "/" + pieces.name);
                std::vector<const render::DrawItem*> items;
                for (const render::DrawItem& item : frame.statics) {
                    if (object && mine && item.object_label == *object && item.part_label == *mine) items.push_back(&item);
                }
                if (items.empty() || items.size() != pieces.pieces.size()) continue;
                ++p.drawables_added;
                const glm::mat4 world_from_part = glm::translate(glm::mat4(1.0f), part.origin) * glm::mat4_cast(part.orient);
                for (std::size_t k = 0; k < items.size(); ++k) {
                    const glm::mat4 want = world_from_part * pieces.pieces[k].part_from_piece;
                    const glm::mat4& got = items[k]->local_to_world;
                    p.drawable_offset = std::max(p.drawable_offset, glm::length(glm::vec3(got[3]) - glm::vec3(want[3])));
                    for (int c = 0; c < 3; ++c) {
                        const glm::vec3 a = glm::normalize(glm::vec3(got[c]));
                        const glm::vec3 b = glm::normalize(glm::vec3(want[c]));
                        p.drawable_turn = std::max(p.drawable_turn, std::asin(std::min(1.0f, glm::length(glm::cross(a, b)))));
                    }
                }
            }
        }
        const end_goal::Verdict drawn =
            prepared ? end_goal::drawn_as_declared(p)
                     : end_goal::Verdict{false, "drawn: absent: prepare_parts() refused: " + prepared.error().context};
        s.check(drawn.ok, "drawn", drawn.detail);

        // A close still of the placed drone, its props on every hub filling
        // the frame (the lead, 2026-10-27): Test/Docs checks them against it.
        // Unselected, so it is drawn in its own colours; the camera put back.
        {
            const OrbitCamera before = session->camera();
            w().panels().selection = editor::Selection{};
            session->camera().target = placed.start.pos;
            session->camera().yaw = 0.6f;
            session->camera().pitch = 0.5f;
            session->camera().distance = 0.8f;
            then(2);
            t.snapshot("editor_placed_drone");
            then(1);  // the still is the next frame drawn
            session->camera() = before;
        }

        // Still: 1.0 s of Run (240 ticks at the editor's 240 Hz), disarmed.
        w().panels().selection = editor::Selection{};
        command(editor::Command::run);
        const editor::EditorRun* run = w().run();
        const uint64_t from = run != nullptr ? run->tick() : 0u;
        for (int i = 0; i < 200 && run != nullptr && run->tick() < from + 240u; ++i) {
            then(1);
            run = w().run();
        }
        const std::optional<FrameState> now = run != nullptr ? run->state_of(placed.name) : std::nullopt;
        p.moved_after_run = now ? glm::length(now->pos - placed.start.pos) : std::numeric_limits<float>::quiet_NaN();
        p.tilted_after_run = now ? end_goal::tilt_of(now->orient) : std::numeric_limits<float>::quiet_NaN();
        command(editor::Command::stop);
        const end_goal::Verdict rests = end_goal::placed_at(p);
        s.check(rests.ok, "placed-at", rests.detail);
        command(editor::Command::undo);
        then(10);
    });

    // Video #2 (O150): the X500 on its feet. Physics' x500_contact.model.yaml (the airframe on its twelve foot points) is loaded the way a user loads
    // it (Load from file, from a copy in this run's work folder, so the editor never touches assets/models; the file is installed with the editor), placed by the editor at its rest height, then lifted 0.10 m through
    // the inspector's start position, dropped (Run) and watched until it is still. The same drop is replayed at 0.25x, labelled so. What is checked, in mm and
    // s: the gap between its lowest foot point and the floor, at placement, lifted and settled; the time to stillness. What the contact does (bounce or damp) is
    // shown as it is; the foot springs are Physics' tuned values.
    t.step("editor", "x500_feet", [&] {
        if (!open()) return;
        std::error_code ec;
        const fs::path model_file = work / "x500_contact.model.yaml";
        fs::copy_file(assets / "models" / "x500_contact.model.yaml", model_file, fs::copy_options::overwrite_existing, ec);
        if (!s.check(!ec, "copy", ec ? ec.message() : "x500_contact.model.yaml copied into the work copy")) return;
        w().panels().item_path = model_file.string();
        command(editor::Command::load_item);
        if (!s.check(!w().panels().library.empty() && w().panels().library.back().name == "x500_contact", "loaded",
                     w().panels().status.empty() ? "x500_contact, armed" : w().panels().status)) {
            return;
        }
        // The Load from file field shows what it read, a path on this machine, in the still and the film. The model is loaded: the field is emptied
        // so nothing on screen names a user folder (a feature video carries none).
        w().panels().item_path.clear();
        if (!s.check(!shows_a_path(w().panels().item_path) && !shows_a_path(w().panels().status), "path-off-screen",
                     "the Load from file field emptied after the load; no path in it or in the status line")) {
            return;
        }
        const std::size_t before = scene_now().vehicles.size();
        const glm::vec3 home = scene_now().vehicles.at(0).start.pos;
        const glm::vec3 target(home.x, 0.0f, home.z - 1.5f);  // clear of the boxes at x +-1, opposite the Phantom's place
        click_towards(target);
        if (!s.check(scene_now().vehicles.size() == before + 1, "placed", w().panels().status)) return;
        const scene::SceneVehicle placed = scene_now().vehicles.back();
        const std::string x500 = placed.name;
        const vehicles::ModelType* model = model_of(x500);
        if (!s.check(model != nullptr, "model", placed.model)) return;

        // The gap between its lowest foot point and the floor beneath it, for a design-frame position (level), by the scene's SDF.
        const auto foot_gap = [&](glm::vec3 pos) -> std::optional<float> {
            const BodyState body = body_at(*model, pos, glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
            const std::optional<float> low = physics::lowest_contact_point(*model, body);
            const glm::vec3 above(pos.x, pos.y + 5.0f, pos.z);
            const std::optional<float> down =
                editor::detail::march(w().composed().world.sdf, above, glm::vec3(0.0f, -1.0f, 0.0f));
            if (!low || !down) return std::nullopt;
            return *low - (above.y - *down);
        };
        const std::optional<float> at_rest = foot_gap(placed.start.pos);
        const float rest_gap = at_rest.value_or(std::numeric_limits<float>::quiet_NaN());  // NaN: no floor beneath, and every comparison below is false
        s.check(rest_gap >= end_goal::kRestLo && rest_gap <= end_goal::kRestHi, "placed-at-rest",
                at_rest.has_value() ? "lowest foot point " + fmt(rest_gap * 1000.0f) + " mm above the floor (within [-2, +5]); origin " +
                                          fmt(placed.start.pos.y * 1000.0f) + " mm up"
                                    : "no floor beneath");

        // The camera on the drone, as the airflow chapter frames its poster; put back after.
        const OrbitCamera cam_before = session->camera();
        session->camera().target = placed.start.pos;
        session->camera().yaw = 0.6f;
        session->camera().pitch = 0.25f;
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, x500};
        then(40);  // the viewer sees it standing

        // The user's lift, through the inspector: 0.10 m up, in the start pose.
        constexpr float kLift = 0.10f;
        auto lifted = placed.start;
        lifted.pos.y += kLift;
        w().panels().pending.push_back(editor::SetVehicleStart{x500, lifted});
        w().apply_panels();
        then(30);
        const std::optional<float> up = foot_gap(scene_now().vehicles.back().start.pos);
        const float lifted_gap = up.value_or(std::numeric_limits<float>::quiet_NaN());
        s.check(std::abs((lifted_gap - rest_gap) - kLift) < 2e-3f, "lifted",
                up.has_value() ? "lowest foot point " + fmt(lifted_gap * 1000.0f) + " mm above the floor after a 100 mm lift"
                               : "no floor beneath");

        // The drop at 1x: Run, then frames until the body is still (speed under 2 cm/s for half a second) or the limit.
        constexpr int kStillFrames = 30;      // half a second of frames at 60 a second
        constexpr int kLimitFrames = 300;     // the stated limit: 5 s
        constexpr float kStillSpeed = 0.02f;  // m/s
        const InputFn live_input = [](int) { return FrameInput{}; };  // scripted-looking input: pump() does not double it (kIdlePace)
        const auto one_frame = [&] { t.pump(1, live_input, draw); };  // one rendered frame = 1/60 s of simulation
        const auto drop = [&](double& seconds_to_still, float& lowest_gap, float& rebound_gap) {
            seconds_to_still = -1.0;
            lowest_gap = std::numeric_limits<float>::infinity();
            rebound_gap = 0.0f;
            bool touched = false;
            int calm = 0;
            uint64_t calm_from_tick = 0;
            for (int f = 1; f <= kLimitFrames; ++f) {
                one_frame();
                const editor::EditorRun* run = w().run();
                if (run == nullptr) return;
                const std::optional<FrameState> st = run->state_of(x500);
                if (!st) return;
                const std::optional<float> gap = foot_gap(st->pos);
                if (gap) {
                    lowest_gap = std::min(lowest_gap, *gap);
                    if (*gap <= end_goal::kRestHi) touched = true;
                    if (touched) rebound_gap = std::max(rebound_gap, *gap);
                }
                const bool quiet = glm::length(st->vel) < kStillSpeed && touched;
                if (quiet && calm == 0) calm_from_tick = run->tick();
                calm = quiet ? calm + 1 : 0;
                if (calm >= kStillFrames) {
                    seconds_to_still = static_cast<double>(calm_from_tick) * static_cast<double>(kBuiltinStepNs) * 1e-9;  // from Run, in simulated time
                    return;
                }
            }
        };
        command(editor::Command::run);
        double still_at = -1.0;
        float lowest = 0.0f;
        float rebound = 0.0f;
        drop(still_at, lowest, rebound);
        const editor::EditorRun* run = w().run();
        const std::optional<FrameState> end_state = run != nullptr ? run->state_of(x500) : std::nullopt;
        const std::optional<float> settled = end_state ? foot_gap(end_state->pos) : std::nullopt;
        s.check(still_at >= 0.0, "still",
                still_at >= 0.0 ? "still " + fmt(static_cast<float>(still_at)) + " s after Run (speed under 20 mm/s for 0.5 s; limit 5 s)"
                                : "not still within 5 s");
        const float settled_gap = settled.value_or(std::numeric_limits<float>::quiet_NaN());
        s.check(settled_gap >= end_goal::kRestLo && settled_gap <= end_goal::kRestHi, "settled-on-feet",
                settled.has_value() ? "lowest foot point " + fmt(settled_gap * 1000.0f) + " mm above the floor (within [-2, +5]); the lowest it went " +
                                          fmt(lowest * 1000.0f) + " mm, the highest after first touch " + fmt(rebound * 1000.0f) + " mm"
                                    : "no state");
        then(30);
        if (!s.check(!shows_a_path(w().panels().item_path) && !shows_a_path(w().panels().status), "path-off-screen-still",
                     "no path in the Load from file field or the status line at the still")) {
            return;
        }
        t.snapshot("editor_x500_feet");
        then(30);  // the last 1x frame is held so the stop reads

        // The same drop at 0.25x: one rendered frame per 4 ms built-in step is a quarter of real time (a frame is 16.7 ms).
        command(editor::Command::stop);  // the run is gone; the lifted start pose is the scene's
        t.sink().set_caption("editor  -  x500_feet  -  0.25x replay");
        command(editor::Command::run);
        command(editor::Command::pause);
        for (int i = 0; i < 90; ++i) {
            w().panels().commands.push_back(editor::Command::step);
            t.pump(4, live_input, draw);  // one Step = 4 built-in steps = 16 ms of simulation, shown for 4 frames (67 ms): 0.25x
        }
        then(30);
        command(editor::Command::stop);
        t.sink().set_caption("editor  -  x500_feet");

        // Put back: the lift and the placement undone, the camera where it was.
        command(editor::Command::undo);
        command(editor::Command::undo);
        s.check(scene_now().vehicles.size() == before, "undone", std::to_string(scene_now().vehicles.size()) + " vehicles, as before");
        session->camera() = cam_before;
        then(10);
    });

    // INT-15 (T3): Run air on the library's Phantom, placed as add_drone places
    // it and given an airflow region, the Pilot section arming it. The
    // worker's frames reach the view, which draws the streamlines and, once
    // there are any, the vortex cores around the drone (§5's default view).
    // At the session's level, Detailed by default (D10): the Phantom's body
    // in the air on 104^3 at 12 mm, a frame about 0.8 s of wall time on the
    // GPU (Rendering, 2026-11-03). The step waits for kAirFrames of them (a
    // minute at most); its card names the level and its share of real time
    // over the snapshot. Stopped and undone after.
    t.step("editor", "airflow", [&] {
        if (!open()) return;
        const WaitsForAWorker paced(t.sink());  // Run air's worker sets this step's length: vsync on until it ends
        // The third frame is the first with nu_t met (the Subgrid row is ticked below); five show the wake.
        constexpr uint64_t kAirFrames = 5;  // 0.17 s of air
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        arm("Phantom 3-class quad");
        click_towards(glm::vec3(at.x, 0.0f, at.z + 1.5f));  // where editor.add_drone placed it
        const std::string quad = w().panels().selection.name;
        if (!s.check(!quad.empty() && model_of(quad) != nullptr, "placed", w().panels().status)) return;
        w().panels().pending.push_back(editor::AddAirflowRegion{quad});
        w().apply_panels();
        if (!s.check(!scene_now().airflow.empty(), "region", w().panels().status)) return;
        w().panels().air_turbulence = true;  // the Advanced row, ticked for the run: nu_t and Cs are checked below
        const auto from = std::chrono::steady_clock::now();  // the frames' wall time, for the record
        command(editor::Command::run_air);
        if (!s.check(w().air() != nullptr, "runs", w().panels().status)) return;
        w().panels().pilot.controls = analysis::Controls{true, 0.6f, 0.0f, 0.0f, 0.0f};
        // The camera on the drone and its box, as the airflow chapter frames its
        // poster; put back after.
        const OrbitCamera before = session->camera();
        for (const scene::SceneVehicle& v : scene_now().vehicles) {
            if (v.name == quad) session->camera().target = v.start.pos - glm::vec3(0.0f, 0.1f, 0.0f);
        }
        session->camera().yaw = 0.52f;
        session->camera().pitch = 0.35f;
        // Twice the box's edge (1.6 m for the reference quad's 0.8 m box).
        const scene::SceneAirflowRegion& region = scene_now().airflow.back();
        session->camera().distance = 2.0f * static_cast<float>(region.cells.nx) * region.cells.dx;
        std::shared_ptr<const editor::AirFrame> frame;
        for (int i = 0; i < 3600; ++i) {
            then(1);
            frame = w().air() != nullptr ? w().air()->latest() : nullptr;
            if (frame && (!frame->error.empty() || frame->frames >= kAirFrames)) break;
        }
        const float wall_s =
            static_cast<float>(std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count());
        // Where the air ran (slice 3): "the GPU", or "the CPU: " and why.
        const std::string on = w().air() == nullptr ? std::string("nowhere")
                               : w().air()->backend() == "GPU" ? std::string("the GPU")
                                                               : "the " + w().air()->backend();
        s.check(frame && frame->error.empty() && frame->frames >= kAirFrames, "publishes",
                !frame                  ? "no frame handed over"
                : !frame->error.empty() ? frame->error
                                        : std::format("{} frames in {} s of wall time, {:.1f} fps, on {}", frame->frames,
                                                      fmt(wall_s), static_cast<float>(frame->frames) / wall_s, on));
        // The Flight section (the readout approved 2026-11-07): the rotors turn, their static thrust is on the
        // frame, and the panel holds its rows.
        s.check(frame && !frame->flight.rotors.empty() && frame->flight.thrust_n > 0.0f,
                "flight-readout",
                !frame ? "no frame handed over"
                       : std::format("{} rotors, {:.2f} N of {:.2f} N weight", frame->flight.rotors.size(),
                                     frame->flight.thrust_n, frame->flight.weight_n));
        s.check(!w().panels().flight.empty(), "flight-section",
                std::format("{} rows in the panel", w().panels().flight.size()));
        t.snapshot("editor_air_running");  // the air running, the card not yet up (and a still never has it)
        if (frame && wall_s > 0.0f) {
            t.sink().set_card(std::format("Run air, {}: {}, {}", editor::air_level_name(w().panels().air_level),
                                          frame->run_label.find("solids: ") != std::string::npos ? "the body in the air"
                                                                                              : "discs only",
                                          editor::real_time_share(frame->t_s / wall_s)));
        }
        then(5);
        t.snapshot("editor_airflow");
        then(20);  // the snapshot is the next frame drawn: the air still running
        t.sink().set_card({});
        // The Subgrid turbulence row (L52/L54; the guide's still): on the GPU nu_t is met and the line names Cs; with
        // no device the row is off and says so. The row is shown open, ticked, in the inspector's view.
        frame = w().air() != nullptr ? w().air()->latest() : nullptr;
        if (frame && w().air() != nullptr) {
            const bool on_gpu = w().air()->backend() == "GPU";
            const std::string expected_off = editor::turbulence_line(editor::kAirSgsCs, false, analysis::LiveSgs{});
            const bool ok = on_gpu ? frame->sgs.nu_t_max > 0.0f && frame->turbulence_line.rfind("Cs 0.17", 0) == 0
                                   : frame->turbulence_line == expected_off &&
                                         w().air()->backend().find(editor::kAirTurbulenceNeedsTheGpu) !=
                                             std::string::npos;
            s.check(ok, "turbulence", (on_gpu ? "on the GPU: " : "no GPU, so off: ") + frame->turbulence_line);
            s.check(!w().panels().turbulence_line.empty(), "row-line",
                    "the panel shows: " + w().panels().turbulence_line);
        }
        w().panels().advanced_open = true;
        then(5);
        s.check(w().panels().turbulence_row_visible && w().panels().air_turbulence, "subgrid-row-visible",
                w().panels().turbulence_row_visible ? "the Subgrid turbulence row is drawn in view, ticked"
                                                    : "the row is scrolled out of the inspector's view");
        t.snapshot("editor_subgrid");  // the row ticked and its line, without the title card
        then(10);
        command(editor::Command::stop);
        session->camera() = before;
        w().panels().air_turbulence = false;
        w().panels().advanced_open.reset();
        command(editor::Command::undo);  // the region
        command(editor::Command::undo);  // the drone
        then(10);
    });

    // N15 (I5): a gate and a wall from the library, and a glTF crate written
    // here into the work folder and imported by Load from file, each placed
    // by a click on clear ground: object-added for each (Test/Docs' §3),
    // import-named for the crate. Measured from raw inputs, never through the
    // editor's own placing:
    // - the world's SDF from before the click is the world without it;
    // - an SDF object's lowest points are Test/Docs' own measure
    //   (collider_rest_points(), §7a): its collider, posed by the object's
    //   pose, marched up under its drawables' lowest vertices (a CSG object's
    //   mesh, the library gate's, sits up to half a cell inside its surface,
    //   so its vertices can't judge a rest); the crate's are its posed
    //   vertices, which lie on its surface;
    // - the editor passes scene_from_world() no labels, so the object's
    //   drawables are those labelled with the nodes and the prop it added
    //   (render/scene.hpp's defaults); a primitive's pose is the object's
    //   times its collider transform, a CSG root's mesh is in world space
    //   (the identity), the crate's the object's;
    // - each drawable's material is the object's: its collider node's, or
    //   the palette default for a collider naming none, or its visual's.
    // The objects are placed upright at scale 1. Undone after.
    t.step("editor", "add_objects", [&] {
        if (!open()) return;
        const fs::path crate = work / "crate.gltf";
        if (!s.check(write_box_gltf(crate, "crate", 0.4f), "crate-file", path_text(crate))) return;
        w().panels().item_path = path_text(crate);
        command(editor::Command::load_item);
        w().panels().item_path.clear();  // the field shows what it read: a path on this machine, in the still and the film
        const bool armed = w().panels().armed.has_value();
        if (!s.check(armed, "imported",
                     armed ? "Load from file armed '" + w().panels().library.at(*w().panels().armed).name + "'"
                           : w().panels().status)) {
            return;
        }
        const std::string crate_item = w().panels().library.at(*w().panels().armed).name;
        w().panels().armed.reset();

        const auto pose_matrix = [](const SdfPose& pose) {
            return glm::translate(glm::mat4(1.0f), pose.position) * glm::mat4_cast(pose.rotation) *
                   glm::scale(glm::mat4(1.0f), glm::vec3(pose.scale));
        };
        // The largest gap and turn between two frames: their origins, and
        // their axes' directions.
        const auto widen = [](const glm::mat4& got, const glm::mat4& want, float& offset, float& turn) {
            offset = std::max(offset, glm::length(glm::vec3(got[3]) - glm::vec3(want[3])));
            for (int c = 0; c < 3; ++c) {
                const glm::vec3 a = glm::normalize(glm::vec3(got[c]));
                const glm::vec3 b = glm::normalize(glm::vec3(want[c]));
                turn = std::max(turn, std::asin(std::min(1.0f, glm::length(glm::cross(a, b)))));
            }
        };
        // The object's drawables in the current frame, each with its node's
        // index in the collider, or -1 for the prop.
        struct Mine {
            render::DrawItem item;
            int node = -1;
        };
        const auto mine = [&](const WorldDesc& before, const WorldDesc& now) {
            std::vector<Mine> out;
            const render::RenderScene& frame = session->render_scene();
            for (const render::DrawItem& item : frame.statics) {
                if (item.object_label >= frame.labels.size()) continue;
                const std::string& label = frame.labels[item.object_label];
                for (std::size_t i = before.sdf.nodes.size(); i < now.sdf.nodes.size(); ++i) {
                    if (label == "sdf node " + std::to_string(i)) {
                        out.push_back(Mine{item, static_cast<int>(i - before.sdf.nodes.size())});
                    }
                }
                for (std::size_t p = before.props.size(); p < now.props.size(); ++p) {
                    if (label == "prop " + std::to_string(p) + ": " + now.props[p].mesh_ref) out.push_back(Mine{item, -1});
                }
            }
            return out;
        };
        const auto items_of = [](const std::vector<Mine>& m) {
            std::vector<render::DrawItem> out;
            for (const Mine& x : m) out.push_back(x.item);
            return out;
        };

        // Places `item` by a click towards `target` and judges it; its name,
        // or none when nothing was placed.
        const auto place_and_judge = [&](const std::string& what, const std::string& item,
                                         glm::vec3 target) -> std::optional<std::string> {
            const WorldDesc before = w().composed().world;
            end_goal::Placement p;
            p.assets_before = scene_now().assets.size();
            const glm::vec3 eye = session->camera().to_render_camera().position;
            const glm::vec3 dir = glm::normalize(target - eye);
            const std::optional<float> hit = editor::detail::march(before.sdf, eye, dir);
            // The step places "by a click on clear ground": the ray from the eye to the target must meet the ground at the target, not
            // something an earlier step left in the way (a box moved or a camera turned), which would be placed against instead, and its
            // rest judged as floating. The staging's fault is named here, not read from a rest.
            const float to_target = glm::length(target - eye);
            const bool clear = hit.has_value() && std::abs(*hit - to_target) < 0.05f;
            if (!s.check(clear, "clear-ground",
                         what + (clear  ? ": the click meets the ground at its target"
                                 : !hit ? ": the click met no surface"
                                        : ": the click meets a surface " + fmt(to_target - *hit) + " m before the ground (an object an earlier step left in the way)"))) {
                return std::nullopt;
            }
            arm(item);
            click_towards(target);
            then(2);  // a frame binds it
            p.assets_after = scene_now().assets.size();
            const bool placed = hit.has_value() && p.assets_after > p.assets_before;
            if (!s.check(placed, "placed",
                         what + (placed   ? " placed as '" + scene_now().assets.back().name + "'"
                                 : !hit ? ": the click met no surface"
                                        : ": nothing placed: " + w().panels().status))) {
                return std::nullopt;
            }
            const scene::SceneAsset a = scene_now().assets.back();
            p.name_unique = std::count_if(scene_now().assets.begin(), scene_now().assets.end(),
                                          [&](const scene::SceneAsset& x) { return x.name == a.name; }) == 1;
            p.pick = eye + dir * *hit;
            p.position = a.pose.position;
            const WorldDesc& now = w().composed().world;
            const std::vector<Mine> drawn = mine(before, now);
            p.drawables_added = drawn.size();
            p.drawables_declared = !a.collider.nodes.empty() ? end_goal::declared_drawables(a.collider)
                                   : a.visual.mesh_ref.empty() ? 0u
                                                               : 1u;
            const auto material = [&](const std::string& name) -> std::optional<uint32_t> {
                for (uint32_t i = 0; i < now.materials.size(); ++i) {
                    if (now.materials[i].name == name) return i;
                }
                return std::nullopt;
            };
            const glm::mat4 pose = pose_matrix(a.pose);
            p.materials_match = !drawn.empty();
            for (const Mine& m : drawn) {
                glm::mat4 want = pose;
                uint32_t got = m.item.material_override;
                bool ok = false;
                if (m.node >= 0 && static_cast<std::size_t>(m.node) < a.collider.nodes.size()) {
                    const SdfNode& n = a.collider.nodes[static_cast<std::size_t>(m.node)];
                    want = static_cast<SdfOp>(n.op) != SdfOp::none
                               ? glm::mat4(1.0f)
                               : pose * glm::inverse(a.collider.transforms.at(n.transform).world_to_local);
                    ok = a.collider_materials.empty()
                             ? (got == render::kNoMaterial || got == 0u)
                             : material(a.collider_materials.at(static_cast<std::size_t>(m.node))) == got;
                } else if (m.node < 0) {
                    ok = material(a.visual.material) == got;
                }
                p.materials_match = p.materials_match && ok;
                widen(m.item.local_to_world, want, p.drawable_offset, p.drawable_turn);
            }

            // The rest, over the world without it.
            const render::RenderScene& frame = session->render_scene();
            const std::vector<render::DrawItem> items = items_of(drawn);
            const std::vector<glm::vec3> vertices = end_goal::posed_vertices(frame, items);
            const std::vector<glm::vec3> lowest =
                a.collider.nodes.empty() ? vertices : end_goal::collider_rest_points(a.collider, pose, vertices);
            p.rest_gap = end_goal::rest_gap(before.sdf, lowest);

            // Still: 1.0 s of Run (240 ticks), its drawables judged in the
            // run's own frame against where they were drawn.
            w().panels().selection = editor::Selection{};
            command(editor::Command::run);
            const editor::EditorRun* run = w().run();
            const uint64_t start_tick = run != nullptr ? run->tick() : 0u;
            for (int i = 0; i < 200 && run != nullptr && run->tick() < start_tick + 240u; ++i) {
                then(1);
                run = w().run();
            }
            const std::vector<Mine> after = mine(before, w().composed().world);
            if (run == nullptr || run->tick() < start_tick + 240u || after.size() != drawn.size()) {
                p.moved_after_run = std::numeric_limits<float>::quiet_NaN();
            } else {
                for (std::size_t k = 0; k < after.size(); ++k) {
                    widen(after[k].item.local_to_world, drawn[k].item.local_to_world, p.moved_after_run,
                          p.tilted_after_run);
                }
            }
            command(editor::Command::stop);
            const end_goal::Verdict v = end_goal::object_added(p);
            s.check(v.ok, "object-added", what + ": " + v.detail);
            return a.name;
        };

        // The crate's name and source as shown, and its sidecar loading back
        // with what read_gltf() read.
        const auto judge_import = [&](const std::string& name) {
            end_goal::ImportShown m;
            m.shown_name = name;
            m.node_name = "";  // write_box_gltf() names the mesh, not its node
            m.mesh_name = "crate";
            m.file = path_text(crate);
            w().panels().selection = editor::Selection{editor::Selection::Kind::object, name};
            w().refresh_panels();
            m.shown_source = w().panels().selected_source;
            if (const Result<std::vector<MeshObject>> read = read_gltf(crate); read && read->size() == 1) {
                m.gltf_vertices = read->front().mesh->positions().size();
                m.gltf_triangles = read->front().mesh->triangle_count();
            }
            std::string ref;
            for (const scene::SceneAsset& a : scene_now().assets) {
                if (a.name == name) ref = a.visual.mesh_ref;
            }
            const Result<LoadedMesh> sidecar = load_mesh_file(w().import_staging() / fs::path(ref + ".spmesh"));
            m.sidecar_loaded = sidecar.has_value() && sidecar->mesh != nullptr;
            if (m.sidecar_loaded) {
                m.sidecar_vertices = sidecar->mesh->positions().size();
                m.sidecar_triangles = sidecar->mesh->triangle_count();
            }
            const end_goal::Verdict v = end_goal::import_named(m);
            s.check(v.ok, "import-named", v.detail);
            w().panels().selection = editor::Selection{};
        };

        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        struct Placing {
            std::string what;
            std::string item;
            glm::vec3 target;
        };
        const std::vector<Placing> placings{{"gate", "Gate", glm::vec3(at.x - 3.0f, 0.0f, at.z - 3.0f)},
                                            {"wall", "Wall", glm::vec3(at.x + 3.0f, 0.0f, at.z - 3.0f)},
                                            {"crate", crate_item, glm::vec3(at.x, 0.0f, at.z - 2.5f)}};
        std::size_t placed = 0;
        for (const Placing& pl : placings) {
            const std::optional<std::string> name = place_and_judge(pl.what, pl.item, pl.target);
            if (!name) break;
            ++placed;
            if (pl.what == "crate") judge_import(*name);
        }
        if (placed == placings.size()) {
            t.snapshot("editor_objects");
            then(1);  // the still is the next frame drawn: it draws before the undos
        }
        for (std::size_t i = 0; i < placed; ++i) command(editor::Command::undo);
        then(10);
    });

    // N17: the placed Phantom (the reference quad until 2026-10-27; its
    // headless twin passes on both) flown from the pilot's keys (the lead's
    // Q1 to Q3). Run pilots the selected drone, disarmed at rest; Space arms it
    // to idle; PageUp, held, throttles it to 1.3 m g, inside the band climbs
    // was simulated for (full throttle climbs past it); Up, held, tilts the
    // nose toward the keys' 30 degrees down. Judged by armed, climbs and
    // follows-attitude on the run's own frames, so none depends on the spawn
    // height (the placed drone rests on its contact points). follows-attitude counts
    // from the press, the setpoint's 0.5 s ramp included; the headless twin
    // is FlightController.TheToursStagingFromThePilotsKeysPassesArmedClimbsAndFollows.
    t.step("editor", "fly", [&] {
        if (!open()) return;
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        const std::size_t before = scene_now().vehicles.size();
        arm("Phantom 3-class quad");
        click_towards(glm::vec3(at.x, 0.0f, at.z + 1.5f));  // where editor.add_drone placed it
        if (!s.check(scene_now().vehicles.size() == before + 1, "placed", w().panels().status)) return;
        const std::string quad = scene_now().vehicles.back().name;
        const vehicles::ModelType* placed = model_of(quad);
        if (!s.check(placed != nullptr && placed->propulsion.has_value(), "has-chain", quad)) return;
        const vehicles::ModelType m = *placed;
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, quad};
        command(editor::Command::run);
        const editor::PilotPanel& pilot = w().panels().pilot;
        if (!s.check(w().run() != nullptr && pilot.vehicle == quad, "piloted",
                     pilot.vehicle.empty() ? pilot.why_not : "flying " + pilot.vehicle)) {
            command(editor::Command::stop);
            command(editor::Command::undo);
            return;
        }

        const WorldDesc& world = w().documents().world.desc();
        const float density = world.environment.air_density;
        const float gravity = glm::length(world.environment.gravity);
        const auto now_s = [&] {
            const editor::EditorRun* run = w().run();
            return run != nullptr ? static_cast<double>(run->tick()) * static_cast<double>(kBuiltinStepNs) * 1e-9 : 0.0;
        };
        // `n` frames with `keys` held, each recorded as editor.fly records it:
        // the piloted drone's design-frame attitude (+X the nose) and rotors.
        std::vector<end_goal::FlightFrame> frames;
        const auto fly = [&](int n, const FrameInput& keys) -> bool {
            for (int i = 0; i < n; ++i) {
                if (!t.pump(1, [keys](int) { return keys; }, draw)) return false;
                const editor::EditorRun* run = w().run();
                const std::optional<VehicleRef> ref = run != nullptr ? run->vehicle_ref(quad) : std::nullopt;
                if (!ref) return s.check(false, "flying", "the run or the drone went away");
                const Result<const BodyState*> body = run->sim().body(ref->body);
                if (!body) return s.check(false, "flying", body.error().context);
                end_goal::FlightFrame f;
                f.t_s = now_s();
                f.height = (*body)->pos.y;
                f.velocity = (*body)->vel;
                f.attitude = (*body)->orient * m.design_to_principal;
                std::vector<end_goal::RotorProbe> probes;
                for (uint32_t r = 0; r < ref->rotor_count; ++r) {
                    const Result<const vehicles::RotorRow*> row = run->sim().rotor(*ref, r);
                    if (!row) continue;  // armed() names the frame that lacks it
                    probes.push_back(end_goal::probe_rotor(**row, **body));
                    f.rotor_omega.push_back((*row)->omega);
                }
                f.thrust_up = end_goal::vertical_thrust(probes);
                frames.push_back(std::move(f));
            }
            return true;
        };
        const int per_second = static_cast<int>(std::lround(1.0f / kDt));
        FrameInput none;
        FrameInput space;
        space.arm_pressed = true;
        FrameInput page_up;
        page_up.throttle = 1.0f;
        FrameInput up_arrow;
        up_arrow.attitude_pitch = -1.0f;  // Up: the nose down

        if (!fly(per_second * 3 / 2, none)) return;  // disarmed, at rest
        const double arm_s = now_s();
        if (!fly(1, space) || !fly(per_second, none)) return;

        // A close still of the armed Phantom at idle, its props turned by the
        // Run's blade azimuths (L7c2; the lead, 2026-10-27): the first frame
        // drawn in the last half second at idle with two props or more 25
        // degrees or more from the authored pose (tick 0's,
        // editor_placed_drone's; its props have two blades). props-turned
        // names each azimuth. Unselected, so it is drawn in its own colours;
        // the camera and the selection put back. Its frames are recorded and
        // inside the 1.5 s at idle, so the flight's timeline is its twin's.
        int still_frames = 0;
        {
            const OrbitCamera camera = session->camera();
            const editor::Selection selection = w().panels().selection;
            const std::optional<FrameState> on = w().run() != nullptr ? w().run()->state_of(quad) : std::nullopt;
            w().panels().selection = editor::Selection{};
            session->camera().target = on ? on->pos : glm::vec3(at.x, 0.0f, at.z + 1.5f);
            session->camera().yaw = 0.6f;
            session->camera().pitch = 0.5f;
            session->camera().distance = 0.8f;
            if (!fly(2, none)) return;
            still_frames = 2;
            constexpr float kDeg = 0.017453292519943295f;
            uint32_t turned = 0;
            std::string azimuths;
            for (int i = 0; i < per_second / 2 - 2 && turned < 2; ++i) {
                t.snapshot("editor_fly_props");
                if (!fly(1, none)) return;  // the still is the next frame drawn
                ++still_frames;
                const std::span<const float> psi =
                    w().run() != nullptr ? w().run()->blade_azimuth(quad) : std::span<const float>();
                turned = props_turned(psi, 2, 25.0f * kDeg);
                azimuths.clear();
                for (const float p : psi) azimuths += std::format("{}{:.0f}", azimuths.empty() ? "" : ", ", p / kDeg);
            }
            s.check(turned >= 2, "props-turned",
                    std::format("{} of {} props 25 degrees or more from the authored pose; azimuths {} degrees",
                                turned, m.rotors.size(), azimuths));
            session->camera() = camera;
            w().panels().selection = selection;
        }
        if (!fly(per_second / 2 - still_frames, none)) return;  // the rest of the 1.5 s at idle
        const double throttle_up_s = now_s();
        const std::size_t until_up = frames.size();
        const double per_rotor = 1.3 * static_cast<double>(m.body.mass) * static_cast<double>(gravity) /
                                 static_cast<double>(m.rotors.size());
        const vehicles::SteadyPoint hold = vehicles::steady_state_for_thrust(*m.propulsion, per_rotor, density, 0.0,
                                                                            analysis::kDefaultStateOfCharge);
        const double idle_duty = analysis::kDefaultIdleDuty;
        const float target = static_cast<float>((hold.duty - idle_duty) / (1.0 - idle_duty));
        for (int i = 0; i < per_second * 3 && pilot.controls.throttle < target; ++i) {
            if (!fly(1, page_up)) return;
        }
        const int rest = static_cast<int>(std::lround((throttle_up_s + 3.0 - now_s()) * per_second));
        if (!fly(std::max(rest, 0), none)) return;
        const double press_s = now_s();
        if (!fly(per_second * 5 / 2, up_arrow)) return;
        command(editor::Command::stop);

        const Result<vehicles::DutyCommand> idle = vehicles::rotor_omega_for_duty(
            *m.propulsion, analysis::kDefaultIdleDuty, density, analysis::kDefaultStateOfCharge);
        const std::vector<float> idle_command(m.rotors.size(), idle ? idle->omega_cmd : 0.0f);
        const std::vector<end_goal::FlightFrame> before_up(frames.begin(),
                                                           frames.begin() + static_cast<std::ptrdiff_t>(until_up));
        const end_goal::Verdict armed = end_goal::armed(before_up, arm_s, idle_command);
        s.check(armed.ok, "armed", idle ? armed.detail : idle.error().context);
        const end_goal::Verdict climbed =
            end_goal::climbs(frames, throttle_up_s, m.body.mass, gravity, m.rotors.front().radius);
        s.check(climbed.ok, "climbs", climbed.detail);
        const end_goal::Verdict followed =
            end_goal::follows_attitude(frames, press_s, -flight::kTiltMaxDeg * 0.017453292519943295f);
        s.check(followed.ok, "follows-attitude", followed.detail);
        command(editor::Command::undo);
        then(10);
    });


    // The Run-mode wind (L46; L64 (c)): a Phantom climbing in Run; the panel's wind row set to 10 m/s along +x. The wind is
    // the run's (recorded as an input), not the document's, and it moves the drone. The camera follows the drone every
    // frame, so the drone and not only its shadow is in the picture while it drifts.
    t.step("editor", "wind", [&] {
        if (!open()) return;
        const OrbitCamera camera_before = session->camera();
        const glm::vec3 at = scene_now().vehicles.at(0).start.pos;
        const std::size_t before = scene_now().vehicles.size();
        arm("Phantom 3-class quad");
        click_towards(glm::vec3(at.x, 0.0f, at.z + 1.5f));
        if (!s.check(scene_now().vehicles.size() == before + 1, "placed", w().panels().status)) return;
        const std::string quad = scene_now().vehicles.back().name;
        w().panels().selection = editor::Selection{editor::Selection::Kind::object, quad};
        command(editor::Command::run);
        const editor::PilotPanel& pilot = w().panels().pilot;
        if (!s.check(w().run() != nullptr && pilot.vehicle == quad, "piloted",
                     pilot.vehicle.empty() ? pilot.why_not : "flying " + pilot.vehicle)) {
            command(editor::Command::stop);
            command(editor::Command::undo);
            return;
        }
        const auto body_now = [&]() -> std::optional<BodyState> {
            const editor::EditorRun* run = w().run();
            const std::optional<VehicleRef> ref = run != nullptr ? run->vehicle_ref(quad) : std::nullopt;
            if (!ref) return std::nullopt;
            const Result<const BodyState*> body = run->sim().body(ref->body);
            if (!body) return std::nullopt;
            return **body;
        };
        const auto body_vel = [&]() -> glm::vec3 {
            const std::optional<BodyState> b = body_now();
            return b ? b->vel : glm::vec3(0.0f);
        };
        session->camera().distance = 2.0f;
        session->camera().yaw = 0.52f;
        session->camera().pitch = 0.35f;
        const DrawFn follow = [&](const FrameInput& in) -> Result<void> {
            if (const std::optional<BodyState> b = body_now()) session->camera().target = b->pos;
            return draw(in);
        };
        const auto fly = [&](int n, const FrameInput& keys) {
            return t.pump(n, [keys](int) { return keys; }, follow);
        };
        FrameInput none;
        FrameInput space;
        space.arm_pressed = true;
        FrameInput page_up;
        page_up.throttle = 1.0f;
        // 10 m/s and not 6: editor.world saved a 2 m/s wind into this world, so the drift of the second before the set
        // is that wind's drag on the climb, and a drag goes as the square of the relative wind: 6 m/s against 2 is a
        // ratio of 9, short of the check's 10 by design; 10 against 2 is 25.
        const glm::vec3 wind(10.0f, 0.0f, 0.0f);
        const glm::vec3 document = w().documents().world.desc().environment.wind;
        if (!fly(1, space) || !fly(30, none) || !fly(45, page_up)) return;
        // Two windows of a second: the first without the wind is the drift's own (the climb's), the second with it.
        const glm::vec3 v0 = body_vel();
        if (!fly(60, none)) return;
        const glm::vec3 v1 = body_vel();
        w().panels().wind_request = wind;
        w().apply_panels();
        if (!fly(60, none)) return;
        const glm::vec3 v2 = body_vel();
        const editor::EditorRun* run = w().run();
        s.check(run != nullptr && run->wind() == wind && run->wind_sets().size() == 1u &&
                    run->wind_sets()[0].wind == wind && run->wind_sets()[0].tick <= run->tick(),
                "wind-set",
                run != nullptr ? std::format("wind {} {} {}, {} set recorded at tick {} of {}", run->wind().x, run->wind().y,
                                             run->wind().z, run->wind_sets().size(),
                                             run->wind_sets().empty() ? 0u : run->wind_sets()[0].tick, run->tick())
                               : std::string("no run"));
        s.check(w().panels().live_wind == wind, "row-shows-it",
                std::format("the row holds {} {} {}", w().panels().live_wind.x, w().panels().live_wind.y,
                            w().panels().live_wind.z));
        s.check(w().documents().world.desc().environment.wind == document && !w().documents().world.dirty(),
                "not-an-edit", "the world's own wind is as it was and nothing is unsaved");
        // THE DRIFT THRESHOLD, fixed before it was measured (L64 (c)) and not changed since: the second's change of
        // velocity along the wind must be at least 10 times the previous second's (the drift the climb has on its own)
        // and at least 0.05 m/s. At 6 m/s a body of the Phantom's size takes a drag of about 0.5 x 1.2 x 36 x 0.05 x 1 =
        // 1 N on a mass of 1.2 kg: 0.9 m/s^2 for a second, 18 times the floor, which stands for a drag area 18 times smaller.
        const float own = std::abs(v1.x - v0.x);
        const float moved = v2.x - v1.x;
        s.check(moved >= std::max(10.0f * own, 0.05f), "wind-moves-the-drone",
                std::format("{:.3f} m/s along the wind in the second after the set, against {:.3f} m/s of its own "
                            "drift the second before (at least {:.3f})",
                            moved, own, std::max(10.0f * own, 0.05f)));
        t.snapshot("editor_wind");  // the Wind now row at 10 0 0, the drone in the frame, without the title card
        t.sink().set_card("a live wind in Run: set on the row, recorded, not saved.\nThe airflow keeps its start wind.");
        if (!fly(30, none)) return;
        t.sink().set_card({});
        command(editor::Command::stop);
        session->camera() = camera_before;
        command(editor::Command::undo);
        then(10);
    });

    session.reset();  // detaches its panels while the window is still open
    std::error_code ec;
    fs::remove_all(work, ec);
    if (ec) s.note("the editor's work copy was not removed: " + ec.message());
}

// ---------------------------------------------------------------------------
// MAIN FUNCTION 4: THE BODIES (the audit, 2026-11-13; sandbox/bodies_sim.hpp, L68's contact tumbling). A sphere thrown
// along the ground, a cube dropped on a corner, a capsule and a drone-sized hull, each its own shape through Core's
// contact, in one row. Each is judged by what its shape says it does after 8 s (at rest on a face or an edge, or still
// rolling); the same row run again alone, without a window, ends in the same bytes.
// ---------------------------------------------------------------------------
void bodies_chapter(Tour& t) {
    Smoke& s = t.smoke();
    t.step("bodies", "row", [&] {
        Result<std::unique_ptr<BodiesSession>> made = BodiesSession::create();
        if (!s.check(made.has_value(), "starts", made ? "four shapes" : made.error().context)) return;
        BodiesSession& b = **made;
        b.attach(t.sink());
        // Sim seconds per second of the window: 0 while the start pose is held, 0.5 for the first 2 s of the sim (half
        // speed, so the drop and the tumble can be followed), then 1. The checks judge the sim, which is the same sim at
        // any speed: the same steps, drawn more often.
        float rate = 0.0f;
        const DrawFn draw = [&b, &rate](const FrameInput&) { return b.frame(kDt * rate); };
        // The chapter card has named the shapes; nothing here covers the scene. The row at its start pose, held a second
        // so it is seen before anything moves.
        t.pump(30, {}, draw);
        constexpr uint64_t kHalfSpeedSteps = 2000;
        constexpr uint64_t kSettleSteps = 8000;  // 8 s of the sim, as the unit test judges it
        t.sink().set_caption("bodies  -  half speed");
        rate = 0.5f;
        bool vacuous_checked = false;
        while (b.sim().steps() < kSettleSteps && !t.stopped()) {
            if (rate < 1.0f && b.sim().steps() >= kHalfSpeedSteps) {
                rate = 1.0f;
                t.sink().set_caption("bodies  -  real time");
            }
            // A check that cannot fail checks nothing: before the pieces have landed, the cube is not at rest on a face.
            if (!vacuous_checked && b.sim().steps() >= 1500) {
                vacuous_checked = true;
                s.check(!b.sim().verdict(1).ok, "not-vacuous",
                        "the cube at " + std::to_string(b.sim().steps()) + " ms: " + b.sim().verdict(1).detail);
            }
            // A slow dolly in while the shapes tumble: from the whole row to the cube and the capsule close.
            const float along = std::min(1.0f, static_cast<float>(b.sim().steps()) / static_cast<float>(kSettleSteps));
            b.camera().distance = kBodiesStartDistance + (kBodiesEndDistance - kBodiesStartDistance) * along;
            if (!t.pump(1, {}, draw)) return;
        }
        t.poster("bodies");
        t.pump(30, {}, draw);
        for (std::size_t i = 0; i < b.sim().pieces().size(); ++i) {
            std::string name = b.sim().pieces()[i].name;
            std::replace(name.begin(), name.end(), ' ', '-');
            const bodies::Verdict v = b.sim().verdict(i);
            s.check(v.ok, name, v.detail);
        }
        // The same row alone, to the same step: the same bytes (determinism, the project's law).
        Result<bodies::BodiesSim> again = bodies::BodiesSim::create();
        if (!s.check(again.has_value(), "again-starts", again ? "a second row" : again.error().context)) return;
        const Result<void> stepped = again->step(static_cast<uint32_t>(b.sim().steps()));
        s.check(stepped.has_value() && again->bytes() == b.sim().bytes(), "same-bytes",
                stepped ? std::to_string(b.sim().bytes().size()) + " bytes after " +
                              std::to_string(b.sim().steps()) + " ms, twice"
                        : stepped.error().context);
    });
}

// The batch chapter's steps (live_tour_batch.inc): a textual include, since the tour's classes are this file's.
#include "live_tour_batch.inc"

// Clears an earlier run's files so a stale frame never poses as a new one.
// Deletes only names a run writes (plan_sweep in live_smoke.hpp); a folder
// that holds anything else is refused before anything is deleted.
[[nodiscard]] Result<void> sweep(const fs::path& dir, const std::vector<std::string>& owned) {
    std::error_code ec;
    fs::create_directories(dir, ec);
    if (ec) {
        return std::unexpected(Error{Code::io_error, "cannot create " + dir.string() + ": " + ec.message()});
    }
    std::vector<std::string> entries;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
        const std::u8string u8 = it->path().filename().u8string();
        std::string name(u8.begin(), u8.end());
        // Only a plain file can be a run's own; a directory or a link is not.
        std::error_code type_ec;
        if (it->symlink_status(type_ec).type() != fs::file_type::regular) {
            name += "/";
        }
        entries.push_back(std::move(name));
    }
    if (ec) {
        return std::unexpected(Error{Code::io_error, "cannot list " + dir.string() + ": " + ec.message()});
    }
    const Result<std::vector<std::string>> plan = plan_sweep(entries, owned);
    if (!plan) {
        return std::unexpected(Error{plan.error().code, "--out " + dir.string() + " " + plan.error().context});
    }
    for (const std::string& name : *plan) {
        fs::remove(dir / fs::path(std::u8string(name.begin(), name.end())), ec);
        if (ec) {
            return std::unexpected(Error{Code::io_error, "cannot remove the earlier run's " + name + " in " +
                                                             dir.string() + ": " + ec.message()});
        }
    }
    return {};
}

}  // namespace

int run_live_smoke(const TourOptions& options) {
    std::vector<std::string> all_steps;
    for (const StepName& st : kSteps) {
        all_steps.push_back(std::string(st.main) + "." + std::string(st.sub));
    }
    // --only: refused before anything is touched when it names a step the ledger lacks; the run's declared steps are then the chosen ones.
    if (const Result<void> chosen = validate_only(options.only, all_steps); !chosen) {
        std::fprintf(stderr, "spade_sandbox: live smoke: %s\n", chosen.error().context.c_str());
        return 2;
    }
    std::vector<std::string> declared = steps_to_run(options.only, all_steps);
    // Before anything is touched: an injection that could not make the run
    // red is refused, so a red run can never pass by mistake.
    if (const Result<void> valid = validate_injections(options.injections, declared, kKnownOpen); !valid) {
        std::fprintf(stderr, "spade_sandbox: live smoke: %s\n", valid.error().context.c_str());
        return 2;
    }
    std::vector<std::string> owned = owned_names(kMains);
    for (const std::string_view snap : kSnapshots) owned.push_back(std::string(snap) + ".png");
    if (const Result<void> swept = sweep(options.out_dir, owned); !swept) {
        std::fprintf(stderr, "spade_sandbox: live smoke: %s\n", swept.error().context.c_str());
        return 2;
    }
    const fs::path journal_path = options.out_dir / "journal.txt";
    std::ofstream journal(journal_path, std::ios::binary | std::ios::trunc);
    if (!journal) {
        std::fprintf(stderr, "spade_sandbox: live smoke: cannot write %s\n", journal_path.string().c_str());
        return 2;
    }
    // Each line is written and flushed the moment it happens, and echoed, so
    // a crash leaves a true prefix on disk and on the console.
    const Smoke::LineWriter write = [&journal](std::string_view line) {
        journal.write(line.data(), static_cast<std::streamsize>(line.size()));
        journal.put('\n');
        journal.flush();
        std::printf("live-smoke: %.*s\n", static_cast<int>(line.size()), line.data());
        std::fflush(stdout);
    };

    const std::vector<std::string> run_steps = declared;  // what this run runs, for the end-of-run file checks (declared is moved below)
    Smoke smoke(std::move(declared), kKnownOpen, write);
    smoke.note("label " + (options.label.empty() ? std::string("(none)") : options.label));
    for (const Injection& inj : options.injections) {
        if (inj.kind == Injection::Kind::anomaly) {
            smoke.anomaly(inj.target, "injected by --inject");
        }
    }

    // Declared first, so it is destroyed last: the sessions detach from it.
    std::unique_ptr<GlTargetSink> sink;
    // Both scenes are built before the window opens, so a scene that will not
    // build is journalled with no window, and the tour runs what did build.
    spade::Result<std::unique_ptr<DroneSession>> drone = DroneSession::create(options.blur);
    if (!drone) {
        smoke.anomaly("harness/drone-session", drone.error().context);
    }

    // NO VSYNC (L74b, part 7): the tour counts frames at a fixed step, so the display's rate only made it slower.
    // The one step whose length a worker thread's wall time sets turns it back on (WaitsForAWorker).
    sink = open_window(options.width, options.height, /*vsync=*/false);
    if (!sink) {
        // No tour, so no verdict: the journal is left without its END line,
        // and the exit code says the run could not be judged.
        smoke.anomaly("harness/no-window", "the window could not be opened (see above)");
        smoke.note("no window, so the tour did not run and there is no verdict");
        return 2;
    }
    sink->set_fixed_delta(kDt);
    sink->set_scripted_input(true);  // no tooltip or hover from wherever the box's cursor is parked

    Recorder rec(options.out_dir, smoke);
    rec.start(sink->framebuffer_width(), sink->framebuffer_height());
    sink->set_frame_tap([&rec, &sink](const uint8_t* rgba, uint32_t w, uint32_t h) {
        rec.on_frame(rgba, w, h, sink->last_capture_had_text());
    });

    Tour tour(options, *sink, smoke, rec);
    const DrawFn blank = blank_frame(*sink);

    sink->set_card(opening_card(options.label));
    tour.pump(kOpeningFrames, {}, blank);
    sink->set_card({});

    // Each chapter opens with a card naming it (the storyboard's captions).
    const auto wall0 = std::chrono::steady_clock::now();
    const auto chapter = [&](std::string_view card) {
        // Where the video stands as each chapter opens (60 rendered frames make a second of video), and how much wall
        // time the run has taken: the per-chapter times.
        smoke.note(std::format("chapter at {:.1f} s of video, {:.1f} s of wall time: {}",
                               static_cast<double>(tour.frames()) / 60.0,
                               std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count(),
                               card.substr(0, card.find('\n'))));
        sink->set_card(std::string(card));
        tour.pump(kChapterCardFrames, {}, blank);
        sink->set_card({});
    };
    if (drone && !tour.stopped()) {
        chapter("1  The engine\nthe drone on its stand: readouts, attitude, thrust,\nand the same state on the CPU and on Vulkan");
        (*drone)->attach(*sink);
        drone_box(tour, **drone);
    }
    if (drone) {
        drone->reset();  // detaches its panel before the editor attaches
    }
    if (!tour.stopped()) {
        chapter("2  Airflow\nthe air around the library's quad, live at 32^3:\nvortex cores, streamlines, a speed slice");
        airflow_chapter(tour, options.assets_dir, blank);
    }
    if (!tour.stopped()) {
        chapter("3  The editor\nopen a scene, place, select, move, edit, undo, run, save;\nRun air, and a wind set in Run");
        editor_tour(tour, options.assets_dir);
    }
    if (!tour.stopped()) {
        chapter("4  Bodies\nfour shapes through Core's contact: a sphere, a cube, a capsule, a drone-sized hull");
        bodies_chapter(tour);
    }
    if (!tour.stopped()) {
        chapter(batch_card(options.label));
        batch_tour(tour, options.assets_dir);
    }

    // The closing card shows the tour's verdict. Closing ffmpeg comes after it
    // and can still add an anomaly, so the journal's END line is the run's
    // verdict of record.
    sink->set_caption({});
    sink->set_card(closing_card(options.label, smoke.verdict()));
    tour.pump(kClosingFrames, {}, blank);
    sink->set_card({});
    sink->set_frame_tap({});
    rec.finish();
    smoke.note("frames " + std::to_string(tour.frames()) + ", recorded " + std::to_string(rec.video_frames()) +
               " (" + std::to_string(rec.video_frames() / kVideoFps) + " s of video)");

    // What the run leaves behind, checked rather than assumed: ffmpeg given no
    // frames still exits 0, and a poster request can go unanswered.
    (void)smoke.check(rec.video_frames() > 0u, "frames-recorded", std::to_string(rec.video_frames()) + " frames");
    // L64's budget: the whole tour at most 170 s of video.
    (void)smoke.check(rec.video_frames() <= kTourMaxVideoFrames, "tour-length",
                      std::format("{:.1f} s of video (at most {} s)",
                                  static_cast<double>(rec.video_frames()) / static_cast<double>(kVideoFps),
                                  kTourMaxVideoFrames / kVideoFps));
    // The UI font (the editor design's §13): a missing font is announced, so
    // the recording must not quietly show ImGui's built-in one instead.
    (void)smoke.check(sink->ui_font_loaded(), "ui-font",
                      sink->ui_font_loaded() ? "Inter loaded" : "the UI font did not load; see stderr");
    (void)smoke.check(tour.path_watch().offences().empty(), "no-path-on-screen", tour.path_watch().summary());
    if (rec.piped()) {
        std::error_code ec;
        const std::uintmax_t size = fs::file_size(options.out_dir / "tour.mp4", ec);
        (void)smoke.check(!ec && size > 0u, "mp4-written",
                          ec ? "tour.mp4: " + ec.message() : "tour.mp4 " + std::to_string(size) + " bytes");
        // So whatever the script prints can be sent as it is.
        (void)smoke.check(!ec && size < kSendableBytes, "mp4-sendable",
                          "tour.mp4 " + std::to_string(size) + " bytes, the limit " + std::to_string(kSendableBytes));
    }
    for (std::size_t i = 0; i < kMains.size(); ++i) {
        if (!poster_expected(run_steps, kMains[i])) continue;  // --only: a chapter this run did not run owes no poster
        const std::string name = poster_name(static_cast<uint32_t>(i) + 1u, kMains[i]);
        std::error_code ec;
        const std::uintmax_t size = fs::file_size(options.out_dir / name, ec);
        (void)smoke.check(!ec && size > 0u, "poster-" + std::string(kMains[i]),
                          ec ? name + ": " + ec.message() : name + " " + std::to_string(size) + " bytes");
    }

    // The stills (Tour::snapshot) are checked as the posters are: a declared one that was not written is a failure.
    for (const std::string_view snap : kSnapshots) {
        const std::string name = std::string(snap) + ".png";
        std::error_code ec;
        const std::uintmax_t size = fs::file_size(options.out_dir / name, ec);
        if (ec && !missing_still_is_anomaly(options.only)) {
            smoke.note(name + " not written by this run (--only)");
            continue;
        }
        (void)smoke.check(!ec && size > 0u, "still-" + std::string(snap),
                          ec ? name + ": " + ec.message() : name + " " + std::to_string(size) + " bytes");
    }

    const Verdict v = smoke.finish();
    std::printf("\nspade_sandbox: LIVE SMOKE %s -- anomalies %d, known-open %d, unmarked %zu, expired %zu\n",
                v.pass ? "PASSED" : "FAILED", v.anomalies, v.known_open_fired, v.unmarked.size(), v.expired.size());
    std::printf("spade_sandbox:   journal %s\n", journal_path.string().c_str());
    if (rec.mp4_written()) {
        std::printf("spade_sandbox:   video   %s\n", (options.out_dir / "tour.mp4").string().c_str());
    }
    return v.pass ? 0 : 1;
}

}  // namespace spade::sandbox::live
