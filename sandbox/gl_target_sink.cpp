// GlTargetSink -- Plan C task C2. See the header for why nothing windowing
// appears there.
//
// ⭐⭐ THIS FILE COMPILES ON EVERY PLATFORM, INCLUDING ONE WITH NO GL HEADERS.
// SPADE_SANDBOX_HAS_GL guards only the code that TOUCHES GLFW, GL or ImGui.
// The conversion, the frame budget and the refusal path are outside the guard
// on purpose: that is the mitigation the plan names for the windowed sink
// getting no Linux compile coverage. Linux keeps coverage of the logic and
// loses only the calls.
//
// ⚠ AND WHEN THE GUARD IS OFF, CMake LINKS NEITHER GLFW NOR IMGUI into this
// target. That is a decision, not an accident: ImGui's OpenGL3 backend needs GL
// symbols at LINK time even when no GL call of ours is reached, so a
// no-backend Linux link would fail for a window nobody asked it to open. The
// guard removes the references and the link stays clean.
//
// 🔬 HOW THIS REACHES GL, and the answer came from the library rather than from
// preference. ImGui's bundled imgui_impl_opengl3_loader.h resolves
// glGenTextures/glBindTexture/glTexImage2D/glTexParameteri/GL_RGBA/GL_LINEAR
// -- and NOT GL_BGRA, GL_RGB, GL_NEAREST or glTexSubImage2D, because it is
// filtered to what ImGui itself uses. Its header also says, in capitals, that
// it must not be included directly. So the sink uses the SYSTEM GL header, and
// every symbol it needs is GL 1.1, which Windows exports from opengl32 and
// every Linux GL implementation has had since 1997.
//
// Consequences, both measured rather than assumed:
//   * no GL_BGRA  -> the BGRX->RGBA swap is ours; it is bgrx_to_channels<4>,
//                    the SAME statement HeadlessTargetSink uses with <3>.
//   * no glTexSubImage2D in the loader -> glTexImage2D per frame. At sandbox
//                    resolutions the reallocation is free, and the system
//                    header does have glTexSubImage2D, but using the narrower
//                    call keeps this path identical to the one that was probed.

#include "gl_target_sink.hpp"

#include "app_paths.hpp"      // where the fonts are (beside the exe, else the assets folder's)
#include "key_table.hpp"      // the keys the editor reads, by the names a keymap file uses
#include "drone_view.hpp"     // the drone sim box's panel model -- pure, no UI in it
#include "editor_panels.hpp"     // the editor's panel model: its library's thumbnails become textures here
#include "editor_panels_ui.hpp"  // the editor's panels, drawn; the workspace decides

#include <algorithm>
#include <array>
#include <cfloat>   // FLT_MAX, ImFont::CalcTextSizeA's "no wrap"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <system_error>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// ⚠ OUTSIDE THE GL GUARD ON PURPOSE. The user asked for a memory figure, and
// reading it must not depend on whether this build can open a window --
// working_set_bytes() is declared unconditionally in the header, so it has to
// link unconditionally too.
//
// NOMINMAX and WIN32_LEAN_AND_MEAN are set target-scoped in CMake, for the
// reason CMakeLists.txt already records against v1: windows.h's
// unguarded min/max macros shadow GLM's quaternion_exponential.inl.
#ifdef _WIN32
#include <windows.h>
#include <psapi.h>
#endif

#if SPADE_SANDBOX_HAS_GL
#include <GLFW/glfw3.h>  // GLFW_INCLUDE_NONE is set on this target, so no GL arrives with it
#include <GL/gl.h>

// ⚠ GL_CLAMP_TO_EDGE IS GL 1.2, AND WINDOWS SHIPS A GL 1.1 <GL/gl.h>. The
// constant is simply absent there, so this is a compile error on the platform
// the window is most likely to run on -- not a portability nicety. The value is
// the one from the GL registry and has never changed; defining it when the
// header does not is the standard way to use a post-1.1 enum against Microsoft's
// header without pulling in a loader.
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

// THE VIEW'S OFFSCREEN TARGET (§13: the 3D view renders only between the
// panels). The GPU renderer draws into the bound framebuffer at (0, 0) and
// reads gl_FragCoord against its own size, so it cannot be offset into a
// corner of the window; it draws into a framebuffer the view's size instead,
// and that framebuffer's texture is placed in the view like the CPU path's
// image. Framebuffer objects are GL 3.0, absent from Windows' GL 1.1 header and
// from ImGui's loader, so the handful needed are fetched from GLFW, and their
// enums are the registry's, defined where the header lacks them.
#ifndef GL_FRAMEBUFFER
#define GL_FRAMEBUFFER 0x8D40
#endif
#ifndef GL_RENDERBUFFER
#define GL_RENDERBUFFER 0x8D41
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0 0x8CE0
#endif
#ifndef GL_DEPTH_STENCIL_ATTACHMENT
#define GL_DEPTH_STENCIL_ATTACHMENT 0x821A
#endif
#ifndef GL_DEPTH24_STENCIL8
#define GL_DEPTH24_STENCIL8 0x88F0
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#endif
#ifdef _WIN32
#define SPADE_GL_CALL __stdcall
#else
#define SPADE_GL_CALL
#endif

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "ui_theme.hpp"  // the one theme, the fonts, the panels' building blocks (§13)

// key_table.hpp holds GLFW's key codes as numbers so a test can check it without a window: these hold its ends and a few between
// to the macros, so a GLFW that renumbered them would not build.
static_assert(GLFW_KEY_SPACE == 32 && GLFW_KEY_0 == 48 && GLFW_KEY_9 == 57 && GLFW_KEY_A == 65 && GLFW_KEY_Z == 90 &&
                  GLFW_KEY_ESCAPE == 256 && GLFW_KEY_ENTER == 257 && GLFW_KEY_TAB == 258 && GLFW_KEY_BACKSPACE == 259 &&
                  GLFW_KEY_DELETE == 261 && GLFW_KEY_RIGHT == 262 && GLFW_KEY_UP == 265 && GLFW_KEY_PAGE_UP == 266 &&
                  GLFW_KEY_PAGE_DOWN == 267 && GLFW_KEY_HOME == 268 && GLFW_KEY_END == 269 && GLFW_KEY_F1 == 290 &&
                  GLFW_KEY_F12 == 301,
              "key_table.hpp's GLFW key codes");
#endif  // SPADE_SANDBOX_HAS_GL

namespace spade::sandbox {
namespace {

using Clock = std::chrono::steady_clock;

// Timing accumulators. Defined HERE rather than beside the accessors that use
// them, because accept() calls them and sits earlier in the file -- C++ needs
// the declaration first, and the build is the only thing that would have told
// me. A reading pass caught it; the compiler would have, a slot later.
void accumulate(GlTargetSink::Timings& into, const GlTargetSink::Timings& t) {
    into.physics_ms += t.physics_ms;
    into.render_ms += t.render_ms;
    into.convert_ms += t.convert_ms;
    into.upload_ms += t.upload_ms;
    into.ui_ms += t.ui_ms;
    into.swap_ms += t.swap_ms;
    into.total_ms += t.total_ms;
}
[[nodiscard]] GlTargetSink::Timings scale(const GlTargetSink::Timings& t, float k) {
    GlTargetSink::Timings o;
    o.physics_ms = t.physics_ms * k;
    o.render_ms = t.render_ms * k;
    o.convert_ms = t.convert_ms * k;
    o.upload_ms = t.upload_ms * k;
    o.ui_ms = t.ui_ms * k;
    o.swap_ms = t.swap_ms * k;
    o.total_ms = t.total_ms * k;
    return o;
}

#if SPADE_SANDBOX_HAS_GL
// GLFW reports errors through a callback and otherwise returns a bare false,
// so without this a refusal says "could not create window" and nothing about
// why. The message is what the user acts on.
std::string g_last_glfw_error;

void glfw_error_callback(int code, const char* description) {
    g_last_glfw_error = "GLFW error " + std::to_string(code) + ": " +
                        (description != nullptr ? description : "(no description)");
}

// ImTextureID is void* in the vendored pin (v1.91.5-docking) and an integer
// handle in some builds. A C-style cast is the one spelling that is correct
// for both, which is why it is here rather than a static_cast.
ImTextureID as_texture_id(GLuint t) { return (ImTextureID)(std::uintptr_t)t; }

// The editor's library thumbnails as textures (N14b), uploaded again only
// when the library changes: GL_NEAREST, so a tile drawn at whole pixels is
// its PNG pixel for pixel (the tour's thumbnails check), and clamped, so no
// edge texel wraps. An item without a thumbnail gets 0.
void sync_library_textures(editor::EditorPanels& panels, std::vector<GLuint>& textures,
                           std::optional<uint64_t>& generation) {
    if (generation == panels.library_generation && textures.size() == panels.library.size()) return;
    if (!textures.empty()) glDeleteTextures(static_cast<GLsizei>(textures.size()), textures.data());
    textures.assign(panels.library.size(), 0u);
    panels.library_textures.assign(panels.library.size(), 0u);
    for (std::size_t i = 0; i < panels.library.size(); ++i) {
        const std::optional<png::Image>& thumbnail = panels.library[i].thumbnail;
        if (!thumbnail) continue;
        GLuint t = 0;
        glGenTextures(1, &t);
        glBindTexture(GL_TEXTURE_2D, t);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<GLsizei>(thumbnail->width),
                     static_cast<GLsizei>(thumbnail->height), 0, GL_RGBA, GL_UNSIGNED_BYTE, thumbnail->rgba.data());
        textures[i] = t;
        panels.library_textures[i] = static_cast<std::uintptr_t>(t);
    }
    generation = panels.library_generation;
}

// The framebuffer-object entry points the view's offscreen target needs (see
// GL_FRAMEBUFFER above), fetched once the context is current.
struct FramebufferApi {
    void(SPADE_GL_CALL* gen_framebuffers)(GLsizei, GLuint*) = nullptr;
    void(SPADE_GL_CALL* delete_framebuffers)(GLsizei, const GLuint*) = nullptr;
    void(SPADE_GL_CALL* bind_framebuffer)(GLenum, GLuint) = nullptr;
    void(SPADE_GL_CALL* framebuffer_texture_2d)(GLenum, GLenum, GLenum, GLuint, GLint) = nullptr;
    void(SPADE_GL_CALL* gen_renderbuffers)(GLsizei, GLuint*) = nullptr;
    void(SPADE_GL_CALL* delete_renderbuffers)(GLsizei, const GLuint*) = nullptr;
    void(SPADE_GL_CALL* bind_renderbuffer)(GLenum, GLuint) = nullptr;
    void(SPADE_GL_CALL* renderbuffer_storage)(GLenum, GLenum, GLsizei, GLsizei) = nullptr;
    void(SPADE_GL_CALL* framebuffer_renderbuffer)(GLenum, GLenum, GLenum, GLuint) = nullptr;
    GLenum(SPADE_GL_CALL* check_framebuffer_status)(GLenum) = nullptr;

    [[nodiscard]] bool loaded() const noexcept {
        return gen_framebuffers != nullptr && delete_framebuffers != nullptr && bind_framebuffer != nullptr &&
               framebuffer_texture_2d != nullptr && gen_renderbuffers != nullptr && delete_renderbuffers != nullptr &&
               bind_renderbuffer != nullptr && renderbuffer_storage != nullptr &&
               framebuffer_renderbuffer != nullptr && check_framebuffer_status != nullptr;
    }
};

template <class Fn>
void fetch(Fn& fn, const char* name) {
    fn = reinterpret_cast<Fn>(glfwGetProcAddress(name));
}

[[nodiscard]] FramebufferApi load_framebuffer_api() {
    FramebufferApi api;
    fetch(api.gen_framebuffers, "glGenFramebuffers");
    fetch(api.delete_framebuffers, "glDeleteFramebuffers");
    fetch(api.bind_framebuffer, "glBindFramebuffer");
    fetch(api.framebuffer_texture_2d, "glFramebufferTexture2D");
    fetch(api.gen_renderbuffers, "glGenRenderbuffers");
    fetch(api.delete_renderbuffers, "glDeleteRenderbuffers");
    fetch(api.bind_renderbuffer, "glBindRenderbuffer");
    fetch(api.renderbuffer_storage, "glRenderbufferStorage");
    fetch(api.framebuffer_renderbuffer, "glFramebufferRenderbuffer");
    fetch(api.check_framebuffer_status, "glCheckFramebufferStatus");
    return api;
}

// Draws `texture` over the 3D view, behind every panel. A GL framebuffer's
// texture holds its bottom row first, so the GPU path's target is flipped; the
// CPU path's image is uploaded top row first.
void draw_view_image(GLuint texture, const ViewportRect& r, bool bottom_up) {
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const float sx = scale.x > 0.0f ? scale.x : 1.0f;
    const float sy = scale.y > 0.0f ? scale.y : 1.0f;
    const ImVec2 p0(static_cast<float>(r.x) / sx, static_cast<float>(r.y) / sy);
    const ImVec2 p1(static_cast<float>(r.x + r.width) / sx, static_cast<float>(r.y + r.height) / sy);
    ImGui::GetBackgroundDrawList()->AddImage(as_texture_id(texture), p0, p1,
                                             bottom_up ? ImVec2(0.0f, 1.0f) : ImVec2(0.0f, 0.0f),
                                             bottom_up ? ImVec2(1.0f, 0.0f) : ImVec2(1.0f, 1.0f));
}

// The gizmo's lines over the 3D view: on the same background list as its
// image and after it, so over the scene and under every panel.
void draw_view_lines(const std::vector<editor::GizmoLine>& lines, const ViewportRect& r) {
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const float sx = scale.x > 0.0f ? scale.x : 1.0f;
    const float sy = scale.y > 0.0f ? scale.y : 1.0f;
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    for (const editor::GizmoLine& g : lines) {
        const ImVec2 a((static_cast<float>(r.x) + g.a.x) / sx, (static_cast<float>(r.y) + g.a.y) / sy);
        const ImVec2 b((static_cast<float>(r.x) + g.b.x) / sx, (static_cast<float>(r.y) + g.b.y) / sy);
        dl->AddLine(a, b, ui::axis_colour(g.axis, g.hot), g.hot ? 3.0f : 2.0f);
    }
}

// Where the UI font is: beside the executable, where the build puts it, else the assets folder's, where the installer
// does (app_paths.hpp, L73a). Not the working directory: the sandbox is launched from anywhere.
std::filesystem::path font_folder() {
    std::error_code ec;
    const std::filesystem::path exe = app::executable_dir();
    return app::fonts_dir(exe, app::resolve_assets({}, exe, std::filesystem::current_path(ec)));
}
#endif

}  // namespace

// ---------------------------------------------------------------------------
// Impl -- every windowing type lives here and nowhere else.
// ---------------------------------------------------------------------------
struct GlTargetSink::Impl {
    GlTargetSink::Options options;

    // Outside the GL guard on purpose: the conversion buffer and the frame
    // clock are the logic that must keep compiling where there is no GL.
    std::vector<uint8_t> rgba;
    Clock::time_point last_frame = Clock::now();
    float dt = 0.0f;
    uint64_t presented = 0;
    uint32_t fb_width = 0;
    uint32_t fb_height = 0;
    // The 3D view: the dock's centre as the last overlay laid it out, or the
    // whole framebuffer until one has (viewport()). The whole framebuffer too
    // when the GPU path has no offscreen target (view_target_failed).
    ViewportRect view;
    bool view_laid_out = false;
    bool view_target_failed = false;

    // Outside the GL guard with the rest of the logic. A WINDOWED mean for the
    // HUD (a per-frame readout is unreadable) and a LIFETIME mean for the exit
    // summary, so the number does not depend on when somebody happened to look.
    float pending_render_ms = 0.0f;
    float pending_physics_ms = 0.0f;
    GlTargetSink::Timings win_sum;
    uint32_t win_count = 0;
    GlTargetSink::Timings win_avg;
    GlTargetSink::Timings life_sum;

    // The live smoke's hooks; see the header.
    float fixed_dt = 0.0f;
    bool scripted = false;  // set_scripted_input()
    std::string caption;
    std::string card;
    GlTargetSink::FrameTap tap;
    bool capture_armed = false;
    std::vector<uint8_t> readback;

#if SPADE_SANDBOX_HAS_GL
    GLFWwindow* window = nullptr;
    GLuint texture = 0;
    uint32_t texture_width = 0;
    uint32_t texture_height = 0;
    bool imgui_ready = false;
    bool dragging = false;
    double last_cursor_x = 0.0;
    double last_cursor_y = 0.0;
    float scroll_accum = 0.0f;
    bool show_help = true;
    bool help_drawn = false;  // the last overlay drew the legend
    bool f1_was_down = false;
    bool capture_without_text = false;  // the armed capture leaves the caption and the card out
    bool text_drawn = false;            // the frame being drawn has the caption or the card on it
    bool captured_text = false;         // the last captured frame did
    bool esc_was_down = false;  // Esc closes on its press, not while it is held (the editor's prompt toggles on it)
    bool f2_was_down = false;  // reset layout
    // The GPU path's offscreen target, the view's size (begin_gpu_frame()).
    FramebufferApi fbo_api;
    GLuint view_fbo = 0;
    GLuint view_color = 0;
    GLuint view_depth = 0;
    uint32_t view_fbo_width = 0;
    uint32_t view_fbo_height = 0;
    // Edges. Every one of these exists because glfwGetKey and
    // glfwGetMouseButton report a STATE and a scene needs an EVENT.
    bool last_left_down = false;
    bool del_was_down = false;
    bool dup_was_down = false;
    bool frame_was_down = false;  // F
    bool w_was_down = false;      // W, the gizmo's move tool
    bool e_was_down = false;      // E, its rotate tool
    bool level_was_down = false;  // R
    bool arm_was_down = false;    // Space
    std::array<bool, keys::kKeyTable.size()> key_was_down{};  // the editor's keys, last frame (key_table.hpp)
    // Non-owning. The application owns the model and outlives the sink;
    // the sink only reads and writes it while drawing a panel.
    DronePanelModel* drone = nullptr;
    editor::EditorPanels* editor = nullptr;
    // The editor's library thumbnails as textures (N14b), one per item (0 for
    // none), and the library generation they were uploaded for.
    std::vector<GLuint> library_textures;
    std::optional<uint64_t> library_generation;

    // The HUD's status line ("" for none) and its tone; see set_status_line().
    std::string status_line;
    bool status_warning = false;
    // The editor's gizmo, in the view's pixels; see set_view_lines().
    std::vector<editor::GizmoLine> view_lines;

    // The docked layout last built, rebuilt when the scene on screen changes
    // panels (the live smoke tours several scenes in one window), and whether
    // the UI font loaded (ui_theme.hpp; announced when it did not, L6).
    ui::Layout layout_built = ui::Layout::none;
    bool layout_ever_built = false;
    bool ui_font_loaded = false;

    ~Impl() {
        // Teardown in creation-reverse order, and each step guarded by the flag
        // that records whether it actually happened. A create() that failed
        // halfway must not tear down what it never built.
        if (imgui_ready) {
            ImGui_ImplOpenGL3_Shutdown();
            ImGui_ImplGlfw_Shutdown();
            ImGui::DestroyContext();
        }
        if (texture != 0) {
            glDeleteTextures(1, &texture);
        }
        if (view_fbo != 0) fbo_api.delete_framebuffers(1, &view_fbo);
        if (view_depth != 0) fbo_api.delete_renderbuffers(1, &view_depth);
        if (view_color != 0) glDeleteTextures(1, &view_color);
        if (!library_textures.empty()) {
            glDeleteTextures(static_cast<GLsizei>(library_textures.size()), library_textures.data());  // 0s are skipped
        }
        if (window != nullptr) {
            glfwDestroyWindow(window);
        }
        glfwTerminate();
    }
#endif
};

bool GlTargetSink::backend_available() noexcept {
#if SPADE_SANDBOX_HAS_GL
    return true;
#else
    return false;
#endif
}

std::unique_ptr<GlTargetSink> GlTargetSink::create(const Options& options, std::string* why_not,
                                                   app::WindowFailure* kind) {
    const auto refuse = [why_not, kind](std::string reason,
                                        app::WindowFailure why = app::WindowFailure::other) -> std::unique_ptr<GlTargetSink> {
        if (why_not != nullptr) {
            *why_not = std::move(reason);
        }
        if (kind != nullptr) *kind = why;
        return nullptr;
    };

#if !SPADE_SANDBOX_HAS_GL
    (void)options;  // read only by the windowing branch below
    // ⚠ THE REFUSAL NAMES THE CAUSE AND THE FIX. "No window" on its own sends
    // the reader to look for a crash; this sends them to the configure line
    // that produced the binary they are holding.
    return refuse(
        "this build has no windowing backend. GLFW was configured without one because no X11 "
        "development headers were found at configure time (SPADE_GLFW_HAS_BACKEND=0), so a window "
        "cannot be opened by this binary at all. Use --headless, or reconfigure on a machine with "
        "X11 development packages present.");
#else
    if (options.width == 0u || options.height == 0u) {
        return refuse("window width and height must both be non-zero");
    }

    auto impl = std::make_unique<Impl>();
    impl->options = options;
    impl->show_help = options.show_help_overlay;

    glfwSetErrorCallback(glfw_error_callback);
    g_last_glfw_error.clear();
    if (glfwInit() != GLFW_TRUE) {
        // The most likely real-world instance: a backend was compiled in, but
        // there is no display to talk to (ssh with no X forwarding, a service
        // account, a CI runner). That is a DIFFERENT failure from having no
        // backend compiled in, and the two need different answers.
        return refuse("GLFW could not initialise, which usually means there is no display available "
                      "to this process. " +
                          (g_last_glfw_error.empty() ? std::string("(GLFW reported no detail.)")
                                                     : g_last_glfw_error),
                      app::WindowFailure::no_display);
    }

    // ⚠ 4.3, NOT 3.3, AND THE REASON IS THE GPU RENDER PATH. GlRenderer's whole
    // mechanism rests on shader storage buffers, which are GL 4.3 -- ask for
    // 3.3 here and the renderer correctly REFUSES on a machine that would have
    // run it perfectly well. The context is the thing that has to be right;
    // the refusal was working as designed.
    //
    // ImGui's GLSL 330 backend runs unchanged on a 4.3 core context -- v1 asks
    // for exactly 4.3 and drives the same ImGui-less GL fine. Requesting it up
    // front makes an unsupported driver fail HERE with a clear message rather
    // than later inside a shader compile nobody is reading.
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif

    impl->window = glfwCreateWindow(static_cast<int>(options.width), static_cast<int>(options.height),
                                    options.title.c_str(), nullptr, nullptr);
    if (impl->window == nullptr) {
        return refuse("could not create a window. " +
                      (g_last_glfw_error.empty()
                           ? std::string("GLFW reported no detail; an OpenGL 3.3 core context may "
                                         "not be available on this driver.")
                           : g_last_glfw_error),
                      app::WindowFailure::no_opengl);
    }

    glfwMakeContextCurrent(impl->window);
    glfwSwapInterval(options.vsync ? 1 : 0);
    // The view's offscreen target needs GL 3.0's framebuffer objects. Without
    // them the GPU path draws over the whole window, as it did before the
    // docked panels, and says so (L6).
    impl->fbo_api = load_framebuffer_api();
    if (!impl->fbo_api.loaded()) {
        impl->view_target_failed = true;
        std::fprintf(stderr,
                     "spade_sandbox: this GL context lacks framebuffer objects, so the 3D view fills the window "
                     "behind the panels instead of sitting between them\n");
    }
    glfwSetWindowUserPointer(impl->window, impl.get());
    glfwSetScrollCallback(impl->window, [](GLFWwindow* w, double, double yoffset) {
        // Accumulated rather than read live: a scroll can arrive several times
        // between two polls, and sampling the last one loses the rest.
        auto* self = static_cast<Impl*>(glfwGetWindowUserPointer(w));
        if (self != nullptr) {
            self->scroll_accum += static_cast<float>(yoffset);
        }
    });

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    // §13: docked panels, one theme, one UI font. The font is loaded from
    // beside the executable (the build copies assets/fonts there); a missing
    // font is announced here and in the HUD, never swapped silently (L6).
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    ui::apply_theme();
    impl->ui_font_loaded = ui::load_fonts(font_folder());
    if (!impl->ui_font_loaded) {
        std::fprintf(stderr, "spade_sandbox: %s\n", ui::fonts().missing.c_str());
    }
    // ⛔ NO imgui.ini. ImGui persists window layout to the PROCESS'S WORKING
    // DIRECTORY by default, which for a developer tool launched from a repo
    // root means dropping an untracked file into a SHARED CHECKOUT -- it
    // appeared in every session's `git status` the first time this window ran,
    // which is how I found it.
    //
    // ⭐ Disabled rather than gitignored: a gitignore hides the symptom for
    // this repo and leaves the tool littering every other directory anyone
    // runs it from. And there is nothing here worth persisting -- SL15b's
    // "deliberately dumb shell" has exactly one overlay and no layout a user
    // could have arranged.
    ImGui::GetIO().IniFilename = nullptr;
    if (!ImGui_ImplGlfw_InitForOpenGL(impl->window, true)) {
        return refuse("ImGui's GLFW backend failed to initialise.");
    }
    if (!ImGui_ImplOpenGL3_Init("#version 330")) {
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        return refuse("ImGui's OpenGL3 backend failed to initialise, which usually means the driver "
                      "did not provide an OpenGL 3.3 core context.",
                      app::WindowFailure::no_opengl);
    }
    impl->imgui_ready = true;

    glGenTextures(1, &impl->texture);
    glBindTexture(GL_TEXTURE_2D, impl->texture);
    // GL_LINEAR both ways: the frame is presented at or near 1:1, and GL_NEAREST
    // is not in the set the loader probe confirmed. Clamping stops the edge
    // texels wrapping when the framebuffer and texture disagree by a pixel
    // during a resize.
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    int fbw = 0, fbh = 0;
    glfwGetFramebufferSize(impl->window, &fbw, &fbh);
    impl->fb_width = static_cast<uint32_t>(std::max(fbw, 1));
    impl->fb_height = static_cast<uint32_t>(std::max(fbh, 1));
    impl->last_frame = Clock::now();

    if (why_not != nullptr) {
        why_not->clear();
    }
    return std::unique_ptr<GlTargetSink>(new GlTargetSink(std::move(impl)));
#endif
}

GlTargetSink::GlTargetSink(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
GlTargetSink::~GlTargetSink() = default;

FrameInput GlTargetSink::poll() {
    FrameInput in;
#if SPADE_SANDBOX_HAS_GL
    const auto now = Clock::now();
    impl_->dt = std::chrono::duration<float>(now - impl_->last_frame).count();
    impl_->last_frame = now;
    // A first frame after a stall (a breakpoint, a swapped-out process) would
    // otherwise teleport the camera by dt * speed. Bounded, not averaged: an
    // average hides the stall, a bound just refuses to act on it.
    impl_->dt = std::clamp(impl_->dt, 0.0f, 0.1f);
    // A scripted tour asks for a fixed step, so it moves the same on any
    // machine however long a frame really took (set_fixed_delta).
    if (impl_->fixed_dt > 0.0f) {
        impl_->dt = impl_->fixed_dt;
    }

    glfwPollEvents();

    int fbw = 0, fbh = 0;
    glfwGetFramebufferSize(impl_->window, &fbw, &fbh);
    impl_->fb_width = static_cast<uint32_t>(std::max(fbw, 1));
    impl_->fb_height = static_cast<uint32_t>(std::max(fbh, 1));

    const ImGuiIO& io = ImGui::GetIO();
    in.ui_captured_mouse = io.WantCaptureMouse;
    in.ui_captured_keyboard = io.WantCaptureKeyboard;

    // ORBIT IS ON THE RIGHT BUTTON NOW. It was on the left until the builder
    // arrived, and it could not stay there: left-drag cannot both orbit the
    // camera and move an object, and whichever one it does the other becomes
    // unreachable. Right orbits, left selects and drags -- the convention
    // every tool in this category settled on, adopted rather than invented.
    double cx = 0.0, cy = 0.0;
    glfwGetCursorPos(impl_->window, &cx, &cy);
    if (impl_->scripted) cx = cy = -1.0e6;  // a scripted run: the real cursor is nowhere

    // CURSOR POSITION IS IN WINDOW COORDINATES AND THE PICKER NEEDS
    // FRAMEBUFFER ONES. On a HiDPI display the two differ by the content
    // scale, so handing the raw cursor to a ray built for the framebuffer
    // gives a picker that is off by that factor -- correct on the author's
    // display and wrong on the user's, which is the worst way to be wrong.
    int ww = 0, wh = 0;
    glfwGetWindowSize(impl_->window, &ww, &wh);
    const float sx = ww > 0 ? static_cast<float>(impl_->fb_width) / static_cast<float>(ww) : 1.0f;
    const float sy = wh > 0 ? static_cast<float>(impl_->fb_height) / static_cast<float>(wh) : 1.0f;
    // And the view is not the whole framebuffer (§13): the scene renders only
    // between the panels, so the picker's pixel is measured from the view's
    // corner, at the view's size (viewport()).
    const glm::vec2 cursor = viewport().relative(glm::vec2(static_cast<float>(cx) * sx, static_cast<float>(cy) * sy));
    in.mouse_x = cursor.x;
    in.mouse_y = cursor.y;

    const bool rdown = glfwGetMouseButton(impl_->window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    // The drone scene has nothing for the left button to select or move, so
    // there EITHER button orbits.
    const bool orbit_down =
        rdown || (impl_->drone != nullptr &&
                  glfwGetMouseButton(impl_->window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
    if (orbit_down && !io.WantCaptureMouse) {
        if (impl_->dragging) {
            in.orbit_dx = static_cast<float>(cx - impl_->last_cursor_x);
            in.orbit_dy = static_cast<float>(cy - impl_->last_cursor_y);
        }
        impl_->dragging = true;
    } else {
        impl_->dragging = false;
    }

    // The left button as THREE signals. The edge is what selects or places;
    // the level is what continues a drag; the release ends it. Deriving all
    // three from one level test is how a drag re-picks every frame and the
    // object under the cursor swaps mid-move.
    const bool ldown = glfwGetMouseButton(impl_->window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    if (!io.WantCaptureMouse) {
        in.left_down = ldown;
        in.left_click = ldown && !impl_->last_left_down;
    }
    // THE RELEASE IS REPORTED EVEN WHEN THE UI HAS THE MOUSE, and that is
    // deliberate: a drag that starts in the scene and ends over a panel must
    // still END. Suppressing it leaves the drag latched and the object follows
    // the cursor after the button is up.
    in.left_release = !ldown && impl_->last_left_down;
    impl_->last_left_down = ldown;

    impl_->last_cursor_x = cx;
    impl_->last_cursor_y = cy;

    in.dolly = io.WantCaptureMouse ? 0.0f : impl_->scroll_accum;
    impl_->scroll_accum = 0.0f;

    if (!io.WantCaptureKeyboard) {
        const auto held = [this](int key) {
            return glfwGetKey(impl_->window, key) == GLFW_PRESS ? 1.0f : 0.0f;
        };
        // Ctrl is read FIRST because it changes what D means. Without this,
        // Ctrl+D duplicates the selection AND pans the camera right in the
        // same frame -- a shortcut that quietly does a second thing.
        const bool ctrl = glfwGetKey(impl_->window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
                          glfwGetKey(impl_->window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
        // In the editor, as in Unity and Unreal, WASD/QE fly the camera only
        // while the right button is held; with it up, W and E pick the
        // gizmo's tool. Elsewhere they always fly.
        const bool fly = impl_->editor == nullptr || rdown;
        in.move_forward = fly ? held(GLFW_KEY_W) - held(GLFW_KEY_S) : 0.0f;
        in.move_right = fly ? (ctrl ? 0.0f : held(GLFW_KEY_D)) - held(GLFW_KEY_A) : 0.0f;
        in.move_up = fly ? held(GLFW_KEY_E) - held(GLFW_KEY_Q) : 0.0f;
        // The editor's tool keys, delete, duplicate, frame and the pilot's keys are the KEYMAP's (the keyboard block below); only the
        // drone box, which has no keymap, keeps its fixed ones.
        if (impl_->editor == nullptr) {
            const bool w_key = !fly && held(GLFW_KEY_W) > 0.0f;
            in.tool_move_pressed = w_key && !impl_->w_was_down;
            impl_->w_was_down = w_key;
            const bool e_key = !fly && held(GLFW_KEY_E) > 0.0f;
            in.tool_rotate_pressed = e_key && !impl_->e_was_down;
            impl_->e_was_down = e_key;
        }
        in.snap_held = ctrl;
        // EDGE-TRIGGERED, not level. glfwGetKey reports the key as HELD for
        // every frame it is down, so a level test would fire ~60 times per
        // press and the overlay could only ever end up in one state. This is
        // the same shape as a latched warning being re-raised per tick: the
        // input is an EVENT and the API reports a STATE.
        const bool f1 = glfwGetKey(impl_->window, GLFW_KEY_F1) == GLFW_PRESS;
        if (f1 && !impl_->f1_was_down) {
            toggle_help();
        }
        impl_->f1_was_down = f1;
        // F2 puts the panels back where the default layout has them (§13's
        // "Reset layout"), for a user who has undocked or moved them.
        const bool f2 = glfwGetKey(impl_->window, GLFW_KEY_F2) == GLFW_PRESS;
        if (f2 && !impl_->f2_was_down) {
            reset_layout();
        }
        impl_->f2_was_down = f2;

        if (impl_->editor == nullptr) {
        // Delete removes the selection; Ctrl+D duplicates it. Both edges, for
        // the reason stated above -- a level-triggered delete empties the
        // scene in one keypress because it fires every frame the key is down.
        const bool del = glfwGetKey(impl_->window, GLFW_KEY_DELETE) == GLFW_PRESS ||
                         glfwGetKey(impl_->window, GLFW_KEY_BACKSPACE) == GLFW_PRESS;
        in.delete_pressed = del && !impl_->del_was_down;
        impl_->del_was_down = del;

        const bool dup = ctrl && glfwGetKey(impl_->window, GLFW_KEY_D) == GLFW_PRESS;
        in.duplicate_pressed = dup && !impl_->dup_was_down;
        impl_->dup_was_down = dup;
        // F frames the selection (the editor's "Frame selected"), an edge too.
        const bool frame_key = glfwGetKey(impl_->window, GLFW_KEY_F) == GLFW_PRESS;
        in.frame_pressed = frame_key && !impl_->frame_was_down;
        impl_->frame_was_down = frame_key;

        // The drone's attitude keys, mapped like a stick (orbit_camera.hpp's
        // FrameInput states the signs): Up pushes the nose down.
        in.attitude_pitch = held(GLFW_KEY_DOWN) - held(GLFW_KEY_UP);
        in.attitude_roll = held(GLFW_KEY_RIGHT) - held(GLFW_KEY_LEFT);
        in.attitude_yaw = held(GLFW_KEY_Z) - held(GLFW_KEY_X);
        const bool level = glfwGetKey(impl_->window, GLFW_KEY_R) == GLFW_PRESS;
        in.level_pressed = level && !impl_->level_was_down;
        impl_->level_was_down = level;
        // The editor's pilot (N17): Space arms, an edge; PageUp/PageDown move
        // the throttle.
        const bool arm = glfwGetKey(impl_->window, GLFW_KEY_SPACE) == GLFW_PRESS;
        in.arm_pressed = arm && !impl_->arm_was_down;
        impl_->arm_was_down = arm;
        in.throttle = held(GLFW_KEY_PAGE_UP) - held(GLFW_KEY_PAGE_DOWN);
        }
    }
    // THE EDITOR'S KEYS, by the names a keymap file uses (key_table.hpp), for editor_input.hpp to resolve through the keymap: the keys held
    // and the ones that went down this frame, the modifiers and the right button. The state is read every frame, even while a panel has
    // the keyboard, so a key held through a text field is not a fresh press when the field lets go; nothing is reported while one has it.
    if (impl_->editor != nullptr) {
        const auto state = [this](int key) { return glfwGetKey(impl_->window, key) == GLFW_PRESS; };
        const bool report = !io.WantCaptureKeyboard;
        for (std::size_t i = 0; i < keys::kKeyTable.size(); ++i) {
            const bool down = state(keys::kKeyTable[i].glfw);
            if (report && down) {
                in.keyboard.down.emplace_back(keys::kKeyTable[i].name);
                if (!impl_->key_was_down[i]) in.keyboard.pressed.emplace_back(keys::kKeyTable[i].name);
            }
            impl_->key_was_down[i] = down;
        }
        if (report) {
            in.keyboard.ctrl = state(GLFW_KEY_LEFT_CONTROL) || state(GLFW_KEY_RIGHT_CONTROL);
            in.keyboard.shift = state(GLFW_KEY_LEFT_SHIFT) || state(GLFW_KEY_RIGHT_SHIFT);
            in.keyboard.alt = state(GLFW_KEY_LEFT_ALT) || state(GLFW_KEY_RIGHT_ALT);
            in.keyboard.right_button = rdown;
        }
    }
    // Esc closes, because a tool you cannot leave with the key everyone
    // reaches for reads as hung.
    const bool esc = glfwGetKey(impl_->window, GLFW_KEY_ESCAPE) == GLFW_PRESS;
    if (esc && !impl_->esc_was_down) {
        glfwSetWindowShouldClose(impl_->window, GLFW_TRUE);
    }
    impl_->esc_was_down = esc;
    in.want_close = glfwWindowShouldClose(impl_->window) == GLFW_TRUE;
#endif
    return in;
}

void GlTargetSink::accept(const spade::render::RenderTarget& target) {
    // EVERY PHASE IS TIMED SEPARATELY, because a frame rate is a sum and a sum
    // is not a diagnosis. See the header for why swap_ms must be read first.
    Timings t;
    t.render_ms = impl_->pending_render_ms;   // handed in by the application
    t.physics_ms = impl_->pending_physics_ms;
    const auto t0 = Clock::now();

    // OUTSIDE THE GUARD: the conversion is the logic, and it is the same
    // statement the headless sink runs. This is the line that keeps the Linux
    // gate's compile coverage meaningful.
    bgrx_to_channels<4u>(target, impl_->rgba);
    const auto t1 = Clock::now();

#if SPADE_SANDBOX_HAS_GL
    glBindTexture(GL_TEXTURE_2D, impl_->texture);
    // glTexImage2D per frame rather than glTexSubImage2D: the latter is absent
    // from the loader the probe measured. ⚠ THIS REALLOCATES THE TEXTURE EVERY
    // FRAME, which is a driver-side allocation per frame -- upload_ms exists
    // specifically so that cost is VISIBLE rather than assumed either way.
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<GLsizei>(target.width),
                 static_cast<GLsizei>(target.height), 0, GL_RGBA, GL_UNSIGNED_BYTE,
                 impl_->rgba.data());
    impl_->texture_width = target.width;
    impl_->texture_height = target.height;
    glBindTexture(GL_TEXTURE_2D, 0);
    const auto t2 = Clock::now();

    glViewport(0, 0, static_cast<GLsizei>(impl_->fb_width), static_cast<GLsizei>(impl_->fb_height));
    glClearColor(0.05f, 0.05f, 0.07f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    // THE FRAME IS DRAWN BY IMGUI'S OWN DRAW LIST, not by a quad of ours.
    // ⭐ That is why this file needs no shader, no VAO and no vertex buffer:
    // ImGui already has a textured-quad pipeline and it is already verified.
    // The image was rendered at the view's size and goes in the view (§13).
    draw_view_image(impl_->texture, viewport(), false);
    draw_view_lines(impl_->view_lines, viewport());

    draw_overlay();

    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    tap_frame();
    const auto t3 = Clock::now();

    glfwSwapBuffers(impl_->window);
    const auto t4 = Clock::now();

    const auto ms = [](Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<float, std::milli>(b - a).count();
    };
    t.convert_ms = ms(t0, t1);
    t.upload_ms = ms(t1, t2);
    t.ui_ms = ms(t2, t3);
    t.swap_ms = ms(t3, t4);
#else
    t.convert_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
#endif
    // total is the SUM OF THE PARTS, deliberately, rather than a wall-clock
    // span across accept(): a wall-clock total would silently absorb anything
    // that is not one of the five, and then the parts would not add up and
    // nobody would know which was wrong.
    t.total_ms = t.physics_ms + t.render_ms + t.convert_ms + t.upload_ms + t.ui_ms + t.swap_ms;

    accumulate(impl_->win_sum, t);
    accumulate(impl_->life_sum, t);
    if (++impl_->win_count >= 30u) {
        impl_->win_avg = scale(impl_->win_sum, 1.0f / static_cast<float>(impl_->win_count));
        impl_->win_sum = Timings{};
        impl_->win_count = 0u;
    }
    ++impl_->presented;
}

bool GlTargetSink::should_close() const noexcept {
#if SPADE_SANDBOX_HAS_GL
    return glfwWindowShouldClose(impl_->window) == GLFW_TRUE;
#else
    return true;
#endif
}

bool GlTargetSink::wait_events(double timeout_s) noexcept {
#if SPADE_SANDBOX_HAS_GL
    if (!(timeout_s > 0.0)) return false;
    const auto from = Clock::now();
    glfwWaitEventsTimeout(timeout_s);
    // GLFW does not say which ended the wait; an end well before the time is an event. The margin is the timer's
    // granularity (Windows' is about 1 ms, and a wait can end a hair early).
    return std::chrono::duration<double>(Clock::now() - from).count() < timeout_s - 0.005;
#else
    (void)timeout_s;
    return false;
#endif
}

void GlTargetSink::keep_open() noexcept {
#if SPADE_SANDBOX_HAS_GL
    glfwSetWindowShouldClose(impl_->window, GLFW_FALSE);
#endif
}

void GlTargetSink::note_render_ms(float ms) noexcept { impl_->pending_render_ms = ms; }
void GlTargetSink::note_physics_ms(float ms) noexcept { impl_->pending_physics_ms = ms; }

GlTargetSink::Timings GlTargetSink::average_timings() const noexcept { return impl_->win_avg; }

GlTargetSink::Timings GlTargetSink::lifetime_timings() const noexcept {
    if (impl_->presented == 0u) {
        return Timings{};
    }
    return scale(impl_->life_sum, 1.0f / static_cast<float>(impl_->presented));
}

GlTargetSink::GlInfo GlTargetSink::gl_info() const {
    GlInfo info;
#if SPADE_SANDBOX_HAS_GL
    const auto str = [](GLenum name) -> std::string {
        const GLubyte* p = glGetString(name);
        return p != nullptr ? std::string(reinterpret_cast<const char*>(p)) : std::string{};
    };
    info.renderer = str(GL_RENDERER);
    info.version = str(GL_VERSION);
    info.vendor = str(GL_VENDOR);
#endif
    return info;
}

void GlTargetSink::draw_overlay() {
#if SPADE_SANDBOX_HAS_GL
    // THE DOCKSPACE (§13): the scene's panels dock at the sides, and its
    // pass-through centre is the viewport, where the scene shows and takes the
    // camera's input. The default layout is rebuilt whenever the scene on
    // screen changes panels; nothing is saved (no imgui.ini), so a restart
    // restores it.
    const ui::Layout layout = impl_->editor != nullptr  ? ui::Layout::editor
                              : impl_->drone != nullptr ? ui::Layout::drone
                                                        : ui::Layout::none;
    const ImGuiID dockspace = ImGui::GetID(ui::kDockspace);
    if (!impl_->layout_ever_built || layout != impl_->layout_built) {
        ui::build_layout(dockspace, layout);
        impl_->layout_built = layout;
        impl_->layout_ever_built = true;
    }
    ImGui::DockSpaceOverViewport(dockspace, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);

    // THE VIEW FOR THE NEXT FRAME: the centre this layout leaves, in
    // framebuffer pixels. Sessions render at its size and the cursor is
    // measured from its corner (viewport()). One frame behind a panel being
    // dragged wider, which a still never shows.
    {
        ImVec2 at;
        ImVec2 size;
        ui::viewport_rect(dockspace, at, size);
        const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
        impl_->view = viewport_in_framebuffer(glm::vec2(at.x, at.y), glm::vec2(size.x, size.y),
                                              glm::vec2(scale.x, scale.y), impl_->fb_width, impl_->fb_height);
        impl_->view_laid_out = true;
    }

    impl_->help_drawn = false;
    if (impl_->show_help) {
        // THE HUD: the one floating window (§13), as minimal as Unity's and
        // Unreal's overlays. One stats line -- the instrumentation the user
        // asked for, memory beside the fps -- then two folded sections: where
        // the frame went, and the controls. In the viewport's lower left,
        // clear of the panels and the smoke's caption. F1 hides it all, and
        // help_drawn() reports whether the stats line was drawn.
        ImVec2 at;
        ImVec2 size;
        ui::viewport_rect(dockspace, at, size);
        ImGui::SetNextWindowPos(ImVec2(at.x + 3.0f * ui::kBase, at.y + size.y - 3.0f * ui::kBase), ImGuiCond_Always,
                                ImVec2(0.0f, 1.0f));
        ImGui::SetNextWindowBgAlpha(ui::kHudAlpha);
        if (ImGui::Begin("##hud", nullptr, ui::kHudFlags)) {
            const Timings a = impl_->win_avg;
            const double mb = static_cast<double>(working_set_bytes()) / (1024.0 * 1024.0);
            if (!impl_->ui_font_loaded) {
                ui::status_text(ui::fonts().missing);
            }
            ImGui::Text("%.1f fps%s%.1f ms%s%.1f MB", a.total_ms > 0.0f ? 1000.0f / a.total_ms : 0.0f, ui::kDot,
                        a.total_ms, ui::kDot, mb);
            impl_->help_drawn = true;
            // SL10: the GPU path's gap is shown, not hidden; an unconverged
            // pressure in the warning tone.
            if (!impl_->status_line.empty()) {
                if (impl_->status_warning) {
                    ui::status_text(impl_->status_line);
                } else {
                    ImGui::TextDisabled("%s", impl_->status_line.c_str());
                }
            }
            // WHERE THE FRAME WENT: the stages have different remedies, and
            // one of them is not a cost.
            if (ui::section("Frame time", false) && ui::begin_properties("frame time", ui::kHudLabelWidth)) {
                // The VIEW's size: what both paths render at, between the
                // panels, in framebuffer pixels (on a HiDPI display, more than
                // the window's). The texture size it once showed is set only by
                // the CPU fallback's accept(), so on the GPU path it read 0x0.
                const ViewportRect v = viewport();
                ui::value_row("view", "%ux%u of %ux%u", v.width, v.height, impl_->fb_width, impl_->fb_height);
                ui::value_row("physics", "%.2f ms", a.physics_ms);
                ui::value_row("render", "%.2f ms", a.render_ms);
                ui::value_row("convert", "%.2f ms", a.convert_ms);
                ui::value_row("upload", "%.2f ms", a.upload_ms);
                ui::value_row("ui", "%.2f ms", a.ui_ms);
                ui::value_row("swap", "%.2f ms%s", a.swap_ms, impl_->options.vsync ? "  (vsync: waiting is normal)" : "");
                ui::end_properties();
            }
            if (ui::section("Controls", false) && ui::begin_properties("controls", ui::kHudLabelWidth)) {
                if (impl_->drone != nullptr) {
                    ui::value_row("attitude", "%s", ui::joined({"arrows pitch/roll", "Z/X yaw", "R level"}).c_str());
                    ui::value_row("camera", "%s",
                                  ui::joined({"A/D around", "E/Q over/under", "W/S nearer", "drag orbit"}).c_str());
                } else {
                    ui::value_row("camera", "%s",
                                  ui::joined({"right-drag orbit", "scroll dolly", "WASD pan", "Q/E down/up"}).c_str());
                    if (impl_->editor != nullptr) {
                        ui::value_row("edit", "%s",
                                      ui::joined({"click select", "library item, click places", "F frames", "Del removes",
                                                  "Ctrl+D duplicates"})
                                          .c_str());
                        ui::value_row("gizmo", "%s",
                                      ui::joined({"drag a handle", "W move", "E rotate", "Ctrl snaps"}).c_str());
                        ui::value_row("fly", "%s", ui::joined({"hold right", "WASD, Q/E"}).c_str());
                    }
                }
                ui::value_row("window", "%s", ui::joined({"F1 hide", "F2 reset layout", "Esc quit"}).c_str());
                ui::end_properties();
            }
        }
        ImGui::End();
    }
    // THE ONE PLACE EACH SCENE'S PANEL IS DRAWN, reached by both present
    // paths because both of them call draw_overlay().
    if (impl_->drone != nullptr) {
        draw_drone_panel(*impl_->drone);
    }
    if (impl_->editor != nullptr) {
        sync_library_textures(*impl_->editor, impl_->library_textures, impl_->library_generation);
        draw_editor_panels(*impl_->editor);
    }
    draw_live_smoke_text();
#endif
}

void GlTargetSink::draw_live_smoke_text() {
#if SPADE_SANDBOX_HAS_GL
    impl_->text_drawn = false;
    if (impl_->caption.empty() && impl_->card.empty()) {
        return;
    }
    // A still for the guide: this frame has neither (the video's own frame, if it is also one, loses its caption
    // for one frame).
    if (impl_->capture_armed && impl_->capture_without_text) {
        return;
    }
    impl_->text_drawn = true;
    // The FOREGROUND draw list, not a window: it is drawn after every window,
    // so no panel can cover the caption or the card in the recording.
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    ImFont* font = ImGui::GetFont();
    const ImVec2 display = ImGui::GetIO().DisplaySize;

    if (!impl_->caption.empty()) {
        const float size = ImGui::GetFontSize() * 1.6f;
        const ImVec2 text = font->CalcTextSizeA(size, FLT_MAX, 0.0f, impl_->caption.c_str());
        // Centred at the top of the 3D view, below any toolbar, so it covers
        // no panel (the lead's review of the editor's stills).
        const ViewportRect v = viewport();
        const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
        const float sx = scale.x > 0.0f ? scale.x : 1.0f;
        const float sy = scale.y > 0.0f ? scale.y : 1.0f;
        const float left = static_cast<float>(v.x) / sx;
        const float width = static_cast<float>(v.width) / sx;
        const ImVec2 at(left + (width - text.x) * 0.5f, static_cast<float>(v.y) / sy + 10.0f);
        dl->AddRectFilled(ImVec2(at.x - 12.0f, at.y - 6.0f), ImVec2(at.x + text.x + 12.0f, at.y + text.y + 6.0f),
                          IM_COL32(0, 0, 0, 185), 6.0f);
        dl->AddText(font, size, at, IM_COL32(255, 255, 255, 255), impl_->caption.c_str());
    }

    if (!impl_->card.empty()) {
        dl->AddRectFilled(ImVec2(0.0f, 0.0f), display, IM_COL32(12, 14, 20, 240));
        std::vector<std::string> lines;
        std::size_t from = 0;
        while (from <= impl_->card.size()) {
            const std::size_t nl = impl_->card.find('\n', from);
            lines.push_back(impl_->card.substr(from, nl == std::string::npos ? std::string::npos : nl - from));
            if (nl == std::string::npos) break;
            from = nl + 1;
        }
        // The first line is the title, larger; the rest are the facts.
        const float title = ImGui::GetFontSize() * 3.0f;
        const float body = ImGui::GetFontSize() * 2.0f;
        float total = 0.0f;
        for (std::size_t i = 0; i < lines.size(); ++i) {
            total += (i == 0 ? title : body) * 1.5f;
        }
        float y = (display.y - total) * 0.5f;
        for (std::size_t i = 0; i < lines.size(); ++i) {
            const float size = i == 0 ? title : body;
            const ImVec2 text = font->CalcTextSizeA(size, FLT_MAX, 0.0f, lines[i].c_str());
            dl->AddText(font, size, ImVec2((display.x - text.x) * 0.5f, y), IM_COL32(235, 238, 245, 255),
                        lines[i].c_str());
            y += size * 1.5f;
        }
    }
#endif
}

void GlTargetSink::tap_frame() {
#if SPADE_SANDBOX_HAS_GL
    if (!impl_->capture_armed || !impl_->tap) {
        return;
    }
    impl_->capture_armed = false;
    impl_->capture_without_text = false;
    impl_->captured_text = impl_->text_drawn;
    const uint32_t w = impl_->fb_width;
    const uint32_t h = impl_->fb_height;
    impl_->readback.resize(static_cast<std::size_t>(w) * h * 4u);
    // Tightly packed rows, so the buffer is exactly w * h * 4 bytes. The read
    // buffer of a double-buffered default framebuffer is GL_BACK, which is the
    // frame about to be swapped.
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h), GL_RGBA, GL_UNSIGNED_BYTE,
                 impl_->readback.data());
    impl_->tap(impl_->readback.data(), w, h);
#endif
}

void GlTargetSink::set_caption(std::string text) { impl_->caption = std::move(text); }
void GlTargetSink::set_card(std::string text) { impl_->card = std::move(text); }
void GlTargetSink::set_fixed_delta(float seconds) noexcept { impl_->fixed_dt = seconds > 0.0f ? seconds : 0.0f; }
void GlTargetSink::set_vsync(bool on) noexcept {
    impl_->options.vsync = on;  // the HUD's swap row says whether waiting is normal
#if SPADE_SANDBOX_HAS_GL
    glfwSwapInterval(on ? 1 : 0);
#endif
}
void GlTargetSink::set_scripted_input(bool on) noexcept {
#if SPADE_SANDBOX_HAS_GL
    impl_->scripted = on;
    ImGuiIO& io = ImGui::GetIO();
    if (on) {
        io.ConfigFlags |= ImGuiConfigFlags_NoMouse;
    } else {
        io.ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
    }
#else
    (void)on;
#endif
}
void GlTargetSink::set_frame_tap(FrameTap tap) { impl_->tap = std::move(tap); }
void GlTargetSink::capture_next_present(bool without_text) noexcept {
    impl_->capture_armed = true;
#if SPADE_SANDBOX_HAS_GL
    impl_->capture_without_text = without_text;
#else
    (void)without_text;
#endif
}

bool GlTargetSink::last_capture_had_text() const noexcept {
#if SPADE_SANDBOX_HAS_GL
    return impl_->captured_text;
#else
    return false;
#endif
}

void GlTargetSink::toggle_help() noexcept {
#if SPADE_SANDBOX_HAS_GL
    impl_->show_help = !impl_->show_help;
#endif
}

bool GlTargetSink::help_drawn() const noexcept {
#if SPADE_SANDBOX_HAS_GL
    return impl_->help_drawn;
#else
    return false;
#endif
}

bool GlTargetSink::ui_font_loaded() const noexcept {
#if SPADE_SANDBOX_HAS_GL
    return impl_->ui_font_loaded;
#else
    return false;
#endif
}

void* (*GlTargetSink::proc_loader())(const char*) {
#if SPADE_SANDBOX_HAS_GL
    // glfwGetProcAddress returns GLFWglproc (void(*)()); the loader contract
    // wants void*(*)(const char*). The cast is between function-pointer types
    // and is exactly what every GL loader's glfw example does.
    return reinterpret_cast<void* (*)(const char*)>(glfwGetProcAddress);
#else
    return nullptr;
#endif
}

void GlTargetSink::begin_gpu_frame() {
#if SPADE_SANDBOX_HAS_GL
    // The GPU path draws into an offscreen target the view's size, placed in
    // the view by present_overlay() (see GL_FRAMEBUFFER above). Resized when
    // the view is, which is when a panel is dragged, not every frame.
    const ViewportRect v = viewport();
    Impl& m = *impl_;
    if (!m.view_target_failed && !v.empty() &&
        (m.view_fbo == 0 || m.view_fbo_width != v.width || m.view_fbo_height != v.height)) {
        const FramebufferApi& gl = m.fbo_api;
        if (m.view_fbo == 0) {
            gl.gen_framebuffers(1, &m.view_fbo);
            gl.gen_renderbuffers(1, &m.view_depth);
            glGenTextures(1, &m.view_color);
        }
        glBindTexture(GL_TEXTURE_2D, m.view_color);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, static_cast<GLsizei>(v.width), static_cast<GLsizei>(v.height), 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);  // one texel per pixel
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glBindTexture(GL_TEXTURE_2D, 0);
        gl.bind_renderbuffer(GL_RENDERBUFFER, m.view_depth);
        gl.renderbuffer_storage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, static_cast<GLsizei>(v.width),
                                static_cast<GLsizei>(v.height));
        gl.bind_renderbuffer(GL_RENDERBUFFER, 0);
        gl.bind_framebuffer(GL_FRAMEBUFFER, m.view_fbo);
        gl.framebuffer_texture_2d(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m.view_color, 0);
        gl.framebuffer_renderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, m.view_depth);
        const GLenum status = gl.check_framebuffer_status(GL_FRAMEBUFFER);
        gl.bind_framebuffer(GL_FRAMEBUFFER, 0);
        m.view_fbo_width = v.width;
        m.view_fbo_height = v.height;
        if (status != GL_FRAMEBUFFER_COMPLETE) {
            // Announced, then the whole window as before (L6). This frame was
            // sized for the view, so it alone draws small in the corner.
            m.view_target_failed = true;
            std::fprintf(stderr,
                         "spade_sandbox: the view's offscreen target is incomplete (status 0x%04X), so the 3D view "
                         "fills the window behind the panels instead of sitting between them\n",
                         static_cast<unsigned>(status));
        }
    }
    if (!m.view_target_failed && m.view_fbo != 0) {
        m.fbo_api.bind_framebuffer(GL_FRAMEBUFFER, m.view_fbo);
        glViewport(0, 0, static_cast<GLsizei>(m.view_fbo_width), static_cast<GLsizei>(m.view_fbo_height));
    } else {
        glViewport(0, 0, static_cast<GLsizei>(m.fb_width), static_cast<GLsizei>(m.fb_height));
    }
    glClearColor(0.05f, 0.05f, 0.07f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
#endif
}

ViewportRect GlTargetSink::viewport() const noexcept {
    const ViewportRect whole{0u, 0u, impl_->fb_width, impl_->fb_height};
    if (!impl_->view_laid_out || impl_->view_target_failed) return whole;
    // Within the framebuffer as it is now: it can shrink after the overlay
    // laid the view out.
    ViewportRect v = impl_->view;
    v.x = std::min(v.x, whole.width);
    v.y = std::min(v.y, whole.height);
    v.width = std::min(v.width, whole.width - v.x);
    v.height = std::min(v.height, whole.height - v.y);
    return v;
}

void GlTargetSink::reset_layout() noexcept {
#if SPADE_SANDBOX_HAS_GL
    impl_->layout_ever_built = false;
#endif
}

void GlTargetSink::set_view_lines(std::vector<editor::GizmoLine> lines) {
#if SPADE_SANDBOX_HAS_GL
    impl_->view_lines = std::move(lines);
#else
    (void)lines;
#endif
}

void GlTargetSink::set_status_line(std::string line, bool warning) {
#if SPADE_SANDBOX_HAS_GL
    impl_->status_line = std::move(line);
    impl_->status_warning = warning;
#else
    (void)line;
    (void)warning;
#endif
}

void GlTargetSink::attach_editor(editor::EditorPanels* panels) noexcept {
#if SPADE_SANDBOX_HAS_GL
    impl_->editor = panels;
#else
    (void)panels;
#endif
}

void GlTargetSink::attach_drone(DronePanelModel* model) noexcept {
#if SPADE_SANDBOX_HAS_GL
    impl_->drone = model;
#else
    (void)model;
#endif
}

// The drone sim box's physics panel. Widgets write the model and nothing
// else; drone_view.hpp's apply_panel_edits decides what an edit does (and
// debounces it on ui_item_active, which this function reports).
void GlTargetSink::draw_drone_panel(DronePanelModel& model) {
#if SPADE_SANDBOX_HAS_GL
    // ONE DOCKED PANEL (§13): sections instead of separated blocks, aligned
    // rows instead of a wall of text, the advanced settings folded.
    if (ImGui::Begin(ui::kDrone, nullptr, ui::kPanelFlags)) {
        DronePhysicsOptions& o = model.edited;
        ui::title("Quadrotor on a test stand");
        if (ui::section("Air and world", true)) {
            if (ui::begin_properties("air")) {
                ui::property_row("Wind");
                ImGui::SliderFloat("##wind", &o.wind_speed_mps, 0.0f, 20.0f, "%.1f m/s");
                ImGui::SetItemTooltip("Applied when you let go");
                ui::property_row("Heading");
                ImGui::SliderFloat("##heading", &o.wind_heading_deg, 0.0f, 360.0f, "%.0f\xC2\xB0");
                ui::property_row("Turbulence");
                static constexpr const char* kLevels[] = {"none", "light", "moderate", "severe"};
                int level = static_cast<int>(o.turbulence);
                if (ImGui::Combo("##turbulence", &level, kLevels, 4)) {
                    o.turbulence = static_cast<TurbulenceLevel>(level);
                }
                ui::property_row("Throttle");
                float throttle_pct = o.throttle * 100.0f;
                if (ImGui::SliderFloat("##throttle", &throttle_pct, 0.0f, 200.0f, "%.0f%% of hover")) {
                    o.throttle = throttle_pct / 100.0f;
                }
                ui::end_properties();
            }
            if (!model.status.empty()) {
                ui::status_text(model.status);
            }
        }

        if (ui::section("Readouts", true) && ui::begin_properties("readouts")) {
            const DroneReadouts& r = model.readouts;
            const AttitudeTarget a = attitude_from_quat(r.orientation);
            const auto deg = [](float rad) { return static_cast<double>(glm::degrees(rad)); };
            const auto d = [](float v) { return static_cast<double>(v); };
            ui::value_row("Attitude", "yaw %.1f\xC2\xB0  pitch %.1f\xC2\xB0  roll %.1f\xC2\xB0", deg(a.yaw),
                          deg(a.pitch), deg(a.roll));
            ui::value_row("Target", "yaw %.1f\xC2\xB0  pitch %.1f\xC2\xB0  roll %.1f\xC2\xB0", deg(model.target.yaw),
                          deg(model.target.pitch), deg(model.target.roll));
            ui::value_row("Rates", "%.2f  %.2f  %.2f rad/s", d(r.omega_body.x), d(r.omega_body.y), d(r.omega_body.z));
            // STATIC thrust (k_T w^2): in wind the engine's thrust is that
            // times the inflow factor, so this is a commanded quantity,
            // labelled as one.
            for (std::size_t i = 0; i < r.rotor_omega.size(); ++i) {
                const std::string label = "Rotor " + std::to_string(i);
                ui::value_row(label.c_str(), "%.0f rad/s%s%.2f N static", d(r.rotor_omega[i]), ui::kDot,
                              d(r.rotor_thrust[i]));
            }
            ui::value_row("Moment (cmd)", "%.3f  %.3f  %.3f N m", d(r.moment_cmd.x), d(r.moment_cmd.y),
                          d(r.moment_cmd.z));
            ui::value_row("Hover", "%.0f rad/s%sinduced %.2f m/s", d(r.hover_omega), ui::kDot,
                          d(r.hover_induced_velocity));
            ui::value_row("IMU accel", "%.2f  %.2f  %.2f m/s\xC2\xB2", d(r.imu_accel.x), d(r.imu_accel.y),
                          d(r.imu_accel.z));
            ui::value_row("IMU gyro", "%.2f  %.2f  %.2f rad/s", d(r.imu_gyro.x), d(r.imu_gyro.y), d(r.imu_gyro.z));
            ui::value_row("Tick", "%llu%sCPU%srender %s", static_cast<unsigned long long>(r.tick), ui::kDot,
                          ui::kDot, model.render_path);
            ui::end_properties();
        }

        // Settings a user rarely changes, folded by default (§13).
        if (ui::section("Advanced", false) && ui::begin_properties("advanced")) {
            ui::property_row("Air density");
            ImGui::SliderFloat("##density", &o.air_density, 0.5f, 1.5f, "%.3f kg/m\xC2\xB3");
            ui::property_row("Gravity");
            ImGui::SliderFloat("##gravity", &o.gravity, 0.0f, 20.0f, "%.2f m/s\xC2\xB2");
            ui::property_row("Backend");
            static constexpr const char* kBackends[] = {"CPU", "Vulkan"};
            int backend = o.vulkan ? 1 : 0;
            if (ImGui::Combo("##backend", &backend, kBackends, 2)) {
                o.vulkan = backend == 1;
            }
            ui::end_properties();
        }
    }
    ImGui::End();
    // The debounce flag, set AFTER End() and every frame: inside the Begin()
    // block it would freeze at its last value while the panel is collapsed
    // (Begin returns false), and the click on the collapse arrow itself reads
    // as an active item -- so a collapsed panel would hold back every rebuild
    // until reopened. Read after all widgets, so a drag in any of them counts.
    model.ui_item_active = ImGui::IsAnyItemActive();
#else
    (void)model;
#endif
}

void GlTargetSink::present_overlay(float render_ms, float physics_ms) {
    Timings t;
    t.render_ms = render_ms;
    t.physics_ms = physics_ms;
#if SPADE_SANDBOX_HAS_GL
    const auto t2 = Clock::now();
    // The frame went to the view's offscreen target (begin_gpu_frame()); the
    // window is cleared behind the panels and the target placed in the view.
    const bool offscreen = !impl_->view_target_failed && impl_->view_fbo != 0;
    if (offscreen) {
        impl_->fbo_api.bind_framebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, static_cast<GLsizei>(impl_->fb_width), static_cast<GLsizei>(impl_->fb_height));
        glClearColor(0.05f, 0.05f, 0.07f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    if (offscreen) {
        draw_view_image(impl_->view_color,
                        ViewportRect{viewport().x, viewport().y, impl_->view_fbo_width, impl_->view_fbo_height}, true);
    }
    draw_view_lines(impl_->view_lines, viewport());
    draw_overlay();
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    tap_frame();
    const auto t3 = Clock::now();
    glfwSwapBuffers(impl_->window);
    const auto t4 = Clock::now();
    const auto ms = [](Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<float, std::milli>(b - a).count();
    };
    t.ui_ms = ms(t2, t3);
    t.swap_ms = ms(t3, t4);
#endif
    // convert_ms and upload_ms stay ZERO on this path, and that is the whole
    // point rather than a gap in the instrumentation: the GPU path has no
    // BGRX->RGBA conversion and no per-frame texture upload, because no pixel
    // ever reaches the CPU. A reader comparing the two HUDs sees exactly which
    // costs the primary path does not pay.
    t.total_ms = t.physics_ms + t.render_ms + t.convert_ms + t.upload_ms + t.ui_ms + t.swap_ms;
    accumulate(impl_->win_sum, t);
    accumulate(impl_->life_sum, t);
    if (++impl_->win_count >= 30u) {
        impl_->win_avg = scale(impl_->win_sum, 1.0f / static_cast<float>(impl_->win_count));
        impl_->win_sum = Timings{};
        impl_->win_count = 0u;
    }
    ++impl_->presented;
}

uint64_t GlTargetSink::working_set_bytes() noexcept {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) {
        return static_cast<uint64_t>(pmc.WorkingSetSize);
    }
    return 0u;
#else
    // ⚠ REPORTS 0 RATHER THAN GUESSING. A fabricated figure on a HUD is worse
    // than a blank one: the reader cannot tell it apart from a real measurement.
    // The same argument that kept should_close() off the seam.
    return 0u;
#endif
}

uint32_t GlTargetSink::framebuffer_width() const noexcept { return impl_->fb_width; }
uint32_t GlTargetSink::framebuffer_height() const noexcept { return impl_->fb_height; }
float GlTargetSink::delta_seconds() const noexcept { return impl_->dt; }
uint64_t GlTargetSink::presented() const noexcept { return impl_->presented; }

}  // namespace spade::sandbox
