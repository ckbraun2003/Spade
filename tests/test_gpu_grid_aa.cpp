// test_gpu_grid_aa.cpp -- the GL path of the ground grid's anti-aliasing: WG5, the CPU and the GL frame agree within the existing band on the three worst views, and the measurement of the ground grid's aliasing (BLD-403; the world-mode decor plan, section 3), the twin of test_render_grid_aa.cpp. Set SPADE_GRID_AA=1 to run it; it asserts nothing, it prints
// numbers and, with SPADE_GRID_STILLS=<an existing folder>, writes the GL frames as PPM. Per camera: the pixels the grid touches, the MEAN ABSOLUTE ERROR of the GL 1x frame against the CPU raster's 4 x 4 supersampled reference
// (the ideal of the same function), the share of pixels off by 16 levels or more, and the SHIMMER under a quarter-pixel yaw. Suite GpuGridAa (the `gpu` label); skips by name without the gate or a GL 4.3 context.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <span>
#include <utility>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/target.hpp"
#include "render_gl/gl_renderer.hpp"

namespace {

using spade::render::Camera;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render_gl::GlRenderer;

constexpr int kWidth = 320;
constexpr int kHeight = 180;
constexpr int kSuper = 4;

std::string g_grid_glfw_error;
void record_grid_glfw_error(int code, const char* description) { g_grid_glfw_error = "GLFW error " + std::to_string(code) + ": " + (description != nullptr ? description : ""); }

[[nodiscard]] std::string env_text(const char* name) {
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
    const char* v = std::getenv(name);
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
    return v != nullptr ? std::string(v) : std::string();
}

[[nodiscard]] RenderScene ground_scene() {
    RenderScene scene;
    scene.materials = {spade::render::Material{.base_color = glm::vec4(0.75f, 0.75f, 0.75f, 1.0f), .shading = 1u}};
    scene.lighting.sky_zenith = glm::vec3(0.35f, 0.5f, 0.8f);
    scene.lighting.sky_horizon = glm::vec3(0.35f, 0.5f, 0.8f);
    spade::render::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    g.offset = 0.0f;
    g.material = 0;
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-500.0f), .max = glm::vec3(500.0f)};
    return scene;
}

[[nodiscard]] Camera camera_of(float height_m, float pitch_deg, float yaw_deg) {
    Camera c;
    c.position = glm::vec3(0.0f, height_m, 0.0f);
    c.orientation = glm::angleAxis(glm::radians(yaw_deg), glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(glm::radians(-pitch_deg), glm::vec3(1.0f, 0.0f, 0.0f));
    return c;
}

[[nodiscard]] RenderOptions grid_options(bool grid) {
    RenderOptions o;
    o.overlays = false;
    o.shadows = false;
    o.ground_grid = grid;
    return o;
}

// luma of an RGBA frame (bottom row first, as read back) at row `y` counted from the TOP
[[nodiscard]] float luma_rgba(const std::vector<uint8_t>& f, int w, int h, int x, int y_from_top) {
    const size_t i = (static_cast<size_t>(h - 1 - y_from_top) * static_cast<size_t>(w) + static_cast<size_t>(x)) * 4u;
    return 0.299f * f[i] + 0.587f * f[i + 1] + 0.114f * f[i + 2];
}

// the CPU's BGRX frame, luma at (x, y) from the top
[[nodiscard]] float luma_bgrx(const std::vector<uint8_t>& f, int w, int x, int y) {
    const size_t i = (static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)) * 4u;
    return 0.114f * f[i] + 0.587f * f[i + 1] + 0.299f * f[i + 2];
}

[[nodiscard]] std::vector<uint8_t> cpu_bgrx(const RenderScene& scene, const Camera& cam, int w, int h, bool grid) {
    std::vector<uint8_t> px(static_cast<size_t>(w) * static_cast<size_t>(h) * 4u, 0u);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(px), .width = static_cast<uint32_t>(w), .height = static_cast<uint32_t>(h), .stride = static_cast<uint32_t>(w) * 4u};
    const auto r = spade::render::render(scene, cam, grid_options(grid), target);
    EXPECT_TRUE(r.has_value()) << (r ? "" : r.error().context);
    return px;
}

class GpuGridAa : public ::testing::Test {
  protected:
    void SetUp() override {
        glfwSetErrorCallback(record_grid_glfw_error);
        g_grid_glfw_error.clear();
        if (glfwInit() != GLFW_TRUE) GTEST_SKIP() << "GLFW could not initialise; no display is available to this process. " << g_grid_glfw_error;
        glfw_ = true;
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        window_ = glfwCreateWindow(kWidth, kHeight, "spade GpuGridAa", nullptr, nullptr);
        if (window_ == nullptr) GTEST_SKIP() << "no OpenGL 4.3 core context on this machine. " << g_grid_glfw_error;
        glfwMakeContextCurrent(window_);
        if (gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)) == 0) GTEST_SKIP() << "glad could not load GL entry points for the test's own calls";
        auto made = GlRenderer::create(reinterpret_cast<spade::render_gl::GlProcLoader>(glfwGetProcAddress), GlRenderer::CreateOptions{.verify_cached_volumes = true});
        if (!made) {
            if (made.error().code == spade::Code::unavailable) GTEST_SKIP() << made.error().context;
            FAIL() << made.error().context;
        }
        renderer_ = std::move(*made);
        glGenFramebuffers(1, &fbo_);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glGenRenderbuffers(1, &colour_);
        glBindRenderbuffer(GL_RENDERBUFFER, colour_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, kWidth, kHeight);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, colour_);
        glGenRenderbuffers(1, &depth_);
        glBindRenderbuffer(GL_RENDERBUFFER, depth_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kWidth, kHeight);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_);
        ASSERT_EQ(glCheckFramebufferStatus(GL_FRAMEBUFFER), static_cast<GLenum>(GL_FRAMEBUFFER_COMPLETE));
    }
    void TearDown() override {
        renderer_.reset();
        if (fbo_ != 0) glDeleteFramebuffers(1, &fbo_);
        if (colour_ != 0) glDeleteRenderbuffers(1, &colour_);
        if (depth_ != 0) glDeleteRenderbuffers(1, &depth_);
        if (window_ != nullptr) glfwDestroyWindow(window_);
        if (glfw_) glfwTerminate();
    }
    [[nodiscard]] std::vector<uint8_t> gl_frame(const RenderScene& scene, const Camera& cam, bool grid) {
        std::vector<uint8_t> rgba(static_cast<size_t>(kWidth) * kHeight * 4u, 0u);
        if (auto up = renderer_->upload_scene(scene); !up) {
            ADD_FAILURE() << up.error().context;
            return rgba;
        }
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        if (auto drew = renderer_->draw(scene, cam, grid_options(grid), kWidth, kHeight); !drew) {
            ADD_FAILURE() << drew.error().context;
            return rgba;
        }
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, kWidth, kHeight, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        return rgba;
    }
    std::unique_ptr<GlRenderer> renderer_;

  private:
    bool glfw_ = false;
    GLFWwindow* window_ = nullptr;
    GLuint fbo_ = 0, colour_ = 0, depth_ = 0;
};

}  // namespace

TEST_F(GpuGridAa, MeasureTheGlGroundGridsAliasingAtStills) {
    if (env_text("SPADE_GRID_AA").empty()) GTEST_SKIP() << "a measurement: set SPADE_GRID_AA=1 to run it (SPADE_GRID_STILLS=<folder> also writes the frames)";
    const RenderScene scene = ground_scene();
    const float pixel_deg = glm::degrees(Camera{}.fov_y_radians) / static_cast<float>(kHeight);
    const std::string stills = env_text("SPADE_GRID_STILLS");
    std::printf("[ gl grid aa ] %s (%s), frame %dx%d, reference: CPU %dx%d supersample\n", renderer_->renderer_name().c_str(), renderer_->version_string().c_str(), kWidth, kHeight, kSuper, kSuper);
    std::printf("[ gl grid aa ] %8s %6s | %9s %9s %9s %9s\n", "height_m", "pitch", "grid_px", "mae_vs_ss", "off>=16", "shimmer");
    for (const float height : {1.7f, 10.0f, 30.0f, 100.0f, 300.0f}) {
        for (const float pitch : {10.0f, 35.0f, 70.0f}) {
            const Camera cam = camera_of(height, pitch, 0.0f);
            const std::vector<uint8_t> plain = gl_frame(scene, cam, false);
            const std::vector<uint8_t> gridded = gl_frame(scene, cam, true);
            const std::vector<uint8_t> shifted = gl_frame(scene, camera_of(height, pitch, 0.25f * pixel_deg), true);
            const std::vector<uint8_t> big = cpu_bgrx(scene, cam, kWidth * kSuper, kHeight * kSuper, true);
            double err = 0.0, shimmer = 0.0;
            size_t grid_px = 0, off16 = 0;
            for (int y = 0; y < kHeight; ++y) {
                for (int x = 0; x < kWidth; ++x) {
                    float ref = 0.0f;
                    for (int sy = 0; sy < kSuper; ++sy)
                        for (int sx = 0; sx < kSuper; ++sx) ref += luma_bgrx(big, kWidth * kSuper, x * kSuper + sx, y * kSuper + sy);
                    ref /= static_cast<float>(kSuper * kSuper);
                    const float g = luma_rgba(gridded, kWidth, kHeight, x, y);
                    const float d = std::abs(g - ref);
                    err += d;
                    if (d >= 16.0f) ++off16;
                    shimmer += std::abs(g - luma_rgba(shifted, kWidth, kHeight, x, y));
                    if (std::abs(g - luma_rgba(plain, kWidth, kHeight, x, y)) > 0.5f) ++grid_px;
                }
            }
            const double n = static_cast<double>(kWidth) * kHeight;
            std::printf("[ gl grid aa ] %8.1f %5.0f* | %9zu %9.3f %8.2f%% %9.3f\n", height, pitch, grid_px, err / n, 100.0 * static_cast<double>(off16) / n, shimmer / n);
            if (!stills.empty()) {
                const std::string path = stills + "/gl_grid_h" + std::to_string(static_cast<int>(height)) + "_p" + std::to_string(static_cast<int>(pitch)) + ".ppm";
                std::ofstream out(path, std::ios::binary);
                out << "P6\n" << kWidth << " " << kHeight << "\n255\n";
                for (int y = 0; y < kHeight; ++y)
                    for (int x = 0; x < kWidth; ++x) {
                        const size_t i = (static_cast<size_t>(kHeight - 1 - y) * kWidth + static_cast<size_t>(x)) * 4u;
                        const char rgb[3] = {static_cast<char>(gridded[i]), static_cast<char>(gridded[i + 1]), static_cast<char>(gridded[i + 2])};
                        out.write(rgb, 3);
                    }
            }
        }
    }
    SUCCEED();
}

// WG5 -- the CPU and the GL frame agree. On the three worst views of the CPU measurement (10 m at 35 degrees, 30 m at 35 and at 70) the whole frame, grid on, is within the existing band of
// GpuGlRenderer.BackgroundMatchesTheCpuWithinItsMeasuredBand: no pixel differs by more than 1 level in any channel, and none by more than 2 (over_two 0). The Slang kernel is in no build graph, so the CPU/Vulkan
// agreement waits for it to be built (docs/design/rendering/07-status.md).
TEST_F(GpuGridAa, WG5TheGlFrameAgreesWithTheCpuOnTheThreeWorstViews) {
    const RenderScene scene = ground_scene();
    for (const auto& [height, pitch] : {std::pair{10.0f, 35.0f}, std::pair{30.0f, 35.0f}, std::pair{30.0f, 70.0f}}) {
        const Camera cam = camera_of(height, pitch, 0.0f);
        const std::vector<uint8_t> gl = gl_frame(scene, cam, true);
        const std::vector<uint8_t> cpu = cpu_bgrx(scene, cam, kWidth, kHeight, true);
        int worst = 0;
        size_t over_two = 0;
        for (int y = 0; y < kHeight; ++y) {
            for (int x = 0; x < kWidth; ++x) {
                const size_t g = (static_cast<size_t>(kHeight - 1 - y) * kWidth + static_cast<size_t>(x)) * 4u;
                const size_t c = (static_cast<size_t>(y) * kWidth + static_cast<size_t>(x)) * 4u;
                int d = 0;
                for (size_t k = 0; k < 3u; ++k) d = std::max(d, std::abs(static_cast<int>(gl[g + k]) - static_cast<int>(cpu[c + 2u - k])));
                worst = std::max(worst, d);
                if (d > 2) ++over_two;
            }
        }
        EXPECT_LE(worst, 1) << height << " m, " << pitch << " deg: the worst channel difference";
        EXPECT_EQ(over_two, 0u) << height << " m, " << pitch << " deg: pixels differing by more than 2 levels";
    }
}
