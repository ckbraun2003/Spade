// test_gpu_item_layer.cpp -- DrawItem::layer on the GL raster (the prop layer slice, bar PL4, kat-bars/bars-1-3-draft.md section 2b; the CPU half is test_render_item_layer.cpp). HIDDEN MEANS ABSENT, on
// GL too: the masked GL frame equals, byte for byte on the same backend, the GL frame of the scene built WITHOUT the masked item (main pass, shadow, depth, normals, segmentation, wireframe, the see-through
// tail, a marched CSG subtree), and agrees with the CPU frame inside the existing CPU/GL band (worst <= 1, over_two 0: no looser band). A bad layer is refused by name, with the CPU's words, before any pixel.
// Suite GpuItemLayer: the `gpu` label; skips by name where no display or GL 4.3 context exists.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/error.hpp"
#include "render/raster_cpu.hpp"
#include "render/scene.hpp"
#include "render/shadow.hpp"
#include "render/target.hpp"
#include "render_gl/gl_renderer.hpp"
#include "world/sdf.hpp"

namespace {

using spade::render::Camera;
using spade::render::DrawItem;
using spade::render::DrawMode;
using spade::render::Material;
using spade::render::MeshData;
using spade::render::RenderOptions;
using spade::render::RenderScene;
using spade::render_gl::GlRenderer;

constexpr int kWidth = 160;
constexpr int kHeight = 120;
constexpr size_t kPixels = static_cast<size_t>(kWidth) * kHeight;
constexpr uint32_t kAll = 0xFFFFFFFFu;
constexpr uint32_t kBit3 = 1u << 3u;

std::string g_glfw_error;
void record_glfw_error(int code, const char* description) { g_glfw_error = "GLFW error " + std::to_string(code) + ": " + (description != nullptr ? description : ""); }

[[nodiscard]] MeshData quad_mesh(float h) {
    MeshData m;
    m.positions = {{h, -h, 0.0f}, {h, h, 0.0f}, {-h, h, 0.0f}, {-h, -h, 0.0f}};
    m.normals.assign(4, glm::vec3(0.0f, 0.0f, 1.0f));
    m.indices = {0, 1, 2, 0, 2, 3};
    m.submesh_first_index = {0};
    m.submesh_index_count = {6};
    m.submesh_material = {0};
    return m;
}

struct Piece {
    glm::vec4 colour;
    float z = 0.0f;
    std::optional<uint8_t> layer{};
    bool dynamic = false;
    bool see_through = false;
};

constexpr glm::vec4 kRed{1.0f, 0.0f, 0.0f, 1.0f};
constexpr glm::vec4 kBlue{0.0f, 0.0f, 1.0f, 1.0f};
constexpr glm::vec4 kGlass{0.0f, 1.0f, 0.0f, 0.5f};

[[nodiscard]] RenderScene scene_of(const std::vector<Piece>& pieces) {
    RenderScene scene;
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-50.0f), .max = glm::vec3(50.0f)};
    scene.meshes.push_back(quad_mesh(2.0f));
    scene.materials.push_back(Material{});
    for (const Piece& p : pieces) {
        scene.materials.push_back(Material{.base_color = p.colour, .shading = 1});
        DrawItem item;
        item.mesh_index = 0;
        item.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, p.z));
        item.material_override = static_cast<uint32_t>(scene.materials.size() - 1u);
        item.see_through = p.see_through;
        item.layer = p.layer;
        (p.dynamic ? scene.dynamics : scene.statics).push_back(item);
    }
    return scene;
}

[[nodiscard]] std::vector<Piece> without_hidden(std::vector<Piece> pieces, uint32_t layer_mask) {
    pieces.erase(std::remove_if(pieces.begin(), pieces.end(), [&](const Piece& p) { return p.layer.has_value() && ((layer_mask >> *p.layer) & 1u) == 0u; }), pieces.end());
    return pieces;
}

[[nodiscard]] Camera camera_at(const glm::vec3& p) {
    Camera c;
    c.position = p;
    return c;
}

[[nodiscard]] RenderOptions options_of(uint32_t layer_mask, DrawMode mode = DrawMode::shaded, bool shadows = false) {
    RenderOptions o;
    o.mode = mode;
    o.layer_mask = layer_mask;
    o.shadows = shadows;
    o.overlays = false;
    o.depth = spade::render::DepthRange{.near_m = 0.5f, .far_m = 12.0f};
    return o;
}

struct Diff {
    int worst = 0;
    size_t over_two = 0;
    size_t differing = 0;
};
[[nodiscard]] Diff diff_of(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    Diff d;
    if (a.size() != b.size() || a.empty()) {
        d.worst = 255;
        d.differing = kPixels;
        return d;
    }
    for (size_t p = 0; p < a.size() / 4u; ++p) {
        int w = 0;
        for (size_t c = 0; c < 3u; ++c) w = std::max(w, std::abs(static_cast<int>(a[p * 4u + c]) - static_cast<int>(b[p * 4u + c])));
        d.worst = std::max(d.worst, w);
        if (w > 2) ++d.over_two;
        if (w > 0) ++d.differing;
    }
    return d;
}

// The existing CPU/GL band, as GpuGlRenderer's shadow and CSG cases state it (no looser band is added): a pixel is a MISS when no pixel of the other frame within one pixel (3 x 3) is within 2 levels of it, and the
// INTERIOR (every pixel whose 3 x 3 neighbourhood is flat, within 2 levels, in both frames) differs by at most `interior` levels. Shadows: 0 misses, interior 0; CSG: 0 misses, interior 1.
struct Band {
    size_t cpu_misses = 0, gl_misses = 0, interior_pixels = 0;
    int max_interior = 0;
};
[[nodiscard]] Band band_of(const std::vector<uint8_t>& gl, const std::vector<uint8_t>& cpu) {
    Band b;
    if (gl.size() != cpu.size() || gl.empty()) {
        b.cpu_misses = b.gl_misses = kPixels;
        b.max_interior = 255;
        return b;
    }
    const auto level = [&](const std::vector<uint8_t>& f, int x, int y, size_t c) { return static_cast<int>(f[(static_cast<size_t>(y) * kWidth + static_cast<size_t>(x)) * 4u + c]); };
    const auto worst = [&](const std::vector<uint8_t>& a, int ax, int ay, const std::vector<uint8_t>& o, int ox, int oy) {
        int w = 0;
        for (size_t c = 0; c < 3u; ++c) w = std::max(w, std::abs(level(a, ax, ay, c) - level(o, ox, oy, c)));
        return w;
    };
    const auto matched = [&](const std::vector<uint8_t>& a, const std::vector<uint8_t>& o, int x, int y) {
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int nx = x + dx, ny = y + dy;
                if (nx < 0 || ny < 0 || nx >= kWidth || ny >= kHeight) continue;
                if (worst(a, x, y, o, nx, ny) <= 2) return true;
            }
        return false;
    };
    const auto flat = [&](const std::vector<uint8_t>& f, int x, int y) {
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int nx = x + dx, ny = y + dy;
                if (nx < 0 || ny < 0 || nx >= kWidth || ny >= kHeight) return false;
                if (worst(f, x, y, f, nx, ny) > 2) return false;
            }
        return true;
    };
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            if (!matched(cpu, gl, x, y)) ++b.cpu_misses;
            if (!matched(gl, cpu, x, y)) ++b.gl_misses;
            if (flat(gl, x, y) && flat(cpu, x, y)) {
                ++b.interior_pixels;
                b.max_interior = std::max(b.max_interior, worst(gl, x, y, cpu, x, y));
            }
        }
    }
    return b;
}

// The CPU's frame in the GL read-back layout (RGBA8, bottom row first).
[[nodiscard]] std::vector<uint8_t> cpu_rgba(const RenderScene& scene, const Camera& camera, const RenderOptions& options) {
    std::vector<uint8_t> bgrx(kPixels * 4u, 0u);
    spade::render::RenderTarget target{.pixels = std::span<uint8_t>(bgrx), .width = static_cast<uint32_t>(kWidth), .height = static_cast<uint32_t>(kHeight), .stride = static_cast<uint32_t>(kWidth) * 4u};
    if (auto drew = spade::render::render(scene, camera, options, target); !drew) {
        ADD_FAILURE() << drew.error().context;
        return {};
    }
    std::vector<uint8_t> rgba(bgrx.size());
    for (size_t y = 0; y < static_cast<size_t>(kHeight); ++y) {
        for (size_t x = 0; x < static_cast<size_t>(kWidth); ++x) {
            const size_t src = (y * kWidth + x) * 4u, dst = ((kHeight - 1u - y) * kWidth + x) * 4u;
            rgba[dst] = bgrx[src + 2u];
            rgba[dst + 1u] = bgrx[src + 1u];
            rgba[dst + 2u] = bgrx[src];
            rgba[dst + 3u] = 255u;
        }
    }
    return rgba;
}

class GpuItemLayer : public ::testing::Test {
  protected:
    void SetUp() override {
        glfwSetErrorCallback(record_glfw_error);
        g_glfw_error.clear();
        if (glfwInit() != GLFW_TRUE) GTEST_SKIP() << "GLFW could not initialise; no display is available to this process. " << g_glfw_error;
        glfw_ = true;
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        window_ = glfwCreateWindow(kWidth, kHeight, "spade GpuItemLayer", nullptr, nullptr);
        if (window_ == nullptr) GTEST_SKIP() << "no OpenGL 4.3 core context on this machine. " << g_glfw_error;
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

    // Uploads `scene`, clears to a visible grey (so an untouched target shows), draws, reads back RGBA8 bottom row first. `err` takes a refusal's text (upload or draw); empty frame then.
    [[nodiscard]] std::vector<uint8_t> draw_and_read(const RenderScene& scene, const RenderOptions& options, const Camera& camera, std::string* err = nullptr) {
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glClearColor(0.67f, 0.67f, 0.67f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        if (auto up = renderer_->upload_scene(scene); !up) {
            if (err != nullptr) *err = up.error().context; else ADD_FAILURE() << up.error().context;
            return {};
        }
        return draw_uploaded(scene, options, camera, err);
    }
    [[nodiscard]] std::vector<uint8_t> draw_uploaded(const RenderScene& scene, const RenderOptions& options, const Camera& camera, std::string* err = nullptr) {
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glClearColor(0.67f, 0.67f, 0.67f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        if (auto drew = renderer_->draw(scene, camera, options, kWidth, kHeight); !drew) {
            if (err != nullptr) *err = drew.error().context; else ADD_FAILURE() << drew.error().context;
            return {};
        }
        std::vector<uint8_t> rgba(kPixels * 4u);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, kWidth, kHeight, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        return rgba;
    }
    [[nodiscard]] bool untouched() const {
        std::vector<uint8_t> rgba(kPixels * 4u);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, kWidth, kHeight, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        for (size_t p = 0; p < kPixels; ++p) {
            if (rgba[p * 4u] != 171u || rgba[p * 4u + 1u] != 171u || rgba[p * 4u + 2u] != 171u) return false;
        }
        return true;
    }

    std::unique_ptr<GlRenderer> renderer_;

  private:
    bool glfw_ = false;
    GLFWwindow* window_ = nullptr;
    GLuint fbo_ = 0, colour_ = 0, depth_ = 0;
};

}  // namespace

// PL4a, the opaque static and the dynamic item: the masked GL frame is the GL frame of the scene built without the item, byte for byte; with the bit the item shows; and GL agrees with the CPU inside the band.
TEST_F(GpuItemLayer, PL4AMaskedItemIsAbsentFromTheGlFrameAndTheFrameAgreesWithTheCpu) {
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 5.0f));
    for (const bool dynamic : {false, true}) {
        std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
        pieces[1].layer = 3;
        pieces[1].dynamic = dynamic;
        const RenderScene with = scene_of(pieces);
        const std::vector<uint8_t> hidden = draw_and_read(with, options_of(~kBit3), cam);
        const std::vector<uint8_t> reference = draw_and_read(scene_of(without_hidden(pieces, ~kBit3)), options_of(~kBit3), cam);
        ASSERT_EQ(hidden.size(), kPixels * 4u);
        EXPECT_EQ(diff_of(hidden, reference).differing, 0u) << (dynamic ? "dynamic" : "static") << ": the masked GL frame is the frame without the item";
        const std::vector<uint8_t> shown = draw_and_read(with, options_of(kBit3), cam);
        EXPECT_GT(diff_of(shown, hidden).differing, kPixels / 20u) << "with the bit the item shows";
        const Diff band = diff_of(hidden, cpu_rgba(with, cam, options_of(~kBit3)));
        EXPECT_LE(band.worst, 1) << renderer_->renderer_name();
        EXPECT_EQ(band.over_two, 0u);
        EXPECT_EQ(diff_of(draw_and_read(with, options_of(0u), cam), hidden).differing, 0u) << "mask 0 hides every layered item";
    }
}

// PL4a, the see-through tail.
TEST_F(GpuItemLayer, PL4AMaskedSeeThroughItemIsAbsentFromTheGlFrame) {
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 5.0f));
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kGlass, 0.0f}};
    pieces[1].layer = 3;
    pieces[1].see_through = true;
    const std::vector<uint8_t> hidden = draw_and_read(scene_of(pieces), options_of(~kBit3), cam);
    const std::vector<uint8_t> reference = draw_and_read(scene_of(without_hidden(pieces, ~kBit3)), options_of(~kBit3), cam);
    EXPECT_EQ(diff_of(hidden, reference).differing, 0u);
    EXPECT_GT(diff_of(draw_and_read(scene_of(pieces), options_of(kBit3), cam), hidden).differing, kPixels / 20u) << "with the bit the glass tints";
}

// PL4a, the sensor and wireframe modes.
TEST_F(GpuItemLayer, PL4ATheWireframeAndSensorModesDropAMaskedItemOnGl) {
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 5.0f));
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
    pieces[1].layer = 3;
    for (const DrawMode mode : {DrawMode::wireframe, DrawMode::depth, DrawMode::normals, DrawMode::segmentation}) {
        const std::vector<uint8_t> hidden = draw_and_read(scene_of(pieces), options_of(~kBit3, mode), cam);
        const std::vector<uint8_t> reference = draw_and_read(scene_of(without_hidden(pieces, ~kBit3)), options_of(~kBit3, mode), cam);
        EXPECT_EQ(diff_of(hidden, reference).differing, 0u) << "mode " << static_cast<int>(mode);
        EXPECT_GT(diff_of(draw_and_read(scene_of(pieces), options_of(kBit3, mode), cam), hidden).differing, 0u) << "mode " << static_cast<int>(mode) << ": the bit shows the item";
    }
}

// PL4a, a marched CSG subtree through its draw item.
TEST_F(GpuItemLayer, PL4AMaskedCsgSubtreeIsAbsentFromTheGlFrame) {
    const auto make = [](bool with_subtree, std::optional<uint8_t> layer) {
        RenderScene scene;
        scene.lighting.sky_zenith = glm::vec3(0.0f);
        scene.lighting.sky_horizon = glm::vec3(0.0f);
        scene.bounds = spade::render::Aabb{.min = glm::vec3(-50.0f), .max = glm::vec3(50.0f)};
        scene.materials = {Material{.base_color = glm::vec4(1.0f, 0.5f, 0.0f, 1.0f), .shading = 1}};
        scene.meshes.push_back(MeshData{});
        DrawItem item;
        item.mesh_index = 0;
        item.material_override = 0;
        item.layer = layer;
        scene.statics.push_back(item);
        if (with_subtree) {
            spade::SdfProgram box;
            spade::SdfTransform at;
            at.world_to_local = glm::mat4(1.0f);
            box.transforms.push_back(at);
            spade::SdfNode node{};
            node.kind = static_cast<uint32_t>(spade::SdfPrim::box);
            node.params = glm::vec4(0.8f, 0.8f, 0.8f, 0.0f);
            box.nodes.push_back(node);
            scene.csg_subtrees.push_back(spade::render::CsgSubtree{.program = box, .bounds = spade::render::Aabb{.min = glm::vec3(-0.9f), .max = glm::vec3(0.9f)}, .draw_item = 0});
        }
        return scene;
    };
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 5.0f));
    const std::vector<uint8_t> hidden = draw_and_read(make(true, 3), options_of(~kBit3), cam);
    const std::vector<uint8_t> none = draw_and_read(make(false, std::nullopt), options_of(~kBit3), cam);
    EXPECT_EQ(diff_of(hidden, none).differing, 0u) << "the masked march is absent";
    const std::vector<uint8_t> shown = draw_and_read(make(true, 3), options_of(kBit3), cam);
    EXPECT_GT(diff_of(shown, none).differing, 0u) << "with the bit the box is marched";
    // the CPU/GL band, as the CSG case of GpuGlRenderer states it: 0 misses either way, the interior within 1 level; on the marched frame and on the masked one
    const RenderScene with = make(true, 3);
    const Band marched = band_of(shown, cpu_rgba(with, cam, options_of(kBit3)));
    EXPECT_EQ(marched.cpu_misses, 0u) << renderer_->renderer_name();
    EXPECT_EQ(marched.gl_misses, 0u);
    EXPECT_LE(marched.max_interior, 1) << "of " << marched.interior_pixels << " interior pixels";
    const Band absent = band_of(hidden, cpu_rgba(with, cam, options_of(~kBit3)));
    EXPECT_EQ(absent.cpu_misses + absent.gl_misses, 0u);
    EXPECT_LE(absent.max_interior, 1);
}

namespace {

[[nodiscard]] RenderScene shadow_scene(bool with_caster, bool dynamic, std::optional<uint8_t> layer) {
    RenderScene scene;
    scene.bounds = spade::render::Aabb{.min = glm::vec3(-6.0f), .max = glm::vec3(6.0f)};
    scene.lighting.sky_zenith = glm::vec3(0.0f);
    scene.lighting.sky_horizon = glm::vec3(0.0f);
    scene.lighting.sun_direction = glm::normalize(glm::vec3(0.5f, 1.0f, 0.35f));
    scene.materials = {Material{.base_color = glm::vec4(0.8f, 0.8f, 0.8f, 1.0f), .shading = 0}};
    scene.meshes.push_back(quad_mesh(1.0f));
    spade::render::GroundPlane g;
    g.normal = glm::vec3(0.0f, 1.0f, 0.0f);
    g.offset = 0.0f;
    g.material = 0;
    scene.ground_planes.push_back(g);
    scene.has_ground = true;
    if (with_caster) {
        DrawItem item;
        item.mesh_index = 0;
        item.local_to_world = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.5f, 0.0f)) * glm::mat4_cast(glm::angleAxis(-1.5707964f, glm::vec3(1.0f, 0.0f, 0.0f)));
        item.layer = layer;
        (dynamic ? scene.dynamics : scene.statics).push_back(item);
    }
    const spade::Result<spade::render::ShadowMap> map = spade::render::build_static_shadow_map(scene, 256);
    EXPECT_TRUE(map.has_value());
    if (map) scene.static_shadow = *map;
    return scene;
}

}  // namespace

// PL4a, the shadow passes: a hidden caster (static or dynamic) leaves no shadow on the GL ground, so the frame is the GL frame of the scene without it; with the bit it shades the ground.
TEST_F(GpuItemLayer, PL4AHiddenCasterLeavesNoShadowOnGl) {
    Camera cam;
    cam.position = glm::vec3(0.0f, 7.0f, 7.0f);
    cam.orientation = glm::angleAxis(-0.7853982f, glm::vec3(1.0f, 0.0f, 0.0f));
    for (const bool dynamic : {false, true}) {
        const std::vector<uint8_t> reference = draw_and_read(shadow_scene(false, false, std::nullopt), options_of(~kBit3, DrawMode::shaded, true), cam);
        const RenderScene with = shadow_scene(true, dynamic, 3);
        const std::vector<uint8_t> hidden = draw_and_read(with, options_of(~kBit3, DrawMode::shaded, true), cam);
        EXPECT_EQ(diff_of(hidden, reference).differing, 0u) << (dynamic ? "dynamic" : "static") << ": no shadow, no body";
        // the CPU/GL band, as the shadow cases of GpuGlRenderer state it: 0 misses either way and the interior within 0 levels; on the shadowed frame (the bit set) and on the masked one (no shadow)
        const Band shadowed = band_of(draw_and_read(with, options_of(kAll, DrawMode::shaded, true), cam), cpu_rgba(with, cam, options_of(kAll, DrawMode::shaded, true)));
        EXPECT_EQ(shadowed.cpu_misses, 0u) << (dynamic ? "dynamic" : "static") << " shadowed, on " << renderer_->renderer_name();
        EXPECT_EQ(shadowed.gl_misses, 0u) << (dynamic ? "dynamic" : "static") << " shadowed";
        EXPECT_EQ(shadowed.max_interior, 0) << (dynamic ? "dynamic" : "static") << " shadowed: " << shadowed.interior_pixels << " interior pixels";
        const Band masked = band_of(hidden, cpu_rgba(with, cam, options_of(~kBit3, DrawMode::shaded, true)));
        EXPECT_EQ(masked.cpu_misses + masked.gl_misses, 0u) << (dynamic ? "dynamic" : "static") << " masked";
        EXPECT_EQ(masked.max_interior, 0) << (dynamic ? "dynamic" : "static") << " masked";
        (void)draw_and_read(with, options_of(~kBit3, DrawMode::shaded, true), cam);  // the upload the next lines expect: this scene, masked
        // the next frame that hides nothing, on the SAME upload, is the full frame again (the uploaded map was not replaced)
        const std::vector<uint8_t> full_a = draw_uploaded(with, options_of(kAll, DrawMode::shaded, true), cam);
        const std::vector<uint8_t> full_b = draw_and_read(with, options_of(kAll, DrawMode::shaded, true), cam);
        EXPECT_EQ(diff_of(full_a, full_b).differing, 0u) << "an unmasked frame after a masked one equals a fresh unmasked frame";
        EXPECT_GT(diff_of(full_b, reference).differing, 0u) << "the visible caster shades the ground";
    }
}

// PL4c (refusals, same words as the CPU, before any pixel). A bad layer is refused at upload, and a layer edited to a bad one after upload is refused by draw(), the target untouched.
TEST_F(GpuItemLayer, PL4cABadLayerIsRefusedByNameBeforeAnyPixelOnGl) {
    const Camera cam = camera_at(glm::vec3(0.0f, 0.0f, 5.0f));
    std::vector<Piece> pieces = {{kBlue, -3.0f}, {kRed, 0.0f}};
    pieces[1].layer = 0;
    std::string why;
    EXPECT_TRUE(draw_and_read(scene_of(pieces), options_of(kAll), cam, &why).empty());
    EXPECT_NE(why.find("statics[1].layer"), std::string::npos) << why;
    EXPECT_NE(why.find("0 is the ground grid's; use 1 to 31 or leave it unset"), std::string::npos) << why;
    EXPECT_TRUE(untouched());

    pieces[1].layer = 3;
    pieces[1].dynamic = true;
    RenderScene scene = scene_of(pieces);
    ASSERT_FALSE(draw_and_read(scene, options_of(kAll), cam).empty());
    scene.dynamics[0].layer = 32;
    why.clear();
    EXPECT_TRUE(draw_uploaded(scene, options_of(~kBit3), cam, &why).empty()) << "a mask that hides the item does not hide the error";
    EXPECT_NE(why.find("dynamics[0].layer"), std::string::npos) << why;
    EXPECT_NE(why.find("32 is above 31; use 1 to 31 or leave it unset"), std::string::npos) << why;
    EXPECT_TRUE(untouched());
}
