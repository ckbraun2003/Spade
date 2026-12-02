// ---------------------------------------------------------------------------
// test_gpu_pattern_glsl.cpp -- O168 stage 3: the procedural surface pattern's GLSL (engine/render_gl/pattern_glsl.hpp) against the CPU module (render/surface_pattern.hpp), run in a compute
// shader built from the very string the fragment shader includes. The integer parts (the PCG hash, the cell hash, the 12-bit smoothstep, the 16-bit lerp, the octave seed, the lattice noise
// from the same float inputs) are EQUAL, no tolerance: that is what lets two renderers draw the same asphalt. The colour of every kind at every footprint is held to one 8-bit level over a
// million positions. Skips by name where no display or GL 4.3 context exists, like the other Gpu* tests.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <glm/glm.hpp>

#include "render/surface_pattern.hpp"
#include "render_gl/pattern_glsl.hpp"

// glad here is a GL 3.3 core loader: the compute entry points are loaded by hand, and the constants a 4.3 context adds are named (as tools/flow_movie/blowup_gpu.hpp does).
#ifndef GL_COMPUTE_SHADER
#define GL_COMPUTE_SHADER 0x91B9
#endif
#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER 0x90D2
#endif
#ifndef GL_SHADER_STORAGE_BARRIER_BIT
#define GL_SHADER_STORAGE_BARRIER_BIT 0x00002000
#endif
#ifndef GL_BUFFER_UPDATE_BARRIER_BIT
#define GL_BUFFER_UPDATE_BARRIER_BIT 0x00000200
#endif

namespace {

using PfnDispatchCompute = void(APIENTRYP)(GLuint, GLuint, GLuint);
using PfnMemoryBarrier = void(APIENTRYP)(GLbitfield);
PfnDispatchCompute g_dispatch = nullptr;
PfnMemoryBarrier g_barrier = nullptr;

using spade::render::PatternKind;
using spade::render::SurfacePattern;

std::string g_last_glfw_error;
void record_glfw_error(int code, const char* description) { g_last_glfw_error = "GLFW error " + std::to_string(code) + ": " + (description != nullptr ? description : ""); }

constexpr uint32_t kModeInts = 1, kModeNoise = 2, kModeAlbedo = 3;

// The compute pass: one thread an item. Inputs are 4 words an item (binding 0); outputs 4 words an item (binding 1); the pattern's parameters are binding 2.
constexpr const char* kHarness = R"GLSL(
layout(local_size_x = 64) in;
layout(std430, binding = 0) readonly buffer In { uint uIn[]; };
layout(std430, binding = 1) writeonly buffer Out { uint uOut[]; };
layout(std430, binding = 2) readonly buffer Params { PatternParams uParams; };
uniform uint uCount;
uniform uint uFootprintBits;
void main() {
    uint i = gl_GlobalInvocationID.x;
    if (i >= uCount) return;
    uint a = uIn[4u * i], b = uIn[4u * i + 1u], c = uIn[4u * i + 2u], d = uIn[4u * i + 3u];
#if MODE == 1
    uOut[4u * i] = pattern_hash32(a);
    uOut[4u * i + 1u] = pattern_cell_hash(int(a), int(b), int(c), d);
    uOut[4u * i + 2u] = pattern_smooth(b % 4097u);
    uOut[4u * i + 3u] = pattern_lerp16(a & 0xFFFFu, b & 0xFFFFu, c % 4097u) ^ (pattern_octave_seed(d, a % 5u) << 16u);
#elif MODE == 2
    uOut[4u * i] = pattern_noise16(a, uintBitsToFloat(b), uintBitsToFloat(c), uintBitsToFloat(d));
#else
    vec3 pos = vec3(uintBitsToFloat(a), uintBitsToFloat(b), uintBitsToFloat(c));
    vec3 col = pattern_albedo(uParams, pos, uintBitsToFloat(uFootprintBits));
    uOut[4u * i] = floatBitsToUint(col.x);
    uOut[4u * i + 1u] = floatBitsToUint(col.y);
    uOut[4u * i + 2u] = floatBitsToUint(col.z);
#endif
}
)GLSL";

struct Gpu {
    GLuint program = 0, in = 0, out = 0, params = 0;
    std::string error;
};

[[nodiscard]] Gpu build(uint32_t mode) {
    Gpu g;
    const std::string header = "#version 430\n#define MODE " + std::to_string(mode) + "\n";
    const char* sources[3] = {header.c_str(), spade::render_gl::kPatternGlsl, kHarness};
    const GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
    glShaderSource(shader, 3, sources, nullptr);
    glCompileShader(shader);
    GLint ok = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetShaderInfoLog(shader, len, nullptr, log.data());
        g.error = "compile: " + log;
        glDeleteShader(shader);
        return g;
    }
    g.program = glCreateProgram();
    glAttachShader(g.program, shader);
    glLinkProgram(g.program);
    glDeleteShader(shader);
    glGetProgramiv(g.program, GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetProgramiv(g.program, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetProgramInfoLog(g.program, len, nullptr, log.data());
        g.error = "link: " + log;
        return g;
    }
    glGenBuffers(1, &g.in);
    glGenBuffers(1, &g.out);
    glGenBuffers(1, &g.params);
    return g;
}

// 64 bytes, std430: the shader's PatternParams.
struct GpuParams {
    float colour_a[4];
    float colour_b[4];
    uint32_t kind, seed, axis;
    float inv_scale, scale, contrast;
    uint32_t pad0 = 0, pad1 = 0;
};
static_assert(sizeof(GpuParams) == 64);

[[nodiscard]] GpuParams params_of(const SurfacePattern& p) {
    GpuParams g{};
    g.colour_a[0] = p.colour_a.x, g.colour_a[1] = p.colour_a.y, g.colour_a[2] = p.colour_a.z, g.colour_a[3] = 1.0f;
    g.colour_b[0] = p.colour_b.x, g.colour_b[1] = p.colour_b.y, g.colour_b[2] = p.colour_b.z, g.colour_b[3] = 1.0f;
    g.kind = static_cast<uint32_t>(p.kind);
    g.seed = p.seed;
    g.axis = p.axis;
    g.inv_scale = 1.0f / p.scale_m;  // the CPU's own division, so the reciprocal is the same float on both sides
    g.scale = p.scale_m;
    g.contrast = p.contrast;
    return g;
}

// Runs the pass over `items` (4 words each) and returns 4 words each.
[[nodiscard]] std::vector<uint32_t> run(Gpu& g, const std::vector<uint32_t>& items, const GpuParams& params, uint32_t footprint_bits) {
    const uint32_t count = static_cast<uint32_t>(items.size() / 4u);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g.in);
    glBufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(items.size() * sizeof(uint32_t)), items.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g.out);
    glBufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(items.size() * sizeof(uint32_t)), nullptr, GL_DYNAMIC_READ);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g.params);
    glBufferData(GL_SHADER_STORAGE_BUFFER, sizeof(GpuParams), &params, GL_STATIC_DRAW);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, g.in);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, g.out);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, g.params);
    glUseProgram(g.program);
    glUniform1ui(glGetUniformLocation(g.program, "uCount"), count);
    glUniform1ui(glGetUniformLocation(g.program, "uFootprintBits"), footprint_bits);
    g_dispatch((count + 63u) / 64u, 1, 1);
    g_barrier(GL_BUFFER_UPDATE_BARRIER_BIT | GL_SHADER_STORAGE_BARRIER_BIT);
    std::vector<uint32_t> result(items.size());
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g.out);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, static_cast<GLsizeiptr>(result.size() * sizeof(uint32_t)), result.data());
    return result;
}

class GpuPatternGlsl : public ::testing::Test {
  protected:
    void SetUp() override {
        glfwSetErrorCallback(record_glfw_error);
        g_last_glfw_error.clear();
        if (glfwInit() != GLFW_TRUE) GTEST_SKIP() << "GLFW could not initialise; no display is available to this process. " << g_last_glfw_error;
        glfw_initialised_ = true;
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        window_ = glfwCreateWindow(64, 64, "spade GpuPatternGlsl", nullptr, nullptr);
        if (window_ == nullptr) GTEST_SKIP() << "no OpenGL 4.3 core context on this machine. " << g_last_glfw_error;
        glfwMakeContextCurrent(window_);
        if (gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)) == 0) GTEST_SKIP() << "glad could not load GL entry points";
        g_dispatch = reinterpret_cast<PfnDispatchCompute>(glfwGetProcAddress("glDispatchCompute"));
        g_barrier = reinterpret_cast<PfnMemoryBarrier>(glfwGetProcAddress("glMemoryBarrier"));
        if (g_dispatch == nullptr || g_barrier == nullptr) GTEST_SKIP() << "this GL context has no compute shaders";
    }
    void TearDown() override {
        if (window_ != nullptr) glfwDestroyWindow(window_);
        if (glfw_initialised_) glfwTerminate();
    }

  private:
    GLFWwindow* window_ = nullptr;
    bool glfw_initialised_ = false;
};

// A deterministic stream of words (a 64-bit LCG, its high half), with the edge values first.
[[nodiscard]] std::vector<uint32_t> words(std::size_t n) {
    std::vector<uint32_t> w = {0u, 1u, 2u, 0x7FFFFFFFu, 0x80000000u, 0x80000001u, 0xFFFFFFFEu, 0xFFFFFFFFu, 0x9E3779B9u, 4095u, 4096u, 65535u, 65536u};
    uint64_t s = 0x243F6A8885A308D3ull;
    while (w.size() < n) {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        w.push_back(static_cast<uint32_t>(s >> 32u));
    }
    w.resize(n);
    return w;
}

}  // namespace

TEST_F(GpuPatternGlsl, TheIntegerPartsAreEqualToTheCpusWithNoTolerance) {
    Gpu g = build(kModeInts);
    ASSERT_TRUE(g.error.empty()) << g.error;
    constexpr std::size_t kItems = 1u << 20;
    const std::vector<uint32_t> w = words(4u * kItems + 8u);
    std::vector<uint32_t> items(4u * kItems);
    for (std::size_t i = 0; i < kItems; ++i) {
        items[4u * i] = w[4u * i];
        items[4u * i + 1u] = w[4u * i + 1u];
        items[4u * i + 2u] = w[4u * i + 2u];
        items[4u * i + 3u] = w[4u * i + 3u];
    }
    for (uint32_t t = 0; t <= 4096u; ++t) {  // every smoothstep input, in the second word
        items[4u * t + 1u] = t;
        items[4u * t + 2u] = t;
    }
    const std::vector<uint32_t> out = run(g, items, GpuParams{}, 0u);
    ASSERT_EQ(out.size(), items.size());
    std::size_t bad_hash = 0, bad_cell = 0, bad_smooth = 0, bad_lerp = 0;
    for (std::size_t i = 0; i < kItems; ++i) {
        const uint32_t a = items[4u * i], b = items[4u * i + 1u], c = items[4u * i + 2u], d = items[4u * i + 3u];
        bad_hash += out[4u * i] != spade::render::pattern_hash32(a);
        bad_cell += out[4u * i + 1u] != spade::render::pattern_cell_hash(static_cast<int32_t>(a), static_cast<int32_t>(b), static_cast<int32_t>(c), d);
        bad_smooth += out[4u * i + 2u] != spade::render::pattern_smooth(b % 4097u);
        const uint32_t lerp = spade::render::pattern_lerp16(a & 0xFFFFu, b & 0xFFFFu, c % 4097u) ^ (spade::render::pattern_octave_seed(d, a % 5u) << 16u);
        bad_lerp += out[4u * i + 3u] != lerp;
    }
    EXPECT_EQ(bad_hash, 0u) << "pattern_hash32 of " << kItems << " words";
    EXPECT_EQ(bad_cell, 0u) << "pattern_cell_hash, signed cells included";
    EXPECT_EQ(bad_smooth, 0u) << "pattern_smooth, every input 0 to 4096 among them";
    EXPECT_EQ(bad_lerp, 0u) << "pattern_lerp16 and pattern_octave_seed";
}

TEST_F(GpuPatternGlsl, TheLatticeNoiseFromTheSameFloatsIsEqualToTheCpusWithNoTolerance) {
    Gpu g = build(kModeNoise);
    ASSERT_TRUE(g.error.empty()) << g.error;
    constexpr std::size_t kItems = 1u << 20;
    const std::vector<uint32_t> w = words(4u * kItems);
    std::vector<uint32_t> items(4u * kItems);
    const auto lattice_float = [](uint32_t word, std::size_t i) {  // a coordinate: a spread of magnitudes, exact lattice points, a hair either side of them, and the clamp's ends
        const float span[] = {2.0f, 40.0f, 1.0e3f, 1.0e5f, 1.0e8f};
        const float u = (static_cast<float>(word) * (1.0f / 4294967296.0f) - 0.5f) * 2.0f * span[i % 5u];
        switch (i % 7u) {
            case 0: return std::floor(u);
            case 1: return std::nextafter(std::floor(u), 1.0e30f);
            case 2: return std::nextafter(std::floor(u), -1.0e30f);
            case 3: return i % 14u == 3u ? 2.0e9f : -2.0e9f;
            default: return u;
        }
    };
    for (std::size_t i = 0; i < kItems; ++i) {
        items[4u * i] = w[4u * i];
        items[4u * i + 1u] = std::bit_cast<uint32_t>(lattice_float(w[4u * i + 1u], i));
        items[4u * i + 2u] = std::bit_cast<uint32_t>(lattice_float(w[4u * i + 2u], i / 3u));
        items[4u * i + 3u] = std::bit_cast<uint32_t>(lattice_float(w[4u * i + 3u], i / 5u));
    }
    const std::vector<uint32_t> out = run(g, items, GpuParams{}, 0u);
    std::size_t bad = 0;
    for (std::size_t i = 0; i < kItems; ++i) {
        const uint32_t cpu = spade::render::pattern_noise16(items[4u * i], std::bit_cast<float>(items[4u * i + 1u]), std::bit_cast<float>(items[4u * i + 2u]), std::bit_cast<float>(items[4u * i + 3u]));
        bad += out[4u * i] != cpu;
    }
    EXPECT_EQ(bad, 0u) << "pattern_noise16 of " << kItems << " (seed, u) from the same floats";
}

TEST_F(GpuPatternGlsl, EveryKindAtEveryFootprintIsWithinOneEightBitLevelOfTheCpuOverAMillionPositions) {
    Gpu g = build(kModeAlbedo);
    ASSERT_TRUE(g.error.empty()) << g.error;
    constexpr std::size_t kItems = 1u << 20;
    const std::vector<uint32_t> w = words(3u * kItems);
    std::vector<uint32_t> items(4u * kItems, 0u);
    for (std::size_t i = 0; i < kItems; ++i) {
        glm::vec3 p;
        for (int k = 0; k < 3; ++k) {
            const float u = (static_cast<float>(w[3u * i + static_cast<std::size_t>(k)]) * (1.0f / 4294967296.0f) - 0.5f) * 400.0f;
            p[k] = (i % 11u == static_cast<std::size_t>(k) + 3u) ? std::floor(u * 4.0f) * 0.25f : u;  // some sit exactly on a quarter-metre lattice: cell edges
        }
        items[4u * i] = std::bit_cast<uint32_t>(p.x);
        items[4u * i + 1u] = std::bit_cast<uint32_t>(p.y);
        items[4u * i + 2u] = std::bit_cast<uint32_t>(p.z);
    }
    std::vector<SurfacePattern> patterns(5);
    patterns[0] = SurfacePattern{.kind = PatternKind::checker, .colour_a = {0.9f, 0.8f, 0.1f}, .colour_b = {0.1f, 0.2f, 0.7f}, .scale_m = 0.37f};
    patterns[1] = SurfacePattern{.kind = PatternKind::stripes, .colour_a = {0.05f, 0.05f, 0.05f}, .colour_b = {0.95f, 0.9f, 0.85f}, .scale_m = 0.21f, .axis = 2};
    patterns[2] = SurfacePattern{.kind = PatternKind::asphalt, .colour_a = {0.1f, 0.1f, 0.11f}, .colour_b = {0.45f, 0.44f, 0.42f}, .scale_m = 0.3f, .contrast = 0.8f, .seed = 12345u};
    patterns[3] = SurfacePattern{.kind = PatternKind::grass, .colour_a = {0.1f, 0.3f, 0.05f}, .colour_b = {0.5f, 0.7f, 0.2f}, .scale_m = 0.45f, .contrast = 0.9f, .seed = 99u, .axis = 0};
    patterns[4] = SurfacePattern{.kind = PatternKind::carbon, .colour_a = {0.04f, 0.045f, 0.05f}, .colour_b = {0.14f, 0.15f, 0.16f}, .scale_m = 0.31f};  // slice D: the 2/2 twill, GLSL held to the C++ at every footprint
    const char* names[] = {"checker", "stripes", "asphalt", "grass", "carbon"};
    const auto level = [](float c) { return static_cast<int>(std::lround(255.0f * std::min(1.0f, std::max(0.0f, c)))); };
    for (std::size_t pi = 0; pi < patterns.size(); ++pi) {
        for (const float footprint : {0.0f, 0.0004f, 0.005f, 0.07f, 1.5f}) {
            const std::vector<uint32_t> out = run(g, items, params_of(patterns[pi]), std::bit_cast<uint32_t>(footprint));
            std::size_t over = 0;
            int worst = 0;
            for (std::size_t i = 0; i < kItems; ++i) {
                const glm::vec3 p(std::bit_cast<float>(items[4u * i]), std::bit_cast<float>(items[4u * i + 1u]), std::bit_cast<float>(items[4u * i + 2u]));
                const glm::vec3 cpu = spade::render::pattern_albedo(patterns[pi], p, footprint);
                for (std::size_t k = 0; k < 3; ++k) {
                    const int d = std::abs(level(std::bit_cast<float>(out[4u * i + k])) - level(cpu[static_cast<int>(k)]));
                    worst = std::max(worst, d);
                    over += d > 1;
                }
            }
            EXPECT_EQ(over, 0u) << names[pi] << " at footprint " << footprint << " m: components more than one level off, worst " << worst;
        }
    }
}
