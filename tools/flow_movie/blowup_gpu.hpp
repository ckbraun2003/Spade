// The blow-up film's GPU sampling pass (O186): the field library's formulas (tools/blowup_viz/blowup_viz.hpp) ported to a GL 4.3 compute shader. The CPU library is the reference; the parity
// test (tests/test_gpu_blowup_field.cpp) pins this pass to it, per component, at named points. First slice: the similarity coordinates (solve_q with a FIXED Newton count, eta, X).
//
// The vendored glad stops at GL 4.1 (see engine/render_gl/gl_renderer.cpp), so the two 4.2/4.3 functions this pass needs (glDispatchCompute, glMemoryBarrier) are loaded here through the caller's
// loader, and the three enums are defined behind #ifndef. The caller's GL context must be current on the calling thread, 4.3 core.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <glad/glad.h>

#include "core/error.hpp"
#include "../blowup_viz/blowup_viz.hpp"

#ifndef GL_COMPUTE_SHADER
#define GL_COMPUTE_SHADER 0x91B9
#endif
#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER 0x90D2
#endif
#ifndef GL_SHADER_STORAGE_BARRIER_BIT
#define GL_SHADER_STORAGE_BARRIER_BIT 0x00002000
#endif

namespace flow_movie {

using GlLoader = void* (*)(const char*);

// The Newton iterations of solve_q on the GPU: the library's 200 (to 1e-16) are for a double and a point; fp32 converges in far fewer from the library's own monotone start.
inline constexpr int kBlowupGpuNewtonIterations = 10;

struct GpuSimilarity {
    float q = 0.0f;
    float eta = 0.0f;
    float x = 0.0f;
};

class BlowupGpu {
  public:
    // Refused (Code::unavailable) where the context lacks the entry points; Code::internal with the driver's log where the shader does not build.
    [[nodiscard]] static spade::Result<std::unique_ptr<BlowupGpu>> create(GlLoader loader, double h);
    ~BlowupGpu();
    BlowupGpu(const BlowupGpu&) = delete;
    BlowupGpu& operator=(const BlowupGpu&) = delete;

    // The similarity coordinates of each (r, z, tau), computed in fp32 on the GPU (the inputs are fp32).
    [[nodiscard]] spade::Result<std::vector<GpuSimilarity>> similarity(const std::vector<std::array<float, 3>>& points);

  private:
    BlowupGpu() = default;
    using PfnDispatchCompute = void(APIENTRYP)(GLuint, GLuint, GLuint);
    using PfnMemoryBarrier = void(APIENTRYP)(GLbitfield);
    PfnDispatchCompute dispatch_ = nullptr;
    PfnMemoryBarrier barrier_ = nullptr;
    GLuint program_ = 0;
    GLuint in_ = 0, out_ = 0;
    double h_ = 0.0;
};

namespace blowup_gpu_detail {

// The shader, in two parts: a header built at run time (the version line and the Newton count) and this body. fp32 throughout in this slice.
inline constexpr const char* kShader = R"GLSL(
layout(local_size_x = 64) in;
layout(std430, binding = 0) readonly buffer Points { vec4 points[]; };
layout(std430, binding = 1) writeonly buffer Result { vec4 result[]; };
uniform float h;
uniform uint count;

// root of q - z^2 q^(2h) = tau with q > |z|^(1/D): the library's solve_q, Newton from its monotone start, a fixed count of steps
float solve_q(float z, float tau) {
    float z2 = z * z;
    float q = (z == 0.0 ? 0.0 : pow(abs(z), 1.0 / (0.5 - h))) + tau / (1.0 - 2.0 * h);
    for (int i = 0; i < NEWTON; ++i) {
        float qp = pow(q, 2.0 * h);
        float g = q - z2 * qp - tau;
        float gp = 1.0 - 2.0 * h * z2 * qp / q;
        q -= g / gp;
    }
    return q;
}

void main() {
    uint i = gl_GlobalInvocationID.x;
    if (i >= count) return;
    float r = points[i].x;
    float z = points[i].y;
    float tau = points[i].z;
    float q = solve_q(z, tau);
    float eta = z * pow(q, -(0.5 - h));
    float x = r * r / (2.0 * q);
    result[i] = vec4(q, eta, x, 0.0);
}
)GLSL";

}  // namespace blowup_gpu_detail

inline spade::Result<std::unique_ptr<BlowupGpu>> BlowupGpu::create(GlLoader loader, double h) {
    std::unique_ptr<BlowupGpu> gpu(new BlowupGpu());
    gpu->h_ = h;
    gpu->dispatch_ = reinterpret_cast<PfnDispatchCompute>(loader("glDispatchCompute"));
    gpu->barrier_ = reinterpret_cast<PfnMemoryBarrier>(loader("glMemoryBarrier"));
    if (gpu->dispatch_ == nullptr || gpu->barrier_ == nullptr) {
        return std::unexpected(spade::Error{spade::Code::unavailable, "BlowupGpu: this GL context has no compute shaders (glDispatchCompute / glMemoryBarrier not found)"});
    }
    const GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
    const std::string header = "#version 430\n#define NEWTON " + std::to_string(kBlowupGpuNewtonIterations) + "\n";
    const char* sources[2] = {header.c_str(), blowup_gpu_detail::kShader};
    glShaderSource(shader, 2, sources, nullptr);
    glCompileShader(shader);
    GLint ok = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetShaderInfoLog(shader, len, nullptr, log.data());
        glDeleteShader(shader);
        return std::unexpected(spade::Error{spade::Code::internal, "BlowupGpu: compute shader: " + log});
    }
    gpu->program_ = glCreateProgram();
    glAttachShader(gpu->program_, shader);
    glLinkProgram(gpu->program_);
    glDeleteShader(shader);
    glGetProgramiv(gpu->program_, GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        glGetProgramiv(gpu->program_, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        glGetProgramInfoLog(gpu->program_, len, nullptr, log.data());
        return std::unexpected(spade::Error{spade::Code::internal, "BlowupGpu: link: " + log});
    }
    glGenBuffers(1, &gpu->in_);
    glGenBuffers(1, &gpu->out_);
    return gpu;
}

inline BlowupGpu::~BlowupGpu() {
    if (in_ != 0) glDeleteBuffers(1, &in_);
    if (out_ != 0) glDeleteBuffers(1, &out_);
    if (program_ != 0) glDeleteProgram(program_);
}

inline spade::Result<std::vector<GpuSimilarity>> BlowupGpu::similarity(const std::vector<std::array<float, 3>>& points) {
    std::vector<GpuSimilarity> out(points.size());
    if (points.empty()) return out;
    std::vector<float> in(points.size() * 4u, 0.0f);
    for (size_t i = 0; i < points.size(); ++i) {
        in[4 * i] = points[i][0];
        in[4 * i + 1] = points[i][1];
        in[4 * i + 2] = points[i][2];
    }
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, in_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(in.size() * sizeof(float)), in.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, out_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(in.size() * sizeof(float)), nullptr, GL_DYNAMIC_READ);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, in_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, out_);
    glUseProgram(program_);
    glUniform1f(glGetUniformLocation(program_, "h"), static_cast<float>(h_));
    glUniform1ui(glGetUniformLocation(program_, "count"), static_cast<GLuint>(points.size()));
    dispatch_(static_cast<GLuint>((points.size() + 63u) / 64u), 1u, 1u);
    barrier_(GL_SHADER_STORAGE_BARRIER_BIT);
    std::vector<float> back(in.size());
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, out_);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, static_cast<GLsizeiptr>(back.size() * sizeof(float)), back.data());
    if (const GLenum error = glGetError(); error != GL_NO_ERROR) {
        return std::unexpected(spade::Error{spade::Code::internal, "BlowupGpu: GL error " + std::to_string(error)});
    }
    for (size_t i = 0; i < points.size(); ++i) out[i] = GpuSimilarity{back[4 * i], back[4 * i + 1], back[4 * i + 2]};
    return out;
}

}  // namespace flow_movie
