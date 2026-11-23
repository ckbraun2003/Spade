// The blow-up film's GPU sampling pass (O186): the field library's formulas (tools/blowup_viz/blowup_viz.hpp) ported to a GL 4.3 compute shader. The CPU library is the reference; the parity
// test (tests/test_gpu_blowup_field.cpp) pins this pass to it, per component, at named points. Slices so far: the similarity coordinates (solve_q with a FIXED Newton count, eta, X) and the table-free
// pieces of the profile (the smooth step w, the axial profile U, v0).
//
// The vendored glad stops at GL 4.1 (see engine/render_gl/gl_renderer.cpp), so the two 4.2/4.3 functions this pass needs (glDispatchCompute, glMemoryBarrier) are loaded here through the caller's
// loader, and the three enums are defined behind #ifndef. The caller's GL context must be current on the calling thread, 4.3 core.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <glad/glad.h>

#include "core/error.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"
#include "blowup_field.hpp"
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

// The profile pieces that need no table, at (X, eta): the smooth step w between X_blend and X_b, U (the axial profile) and v0.
struct GpuProfile {
    float w = 0.0f;
    float u = 0.0f;
    float v0 = 0.0f;
};

struct GpuVelocity {
    float r = 0.0f;
    float theta = 0.0f;
    float z = 0.0f;
};

// The library's two heat tables (log (1 - H) for Z <= 1, log H for Z > 1, at ln Z = u_min + k du, read by 6-point Lagrange) and the kappa(d) nodes and values, as the library hands them over
// (Field::gpu_tables(), Physics), narrowed to fp32 for upload.
struct GpuTableData {
    std::vector<float> defect;  // log(1 - H) at the nodes
    std::vector<float> heat;    // log H at the nodes
    std::vector<float> kappa;   // the kappa nodes d, then as many kappa values
    int table_n = 0;
    int kappa_n = 0;
    double u_min = 0.0, u_max = 0.0, du = 0.0;
};

[[nodiscard]] inline GpuTableData gpu_table_data_of(const spade::blowup_viz::Field& field) {
    const spade::blowup_viz::GpuTables g = field.gpu_tables();
    GpuTableData data;
    data.table_n = static_cast<int>(g.d_table.v.size());
    data.kappa_n = static_cast<int>(g.kappa_nodes.size());
    data.u_min = g.u_min;
    data.u_max = g.u_max;
    data.du = g.du;
    for (const double v : g.d_table.v) data.defect.push_back(static_cast<float>(v));
    for (const double v : g.h_table.v) data.heat.push_back(static_cast<float>(v));
    for (const double v : g.kappa_nodes) data.kappa.push_back(static_cast<float>(v));
    for (const double v : g.kappa_values) data.kappa.push_back(static_cast<float>(v));
    return data;
}

struct GpuVorticity {
    float r = 0.0f;
    float theta = 0.0f;
    float z = 0.0f;
    float magnitude = 0.0f;
};

class BlowupGpu {
  public:
    // Refused (Code::unavailable) where the context lacks the entry points; Code::internal with the driver's log where the shader does not build.
    [[nodiscard]] static spade::Result<std::unique_ptr<BlowupGpu>> create(GlLoader loader, const spade::blowup_viz::Field& field);
    ~BlowupGpu();
    BlowupGpu(const BlowupGpu&) = delete;
    BlowupGpu& operator=(const BlowupGpu&) = delete;

    // The similarity coordinates of each (r, z, tau), computed in fp32 on the GPU (the inputs are fp32).
    [[nodiscard]] spade::Result<std::vector<GpuSimilarity>> similarity(const std::vector<std::array<float, 3>>& points);
    // One frame's volume, as sample_blowup_volume makes it on the CPU (the same box, the same channels: u, v, w, |omega| and q_hat by central differences of the velocity at half a cell, in the provider's
    // scaling: the velocity and vorticity times value_scale at the physical point p * zoom; the paper's (x1, x2, z) is this engine's (x, -z, y)), written as half-precision texels and read back whole.
    [[nodiscard]] spade::Result<spade::FlowVolume> sample_volume(const BlowupBox& box, double tau, double zoom, double value_scale);
    // The Q-criterion, Q = -1/2 tr(G^2) of the velocity gradient, at each (r, z, tau): the library's analytic gradient (the paper's chain rule through q(z, tau) and eta, no difference of the velocity).
    [[nodiscard]] spade::Result<std::vector<float>> q_criterion(const std::vector<std::array<float, 3>>& points);
    // The velocity (cylindrical components) at each (r, z, tau).
    [[nodiscard]] spade::Result<std::vector<GpuVelocity>> velocity(const std::vector<std::array<float, 3>>& points);
    // The vorticity (cylindrical components and magnitude) at each (r, z, tau), by the library's chain rule with its 5-point stencils on the profile pieces.
    [[nodiscard]] spade::Result<std::vector<GpuVorticity>> vorticity(const std::vector<std::array<float, 3>>& points);
    // The table-free profile pieces at each (X, eta).
    [[nodiscard]] spade::Result<std::vector<GpuProfile>> profile(const std::vector<std::array<float, 2>>& points);

  private:
    BlowupGpu() = default;
    [[nodiscard]] spade::Result<std::vector<std::array<float, 4>>> run(int mode, const std::vector<std::array<float, 4>>& in);
    void bind_program(int mode, size_t count);  // uses the program, sets the library's parameters and the mode
    void dispatch_cells(size_t count);          // one invocation per point or cell, laid out over a 2-D grid of groups (a dimension holds at most 65535)
    [[nodiscard]] GLint uniform(const char* name) const { return glGetUniformLocation(program_, name); }
    uint32_t stride_ = 0;
    using PfnDispatchCompute = void(APIENTRYP)(GLuint, GLuint, GLuint);
    using PfnMemoryBarrier = void(APIENTRYP)(GLbitfield);
    PfnDispatchCompute dispatch_ = nullptr;
    PfnMemoryBarrier barrier_ = nullptr;
    GLuint program_ = 0;
    GLuint in_ = 0, out_ = 0, defect_ = 0, heat_ = 0, kappa_ = 0, volume_v_ = 0, volume_s_ = 0, flag_ = 0;
    spade::blowup_viz::Params params_;
    double inv_gamma_ = 1.0;  // 1 / Gamma(1 + h), the exterior's large-Z tail
};

namespace blowup_gpu_detail {

// The shader, in two parts: a header built at run time (the version line and the Newton count) and this body. fp32 throughout so far.
inline constexpr const char* kShader = R"GLSL(
layout(local_size_x = 64) in;
layout(std430, binding = 0) readonly buffer Points { vec4 points[]; };
layout(std430, binding = 1) writeonly buffer Result { vec4 result[]; };
uniform int mode;  // 0: similarity of (r, z, tau); 1: profile pieces at (X, eta); 2: velocity at (r, z, tau)
uniform uint count;
uniform float h;
uniform float x_v;
uniform float x_b;
uniform float x_blend;
uniform float u_amp;
uniform float x_scale;
uniform float c_inf;
uniform float inv_gamma;  // 1 / Gamma(1 + h)
uniform uint stride;      // the invocations of one row of the dispatch (a point or a cell is gid.y * stride + gid.x)
// mode 4 (the volume): the box, the frame's tau, zoom and value scale
uniform vec3 vol_origin;
uniform float vol_cell;
uniform uvec3 vol_n;
uniform float frame_tau;
uniform float zoom;
uniform float value_scale;
layout(std430, binding = 5) writeonly buffer VolumeV { uint volume_v[]; };  // u, v, w, dye as binary16 pairs
layout(std430, binding = 6) writeonly buffer VolumeS { uint volume_s[]; };  // pressure, |omega|, q_hat, lambda2
layout(std430, binding = 7) buffer Flag { uint first_bad; };                // the lowest cell holding a value that is not finite or is past binary16
layout(std430, binding = 2) readonly buffer DefectTable { float defect_table[]; };  // log(1 - H) at ln Z = U_MIN + k DU
layout(std430, binding = 3) readonly buffer HeatTable { float heat_table[]; };      // log H
layout(std430, binding = 4) readonly buffer KappaTable { float kappa_table[]; };    // KAPPA_N nodes d, then the values kappa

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

// C-infinity step: 0 for s <= 0, 1 for s >= 1
float smooth_step(float s) {
    if (s <= 0.0) return 0.0;
    if (s >= 1.0) return 1.0;
    float a = exp(-1.0 / s);
    float b = exp(-1.0 / (1.0 - s));
    return a / (a + b);
}

float bump(float s) { return (s > -1.0 && s < 1.0) ? exp(1.0 - 1.0 / (1.0 - s * s)) : 0.0; }

// psi = X^2 b(X / X_v); psi'(X) = b (2X - 2 X^3 / (X_v^2 (1 - s^2)^2))
float psi_prime(float x) {
    float s = x / x_v;
    if (!(s > -1.0 && s < 1.0)) return 0.0;
    float om = 1.0 - s * s;
    return bump(s) * (2.0 * x - 2.0 * x * x * x / (x_v * x_v * om * om));
}

// a table read by the library's 6-point Lagrange interpolation, the stencil clamped inside the table; differences from the stencil's third node, which keep fp32 rounding small
float table_at(bool heat, float u) {
    float t = (u - U_MIN) / DU;
    int k = int(floor(t)) - 2;
    k = clamp(k, 0, TABLE_N - 6);
    float base = heat ? heat_table[k + 2] : defect_table[k + 2];
    float sum = 0.0;
    for (int a = 0; a < 6; ++a) {
        float l = 1.0;
        for (int b = 0; b < 6; ++b) {
            if (b != a) l *= (t - float(k + b)) / float(a - b);
        }
        sum += l * ((heat ? heat_table[k + a] : defect_table[k + a]) - base);
    }
    return base + sum;
}

// 1 - H(Z) for 0 < Z <= 1 (below the table the first-order law h (1 + h) Z)
float heat_defect_small(float z) {
    float u = log(z);
    if (u < U_MIN) return h * (1.0 + h) * z;
    return exp(table_at(false, u));
}

// H(Z) for Z > 1 (past the table the power-law tail)
float heat_large(float z) {
    float u = log(z);
    if (u > U_MAX) return pow(z, -h) * inv_gamma;
    return exp(table_at(true, u));
}

// H(Z), Z >= 0
float heat_h(float z) {
    if (z == 0.0) return 1.0;
    return z <= 1.0 ? 1.0 - heat_defect_small(z) : heat_large(z);
}

// kappa(d): barycentric interpolation at the Chebyshev-Lobatto nodes, as the library does
float kappa(float d) {
    float num = 0.0;
    float den = 0.0;
    for (int j = 0; j < KAPPA_N; ++j) {
        float diff = d - kappa_table[j];
        float wgt = ((j % 2 == 0) ? 1.0 : -1.0) * ((j == 0 || j == KAPPA_N - 1) ? 0.5 : 1.0);
        if (diff == 0.0) return kappa_table[KAPPA_N + j];
        num += wgt / diff * kappa_table[KAPPA_N + j];
        den += wgt / diff;
    }
    return num / den;
}

// the profile F = E / sqrt(2X): the core's kappa(d) exp(-X / scale) blended by w into the exterior's c_inf X^-(1/2 + h) H(2d / X) / sqrt(2X)
float profile_f(float x, float eta) {
    float d = max(0.0, 1.0 - eta * eta);
    float w = smooth_step((x - x_blend) / (x_b - x_blend));
    float f = (1.0 - w) * kappa(d) * exp(-x / x_scale);
    if (w > 0.0) f += w * c_inf * pow(x, -(0.5 + h)) * heat_h(2.0 * d / x) / sqrt(2.0 * x);
    return f;
}

// the profile pieces at (X, eta), as the library's F, U, v0
float u_at(float x, float eta) { return u_amp * eta * psi_prime(x); }
float v0_at(float x, float eta) {
    float l = 1.0 - 2.0 * h * eta * eta;
    return u_amp * (2.0 * eta * eta * psi_prime(x) / l - x * bump(x / x_v));
}

// 1 - H(Z), Z >= 0
float heat_defect_z(float z) {
    if (z == 0.0) return 0.0;
    return z <= 1.0 ? heat_defect_small(z) : 1.0 - heat_large(z);
}

// the exterior's amplitude g(X) = c_inf X^-(1/2 + h) / sqrt(2X) = c_inf X^-(1 + h) / sqrt(2), X > 0
float g_ext(float x) { return c_inf * pow(x, -(0.5 + h)) / sqrt(2.0 * x); }

// d/dX of the smooth step w
float step_deriv(float x) {
    float t = (x - x_blend) / (x_b - x_blend);
    if (t <= 0.0 || t >= 1.0) return 0.0;
    float a = exp(-1.0 / t);
    float b = exp(-1.0 / (1.0 - t));
    if (!(a * b > 0.0)) return 0.0;
    float s = a + b;
    return a * b * (1.0 / (t * t) + 1.0 / ((1.0 - t) * (1.0 - t))) / (s * s) / (x_b - x_blend);
}

// F with its eta-independent exterior part w g taken out: F = w g + F_b, F_b = (1 - w) kappa(d) exp(-X / scale) - w g (1 - H(2d / X)). The far exterior is nearly irrotational, so F - w g is
// tiny next to F and its derivatives would be lost to fp32 cancellation if taken from F; taken from F_b, and with w g differentiated by hand, they are not.
float profile_fb(float x, float eta) {
    float d = max(0.0, 1.0 - eta * eta);
    float w = smooth_step((x - x_blend) / (x_b - x_blend));
    float fb = (1.0 - w) * kappa(d) * exp(-x / x_scale);
    if (w > 0.0) fb -= w * g_ext(x) * heat_defect_z(2.0 * d / x);
    return fb;
}

// the vorticity by the paper's chain rule on the smooth profile pieces F, U, v0 (the library's vorticity_at): 5-point derivatives in X (step 1e-3 (0.1 + X)) and in eta (step 1e-3) of F_b, U and v0,
// with the exterior part w g of F differentiated analytically (g' = -(1 + h) g / X); F + X F_X = g (X w' - h w) + F_b + X F_b,X and (2A + 1) F + 2 X F_X = 2 g X w' + 2 (F_b + X F_b,X) + 2 h F_b
vec3 vorticity_at(float x, float eta, float q, float r) {
    float a = 0.5 + h;
    float dd = 0.5 - h;
    float d = 1.0 - eta * eta;
    float l = 1.0 - 2.0 * h * eta * eta;
    float ex = 1e-3 * (0.1 + x);
    float ee = 1e-3;
    float w = smooth_step((x - x_blend) / (x_b - x_blend));
    float wp = step_deriv(x);
    float g = w > 0.0 ? g_ext(x) : 0.0;
    float fb = profile_fb(x, eta);
    float fbx = (-profile_fb(x + 2.0 * ex, eta) + 8.0 * profile_fb(x + ex, eta) - 8.0 * profile_fb(x - ex, eta) + profile_fb(x - 2.0 * ex, eta)) / (12.0 * ex);
    float fbe = (-profile_fb(x, eta + 2.0 * ee) + 8.0 * profile_fb(x, eta + ee) - 8.0 * profile_fb(x, eta - ee) + profile_fb(x, eta - 2.0 * ee)) / (12.0 * ee);
    float p = g * (x * wp - h * w) + fb + x * fbx;
    float rr = 2.0 * g * x * wp + 2.0 * (fb + x * fbx) + 2.0 * h * fb;
    float sx = sqrt(2.0 * x);
    float w_r = -sx * (d * fbe - eta * rr) / (q * l);
    float v0v = v0_at(x, eta);
    float v0e = (-v0_at(x, eta + 2.0 * ee) + 8.0 * v0_at(x, eta + ee) - 8.0 * v0_at(x, eta - ee) + v0_at(x, eta - 2.0 * ee)) / (12.0 * ee);
    float v0x = (-v0_at(x + 2.0 * ex, eta) + 8.0 * v0_at(x + ex, eta) - 8.0 * v0_at(x - ex, eta) + v0_at(x - 2.0 * ex, eta)) / (12.0 * ex);
    float ux = (-u_at(x + 2.0 * ex, eta) + 8.0 * u_at(x + ex, eta) - 8.0 * u_at(x - ex, eta) + u_at(x - 2.0 * ex, eta)) / (12.0 * ex);
    float w_theta = pow(q, -dd) * (r / (2.0 * q)) * (d * v0e - 2.0 * eta * v0v - 2.0 * eta * x * v0x) / l - pow(q, -a - 1.0) * r * ux;
    float w_z = 2.0 * pow(q, -a - 0.5) * p;
    return vec3(w_r, w_theta, w_z);
}

// the velocity in cylindrical components at (r, z, tau)
vec3 velocity_cyl(float r, float z, float tau) {
    float q = solve_q(z, tau);
    float eta = z * pow(q, -(0.5 - h));
    float x = r * r / (2.0 * q);
    float qa = pow(q, -(0.5 + h));
    float l = 1.0 - 2.0 * h * eta * eta;
    float pp = psi_prime(x);
    float v0 = u_amp * (2.0 * eta * eta * pp / l - x * bump(x / x_v));
    float e = sqrt(2.0 * x) * profile_f(x, eta);
    return vec3(r > 0.0 ? x * v0 / r : 0.0, qa * e, qa * u_amp * eta * pp);
}

// The Q-criterion Q = -1/2 tr(G^2) from the analytic velocity gradient (the library's velocity_gradient_cyl: the paper's chain rule through q(z, tau) and eta = z q^-D, the profile pieces
// differentiated by 5-point stencils), in the same fp32 form as vorticity_at: F = w g + F_b with w g differentiated by hand, so that no entry is a cancellation of near-equal terms.
//   F = w g + F_b,  X F_X = -(1 + h) g w + X g w' + X F_b,X   (g' = -(1 + h) g / X),   (1 + h) F + X F_X = X g w' + (1 + h) F_b + X F_b,X
float q_criterion_at(float r, float z, float tau) {
    float q = solve_q(z, tau);
    float eta = z * pow(q, -(0.5 - h));
    float x = r * r / (2.0 * q);
    float a = 0.5 + h;
    float dd = 0.5 - h;
    float l = 1.0 - 2.0 * h * eta * eta;
    float qz = 2.0 * z * pow(q, 2.0 * h) / l;            // d q / d z at fixed tau
    float ez = pow(q, -dd) - dd * eta * qz / q;           // d eta / d z
    float ex = 1e-3 * (0.1 + x);
    float ee = 1e-3;
    float w = smooth_step((x - x_blend) / (x_b - x_blend));
    float wp = step_deriv(x);
    float g = w > 0.0 ? g_ext(x) : 0.0;
    float fb = profile_fb(x, eta);
    float fbx = (-profile_fb(x + 2.0 * ex, eta) + 8.0 * profile_fb(x + ex, eta) - 8.0 * profile_fb(x - ex, eta) + profile_fb(x - 2.0 * ex, eta)) / (12.0 * ex);
    float fbe = (-profile_fb(x, eta + 2.0 * ee) + 8.0 * profile_fb(x, eta + ee) - 8.0 * profile_fb(x, eta - ee) + profile_fb(x, eta - 2.0 * ee)) / (12.0 * ee);
    float f0 = g * w + fb;
    float xfx = -(1.0 + h) * g * w + x * g * wp + x * fbx;
    float s1 = x * g * wp + (1.0 + h) * fb + x * fbx;     // (1 + h) F + X F_X
    float v0v = v0_at(x, eta);
    float v0e = (-v0_at(x, eta + 2.0 * ee) + 8.0 * v0_at(x, eta + ee) - 8.0 * v0_at(x, eta - ee) + v0_at(x, eta - 2.0 * ee)) / (12.0 * ee);
    float v0x = (-v0_at(x + 2.0 * ex, eta) + 8.0 * v0_at(x + ex, eta) - 8.0 * v0_at(x - ex, eta) + v0_at(x - 2.0 * ex, eta)) / (12.0 * ex);
    float ux = (-u_at(x + 2.0 * ex, eta) + 8.0 * u_at(x + ex, eta) - 8.0 * u_at(x - ex, eta) + u_at(x - 2.0 * ex, eta)) / (12.0 * ex);
    float sx = sqrt(2.0 * x);
    float qa = pow(q, -a);
    float qa2 = pow(q, -a - 0.5);
    float g_rt = -qa2 * f0;                                // -u_theta / r
    float g_tr = qa2 * (f0 + 2.0 * xfx);                   // d_r u_theta
    float g_tz = qa * sx * (-(qz / q) * s1 + fbe * ez);    // d_z u_theta
    float g_rr = (0.5 * v0v + x * v0x) / q;                // d_r u_r
    float g_tt = v0v / (2.0 * q);                          // u_r / r
    float g_rz = r / (2.0 * q) * (-(qz / q) * (x * v0x + v0v) + v0e * ez);  // d_z u_r
    float g_zr = qa * ux * r / q;                          // d_r u_z
    float g_zz = -(g_rr + g_tt);                           // incompressibility
    float tr2 = g_rr * g_rr + g_tt * g_tt + g_zz * g_zz + 2.0 * (g_rt * g_tr + g_rz * g_zr);
    return -0.5 * tr2;
}

// the engine-frame velocity at world point p, in the provider's scaling: the paper's (x1, x2, z) is the engine's (x, -z, y), the physical point is p * zoom, the value is times value_scale
vec3 velocity_world(vec3 p) {
    vec3 ph = p * zoom;
    float x1 = ph.x;
    float x2 = -ph.z;
    float r = sqrt(x1 * x1 + x2 * x2);
    vec3 u = velocity_cyl(r, ph.y, frame_tau);  // (u_r, u_theta, u_z)
    float c = r > 0.0 ? x1 / r : 1.0;
    float s = r > 0.0 ? x2 / r : 0.0;
    vec3 v = vec3(u.x * c - u.y * s, u.x * s + u.y * c, u.z);  // (v1, v2, v3)
    return value_scale * vec3(v.x, v.z, -v.y);
}

float vorticity_magnitude_world(vec3 p) {
    vec3 ph = p * zoom;
    float r = sqrt(ph.x * ph.x + ph.z * ph.z);
    float z = ph.y;
    float q = solve_q(z, frame_tau);
    return value_scale * length(vorticity_at(r * r / (2.0 * q), z * pow(q, -(0.5 - h)), q, r));
}

void main() {
    uint i = gl_GlobalInvocationID.y * stride + gl_GlobalInvocationID.x;
    if (mode == 4) {
        uint cells = vol_n.x * vol_n.y * vol_n.z;
        if (i >= cells) return;
        uint ci = i % vol_n.x;
        uint cj = (i / vol_n.x) % vol_n.y;
        uint ck = i / (vol_n.x * vol_n.y);
        vec3 p = vol_origin + vol_cell * (vec3(ci, cj, ck) + 0.5);
        vec3 u = velocity_world(p);
        float step_ = 0.5 * vol_cell;
        mat3 grad;  // grad[c][a] = d u_a / d x_c by central differences of the field itself
        for (int c = 0; c < 3; ++c) {
            vec3 d = vec3(0.0);
            d[c] = step_;
            grad[c] = (velocity_world(p + d) - velocity_world(p - d)) / (2.0 * step_);
        }
        float trace_g2 = 0.0;  // Q = -1/2 tr(G^2), G_ab = d u_a / d x_b = grad[b][a]
        for (int a = 0; a < 3; ++a) {
            for (int b = 0; b < 3; ++b) trace_g2 += grad[b][a] * grad[a][b];
        }
        float q = -0.5 * trace_g2;
        float q_hat = q >= 0.0 ? sqrt(q) : -sqrt(-q);
        float vort = vorticity_magnitude_world(p);
        bool bad = false;
        float values[5] = float[5](u.x, u.y, u.z, vort, q_hat);
        for (int c = 0; c < 5; ++c) {
            if (isnan(values[c]) || isinf(values[c]) || abs(values[c]) > 65504.0) bad = true;
        }
        if (bad) atomicMin(first_bad, i);
        volume_v[2u * i] = packHalf2x16(vec2(u.x, u.y));
        volume_v[2u * i + 1u] = packHalf2x16(vec2(u.z, 0.0));
        volume_s[2u * i] = packHalf2x16(vec2(0.0, vort));
        volume_s[2u * i + 1u] = packHalf2x16(vec2(q_hat, 0.0));
        return;
    }
    if (i >= count) return;
    if (mode == 0) {
        float r = points[i].x;
        float z = points[i].y;
        float tau = points[i].z;
        float q = solve_q(z, tau);
        result[i] = vec4(q, z * pow(q, -(0.5 - h)), r * r / (2.0 * q), 0.0);
    } else if (mode == 5) {
        result[i] = vec4(q_criterion_at(points[i].x, points[i].y, points[i].z), 0.0, 0.0, 0.0);
    } else if (mode == 3) {
        float r = points[i].x;
        float z = points[i].y;
        float tau = points[i].z;
        float q = solve_q(z, tau);
        float eta = z * pow(q, -(0.5 - h));
        vec3 w = vorticity_at(r * r / (2.0 * q), eta, q, r);
        result[i] = vec4(w, length(w));
    } else if (mode == 2) {
        float r = points[i].x;
        float z = points[i].y;
        float tau = points[i].z;
        result[i] = vec4(velocity_cyl(r, z, tau), 0.0);
    } else {
        float x = points[i].x;
        float eta = points[i].y;
        float l = 1.0 - 2.0 * h * eta * eta;
        float pp = psi_prime(x);
        result[i] = vec4(smooth_step((x - x_blend) / (x_b - x_blend)),
                         u_amp * eta * pp,
                         u_amp * (2.0 * eta * eta * pp / l - x * bump(x / x_v)),
                         0.0);
    }
}
)GLSL";

}  // namespace blowup_gpu_detail

inline spade::Result<std::unique_ptr<BlowupGpu>> BlowupGpu::create(GlLoader loader, const spade::blowup_viz::Field& field) {
    std::unique_ptr<BlowupGpu> gpu(new BlowupGpu());
    const spade::blowup_viz::Params& params = field.params();
    gpu->params_ = params;
    gpu->dispatch_ = reinterpret_cast<PfnDispatchCompute>(loader("glDispatchCompute"));
    gpu->barrier_ = reinterpret_cast<PfnMemoryBarrier>(loader("glMemoryBarrier"));
    if (gpu->dispatch_ == nullptr || gpu->barrier_ == nullptr) {
        return std::unexpected(spade::Error{spade::Code::unavailable, "BlowupGpu: this GL context has no compute shaders (glDispatchCompute / glMemoryBarrier not found)"});
    }
    const GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
    const GpuTableData tables = gpu_table_data_of(field);
    const std::string header = "#version 430\n#define NEWTON " + std::to_string(kBlowupGpuNewtonIterations) + "\n#define TABLE_N " + std::to_string(tables.table_n) +
                               "\n#define KAPPA_N " + std::to_string(tables.kappa_n) + "\n#define U_MIN " + std::to_string(tables.u_min) +
                               "\n#define U_MAX " + std::to_string(tables.u_max) + "\n#define DU " + std::to_string(tables.du) + "\n";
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
    glGenBuffers(1, &gpu->defect_);
    glGenBuffers(1, &gpu->heat_);
    glGenBuffers(1, &gpu->kappa_);
    glGenBuffers(1, &gpu->volume_v_);
    glGenBuffers(1, &gpu->volume_s_);
    glGenBuffers(1, &gpu->flag_);
    const auto upload = [](GLuint buffer, const std::vector<float>& data) {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, buffer);
        glBufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(data.size() * sizeof(float)), data.data(), GL_STATIC_DRAW);
    };
    upload(gpu->defect_, tables.defect);
    upload(gpu->heat_, tables.heat);
    upload(gpu->kappa_, tables.kappa);
    gpu->inv_gamma_ = 1.0 / std::tgamma(1.0 + params.h);
    return gpu;
}

inline BlowupGpu::~BlowupGpu() {
    if (in_ != 0) glDeleteBuffers(1, &in_);
    if (out_ != 0) glDeleteBuffers(1, &out_);
    if (defect_ != 0) glDeleteBuffers(1, &defect_);
    if (heat_ != 0) glDeleteBuffers(1, &heat_);
    if (kappa_ != 0) glDeleteBuffers(1, &kappa_);
    if (volume_v_ != 0) glDeleteBuffers(1, &volume_v_);
    if (volume_s_ != 0) glDeleteBuffers(1, &volume_s_);
    if (flag_ != 0) glDeleteBuffers(1, &flag_);
    if (program_ != 0) glDeleteProgram(program_);
}

inline void BlowupGpu::bind_program(int mode, size_t count) {
    glUseProgram(program_);
    const auto set = [&](const char* name, float v) { glUniform1f(uniform(name), v); };
    glUniform1i(uniform("mode"), mode);
    glUniform1ui(uniform("count"), static_cast<GLuint>(count));
    set("h", static_cast<float>(params_.h));
    set("x_v", static_cast<float>(params_.x_v));
    set("x_b", static_cast<float>(params_.x_b));
    set("x_blend", static_cast<float>(params_.x_blend));
    set("u_amp", static_cast<float>(params_.u_amp));
    set("x_scale", static_cast<float>(params_.x_scale));
    set("c_inf", static_cast<float>(params_.c_inf));
    set("inv_gamma", static_cast<float>(inv_gamma_));
}

inline void BlowupGpu::dispatch_cells(size_t count) {
    const size_t groups = (count + 63u) / 64u;
    const GLuint gx = static_cast<GLuint>(std::min<size_t>(groups, 32768u));
    const GLuint gy = static_cast<GLuint>((groups + gx - 1u) / gx);
    stride_ = gx * 64u;
    glUniform1ui(uniform("stride"), stride_);
    dispatch_(gx, gy, 1u);
}

inline spade::Result<std::vector<std::array<float, 4>>> BlowupGpu::run(int mode, const std::vector<std::array<float, 4>>& in) {
    std::vector<std::array<float, 4>> out(in.size());
    if (in.empty()) return out;
    const GLsizeiptr bytes = static_cast<GLsizeiptr>(in.size() * sizeof(std::array<float, 4>));
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, in_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, bytes, in.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, out_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, bytes, nullptr, GL_DYNAMIC_READ);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, in_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, out_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, defect_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, heat_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, kappa_);
    bind_program(mode, in.size());
    dispatch_cells(in.size());
    barrier_(GL_SHADER_STORAGE_BARRIER_BIT);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, out_);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, bytes, out.data());
    if (const GLenum error = glGetError(); error != GL_NO_ERROR) {
        return std::unexpected(spade::Error{spade::Code::internal, "BlowupGpu: GL error " + std::to_string(error)});
    }
    return out;
}

inline spade::Result<std::vector<GpuSimilarity>> BlowupGpu::similarity(const std::vector<std::array<float, 3>>& points) {
    std::vector<std::array<float, 4>> in(points.size());
    for (size_t i = 0; i < points.size(); ++i) in[i] = {points[i][0], points[i][1], points[i][2], 0.0f};
    auto back = run(0, in);
    if (!back) return std::unexpected(back.error());
    std::vector<GpuSimilarity> out(points.size());
    for (size_t i = 0; i < points.size(); ++i) out[i] = GpuSimilarity{(*back)[i][0], (*back)[i][1], (*back)[i][2]};
    return out;
}

inline spade::Result<spade::FlowVolume> BlowupGpu::sample_volume(const BlowupBox& box, double tau, double zoom, double value_scale) {
    const auto refuse = [](const std::string& why) { return std::unexpected(spade::Error{spade::Code::invalid_argument, "blowup field: " + why}); };
    if (!(std::isfinite(box.cell) && box.cell > 0.0f)) return refuse("the cell " + std::to_string(box.cell) + " m is not finite and > 0");
    if (box.nx == 0u || box.ny == 0u || box.nz == 0u) return refuse("a box dimension is zero");
    if (!(std::isfinite(box.origin.x) && std::isfinite(box.origin.y) && std::isfinite(box.origin.z))) return refuse("the origin is not finite");
    const size_t cells = size_t{box.nx} * box.ny * box.nz;
    if (cells / box.nx / box.ny != box.nz || cells > (std::numeric_limits<uint32_t>::max() / 2u)) return refuse("the box is too large");
    const GLsizeiptr bytes = static_cast<GLsizeiptr>(cells * 2u * sizeof(uint32_t));
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, volume_v_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, bytes, nullptr, GL_DYNAMIC_READ);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, volume_s_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, bytes, nullptr, GL_DYNAMIC_READ);
    const uint32_t none = std::numeric_limits<uint32_t>::max();
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, flag_);
    glBufferData(GL_SHADER_STORAGE_BUFFER, sizeof(uint32_t), &none, GL_DYNAMIC_READ);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, defect_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, heat_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, kappa_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 5, volume_v_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 6, volume_s_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 7, flag_);
    bind_program(4, cells);
    glUniform3f(uniform("vol_origin"), box.origin.x, box.origin.y, box.origin.z);
    glUniform1f(uniform("vol_cell"), box.cell);
    glUniform3ui(uniform("vol_n"), box.nx, box.ny, box.nz);
    glUniform1f(uniform("frame_tau"), static_cast<float>(tau));
    glUniform1f(uniform("zoom"), static_cast<float>(zoom));
    glUniform1f(uniform("value_scale"), static_cast<float>(value_scale));
    dispatch_cells(cells);
    barrier_(GL_SHADER_STORAGE_BARRIER_BIT);

    spade::FlowVolume out;
    spade::FlowVolumeHeader& h = out.header;
    h.origin = box.origin;
    h.cell = box.cell;
    h.nx = box.nx;
    h.ny = box.ny;
    h.nz = box.nz;
    out.v.resize(cells * spade::kFlowHalvesPerCell);
    out.s.resize(cells * spade::kFlowHalvesPerCell);
    uint32_t first_bad = none;
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, flag_);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, sizeof(uint32_t), &first_bad);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, volume_v_);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, bytes, out.v.data());
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, volume_s_);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, bytes, out.s.data());
    if (const GLenum error = glGetError(); error != GL_NO_ERROR) {
        return std::unexpected(spade::Error{spade::Code::internal, "BlowupGpu: GL error " + std::to_string(error)});
    }
    if (first_bad != none) {
        const uint32_t i = first_bad % box.nx, j = (first_bad / box.nx) % box.ny, k = first_bad / (box.nx * box.ny);
        return refuse("a channel is not finite or is past half precision's 65504 at cell (" + std::to_string(i) + ", " + std::to_string(j) + ", " + std::to_string(k) + "): scale the field or stop earlier");
    }
    // the header's ranges: the stored values of each channel, as the CPU sampler takes them
    std::array<double, spade::kFlowChannelCount> lo{}, hi{};
    for (size_t cell = 0; cell < cells; ++cell) {
        for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
            const double stored = static_cast<double>(spade::fp16::to_f32(spade::flow_half(out, cell, static_cast<spade::FlowChannel>(c))));
            lo[c] = cell == 0 ? stored : std::min(lo[c], stored);
            hi[c] = cell == 0 ? stored : std::max(hi[c], stored);
        }
    }
    for (uint32_t c = 0; c < spade::kFlowChannelCount; ++c) {
        h.channel_min[c] = static_cast<float>(lo[c]);
        h.channel_max[c] = static_cast<float>(hi[c]);
    }
    out.generation = spade::next_flow_generation();
    return out;
}

inline spade::Result<std::vector<float>> BlowupGpu::q_criterion(const std::vector<std::array<float, 3>>& points) {
    std::vector<std::array<float, 4>> in(points.size());
    for (size_t i = 0; i < points.size(); ++i) in[i] = {points[i][0], points[i][1], points[i][2], 0.0f};
    auto back = run(5, in);
    if (!back) return std::unexpected(back.error());
    std::vector<float> out(points.size());
    for (size_t i = 0; i < points.size(); ++i) out[i] = (*back)[i][0];
    return out;
}

inline spade::Result<std::vector<GpuVelocity>> BlowupGpu::velocity(const std::vector<std::array<float, 3>>& points) {
    std::vector<std::array<float, 4>> in(points.size());
    for (size_t i = 0; i < points.size(); ++i) in[i] = {points[i][0], points[i][1], points[i][2], 0.0f};
    auto back = run(2, in);
    if (!back) return std::unexpected(back.error());
    std::vector<GpuVelocity> out(points.size());
    for (size_t i = 0; i < points.size(); ++i) out[i] = GpuVelocity{(*back)[i][0], (*back)[i][1], (*back)[i][2]};
    return out;
}

inline spade::Result<std::vector<GpuVorticity>> BlowupGpu::vorticity(const std::vector<std::array<float, 3>>& points) {
    std::vector<std::array<float, 4>> in(points.size());
    for (size_t i = 0; i < points.size(); ++i) in[i] = {points[i][0], points[i][1], points[i][2], 0.0f};
    auto back = run(3, in);
    if (!back) return std::unexpected(back.error());
    std::vector<GpuVorticity> out(points.size());
    for (size_t i = 0; i < points.size(); ++i) out[i] = GpuVorticity{(*back)[i][0], (*back)[i][1], (*back)[i][2], (*back)[i][3]};
    return out;
}

inline spade::Result<std::vector<GpuProfile>> BlowupGpu::profile(const std::vector<std::array<float, 2>>& points) {
    std::vector<std::array<float, 4>> in(points.size());
    for (size_t i = 0; i < points.size(); ++i) in[i] = {points[i][0], points[i][1], 0.0f, 0.0f};
    auto back = run(1, in);
    if (!back) return std::unexpected(back.error());
    std::vector<GpuProfile> out(points.size());
    for (size_t i = 0; i < points.size(); ++i) out[i] = GpuProfile{(*back)[i][0], (*back)[i][1], (*back)[i][2]};
    return out;
}

// One frame of the film on the GPU: sample_frame's checks and box, the sampling on the GPU. (The gpu must have been made from a field of film.params.)
[[nodiscard]] inline spade::Result<spade::FlowVolume> sample_frame_gpu(BlowupGpu& gpu, const BlowupFilm& film, uint32_t frame) {
    if (const std::string why = refusal(film, frame); !why.empty()) {
        return std::unexpected(spade::Error{spade::Code::invalid_argument, "blowup frames: " + why});
    }
    const double tau = film.clock.tau_at(frame);
    return gpu.sample_volume(world_box(film), tau, film.clock.zoom_at(tau), film.value_scale);
}

}  // namespace flow_movie
