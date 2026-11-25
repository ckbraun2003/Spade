// The blow-up film's GPU sampling pass against the field library (tools/flow_movie/blowup_gpu.hpp, tools/blowup_viz/blowup_viz.hpp, O186). The CPU library is the reference. Points are chosen on
// purpose, not at random: on the axis and next to it, at z = 0, tiny and large |z|, large and small tau, and both h (0.005 the paper's, 0.3 an exaggerated picture). The inputs are rounded to fp32
// first, so what is measured is the GPU's arithmetic, not the conversion. Error per component is relative (or absolute where the component is 0 by construction).
// Skips by name where no display or GL 4.3 context exists, like the other Gpu* tests.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include "../tools/flow_movie/blowup_frames.hpp"
#include "../tools/flow_movie/blowup_gpu.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"

namespace {

std::string g_last_glfw_error;
void record_glfw_error(int code, const char* description) {
    g_last_glfw_error = "GLFW error " + std::to_string(code) + ": " + (description != nullptr ? description : "");
}

// The tolerances, named (the shader is fp32; the CPU reference is fp64 to 1e-16). A similarity coordinate is a few fp32 ulps of a fixed-count Newton solve.
constexpr double kQRelative = 2.0e-6;
constexpr double kEtaAbsolute = 2.0e-6;
constexpr double kXRelative = 4.0e-6;
// The table-free profile pieces: w (a smooth step, an exp pair) and U, v0 (the bump's exp(1 - 1/(1 - s^2)), whose fp32 error grows with the exponent). Relative to the larger of the CPU value and
// the floor below (a value under the floor is below anything the film draws). v0 is a DIFFERENCE of two terms (2 eta^2 psi'/L and X b), so its fp32 error is a few ulps of the terms, not of the
// result: at (X, eta) = (0.1, -0.5) the result is 4.2e-5 from terms of 0.03, and the first run, measured against the result, failed there at 5.1e-5 relative (2e-9 absolute). v0 is measured
// against the larger of its value and the terms' size.
constexpr double kWRelative = 1.0e-5;
constexpr double kProfileRelative = 1.0e-5;
constexpr double kV0RelativeToTerms = 2.0e-6;
constexpr double kProfileFloor = 1.0e-12;
// The velocity's cylindrical components, each against the larger of itself and kVelocityScaleFloor of the velocity's magnitude (u_r and u_z are far smaller than u_theta at most points).
constexpr double kVelocityRelative = 2.0e-5;
constexpr double kVelocityScaleFloor = 1.0e-3;
// The vorticity: the library takes 5-point derivatives of the profile pieces F, U, v0 at a step of 1e-3 (0.1 + X) in X and 1e-3 in eta, which costs fp32 three to four digits (Physics warned of
// four to five). The shader takes them from F_b = F - w g (the exterior's eta-independent part differentiated by hand), because the far exterior is nearly irrotational: the first port, differentiating
// F itself, was wrong by up to 250% of |omega| there (omega_z = 2 q^-(A + 1/2) (F + X F_X) cancels by a factor of 1/h). A component's error is measured against |omega|, the vector's size, since
// a component much smaller than |omega| is not asked for to its own relative precision.
constexpr double kVorticityRelative = 5.0e-3;
// Q = -1/2 tr(G^2): measured against half the gradient's squared Frobenius norm, the size of the two terms whose difference Q is (a Q near zero is not asked for to its own relative precision).
constexpr double kQRelativeToGradient = 1.0e-3;
// The volume, per channel, against the CPU volume of the same frame: the largest difference over the box, in units of the CPU channel's largest magnitude. The texels are binary16 (half an ulp is 5e-4 of
// a value, and the two paths may round a hair apart), the velocity and vorticity are the fp32 pieces above, and q_hat is the analytic Q-criterion in fp32.
constexpr double kVolumeVelocityRelative = 1.0e-3;
constexpr double kVolumeVorticityRelative = 1.5e-3;
constexpr double kVolumeQHatRelative = 1.5e-3;

class GpuBlowupField : public ::testing::Test {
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
        window_ = glfwCreateWindow(64, 64, "spade GpuBlowupField", nullptr, nullptr);
        if (window_ == nullptr) GTEST_SKIP() << "no OpenGL 4.3 core context on this machine. " << g_last_glfw_error;
        glfwMakeContextCurrent(window_);
        if (gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)) == 0) GTEST_SKIP() << "glad could not load GL entry points";
    }
    void TearDown() override {
        if (window_ != nullptr) glfwDestroyWindow(window_);
        if (glfw_initialised_) glfwTerminate();
    }
    [[nodiscard]] static flow_movie::GlLoader loader() { return reinterpret_cast<flow_movie::GlLoader>(glfwGetProcAddress); }

  private:
    GLFWwindow* window_ = nullptr;
    bool glfw_initialised_ = false;
};

// (r, z, tau) chosen on purpose.
[[nodiscard]] std::vector<std::array<float, 3>> pinned_points() {
    std::vector<std::array<float, 3>> pts;
    const float taus[] = {0.1f, 2.1e-3f, 1.0e-4f};
    const float rs[] = {0.0f, 1.0e-4f, 0.01f, 0.05f, 0.3f, 1.5f};
    const float zs[] = {0.0f, 1.0e-6f, 1.0e-3f, 0.02f, 0.1f, 0.4f, -0.4f, 1.0f, 3.0f};
    for (const float tau : taus) {
        for (const float r : rs) {
            for (const float z : zs) pts.push_back({r, z, tau});
        }
    }
    return pts;
}

// The pinned points plus the thin caps at the axis ends of the support: eta +-0.9995 and +-0.9999 (eta = +-1 is the pole, d = 1 - eta^2 -> 0), where an eta stencil of half-width 2e-3 would step past the
// pole, at three radii and every tau. Their z is found on the CPU by bisection of the library's own similarity coordinate (eta rises with z at fixed tau).
[[nodiscard]] std::vector<std::array<float, 3>> with_axis_ends(std::vector<std::array<float, 3>> pts, const spade::blowup_viz::Field& field) {
    for (const float tau : {0.1f, 2.1e-3f, 1.0e-4f}) {
        for (const double target : {0.9995, 0.9999}) {
            double lo = 0.0, hi = 50.0;
            for (int i = 0; i < 200; ++i) {
                const double mid = 0.5 * (lo + hi);
                (field.similarity(0.0, mid, tau).eta < target ? lo : hi) = mid;
            }
            const double z = 0.5 * (lo + hi);
            EXPECT_NEAR(field.similarity(0.0, z, tau).eta, target, 1.0e-6) << "the bisection found the cap at tau " << tau;
            for (const float r : {0.01f, 0.05f, 0.3f}) {
                pts.push_back({r, static_cast<float>(z), tau});
                pts.push_back({r, static_cast<float>(-z), tau});
            }
        }
    }
    return pts;
}

}  // namespace

TEST_F(GpuBlowupField, TheSimilarityCoordinatesMatchTheCpuLibraryAtThePinnedPointsForBothH) {
    const auto points = pinned_points();
    for (const double h : {0.005, 0.3}) {
        spade::blowup_viz::Params params;
        params.h = h;
        const spade::blowup_viz::Field field{params};
        auto gpu = flow_movie::BlowupGpu::create(loader(), field);
        ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
        const auto got = (*gpu)->similarity(points);
        ASSERT_TRUE(got.has_value()) << got.error().context;
        ASSERT_EQ(got->size(), points.size());
        double worst_q = 0.0, worst_eta = 0.0, worst_x = 0.0;
        for (size_t i = 0; i < points.size(); ++i) {
            const spade::blowup_viz::Similarity want = field.similarity(points[i][0], points[i][1], points[i][2]);
            const flow_movie::GpuSimilarity& have = (*got)[i];
            const double dq = std::fabs(have.q - want.q) / want.q;
            const double de = std::fabs(have.eta - want.eta);
            const double dx = want.x > 0.0 ? std::fabs(have.x - want.x) / want.x : std::fabs(have.x);
            worst_q = std::max(worst_q, dq);
            worst_eta = std::max(worst_eta, de);
            worst_x = std::max(worst_x, dx);
            EXPECT_LE(dq, kQRelative) << "h " << h << " (r, z, tau) = (" << points[i][0] << ", " << points[i][1] << ", " << points[i][2] << ") q gpu " << have.q << " cpu " << want.q;
            EXPECT_LE(de, kEtaAbsolute) << "h " << h << " (r, z, tau) = (" << points[i][0] << ", " << points[i][1] << ", " << points[i][2] << ") eta gpu " << have.eta << " cpu " << want.eta;
            EXPECT_LE(dx, kXRelative) << "h " << h << " (r, z, tau) = (" << points[i][0] << ", " << points[i][1] << ", " << points[i][2] << ") X gpu " << have.x << " cpu " << want.x;
        }
        RecordProperty(("worst_q_relative_h" + std::to_string(h)).c_str(), std::to_string(worst_q));
        std::printf("similarity parity h %.3f over %zu points: worst q %.3e (relative), eta %.3e (absolute), X %.3e (relative)\n", h, points.size(), worst_q, worst_eta, worst_x);
    }
}

// (X, eta) chosen on purpose: the axis, the smooth step's edges (X_blend 2, X_b 4), the bump's edge X_v 3 from both sides, far out, and eta from -0.99 to the pole (d = 0).
[[nodiscard]] std::vector<std::array<float, 2>> pinned_profile_points() {
    std::vector<std::array<float, 2>> pts;
    const float xs[] = {0.0f, 1.0e-6f, 0.1f, 0.5f, 1.0f, 1.9f, 2.0f, 2.2f, 2.9f, 2.99f, 2.999f, 3.0f, 3.5f, 4.0f, 4.5f, 10.0f};
    const float etas[] = {-0.99f, -0.9f, -0.5f, -0.1f, 0.0f, 1.0e-4f, 0.3f, 0.7f, 0.999f, 1.0f};
    for (const float x : xs) {
        for (const float eta : etas) pts.push_back({x, eta});
    }
    return pts;
}

[[nodiscard]] double relative_to_floor(double have, double want, double scale = 0.0) { return std::fabs(have - want) / std::max({std::fabs(want), scale, kProfileFloor}); }

// The size of v0's two terms, u_amp (2 eta^2 |psi'| / L + X b(X / X_v)), psi' = b (2X - 2 X^3 / (X_v^2 (1 - s^2)^2)) (the library's own formula, for a scale only).
[[nodiscard]] double v0_term_scale(const spade::blowup_viz::Params& p, double x, double eta) {
    const double s = x / p.x_v;
    if (!(s > -1.0 && s < 1.0)) return 0.0;
    const double om = 1.0 - s * s;
    const double b = std::exp(1.0 - 1.0 / om);
    const double psi_prime = b * (2.0 * x - 2.0 * x * x * x / (p.x_v * p.x_v * om * om));
    return p.u_amp * (2.0 * eta * eta * std::fabs(psi_prime) / (1.0 - 2.0 * p.h * eta * eta) + x * b);
}

TEST_F(GpuBlowupField, TheSmoothStepAndTheAxialProfilePiecesMatchTheCpuLibraryAtThePinnedPointsForBothH) {
    const auto points = pinned_profile_points();
    for (const double h : {0.005, 0.3}) {
        spade::blowup_viz::Params params;
        params.h = h;
        const spade::blowup_viz::Field field{params};
        auto gpu = flow_movie::BlowupGpu::create(loader(), field);
        ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
        const auto got = (*gpu)->profile(points);
        ASSERT_TRUE(got.has_value()) << got.error().context;
        ASSERT_EQ(got->size(), points.size());
        double worst_w = 0.0, worst_u = 0.0, worst_v0 = 0.0;
        for (size_t i = 0; i < points.size(); ++i) {
            const double x = points[i][0], eta = points[i][1];
            const double want_w = spade::blowup_viz::detail::smooth_step((x - params.x_blend) / (params.x_b - params.x_blend));
            const double want_u = field.U(x, eta);
            const double want_v0 = field.v0(x, eta);
            const flow_movie::GpuProfile& have = (*got)[i];
            const double dw = relative_to_floor(have.w, want_w);
            const double du = relative_to_floor(have.u, want_u);
            const double dv = relative_to_floor(have.v0, want_v0, v0_term_scale(params, x, eta));
            worst_w = std::max(worst_w, dw);
            worst_u = std::max(worst_u, du);
            worst_v0 = std::max(worst_v0, dv);
            EXPECT_LE(dw, kWRelative) << "h " << h << " (X, eta) = (" << x << ", " << eta << ") w gpu " << have.w << " cpu " << want_w;
            EXPECT_LE(du, kProfileRelative) << "h " << h << " (X, eta) = (" << x << ", " << eta << ") U gpu " << have.u << " cpu " << want_u;
            EXPECT_LE(dv, kV0RelativeToTerms) << "h " << h << " (X, eta) = (" << x << ", " << eta << ") v0 gpu " << have.v0 << " cpu " << want_v0;
        }
        std::printf("profile parity h %.3f over %zu points: worst w %.3e, U %.3e, v0 %.3e (relative)\n", h, points.size(), worst_w, worst_u, worst_v0);
    }
}

TEST_F(GpuBlowupField, TheVelocityMatchesTheCpuLibraryAtThePinnedPointsForBothH) {
    const auto points = pinned_points();
    for (const double h : {0.005, 0.3}) {
        spade::blowup_viz::Params params;
        params.h = h;
        const spade::blowup_viz::Field field{params};
        auto gpu = flow_movie::BlowupGpu::create(loader(), field);
        ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
        const auto got = (*gpu)->velocity(points);
        ASSERT_TRUE(got.has_value()) << got.error().context;
        ASSERT_EQ(got->size(), points.size());
        double worst_r = 0.0, worst_theta = 0.0, worst_z = 0.0;
        for (size_t i = 0; i < points.size(); ++i) {
            const spade::blowup_viz::Cyl want = field.velocity_cyl(points[i][0], points[i][1], points[i][2]);
            const flow_movie::GpuVelocity& have = (*got)[i];
            const double magnitude = std::sqrt(want.r * want.r + want.theta * want.theta + want.z * want.z);
            const auto err = [&](double a, double b) { return std::fabs(a - b) / std::max({std::fabs(b), kVelocityScaleFloor * magnitude, 1.0e-30}); };
            const double dr = err(have.r, want.r), dt = err(have.theta, want.theta), dz = err(have.z, want.z);
            worst_r = std::max(worst_r, dr);
            worst_theta = std::max(worst_theta, dt);
            worst_z = std::max(worst_z, dz);
            const std::string where = "h " + std::to_string(h) + " (r, z, tau) = (" + std::to_string(points[i][0]) + ", " + std::to_string(points[i][1]) + ", " + std::to_string(points[i][2]) + ")";
            EXPECT_LE(dr, kVelocityRelative) << where << " u_r gpu " << have.r << " cpu " << want.r;
            EXPECT_LE(dt, kVelocityRelative) << where << " u_theta gpu " << have.theta << " cpu " << want.theta;
            EXPECT_LE(dz, kVelocityRelative) << where << " u_z gpu " << have.z << " cpu " << want.z;
        }
        std::printf("velocity parity h %.3f over %zu points: worst u_r %.3e, u_theta %.3e, u_z %.3e (relative)\n", h, points.size(), worst_r, worst_theta, worst_z);
    }
}

TEST_F(GpuBlowupField, TheVorticityMatchesTheCpuLibraryAtThePinnedPointsForBothH) {
    const auto base_points = pinned_points();
    for (const double h : {0.005, 0.3}) {
        spade::blowup_viz::Params params;
        params.h = h;
        const spade::blowup_viz::Field field{params};
        const auto points = with_axis_ends(base_points, field);
        auto gpu = flow_movie::BlowupGpu::create(loader(), field);
        ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
        const auto got = (*gpu)->vorticity(points);
        ASSERT_TRUE(got.has_value()) << got.error().context;
        ASSERT_EQ(got->size(), points.size());
        double worst_r = 0.0, worst_theta = 0.0, worst_z = 0.0, worst_mag = 0.0;
        for (size_t i = 0; i < points.size(); ++i) {
            const spade::blowup_viz::Cyl want = field.vorticity_cyl(points[i][0], points[i][1], points[i][2]);
            const double magnitude = std::sqrt(want.r * want.r + want.theta * want.theta + want.z * want.z);
            const flow_movie::GpuVorticity& have = (*got)[i];
            const auto err = [&](double a, double b) { return std::fabs(a - b) / std::max(magnitude, 1.0e-30); };
            const double dr = err(have.r, want.r), dt = err(have.theta, want.theta), dz = err(have.z, want.z), dm = err(have.magnitude, magnitude);
            worst_r = std::max(worst_r, dr);
            worst_theta = std::max(worst_theta, dt);
            worst_z = std::max(worst_z, dz);
            worst_mag = std::max(worst_mag, dm);
            const std::string where = "h " + std::to_string(h) + " (r, z, tau) = (" + std::to_string(points[i][0]) + ", " + std::to_string(points[i][1]) + ", " + std::to_string(points[i][2]) + ")";
            EXPECT_LE(dr, kVorticityRelative) << where << " omega_r gpu " << have.r << " cpu " << want.r;
            EXPECT_LE(dt, kVorticityRelative) << where << " omega_theta gpu " << have.theta << " cpu " << want.theta;
            EXPECT_LE(dz, kVorticityRelative) << where << " omega_z gpu " << have.z << " cpu " << want.z;
            EXPECT_LE(dm, kVorticityRelative) << where << " |omega| gpu " << have.magnitude << " cpu " << magnitude;
        }
        std::printf("vorticity parity h %.3f over %zu points: worst omega_r %.3e, omega_theta %.3e, omega_z %.3e, |omega| %.3e (relative to |omega|)\n", h, points.size(), worst_r, worst_theta, worst_z, worst_mag);
    }
}

TEST_F(GpuBlowupField, TheVolumeMatchesTheCpuSamplerOfTheSameFrame) {
    flow_movie::BlowupFilm film;
    film.clock.tau_first = 0.1;
    film.clock.tau_last = 1.0e-4;
    film.clock.frames = 7;
    film.cells = 24;
    const flow_movie::BlowupProvider provider{film.params};
    auto gpu = flow_movie::BlowupGpu::create(loader(), provider.field());
    ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
    for (const uint32_t frame : {0u, 3u, 6u}) {
        const auto want = flow_movie::sample_frame(film, frame);
        ASSERT_TRUE(want.has_value()) << want.error().context;
        const auto got = flow_movie::sample_frame_gpu(**gpu, film, frame);
        ASSERT_TRUE(got.has_value()) << got.error().context;
        EXPECT_EQ(got->header.nx, want->header.nx);
        EXPECT_EQ(got->header.cell, want->header.cell);
        EXPECT_EQ(got->header.origin, want->header.origin);
        ASSERT_EQ(got->v.size(), want->v.size());
        ASSERT_EQ(got->s.size(), want->s.size());
        const struct { spade::FlowChannel channel; double tolerance; const char* name; } checks[] = {
            {spade::kFlowU, kVolumeVelocityRelative, "u"}, {spade::kFlowV, kVolumeVelocityRelative, "v"}, {spade::kFlowW, kVolumeVelocityRelative, "w"},
            {spade::kFlowVorticity, kVolumeVorticityRelative, "vorticity"}, {spade::kFlowQHat, kVolumeQHatRelative, "q_hat"}};
        const size_t cells = want->v.size() / spade::kFlowHalvesPerCell;
        for (const auto& check : checks) {
            double largest = 0.0, worst = 0.0;
            for (size_t cell = 0; cell < cells; ++cell) largest = std::max(largest, std::fabs(static_cast<double>(spade::fp16::to_f32(spade::flow_half(*want, cell, check.channel)))));
            for (size_t cell = 0; cell < cells; ++cell) {
                const double a = spade::fp16::to_f32(spade::flow_half(*got, cell, check.channel));
                const double b = spade::fp16::to_f32(spade::flow_half(*want, cell, check.channel));
                worst = std::max(worst, std::fabs(a - b));
            }
            EXPECT_LE(worst, check.tolerance * largest) << "frame " << frame << " channel " << check.name << ": worst difference " << worst << " against the CPU channel's largest " << largest;
            EXPECT_NEAR(got->header.channel_max[check.channel], want->header.channel_max[check.channel], check.tolerance * largest) << "frame " << frame << " channel " << check.name << " header max";
            EXPECT_NEAR(got->header.channel_min[check.channel], want->header.channel_min[check.channel], check.tolerance * largest) << "frame " << frame << " channel " << check.name << " header min";
            std::printf("volume parity frame %u channel %-9s: worst %.3e of the channel's largest magnitude %.4g\n", frame, check.name, largest > 0.0 ? worst / largest : worst, largest);
        }
    }
}

TEST_F(GpuBlowupField, TheQCriterionMatchesTheCpuLibraryAtThePinnedPointsForBothH) {
    const auto base_points = pinned_points();
    for (const double h : {0.005, 0.3}) {
        spade::blowup_viz::Params params;
        params.h = h;
        const spade::blowup_viz::Field field{params};
        const auto points = with_axis_ends(base_points, field);
        auto gpu = flow_movie::BlowupGpu::create(loader(), field);
        ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
        const auto got = (*gpu)->q_criterion(points);
        ASSERT_TRUE(got.has_value()) << got.error().context;
        ASSERT_EQ(got->size(), points.size());
        double worst = 0.0;
        for (size_t i = 0; i < points.size(); ++i) {
            const double r = points[i][0], z = points[i][1], tau = points[i][2];
            const double want = field.q_criterion(r, 0.0, z, tau);
            const spade::blowup_viz::Gradient g = field.velocity_gradient_cyl(r, z, tau);
            const double scale = 0.5 * (g.rr * g.rr + g.rt * g.rt + g.rz * g.rz + g.tr * g.tr + g.tt * g.tt + g.tz * g.tz + g.zr * g.zr + g.zz * g.zz);
            const double err = std::fabs((*got)[i] - want) / std::max(scale, 1.0e-30);
            worst = std::max(worst, err);
            EXPECT_LE(err, kQRelativeToGradient) << "h " << h << " (r, z, tau) = (" << r << ", " << z << ", " << tau << ") Q gpu " << (*got)[i] << " cpu " << want << " (gradient scale " << scale << ")";
        }
        std::printf("Q parity h %.3f over %zu points: worst error %.3e of half the gradient's squared norm\n", h, points.size(), worst);
    }
}

// A digest of a GPU volume, pinned per driver: the shader's fp32 arithmetic is the driver's (fused multiply-adds, the exp and pow approximations, packHalf2x16's rounding), so the bits are one
// driver's; the parity tests above hold on any driver, this one says when THIS driver's bits move. A driver not in the table skips by name and prints its digest to pin.
[[nodiscard]] uint64_t volume_digest(const spade::FlowVolume& v) {
    uint64_t hash = 1469598103934665603ull;  // FNV-1a over the halves of both textures
    for (const std::vector<uint16_t>* texture : {&v.v, &v.s}) {
        for (const uint16_t half : *texture) {
            hash = (hash ^ (half & 0xffu)) * 1099511628211ull;
            hash = (hash ^ (half >> 8)) * 1099511628211ull;
        }
    }
    return hash;
}

TEST_F(GpuBlowupField, TheVolumeBitsOfAFrameArePinnedPerDriver) {
    flow_movie::BlowupFilm film;
    film.clock.tau_first = 0.1;
    film.clock.tau_last = 1.0e-4;
    film.clock.frames = 7;
    film.cells = 24;
    const flow_movie::BlowupProvider provider{film.params};
    auto gpu = flow_movie::BlowupGpu::create(loader(), provider.field());
    ASSERT_TRUE(gpu.has_value()) << gpu.error().context;
    const auto volume = flow_movie::sample_frame_gpu(**gpu, film, 3);
    ASSERT_TRUE(volume.has_value()) << volume.error().context;
    const auto again = flow_movie::sample_frame_gpu(**gpu, film, 3);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(volume_digest(*volume), volume_digest(*again)) << "the same frame twice gives the same bits";
    const std::string renderer = std::string(reinterpret_cast<const char*>(glGetString(GL_RENDERER))) + " / " + reinterpret_cast<const char*>(glGetString(GL_VERSION));
    const struct { const char* renderer; uint64_t digest; } pinned[] = {
        {"NVIDIA GeForce RTX 3060 Ti/PCIe/SSE2 / 4.3.0 NVIDIA 572.83", 13196035287857311611ull},
    };
    for (const auto& entry : pinned) {
        if (renderer == entry.renderer) {
            EXPECT_EQ(volume_digest(*volume), entry.digest) << "driver " << renderer << ": the volume's bits moved";
            return;
        }
    }
    GTEST_SKIP() << "no pinned digest for driver " << renderer << "; this driver's digest is " << volume_digest(*volume);
}
