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

#include "../tools/flow_movie/blowup_gpu.hpp"

namespace {

std::string g_last_glfw_error;
void record_glfw_error(int code, const char* description) {
    g_last_glfw_error = "GLFW error " + std::to_string(code) + ": " + (description != nullptr ? description : "");
}

// The tolerances, named (the shader is fp32; the CPU reference is fp64 to 1e-16). A similarity coordinate is a few fp32 ulps of a fixed-count Newton solve.
constexpr double kQRelative = 2.0e-6;
constexpr double kEtaAbsolute = 2.0e-6;
constexpr double kXRelative = 4.0e-6;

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

}  // namespace

TEST_F(GpuBlowupField, TheSimilarityCoordinatesMatchTheCpuLibraryAtThePinnedPointsForBothH) {
    const auto points = pinned_points();
    for (const double h : {0.005, 0.3}) {
        spade::blowup_viz::Params params;
        params.h = h;
        const spade::blowup_viz::Field field{params};
        auto gpu = flow_movie::BlowupGpu::create(loader(), h);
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
