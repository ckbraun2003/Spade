// The blow-up illustration's film clock (tools/flow_movie/blowup_clock.hpp, O186): uniform in s = -ln(tau), end to end, with a partial zoom.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "../tools/flow_movie/blowup_clock.hpp"

namespace {

[[nodiscard]] flow_movie::BlowupClock clock_of(uint32_t frames) {
    flow_movie::BlowupClock c;
    c.tau_first = 0.1;
    c.tau_last = 1.0e-4;
    c.frames = frames;
    return c;
}

}  // namespace

TEST(FlowMovieBlowupClock, TimeIsUniformInMinusLogTauAndRunsFromTheFirstTauToTheLast) {
    const flow_movie::BlowupClock c = clock_of(301);
    ASSERT_EQ(c.refusal(), "");
    EXPECT_NEAR(c.tau_at(0), 0.1, 1e-15);
    EXPECT_NEAR(c.tau_at(300), 1.0e-4, 1e-18);
    const double ds = std::log(1000.0) / 300.0;  // ds per frame: (ln tau_first - ln tau_last) / (N - 1)
    for (uint32_t k = 0; k + 1 < 301; ++k) {
        EXPECT_NEAR(c.s_at(k + 1) - c.s_at(k), ds, 1e-12) << k;
        EXPECT_LT(c.tau_at(k + 1), c.tau_at(k)) << k;
        EXPECT_NEAR(c.tau_at(k), std::exp(-c.s_at(k)), 1e-15 * c.tau_at(k) + 1e-300) << k;
    }
    EXPECT_NEAR(c.tau_at(150), std::sqrt(0.1 * 1.0e-4), 1e-12) << "the middle frame is the geometric mean";
}

TEST(FlowMovieBlowupClock, ThePartialZoomMakesTheCoreShrinkAsTauToTheQuarterOnScreen) {
    flow_movie::BlowupClock c = clock_of(301);
    c.zoom_exponent = 0.25;  // the mechanism at a quarter (the default is the ruled 0.45, pinned below)
    EXPECT_DOUBLE_EQ(c.zoom_at(0.1), 1.0);
    EXPECT_NEAR(c.zoom_at(1.0e-4), std::pow(1.0e-3, 0.25), 1e-12);
    // a core of physical radius sqrt(2 tau X_b) on screen is that over the zoom, so it scales as tau^(1/2 - 1/4) = tau^(1/4)
    const auto screen_radius = [&](double tau) { return std::sqrt(2.0 * tau * 4.0) / c.zoom_at(tau); };
    EXPECT_NEAR(screen_radius(1.0e-4) / screen_radius(0.1), std::pow(1.0e-3, 0.25), 1e-12);
    flow_movie::BlowupClock full = c;
    full.zoom_exponent = 0.5;
    EXPECT_NEAR(std::sqrt(8.0 * 1.0e-4) / full.zoom_at(1.0e-4), std::sqrt(8.0 * 0.1), 1e-12) << "a full zoom holds the core's size";
    flow_movie::BlowupClock none = c;
    none.zoom_exponent = 0.0;
    EXPECT_DOUBLE_EQ(none.zoom_at(1.0e-4), 1.0) << "no zoom: the camera's world is the paper's";
}

TEST(FlowMovieBlowupClock, AnUnusableClockIsRefusedByTheNameOfItsField) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto expect_refused = [](flow_movie::BlowupClock c, const char* word) {
        const std::string why = c.refusal();
        EXPECT_NE(why.find(word), std::string::npos) << word << ": " << why;
    };
    flow_movie::BlowupClock c = clock_of(301);
    c.frames = 1;
    expect_refused(c, "frames");
    c = clock_of(301);
    c.tau_first = 0.0;
    expect_refused(c, "tau_first");
    c = clock_of(301);
    c.tau_last = -1.0;
    expect_refused(c, "tau_last");
    c = clock_of(301);
    c.tau_last = 0.2;
    expect_refused(c, "tau_last");
    c = clock_of(301);
    c.tau_first = nan;
    expect_refused(c, "tau_first");
    c = clock_of(301);
    c.zoom_exponent = 0.6;
    expect_refused(c, "zoom_exponent");
    c = clock_of(301);
    c.zoom_exponent = -0.1;
    expect_refused(c, "zoom_exponent");
}

TEST(FlowMovieBlowupClock, TheDefaultZoomExponentIsTheRuledOne) {
    // O186: the lead's ruling, 0.45: a structure's on-screen radius falls as tau^(1/2 - 0.45) = tau^0.05, so over the film (tau_first 0.1 to tau_last 1e-4) to (1e-3)^0.05 = 0.708 of its first size
    const flow_movie::BlowupClock film;
    EXPECT_NEAR(std::pow(1.0e-3, 0.5 - film.zoom_exponent), 0.7079, 1e-4);
    EXPECT_DOUBLE_EQ(film.zoom_exponent, 0.45);
}
