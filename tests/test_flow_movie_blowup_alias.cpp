// The blow-up illustration's aliasing check (tools/flow_movie/blowup_alias.hpp, O186): a sampled frame against the analytic field in the blend region, and the cell against Physics' 0.05 sqrt(tau) limit.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "../tools/flow_movie/blowup_alias.hpp"

namespace {

[[nodiscard]] flow_movie::BlowupFilm film(uint32_t cells) {
    flow_movie::BlowupFilm f;
    f.clock.tau_first = 0.1;
    f.clock.tau_last = 1.0e-4;
    f.clock.frames = 31;
    f.cells = cells;
    return f;
}

}  // namespace

TEST(FlowMovieBlowupAlias, TheReportNamesTheCellAgainstTheLimitAndSamplesTheBlendRegion) {
    const flow_movie::BlowupFilm f = film(32);
    const auto r = flow_movie::alias_report(f, 30);
    ASSERT_TRUE(r.has_value()) << r.error().context;
    EXPECT_EQ(r->frame, 30u);
    EXPECT_DOUBLE_EQ(r->tau, f.clock.tau_at(30));
    const flow_movie::BlowupBox box = flow_movie::world_box(f);
    EXPECT_NEAR(r->cell_physical, static_cast<double>(box.cell) * f.clock.zoom_at(r->tau), 1e-12 * r->cell_physical);
    EXPECT_NEAR(r->cell_over_limit, r->cell_physical / (0.05 * std::sqrt(r->tau)), 1e-12 * r->cell_over_limit);
    EXPECT_GE(r->points, 40u);
    EXPECT_TRUE(std::isfinite(r->worst_speed_error));
    EXPECT_GT(r->worst_speed_error, 0.0) << "a coarse box cannot match the field exactly between its cell centres";
    EXPECT_LT(r->worst_speed_error, 1.0);
}

TEST(FlowMovieBlowupAlias, AFinerBoxMatchesTheFieldBetterAndHasASmallerCellOverTheLimit) {
    const auto coarse = flow_movie::alias_report(film(24), 30);
    const auto fine = flow_movie::alias_report(film(64), 30);
    ASSERT_TRUE(coarse.has_value()) << coarse.error().context;
    ASSERT_TRUE(fine.has_value()) << fine.error().context;
    EXPECT_LT(fine->cell_over_limit, coarse->cell_over_limit);
    EXPECT_LT(fine->worst_speed_error, coarse->worst_speed_error);
}

TEST(FlowMovieBlowupAlias, AFrameOutsideTheFilmIsRefusedByName) {
    const auto r = flow_movie::alias_report(film(32), 31);
    ASSERT_FALSE(r.has_value());
    EXPECT_NE(r.error().context.find("frame"), std::string::npos) << r.error().context;
}
