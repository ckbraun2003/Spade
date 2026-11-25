// The blow-up film's chunk plan (tools/flow_movie/blowup_chunks.hpp, O186): chunks that cover the film exactly once, in order, each no longer than asked, with names that sort in frame order.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "../tools/flow_movie/blowup_chunks.hpp"

TEST(FlowMovieBlowupChunks, TheChunksCoverEveryFrameOnceInOrderAndNoneIsLongerThanAsked) {
    for (const auto& [frames, per] : std::vector<std::pair<uint32_t, uint32_t>>{{600, 100}, {600, 70}, {10, 3}, {5, 50}, {1, 1}}) {
        const std::vector<flow_movie::Chunk> plan = flow_movie::chunk_plan(frames, per);
        ASSERT_FALSE(plan.empty());
        uint32_t next = 0;
        for (const flow_movie::Chunk& c : plan) {
            EXPECT_EQ(c.first, next) << frames << "/" << per;
            EXPECT_GE(c.count, 1u);
            EXPECT_LE(c.count, per);
            next += c.count;
        }
        EXPECT_EQ(next, frames) << frames << "/" << per;
        // as even as the cap allows: no two chunks differ by more than one frame
        const auto [lo, hi] = std::minmax_element(plan.begin(), plan.end(), [](const auto& a, const auto& b) { return a.count < b.count; });
        EXPECT_LE(hi->count - lo->count, 1u) << frames << "/" << per;
    }
    EXPECT_EQ(flow_movie::chunk_plan(600, 100).size(), 6u);
    EXPECT_EQ(flow_movie::chunk_plan(600, 70).size(), 9u) << "ceil(600 / 70)";
    EXPECT_TRUE(flow_movie::chunk_plan(0, 10).empty());
    EXPECT_TRUE(flow_movie::chunk_plan(10, 0).empty());
}

TEST(FlowMovieBlowupChunks, TheNamesSortInFrameOrder) {
    std::vector<std::string> names;
    for (const flow_movie::Chunk& c : flow_movie::chunk_plan(1234, 100)) names.push_back(flow_movie::chunk_name(c));
    ASSERT_GE(names.size(), 2u);
    EXPECT_TRUE(std::is_sorted(names.begin(), names.end()));
    EXPECT_EQ(std::adjacent_find(names.begin(), names.end()), names.end()) << "no two chunks share a name";
    EXPECT_EQ(flow_movie::chunk_name(flow_movie::Chunk{7, 20}), "blowup-000007-000026");
}
