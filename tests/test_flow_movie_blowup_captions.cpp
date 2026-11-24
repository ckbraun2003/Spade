// The blow-up illustration's captions (tools/flow_movie/blowup_captions.hpp, O186): the card wrapped to a width without changing a word, readout rows at the top, card rows at the bottom.
#include <gtest/gtest.h>

#include <algorithm>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "../tools/flow_movie/blowup_captions.hpp"

namespace {

[[nodiscard]] std::string join(const std::vector<std::string>& lines) {
    std::string out;
    for (size_t i = 0; i < lines.size(); ++i) out += (i ? " " : "") + lines[i];
    return out;
}

}  // namespace

TEST(FlowMovieBlowupCaptions, WrappingKeepsEveryWordInOrderAndNoLineIsPastTheWidth) {
    const std::string text = "A picture of the swirl in a reported construction (not independently verified): the similarity scalings and the far field are the paper's.";
    for (const std::size_t width : {20u, 40u, 110u}) {
        const std::vector<std::string> lines = flow_movie::wrap_words(text, width);
        ASSERT_FALSE(lines.empty());
        EXPECT_EQ(join(lines), text) << width;
        for (const std::string& line : lines) {
            EXPECT_LE(line.size(), width) << line;
            EXPECT_FALSE(line.empty());
            EXPECT_NE(line.front(), ' ');
            EXPECT_NE(line.back(), ' ');
        }
    }
    EXPECT_EQ(flow_movie::wrap_words("unbreakableword", 5), std::vector<std::string>{"unbreakableword"}) << "a word longer than the width stays whole";
    EXPECT_TRUE(flow_movie::wrap_words("", 40).empty());
}

TEST(FlowMovieBlowupCaptions, TheFramesCaptionsAreTheReadoutAtTheTopAndOnlyTheScalingLineAtTheBottomAndTheStretchLabelAboveBound) {
    flow_movie::BlowupReadout r;
    r.tau = 0.01;
    r.s = 4.605;
    r.peak_speed = 24.8;
    r.core_aspect = 1.84;
    for (const double h : {0.005, 0.01, 0.3}) {
        const std::vector<flow_movie::Caption> captions = flow_movie::frame_captions(h, r);
        std::vector<std::string> top, bottom;
        std::vector<int> top_rows, bottom_rows;
        for (const flow_movie::Caption& c : captions) {
            (c.row >= 0 ? top : bottom).push_back(c.text);
            (c.row >= 0 ? top_rows : bottom_rows).push_back(c.row);
            EXPECT_EQ(c.text.find("Users"), std::string::npos) << "no path on screen";
            EXPECT_EQ(c.text.find('\\'), std::string::npos);
        }
        EXPECT_EQ(top, flow_movie::readout_lines(r)) << "h " << h;
        EXPECT_EQ(top_rows, (std::vector<int>{0, 1, 2, 3}));
        std::vector<std::string> want;
        if (h > flow_movie::kBlowupConstructionBoundH) want.push_back(std::string(flow_movie::kBlowupStretchLabel));
        want.push_back(std::string(flow_movie::kBlowupScalingLine));
        EXPECT_EQ(bottom, want) << "h " << h << ": the card is not on the picture; the scaling line is, and the stretch label above the bound";
        for (size_t i = 0; i < bottom_rows.size(); ++i) EXPECT_EQ(bottom_rows[i], -static_cast<int>(bottom_rows.size() - i)) << i;
    }
}

TEST(FlowMovieBlowupLayout, TheBandHoldsTheScalingLineAndTheStretchLabelAndTheyLeaveThePictureNearlyTheWholeFrame) {
    EXPECT_EQ(flow_movie::card_line_count(0.005), 1u) << "the scaling line alone";
    EXPECT_EQ(flow_movie::card_line_count(0.01), 1u);
    EXPECT_EQ(flow_movie::card_line_count(0.3), 2u) << "and the stretch label above the bound";
    for (const double h : {0.005, 0.01, 0.3}) {
        const std::size_t lines = flow_movie::card_line_count(h);
        const uint32_t picture = flow_movie::picture_height(1080u, h);
        const int top_of_band = 1080 - static_cast<int>(flow_movie::kBlowupBottomMargin) - static_cast<int>(flow_movie::kBlowupLinePitch) * static_cast<int>(lines - 1) - static_cast<int>(flow_movie::kBlowupTextHeight);
        EXPECT_LE(static_cast<int>(picture) + static_cast<int>(flow_movie::kBlowupBandGap), top_of_band) << "h " << h << ": the picture ends above the band";
        EXPECT_GE(picture, 940u) << "the picture keeps 87% of the frame or more, h " << h;
    }
}

TEST(FlowMovieBlowupLayout, TheRecordsPagesAreItsSectionsAndTheStretchLabelEachWrappedAtTheFramesWidthAt48Px) {
    for (const double h : {0.005, 0.3}) {
        const std::vector<std::string> pages = flow_movie::blowup_record_pages(h);
        ASSERT_EQ(pages.size(), h > flow_movie::kBlowupConstructionBoundH ? 3u : 2u) << "what it is, how to cite it, and above the bound the stretch label";
        std::string all;
        for (const std::string& page : pages) all += (all.empty() ? "" : "\n") + page;
        EXPECT_EQ(all, flow_movie::blowup_card(h)) << "the record's words, unchanged and in order (h " << h << ")";
        for (const std::string& page : pages) {
            const std::vector<std::string> lines = flow_movie::card_page_lines(page);
            std::string text;
            for (const std::string& l : lines) {
                EXPECT_LE(l.size(), flow_movie::kBlowupOpeningCardWidth) << l;
                text += (text.empty() ? "" : " ") + l;
            }
            EXPECT_EQ(text, page) << "every word of the page, in order";
            EXPECT_LE(lines.size(), 13u) << "h " << h << ": 40 px + 66 px a row, 48 px tall, stays inside 1080";
            EXPECT_EQ(flow_movie::blowup_card_page_refusal(page), "") << "every page may be held for its words";
        }
        EXPECT_GE(flow_movie::kBlowupOpeningCardWidth, 105u) << "the card runs the frame's width at 48 px (about 16 px a character, 1840 px between the 40 px margins), not a third of it";
    }
}

TEST(FlowMovieBlowupLayout, ASupersampledPictureAveragesDownByTheBlockAndRefusesAWrongSize) {
    // 4 x 2, n = 2: two blocks; the first holds 0, 100, 200, 255 in red, the second all 10
    std::vector<uint8_t> big(4u * 2u * 4u, 0u);
    const auto set = [&](uint32_t x, uint32_t y, uint8_t red) { big[(y * 4u + x) * 4u] = red; big[(y * 4u + x) * 4u + 3u] = 255u; };
    set(0, 0, 0);
    set(1, 0, 100);
    set(0, 1, 200);
    set(1, 1, 255);
    for (uint32_t y = 0; y < 2u; ++y) {
        for (uint32_t x = 2; x < 4u; ++x) set(x, y, 10);
    }
    const std::vector<uint8_t> small = flow_movie::box_downsample(big, 4u, 2u, 2u);
    ASSERT_EQ(small.size(), 2u * 1u * 4u);
    EXPECT_EQ(small[0], 139) << "(0 + 100 + 200 + 255) / 4 = 138.75, rounded";
    EXPECT_EQ(small[3], 255);
    EXPECT_EQ(small[4], 10);
    EXPECT_EQ(flow_movie::box_downsample(big, 4u, 2u, 1u), big) << "n = 1 is the picture itself";
    EXPECT_TRUE(flow_movie::box_downsample(big, 4u, 2u, 3u).empty()) << "3 does not divide 4 x 2";
    EXPECT_TRUE(flow_movie::box_downsample(big, 4u, 3u, 2u).empty()) << "the size is not the picture's";
}

TEST(FlowMovieBlowupLayout, TheComposedFrameHasThePictureOnTopAndOpaqueBlackBelow) {
    const uint32_t w = 6, ph = 3, fh = 5;
    std::vector<uint8_t> picture(w * ph * 4u);
    for (size_t i = 0; i < picture.size(); ++i) picture[i] = static_cast<uint8_t>(10 + i % 200);
    const std::vector<uint8_t> frame = flow_movie::compose_frame(picture, w, ph, fh);
    ASSERT_EQ(frame.size(), size_t{w} * fh * 4u);
    EXPECT_TRUE(std::equal(picture.begin(), picture.end(), frame.begin())) << "the picture's rows are untouched";
    for (size_t i = picture.size(); i < frame.size(); i += 4) {
        EXPECT_EQ(frame[i], 0u);
        EXPECT_EQ(frame[i + 1], 0u);
        EXPECT_EQ(frame[i + 2], 0u);
        EXPECT_EQ(frame[i + 3], 255u) << "opaque";
    }
    EXPECT_TRUE(flow_movie::compose_frame(std::span<const uint8_t>(picture.data(), picture.size() - 1u), w, ph, fh).empty()) << "a picture of the wrong size is refused";
    EXPECT_TRUE(flow_movie::compose_frame(picture, w, ph, ph - 1u).empty()) << "a frame shorter than the picture is refused";
}

TEST(FlowMovieBlowupPanel, DimRectScalesTheRgbInsideTheRectAndNothingElse) {
    const uint32_t w = 40, h = 30;
    std::vector<uint8_t> frame(size_t{w} * h * 4u);
    for (size_t i = 0; i < frame.size(); i += 4) {
        frame[i] = 200;
        frame[i + 1] = 100;
        frame[i + 2] = 50;
        frame[i + 3] = 255;
    }
    const std::vector<uint8_t> original = frame;
    ASSERT_TRUE(flow_movie::dim_rect(frame, w, h, flow_movie::PixelRect{5, 5, 15, 10}, 0.5f));
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            const size_t i = (size_t{y} * w + x) * 4u;
            const bool inside = x >= 5 && x < 15 && y >= 5 && y < 10;
            EXPECT_EQ(frame[i], inside ? 100 : 200) << x << "," << y;
            EXPECT_EQ(frame[i + 1], inside ? 50 : 100);
            EXPECT_EQ(frame[i + 2], inside ? 25 : 50);
            EXPECT_EQ(frame[i + 3], 255) << "the alpha is untouched";
        }
    }
    // a rectangle past the frame is clipped; a frame of the wrong size or a keep outside [0, 1] is refused and nothing changes
    std::vector<uint8_t> clipped = original;
    EXPECT_TRUE(flow_movie::dim_rect(clipped, w, h, flow_movie::PixelRect{30, 20, 400, 300}, 0.0f));
    EXPECT_EQ(clipped[(size_t{25} * w + 35) * 4u], 0);
    EXPECT_EQ(clipped[(size_t{5} * w + 5) * 4u], 200);
    std::vector<uint8_t> untouched = original;
    EXPECT_FALSE(flow_movie::dim_rect(untouched, w + 1, h, flow_movie::PixelRect{0, 0, 5, 5}, 0.5f));
    EXPECT_FALSE(flow_movie::dim_rect(untouched, w, h, flow_movie::PixelRect{0, 0, 5, 5}, 1.5f));
    EXPECT_FALSE(flow_movie::dim_rect(untouched, w, h, flow_movie::PixelRect{0, 0, 5, 5}, -0.1f));
    EXPECT_EQ(untouched, original);
}

TEST(FlowMovieBlowupPanel, ThePanelCoversEveryReadoutLineAndLeavesTheCardBandAlone) {
    // the readout rows: x = 40, y = 30 (title, 42 pt), 92, 134 and 176 (30 pt, about 36 px tall); the widest line a four-digit speed with an exponent could make
    flow_movie::BlowupReadout r;
    r.tau = 1.0e-4;
    r.s = 9.21034;
    r.peak_speed = 1.2345e5;
    r.core_aspect = 0.758;
    r.core_radius = 1.0e-3;
    size_t longest = 0;
    for (const std::string& line : flow_movie::readout_lines(r)) longest = std::max(longest, line.size());
    const flow_movie::PixelRect p = flow_movie::kBlowupReadoutPanel;
    EXPECT_LE(p.x0, 40u);
    EXPECT_LE(p.y0, 30u);
    EXPECT_GE(p.y1, 176u + 36u) << "through the fourth row's text";
    EXPECT_GE(p.x1, 40u + static_cast<uint32_t>(10.5 * static_cast<double>(longest))) << "through the widest line: " << longest << " characters";
    EXPECT_LE(p.x1, 1920u);
    EXPECT_LT(p.y1, 400u) << "it is a panel behind the readout, not a slab across the picture";
    EXPECT_GT(flow_movie::kBlowupPanelKeep, 0.1f);
    EXPECT_LT(flow_movie::kBlowupPanelKeep, 0.6f) << "dark enough to read light text on any frame, translucent enough to see the flow through it";
}

TEST(FlowMovieBlowupLayout, EachParametersPageWrapsAtTheCardsWidthKeepsEveryWordAndFitsTheFrameAt48Px) {
    flow_movie::BlowupCardFacts facts;
    facts.sheet_seeds = 150;
    facts.core_seeds = 110;
    for (const std::string& page : flow_movie::blowup_parameters_pages(facts)) {
        const std::vector<std::string> lines = flow_movie::card_page_lines(page);
        ASSERT_FALSE(lines.empty());
        std::string text;
        for (const std::string& l : lines) {
            EXPECT_LE(l.size(), flow_movie::kBlowupOpeningCardWidth) << l;
            text += (text.empty() ? "" : " ") + l;
        }
        EXPECT_EQ(text, page) << "every word of the page, in order";
        EXPECT_LE(lines.size(), 13u) << "40 px + 66 px a row, 48 px tall: the first card's room";
        const std::vector<flow_movie::Caption> captions = flow_movie::card_page_captions(page);
        ASSERT_EQ(captions.size(), lines.size());
        for (const flow_movie::Caption& c : captions) EXPECT_TRUE(c.large) << "48 px type, never smaller: " << c.text;
    }
}
