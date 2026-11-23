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

TEST(FlowMovieBlowupCaptions, ReadoutRowsRunDownFromTheTopAndTheCardRowsUpFromTheBottomInOrder) {
    flow_movie::BlowupReadout r;
    r.tau = 0.01;
    r.s = 4.605;
    r.peak_speed = 24.8;
    r.core_aspect = 1.84;
    for (const double h : {0.005, 0.3}) {
        const std::vector<flow_movie::Caption> captions = flow_movie::frame_captions(h, r);
        const std::vector<std::string> readout = flow_movie::readout_lines(r);
        std::vector<std::string> top, card_lines;
        std::vector<int> top_rows, card_rows;
        for (const flow_movie::Caption& c : captions) {
            if (c.row >= 0) {
                top.push_back(c.text);
                top_rows.push_back(c.row);
            } else {
                card_lines.push_back(c.text);
                card_rows.push_back(c.row);
            }
        }
        EXPECT_EQ(top, readout) << "h " << h;
        EXPECT_EQ(top_rows, (std::vector<int>{0, 1, 2, 3}));
        // the card's rows end at -1 and count up in order, the first line highest
        ASSERT_FALSE(card_lines.empty());
        for (size_t i = 0; i < card_rows.size(); ++i) {
            EXPECT_EQ(card_rows[i], -static_cast<int>(card_rows.size() - i)) << i;
        }
        // every card paragraph's words are the card's, in order: wrapping the card's own paragraphs gives these lines back
        std::vector<std::string> expected;
        const std::string card = flow_movie::blowup_card(h);
        for (size_t at = 0; at <= card.size();) {
            const size_t nl = card.find('\n', at);
            const std::string paragraph = card.substr(at, nl == std::string::npos ? std::string::npos : nl - at);
            for (const std::string& line : flow_movie::wrap_words(paragraph, flow_movie::kBlowupCaptionWidth)) expected.push_back(line);
            if (nl == std::string::npos) break;
            at = nl + 1;
        }
        expected.push_back(flow_movie::kBlowupScalingLine);  // the scaling line is the last line of the card's band
        EXPECT_EQ(card_lines, expected) << "h " << h;
        for (const flow_movie::Caption& c : captions) {
            EXPECT_EQ(c.text.find("Users"), std::string::npos) << "no path on screen";
            EXPECT_EQ(c.text.find('\\'), std::string::npos);
        }
    }
    // the scaling line is the last line, on row -1; the stretch label is the one above it, on its own row, only above the bound
    const std::vector<flow_movie::Caption> stretched = flow_movie::frame_captions(0.3, r);
    EXPECT_EQ(stretched.back().text, std::string(flow_movie::kBlowupScalingLine));
    EXPECT_EQ(stretched.back().row, -1);
    EXPECT_EQ(stretched[stretched.size() - 2].text, std::string(flow_movie::kBlowupStretchLabel));
    EXPECT_EQ(stretched[stretched.size() - 2].row, -2);
    const std::vector<flow_movie::Caption> plain = flow_movie::frame_captions(0.005, r);
    EXPECT_NE(plain[plain.size() - 2].text, std::string(flow_movie::kBlowupStretchLabel));
}

TEST(FlowMovieBlowupLayout, TheBandHoldsEveryCardLineBelowThePictureWithRoomForTheStretchLabel) {
    for (const double h : {0.005, 0.01, 0.3}) {
        const std::size_t lines = flow_movie::card_line_count(h);
        const std::vector<std::string> expected = [&] {
            std::vector<std::string> all;
            const std::string card = flow_movie::blowup_card(h);
            for (size_t at = 0; at <= card.size();) {
                const size_t nl = card.find('\n', at);
                for (std::string& l : flow_movie::wrap_words(card.substr(at, nl == std::string::npos ? std::string::npos : nl - at), flow_movie::kBlowupCaptionWidth)) all.push_back(std::move(l));
                if (nl == std::string::npos) break;
                at = nl + 1;
            }
            all.push_back(flow_movie::kBlowupScalingLine);
            return all;
        }();
        EXPECT_EQ(lines, expected.size()) << "h " << h;
        EXPECT_GE(lines, 4u);
        const uint32_t picture = flow_movie::picture_height(1080u, h);
        // the top line of the card (row -lines) starts at 1080 - bottom margin - pitch (lines - 1) - text height; the picture must end above it by the gap
        const int top_of_card = 1080 - static_cast<int>(flow_movie::kBlowupBottomMargin) - static_cast<int>(flow_movie::kBlowupLinePitch) * static_cast<int>(lines - 1) - static_cast<int>(flow_movie::kBlowupTextHeight);
        EXPECT_LE(static_cast<int>(picture) + static_cast<int>(flow_movie::kBlowupBandGap), top_of_card) << "h " << h << ": the picture ends above the card";
        EXPECT_GE(picture, 620u) << "the picture keeps at least 57% of the frame (the record's three-sentence quotation made the card nine lines; it was 2/3 with the earlier wording), h " << h;
    }
    EXPECT_GT(flow_movie::card_line_count(0.3), flow_movie::card_line_count(0.005)) << "the stretch label is one more line, and the band makes room for it";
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
