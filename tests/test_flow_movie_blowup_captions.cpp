// The blow-up illustration's captions (tools/flow_movie/blowup_captions.hpp, O186): the card wrapped to a width without changing a word, readout rows at the top, card rows at the bottom.
#include <gtest/gtest.h>

#include <string>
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
        EXPECT_EQ(top_rows, (std::vector<int>{0, 1, 2}));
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
        EXPECT_EQ(card_lines, expected) << "h " << h;
        for (const flow_movie::Caption& c : captions) {
            EXPECT_EQ(c.text.find("Users"), std::string::npos) << "no path on screen";
            EXPECT_EQ(c.text.find('\\'), std::string::npos);
        }
    }
    // the stretch label is the card's last line, on its own row, only above the bound
    const std::vector<flow_movie::Caption> stretched = flow_movie::frame_captions(0.3, r);
    EXPECT_EQ(stretched.back().text, std::string(flow_movie::kBlowupStretchLabel));
    EXPECT_EQ(stretched.back().row, -1);
    const std::vector<flow_movie::Caption> plain = flow_movie::frame_captions(0.005, r);
    EXPECT_NE(plain.back().text, std::string(flow_movie::kBlowupStretchLabel));
}
