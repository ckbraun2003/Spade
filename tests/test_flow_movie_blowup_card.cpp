// The blow-up illustration's card and readout text (tools/flow_movie/blowup_card.hpp, O186): the card equals Physics' record, and the readout lines are formatted to a stated precision.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "../tools/flow_movie/blowup_card.hpp"

namespace {

[[nodiscard]] std::string record_text() {
    const std::filesystem::path path = std::filesystem::path(SPADE_TESTS_DIR) / ".." / "docs" / "design" / "physics" / "records" / "2026-11-23-blowup-scaling-illustration.md";
    std::ifstream in(path, std::ios::binary);
    EXPECT_TRUE(in.good()) << path.string();
    std::ostringstream all;
    all << in.rdbuf();
    std::string text = all.str();
    std::string out;
    for (const char c : text) {
        if (c != '\r') out += c;
    }
    return out;
}

// Markdown emphasis and code marks are not words: dropped, as the card drops them.
[[nodiscard]] std::string plain(std::string s) {
    for (const char* mark : {"**", "`"}) {
        for (size_t at = s.find(mark); at != std::string::npos; at = s.find(mark)) s.erase(at, std::string(mark).size());
    }
    return s;
}

// The paragraph after `heading` (up to the blank line).
[[nodiscard]] std::string paragraph_after(const std::string& text, const std::string& heading) {
    const size_t at = text.find(heading);
    EXPECT_NE(at, std::string::npos) << heading;
    if (at == std::string::npos) return {};
    const size_t start = at + heading.size();
    return text.substr(start, text.find("\n\n", start) - start);
}

[[nodiscard]] std::string cite_sentence(const std::string& cite_paragraph) {
    const size_t open = cite_paragraph.find('"');
    const size_t close = cite_paragraph.find(".\"", open + 1);
    EXPECT_TRUE(open != std::string::npos && close != std::string::npos);
    return cite_paragraph.substr(open + 1, close - open);  // through the full stop, not the closing quote
}

[[nodiscard]] std::string stretch_label(const std::string& cite_paragraph) {
    const std::string marker = "exactly: \"";
    const size_t open = cite_paragraph.find(marker);
    EXPECT_NE(open, std::string::npos);
    const size_t close = cite_paragraph.find('"', open + marker.size());
    return cite_paragraph.substr(open + marker.size(), close - open - marker.size());
}

}  // namespace

TEST(FlowMovieBlowupCard, TheCardIsTheRecordsWhatItIsAndHowToCiteItTogetherVerbatim) {
    const std::string record = record_text();
    const std::string what = plain(paragraph_after(record, "## What it is\n\n"));
    const std::string cite = plain(cite_sentence(paragraph_after(record, "## How to cite it\n\n")));
    ASSERT_FALSE(what.empty());
    ASSERT_FALSE(cite.empty());
    EXPECT_EQ(flow_movie::blowup_card(0.005), what + "\n" + cite);
    // the hedges the card must keep
    const std::string card = flow_movie::blowup_card(0.005);
    EXPECT_NE(card.find("idealised, forced, incompressible Navier-Stokes equations"), std::string::npos);
    EXPECT_NE(card.find("not independently verified"), std::string::npos);
    EXPECT_NE(card.find("the core is a stand-in"), std::string::npos);
    EXPECT_EQ(card.find('`'), std::string::npos) << "no code marks on screen";
    EXPECT_EQ(card.find("**"), std::string::npos);
}

TEST(FlowMovieBlowupCard, TheStretchLabelIsTheRecordsAndAppearsOnlyAboveTheBoundsH) {
    const std::string record = record_text();
    const std::string label = stretch_label(paragraph_after(record, "## How to cite it\n\n"));
    ASSERT_EQ(label, "stretch exaggerated; the construction's bound is h < 0.01");
    const std::string base = flow_movie::blowup_card(0.005);
    EXPECT_EQ(base.find(label), std::string::npos);
    EXPECT_EQ(flow_movie::blowup_card(0.01), base) << "h = 0.01 is the bound, not above it";
    const std::string stretched = flow_movie::blowup_card(0.3);
    EXPECT_EQ(stretched, base + "\n" + label);
}

TEST(FlowMovieBlowupCard, TheReadoutLinesAreFormattedToAStatedPrecision) {
    flow_movie::BlowupReadout r;
    r.frame = 12;
    r.tau = 0.0123456;
    r.s = 4.39449;
    r.peak_speed = 24.8004;
    r.core_aspect = 1.83912;
    r.core_radius = 0.00123456;
    const std::vector<std::string> lines = flow_movie::readout_lines(r);
    ASSERT_EQ(lines.size(), 4u);
    EXPECT_EQ(lines[0], "tau = 1.235e-02   s = -ln tau = 4.394");
    EXPECT_EQ(lines[1], "peak swirl speed = 24.8 (the construction's units: viscosity 1)");  // 4 significant digits, trailing zeros dropped
    EXPECT_EQ(lines[2], "core radius = 1.235e-03 (the paper's units)");
    EXPECT_EQ(lines[3], "core half-height / radius = 1.839 (grows as tau^-h)");
}
