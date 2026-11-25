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

// Everything under `heading` up to the next "## " heading (the stretch label's sentence is in the paragraph after the quotation).
[[nodiscard]] std::string section_after(const std::string& text, const std::string& heading) {
    const size_t at = text.find(heading);
    EXPECT_NE(at, std::string::npos) << heading;
    if (at == std::string::npos) return {};
    const size_t start = at + heading.size();
    const size_t next = text.find("\n## ", start);
    return text.substr(start, next == std::string::npos ? std::string::npos : next - start);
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
    EXPECT_NE(card.find("with no vertical exaggeration"), std::string::npos) << "the shape is the construction's own at h = 0.005";
    EXPECT_NE(card.find("not independently verified"), std::string::npos);
    EXPECT_NE(card.find("the leading field only"), std::string::npos);
    EXPECT_NE(card.find("orange faster and teal slower"), std::string::npos) << "what the colour is";
    EXPECT_NE(card.find("streamlines of each frame's instant"), std::string::npos) << "what the paths are";
    EXPECT_NE(card.find("no path comes in from the outer skirts"), std::string::npos) << "the differences from the page's figure are said";
    EXPECT_EQ(card.find('`'), std::string::npos) << "no code marks on screen";
    EXPECT_EQ(card.find("**"), std::string::npos);
}

TEST(FlowMovieBlowupCard, TheStretchLabelIsTheRecordsAndAppearsOnlyAboveTheBoundsH) {
    const std::string record = record_text();
    const std::string label = stretch_label(section_after(record, "## How to cite it\n\n"));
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

namespace {

// The record's section "## On-screen readout and scaling line": the readout templates ("- "..."" lines) and the scaling line's two quoted sentences.
[[nodiscard]] std::string section(const std::string& record) {
    const std::string heading = "## On-screen readout and scaling line\n";
    const size_t at = record.find(heading);
    EXPECT_NE(at, std::string::npos);
    if (at == std::string::npos) return {};
    const size_t next = record.find("\n## ", at + heading.size());
    return record.substr(at, next == std::string::npos ? std::string::npos : next - at);
}

[[nodiscard]] std::vector<std::string> quoted_strings(const std::string& line) {
    std::vector<std::string> out;
    for (size_t at = line.find('"'); at != std::string::npos;) {
        const size_t close = line.find('"', at + 1);
        if (close == std::string::npos) break;
        out.push_back(line.substr(at + 1, close - at - 1));
        at = line.find('"', close + 1);
    }
    return out;
}

// The template's fixed words, in order: the text between its <placeholders>.
[[nodiscard]] std::vector<std::string> fixed_words(const std::string& templ) {
    std::vector<std::string> out;
    size_t at = 0;
    for (;;) {
        const size_t open = templ.find('<', at);
        if (open == std::string::npos) {
            out.push_back(templ.substr(at));
            break;
        }
        out.push_back(templ.substr(at, open - at));
        at = templ.find('>', open) + 1;
    }
    return out;
}

}  // namespace

TEST(FlowMovieBlowupCard, TheReadoutWordingAndTheScalingLineAreTheRecordsWords) {
    const std::string body = section(record_text());
    ASSERT_FALSE(body.empty());
    std::vector<std::string> templates;
    std::string scaling_line;
    size_t at = 0;
    while (at < body.size()) {
        size_t end = body.find('\n', at);
        if (end == std::string::npos) end = body.size();
        const std::string line = body.substr(at, end - at);
        if (line.rfind("- \"", 0) == 0) templates.push_back(quoted_strings(line).front());
        if (line.rfind("\"Streamlines", 0) == 0) scaling_line = line;
        at = end + 1;
    }
    ASSERT_EQ(templates.size(), 4u) << "four readout lines in the record";
    flow_movie::BlowupReadout r;
    r.tau = 0.0123456;
    r.s = 4.39449;
    r.peak_speed = 24.8004;
    r.core_radius = 0.00123456;
    r.core_aspect = 1.83912;
    const std::vector<std::string> lines = flow_movie::readout_lines(r);
    ASSERT_EQ(lines.size(), 4u);
    for (size_t i = 0; i < 4; ++i) {
        const std::vector<std::string> words = fixed_words(templates[i]);
        size_t from = 0;
        for (size_t w = 0; w < words.size(); ++w) {
            const size_t found = lines[i].find(words[w], from);
            ASSERT_NE(found, std::string::npos) << "line " << i << " lacks the record's words: \"" << words[w] << "\" in \"" << lines[i] << "\"";
            if (w == 0) {
                EXPECT_EQ(found, 0u) << "line " << i << " starts with the record's first words";
            }
            from = found + words[w].size();
        }
        if (!words.back().empty()) {  // a template ending in a placeholder ends with the number's own text
            EXPECT_EQ(from, lines[i].size()) << "line " << i << " ends with the record's last words";
        }
    }
    const std::vector<std::string> sentences = quoted_strings(scaling_line);
    ASSERT_EQ(sentences.size(), 2u) << "the scaling line is two quoted sentences";
    EXPECT_EQ(std::string(flow_movie::kBlowupScalingLine), sentences[0] + " " + sentences[1]);
    EXPECT_NE(std::string(flow_movie::kBlowupScalingLine).find("one fixed log scale for the whole film"), std::string::npos);
    EXPECT_NE(std::string(flow_movie::kBlowupScalingLine).find("blowup_viz field library"), std::string::npos) << "the source is named";
    EXPECT_EQ(std::string(flow_movie::kBlowupScalingLine).find("Users"), std::string::npos) << "no path on screen";
    EXPECT_EQ(std::string(flow_movie::kBlowupScalingLine).find('\\'), std::string::npos);
}

// O267: the film's parameters pages state the parameters, the rule for the sheet's pieces, the seeding, and that the picture is not a simulation.
namespace {
[[nodiscard]] std::string joined(const std::vector<std::string>& pages) {
    std::string all;
    for (const std::string& p : pages) all += (all.empty() ? "" : "\n") + p;
    return all;
}
}  // namespace

TEST(FlowMovieBlowupCard, TheParametersPagesStateTheFieldsParametersTheInwardRuleTheSeedingAndThatItIsNotASimulation) {
    flow_movie::BlowupCardFacts facts;
    facts.u_amp = 1.0;
    facts.x_v = 3.9;
    facts.min_inward = 0.25;
    facts.sheet_seeds = 150;
    facts.core_seeds = 110;
    const std::vector<std::string> pages = flow_movie::blowup_parameters_pages(facts);
    ASSERT_EQ(pages.size(), 2u) << "what was drawn; how the strands were chosen";
    EXPECT_NE(pages[0].find("u_amp = 1"), std::string::npos) << pages[0];
    EXPECT_NE(pages[0].find("x_v = 3.9"), std::string::npos) << pages[0];
    EXPECT_NE(pages[0].find("not a simulation"), std::string::npos) << "the word, and what it is not: " << pages[0];
    EXPECT_NE(pages[1].find("at least 0.25 of its starting radius over half a turn"), std::string::npos) << "the inward rule: " << pages[1];
    EXPECT_NE(pages[1].find("150 seeds"), std::string::npos) << pages[1];
    EXPECT_NE(pages[1].find("110 seeds"), std::string::npos) << pages[1];
    EXPECT_NE(pages[1].find("low-discrepancy"), std::string::npos) << "the seeding is named: " << pages[1];
    EXPECT_EQ(joined(pages).find('`'), std::string::npos) << "no code marks on screen";
    flow_movie::BlowupCardFacts other = facts;
    other.u_amp = 0.5;
    other.x_v = 4.25;
    other.min_inward = 0.4;
    const std::vector<std::string> changed = flow_movie::blowup_parameters_pages(other);
    EXPECT_NE(changed[0].find("u_amp = 0.5"), std::string::npos) << changed[0];
    EXPECT_NE(changed[0].find("x_v = 4.25"), std::string::npos) << changed[0];
    EXPECT_NE(changed[1].find("at least 0.4 of its starting radius"), std::string::npos) << "the words follow the options, not constants: " << changed[1];
    EXPECT_EQ(joined(changed).find("u_amp = 1"), std::string::npos) << joined(changed);
}

TEST(FlowMovieBlowupCard, APageStaysOnScreenForItsWordsAtThreeAndASecondPlusTwoRoundedUp) {
    EXPECT_EQ(flow_movie::blowup_word_count(""), 0u);
    EXPECT_EQ(flow_movie::blowup_word_count("  one  two\nthree\tfour "), 4u);
    EXPECT_EQ(flow_movie::blowup_card_hold_seconds(""), 2.0) << "no words: only the settle";
    EXPECT_EQ(flow_movie::blowup_card_hold_seconds("a b c"), 3.0) << "3 words: 1 s + 2";
    EXPECT_EQ(flow_movie::blowup_card_hold_seconds("a b c d"), 4.0) << "4 words: 1.33 s + 2 rounded up";
    // tied to the words, not a constant: every page of the real card, and a reworded one, holds for at least words / 3 + 2
    flow_movie::BlowupCardFacts facts;
    facts.sheet_seeds = 150;
    facts.core_seeds = 110;
    for (const std::string& page : flow_movie::blowup_parameters_pages(facts)) {
        const double words = static_cast<double>(flow_movie::blowup_word_count(page));
        EXPECT_GE(flow_movie::blowup_card_hold_seconds(page), words / 3.0 + 2.0) << page;
        EXPECT_LT(flow_movie::blowup_card_hold_seconds(page), words / 3.0 + 3.0 + 1e-9) << "whole seconds, not padded: " << page;
        const std::string longer = page + " And more words are added to the page so that it is longer than it was.";
        EXPECT_GT(flow_movie::blowup_card_hold_seconds(longer), flow_movie::blowup_card_hold_seconds(page)) << "a later rewording that adds words adds seconds";
    }
}

TEST(FlowMovieBlowupCard, TheRecordsCardIsSplitByParagraphAndEveryPageIsHeldForItsWordsUnderTheSixtySecondCap) {
    EXPECT_EQ(flow_movie::kBlowupCardMaxHoldSeconds, 60.0);
    // the old single card: the record's two sections together are now 187 words (the record qualified "pure swirl outside", 173 before), 65 s by the rule, over the cap: refused by name, as the stretched card is
    const std::string whole = flow_movie::blowup_card(0.005);
    EXPECT_EQ(flow_movie::blowup_card_hold_seconds(whole), 65.0) << "187 words: the rule alone says 65 s for one card, which is what the split replaces";
    EXPECT_NE(flow_movie::blowup_card_page_refusal(whole).find("split it into pages"), std::string::npos);
    const std::string stretched = flow_movie::blowup_card(0.3);
    const std::string why = flow_movie::blowup_card_page_refusal(stretched);
    EXPECT_NE(why.find("split it into pages"), std::string::npos) << why;
    EXPECT_NE(why.find(std::to_string(flow_movie::blowup_word_count(stretched)) + " words"), std::string::npos) << why;
    // the pages: each held from its own words by the one rule, none over the cap
    flow_movie::BlowupCardFacts facts;
    facts.sheet_seeds = 150;
    facts.core_seeds = 110;
    double total = 0.0;
    for (const double h : {0.005, 0.3}) {
        const std::vector<std::string> pages = flow_movie::blowup_opening_pages(h, facts);
        ASSERT_EQ(pages.size(), h > flow_movie::kBlowupConstructionBoundH ? 5u : 4u) << "the record's pages, then the two parameters pages";
        for (const std::string& page : pages) {
            const double words = static_cast<double>(flow_movie::blowup_word_count(page));
            EXPECT_GE(flow_movie::blowup_card_hold_seconds(page), words / 3.0 + 2.0) << page;
            EXPECT_LE(flow_movie::blowup_card_hold_seconds(page), flow_movie::kBlowupCardMaxHoldSeconds) << page;
            EXPECT_EQ(flow_movie::blowup_card_page_refusal(page), "") << page;
            if (h < 0.01) total += flow_movie::blowup_card_hold_seconds(page);
        }
        std::string record;
        for (std::size_t i = 0; i < flow_movie::blowup_record_pages(h).size(); ++i) record += (record.empty() ? "" : "\n") + pages[i];
        EXPECT_EQ(record, flow_movie::blowup_card(h)) << "the record's words are the film's first pages, unchanged";
    }
    EXPECT_EQ(total, 30.0 + 37.0 + 16.0 + 21.0) << "83 + 104 words and the two parameters pages: the card sequence's seconds at h = 0.005 (the join's frame check is these times the fps)";
}

TEST(FlowMovieBlowupCard, TheJoinedFilmOpensWithTheParametersPagesByDefaultAndWithTheRecordsPagesToo) {
    flow_movie::BlowupCardFacts facts;
    facts.sheet_seeds = 150;
    facts.core_seeds = 110;
    using Indices = std::vector<std::size_t>;
    EXPECT_EQ(flow_movie::blowup_pages_to_open(0.005, false), (Indices{2, 3})) << "the two parameters pages follow the record's two";
    EXPECT_EQ(flow_movie::blowup_pages_to_open(0.005, true), (Indices{0, 1, 2, 3}));
    EXPECT_EQ(flow_movie::blowup_pages_to_open(0.3, false), (Indices{3, 4})) << "above the bound the stretch label is a third record page";
    EXPECT_EQ(flow_movie::blowup_pages_to_open(0.3, true), (Indices{0, 1, 2, 3, 4}));
    // the frames the opening takes: the parameters pages (16 s + 21 s) by default; all four (30 + 37 + 16 + 21 s) with the record's
    EXPECT_EQ(flow_movie::blowup_open_frames(0.005, facts, false, 30), (16u + 21u) * 30u);
    EXPECT_EQ(flow_movie::blowup_open_frames(0.005, facts, true, 30), (30u + 37u + 16u + 21u) * 30u);
    EXPECT_EQ(flow_movie::blowup_open_frames(0.005, facts, false, 30) + 600u, 1710u) << "the full film's frame check: 600 frames + 37 s of pages at 30 fps";
    // and the held seconds of every selected page are the rule's, not a constant
    const std::vector<std::string> pages = flow_movie::blowup_opening_pages(0.005, facts);
    for (const std::size_t i : flow_movie::blowup_pages_to_open(0.005, false)) EXPECT_GE(flow_movie::blowup_card_hold_seconds(pages[i]), static_cast<double>(flow_movie::blowup_word_count(pages[i])) / 3.0 + 2.0);
}
