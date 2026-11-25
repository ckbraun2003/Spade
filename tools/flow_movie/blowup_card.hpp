// The blow-up illustration's on-screen text (O186): the card, from Physics' record (docs/design/physics/records/2026-11-23-blowup-scaling-illustration.md), and each frame's readout lines.
// The card is the record's "What it is" paragraph and its "How to cite it" quotation TOGETHER, verbatim (markdown emphasis and code marks dropped: they are not words), and, whenever h is above
// 0.01, the record's stretch label. Never "What it is" alone. A test reads the record and pins this text against it.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "blowup_frames.hpp"

namespace flow_movie {

// Copied from the record by a script (not by hand) and pinned against it by FlowMovieBlowupCard.*: change the record and that test fails until this is regenerated.
inline constexpr std::string_view kBlowupWhatItIs = R"BLOWUP(A picture of the swirl in OpenAI's reported finite-time blow-up construction for the forced, incompressible Navier-Stokes equations ("Finite time blowup for Navier-Stokes", 2026), drawn from the paper's own similarity structure at h = 0.005 with no vertical exaggeration, so the core barely lengthens (half-height / radius 0.73 to 0.76 from tau = 0.1 to 1e-4). The paper's claim is OpenAI's and is not independently verified here; this library does not check it, and a picture of the construction is not evidence for it.)BLOWUP";
inline constexpr std::string_view kBlowupHowToCiteIt = R"BLOWUP(A scaling illustration of OpenAI's reported blow-up construction (not independently verified): the leading field only, no pulses, h = 0.005 (the construction's bound is h < 0.01). Colour is the angular velocity u_theta / r of the leading field (the paper's F, its Section 7.1), orange faster and teal slower; the paths are streamlines of each frame's instant, not particle paths. Unlike the paper's page figure, no path comes in from the outer skirts (the stand-in's inflow stops at X = 3, inside the paper's pure-swirl exterior, which starts at X = 4) and the stand-in core has no axial flow on the axis.)BLOWUP";
inline constexpr std::string_view kBlowupStretchLabel = R"BLOWUP(stretch exaggerated; the construction's bound is h < 0.01)BLOWUP";
inline constexpr double kBlowupConstructionBoundH = 0.01;  // the paper's bound is h < 1/100; above it the picture is an exaggeration

// The card: "What it is" and "How to cite it" together, and the stretch label whenever h is above the construction's bound.
[[nodiscard]] inline std::string blowup_card(double h) {
    std::string card;
    card += kBlowupWhatItIs;
    card += '\n';
    card += kBlowupHowToCiteIt;
    if (h > kBlowupConstructionBoundH) {
        card += '\n';
        card += kBlowupStretchLabel;
    }
    return card;
}

// The parameters pages (O267, Oversight via the lead, 2026-11-24): the film's second and third opening cards, after the record's text. They state what the strands are made from and what was set, in
// plain words: the field's two parameters and the one thing the picture is NOT (a simulation) on the first page; how the seeds are chosen and the inward rule for the sheet's pieces on the second.
// Every number comes from the facts (the options the film was run with), none is written here.
struct BlowupCardFacts {
    double u_amp = 1.0;
    double x_v = 3.9;
    double min_inward = 0.25;  // a sheet piece is drawn only if it moves inward by at least this fraction of its starting radius
    uint32_t sheet_seeds = 0;  // seeds of the inflow sheet's pieces
    uint32_t core_seeds = 0;   // seeds of the climbing core's helices
};
[[nodiscard]] inline std::vector<std::string> blowup_parameters_pages(const BlowupCardFacts& facts) {
    const auto num = [](double v) {
        char buffer[48];
        std::snprintf(buffer, sizeof buffer, "%.4g", v);
        return std::string(buffer);
    };
    std::vector<std::string> pages;
    pages.push_back("What was drawn: streamlines of the closed-form field of the blow-up construction (the blowup_viz field library), set to u_amp = " + num(facts.u_amp) + " and x_v = " + num(facts.x_v) +
                    ". Nothing was solved: this is a picture of a formula, not a simulation of the Navier-Stokes equations.");
    pages.push_back("How the strands were chosen: " + std::to_string(facts.sheet_seeds) + " seeds in the inflow sheet and " + std::to_string(facts.core_seeds) +
                    " seeds in the climbing core, from a fixed low-discrepancy sequence, so the picture is the same every run. A piece of the sheet is drawn only if it moves inward by at least " +
                    num(facts.min_inward) + " of its starting radius over half a turn.");
    return pages;
}

// How long a page of words stays on screen (Oversight via the lead, 2026-11-24, for a reader on a landscape phone): about three words a second plus two seconds to settle, rounded UP to a whole
// second. It is computed from the page's own words, so rewording a page cannot leave it too short to read.
inline constexpr double kBlowupCardWordsPerSecond = 3.0;
inline constexpr double kBlowupCardSettleSeconds = 2.0;
[[nodiscard]] inline std::size_t blowup_word_count(std::string_view text) {
    std::size_t words = 0;
    bool in_word = false;
    for (const char c : text) {
        const bool space = c == ' ' || c == '\n' || c == '\t';
        if (!space && !in_word) ++words;
        in_word = !space;
    }
    return words;
}
[[nodiscard]] inline double blowup_card_hold_seconds(std::string_view page) {
    return std::ceil(static_cast<double>(blowup_word_count(page)) / kBlowupCardWordsPerSecond + kBlowupCardSettleSeconds);
}
// A page that would have to stay up longer than this is too long to be one card: it is refused and must be split (the record's two sections together are 187 words, 65 s, over it, as they are with the stretch
// label).
inline constexpr double kBlowupCardMaxHoldSeconds = 60.0;
[[nodiscard]] inline std::string blowup_card_page_refusal(std::string_view page) {
    const double hold = blowup_card_hold_seconds(page);
    if (hold > kBlowupCardMaxHoldSeconds) {
        return "a card page of " + std::to_string(blowup_word_count(page)) + " words would be held " + std::to_string(static_cast<int>(hold)) + " s, over the " +
               std::to_string(static_cast<int>(kBlowupCardMaxHoldSeconds)) + " s a page may: split it into pages";
    }
    return {};
}

// THE OPENING PAGES, in order: the record's "What it is" paragraph, its "How to cite it" quotation, the stretch label above the bound (each its own page: together they are 187 words, 65 s by the rule, over the cap, which no
// phone reader can read), then the parameters pages. The record's words are unchanged: the first pages joined by a newline are blowup_card(h).
[[nodiscard]] inline std::vector<std::string> blowup_record_pages(double h) {
    std::vector<std::string> pages{std::string(kBlowupWhatItIs), std::string(kBlowupHowToCiteIt)};
    if (h > kBlowupConstructionBoundH) pages.emplace_back(kBlowupStretchLabel);
    return pages;
}
[[nodiscard]] inline std::vector<std::string> blowup_opening_pages(double h, const BlowupCardFacts& facts) {
    std::vector<std::string> pages = blowup_record_pages(h);
    for (std::string& page : blowup_parameters_pages(facts)) pages.push_back(std::move(page));
    return pages;
}

// WHICH PAGES OPEN THE FILM (Oversight via the lead, 2026-11-24: 99 s of text before 20 s of picture is too much): by default the parameters pages only; the record's pages (its full text goes in the
// film's caption instead) stay writable by --card and open the film with --open-pages all. Indices into blowup_opening_pages(h, facts), in order.
[[nodiscard]] inline std::vector<std::size_t> blowup_pages_to_open(double h, bool all) {
    const std::size_t record = blowup_record_pages(h).size();
    std::vector<std::size_t> open;
    for (std::size_t i = all ? 0u : record; i < record + 2u; ++i) open.push_back(i);
    return open;
}
// The frames the opening takes at `fps`: each selected page at its own hold.
[[nodiscard]] inline uint32_t blowup_open_frames(double h, const BlowupCardFacts& facts, bool all, uint32_t fps) {
    const std::vector<std::string> pages = blowup_opening_pages(h, facts);
    uint32_t frames = 0;
    for (const std::size_t i : blowup_pages_to_open(h, all)) frames += static_cast<uint32_t>(std::lround(blowup_card_hold_seconds(pages[i]) * static_cast<double>(fps)));
    return frames;
}

// The scaling line under the card (the record's "On-screen readout and scaling line": its two sentences on one line, separated by a space); a test reads the record and pins it.
inline constexpr const char* kBlowupScalingLine = "Streamlines of each frame's instant, coloured by angular velocity u_theta / r on one fixed log scale for the whole film. Numbers: the blowup_viz field library.";

// The frame's readout, one line each: tau and s, the peak swirl speed, the core radius, the core's half-height over radius. All from the library's functions at the frame's tau.
// Precision: tau 4 significant digits, s 3 decimals, the speed 4 significant digits (trailing zeros dropped), the radius 4 significant digits, the aspect 3 decimals.
[[nodiscard]] inline std::vector<std::string> readout_lines(const BlowupReadout& r) {
    const auto format = [](const char* fmt, double a) {
        char buffer[160];
        std::snprintf(buffer, sizeof buffer, fmt, a);
        return std::string(buffer);
    };
    std::vector<std::string> lines;
    lines.push_back(format("tau = %.3e", r.tau) + format("   s = -ln tau = %.3f", r.s));
    lines.push_back(format("peak swirl speed = %.4g (the construction's units: viscosity 1)", r.peak_speed));
    lines.push_back(format("core radius = %.3e (the paper's units)", r.core_radius));
    lines.push_back(format("core half-height / radius = %.3f (grows as tau^-h)", r.core_aspect));
    return lines;
}

}  // namespace flow_movie
