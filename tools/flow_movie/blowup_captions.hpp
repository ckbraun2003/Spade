// The blow-up illustration's per-frame captions (O186): the readout at the top left, the card at the bottom, in the recorder's own caption rows (recorder.hpp: rows count down from the top from 0,
// and up from the bottom from -1). The recorder burns them with libass in WrapStyle 2, which does not wrap, so the card is wrapped here, at word boundaries, to a stated width in characters.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "blowup_card.hpp"
#include "recorder.hpp"

namespace flow_movie {

inline constexpr std::size_t kBlowupCaptionWidth = 175;  // characters a line (Segoe UI 30 at 1920 wide, 40 px margins: about 1700 px of 1840)

// Greedy word wrap at spaces: no line past `width` unless one word is longer (kept whole), no empty lines, no leading or trailing space. Words are the text's, in order.
[[nodiscard]] inline std::vector<std::string> wrap_words(std::string_view text, std::size_t width) {
    std::vector<std::string> lines;
    std::string current;
    std::size_t at = 0;
    while (at < text.size()) {
        while (at < text.size() && text[at] == ' ') ++at;
        std::size_t end = at;
        while (end < text.size() && text[end] != ' ') ++end;
        if (end == at) break;
        const std::string_view word = text.substr(at, end - at);
        if (!current.empty() && current.size() + 1 + word.size() > width) {
            lines.push_back(std::move(current));
            current.clear();
        }
        if (!current.empty()) current += ' ';
        current += word;
        at = end;
    }
    if (!current.empty()) lines.push_back(std::move(current));
    return lines;
}

// The lines kept on every frame, at the bottom: the stretch label when h is above the construction's bound, then the scaling line. (The card itself is the opening title card, below.)
[[nodiscard]] inline std::vector<std::string> card_lines(double h, std::size_t width = kBlowupCaptionWidth) {
    std::vector<std::string> lines;
    if (h > kBlowupConstructionBoundH) {
        for (std::string& line : wrap_words(kBlowupStretchLabel, width)) lines.push_back(std::move(line));
    }
    for (std::string& line : wrap_words(kBlowupScalingLine, width)) lines.push_back(std::move(line));
    return lines;
}

// THE OPENING CARD (the lead, O186): the record's "What it is" and "How to cite it" TOGETHER (and the stretch label above the bound), shown as a title card at the film's start, not as a band on every
// frame. Each paragraph wrapped to `width` characters (Segoe UI 48 at 1920 wide: about 16 px a character, 110 characters between the 40 px margins), one empty row between paragraphs.
inline constexpr std::size_t kBlowupOpeningCardWidth = 110;
[[nodiscard]] inline std::vector<std::string> opening_card_lines(double h, std::size_t width = kBlowupOpeningCardWidth) {
    std::vector<std::string> lines;
    const std::string card = blowup_card(h);
    for (std::size_t at = 0; at <= card.size();) {
        const std::size_t nl = card.find('\n', at);
        if (!lines.empty()) lines.emplace_back();
        for (std::string& line : wrap_words(card.substr(at, nl == std::string::npos ? std::string::npos : nl - at), width)) lines.push_back(std::move(line));
        if (nl == std::string::npos) break;
        at = nl + 1;
    }
    return lines;
}

// A parameters page's lines and captions, laid out as the opening card's: wrapped to `width`, large rows (48 px at a 66 px pitch).
[[nodiscard]] inline std::vector<std::string> card_page_lines(const std::string& page, std::size_t width = kBlowupOpeningCardWidth) { return wrap_words(page, width); }
[[nodiscard]] inline std::vector<Caption> card_page_captions(const std::string& page) {
    std::vector<Caption> captions;
    const std::vector<std::string> lines = card_page_lines(page);
    for (std::size_t i = 0; i < lines.size(); ++i) captions.push_back(Caption{.row = static_cast<int>(i), .text = lines[i], .title = false, .large = true});
    return captions;
}

// The opening card's captions: large rows (48 px at a 66 px pitch from the top left), an empty paragraph-gap row skipped.
[[nodiscard]] inline std::vector<Caption> opening_card_captions(double h) {
    std::vector<Caption> captions;
    const std::vector<std::string> lines = opening_card_lines(h);
    for (std::size_t i = 0; i < lines.size(); ++i) {
        if (!lines[i].empty()) captions.push_back(Caption{.row = static_cast<int>(i), .text = lines[i], .title = false, .large = true});
    }
    return captions;
}

// The frame's captions: the readout lines at rows 0, 1, 2, 3 from the top (the first, with tau, a title row), and at the bottom the stretch label (above the bound) and the scaling line, the last on row -1.
[[nodiscard]] inline std::vector<Caption> frame_captions(double h, const BlowupReadout& readout, std::size_t width = kBlowupCaptionWidth) {
    std::vector<Caption> captions;
    const std::vector<std::string> top = readout_lines(readout);
    for (std::size_t i = 0; i < top.size(); ++i) captions.push_back(Caption{.row = static_cast<int>(i), .text = top[i], .title = i == 0});
    std::vector<std::string> lines = card_lines(h, width);
    for (std::size_t i = 0; i < lines.size(); ++i) {
        captions.push_back(Caption{.row = -static_cast<int>(lines.size() - i), .text = std::move(lines[i]), .title = false});
    }
    return captions;
}

// THE LAYOUT (O186, Oversight; the card itself moved to the opening title card): the scaling line (and the stretch label) stay on screen on every frame and never cover the picture. They sit in a BAND at the bottom of the frame, on black; the picture is
// drawn in the frame above it, so the band's height is the card's lines times the recorder's line pitch (recorder.cpp write_ass: row -1 sits 30 px above the bottom, each row above it 42 px higher,
// text about 36 px tall) plus a margin.
inline constexpr uint32_t kBlowupLinePitch = 42;
inline constexpr uint32_t kBlowupBottomMargin = 30;
inline constexpr uint32_t kBlowupTextHeight = 36;
inline constexpr uint32_t kBlowupBandGap = 10;  // black between the picture and the card's top line

[[nodiscard]] inline std::size_t card_line_count(double h) { return card_lines(h).size(); }

// The picture's height in a frame `frame_height` tall: everything above the band (the top of the card's first line, less the gap). 0 when the card does not fit.
[[nodiscard]] inline uint32_t picture_height(uint32_t frame_height, double h) {
    const std::size_t lines = card_line_count(h);
    const std::size_t band = kBlowupBottomMargin + std::size_t{kBlowupLinePitch} * (lines == 0u ? 0u : lines - 1u) + kBlowupTextHeight + kBlowupBandGap;
    return band < frame_height ? static_cast<uint32_t>(frame_height - band) : 0u;
}

// A picture drawn `n` times as wide and tall, averaged down n x n to its size (supersampling: smooth edges on the thin strands). RGBA8; empty when the picture is not a multiple of n.
[[nodiscard]] inline std::vector<uint8_t> box_downsample(std::span<const uint8_t> picture, uint32_t width, uint32_t height, uint32_t n) {
    if (n == 0u || width % n != 0u || height % n != 0u || picture.size() != std::size_t{width} * height * 4u) return {};
    const uint32_t w = width / n, h = height / n;
    std::vector<uint8_t> out(std::size_t{w} * h * 4u);
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            for (uint32_t c = 0; c < 4u; ++c) {
                uint32_t sum = 0;
                for (uint32_t dy = 0; dy < n; ++dy) {
                    for (uint32_t dx = 0; dx < n; ++dx) sum += picture[((std::size_t{y} * n + dy) * width + (std::size_t{x} * n + dx)) * 4u + c];
                }
                out[(std::size_t{y} * w + x) * 4u + c] = static_cast<uint8_t>((sum + n * n / 2u) / (n * n));
            }
        }
    }
    return out;
}

// The picture's rows on top of an opaque black band, `frame_height` rows in all; empty when the picture is not width x picture_height RGBA8 or the frame is shorter than the picture.
[[nodiscard]] inline std::vector<uint8_t> compose_frame(std::span<const uint8_t> picture, uint32_t width, uint32_t picture_rows, uint32_t frame_height) {
    if (frame_height < picture_rows || picture.size() != std::size_t{width} * picture_rows * 4u) return {};
    std::vector<uint8_t> frame(std::size_t{width} * frame_height * 4u, 0u);
    std::copy(picture.begin(), picture.end(), frame.begin());
    for (std::size_t i = picture.size() + 3u; i < frame.size(); i += 4u) frame[i] = 255u;
    return frame;
}

// THE READOUT'S PANEL (O186): the readout sits over the picture, so a dark translucent panel goes behind it and it reads on any frame. The rectangle is in frame pixels (x0, y0 inclusive; x1, y1 exclusive); the
// recorder's readout rows are at x = 40 and y = 30 (the title row), 92, 134 and 176 (recorder.cpp write_ass: 30 + 62 + 42 (row - 1)), 30 pt text about 10.5 px a character.
struct PixelRect {
    uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};
inline constexpr PixelRect kBlowupReadoutPanel{16, 12, 780, 224};
inline constexpr float kBlowupPanelKeep = 0.35f;  // the share of the picture's light that stays under the panel

// Multiplies the RGB of the pixels inside `rect` (clipped to the frame) by `keep` in [0, 1], rounding to nearest; the alpha is untouched. False, and the frame unchanged, when the frame is not
// width x height RGBA8 or keep is outside [0, 1].
[[nodiscard]] inline bool dim_rect(std::vector<uint8_t>& frame, uint32_t width, uint32_t height, const PixelRect& rect, float keep) {
    if (frame.size() != std::size_t{width} * height * 4u || !(keep >= 0.0f && keep <= 1.0f)) return false;
    const uint32_t x1 = std::min(rect.x1, width), y1 = std::min(rect.y1, height);
    for (uint32_t y = rect.y0; y < y1; ++y) {
        for (uint32_t x = rect.x0; x < x1; ++x) {
            uint8_t* pixel = &frame[(std::size_t{y} * width + x) * 4u];
            for (int c = 0; c < 3; ++c) pixel[c] = static_cast<uint8_t>(std::lround(static_cast<float>(pixel[c]) * keep));
        }
    }
    return true;
}

}  // namespace flow_movie
