// The blow-up illustration's per-frame captions (O186): the readout at the top left, the card at the bottom, in the recorder's own caption rows (recorder.hpp: rows count down from the top from 0,
// and up from the bottom from -1). The recorder burns them with libass in WrapStyle 2, which does not wrap, so the card is wrapped here, at word boundaries, to a stated width in characters.
#pragma once

#include <algorithm>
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

// The card's lines: each paragraph of the card wrapped to the caption width.
[[nodiscard]] inline std::vector<std::string> card_lines(double h, std::size_t width = kBlowupCaptionWidth) {
    std::vector<std::string> lines;
    const std::string card = blowup_card(h);
    for (std::size_t at = 0; at <= card.size();) {
        const std::size_t nl = card.find('\n', at);
        const std::string paragraph = card.substr(at, nl == std::string::npos ? std::string::npos : nl - at);
        for (std::string& line : wrap_words(paragraph, width)) lines.push_back(std::move(line));
        if (nl == std::string::npos) break;
        at = nl + 1;
    }
    return lines;
}

// The frame's captions: the readout lines at rows 0, 1, 2 from the top (the first, with tau, a title row), and the card at the bottom, each paragraph wrapped to `width`, its last line on row -1.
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

// THE LAYOUT (O186, Oversight): both card paragraphs stay on screen on every frame and never cover the picture. The card is laid out in a BAND at the bottom of the frame, on black; the picture is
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

// The picture's rows on top of an opaque black band, `frame_height` rows in all; empty when the picture is not width x picture_height RGBA8 or the frame is shorter than the picture.
[[nodiscard]] inline std::vector<uint8_t> compose_frame(std::span<const uint8_t> picture, uint32_t width, uint32_t picture_rows, uint32_t frame_height) {
    if (frame_height < picture_rows || picture.size() != std::size_t{width} * picture_rows * 4u) return {};
    std::vector<uint8_t> frame(std::size_t{width} * frame_height * 4u, 0u);
    std::copy(picture.begin(), picture.end(), frame.begin());
    for (std::size_t i = picture.size() + 3u; i < frame.size(); i += 4u) frame[i] = 255u;
    return frame;
}

}  // namespace flow_movie
