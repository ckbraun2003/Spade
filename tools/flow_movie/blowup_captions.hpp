// The blow-up illustration's per-frame captions (O186): the readout at the top left, the card at the bottom, in the recorder's own caption rows (recorder.hpp: rows count down from the top from 0,
// and up from the bottom from -1). The recorder burns them with libass in WrapStyle 2, which does not wrap, so the card is wrapped here, at word boundaries, to a stated width in characters.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "blowup_card.hpp"
#include "recorder.hpp"

namespace flow_movie {

inline constexpr std::size_t kBlowupCaptionWidth = 110;  // characters a line (Segoe UI 30 at 1920 wide, 40 px margins)

[[nodiscard]] inline std::vector<std::string> wrap_words(std::string_view, std::size_t) { return {}; }
[[nodiscard]] inline std::vector<Caption> frame_captions(double, const BlowupReadout&, std::size_t = kBlowupCaptionWidth) { return {}; }

}  // namespace flow_movie
