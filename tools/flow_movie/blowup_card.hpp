// The blow-up illustration's on-screen text (O186): the card, from Physics' record (docs/design/physics/records/2026-11-23-blowup-scaling-illustration.md), and each frame's readout lines.
// The card is the record's "What it is" paragraph and its "How to cite it" quotation TOGETHER, verbatim (markdown emphasis and code marks dropped: they are not words), and, whenever h is above
// 0.01, the record's stretch label. Never "What it is" alone. A test reads the record and pins this text against it.
//
// STUB (RED): nothing here is written yet.
#pragma once

#include <string>
#include <vector>

#include "blowup_frames.hpp"

namespace flow_movie {

[[nodiscard]] inline std::string blowup_card(double) { return {}; }

// The frame's readout, one line each: tau and s, the peak swirl speed, the core's half-height over radius. All from the library's functions at the frame's tau.
[[nodiscard]] inline std::vector<std::string> readout_lines(const BlowupReadout&) { return {}; }

}  // namespace flow_movie
