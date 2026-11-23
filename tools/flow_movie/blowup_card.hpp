// The blow-up illustration's on-screen text (O186): the card, from Physics' record (docs/design/physics/records/2026-11-23-blowup-scaling-illustration.md), and each frame's readout lines.
// The card is the record's "What it is" paragraph and its "How to cite it" quotation TOGETHER, verbatim (markdown emphasis and code marks dropped: they are not words), and, whenever h is above
// 0.01, the record's stretch label. Never "What it is" alone. A test reads the record and pins this text against it.
#pragma once

#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#include "blowup_frames.hpp"

namespace flow_movie {

// Copied from the record by a script (not by hand) and pinned against it by FlowMovieBlowupCard.*: change the record and that test fails until this is regenerated.
inline constexpr std::string_view kBlowupWhatItIs = R"BLOWUP(A picture of the swirl in OpenAI's reported finite-time blow-up construction for the forced, incompressible Navier-Stokes equations ("Finite time blowup for Navier-Stokes", 2026), drawn from the paper's own similarity structure at h = 0.005 with no vertical exaggeration, so the core barely lengthens (half-height / radius 0.73 to 0.76 from tau = 0.1 to 1e-4). The paper's claim is OpenAI's and is not independently verified here; this library does not check it, and a picture of the construction is not evidence for it.)BLOWUP";
inline constexpr std::string_view kBlowupHowToCiteIt = R"BLOWUP(A scaling illustration of OpenAI's reported blow-up construction (not independently verified): the leading field only, no pulses, h = 0.005 (the construction's bound is h < 0.01). Colour is the angular velocity u_theta / r of the leading field (the paper's F, its Section 7.1), orange faster and teal slower; the paths are streamlines of each frame's instant, not particle paths. Unlike the paper's page figure, no path comes in from the outer skirts (the exterior is pure swirl) and the stand-in core has no axial flow on the axis.)BLOWUP";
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
