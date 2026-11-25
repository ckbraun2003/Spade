// The blow-up illustration's tubes and colours (O186).
//  * THE SURFACES are q_hat tubes at 0.5, 0.25 and 0.1 of EACH FRAME'S OWN peak, so the picture is the self-similar shape at every frame and the core is always the subject. (A far-field sheet at a level
//    fixed in the paper's units was tried and withdrawn: it sat at Q of about 2e-5 against the core's 1918, where the finite-difference Q is not accurate, and the real exterior leaves the zoomed window.)
//    Because the surfaces are scaled to each frame, their shape alone does not show the growth: the readout's numbers and the colour do.
//  * THE COLOUR. The vorticity map is FIXED for the whole film (so a colour means the same in every frame): its top is the LAST frame's peak vorticity, so no surface is clamped. (Rendered both ways,
//    with the top at 0.6 of that peak, which clamps the last frames' cores, and at 1.0, the last frames read alike; 1.0 needs no caveat on screen.) The early frames, whose vorticity is thousands of
//    times lower on this linear map, are the dark end.
#pragma once

#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "blowup_frames.hpp"
#include "core/flow_volume.hpp"
#include "core/fp16.hpp"
#include "render/flow_render.hpp"
#include "render/transfer_function.hpp"
#include "web_masters.hpp"

namespace flow_movie {

inline constexpr double kBlowupColourTopFraction = 1.0;
inline constexpr double kBlowupLowestTubeFraction = 0.1;  // the ladder's lowest tube, as a fraction of the frame's own peak q_hat

struct BlowupLook {
    float vorticity_top = 0.0f;  // the colour map's top, in the volume's stored (value_scale) units, the same for every frame
};

// The film's look, from the film alone (a chunk asks the same question and gets the same answer). The film must be usable (refusal() == "").
[[nodiscard]] inline BlowupLook film_look(const BlowupFilm& film) {
    BlowupLook look;
    if (film.clock.frames == 0u) return look;
    const BlowupReadout last = readout(film, film.clock.frames - 1u);
    look.vorticity_top = static_cast<float>(kBlowupColourTopFraction * last.peak_vorticity * film.value_scale);
    return look;
}

// The frame's ladder, highest level first: q_hat tubes at 0.5, 0.25 and 0.1 of the volume's own peak, each coloured by the vorticity on the film's fixed map. Empty when the volume has no Q above
// zero or the look has no colour range.
[[nodiscard]] inline std::vector<spade::render::IsoSurface> blowup_isos(const spade::FlowVolume& volume, const BlowupLook& look) {
    const double q_peak = static_cast<double>(volume.header.channel_max[spade::kFlowQHat]);
    if (!(std::isfinite(q_peak) && q_peak > 0.0) || !(look.vorticity_top > 0.0f)) return {};
    spade::render::TransferFunction colours;
    colours.quantity = spade::render::FlowQuantity::vorticity;
    colours.colours = spade::render::ColourMapId::blue_magenta;
    colours.auto_range = false;
    colours.range_min = 0.0f;
    colours.range_max = look.vorticity_top;
    const double fractions[3] = {0.5, 0.25, kBlowupLowestTubeFraction};
    const float opacity[3] = {0.95f, 0.6f, 0.3f};
    std::vector<spade::render::IsoSurface> isos;
    for (int i = 0; i < 3; ++i) {
        spade::render::IsoSurface iso;
        iso.quantity = spade::render::FlowQuantity::q_hat;
        iso.value = static_cast<float>(fractions[i] * q_peak);
        iso.opacity = opacity[i];
        iso.colour_by = colours;
        isos.push_back(std::move(iso));
    }
    return isos;
}

// True when a cell on one of the volume's six faces holds q_hat at or above `level`: the shape runs past the sampled box, and a picture of it would be cut at the box's face.
[[nodiscard]] inline bool touches_box_face(const spade::FlowVolume& volume, double level) {
    const spade::FlowVolumeHeader& h = volume.header;
    const auto above = [&](uint32_t i, uint32_t j, uint32_t k) {
        return static_cast<double>(spade::fp16::to_f32(spade::flow_half(volume, spade::flow_cell_index(h, i, j, k), spade::kFlowQHat))) >= level;
    };
    for (uint32_t k = 0; k < h.nz; ++k) {
        for (uint32_t j = 0; j < h.ny; ++j) {
            for (uint32_t i = 0; i < h.nx; ++i) {
                const bool face = i == 0 || j == 0 || k == 0 || i + 1 == h.nx || j + 1 == h.ny || k + 1 == h.nz;
                if (face && above(i, j, k)) return true;
            }
        }
    }
    return false;
}

// The largest distance from the box's centre, along any axis, of a cell holding q_hat at or above `level` (cell centres, world metres); 0 when none does.
[[nodiscard]] inline double tube_half_extent(const spade::FlowVolume& volume, double level) {
    const spade::FlowVolumeHeader& h = volume.header;
    const double cell = static_cast<double>(h.cell);
    const double cx = static_cast<double>(h.origin.x) + 0.5 * cell * h.nx;
    const double cy = static_cast<double>(h.origin.y) + 0.5 * cell * h.ny;
    const double cz = static_cast<double>(h.origin.z) + 0.5 * cell * h.nz;
    double reach = 0.0;
    for (uint32_t k = 0; k < h.nz; ++k) {
        for (uint32_t j = 0; j < h.ny; ++j) {
            for (uint32_t i = 0; i < h.nx; ++i) {
                const double q = static_cast<double>(spade::fp16::to_f32(spade::flow_half(volume, spade::flow_cell_index(h, i, j, k), spade::kFlowQHat)));
                if (!(q >= level)) continue;
                const double dx = std::fabs(static_cast<double>(h.origin.x) + (i + 0.5) * cell - cx);
                const double dy = std::fabs(static_cast<double>(h.origin.y) + (j + 0.5) * cell - cy);
                const double dz = std::fabs(static_cast<double>(h.origin.z) + (k + 0.5) * cell - cz);
                reach = std::max({reach, dx, dy, dz});
            }
        }
    }
    return reach;
}

// The radius of the sphere the camera fits: the first frame's lowest tube's reach (the largest of the film, since the partial zoom shrinks the shape after it) probed at 64 cells, with a slack of
// 10%, never more than the box's half-width; 0 when the first frame has no tube.
[[nodiscard]] inline double view_radius(const BlowupFilm& film) {
    BlowupFilm probe = film;
    probe.cells = 64u;
    const auto volume = sample_frame(probe, 0u);
    if (!volume) return 0.0;
    const double q_peak = static_cast<double>(volume->header.channel_max[spade::kFlowQHat]);
    if (!(std::isfinite(q_peak) && q_peak > 0.0)) return 0.0;
    const double reach = tube_half_extent(*volume, kBlowupLowestTubeFraction * q_peak);
    const double half = 0.5 * static_cast<double>(volume->header.cell) * static_cast<double>(volume->header.nx);
    return std::min(1.1 * reach, half);
}

// The camera distance at which the sampled box's bounding sphere (radius `half`) sits inside the picture with kBlowupCameraMargin clear on every side (web::fit_distance's margin is a FRACTION of the
// frame; the tool had passed 1.15, which put the camera too close and cut the picture's edge).
inline constexpr float kBlowupCameraMargin = 0.08f;
[[nodiscard]] inline float blowup_camera_distance(float half, float fov_y_radians, float aspect) { return web::fit_distance(half, fov_y_radians, aspect, kBlowupCameraMargin); }

}  // namespace flow_movie
