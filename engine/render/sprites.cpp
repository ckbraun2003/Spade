#include "render/sprites.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>

#include "core/fp32_math.hpp"
#include "render/layer_gate.hpp"

namespace spade::render {
namespace {

using Code = spade::Code;

[[nodiscard]] Result<void> refuse(const std::string& what) {
    return std::unexpected(Error{Code::invalid_argument, what});
}

[[nodiscard]] bool finite(float v) noexcept { return std::isfinite(v); }

}  // namespace

Result<void> validate_sprite(const WorldSprite& sprite) {
    if (const std::string why = layer_refusal(sprite.layer); !why.empty()) return refuse("layer: " + why);  // H4: the context after "sprites[i]."
    if (!std::isfinite(sprite.anchor.x) || !std::isfinite(sprite.anchor.y) || !std::isfinite(sprite.anchor.z)) {
        return refuse("anchor is not finite");
    }
    if (!finite(sprite.visible_half_m) || sprite.visible_half_m < 0.0f || !finite(sprite.visible_max_span_px) || sprite.visible_max_span_px < 0.0f) {
        return refuse("visible_half_m and visible_max_span_px must be finite and >= 0");
    }
    if (sprite.visible_max_span_px > 0.0f && !(sprite.visible_half_m > 0.0f)) {
        return refuse("visible_max_span_px is set but visible_half_m is not > 0");
    }
    if (sprite.shapes.empty() || sprite.shapes.size() > kMaxSpriteShapes) {
        return refuse("shapes: " + std::to_string(sprite.shapes.size()) + " shapes; a sprite has 1 to " + std::to_string(kMaxSpriteShapes));
    }
    for (size_t j = 0; j < sprite.shapes.size(); ++j) {
        const SpriteShape& s = sprite.shapes[j];
        const std::string at = "shapes[" + std::to_string(j) + "]: ";
        if (!finite(s.x0) || !finite(s.y0) || !finite(s.x1) || !finite(s.y1) || !finite(s.r) || !finite(s.start_deg) || !finite(s.span_deg) ||
            !finite(s.stroke_px)) {
            return refuse(at + "a value is not finite");
        }
        const bool line_like = s.kind == SpriteShapeKind::line || s.kind == SpriteShapeKind::arc;
        if (!s.fill && !s.stroke) return refuse(at + "needs a fill or a stroke");
        if (line_like && !s.stroke) return refuse(at + "a line or an arc needs a stroke");
        if (line_like && s.fill) return refuse(at + "a line or an arc has no fill; give it a stroke");
        if (s.stroke && !(s.stroke_px > 0.0f)) return refuse(at + "stroke_px must be > 0 when there is a stroke");
        switch (s.kind) {
            case SpriteShapeKind::circle:
            case SpriteShapeKind::arc:
                if (s.r < 0.0f) return refuse(at + "r must be >= 0");
                break;
            case SpriteShapeKind::rrect:
                if (s.x1 < 0.0f || s.y1 < 0.0f) return refuse(at + "a rrect's width and height (x1, y1) must be >= 0");
                if (s.r < 0.0f) return refuse(at + "a rrect's corner radius r must be >= 0");
                break;
            case SpriteShapeKind::rect:
                if (s.x1 < 0.0f || s.y1 < 0.0f) return refuse(at + "a rect's width and height (x1, y1) must be >= 0");
                break;
            case SpriteShapeKind::polygon:
                if (s.points.size() < 3u || s.points.size() > kMaxSpritePolygonPoints) {
                    return refuse(at + "polygon has " + std::to_string(s.points.size()) + " points; a polygon has 3 to " +
                                  std::to_string(kMaxSpritePolygonPoints));
                }
                for (const glm::vec2& p : s.points) {
                    if (!finite(p.x) || !finite(p.y)) return refuse(at + "a polygon point is not finite");
                }
                break;
            case SpriteShapeKind::glyphs: {
                if (!s.fill) return refuse(at + "a glyph run needs a fill: its colour");
                if (!s.run) return refuse(at + "a glyphs shape needs a run");
                const GlyphRun& run = *s.run;
                if (!run.font) return refuse(at + "the glyph run has no font");
                const HudFont& font = *run.font;
                if (font.atlas_w == 0u || font.atlas_h == 0u || font.atlas.size() != static_cast<size_t>(font.atlas_w) * font.atlas_h) {
                    return refuse(at + "the font's atlas is not atlas_w x atlas_h coverage bytes");
                }
                if (run.quads.size() > kMaxGlyphsPerRun) {
                    return refuse(at + "glyph run has " + std::to_string(run.quads.size()) + " glyphs; a run has up to " + std::to_string(kMaxGlyphsPerRun));
                }
                for (size_t k = 0; k < run.quads.size(); ++k) {
                    const GlyphQuad& q = run.quads[k];
                    const std::string qat = at + "glyph " + std::to_string(k) + ": ";
                    if (!finite(q.x) || !finite(q.y) || !finite(q.w) || !finite(q.h) || q.w < 0.0f || q.h < 0.0f) {
                        return refuse(qat + "a value is not finite, or a size is negative");
                    }
                    if (static_cast<uint64_t>(q.ax) + q.aw > font.atlas_w || static_cast<uint64_t>(q.ay) + q.ah > font.atlas_h) {
                        return refuse(qat + "its rectangle lies outside the font's atlas");
                    }
                }
                break;
            }
            case SpriteShapeKind::line:
                break;
        }
    }
    return {};
}

Result<void> validate_sprite_budget(std::span<const WorldSprite> sprites) {
    if (sprites.size() > kMaxSprites) {
        return refuse("sprites: " + std::to_string(sprites.size()) + " sprites exceed the " + std::to_string(kMaxSprites) +
                      " one scene draws; draw fewer");
    }
    for (size_t i = 0; i < sprites.size(); ++i) {
        if (Result<void> valid = validate_sprite(sprites[i]); !valid) {
            return refuse("sprites[" + std::to_string(i) + "]." + valid.error().context);
        }
    }
    return {};
}

}  // namespace spade::render

// ---------------------------------------------------------------------------
// The reference rasteriser. Everything is in frame pixels relative to the anchor, y down, scaled by ui_scale. A shape is two regions, its fill and its stroke.
// A HARD edge (aa = false) covers a pixel iff its centre is inside the region. An anti-aliased edge is ANALYTIC (Option A, the lead's cost order): the
// coverage of a pixel is clamp(0.5 - sd), sd the signed distance from the pixel's centre to the region's edge (negative inside), one evaluation a pixel
// instead of 16 samples. The 4 x 4 sampled rasteriser it replaced is kept, as draw_sprite_shapes_sampled, as the reference the tests hold it to.
// ---------------------------------------------------------------------------
namespace spade::render {
namespace {

struct P2 {
    float x, y;
};

[[nodiscard]] float len(P2 v) noexcept { return std::sqrt(v.x * v.x + v.y * v.y); }
[[nodiscard]] float cross(P2 a, P2 b) noexcept { return a.x * b.y - a.y * b.x; }
[[nodiscard]] float dot(P2 a, P2 b) noexcept { return a.x * b.x + a.y * b.y; }
[[nodiscard]] float absf(float v) noexcept { return v < 0.0f ? -v : v; }
constexpr float kFar = 1.0e30f;  // a distance to "nowhere": outside, by a lot

[[nodiscard]] float dist_to_segment(P2 p, P2 a, P2 b) noexcept {
    const P2 ab{b.x - a.x, b.y - a.y};
    const float l2 = dot(ab, ab);
    float t = l2 > 0.0f ? dot(P2{p.x - a.x, p.y - a.y}, ab) / l2 : 0.0f;
    t = std::min(1.0f, std::max(0.0f, t));
    return len(P2{p.x - (a.x + ab.x * t), p.y - (a.y + ab.y * t)});
}

// The signed distance to an axis-aligned box of half extents (hx, hy) about the origin; q is the point relative to the box's centre.
[[nodiscard]] float box_sd(P2 q, float hx, float hy) noexcept {
    const float dx = absf(q.x) - hx, dy = absf(q.y) - hy;
    const float ox = dx > 0.0f ? dx : 0.0f, oy = dy > 0.0f ? dy : 0.0f;
    return std::sqrt(ox * ox + oy * oy) + std::min(std::max(dx, dy), 0.0f);
}

// One shape, scaled: the coverage tests (hard edge and the sampled reference), the signed distances (the analytic edge) and a bounding box (relative to the
// anchor) that holds every pixel either can touch. No heap: a polygon's points are a fixed array (at most kMaxSpritePolygonPoints).
struct ScaledShape {
    const SpriteShape* src = nullptr;
    float hw = 0.0f;  // half the stroke, scaled
    float x0 = 0, y0 = 0, x1 = 0, y1 = 0, r = 0;
    float bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
    std::array<P2, kMaxSpritePolygonPoints> poly;
    size_t npoly = 0;
    P2 dir0{1, 0}, dir1{1, 0};  // arc: unit vectors (y up) at the start and the end of the sweep
    bool full = true;
    float span = 360.0f;

    // The signed distance (negative inside) from p to a rounded rectangle: corner (x0, y0), size (x1, y1), corner radius r clamped to half the shorter side. The band a stroke of half-width hw
    // makes round it is |sd| <= hw: offsetting a rounded rectangle by hw is a rounded rectangle of radius r + hw.
    [[nodiscard]] float rrect_sd(P2 p) const noexcept {
        const float hx = 0.5f * x1, hy = 0.5f * y1;
        const float rad = std::min(r, std::min(hx, hy));
        return box_sd(P2{p.x - (x0 + hx), p.y - (y0 + hy)}, hx - rad, hy - rad) - rad;
    }

    [[nodiscard]] bool in_fill(P2 p) const noexcept {
        switch (src->kind) {
            case SpriteShapeKind::circle: {
                const float dx = p.x - x0, dy = p.y - y0;
                return dx * dx + dy * dy <= r * r;
            }
            case SpriteShapeKind::rrect:
                return rrect_sd(p) <= 0.0f;
            case SpriteShapeKind::rect:
                return p.x >= x0 && p.x <= x0 + x1 && p.y >= y0 && p.y <= y0 + y1;
            case SpriteShapeKind::polygon: {
                bool in = false;
                for (size_t i = 0, j = npoly - 1u; i < npoly; j = i++) {
                    const P2 a = poly[i], b = poly[j];
                    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) in = !in;
                }
                return in;
            }
            default:
                return false;
        }
    }

    [[nodiscard]] bool in_sweep(P2 q) const noexcept {  // q is y up, from the arc's centre
        if (full) return true;
        if (span <= 180.0f) return cross(dir0, q) >= 0.0f && cross(q, dir1) >= 0.0f;
        return !(cross(dir1, q) >= 0.0f && cross(q, dir0) >= 0.0f);
    }

    [[nodiscard]] bool in_stroke(P2 p) const noexcept {
        switch (src->kind) {
            case SpriteShapeKind::circle: {
                const float d = len(P2{p.x - x0, p.y - y0});
                return absf(d - r) <= hw;
            }
            case SpriteShapeKind::rrect:
                return absf(rrect_sd(p)) <= hw;
            case SpriteShapeKind::rect: {
                const bool outer = p.x >= x0 - hw && p.x <= x0 + x1 + hw && p.y >= y0 - hw && p.y <= y0 + y1 + hw;
                const bool inner = x1 > 2.0f * hw && y1 > 2.0f * hw && p.x > x0 + hw && p.x < x0 + x1 - hw && p.y > y0 + hw && p.y < y0 + y1 - hw;
                return outer && !inner;
            }
            case SpriteShapeKind::polygon: {
                for (size_t i = 0, j = npoly - 1u; i < npoly; j = i++) {
                    if (dist_to_segment(p, poly[j], poly[i]) <= hw) return true;
                }
                return false;
            }
            case SpriteShapeKind::glyphs:  // drawn by draw_glyph_run, not per pixel
                return false;
            case SpriteShapeKind::line: {
                const P2 a{x0, y0}, b{x1, y1};
                const P2 ab{b.x - a.x, b.y - a.y};
                const float l = len(ab);
                if (src->cap == SpriteCap::round) return dist_to_segment(p, a, b) <= hw;
                if (!(l > 1.0e-6f)) {  // a point: a square cap is a square, a flat one nothing
                    return src->cap == SpriteCap::square && absf(p.x - a.x) <= hw && absf(p.y - a.y) <= hw;
                }
                const P2 u{ab.x / l, ab.y / l};
                const P2 d{p.x - a.x, p.y - a.y};
                const float along = dot(d, u), perp = absf(cross(u, d));
                const float lo = src->cap == SpriteCap::square ? -hw : 0.0f, hi = src->cap == SpriteCap::square ? l + hw : l;
                return along >= lo && along <= hi && perp <= hw;
            }
            case SpriteShapeKind::arc: {
                const P2 q{p.x - x0, -(p.y - y0)};
                const float d = len(q);
                if (absf(d - r) <= hw && in_sweep(q)) return true;
                if (src->cap == SpriteCap::flat || full) return false;
                const P2 e0{dir0.x * r, dir0.y * r}, e1{dir1.x * r, dir1.y * r};
                if (src->cap == SpriteCap::round) {
                    return len(P2{q.x - e0.x, q.y - e0.y}) <= hw || len(P2{q.x - e1.x, q.y - e1.y}) <= hw;
                }
                const P2 out0{dir0.y, -dir0.x}, out1{-dir1.y, dir1.x};  // away from the sweep, along the tangent
                const auto cap_box = [&](P2 e, P2 out, P2 radial) {
                    const P2 w{q.x - e.x, q.y - e.y};
                    const float along = dot(w, out), side = absf(dot(w, radial));
                    return along >= 0.0f && along <= hw && side <= hw;
                };
                return cap_box(e0, out0, dir0) || cap_box(e1, out1, dir1);
            }
        }
        return false;
    }

    // The signed distance (negative inside) from p to the fill region.
    [[nodiscard]] float sd_fill(P2 p) const noexcept {
        switch (src->kind) {
            case SpriteShapeKind::circle:
                return len(P2{p.x - x0, p.y - y0}) - r;
            case SpriteShapeKind::rrect:
                return rrect_sd(p);
            case SpriteShapeKind::rect:
                return box_sd(P2{p.x - (x0 + 0.5f * x1), p.y - (y0 + 0.5f * y1)}, 0.5f * x1, 0.5f * y1);
            case SpriteShapeKind::polygon: {
                float d = kFar;
                for (size_t i = 0, j = npoly - 1u; i < npoly; j = i++) d = std::min(d, dist_to_segment(p, poly[j], poly[i]));
                return in_fill(p) ? -d : d;
            }
            default:
                return kFar;
        }
    }

    // The signed distance (negative inside) from p to the stroke region.
    [[nodiscard]] float sd_stroke(P2 p) const noexcept {
        switch (src->kind) {
            case SpriteShapeKind::circle:
                return absf(len(P2{p.x - x0, p.y - y0}) - r) - hw;
            case SpriteShapeKind::rrect:
                return absf(rrect_sd(p)) - hw;
            case SpriteShapeKind::rect: {
                const P2 q{p.x - (x0 + 0.5f * x1), p.y - (y0 + 0.5f * y1)};
                const float hx = 0.5f * x1, hy = 0.5f * y1;
                const float outer = box_sd(q, hx + hw, hy + hw);
                if (hx > hw && hy > hw) return std::max(outer, -box_sd(q, hx - hw, hy - hw));  // the band between the two boxes
                return outer;
            }
            case SpriteShapeKind::polygon: {
                float d = kFar;
                for (size_t i = 0, j = npoly - 1u; i < npoly; j = i++) d = std::min(d, dist_to_segment(p, poly[j], poly[i]));
                return d - hw;
            }
            case SpriteShapeKind::glyphs:  // drawn by draw_glyph_run, not per pixel
                return kFar;
            case SpriteShapeKind::line: {
                const P2 a{x0, y0}, b{x1, y1};
                const P2 ab{b.x - a.x, b.y - a.y};
                const float l = len(ab);
                if (src->cap == SpriteCap::round) return dist_to_segment(p, a, b) - hw;
                const bool square = src->cap == SpriteCap::square;
                if (!(l > 1.0e-6f)) return square ? box_sd(P2{p.x - a.x, p.y - a.y}, hw, hw) : kFar;
                const P2 u{ab.x / l, ab.y / l};
                const P2 d{p.x - a.x, p.y - a.y};
                return box_sd(P2{dot(d, u) - 0.5f * l, cross(u, d)}, 0.5f * l + (square ? hw : 0.0f), hw);
            }
            case SpriteShapeKind::arc: {
                const P2 q{p.x - x0, -(p.y - y0)};
                const float band = absf(len(q) - r) - hw;
                float wedge = -kFar;
                if (!full) wedge = span <= 180.0f ? std::max(-cross(dir0, q), -cross(q, dir1)) : std::min(cross(dir1, q), cross(q, dir0));
                const float main = std::max(band, wedge);
                if (full || src->cap == SpriteCap::flat) return main;
                const P2 e0{dir0.x * r, dir0.y * r}, e1{dir1.x * r, dir1.y * r};
                if (src->cap == SpriteCap::round) {
                    return std::min(main, std::min(len(P2{q.x - e0.x, q.y - e0.y}), len(P2{q.x - e1.x, q.y - e1.y})) - hw);
                }
                const P2 out0{dir0.y, -dir0.x}, out1{-dir1.y, dir1.x};
                const auto cap_box = [&](P2 e, P2 out, P2 radial) {
                    const P2 w{q.x - e.x, q.y - e.y};
                    return box_sd(P2{dot(w, out) - 0.5f * hw, dot(w, radial)}, 0.5f * hw, hw);
                };
                return std::min(main, std::min(cap_box(e0, out0, dir0), cap_box(e1, out1, dir1)));
            }
        }
        return kFar;
    }
};

void scale_shape(const SpriteShape& sh, float s, ScaledShape& o) {
    o.src = &sh;
    o.hw = sh.stroke ? 0.5f * sh.stroke_px * s : 0.0f;
    o.x0 = sh.x0 * s;
    o.y0 = sh.y0 * s;
    o.x1 = sh.x1 * s;
    o.y1 = sh.y1 * s;
    o.r = sh.r * s;
    const float pad = o.hw * 1.5f + 1.0f;  // an edge's ramp reaches half a pixel out; a square cap's corner is hw * sqrt(2) out
    switch (sh.kind) {
        case SpriteShapeKind::circle:
        case SpriteShapeKind::arc:
            o.bx0 = o.x0 - o.r - pad, o.bx1 = o.x0 + o.r + pad, o.by0 = o.y0 - o.r - pad, o.by1 = o.y0 + o.r + pad;
            break;
        case SpriteShapeKind::rrect:  // a rounded rect lies inside its rect
        case SpriteShapeKind::rect:
            o.bx0 = o.x0 - pad, o.bx1 = o.x0 + o.x1 + pad, o.by0 = o.y0 - pad, o.by1 = o.y0 + o.y1 + pad;
            break;
        case SpriteShapeKind::glyphs: {
            // The quads' bounds; an empty run has an empty box (an inverted one: nothing to touch).
            o.bx0 = o.by0 = 1.0e30f;
            o.bx1 = o.by1 = -1.0e30f;
            if (sh.run) {
                for (const GlyphQuad& q : sh.run->quads) {
                    o.bx0 = std::min(o.bx0, o.x0 + q.x * s - pad), o.bx1 = std::max(o.bx1, o.x0 + (q.x + q.w) * s + pad);
                    o.by0 = std::min(o.by0, o.y0 + q.y * s - pad), o.by1 = std::max(o.by1, o.y0 + (q.y + q.h) * s + pad);
                }
            }
            if (!(o.bx0 <= o.bx1) || !(o.by0 <= o.by1)) o.bx0 = o.by0 = 1.0f, o.bx1 = o.by1 = -1.0f;
            break;
        }
        case SpriteShapeKind::line:
            o.bx0 = std::min(o.x0, o.x1) - pad, o.bx1 = std::max(o.x0, o.x1) + pad;
            o.by0 = std::min(o.y0, o.y1) - pad, o.by1 = std::max(o.y0, o.y1) + pad;
            break;
        case SpriteShapeKind::polygon: {
            o.bx0 = o.by0 = 1.0e30f;
            o.bx1 = o.by1 = -1.0e30f;
            o.npoly = std::min(sh.points.size(), kMaxSpritePolygonPoints);
            for (size_t i = 0; i < o.npoly; ++i) {
                const glm::vec2& p = sh.points[i];
                o.poly[i] = P2{p.x * s, p.y * s};
                o.bx0 = std::min(o.bx0, p.x * s - pad), o.bx1 = std::max(o.bx1, p.x * s + pad);
                o.by0 = std::min(o.by0, p.y * s - pad), o.by1 = std::max(o.by1, p.y * s + pad);
            }
            break;
        }
    }
    if (sh.kind == SpriteShapeKind::arc) {
        constexpr float kRad = 0.017453292f;
        float a0 = sh.start_deg, sp = sh.span_deg;
        if (sp < 0.0f) {
            a0 += sp;
            sp = -sp;
        }
        o.span = sp;
        o.full = sp >= 360.0f;
        o.dir0 = P2{spade::math::cos32(a0 * kRad), spade::math::sin32(a0 * kRad)};
        o.dir1 = P2{spade::math::cos32((a0 + sp) * kRad), spade::math::sin32((a0 + sp) * kRad)};
    }
}

void blend_overlay(uint8_t* px, SpriteColour c, float cov) {  // px is R, G, B, A, premultiplied
    const float a = cov * static_cast<float>(c.a) / 255.0f;
    if (!(a > 0.0f)) return;
    const auto mix = [&](uint8_t behind, float src) {
        const float v = src * a + static_cast<float>(behind) * (1.0f - a);
        return static_cast<uint8_t>(std::min(255.0f, std::max(0.0f, v + 0.5f)));
    };
    px[0] = mix(px[0], static_cast<float>(c.r));
    px[1] = mix(px[1], static_cast<float>(c.g));
    px[2] = mix(px[2], static_cast<float>(c.b));
    px[3] = mix(px[3], 255.0f);
}

void blend(uint8_t* px, SpriteColour c, float cov) {  // px is B, G, R, X
    const float a = cov * static_cast<float>(c.a) / 255.0f;
    if (!(a > 0.0f)) return;
    const auto mix = [&](uint8_t behind, uint8_t src) {
        const float v = static_cast<float>(behind) * (1.0f - a) + static_cast<float>(src) * a;
        return static_cast<uint8_t>(std::min(255.0f, std::max(0.0f, v + 0.5f)));
    };
    px[0] = mix(px[0], c.b);
    px[1] = mix(px[1], c.g);
    px[2] = mix(px[2], c.r);
}

struct PixelBox {
    int xa, xb, ya, yb;  // inclusive pixel ranges, already clipped to the frame
};

// H3: the box is also cut to `clip` ([x0, x1) x [y0, y1)) when there is one; an empty result has xb < xa or yb < ya.
[[nodiscard]] PixelBox shape_box(const ScaledShape& sc, double anchor_x, double anchor_y, uint32_t width, uint32_t height, const SpriteRect* clip = nullptr) {
    PixelBox b{std::max(0, static_cast<int>(std::floor(anchor_x + static_cast<double>(sc.bx0)))),
               std::min(static_cast<int>(width) - 1, static_cast<int>(std::ceil(anchor_x + static_cast<double>(sc.bx1)))),
               std::max(0, static_cast<int>(std::floor(anchor_y + static_cast<double>(sc.by0)))),
               std::min(static_cast<int>(height) - 1, static_cast<int>(std::ceil(anchor_y + static_cast<double>(sc.by1))))};
    if (clip != nullptr) {
        b.xa = std::max(b.xa, clip->x0), b.xb = std::min(b.xb, clip->x1 - 1);
        b.ya = std::max(b.ya, clip->y0), b.yb = std::min(b.yb, clip->y1 - 1);
    }
    return b;
}

void put(std::span<uint8_t> pixels, uint32_t width, int x, int y, SpriteColour colour, float cov, SpriteTarget target) {
    uint8_t* px = &pixels[(static_cast<size_t>(y) * width + static_cast<size_t>(x)) * 4u];
    if (target == SpriteTarget::overlay_rgba) {
        blend_overlay(px, colour, cov);
    } else {
        blend(px, colour, cov);
    }
}

// H2: a glyph run. Each quad's destination rectangle is snapped to whole device pixels (left = round(anchor + origin + quad.x x ui_scale), likewise the right, top and bottom) and filled from the
// atlas: an exact copy of the coverage when the device rectangle is the atlas rectangle's size (a font baked at the size it is drawn at), bilinear otherwise (texels outside the glyph's own rectangle
// count as no coverage, so an edge fades and a neighbour's glyph never bleeds in). Coverage x the run's colour, source-over, as every other shape.
void draw_glyph_run(std::span<uint8_t> pixels, uint32_t width, uint32_t height, double anchor_x, double anchor_y, float ui_scale, const SpriteShape& sh, SpriteTarget target,
                    const SpriteRect* clip = nullptr) {
    if (!sh.run || !sh.run->font || !sh.fill) return;
    const HudFont& font = *sh.run->font;
    const auto snap = [](double v) { return static_cast<int>(std::floor(v + 0.5)); };
    for (const GlyphQuad& q : sh.run->quads) {
        const int left = snap(anchor_x + static_cast<double>((sh.x0 + q.x) * ui_scale));
        const int top = snap(anchor_y + static_cast<double>((sh.y0 + q.y) * ui_scale));
        const int right = snap(anchor_x + static_cast<double>((sh.x0 + q.x + q.w) * ui_scale));
        const int bottom = snap(anchor_y + static_cast<double>((sh.y0 + q.y + q.h) * ui_scale));
        const int dw = right - left, dh = bottom - top;
        if (dw <= 0 || dh <= 0 || q.aw == 0u || q.ah == 0u) continue;
        const bool exact = static_cast<uint32_t>(dw) == q.aw && static_cast<uint32_t>(dh) == q.ah;
        const auto texel = [&](int tx, int ty) -> float {
            if (tx < 0 || ty < 0 || tx >= static_cast<int>(q.aw) || ty >= static_cast<int>(q.ah)) return 0.0f;
            return static_cast<float>(font.atlas[static_cast<size_t>(q.ay + static_cast<uint32_t>(ty)) * font.atlas_w + q.ax + static_cast<uint32_t>(tx)]) / 255.0f;
        };
        const int x_lo = std::max(left, clip != nullptr ? std::max(clip->x0, 0) : 0), x_hi = std::min(right, clip != nullptr ? std::min(clip->x1, static_cast<int>(width)) : static_cast<int>(width));
        const int y_lo = std::max(top, clip != nullptr ? std::max(clip->y0, 0) : 0), y_hi = std::min(bottom, clip != nullptr ? std::min(clip->y1, static_cast<int>(height)) : static_cast<int>(height));
        for (int y = y_lo; y < y_hi; ++y) {
            for (int x = x_lo; x < x_hi; ++x) {
                float cov;
                if (exact) {
                    cov = texel(x - left, y - top);
                } else {
                    const float fu = (static_cast<float>(x - left) + 0.5f) * static_cast<float>(q.aw) / static_cast<float>(dw) - 0.5f;
                    const float fv = (static_cast<float>(y - top) + 0.5f) * static_cast<float>(q.ah) / static_cast<float>(dh) - 0.5f;
                    const int ix = static_cast<int>(std::floor(fu)), iy = static_cast<int>(std::floor(fv));
                    const float tx = fu - static_cast<float>(ix), ty = fv - static_cast<float>(iy);
                    cov = (texel(ix, iy) * (1.0f - tx) + texel(ix + 1, iy) * tx) * (1.0f - ty) + (texel(ix, iy + 1) * (1.0f - tx) + texel(ix + 1, iy + 1) * tx) * ty;
                }
                if (cov > 0.0f) put(pixels, width, x, y, *sh.fill, cov, target);
            }
        }
    }
}

}  // namespace

bool sprite_pixel_box(std::span<const SpriteShape> shapes, double anchor_x, double anchor_y, float ui_scale, uint32_t width, uint32_t height,
                      SpriteRect& out, const SpriteRect* clip) {
    int x0 = 1 << 30, y0 = 1 << 30, x1 = -(1 << 30), y1 = -(1 << 30);
    ScaledShape sc;
    for (const SpriteShape& sh : shapes) {
        scale_shape(sh, ui_scale, sc);
        const PixelBox b = shape_box(sc, anchor_x, anchor_y, width, height, clip);
        if (b.xb < b.xa || b.yb < b.ya) continue;
        x0 = std::min(x0, b.xa), y0 = std::min(y0, b.ya), x1 = std::max(x1, b.xb + 1), y1 = std::max(y1, b.yb + 1);
    }
    if (x1 <= x0 || y1 <= y0) return false;
    out = SpriteRect{x0, y0, x1, y1};
    return true;
}

void draw_sprite_shapes(std::span<uint8_t> pixels, uint32_t width, uint32_t height, double anchor_x, double anchor_y, float ui_scale,
                        std::span<const SpriteShape> shapes, SpriteTarget target, const SpriteRect* clip) {
    ScaledShape sc;
    for (const SpriteShape& sh : shapes) {
        if (sh.kind == SpriteShapeKind::glyphs) {
            draw_glyph_run(pixels, width, height, anchor_x, anchor_y, ui_scale, sh, target, clip);
            continue;
        }
        scale_shape(sh, ui_scale, sc);
        const PixelBox b = shape_box(sc, anchor_x, anchor_y, width, height, clip);
        for (int pass = 0; pass < 2; ++pass) {  // the fill, then the stroke over it
            const std::optional<SpriteColour>& colour = pass == 0 ? sh.fill : sh.stroke;
            if (!colour) continue;
            for (int y = b.ya; y <= b.yb; ++y) {
                const float fy = static_cast<float>(static_cast<double>(y) + 0.5 - anchor_y);
                for (int x = b.xa; x <= b.xb; ++x) {
                    const P2 p{static_cast<float>(static_cast<double>(x) + 0.5 - anchor_x), fy};
                    float cov;
                    if (sh.aa) {
                        const float sd = pass == 0 ? sc.sd_fill(p) : sc.sd_stroke(p);
                        cov = std::min(1.0f, std::max(0.0f, 0.5f - sd));
                    } else {
                        cov = (pass == 0 ? sc.in_fill(p) : sc.in_stroke(p)) ? 1.0f : 0.0f;
                    }
                    if (cov > 0.0f) put(pixels, width, x, y, *colour, cov, target);
                }
            }
        }
    }
}

// The 4 x 4 sampled rasteriser the analytic edge replaced (the shipped S3 before Option A), kept as the reference the tests hold the analytic edge to. A hard
// edge is the same in both.
void draw_sprite_shapes_sampled(std::span<uint8_t> pixels, uint32_t width, uint32_t height, double anchor_x, double anchor_y, float ui_scale,
                                std::span<const SpriteShape> shapes, SpriteTarget target) {
    ScaledShape sc;
    for (const SpriteShape& sh : shapes) {
        if (sh.kind == SpriteShapeKind::glyphs) {
            draw_glyph_run(pixels, width, height, anchor_x, anchor_y, ui_scale, sh, target);
            continue;
        }
        scale_shape(sh, ui_scale, sc);
        const PixelBox b = shape_box(sc, anchor_x, anchor_y, width, height);
        const int n = sh.aa ? 4 : 1;
        for (int pass = 0; pass < 2; ++pass) {
            const std::optional<SpriteColour>& colour = pass == 0 ? sh.fill : sh.stroke;
            if (!colour) continue;
            for (int y = b.ya; y <= b.yb; ++y) {
                for (int x = b.xa; x <= b.xb; ++x) {
                    int hit = 0;
                    for (int j = 0; j < n; ++j) {
                        for (int i = 0; i < n; ++i) {
                            const P2 p{static_cast<float>(static_cast<double>(x) + (static_cast<double>(i) + 0.5) / n - anchor_x),
                                       static_cast<float>(static_cast<double>(y) + (static_cast<double>(j) + 0.5) / n - anchor_y)};
                            hit += (pass == 0 ? sc.in_fill(p) : sc.in_stroke(p)) ? 1 : 0;
                        }
                    }
                    if (hit > 0) put(pixels, width, x, y, *colour, static_cast<float>(hit) / static_cast<float>(n * n), target);
                }
            }
        }
    }
}

}  // namespace spade::render
