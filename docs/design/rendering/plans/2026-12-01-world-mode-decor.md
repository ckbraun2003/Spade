# World-mode decor: the XYZ compass and the selection box (design note, Rendering realm, 2026-12-01, for the lead and Test/Docs)

Status: DRAFT, for Test/Docs' bars before any RED. Source: the scene-builder spec, BLD-308 (`selection_box`), BLD-403 (`compass_grid`), and the Interface decision of 11-30: both come out as screen-pixel segments in the convention of `gizmo_lines` (`sandbox/editor_gizmo.hpp`: `GizmoLine{a, b, axis, hot}`, the view's pixels, +y down), drawn by the editor's own ImGui path. Rendering writes pure functions; the editor draws what they return. The HUD-element form for KAT's editor stays an offer (0.5 d, only if KAT wants it).

## 1. What it is

One header, `engine/render/view_decor.hpp`, pure, display-free, libm-free (`+ - * /` and `sqrt`; the pinhole needs `tan(fov/2)`, which the engine already has as `tan32`, as `pick.cpp` uses it).

- `project_to_view(camera, p, width, height)` -> optional pixel: the inverse of `ray_from_screen`/`pick_at`, the formula `editor_gizmo.hpp::project` has today (none behind the camera). It is the one projection both decor functions use.
- `compass_lines(camera, width, height, style)` -> `Compass{ std::array<DecorLine, 3> axes; std::array<glm::vec2, 3> label_at; }`. The compass shows the camera's ROTATION only: each world axis rotated into the camera frame (`conjugate(orientation) * e`), drawn from a fixed anchor (a corner of the view, `margin_px` in from the left and bottom) with length `length_px * (the axis' on-screen share)`; the position never matters. An axis pointing at or away from the camera collapses to a dot, so its label stays and its line is length 0 (drawn as a dot by the host). `label_at` is where the host puts the letter X, Y or Z, just past the tip. Defaults: anchor 48 px in, arm 32 px, scaled by `ui_scale` (the H3 rule).
- `selection_box_lines(camera, width, height, box)` -> up to 12 `DecorLine`: the box's 12 edges through `project_to_view`, each CLIPPED to the near plane (an edge that crosses it is cut where it does, not dropped, so a big box around the camera still shows) and to nothing else (the host clips to the view). `box` is `ViewBox{ centre, half, orientation }`: the AABB of a group's members, or a single asset's local box under its pose. Degenerate (any half <= 0, non-finite) is refused by name.
- `DecorLine{ glm::vec2 a, b; int axis; }` with `axis` 0 to 2 for x, y, z and 3 for neutral (the box), the same numbering `axis_colour` takes.

## 2. What it does not do

No colours, thickness or glyphs (the host's: the box and compass colours are `ui::axis_colour`). No picking of the box. No silhouette outline (RS15, out of scope). No change to the gizmo: it keeps its own `project` until the one-gizmo move (spec item 12) puts both on `project_to_view`.

## 3. The grid at distance (BLD-403, "weirdly pixelated")

EXISTS: the infinite analytic ground grid. This slice re-checks it at stills before touching it: a fixed camera at 3, 30 and 300 m over the ground at a grazing and a steep pitch, and a 2-frame pair for shimmer (a sub-pixel camera shift). If the grid's lines alias, the fix is a coverage term by the line's screen-space derivative (the same fwidth the CPU raster already has as pixel footprint), pinned by a still and a shift-difference bar. If it already holds, the note says so and nothing changes. Measured first, then decided.

RESULT (2026-12-01): it aliased (dotted lines and moire rings; mean error against a 4 x 4 supersample up to 5.9 levels, up to 12.7% of pixels off by 16 or more, shimmer up to 4.5 levels, on the CPU and on GL alike), so the fix went in: one footprint-aware coverage function on all three paths. The pixel's footprint comes from the differential of the ray-plane hit, d hit = t (d ray - ray (n . d ray) / (n . ray)), taken along each line family; each family is the tent profile box-filtered over that footprint (its exact area function), fading into the mean coverage once the footprint reaches the spacing; the two families combine as a + b - a b. After: mean error 0.1 to 0.8, shimmer at most 0.9, grid-aliased pixels off by 16 or more at most 0.1% (the 8 x 8 reference). Tests: `RenderGridAa` (WG0 the ratchet on the old numbers, WG1-WG3 the thresholds, byte-equal renders) and `GpuGridAa` (WG5, GL agrees with the CPU within the existing band on the three worst views). The Vulkan kernel carries the same text, compiled once with slangc, untested until it is built.

## 4. Bars asked of Test/Docs

(a) `project_to_view` equals `pick_at`'s ray for 20 seeded pixels (a round trip to 1e-3 px) and refuses behind. (b) Compass: identity camera gives X right, Y up, Z toward the viewer (a dot); the lines depend only on `orientation`, not `position`; a 90 degree yaw moves X to the viewer and Z across; `ui_scale` scales anchor and arm; labels sit past the tips. (c) Selection box: an axis-aligned box in view gives 12 edges whose corners equal the projected corners; a box behind the camera gives none; a box straddling the near plane gives its crossing edges clipped exactly on the near plane; the same inputs give the same bytes (a seeded hash like CH9); a degenerate box is refused by name. (d) The grid: the still and shift-difference bars of section 3, set after the measurement.

Cost: compass 0.5 d, selection box 0.5 d, grid re-check 0.5 d, with the bars' wait; inside the lead's 2 to 3 d for World mode.
