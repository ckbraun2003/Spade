# H3: the minimap on the HUD draw list (design note, Rendering realm, 2026-11-25, for the lead)

Status: APPROVED by the lead 2026-11-25 (clip alone; no clip on world sprites, no rounded corners, no option (b); the 16384 px bound). RED within a day of approval, GREEN CPU and GL the day after (the 11-28 date holds for this note).

Source: KAT's P1c design note (KAT `.agents/design/2026-11-23-p1c-design-note.md`, read in place): section 1 (a minimap is a per-scene widget showing every drone, the focused one marked; six identity colours only on an 8 px dot or a marker), section 5 item 3 ("MINIMAP, one of: (a) 2D primitives inside a screen rect, with a world-to-rect transform KAT supplies (bounds, north-up or heading-up), for drone markers, gate lines and the focus ring (smallest ask), or (b) an inset top-down view of the world into a corner rect (richer, heavier)"), item 2 (a per-camera-slot mask, so the inset and the main view do not mix). The P1c answer (decisions 2026-11-24T00:50Z, "H3 minimap 2D rect") chose (a).

## 1. What KAT can already do with H1, on master (so what is missing)

H1 (`engine/render/hud.hpp`, `sprites.hpp`) gives a `HudElement`: one of six anchors plus an offset in logical px (times `RenderOptions::ui_scale`), a layer 0 to 31, a slot mask, and 1 to 16 `SpriteShape`s whose coordinates are px offsets from that point. The shape kinds are circle, rect, rrect (rounded rectangle), line, polygon (3 to 64 points), arc and glyphs (H2 text); each has a fill and a stroke, `aa` or a hard edge, and the ends of a line or arc are square, flat or round. Elements draw after the scene, in list order, on both renderers, through the same machinery.

A minimap in (a) is therefore ALREADY drawable by KAT with no Spade change:

- The element IS the rect's local frame: shape coordinates are px from the element's origin (the anchor point plus the offset), so KAT does not redo the anchor maths. For a top-right inset the offset is negative, as the H1 tests do for the bottom-right.
- Background and frame: an `rrect` with a fill and a hairline stroke. Drone markers: 8 px `circle`s in the identity colour, or a `polygon` chevron for heading. Gate lines: `line`s. The focus ring: an `arc` of 360 degrees or a stroked `circle`. Labels: `glyphs` (H2).
- The world-to-rect transform, north-up or heading-up, is an affine map KAT computes (bounds, scale, a rotation by the focused drone's heading). It needs KAT's own knowledge (its world bounds, which way is up, which drones exist), and a Spade function for it would encode KAT's conventions.
- The inset and the main view stay apart with the layer and the slot mask (H1): the minimap elements get their own layer, and the camera slot that renders the main view omits it.
- A scene can hold up to 4096 elements and an element 16 shapes. A minimap with a frame, a north mark, two drones with rings and a few gate lines fits in one element; a bigger one is several elements with the same anchor and offset. Spade does not raise the 16: splitting is free for KAT and keeps one bound on cost.

## 2. What is NOT possible for KAT today: clipping to the rect

Everything H1 draws is clipped to the frame only. In a minimap three things cross the rect's edge: a gate line whose far end is outside the map's bounds, a drone marker near the edge (a disc of 8 px or its ring), and a heading chevron or label. KAT can clip a LINE itself (a segment against a rectangle is a few lines of arithmetic) and can drop a marker whose centre is well outside; but it cannot clip a circle, a ring, an arc with round caps, an anti-aliased stroke or a glyph run to a rectangle with primitives: the cut of a circle is not a circle. The result would be markers spilling over the rect's frame onto the main view (or being dropped as soon as their centre leaves, so they pop). A per-element clip is the one thing Spade can do far better than KAT: it is a pixel box intersect inside the rasteriser, no new geometry.

That is all of H3 that the smallest ask needs. I recommend nothing more.

## 3. API: one optional field

`HudElement::clip`, `std::optional<HudClip>`; `HudClip { float x, y, w, h; }`, logical px from the element's origin (x right, y down), times `ui_scale`, like the offset and the shapes. Unset (the default): clipped to the frame only, byte for byte as H1 draws today.

Rule: every shape of the element is drawn only where the pixel's centre is inside `[x, x + w) x [y, y + h)` (the box in frame px is the origin plus the box times `ui_scale`), and inside the frame. Inside the box, pixels are exactly the unclipped element's (the clip never changes what a covered pixel looks like: anti-aliased coverage stops at the box edge, it is not re-computed). It applies to every shape kind, glyph runs included. One box intersect per element, no allocation, no libm.

Implementation (design level): `draw_sprite_shapes` and `sprite_pixel_box` take an optional pixel box and intersect it with the frame box they already compute; `draw_hud` (CPU) and the HUD tile path (GL: tiles are rasterised by the same function) pass it. Nothing in the GL shader or the buffers changes. World sprites do not get a clip (YAGNI: nothing asks).

Refusals, by name, before any pixel is written, the same text on both renderers, hidden elements too (a mask changes what draws, never what is accepted): `hud[i].clip: x, y, w and h must be finite`; `hud[i].clip: w and h must be above 0` (an empty clip would silently draw nothing: a widget KAT wants gone leaves its elements out); `hud[i].clip: larger than 16384 px`.

## 4. What I leave to KAT, and why

- The world-to-rect transform (bounds, scale, north-up or heading-up rotation), the marker and gate geometry, identity colours, the focus ring and the choice of widgets: KAT's knowledge, a handful of lines each, and Spade stays general (nothing here knows a host's names).
- Rounded corners on the clip. The clip is a rectangle; KAT draws its frame (`rrect` hairline) over the edge, which hides the square corner. If it ever matters, a corner radius on the clip is a later, separate step.
- Option (b), a top-down inset view of the world: not recommended now. A second camera looking down is already one more `render` call with its own slot and layer mask; what is missing is rendering into a sub-rectangle of the target. That is a bigger feature (viewport, second pass, GL target handling) with no ask from KAT beyond "richer"; do it only if KAT wants a real picture rather than markers.

## 5. Tests (RED first)

CPU `tests/test_render_hud_h3.cpp` (the frame is H1's: 33 x 33), then GL parity in `tests/test_gpu_gl_renderer.cpp`:

1. An element with a clip draws only inside the box: every lit pixel is inside it, and every pixel inside is byte-equal to the same element drawn without a clip (the clip changes nothing it covers).
2. Each shape kind crossing the box (circle, rect, rrect, line, polygon, arc, glyphs) is cut at the box and equal inside.
3. A clip that holds none of the shapes draws nothing (the frame equals the frame without the element).
4. The clip scales with `ui_scale` (the box, the offset and the shapes together), and works from a right or bottom anchor with a negative offset.
5. An unset clip is byte-for-byte the H1 frame (cost guard: no change to any existing H1 frame).
6. Refusals by name: w or h zero or negative, a NaN or infinite field, a box over 16384 px; a hidden element (layer masked) with a bad clip is still refused; no pixel written.
7. Two clipped elements, one per slot, with the layer mask: the inset and the main view do not mix (H1's rule, with a clip).
8. GL parity: a minimap-like element (an `rrect` frame, three discs and rings, two gate lines, one running past the edge) with a clip, CPU against GL inside the existing HUD band (one level), and byte-equal to the unclipped element inside the box on each renderer.

Gates as for H4: gcc on every changed `.cpp`, the changed suites in debug too, the whole `-L gpu` for the GL part, BitPortability and M1B for engine/render, a tests/CMakeLists.txt entry named in the READY.

## 6. Dates and order

Note: 2026-11-25. RED (the eight tests, stubs): the day after approval. GREEN, CPU then GL: the day after that. Depends on H1 and H2 (both on master or accepted). Independent of H4 and Core's v5, and it touches `hud.hpp`, `sprites.{hpp,cpp}` and `raster_cpu.cpp` (H4 touched `sprites.hpp` and `raster_cpu.cpp` too: a trial merge decides the order; neither depends on the other).
