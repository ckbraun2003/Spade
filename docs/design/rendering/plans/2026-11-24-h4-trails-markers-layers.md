# H4: world-anchored trails and markers, and the layer gate (design note, Rendering realm, 2026-11-24, for the lead)

Status: APPROVED by the lead 2026-11-24 (trail builder deferred as YAGNI; the layer on both polylines and sprites; one rule). IMPLEMENTED and MERGED 2026-11-25 (master 58d9f0a1): RED 5a73b1d0 (CPU) and 94b9b22a (GL), GREEN ba9eeb9b; see "As built" at the end.

## What is already there (so what H4 really adds)

Read against master and KAT's adapter (host.cpp kathost_x_polylines_*, 7428-7583; the owner table in docs/dev/simhost-spade.md:877-881):

- **Spade already draws world-anchored polylines with per-point colour AND alpha**: `render::FlowPolyline` (flow_lines.hpp:148): `points`, `colours` (one per point), `alphas` (optional, one per point), `width_px` (0 = the scene's style, else 0.5 to 64), `shading`, `cap`, `depth_test`, `aa`, `slots`. Both rasters draw it (the CPU line and capsule path, the GL line path). `RenderScene::flow_polylines` is the list.
- **Spade already draws world-anchored markers**: `render::WorldSprite` (sprites.hpp:53): an `anchor` in world metres, 1 to 16 `shapes`, `slots`, `cull_outside_view`, `visible_if` (a span gate). `sprite_kit.hpp` has KAT's drone disc, marks and spawn reticle.
- **KAT already does the layering itself**: its adapter holds 16 host-side groups (`polylineLayers[0..15]`, each a replace-whole `_set` plus a `_show` flag), and at render it concatenates the VISIBLE groups in number order into `scene.flow_polylines` (host.cpp:6286-6301). Spade sees only the concatenation; the group is the host's, not Spade's.
- `RenderOptions::layer_mask` exists on rendering/hud-draw-list (target.hpp:221, default all ones, bit 0 = the ground grid, H1): today it gates HUD elements and the grid only.

So the new thing H4 must give is NOT a trail or marker primitive (both exist). It is: (1) a Spade-side **layer id** on polylines and sprites, gated by `layer_mask`, so one switch can hide a class of world objects of all kinds (lines, markers, and, with Core's v5, props and SDF subtrees); and (2) optionally a small **trail builder** for the history-to-polyline conversion every host writes by hand. (2) is YAGNI until a host asks; I recommend deferring it and saying so here.

## API (smallest that serves KAT's gates, trails and arrows)

- `FlowPolyline::layer` and `WorldSprite::layer`: `std::optional<uint8_t> layer;` (unset = always drawn, whatever the mask; a set value 1 to 31 is drawn iff bit `layer` of `RenderOptions::layer_mask` is set). The same rule and the same type as Core's v5 `PropDesc::layer` and `sdf.node_layers` (0 there means none; here "unset" is `nullopt`, so an explicit 0 can be refused instead of read as unset).
- Nothing else changes: `slots`, `width_px`, alphas, `depth_test`, shading stay. An item draws iff its slot bit AND its layer rule pass.
- Hosts (KAT) keep their own 16 groups. Their `_set` / `_show` / concatenation stays as it is. The only addition on KAT's side is a tag per group (a Spade layer id, or none) copied onto each line when it concatenates. That is a KAT change and optional.

## Refusals, by name, before any pixel is written (both renderers, the same text)

- `flow_polylines[i].layer: 0 is the ground grid's; use 1 to 31 or leave it unset`; `flow_polylines[i].layer: 32 is above 31`. Same for `sprites[i].layer`.
- Hidden items are STILL validated (a bad polyline cannot hide behind a clear mask bit and surface later).
- Existing budgets are unchanged and count hidden items too (kMaxSprites 65,536 a scene; the polylines' own caps): a mask changes what draws, never what is accepted. This keeps "mask off" and "mask on" the same contract.
- No new storage, no new allocation, no libm: one bit test per polyline and per sprite.

## Tests (RED first)

1. A layered polyline with its bit clear gives the frame BYTE-FOR-BYTE equal to the same scene without it (CPU, then GL), and with the bit set equal to an unlayered one.
2. Unset always draws: mask 0 draws an unset polyline and sprite; the ground grid hidden (bit 0 clear) does not hide an unset item.
3. Layer 0 and 32 refused by name for polylines and sprites; a hidden bad one is still refused.
4. Slots AND layer: a polyline for slot 1 with its layer clear draws in neither; with the layer set draws only in slot 1.
5. A sprite likewise (the GL overlay path and the CPU sprite path).
6. GL parity: the same layered scene, mask half set, CPU frame vs GL frame inside the existing line/sprite bands (no new band).
7. Cost guard: a scene of 10,000 layered polylines with every bit set renders in the same frame as unlayered ones (equal bytes).

## What KAT's 16 adapter layers map to

They stay HOST DRAW GROUPS (storage unit, `_set` replacement unit, visibility flag, concatenation order). They do NOT become Spade layer ids one for one: 16 groups of one kind (the web_film trails 10 to 13) must be hideable together by one user switch ("Trails"), and a group of gate LINES (editor 5; web_film 6 to 9) must hide together with the SOLID gates, which are SDF nodes and carry a Spade layer id from `sdf.node_layers`. So the Spade layer ids are semantic classes shared by every kind of object, defined by KAT's table (for example 1 gates, 2 trails, 3 arrows) and owned by KAT; Spade owns only the rule and the 1 to 31 range. The host maps group to class when it concatenates: one tag per group. Hiding "Gates" is then one `layer_mask` bit for the lines, the markers and the solids at once.

## Dates

- RED (the seven tests, stubs): 2026-11-27. GREEN CPU and GL: 2026-11-29 (lines first, as Kat ordered). Interleaved with O168's GL RED (11-28 at the latest per the plan) and pre-empted by the FPV pass and the blow-up render as agreed.
- Depends on H1 (rendering/hud-draw-list, accepted, batch 53) for `layer_mask`; independent of Core's v5, but the three layered things (props, SDF nodes, polylines and sprites) should merge together or in this order: H1, v5 props, H4.
- After H4: SDF layers (RED 12-02, GREEN 12-04, design approved); the prop layer follow-up after v5.

## Decisions (the lead, 2026-11-24)

1. The trail builder is deferred (YAGNI): KAT builds its trails host-side.
2. The layer goes on both kinds, polylines and sprites: one rule.

## As built (2026-11-25)

The design was built as written; nothing in the API changed. What the note left open:

- One rule, one header: `engine/render/layer_gate.hpp` (`layer_drawn(layer, mask)`, `layer_refusal(layer)`); no allocation, no libm, one bit test an item.
- Refusals, the same words from both renderers, before any pixel and for hidden items too: `flow_polylines[i].layer: 0 is the ground grid's; use 1 to 31 or leave it unset`, `... 32 is above 31; use 1 to 31 or leave it unset`, and `sprites[i].layer: ...` (`validate_flow_polyline_layers` in both renderers' validation; `validate_sprite`). A polyline's layer is checked after the vertex budget and before its other fields.
- The CPU gates the styled lines, the one-pixel lines and the sprites; GL gates its two line paths. GL's sprites need no code of their own: its sprite tiles come from `rasterize_sprite_tiles`, which uses the same gated `for_each_projected_sprite`.
- Tests: `tests/test_render_layers_h4.cpp` (suite RenderLayersH4: the design's tests 1 to 5 and 7; the tests turn world overlays off, because the ground grid draws on this camera's horizon row and would cover a line at height 0) and `GpuGlRenderer.TheLayerMaskGatesWorldPolylinesAndSpritesOnGlAsOnTheCpu` (test 6: each renderer's masked frame is its frame without the hidden items, byte for byte; GL against the CPU inside the band the same scene without the items has, no new band).
- Gates: the whole `-L gpu` 481 of 481; the changed suites in debug and release; gcc-13 on every changed `.cpp`.
- Still open from this note: the prop layer (a mesh draw item's layer, with the world file's `props[N].layer`) and the SDF node layers, then the optional trail builder (deferred as YAGNI) and KAT's per-group tag.
