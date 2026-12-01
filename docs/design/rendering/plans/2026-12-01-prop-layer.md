# The prop layer (design note, Rendering realm, 2026-12-01, for the lead and Test/Docs)

Status: the lead's decisions of 2026-12-01 are in (5.1 hidden = absent, with a test that the cached static shadow map is rebuilt or bypassed for a frame that masks a static caster; 5.2 the mask applies to render(), the GL draw and pick_at only, with a test that render_camera_frame and the sensor paths see every item). 5.3 is open. Source: the lead's order of 2026-11-30 (PROP LAYER, d8-10) and Test/Docs' stub bars PL1-PL8 (kat-bars/bars-1-3-draft.md section 2b). Core already did the file side: `PropDesc::layer` (builder.hpp:246, 0 = unset, 1..31), `SdfProgram::node_layers` (sdf.hpp:209), schema v5, in no hash. What is missing is on the render side.

## 1. What changes

- `DrawItem::layer`, `std::optional<uint8_t>`, unset by default: unset = always drawn, always pickable, every frame as before (PL1). The rule and the refusal words are `layer_gate.hpp`'s (`layer_drawn`, `layer_refusal`), H4's.
- `render()` refuses a layer of 0 or 32+ by name, `statics[i].layer: ...` / `dynamics[i].layer: ...`, before any pixel, drawn or hidden, on the CPU and on GL (PL2).
- The draw gate: an item draws iff `layer_drawn(item.layer, options.layer_mask)`. CPU: `draw_mesh_item` callers (opaque statics, dynamics, the see-through pass), the CSG-marched subtree through its draw item, and the wireframe and sensor modes (a hidden item is absent from depth, normals and segmentation as well). GL: a per-instance layer in the instance buffers (like `uPlanar`) and `uLayerMask`, tested in the vertex stage (a hidden instance collapses to nothing), in the main pass, the shadow passes and the depth/normal modes.
- `RayScene` copies each item's layer; `Ray` gets `layer_mask` (default all bits); `trace` skips an item whose layer the mask hides; `pick_at` passes its `layer_mask` through (PL5, PL6). `render_camera_frame` takes no mask and sees everything (sensors are ground truth; see 5.2).
- `scene_from_world` copies `PropDesc::layer` (0 -> unset, n -> n) to the prop's draw item, and a layered CSG subtree's node layer (`node_layers`) to the subtree's draw item (PL7). A material's `pattern` (`MaterialDesc::pattern`, world file v5) is NOT copied yet: scene_from_world builds each `render::Material` from `base_color` and `shading` only (scene.cpp:208), so a world file's pattern never reaches the renderer. It is copied here too (kind, colour_a, colour_b, scale_m, contrast, seed, axis; the kinds map checker, stripes, asphalt, grass), and a test pins that a world material with a pattern gives the pattern on the render material and a material without one gives none (PL9, new).

## 2. Hidden means absent

A masked item draws nothing: no colour, no depth, no shadow, no pick. That is what makes "the frame equals the frame of a scene built without it, pixel for pixel" (PL3) and "you pick what you see" true. The price: the cached static shadow map (`RenderScene::static_shadow`, built from every static caster) cannot be used on a frame whose mask hides a static caster; that frame rebuilds the map without the hidden items (a cost only when something is hidden, and only for layered statics). Dynamics' shadow maps are built per frame already.

## 3. Order of work

1. RED (CPU): DrawItem::layer + render() refusals + draw gate + pick, one test file `test_render_item_layer.cpp` (PL1-PL3, PL5, PL6) and the scene_from_world copy test (PL7); GREEN CPU.
2. RED (GL, gpu class, `--gpu-alone`): PL4, the same two cases against the CPU frame inside the existing parity band, and the same refusals; GREEN GL.
3. Gates: the changed suites in debug, every render golden unchanged (PL1), `-L gpu` whole, BitPortability, gcc on the changed .cpp.
Sizing (re-done from the code, accepted by the lead 12-01): CPU gate and the shadow rule 1.7 d, RayScene and pick 0.7 d, GL 1.2 d (the per-frame batch skip plus a masked static shadow map uploaded to the working texture, and the gpu-class test), `scene_from_world` copies with the pattern copy (PL9) 1.0 d, gates 0.7 d: about 5.1 d. The shadow rule is one `build_static_shadow_map(scene, size, layer_mask)` per frame that hides a layered static caster (same size, same light fit from `scene.bounds`); the cached map is never touched. `static_shadow_build_count()` is the test observable (PL3c).

## 4. What it does not do

No layer on a body's dynamic item from a sim (a host sets `DrawItem::layer` itself through `update_dynamics`'s pose label path if it wants; the first user is World-mode helpers, which are sprites and polylines, already layered). No layer table (KAT's P1c numbers decide the presets; PL8 is the presets step).

## 5. Decisions and asks

5.1 (shadows) DECIDED 12-01: a hidden item casts no shadow (section 2), at the price of a shadow-map rebuild (or a bypass of the cache) on a frame that hides a layered static; pinned by a test.
5.2 (sensors) DECIDED 12-01: the mask applies to render(), GL draw and pick_at only; `render_camera_frame` and every sensor path see every item; pinned by a test.
5.3 (dynamics) DECIDED 12-01 (Test/Docs PL10): `DrawItem::layer` on dynamics is honoured by the gate like statics; `BodyPose::layer` is NOT built (YAGNI). `update_dynamics` rebuilds `scene.dynamics` each tick, so a host that wants a hidden body sets the layer after the update; if a user needs it later it is one bar (the layer survives the per-tick rebuild).
