# Realistic materials: ground pattern, PBR-lite, carbon weave (design note, Rendering realm, 2026-12-01, for the lead, Test/Docs and Core)

Status: DRAFT for the lead's sizing and Test/Docs' bars before any RED. Source: Cameron's ruling of 2026-11-30 via Oversight ("Realistic materials" = ground pattern + PBR-lite + carbon weave; `RS6` amended for PBR-lite ONLY, in `00-decisions.md`; image textures and normal maps NOT approved). The site films need it (pressure O158, ducted vs bare O159, X500 remake O170).

## 1. What exists

Shading is Lambert: `shade_vertex_color(material, lighting, n)` runs ONCE PER VERTEX in the CPU raster (Gouraud), once per ground pixel, once per marched hit, and in the GL vertex stage; a shadow attenuates the sun term only. Procedural patterns (O168) multiply the albedo per pixel on meshes (`pattern_albedo`, CPU and GL). The analytic ground does NOT take its material's pattern (it is a flat colour plus the grid). A specular lobe needs the view direction and a per-pixel normal, so PBR-lite cannot ride on the per-vertex colour.

## 2. The model (PBR-lite: nothing past this is built)

A material may carry `pbr {metallic 0..1, roughness 0.04..1}`; absent = today's Lambert, byte for byte (every golden, every sensor frame, every existing scene). With it, per pixel, for the one sun and the sky:
- diffuse = base * (1 - metallic) * (sun N.L + ambient), as today;
- F0 = mix(0.04, base, metallic); GGX D with alpha = roughness^2; the Kelemen visibility 1 / (4 (L.H)^2); Schlick Fresnel: the sun's specular = sun * D * Vis * F * N.L (a shadow attenuates it, like the sun term);
- the sky reflection: the sky gradient (`sky_gradient_color`) along reflect(-V, N), mixed toward the ambient colour by roughness^2, times a roughness-damped Schlick Fresnel on N.V (the "metal looks like the sky" term);
- unlit and emissive materials ignore `pbr`. No point lights, no IBL probes, no clear coat, no anisotropy, no subsurface, no normal maps, no image textures, no post-processing. The haze (`SR-17a`) and the grid act after, as now.
One function in `render/scene.hpp` (`shade_pixel_pbr`), the same expression in the GL fragment shader and in the ray-marcher's hit shading, on the same inputs (position, unit normal, eye). The CPU raster interpolates the normal and the world position per pixel for a `pbr` material (the pattern hook already recovers the world point); a non-`pbr` material keeps the Gouraud fill untouched.

## 3. Slices and sizes (days, Rendering)

A. Ground pattern, 1.5 to 2: the analytic ground takes its material's pattern on the CPU and GL (and the Vulkan kernel's text, unbuilt). The ground material is already a `Material`; no format change. Bar: a patterned ground matches its tessellated twin's colours at the seam; unpatterned stays byte-equal.
B. PBR-lite on the CPU raster, 2.5 to 3: `Material::pbr`, `shade_pixel_pbr`, the per-pixel fill for opted-in materials, the analytic ground and the marcher. Bars: energy (the white-furnace bound: reflected <= incident for any metallic/roughness), D normalised (a numeric integral of D cos over the hemisphere = 1), the lobe peaks where H = N, metallic 1 has no diffuse, roughness 1 is nearly Lambert plus a wide sheen, view-dependence (the same surface from two eyes differs), a shadowed pixel loses its sun specular and keeps the sky reflection, determinism, non-`pbr` frames byte-equal.
C. GL parity, 1.5: the GLSL twin, banded against the CPU like the other lit paths; the whole `-L gpu`.
D. Carbon weave, 1 (+ Core's kind): a fifth `SurfacePatternKind` `carbon` (a 2/2 twill: two dark tones, the weave a function of position and the width of the tow), same hook as the others; with a low roughness it reads as carbon fibre.
E. Records, 0.5: `RS6`, 07-status, the material guide.
Total about 7 to 8.5 days, inside the 8 to 11 of the ruling, plus the bars' wait.

## 4. Asks

Core (schema; additive, a v6 or v7 scene without these stays byte for byte): `MaterialDesc::pbr` as `std::optional<{metallic, roughness}>` (file key, validate: finite, metallic in [0, 1], roughness in [0.04, 1], refuse by dotted path), `SurfacePatternKind::carbon` (count 4 -> 5; its own scale and colours as the others), both through compose and the C ABI's material rows. Interface: the material panel's two sliders and the pattern list gaining the fifth kind. Rendering copies both in `scene_from_world`.
Test/Docs: bars A to E above, firmed. KAT: sensor frames (`render_camera_frame`) share the shading, so a `pbr` material shows its highlights in camera frames too; unless a scene opts a material in, nothing changes. KAT should say whether it wants highlights in its detector images (the realism ruling reads as yes for the "wide randomisation" scenes).

## 5. Risks

The per-pixel fill is the first per-pixel lighting in the CPU raster, so its cost is the thing to measure (a `pbr` triangle costs a normalize, two dots and a sqrt per pixel; only opted-in materials pay). fp32 only under engine/ (no libm: `pow` is spelled out as multiplies, `sqrt` is allowed). GGX at roughness 0.04 is a spike that a 1x frame aliases at highlights; the roughness floor and the sun's finite size are the guards, measured on the film stills, not assumed.
