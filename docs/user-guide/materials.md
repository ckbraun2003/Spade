# Materials: colour, pattern and shine

A material is a named look in a world file's `materials:` list. It has a colour and a way of being lit, and it can also have a **pattern** (a function of position, such as a checker or a weave) and a **pbr** block (how shiny and how metallic it is). This page says what each key takes and what the editor refuses.

A `pbr` block shapes how a **lambert** material (lit by the sun and the ambient light) is lit. On an `unlit` or `emissive` material it is ignored.

The two keys need a recent world file: `pattern` from world version 5, `pbr` and the `carbon` kind from version 6 (the editor writes the version a world needs, and no higher). An older file that uses either is refused, and the message names the key.

## pbr: metallic and roughness

```yaml
materials:
  - {name: "steel", base_color: [0.75, 0.75, 0.75, 1], shading: "lambert", pbr: {metallic: 1, roughness: 0.25}}
```

- `metallic` runs from 0 (paint, plastic, rubber: it keeps its colour in the diffuse light and reflects only a little) to 1 (bare metal: no diffuse colour, and the colour tints the reflection).
- `roughness` runs from a mirror-like 0.04 to a fully matte 1. A low roughness gives a small bright highlight from the sun and a sharp reflection of the sky; a high one spreads both out.

Both keys are required inside `pbr`. This is the whole model: a highlight from the sun, a Fresnel edge and a reflection of the sky. There are no image textures, normal maps, reflection probes, clear coat, anisotropy or subsurface.

## Pattern kinds

A pattern replaces the material's colour with a colour that depends on where the surface is. Its keys: `kind`, `colour_a`, `colour_b` (each three numbers, 0 to 1, in linear colour), `scale_m` (the pattern's cell size in metres), and, for the kinds that use them, `contrast`, `seed` and `axis`. A key a kind does not use is refused, even at its default.

| Kind | What it looks like | Its own keys |
|---|---|---|
| `checker` | Squares of the two colours | none |
| `stripes` | Bands of the two colours | `axis` |
| `asphalt` | Speckled road surface | `contrast`, `seed` |
| `grass` | Streaked grass | `contrast`, `seed`, `axis` |
| `carbon` | Carbon-fibre twill weave | none |

```yaml
materials:
  - {name: "road", base_color: [0.5, 0.5, 0.5, 1], shading: "lambert", pattern: {kind: asphalt, colour_a: [0.25, 0.25, 0.25], colour_b: [0.5, 0.5, 0.5], scale_m: 0.5, contrast: 0.5, seed: 7}}
```

A pattern is drawn the same way in the viewport and by the CPU renderer, and it is filtered over each pixel, so a fine weave far away fades toward its average colour and does not shimmer.

A carbon material usually carries a `pbr` block as well: the weave is the colour, and `pbr` is the sheen on it.

```yaml
materials:
  - {name: "carbon", base_color: [0.5, 0.5, 0.5, 1], shading: "lambert", pattern: {kind: carbon, colour_a: [0.0625, 0.0625, 0.0625], colour_b: [0.125, 0.125, 0.125], scale_m: 0.0625}, pbr: {metallic: 0, roughness: 0.25}}
```

## Ranges

The editor refuses a value outside these, and names the key.

| Key | Lowest | Highest | Meaning |
|---|---|---|---|
| `metallic` | 0 | 1 | 0 is a non-metal, 1 is metal |
| `roughness` | 0.04 | 1 | 0.04 is nearly a mirror, 1 is matte |
| `contrast` | 0 | 1 | the strength of the speckle or streaks (`asphalt` and `grass`) |
| `scale_m` | more than 0 | no limit | the cell size in metres |
