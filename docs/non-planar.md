# Conformal Non-Planar Top Surfaces

LayerCraft can print smooth curved top surfaces as **continuous 3D toolpaths** that follow the true surface normal (`X, Y, Z` varying along every segment), replacing visible planar staircase rings with smooth layered passes while strictly guaranteeing nozzle, fan-duct, and gantry clearance.

![Layer-by-layer non-planar build on WaveCrestTile](images/non-planar-printing.gif)

---

## Planar vs. Conformal Non-Planar Top Surface

![Planar stair-stepping vs smooth conformal 3D top surface](images/non-planar-vs-planar.png)

Standard planar slicing approximates shallow curves with discrete flat terraces (`0.20 mm` steps). Enabling **Conformal Top** trims those planar top terraces downward by the conformal shell thickness (`conformal_layers × layer_height`) and prints continuous 3D sloped shells on top with:

- **Per-segment variable layer height** (`local_h = nominal_h × cos(slope)`) and **Cavalieri transverse-slope width compensation** so extrusion cross-sections match the tilted surface smoothly without over-extruding on flat areas or under-extruding on slopes.
- **Unbroken global `-45° / +45°` hatching & outer contours** across Z-bands so linked Z-stripes meet continuously at shared collinear endpoints instead of pinching into interior islands or pinholes.

---

## How the Algorithm Works

```mermaid
flowchart TD
    A["Mesh Top-Surface Heightfield"] --> B["8-Connected Smooth-Surface BFS"]
    B -->|"Flat blocks & vertical steps stay planar"| P["Standard Planar Layers"]
    B -->|"Continuous curved components (including flat rims)"| C["Geometry-Aware Z-Band Partitioning"]
    C --> D["2.5D Machine Toolhead Envelope / Fallback Cone"]
    D -->|"Collapsing safe spans into fewest Z-bands"| E["Smooth Marching-Squares Planar Bulk Trimming"]
    E --> F["Global Crossed Paths (-45 deg / +45 deg) + Band Clipping"]
    F --> G["Interleaved Planar + Conformal Bands & Heightfield Audit"]
```

1. **Unified Smooth-Component Detection:** An 8-connected breadth-first search groups adjacent mesh samples whose local slope is within `max_slope_deg` and whose height jumps stay continuous (`|ΔZ| ≤ d_xy × tan(slope_cap) + 0.08 mm`). Any component with non-trivial overall relief (`> 0.05 mm`) qualifies **as one unified top surface**, so gentle tangent-blended corners and flat crests stay continuous instead of splitting into planar corner lips, while genuinely flat boxes (`Cube20`) and stepped terraces (`SteppedBlock`) remain planar.
2. **Profile-Driven 2.5D Toolhead Envelope:** Collision checks evaluate the full 2.5D toolhead geometry defined in the active **Machine Profile** (`machine.toolhead_clearance` — tip radius, nozzle cone angle, tip clearance height, gantry ceiling, and rectangular keepout boxes for fan horns, heater socks, or probes), falling back to an isotropic two-slope cone (`non_planar.nozzle_clearance_deg` + `non_planar.nozzle_tip_clearance_mm`) when no machine envelope is set. Nothing is hardcoded to a printer model name.
3. **Geometry-Aware Z-Band Partitioning (Minimum Linked Stripes):** When moving down to a lower valley after printing a higher crest, low-hanging fan ducts or shrouds could collide with taller peaks. LayerCraft tests progressively taller band ceilings directly against the active toolhead envelope and picks the **fewest physically collision-free Z-bands**. If your nozzle clears the full wave span in one pass, only 1 band is used; when a low fan duct requires splitting (like the Prusa CORE One+ Nextruder's `1.5 mm` fan horns on tall waves), adjacent Z-bands are interleaved after their supporting planar layers and welded cleanly across band seams.
4. **Planar Bulk Trimming & Endpoint Bisection:** Planar layers underneath each qualifying band are trimmed away via smooth Marching Squares fields, leaving exact pocket depth for `conformal_layers` passes. Any endpoint near a slope or obstacle edge is bisected against exact triangle samples, then audited in 3D against every deposited bead and travel move.

---

## Interactive Visual Guide to Settings

![Visual comparison of every non-planar setting](images/non-planar-settings.gif)

![2x2 comparison grid of Max slope, Conformal layers, Chord length, and Toolhead Clearance](images/non-planar-settings-grid.png)

---

## Process Settings (`Finish → Non-Planar Top Surface`)

Saved in Process presets (`non_planar.*`) and overridable per plate:

| UI Label | Config Key | Default | Range | What It Controls |
|---|---|---|---|---|
| **Enable conformal top** | `non_planar.enabled` | `false` | `bool` | Turns 3D conformal top-surface generation on/off. |
| **Max slope** | `non_planar.max_slope_deg` | `30.0°` | `1°–60°` | Steepest surface angle (from horizontal) printed non-planar. Internally clamped to `toolhead_cone_deg - 0.25°` so beads never exceed physical nozzle geometry. |
| **Nozzle clearance** | `non_planar.nozzle_clearance_deg` | `20.0°` | `1°–85°` | **Fallback** tip cone angle (from horizontal) when the Printer profile does **not** define `machine.toolhead_clearance`. Shroud angle above tip clearance is `0.5 × nozzle_clearance_deg`. **Disabled in UI when overridden by Printer 2.5D clearance.** |
| **Tip clearance** | `non_planar.nozzle_tip_clearance_mm` | `2.5 mm` | `0.1–50.0 mm` | **Fallback** vertical height of the primary cone before widening to the shallower shroud slope (also controls max single-band Z span on generic printers). Increasing this reduces linked stripes on gentle slopes. **Disabled in UI when overridden by Printer 2.5D clearance.** |
| **Conformal layers** | `non_planar.conformal_layers` | `2` | `1–20` | Number of stacked 3D top passes (`-45° / +45°`), each `layer_height` thick. Higher counts increase top-shell thickness and planar trim depth (`2` recommended for watertight seam backing). |
| **Chord length** | `non_planar.chord_length_mm` | `0.60 mm` | `0.05–10.0 mm` | Maximum XY segment length between Z samples on 3D curves (smaller = smoother crest fidelity and more segments). |

---

## Printer Profile Settings (`Printer → Toolhead Clearance`)

Toolhead geometry is hardware-specific and belongs in **Machine Profiles** (`machine.toolhead_clearance`) rather than hardcoded printer checks. Editing any of these fields marks the active Printer preset modified so you can save it as a custom Printer preset:

| UI Label | Config Key | Description |
|---|---|---|
| **2.5D toolhead envelope** | `machine.toolhead_clearance` | Enables the explicit 2.5D toolhead envelope for this printer. When **off**, non-planar slicing falls back to `Finish → Nozzle clearance` & `Tip clearance`. When **on**, those two fallback Process inputs are disabled in the Finish tab to prevent confusion. |
| **Nozzle tip radius** | `machine.toolhead_clearance.tip_radius_mm` | Flat orifice land radius around `(0, 0)` where vertical clearance is `0 mm`. |
| **Nozzle cone angle** | `machine.toolhead_clearance.cone_deg` | Primary nozzle tip cone angle from horizontal (e.g. `57°` on Prusa CORE One+ HF Nextruder). |
| **Tip clearance** | `machine.toolhead_clearance.tip_clearance_mm` | Vertical transition height of the primary tip cone (mm). |
| **Gantry ceiling** | `machine.toolhead_clearance.gantry_z_mm` | Maximum Z drop below any previously printed peak before the X-carriage / gantry hits (`16.5 mm` on CORE One+). |
| **Obstruction zones** | `machine.toolhead_clearance.zones` | Rectangular 2.5D exclusion boxes relative to nozzle tip `(0, 0, 0)` (`min_dx..max_dx`, `min_dy..max_dy`, `z_min_mm`, optional 45° `chamfer_mm`) representing fan horns, heater socks, ducts, and probes. |

### Reducing Linked Stripes on Your Hardware

- **If your printer uses an explicit `2.5D toolhead envelope`:** Adjust **Z** / **zones** under **Printer → Toolhead Clearance** (for instance, if you swap to an elongated nozzle or remove/raise a low fan duct, or raise `z_min_mm` on zones that clear your print) and save your Printer preset. Geometry-aware Z-band partitioning automatically merges linked bands down to 1 single pass whenever the updated envelope clears the part.
- **If your printer uses the fallback cone** (2.5D envelope toggled off): Increase **Finish → Tip clearance** and/or **Finish → Nozzle clearance** — both directly expand the collision-free band ceiling on gentle slopes.

### Profile JSON Format (`toolhead_clearance`)

```json
{
  "toolhead_clearance": {
    "tip_radius_mm": 0.5,
    "cone_deg": 57.0,
    "tip_clearance_mm": 1.4,
    "gantry_z_mm": 16.5,
    "zones": [
      { "min_dx_mm": -3.0, "max_dx_mm": 3.0, "min_dy_mm": -3.0, "max_dy_mm": 3.0, "z_min_mm": 1.4, "chamfer_mm": 0.0 },
      { "min_dx_mm": -18.5, "max_dx_mm": -12.5, "min_dy_mm": -8.0, "max_dy_mm": 6.0, "z_min_mm": 1.5, "chamfer_mm": 0.5 },
      { "min_dx_mm": 12.0, "max_dx_mm": 22.0, "min_dy_mm": -8.0, "max_dy_mm": 6.0, "z_min_mm": 1.5, "chamfer_mm": 0.5 }
    ]
  }
}
```
