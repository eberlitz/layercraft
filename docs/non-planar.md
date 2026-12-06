# Conformal Non-Planar Top Surfaces

LayerCraft replaces visible horizontal stair-stepping on gentle curved surfaces with **continuous 3D sloped passes** (`X`, `Y`, `Z` varying smoothly along each move) while checking nozzle, fan-duct, and gantry clearance in 3D so the toolhead never hits already-printed peaks.

![How conformal Z-bands, planar core trimming, and collinear hatching work together](images/non-planar-cross-section.gif)

---

## Which Values Should I Use? (Quick-Start Presets)

Start with the matching row for your hardware, slice, and inspect the preview. You only need to tune further if slopes still show flat steps or you want fewer linked Z-bands.

| Printer / Hotend Setup | Where to Set Clearance | `Max slope` | `Conformal layers` | `Chord length` | Fallback `Nozzle clearance` | Fallback `Tip clearance` |
|---|---|---|---|---|---|---|
| **Prusa CORE One+ / MK4S (Nextruder preset)** | **Printer → 2.5D envelope ON** *(pre-configured)* | **25°–30°** | **2** | **0.60 mm** | *(disabled)* | *(disabled)* |
| **Standard brass V6 / MK8 / Bambu / Ender** | **Printer → 2.5D OFF** *(fallback cone)* | **18°–22°** | **2** | **0.60 mm** | **20°–25°** | **2.0–2.5 mm** |
| **Volcano / CHT / Long needle nozzle (high ducts)** | **Printer → 2.5D ON** *(high `zones`)* or **OFF** | **30°–38°** | **2** | **0.60 mm** | **35°–45°** | **3.5–6.0 mm** |
| **Small miniatures / tight organic waves** | Either *(match your hotend)* | **25°–30°** | **2–3** | **0.30–0.40 mm** | *(match hotend)* | *(match hotend)* |

> **Rule of thumb:** If you don't have calipers handy and aren't using the **CORE One+** preset, leave **2.5D envelope OFF** and start with **`Max slope = 20°`**, **`Nozzle clearance = 22°`**, **`Tip clearance = 2.0 mm`**, **`Conformal layers = 2`**, **`Chord length = 0.60 mm`**. Almost all stock fan ducts clear a `2.0 mm` drop easily.

---

## Process Settings Explained (`Finish → Non-Planar Top Surface`)

![Animated parameter sweep showing Max slope, Conformal layers, Chord length, and Z-band merging](images/non-planar-settings-explainer.gif)

![2x2 Visual parameter reference sheet for Process non-planar settings](images/non-planar-process-diagram.png)

Each Process setting lives under **Finish → Non-Planar Top Surface** (`non_planar.*`) and can be saved per Process preset or overridden per plate:

| UI Label | Config Key | Start Here | Safe Range | What Happens If Too Low | What Happens If Too High |
|---|---|---|---|---|---|
| **Enable conformal top** | `non_planar.enabled` | `true` (per-part/preset) | `false` / `true` | Standard horizontal top surfaces. | Prints 3D curved passes on qualifying gentle relief (`> 0.05 mm`). |
| **Max slope** | `non_planar.max_slope_deg` | **20°** *(V6)* / **30°** *(Nextruder)* | `15°–35°` *(UI `1°–60°`)* | Curved domes revert early to flat stair-steps around the rim. | Automatically clamped to `toolhead_cone_deg − 0.25°`; pushing near hardware limits can rub angled nozzle walls against steep beads. |
| **Conformal layers** | `non_planar.conformal_layers` | **2** | `2–3` *(UI `1–20`)* | At **`1`**, thin single pass can show sparse-infill gaps on domes or weak band handoffs. | Deep trim pocket (`N × layer_height`), slower print, longer ramps into planar walls. |
| **Chord length** | `non_planar.chord_length_mm` | **0.60 mm** | `0.30–1.0 mm` *(UI `0.05–10 mm`)* | Micro-segments bloat G-code size and stutter older 8-bit firmware (`< 0.25 mm` rarely helps). | Straight chords cut corners across tight wave crests leaving visible flat facets (`≥ 1.5 mm`). |
| **Conformal speed** | `non_planar.speed_mm_s` | **50 mm/s** | `35–70 mm/s` *(UI `5–200 mm/s`)* | Slow conformal top takes longer without improving smoothness below ~30 mm/s. | Pushing > 80 mm/s on 3D slopes over planar steps reduces layer bonding and surface gloss (clamped to `top_surface_speed`; lower foundation passes run at 80%). |
| **Nozzle clearance** *(fallback)* | `non_planar.nozzle_clearance_deg` | **20°–25°** | `15°–45°` *(UI `1°–85°`)* | Forces tiny steps and caps **`Max slope`** unnecessarily low. **Disabled when Printer 2.5D is ON.** | Over-optimistic clearance lets the toolhead cone brush taller surrounding peaks! Measure first. |
| **Tip clearance** *(fallback)* | `non_planar.nozzle_tip_clearance_mm` | **2.0–2.5 mm** | `1.5–6.0 mm` *(UI `0.1–50 mm`)* | Forces extra **linked Z-band splits** even on shallow curves. **Disabled when Printer 2.5D is ON.** | Shroud/duct could hit earlier Z-band peaks when dropping back down to lower areas. |

### How Flow & Line Width Stay Uniform on Slopes
LayerCraft adjusts every 3D segment automatically so you don't need manual extrusion multipliers:
- **Variable local layer height:** $h_{\text{local}} = h_{\text{nominal}} \cdot \cos(\text{slope})$
- **Cavalieri slope-width compensation:** transverse line spacing and volumetric flow follow the exact true tilted cross-section between flat crests (`0°`) and tilted flanks (`30°`).

---

## Printer Toolhead Clearance & Caliper Guide (`Printer → Toolhead Clearance`)

Why doesn't changing **Finish → Nozzle clearance** or **Finish → Tip clearance** reduce linked stripes on a **CORE One+**?
Because physical fan ducts and heater socks are **hardware geometry**, not print-profile settings. When a Printer profile enables **2.5D toolhead envelope** (`machine.toolhead_clearance`), it overrides those two generic cone fields (which become disabled in the **Finish** tab so you always see what's actually driving clearance).

![Caliper blueprint showing where to measure tip_radius_mm, cone_deg, tip_clearance_mm, zones, and gantry_z_mm](images/non-planar-toolhead-diagram.png)

### How to Measure Your Printhead in 5 Minutes

All numbers are measured relative to the nozzle orifice tip **`(0, 0, 0)`**, where **`-X` = Left**, **`+X` = Right**, **`-Y` = Front**, and **`+Y` = Rear**. Subtract a **0.3–0.5 mm** safety margin from every measured height.

1. **`tip_radius_mm` (Flat Tip Land):** Half the width of the tiny flat tip around the orifice hole (not the whole hex!). Usually **`0.4 mm`** for standard V6/MK8 nozzles or **`0.5 mm`** for Nextruder brass nozzles.
2. **`cone_deg` (Nozzle Cone Angle FROM HORIZONTAL):** Hold your nozzle edge-on: measure the slope angle of the tapered brass cone **from the flat horizontal XY plane**, *not* from the vertical centerline.
   - Standard blunt V6 / MK8 brass cone ≈ **`25°–35°`**
   - Sharp / Nextruder HF tapered cone ≈ **`55°–60°`** (`57.0°` in CORE One+)
   - Easy formula from nozzle tip diameter $d_{\text{tip}}$, upper cone diameter $d_{\text{top}}$, and cone length $L$:
     $$\text{cone\_deg} = \arctan\!\left(\frac{L}{(d_{\text{top}} - d_{\text{tip}}) / 2}\right)$$
3. **`tip_clearance_mm` (Vertical Cone Height):** Measure straight down along `Z` from where the tapered brass cone meets the wider hex/sock down to the orifice tip (typically **`1.4–2.5 mm`**).
4. **`gantry_z_mm` (X-Carriage / Gantry Ceiling):** Vertical height from the nozzle tip up to the bottom of the gantry extrusion, X-rods, or linear rail carriage block that spans across the bed (e.g., **`16.5 mm`** on CORE One+).
5. **`zones` (Rectangular Keepout Boxes — ducts, silicone sock, ABL probe):** Add one box per protruding object below the carriage:
   - `[min_dx_mm, max_dx_mm]`, `[min_dy_mm, max_dy_mm]`: XY edges relative to the nozzle tip center `(0, 0)`.
   - `z_min_mm`: vertical gap from the nozzle tip up to the lowest bottom face of that duct/sock/probe (subtract `0.3–0.5 mm` safety margin!).
   - `chamfer_mm`: optional 45° bottom bevel if your fan shroud edges slope upward cleanly (`0.0` for flat blocks).

<details>
<summary>Example: Built-in Prusa CORE One+ Nextruder <code>toolhead_clearance</code> JSON</summary>

```json
{
  "toolhead_clearance": {
    "tip_radius_mm": 0.5,
    "cone_deg": 57.0,
    "tip_clearance_mm": 1.4,
    "gantry_z_mm": 16.5,
    "zones": [
      { "min_dx_mm": -3.0,  "max_dx_mm": 3.0,   "min_dy_mm": -3.0,  "max_dy_mm": 3.0,  "z_min_mm": 1.4,  "chamfer_mm": 0.0 },
      { "min_dx_mm": -8.7,  "max_dx_mm": 6.6,   "min_dy_mm": -10.3, "max_dy_mm": 5.4,  "z_min_mm": 2.0,  "chamfer_mm": 1.2 },
      { "min_dx_mm": -18.5, "max_dx_mm": -12.5, "min_dy_mm": -8.0,  "max_dy_mm": 6.0,  "z_min_mm": 1.5,  "chamfer_mm": 0.5 },
      { "min_dx_mm": 12.0,  "max_dx_mm": 22.0,  "min_dy_mm": -8.0,  "max_dy_mm": 6.0,  "z_min_mm": 1.5,  "chamfer_mm": 0.5 },
      { "min_dx_mm": -18.5, "max_dx_mm": 22.0,  "min_dy_mm": 2.5,   "max_dy_mm": 12.0, "z_min_mm": 3.8,  "chamfer_mm": 0.0 },
      { "min_dx_mm": -18.5, "max_dx_mm": 22.0,  "min_dy_mm": 5.4,   "max_dy_mm": 16.5, "z_min_mm": 4.5,  "chamfer_mm": 0.0 },
      { "min_dx_mm": -25.0, "max_dx_mm": 25.0,  "min_dy_mm": 16.5,  "max_dy_mm": 45.0, "z_min_mm": 16.5, "chamfer_mm": 0.0 }
    ]
  }
}
```

</details>

---

## Troubleshooting & Reducing Linked Stripes

| What You See | Why It Happens | Exact Fix |
|---|---|---|
| **Too many linked Z-bands** on a wave or dome | A low fan shroud (`1.5 mm` `z_min_mm`) or low fallback **`Tip clearance`** would hit upper peaks while printing lower valleys, so LayerCraft splits bands safely. | **Hardware-backed:** If you installed a longer nozzle or raised your duct, raise **`zones[].z_min_mm`** / **`tip_clearance_mm`** under **Printer → Toolhead Clearance** (if 2.5D ON) or **`Finish → Tip clearance`** (if 2.5D OFF). Never fake clearances your ducts don't actually have. |
| **Gaps / stair-steps left on curved flanks** | Local surface angle exceeds **`Max slope`** or `toolhead_cone_deg`. | Raise **`Max slope`** (up to `~28°–30°` on tapered Nextruder nozzles, `~20°–22°` on V6 cones). Check that **`cone_deg`** in Printer profile matches your actual nozzle. |
| **Tiny pinholes over sparse infill** on crests | Single conformal pass (`1` layer) bridges directly over sparse infill pockets. | Set **`Conformal layers = 2`** (recommended default) so the `-45°` lower pass forms a solid crossed foundation underneath `+45°`. |
| **Visible flat facets** along tight wave ridges | **`Chord length`** is too coarse (`≥ 1.5 mm`). | Lower **`Chord length`** to **`0.50–0.60 mm`** (or **`0.30 mm`** for miniatures). |
| **`Nozzle clearance` / `Tip clearance` are greyed out** | Active Printer profile defines a **2.5D toolhead envelope** (`machine.toolhead_clearance`). | Expected! Edit your toolhead dimensions under **Printer → Toolhead Clearance** (or toggle off 2.5D envelope there to use the simple fallback cone). |

---

## Real Slicer Output & Collision-Safety Pipeline

![Planar staircase layers compared against smooth conformal 3D toolpaths on WaveCrestTile](images/non-planar-vs-planar.png)

Under the hood, LayerCraft runs four deterministic stages before emitting any G-code:
1. **8-Connected Surface Component Detection:** Groups smooth slopes (`≤ max_slope_deg`) together with tangent-blended flat rims as one continuous region while keeping sharp stepped terraces and flat boxes planar.
2. **Geometry-Aware Z-Band Partitioning:** Tests progressively taller Z spans directly against the active 2.5D toolhead envelope (or fallback cone) and selects the **fewest collision-free Z-bands**.
3. **Smooth Marching-Squares Trimming:** Subtracts `conformal_layers × layer_height` cleanly from underlying planar layers right beneath each band.
4. **Collinear Global Hatching & 3D Heightfield Audit:** Intersects global `-45° / +45°` passes across band boundaries at shared handoff coordinates (`zero seam walls`), then audits every extruded bead and travel move against the toolhead envelope.
