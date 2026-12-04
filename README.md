<p align="center">
  <img src="docs/assets/layercraft-mark.svg" width="88" height="88" alt="LayerCraft" />
</p>

<h1 align="center">LayerCraft</h1>

<p align="center">
  <strong>A clean-room, pure-Rust experimental 3D slicing workbench (<code>MIT OR Apache-2.0</code>).</strong><br />
  Built so you can cheaply prototype, A/B-verify, visualize, and physically print new slicing algorithms — without fighting a 500k-LOC C++/AGPL monolith or rewriting basic printer plumbing in throwaway scripts.
</p>

<p align="center">
  <a href="#why-a-rust-slicing-lab">Why Rust?</a> ·
  <a href="#non-goals">Non-Goals</a> ·
  <a href="#experiment-loop-and-crate-map">Where to Hack</a> ·
  <a href="#built-in-capabilities">Capabilities</a> ·
  <a href="#ai-agents-and-automation">AI Agents (MCP)</a> ·
  <a href="#quick-start">Quick Start</a> ·
  <a href="#architecture-and-verification">Verification</a>
</p>

<p align="center">
  <a href="LICENSE-MIT"><img src="https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-14B8A6" alt="License: MIT OR Apache-2.0" /></a>
  <a href="docs/layers.md"><img src="https://img.shields.io/badge/Pure%20Rust-WASM--Clean-0D9488" alt="Pure Rust WASM-Clean" /></a>
  <a href="docs/mcp.md"><img src="https://img.shields.io/badge/MCP-Live%20Studio%20%2B%20PNG-14B8A6" alt="MCP: Live Studio + PNG" /></a>
  <a href="docs/oracle.md"><img src="https://img.shields.io/badge/Oracle-6%2F6%20Passing-10B981" alt="Oracle: 6/6 Passing" /></a>
  <a href="docs/ladder.md"><img src="https://img.shields.io/badge/Ladder-11%20Tiers%20%C2%B7%2047%2F47-10B981" alt="Ladder: 11 Tiers · 47/47" /></a>
</p>

<p align="center">
  <img src="docs/screenshots/preview-dark.png" alt="LayerCraft Studio Preview — 90-layer sliced dome with 4x MSAA viewport, floating ViewCube with zoom controls, playback dock, vertical layer scrubber, feature legend, and inspector" />
</p>

<p align="center">
  <em>LayerCraft Studio (Dark Studio theme, 4× MSAA <code>wgpu</code> viewport): GPU-instanced toolpath inspection, layer &amp; intra-layer move scrubber, feature legend, and live inspector.</em>
</p>

| Home — Recent Projects Hub | Dark Studio — Prepare |
|---|---|
| ![Home Recent Projects](docs/screenshots/home-dark.png) | ![Dark Studio Prepare](docs/screenshots/prepare-dark.png) |
| Searchable startup hub with 3D plate thumbnails (desktop JSON + WASM IndexedDB cache) and 8 built-in calibration shapes for fast test fixtures. | Build plate preparation with project/plate selector, modifier &amp; transform tools, and live printability checks. |

<p align="center">
  <img src="docs/screenshots/preview-light.png" alt="LayerCraft Light Drafting Preview — 90-layer sliced dome with ViewCube zoom controls, translucent HUD overlays, and inspector" />
</p>

<p align="center">
  <em>Light Drafting theme inspecting multi-layer toolpaths against translucent overlays.</em>
</p>

---

## Why a Rust Slicing Lab

Most open-source slicers (`Slic3r`, `PrusaSlicer`, `OrcaSlicer`, `BambuStudio`) descend from a large C++17/wxWidgets/`AGPLv3` codebase optimized for shipping consumer releases across hundreds of printers. On the other extreme, experimental Python or C++ G-code scripts are quick to write, but lack mesh repair, 3MF multi-plate state, safety checks, GPU previewing, or `.bgcode` printer upload.

LayerCraft sits in the middle as a **clean-room, modular Rust workbench (`MIT OR Apache-2.0`)** designed for slicing R&D:

| | C++ / AGPL Slicers | Throwaway G-code Scripts | LayerCraft |
|---|---|---|---|
| **Codebase seams & build speed** | Monolithic C++ tree, slow CMake rebuilds | One file, no reusable geometry stack | Strict `L0`–`L5` Cargo workspace; edit `crates/slice` or `crates/gcode` in isolation |
| **Printing plumbing** | Full end-user feature set | DIY STL parsing, start/end G-code, uploads | `.3mf` multi-plate I/O, mesh repair, `.bgcode` v1, thumbnails, LAN upload already solved |
| **Experiment A/B verification** | Manual visual diffing in GUI | None | `compare_slices` (2D swept-width IoU), `compare_screenshot` (`A \| B \| Diff`), `evaluate_gcode` |
| **Regression safety net** | Ad-hoc tests | None | `cargo xtask ci`: unit tests, analytic + black-box `OrcaSlicer` oracle (`6/6`), 11-tier ladder (`47/47`) |
| **Browser & embeddability** | Desktop only, `AGPLv3` | CLI script only | Pure-Rust `MIT OR Apache-2.0` crates + client-side `wasm32` Web Worker Studio |
| **Automation & AI loops** | CLI flags, fragile GUI macros | Custom scripts | Schema-typed `layercraft-engine` command bus + Live Studio MCP (`layercraft-cli mcp`) |

In short:
- **Test an idea without fighting the stack:** Swap a perimeter offsetter, infill generator, seam ramp, cooling curve, or G-code post-processor in a single crate and immediately inspect it in 3D or send it to a real printer.
- **No silent memory bugs or panics:** `unsafe_code = "forbid"` workspace-wide, `unwrap`/`expect`/`panic`/unchecked indexing denied by Clippy in non-test code, and deterministic fixed-point `i64` nanometer coordinates inside `layercraft-clip` and `layercraft-slice`.
- **Shareable browser experiments:** Core crates (`L0`–`L4`), software/GPU viewports, Web Workers, and the `egui` Studio compile cleanly to `wasm32-unknown-unknown` — turn a slicing experiment into a zero-server web page.

---

## Non-Goals

LayerCraft is an **experimental slicing workbench**, not a general-purpose consumer slicer:

- **Not a drop-in OrcaSlicer or PrusaSlicer replacement:** Do not expect parity across every hobbyist setting, calibration wizard, or specialty filament workflow.
- **No fleet-wide vendor profile matrix:** Presets are intentionally focused around a real Prusa CORE One+ HF hardware feedback loop ([docs/core-one-signoff.md](docs/core-one-signoff.md)) plus a handful of generic starters — not hundreds of third-party printer definitions.
- **No multi-material AMS/MMU color painting:** Single-extruder toolpath, pause/`M600`, and sequential `ByObject` experiments are the focus today.
- **No frozen internal APIs:** Crates and `PrintConfig` schemas evolve whenever an experiment needs cleaner abstractions, and this repo is not staffed for end-user print troubleshooting.

Everything is published under `MIT OR Apache-2.0` so anyone researching toolpaths, building parametric CAD-to-G-code loops, teaching CAM geometry, or testing weird slicing ideas can fork or reuse individual crates freely.

---

## Experiment Loop and Crate Map

Each stage of the slicing pipeline lives in its own layered crate ([docs/architecture.md](docs/architecture.md), [docs/layers.md](docs/layers.md)):

| Crate | Layer | What to Hack Here |
|---|---|---|
| [`crates/geom`](crates/geom) | `L0` | Fixed-point coordinates, primitives, bounding boxes |
| [`crates/clip`](crates/clip) | `L1` | Sole 2D geometry kernel seam (`clipper2_rust` wrapper, polygon offsetting, booleans, Voronoi medial-axis primitives) |
| [`crates/mesh`](crates/mesh) | `L1` | Mesh topology inspection, welding, orientation, hole-filling (`repair_mesh`), sample calibration shapes |
| [`crates/config`](crates/config) | `L2` | `PrintConfig`, Orca/Bambu JSON profile inheritance, machine/filament/process presets, per-plate/object/modifier overrides |
| [`crates/slice`](crates/slice) | `L2` | Z-plane slicing, Arachne variable-width walls, infill (`Rectilinear`, `Grid`, `Gyroid`, `Cubic`), bridges, overhangs, scarf seams, ironing, Grid/Snug/Organic Tree supports, DFM checks |
| [`crates/gcode`](crates/gcode) | `L2` | Kinematics, volumetric flow capping, pressure/linear advance, `G2`/`G3` arc fitting, Marlin/`MarlinBuddy`/Klipper emitters, `.bgcode` v1, physical safety `evaluate_gcode`, 2D raster IoU diffing |
| [`crates/io`](crates/io) | `L3` | STL and multi-plate `.3mf` import/export |
| [`crates/engine`](crates/engine) | `L4` | Typed command engine, project session, undo/redo, A/B diffing, LAN printer clients |
| [`crates/mcp`](crates/mcp) | `L5` | MCP JSON-RPC 2.0 server (`--connect` to live Studio or `--standalone` headless) |
| [`crates/viewport`](crates/viewport) / [`crates/viewport-gpu`](crates/viewport-gpu) | `L5` | Headless software PNG renderer and 4× MSAA `wgpu` 3D previewer |

### Typical R&D Loop

1. **Modify a slicing stage** in `crates/slice`, `crates/clip`, or `crates/gcode`.
2. **Verify invariants and regressions:** `cargo xtask fast` (or `cargo xtask ci` to check all `6/6` oracle and `47/47` ladder cases).
3. **Quantitatively & visually A/B compare** baseline vs. experiment output:
   ```sh
   cargo run --release -p layercraft-cli -- compare baseline.gcode experiment.gcode
   ```
   Or drive both configs via MCP (`compare_slices` for swept-width 2D IoU + extrusion/time deltas, and `compare_screenshot` for an inline `A | B | Diff` composite).
4. **Verify physical G-code safety & upload to hardware:**
   ```sh
   cargo run --release -p layercraft-cli -- eval experiment.gcode
   cargo run --release -p layercraft-cli -- printer upload part.3mf --printer myprinter --binary --print
   ```

---

## Built-in Capabilities

Enough real slicer plumbing works out of the box that experiments can produce clean physical prints instead of stopping at wireframe plots:

- **Fixed-Point `i64` Nanometer Slicing Engine:** Z-plane triangle slicing, classic perimeters + wall-anchored thin gap fill, **Arachne** variable-width wall transitions, Z-interval bucketing, spatial `MaskClipIndex`, deterministic multi-threaded native execution, and content-hashed browser Web Worker execution.
- **Surfaces, Per-Object Overrides & Motion Polish:** Monotonic/concentric skins, Rectilinear/Grid/3D Gyroid/3D Cubic infill, per-object overrides with `EXCLUDE_OBJECT`/`M486` cancel-object and sequential `ByObject` clearance checks, top-surface monotonic ironing, ramped scarf seams, progressive overhang slowdown, mid-layer fan modulation, scheduled per-Z pause/`M600`/custom G-code, and `G2`/`G3` circular arc fitting.
- **Bridges, Overhangs & Supports:** Anchored bridge orientation/flow/cooling tuning, **Grid**, **Snug**, and model-avoiding branching **Organic Tree** supports (hollow trunks, overhang corner seeding, dense interface canopies, build-plate-only routing).
- **Adaptive Layers & 3D Modifier Volumes:** Curvature-driven adaptive layer heights (`0.08–0.28 mm` and custom schedules), height-range bands, and primitive (`box`/`cylinder`) or arbitrary STL/3MF `Modifier`, `SupportBlocker`, `SupportEnforcer`, and `NegativePart` volumes.
- **Multi-Plate `.3mf`, Topology-Safe Mesh Repair & DFM:** Multi-plate `.3mf` import/export with per-plate overrides, `repair_mesh`, plate overlap/bounds warnings, and Printability/DFM diagnostics.
- **`.bgcode` v1 & Direct LAN Upload:** `Klipper`, `Marlin`, and Prusa `MarlinBuddy` emitters with `.bgcode` v1 (Heatshrink/Deflate + PNG/QOI xLCD thumbnails), `{if}/{elsif}/{else}` macro templates, Orca/Bambu JSON inheritance, and direct LAN upload to `PrusaLink`, `Prusa Connect Local`, `OctoPrint`, and `Moonraker`.

---

## AI Agents and Automation

Every UI and slicing action flows through typed commands with JSON schemas in `layercraft-engine`, exposed directly over the [Model Context Protocol](https://modelcontextprotocol.io) (`layercraft-cli mcp`). This lets an AI coding agent iterate on slicing code or print configs in a closed visual and quantitative loop:

- **Live Studio attachment (or headless CI):** Start `layercraft` Studio and connect `layercraft-cli mcp` over local IPC (`--connect` to require an open window, `--standalone` for isolated headless runs) to inspect `camera: "current"` screenshots live while tuning parameters or debugging toolpaths.
- **Compact discovery & atomic batches:** `list_commands`, `describe_command`, `config_patch`, and rollback-safe `batch` execution.
- **Built-in DFM, visual diffs & hardware upload:** `analyze_printability`, `screenshot`, `compare_screenshot` (`A | B | Diff`), `compare_slices` (2D IoU), `save_gcode` (with safety checks), `printer_status`, `upload_to_printer`, and `skill_reference` ([skills/layercraft/SKILL.md](skills/layercraft/SKILL.md)).
- **Pairs with CAD MCP servers:** Combine with an upstream CAD generator (such as [SolidCraft](https://github.com/tangency-labs/solidcraft)) for end-to-end parametric geometry -> slicing -> verification -> upload loops.

### Connect an MCP Client

```sh
cargo build --release -p layercraft -p layercraft-cli
```

Register with **Claude Code**:

```sh
claude mcp add layercraft -- /absolute/path/to/slicer/target/release/layercraft-cli mcp
```

Or add to `Claude Desktop`, `Cursor`, or `Antigravity`:

```json
{
  "mcpServers": {
    "layercraft": {
      "command": "/absolute/path/to/slicer/target/release/layercraft-cli",
      "args": ["mcp"]
    }
  }
}
```

Full MCP flags, resource URIs, and workflow details: **[docs/mcp.md](docs/mcp.md)**.

### Headless JSON Scripts (`layercraft-cli run`)

Save any command array and replay it deterministically without opening a GUI:

```json
[
  { "command": "plate.add_sample_shape", "params": { "shape": "bridge_arch" } },
  {
    "command": "profile.apply",
    "params": {
      "machine": "LayerCraft CORE One+ HF 0.4mm",
      "filament": "LayerCraft PLA (0.4mm HF Nozzle)",
      "process": "LayerCraft 0.20mm Balanced (0.4mm HF)",
      "reset_to_defaults": true
    }
  },
  { "command": "slice.run", "params": {} },
  { "command": "gcode.export", "params": {} }
]
```

```sh
cargo run --release -p layercraft-cli -- run script.json
```

---

## Quick Start

### Desktop Studio

```sh
cargo run --release -p layercraft                                   # Home / Recent Projects hub
cargo run --release -p layercraft -- --sample dome --preview        # launch with sliced sample dome
cargo run --release -p layercraft -- --sample dome --theme light    # Light Drafting theme
cargo run --release -p layercraft -- --home --screenshot home.png   # headless PNG render of Home hub
```

### Headless CLI

```sh
cargo run --release -p layercraft-cli -- slice part.stl -o part.gcode
cargo run --release -p layercraft-cli -- slice part.stl -o part.bgcode --binary --repair
cargo run --release -p layercraft-cli -- repair broken.stl -o fixed.stl
cargo run --release -p layercraft-cli -- profiles
cargo run --release -p layercraft-cli -- render part.stl -o preview.png --mode preview
cargo run --release -p layercraft-cli -- eval part.gcode
cargo run --release -p layercraft-cli -- compare a.gcode b.gcode
cargo run --release -p layercraft-cli -- printer test --protocol prusa-link --url http://printer.local --api-key ...
cargo run --release -p layercraft-cli -- commands
cargo run --release -p layercraft-cli -- mcp
```

### Browser (WASM + Web Workers)

```sh
cd apps/layercraft-web && trunk serve
```

### Verification Gates

```sh
cargo xtask fast   # cargo fmt --check, clippy -D warnings, layers, licences, wasm, unit tests
cargo xtask ci     # fast + analytic/OrcaSlicer oracle + 11-tier complexity ladder
```

---

## Architecture and Verification

LayerCraft enforces strict seams and automated verification via `cargo xtask`:

- **Strict `L0`–`L5` Layering ([docs/layers.md](docs/layers.md)):** Lower layers never depend on higher layers; UI/GPU crates never appear below `L5`; `layercraft-clip` is the sole 2D geometry kernel seam (`cargo xtask layers`).
- **Permissive-Only Dependencies:** Every shipped crate is audited against an allowlist (`MIT`, `Apache-2.0`, `BSD-*`, `BSL-1.0`, `ISC`, `Zlib`, etc.) and recorded in [THIRD-PARTY-LICENSES.txt](THIRD-PARTY-LICENSES.txt) (`cargo xtask licences --check`).
- **Crash-Free Policy:** `unsafe_code = "forbid"` and workspace Clippy lints deny `unwrap`, `expect`, `panic`, and `indexing_slicing` in non-test code.
- **Analytic & Black-Box Oracle ([docs/oracle.md](docs/oracle.md)):** **6 / 6** reference cases validated against closed-form analytic geometry (`tools/oracle-analytic/`) and out-of-process `OrcaSlicer` black-box statistics (`tools/orca-oracle/`).
- **Complexity Ladder ([docs/ladder.md](docs/ladder.md)):** **11 tiers / 47 regression cases** passing from basic calibration primitives (`01-mesh-slice`) through dimensional compensations, combing, and embedded thumbnails (`11-real-printer-polish`).
- **Hardware Loop & Roadmap:** Physical validation logs live in [docs/core-one-signoff.md](docs/core-one-signoff.md); historical phase notes and post-v1.0 ideas are tracked in [ROADMAP.md](ROADMAP.md).

---

## Clean-Room Policy and Licence

LayerCraft is dual-licensed under **[MIT](LICENSE-MIT) OR [Apache-2.0](LICENSE-APACHE)** and contains **zero GPL, LGPL, or AGPL code**. Contributors and AI agents follow strict [clean-room rules](AGENTS.md) and never read, copy, translate, link, or decompile copyleft slicers (`OrcaSlicer`, `PrusaSlicer`, `BambuStudio`, `CuraEngine`, `Slic3r`) or C++ geometry kernels (`CGAL`, `OpenCASCADE`).

LayerCraft is an independent project and is not affiliated with, sponsored by, or endorsed by any third-party slicer or printer vendor; see [DISCLAIMER.md](DISCLAIMER.md) and [ATTRIBUTION.md](ATTRIBUTION.md).
