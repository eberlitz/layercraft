# LayerCraft

An independent, pure-Rust experimental 3D slicing workbench (`AGPL-3.0-or-later`).

Built to cheaply prototype, verify, and physically print new slicing techniques—without fighting a 500k-LOC C++ monolith or rebuilding `.3mf` I/O, mesh repair, toolpath previewing, and printer uploads in throwaway scripts.

![LayerCraft Studio slicing a multi-part electronics enclosure](docs/screenshots/preview-dark.png)

## Why This Exists

- **Isolated Rust crate seams:** Edit mesh repair, 2D offsetting, infill, tree supports, seam ramping, or G-code emission inside a single `L0`–`L5` layered crate without monolithic C++ rebuilds.
- **Real printing plumbing already solved:** Multi-plate `.3mf` projects, topology-safe mesh repair, Arachne variable-width walls, organic tree supports, scarf seams, ironing, `.bgcode` v1 with thumbnails, and PrusaLink/OctoPrint/Moonraker LAN upload work out of the box.
- **Built-in A/B verification & safety:** Compare experiments quantitatively (`compare_slices` 2D swept-width IoU), visually (`compare_screenshot` `A | B | Diff`), and physically (`evaluate_gcode`), backed by analytic + black-box `OrcaSlicer` oracle checks (`6/6`) and an 11-tier complexity ladder (`47/47`).
- **Crash-free & WASM-ready:** `unsafe_code = "forbid"`, Clippy denies `unwrap`/`expect`/`panic`/unchecked indexing in non-test code, geometry runs in deterministic fixed-point `i64` nanometers, and `L0`–`L4` + Web Worker Studio compile to `wasm32-unknown-unknown` for zero-server browser demos.
- **Automatable & agent-drivable:** Every slicer and UI action goes through typed schemas in `layercraft-engine`, exposed via CLI (`layercraft-cli run`) and MCP (`layercraft-cli mcp` standalone or attached to a live Studio window).

## Non-Goals

- **Not a drop-in OrcaSlicer or PrusaSlicer replacement:** No promise of feature parity across hobbyist calibration wizards or specialty workflows.
- **No fleet-wide vendor profile matrix:** Presets are tuned around a real Prusa CORE One+ HF hardware loop ([docs/core-one-signoff.md](docs/core-one-signoff.md)) plus generic starters.
- **No multi-material AMS/MMU color painting:** Single-extruder toolpaths, per-Z pauses/`M600`, and sequential `ByObject` plating are the current focus.
- **No frozen internal APIs:** Crates and `PrintConfig` schemas change freely whenever an experiment needs a cleaner abstraction.

## Crate Map & Experiment Loop

| Crate | Layer | What Lives Here |
|---|---|---|
| [`crates/geom`](crates/geom) | `L0` | Fixed-point `i64` nanometer coordinates, primitives, bounding boxes |
| [`crates/clip`](crates/clip) | `L1` | Sole 2D geometry kernel seam (`clipper2_rust`, `i_overlay`, `boostvoronoi`) |
| [`crates/mesh`](crates/mesh) | `L1` | Topology inspection, welding, manifold repair (`repair_mesh`), sample shapes |
| [`crates/config`](crates/config) | `L2` | `PrintConfig`, Orca/Bambu JSON profile inheritance, plate/object/modifier overrides |
| [`crates/slice`](crates/slice) | `L2` | Z-slicing, Arachne walls, infill, bridges, overhangs, scarf seams, ironing, supports, DFM |
| [`crates/gcode`](crates/gcode) | `L2` | Kinematics, flow capping, `G2`/`G3` arcs, Marlin/`MarlinBuddy`/Klipper/`.bgcode`, `evaluate_gcode`, 2D IoU diff |
| [`crates/io`](crates/io) | `L3` | STL and multi-plate `.3mf` import/export |
| [`crates/engine`](crates/engine) | `L4` | Typed command engine, session state, undo/redo, A/B diffing, LAN printer clients |
| [`crates/mcp`](crates/mcp) | `L5` | MCP server (`--connect` to live Studio or `--standalone` headless) |
| [`crates/viewport`](crates/viewport) / [`crates/viewport-gpu`](crates/viewport-gpu) | `L5` | Headless software PNG renderer and 4× MSAA `wgpu` 3D previewer |

Typical R&D loop after editing `crates/slice`, `crates/clip`, or `crates/gcode`:

```sh
cargo xtask fast                                                                    # fmt, clippy, layer & licence checks, wasm, unit tests
cargo run --release -p layercraft-cli -- compare baseline.gcode experiment.gcode    # physical metric + 2D swept-width IoU delta
cargo run --release -p layercraft-cli -- eval experiment.gcode                      # non-finite, bounds, flow, Z-hop & layer continuity invariants
cargo run --release -p layercraft-cli -- printer upload part.3mf --printer myprinter --binary --print
```

## Quick Start

```sh
# Desktop Studio (native eframe + wgpu)
cargo run --release -p layercraft
cargo run --release -p layercraft -- --sample bridge_arch --preview

# Headless CLI (slice, repair, render, evaluate, A/B compare, script, MCP)
cargo run --release -p layercraft-cli -- slice part.stl -o part.bgcode --binary --repair
cargo run --release -p layercraft-cli -- repair broken.stl -o fixed.stl
cargo run --release -p layercraft-cli -- render part.stl -o preview.png --mode preview
cargo run --release -p layercraft-cli -- run script.json
cargo run --release -p layercraft-cli -- commands

# Browser WASM + Web Workers (requires `trunk`; `wasm32-unknown-unknown` is in rust-toolchain.toml)
cd apps/layercraft-web && trunk serve

# Verification gates (`fast` runs standalone; `ci` also runs the optional OrcaSlicer oracle + ladder)
cargo xtask fast
cargo xtask ci
```

To attach an MCP client (`Claude Code`, `Cursor`, `Claude Desktop`, `Antigravity`) to either headless sessions or an open Studio window:

```sh
cargo build --release -p layercraft -p layercraft-cli
claude mcp add layercraft -- /path/to/layercraft/target/release/layercraft-cli mcp
```

See [docs/mcp.md](docs/mcp.md) for `--connect` / `--standalone` flags and tool schemas.

## Docs

- [docs/architecture.md](docs/architecture.md) & [docs/layers.md](docs/layers.md) — workspace structure, `L0`–`L5` boundaries, and 2D kernel seam
- [docs/non-planar.md](docs/non-planar.md) — conformal 3D top surfaces, geometry-aware Z-banding, animated examples & setting reference
- [docs/mcp.md](docs/mcp.md) — MCP tools, Live Studio IPC, and command automation
- [docs/oracle.md](docs/oracle.md) & [docs/ladder.md](docs/ladder.md) — analytic/black-box oracle (`6/6`) and 11-tier complexity ladder (`47/47`)
- [docs/core-one-signoff.md](docs/core-one-signoff.md) — physical validation log on Prusa CORE One+ HF
- [ROADMAP.md](ROADMAP.md) & [AGENTS.md](AGENTS.md) — phase history, open work, and agent rules

## Licence, Provenance & Safety

Licensed under **[GNU AGPL-3.0-or-later](LICENSE)**.

**Why AGPL-3.0-or-later?** LayerCraft was built with AI coding assistants whose foundation models were likely trained on public GPL/AGPL 3D slicer repositories (`Slic3r`, `PrusaSlicer`, `OrcaSlicer`, `BambuStudio`, `CuraEngine`). Even though contributors and agents do **not** read, copy, port, or link copyleft source code, assets, vendor profile trees, or dependencies during development—and all third-party crates remain audited permissive in [THIRD-PARTY-LICENSES.txt](THIRD-PARTY-LICENSES.txt) (`cargo xtask licences --check`)—AI-assisted code cannot claim strict legal "clean-room" isolation. Licensing under `AGPL-3.0-or-later` respects the copyleft ecosystem and avoids any ambiguity.

**No Warranty & Hardware Safety:** This software is provided **AS-IS** without warranty of any kind ([LICENSE](LICENSE), [DISCLAIMER.md](DISCLAIMER.md)). Generated `.gcode` / `.bgcode` drives heated nozzles, beds, and motion hardware—always inspect toolpaths, temperatures, and travel bounds before printing. LayerCraft is an independent project and is not affiliated with, sponsored by, or endorsed by any third-party slicer or printer vendor; see [ATTRIBUTION.md](ATTRIBUTION.md).
