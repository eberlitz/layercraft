# Architecture

| Layer | Crates | Role |
|---|---|---|
| L0 | `layercraft-geom` | Fixed-point `i64` nanometer 2D geometry (`Point2`, `Polygon`, `ExPolygon`), 3D `TriangleMesh`, `Aabb3`, exact coordinate conversions |
| L1 | `layercraft-clip`, `layercraft-mesh` | `layercraft-clip` is the sole 2D geometry kernel seam (booleans, offsetting, Voronoi medial axis, line clipping, simplification); `layercraft-mesh` performs mesh inspection, deterministic `repair_mesh`, bed grounding/centering, sample primitives, and Z-plane slicing |
| L2 | `layercraft-config`, `layercraft-slice`, `layercraft-gcode` | Validated print configuration, JSON profile inheritance & presets, per-plate/object/modifier overrides; deterministic parallel slicing stages (classic & Arachne variable-width walls, monotonic/concentric skins, rectilinear/grid/gyroid/cubic infill, bridges, overhangs, scarf seams, ironing, Grid/Snug/Organic Tree supports, DFM checks, extended bed adhesion); volumetric extrusion, `G2`/`G3` arc fitting, Klipper/Marlin/`MarlinBuddy` + `.bgcode` v1 emitters, `evaluate_gcode`, and 2D swept-width IoU diffing |
| L3 | `layercraft-io` | Pure-Rust binary/ASCII STL, multi-plate `.3mf` import/export, and LAN printer upload (`PrusaLink`, `Prusa Connect Local`, `OctoPrint`, `Moonraker`) |
| L4 | `layercraft-engine` | Stateful multi-plate `Session`, undo/redo history, JSON-schema typed `CommandRegistry`, A/B diffing, and shared WASM Web Worker protocol |
| L5 | `layercraft-viewport`, `layercraft-viewport-gpu`, `layercraft-ui-egui`, `layercraft-mcp` | 3D camera, 7 preview color modes & headless CPU PNG renderer (`A \| B \| Diff`); 4× MSAA instanced `wgpu` + `egui-wgpu` 3D viewport; shared `egui` desktop/browser Studio UI; stdio + Live Studio IPC JSON-RPC 2.0 MCP server |
| Testkit | `layercraft-testkit` | Procedural watertight test meshes and hostile input generators (dev-dependencies only) |
| Apps | `layercraft`, `layercraft-cli`, `layercraft-web` | Native desktop Studio (`eframe` + `wgpu`), headless CLI (`slice`, `repair`, `profiles`, `resolve-profile`, `render`, `eval`, `compare`, `printer`, `commands`, `run`, `mcp`, `licences`), browser WASM + `slice_worker` Web Worker app |
| Tooling | `xtask` | Workspace gates (`layers`, `licences`, `wasm`, `fast`, `oracle`, `ladder`, `ci`) |

How layer rules and the 2D kernel seam are enforced: [layers.md](layers.md).
