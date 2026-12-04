# Independence, Provenance & Safety Disclaimer

LayerCraft is an independent project and is not affiliated with, endorsed by, derived from, or connected to OrcaSlicer, PrusaSlicer, Bambu Studio, SuperSlicer, UltiMaker Cura / CuraEngine, or Slic3r.

## Provenance & AI-Assisted Development
- Contributors and AI agents do **not** read, copy, translate, link, or decompile external slicer source code, binaries, icons, or vendor profile trees.
- Algorithms are implemented from public file format specifications (STL, 3MF, G-code), geometric literature, and first-principles engineering, with third-party dependencies audited against a permissive allowlist (`cargo xtask licences --check`).
- External slicers (such as an installed `OrcaSlicer` CLI in `tools/orca-oracle/`) are run strictly out-of-process as black-box behavioral and physical-statistics oracles on synthetic test meshes.
- Because LayerCraft was written with AI coding assistants whose models were likely trained on public copyleft slicer repositories, we do **not** claim strict legal "clean-room" isolation, and the repository is licensed under `AGPL-3.0-or-later` (`LICENSE`).

## Hardware Safety & No Warranty
This software is experimental and provided **AS-IS** without warranty of any kind (see `LICENSE`). Slicing output drives physical 3D printers with high temperatures and moving axes; always inspect generated toolpaths, temperatures, speeds, and bounds before running a print.
