//! Conformal non-planar top-surface detection, planar bulk trimming, and 3D toolpath generation.

use std::f64::consts::{FRAC_PI_4, SQRT_2};

use layercraft_clip::{
    JoinType, clip_polylines, clip_polylines_difference, difference, intersection, offset,
    simplify, union, union_polygons,
};
use layercraft_config::{NonPlanarMode, PrintConfig};
use layercraft_geom::{ExPolygon, Point2, Polygon, ToolheadEnvelope, TriangleMesh, mm_to_nm};
use layercraft_mesh::{TopSurfaceHeightfield, TopSurfaceSample};

use crate::{
    ExtrusionPath, ExtrusionRole, HatchSegmentsGrid, SliceError, SlicedLayer,
    apply_flow_and_cooling, build_scanline_row_hits, extract_rectilinear_hatch_segments,
    generate_rectilinear_hatch, stadium_spacing_mm,
};

fn planar_trim_tolerance_mm(n_conf: usize, nom_h: f64) -> f64 {
    if n_conf <= 1 {
        0.02
    } else {
        (0.40 * nom_h).clamp(0.02, 0.09)
    }
}

/// One Z-banded set of conformal non-planar top layers anchored after a planar ceiling.
pub(crate) struct ConformalBand {
    /// Planar Z ceiling (`z_top_mm - z_shift_mm`) immediately after which these layers interleave.
    pub(crate) z_band_hi_eff: f64,
    /// Ordered conformal layers (`ExtrusionRole::TopSurface`) for this band.
    pub(crate) layers: Vec<SlicedLayer>,
}

/// Raw planar slice footprints of a sibling plate object for multi-object `ByLayer` clearance.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SiblingLayerFootprint<'a> {
    pub(crate) z_top_mm: f64,
    pub(crate) regions: &'a [ExPolygon],
}

#[derive(Debug, Clone, Copy)]
struct ZBandSpec {
    z_lo: f64,
    z_hi: f64,
    is_trailing_single: bool,
}

struct AnalyzedBand {
    z_band_hi_eff: f64,
    prev_band_hi_eff: Option<f64>,
    is_last_band: bool,
    /// Top-pass conformal regions `Omega_{P-1}`.
    regions: Vec<ExPolygon>,
    /// Progressive nested pass regions `Omega_0 subseteq ... subseteq Omega_{P-1}`.
    pass_regions: Vec<Vec<ExPolygon>>,
    min_region_z: f64,
    max_region_z: f64,
    /// Per-grid-vertex bottom Z of the active conformal shell (aligned with `vx_n * vy_n`).
    trim_shell_bottom: Vec<Option<f64>>,
    /// Band sibling obstruction points `(x, y, z_eff)` for `PlanarObstructionGrid`.
    sibling_points: Vec<(f64, f64, f64)>,
    /// Downward Minkowski clearance ceiling `Z_env^{(b)}` on the `(vx_n, vy_n)` vertex grid
    /// (`None` if the grid vertex was outside the band evaluation window).
    z_env: Vec<Option<f64>>,
}

struct ConformalAnalysis {
    sampler: TopSurfaceHeightfield,
    origin_x: f64,
    origin_y: f64,
    step: f64,
    vx_n: usize,
    vy_n: usize,
    all_regions: Vec<ExPolygon>,
    global_pass_union: Vec<Vec<ExPolygon>>,
    min_region_z: f64,
    bands: Vec<AnalyzedBand>,
}

/// Detect conformal non-planar top regions across one or more Z bands, trim overlapping
/// planar bulk, and generate smooth 3D [`ExtrusionRole::TopSurface`] layers per band.
pub(crate) fn apply_conformal_top_to_object_layers(
    prepared_mesh: &TriangleMesh,
    planar_layers: &mut Vec<SlicedLayer>,
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
    compact_emptied: bool,
) -> Result<Vec<ConformalBand>, SliceError> {
    apply_conformal_top_to_object_layers_with_siblings(
        prepared_mesh,
        planar_layers,
        config,
        object_id,
        z_shift_mm,
        compact_emptied,
        &[],
    )
}

/// Detect conformal non-planar top regions while respecting sibling plate objects in `ByLayer` mode.
pub(crate) fn apply_conformal_top_to_object_layers_with_siblings(
    prepared_mesh: &TriangleMesh,
    planar_layers: &mut Vec<SlicedLayer>,
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
    compact_emptied: bool,
    sibling_layers: &[SiblingLayerFootprint<'_>],
) -> Result<Vec<ConformalBand>, SliceError> {
    if !config.non_planar.enabled || config.non_planar.mode != NonPlanarMode::ConformalTop {
        return Ok(Vec::new());
    }
    if !non_planar_params_sane(config) || planar_layers.is_empty() {
        return Ok(Vec::new());
    }

    let toolhead_env = config.effective_toolhead_envelope();
    let Some(analysis) = analyze_conformal_regions(
        prepared_mesh,
        planar_layers,
        config,
        object_id,
        z_shift_mm,
        &toolhead_env,
        sibling_layers,
    )?
    else {
        return Ok(Vec::new());
    };

    trim_planar_layers_for_conformal(
        &analysis,
        planar_layers,
        config,
        object_id,
        z_shift_mm,
        compact_emptied,
    )?;

    let global_pass_toolpaths = if analysis.bands.len() > 1 {
        Some(build_global_pass_toolpaths(
            &analysis.global_pass_union,
            config,
        )?)
    } else {
        None
    };

    let partitioned_band_frags = if let Some(ref global_passes) = global_pass_toolpaths {
        let mut planar_grids = Vec::with_capacity(analysis.bands.len());
        for band in &analysis.bands {
            let planar_end_idx =
                find_planar_insertion_idx(planar_layers, band.z_band_hi_eff, z_shift_mm)
                    .unwrap_or_else(|| planar_layers.len().saturating_sub(1));
            let band_planar = planar_layers
                .get(..=planar_end_idx)
                .unwrap_or(planar_layers.as_slice());
            planar_grids.push(collect_planar_obstructions(
                band.min_region_z,
                band.z_band_hi_eff,
                band_planar,
                &[],
                &band.sibling_points,
                config,
                object_id,
                z_shift_mm,
            ));
        }
        Some(partition_multi_band_global_hatch(
            &analysis,
            &planar_grids,
            global_passes,
            &toolhead_env,
            config,
            z_shift_mm,
        )?)
    } else {
        None
    };

    let mut out_bands = Vec::with_capacity(analysis.bands.len());
    let mut prior_conformal_layers: Vec<SlicedLayer> = Vec::new();
    for (band_idx, band) in analysis.bands.iter().enumerate() {
        let planar_end_idx =
            find_planar_insertion_idx(planar_layers, band.z_band_hi_eff, z_shift_mm)
                .unwrap_or_else(|| planar_layers.len().saturating_sub(1));
        let band_planar = planar_layers
            .get(..=planar_end_idx)
            .unwrap_or(planar_layers.as_slice());
        let planar_obstructions = collect_planar_obstructions(
            band.min_region_z,
            band.z_band_hi_eff,
            band_planar,
            &prior_conformal_layers,
            &band.sibling_points,
            config,
            object_id,
            z_shift_mm,
        );
        let band_frags = partitioned_band_frags
            .as_ref()
            .and_then(|all_b| all_b.get(band_idx))
            .map(Vec::as_slice);
        let layers = generate_conformal_layers_for_band(
            &analysis.sampler,
            &analysis,
            band,
            &planar_obstructions,
            &toolhead_env,
            config,
            object_id,
            z_shift_mm,
            planar_end_idx + 1,
            global_pass_toolpaths.as_deref(),
            band_frags,
        )?;
        if !layers.is_empty() {
            prior_conformal_layers.extend(layers.iter().cloned());
            out_bands.push(ConformalBand {
                z_band_hi_eff: band.z_band_hi_eff,
                layers,
            });
        }
    }

    Ok(out_bands)
}

/// Find the index of the last planar layer whose `z_top_mm - z_shift_mm <= z_band_hi_eff + 1e-4`.
pub(crate) fn find_planar_insertion_idx(
    planar_layers: &[SlicedLayer],
    z_band_hi_eff: f64,
    z_shift_mm: f64,
) -> Option<usize> {
    let mut best = None;
    for (idx, layer) in planar_layers.iter().enumerate() {
        let z_eff = layer.z_top_mm - z_shift_mm;
        if z_eff <= z_band_hi_eff + 1e-4 {
            best = Some(idx);
        }
    }
    best
}

/// Interleave Z-banded conformal layers immediately after their corresponding planar ceiling layers.
pub(crate) fn interleave_conformal_bands(
    layers: &mut Vec<SlicedLayer>,
    bands: Vec<ConformalBand>,
    z_shift_mm: f64,
) {
    if bands.is_empty() {
        return;
    }
    let n_planar = layers.len();
    let mut buckets: Vec<Vec<SlicedLayer>> = vec![Vec::new(); n_planar];
    let mut trailing: Vec<SlicedLayer> = Vec::new();
    for band in bands {
        if band.layers.is_empty() {
            continue;
        }
        if let Some(idx) = find_planar_insertion_idx(layers, band.z_band_hi_eff, z_shift_mm)
            && let Some(bucket) = buckets.get_mut(idx)
        {
            bucket.extend(band.layers);
        } else {
            trailing.extend(band.layers);
        }
    }

    let planar = std::mem::take(layers);
    let extra: usize = buckets.iter().map(Vec::len).sum::<usize>() + trailing.len();
    let mut combined = Vec::with_capacity(planar.len() + extra);
    for (idx, layer) in planar.into_iter().enumerate() {
        combined.push(layer);
        if let Some(bucket) = buckets.get_mut(idx) {
            combined.append(bucket);
        }
    }
    combined.extend(trailing);
    for (i, l) in combined.iter_mut().enumerate() {
        l.index = i;
    }
    *layers = combined;
}

/// Shift every layer's `z_top_mm` and any per-vertex `point_z_mm` by `z_shift_mm`.
pub(crate) fn shift_conformal_bands_z(bands: &mut [ConformalBand], z_shift_mm: f64) {
    if z_shift_mm.abs() <= 1e-9 {
        return;
    }
    for band in bands {
        for layer in &mut band.layers {
            layer.z_top_mm += z_shift_mm;
            for path in &mut layer.paths {
                if let Some(ref mut z_ov) = path.z_top_mm_override {
                    *z_ov += z_shift_mm;
                }
                for z in &mut path.point_z_mm {
                    *z += z_shift_mm;
                }
            }
        }
    }
}

fn non_planar_params_sane(config: &PrintConfig) -> bool {
    let np = &config.non_planar;
    np.conformal_layers > 0
        && np.max_slope_deg.is_finite()
        && np.max_slope_deg > 0.0
        && np.nozzle_clearance_deg.is_finite()
        && np.nozzle_clearance_deg > 0.0
        && np.nozzle_tip_clearance_mm.is_finite()
        && np.nozzle_tip_clearance_mm > 0.0
        && np.chord_length_mm.is_finite()
        && np.chord_length_mm > 0.02
        && np.min_region_area_mm2.is_finite()
        && np.min_region_area_mm2 > 0.0
        && config.process.layer_height_mm.is_finite()
        && config.process.layer_height_mm > 0.0
        && config.process.solid_infill_width_mm.is_finite()
        && config.process.solid_infill_width_mm > 0.0
}

#[derive(Debug, Clone, Copy)]
struct SurfaceVertexInfo {
    sample: TopSurfaceSample,
    relief_mm: f64,
    any_sloped_nb: bool,
    qualifying: bool,
}

struct ObstacleHeightGrid {
    origin_x: f64,
    origin_y: f64,
    step: f64,
    nx: usize,
    ny: usize,
    cells: Vec<f64>,
    block_nx: usize,
    block_ny: usize,
    block_max_z: Vec<f64>,
    max_z: f64,
}

impl ObstacleHeightGrid {
    fn new(origin_x: f64, origin_y: f64, step: f64, nx: usize, ny: usize) -> Self {
        let total = nx.saturating_mul(ny);
        Self {
            origin_x,
            origin_y,
            step,
            nx,
            ny,
            cells: vec![f64::NEG_INFINITY; total],
            block_nx: 0,
            block_ny: 0,
            block_max_z: Vec::new(),
            max_z: f64::NEG_INFINITY,
        }
    }

    fn raise_cell(&mut self, gx: usize, gy: usize, z_mm: f64) {
        if gx < self.nx
            && gy < self.ny
            && let Some(slot) = self.cells.get_mut(gy * self.nx + gx)
            && z_mm > *slot
        {
            *slot = z_mm;
        }
    }

    fn raise_world(&mut self, x_mm: f64, y_mm: f64, z_mm: f64) {
        if self.nx == 0 || self.ny == 0 || !x_mm.is_finite() || !y_mm.is_finite() {
            return;
        }
        let gx_i = ((x_mm - self.origin_x) / self.step).round() as isize;
        let gy_i = ((y_mm - self.origin_y) / self.step).round() as isize;
        if gx_i >= 0 && gx_i < self.nx as isize && gy_i >= 0 && gy_i < self.ny as isize {
            self.raise_cell(gx_i as usize, gy_i as usize, z_mm);
        }
    }

    fn finalize_blocks(&mut self) {
        if self.nx == 0 || self.ny == 0 {
            return;
        }
        self.block_nx = self.nx.div_ceil(8);
        self.block_ny = self.ny.div_ceil(8);
        self.block_max_z = vec![f64::NEG_INFINITY; self.block_nx.saturating_mul(self.block_ny)];
        let mut global_max = f64::NEG_INFINITY;
        for by in 0..self.block_ny {
            let y0 = by * 8;
            let y1 = (y0 + 8).min(self.ny);
            for bx in 0..self.block_nx {
                let x0 = bx * 8;
                let x1 = (x0 + 8).min(self.nx);
                let mut bmax = f64::NEG_INFINITY;
                for uy in y0..y1 {
                    for ux in x0..x1 {
                        if let Some(&v) = self.cells.get(uy * self.nx + ux)
                            && v > bmax
                        {
                            bmax = v;
                        }
                    }
                }
                if let Some(slot) = self.block_max_z.get_mut(by * self.block_nx + bx) {
                    *slot = bmax;
                }
                if bmax > global_max {
                    global_max = bmax;
                }
            }
        }
        self.max_z = global_max;
    }

    #[allow(clippy::too_many_arguments)]
    fn update_z_env_at(
        &self,
        x_mm: f64,
        y_mm: f64,
        min_band_z: f64,
        reach_mm: f64,
        env_padded: &ToolheadEnvelope,
        cur_env_z: &mut f64,
        block_scratch: &mut Vec<(f64, usize, usize)>,
    ) {
        if self.nx == 0
            || self.ny == 0
            || !self.max_z.is_finite()
            || self.max_z <= min_band_z
            || self.max_z <= *cur_env_z
        {
            return;
        }

        let block_span = 8.0 * self.step;
        let bx0_i = (((x_mm - reach_mm - self.origin_x) / block_span).floor() as isize)
            .clamp(0, (self.block_nx as isize) - 1) as usize;
        let bx1_i = (((x_mm + reach_mm - self.origin_x) / block_span).floor() as isize)
            .clamp(0, (self.block_nx as isize) - 1) as usize;
        let by0_i = (((y_mm - reach_mm - self.origin_y) / block_span).floor() as isize)
            .clamp(0, (self.block_ny as isize) - 1) as usize;
        let by1_i = (((y_mm + reach_mm - self.origin_y) / block_span).floor() as isize)
            .clamp(0, (self.block_ny as isize) - 1) as usize;

        block_scratch.clear();
        for by in by0_i..=by1_i {
            let uy0 = by * 8;
            let uy1 = (uy0 + 8).min(self.ny).saturating_sub(1);
            let box_y0 = self.origin_y + (uy0 as f64) * self.step;
            let box_y1 = self.origin_y + (uy1 as f64) * self.step;
            for bx in bx0_i..=bx1_i {
                let bmax = self
                    .block_max_z
                    .get(by * self.block_nx + bx)
                    .copied()
                    .unwrap_or(f64::NEG_INFINITY);
                if bmax <= min_band_z || bmax <= *cur_env_z {
                    continue;
                }
                let ux0 = bx * 8;
                let ux1 = (ux0 + 8).min(self.nx).saturating_sub(1);
                let box_x0 = self.origin_x + (ux0 as f64) * self.step;
                let box_x1 = self.origin_x + (ux1 as f64) * self.step;
                let min_dz = env_padded.min_dz_over_box(
                    box_x0 - x_mm,
                    box_x1 - x_mm,
                    box_y0 - y_mm,
                    box_y1 - y_mm,
                );
                let upper = bmax - min_dz;
                if upper > *cur_env_z {
                    block_scratch.push((upper, bx, by));
                }
            }
        }

        block_scratch.sort_by(|a, b| b.0.total_cmp(&a.0));

        for &(upper, bx, by) in block_scratch.iter() {
            if upper <= *cur_env_z {
                break;
            }
            let x0 = bx * 8;
            let x1 = (x0 + 8).min(self.nx);
            let y0 = by * 8;
            let y1 = (y0 + 8).min(self.ny);
            for uy in y0..y1 {
                let dy = self.origin_y + (uy as f64) * self.step - y_mm;
                for ux in x0..x1 {
                    let obs_z = self
                        .cells
                        .get(uy * self.nx + ux)
                        .copied()
                        .unwrap_or(f64::NEG_INFINITY);
                    if obs_z <= min_band_z || obs_z <= *cur_env_z {
                        continue;
                    }
                    let dx = self.origin_x + (ux as f64) * self.step - x_mm;
                    let cand = obs_z - env_padded.min_dz_at(dx, dy);
                    if cand > *cur_env_z {
                        *cur_env_z = cand;
                    }
                }
            }
        }
    }
}

struct SiblingObstacleData {
    grid: ObstacleHeightGrid,
    points: Vec<(f64, f64, f64)>,
}

#[allow(clippy::too_many_arguments)]
fn build_sibling_obstacle_grid(
    sibling_layers: &[SiblingLayerFootprint<'_>],
    aabb_min_x: f64,
    aabb_max_x: f64,
    aabb_min_y: f64,
    aabb_max_y: f64,
    z_lo: f64,
    z_hi: f64,
    shell_thickness: f64,
    base_step: f64,
    env_padded: &ToolheadEnvelope,
) -> Option<SiblingObstacleData> {
    if sibling_layers.is_empty() {
        return None;
    }
    let min_rel_z = z_lo - shell_thickness - 0.1;
    let max_rel_z = z_hi + 1e-4;
    let mut relevant: Vec<&SiblingLayerFootprint<'_>> = sibling_layers
        .iter()
        .filter(|sl| sl.z_top_mm > min_rel_z && sl.z_top_mm <= max_rel_z && !sl.regions.is_empty())
        .collect();
    if relevant.is_empty() {
        return None;
    }
    relevant.sort_by(|a, b| b.z_top_mm.total_cmp(&a.z_top_mm));

    let max_sib_z = relevant.first().map(|s| s.z_top_mm).unwrap_or(z_hi);
    let sib_reach = env_padded
        .max_xy_reach_mm((max_sib_z - z_lo).max(0.0))
        .max(2.0);
    let win_x0 = aabb_min_x - sib_reach;
    let win_x1 = aabb_max_x + sib_reach;
    let win_y0 = aabb_min_y - sib_reach;
    let win_y1 = aabb_max_y + sib_reach;

    let any_overlap = relevant.iter().any(|sl| {
        sl.regions.iter().any(|ex| {
            ex.aabb().is_some_and(|bb| {
                let (bx0, by0) = bb.min.to_mm();
                let (bx1, by1) = bb.max.to_mm();
                bx1 >= win_x0 && bx0 <= win_x1 && by1 >= win_y0 && by0 <= win_y1
            })
        })
    });
    if !any_overlap {
        return None;
    }

    let span_x = (win_x1 - win_x0).max(1.0);
    let span_y = (win_y1 - win_y0).max(1.0);
    let sib_step = base_step.max(span_x / 160.0).max(span_y / 160.0);
    let nx = ((span_x / sib_step).ceil() as usize + 1).clamp(1, 162);
    let ny = ((span_y / sib_step).ceil() as usize + 1).clamp(1, 162);
    let mut grid = ObstacleHeightGrid::new(win_x0, win_y0, sib_step, nx, ny);

    for sl in relevant {
        let lz = sl.z_top_mm;
        for ex in sl.regions {
            let Some(bb) = ex.aabb() else {
                continue;
            };
            let (bx0, by0) = bb.min.to_mm();
            let (bx1, by1) = bb.max.to_mm();
            if bx1 < win_x0 || bx0 > win_x1 || by1 < win_y0 || by0 > win_y1 {
                continue;
            }
            let gx0 = (((bx0.max(win_x0) - win_x0) / sib_step).floor() as isize)
                .clamp(0, (nx - 1) as isize) as usize;
            let gx1 = (((bx1.min(win_x1) - win_x0) / sib_step).ceil() as isize)
                .clamp(0, (nx - 1) as isize) as usize;
            let gy0 = (((by0.max(win_y0) - win_y0) / sib_step).floor() as isize)
                .clamp(0, (ny - 1) as isize) as usize;
            let gy1 = (((by1.min(win_y1) - win_y0) / sib_step).ceil() as isize)
                .clamp(0, (ny - 1) as isize) as usize;

            for gy in gy0..=gy1 {
                let cy = win_y0 + (gy as f64) * sib_step;
                for gx in gx0..=gx1 {
                    let cur = grid
                        .cells
                        .get(gy * nx + gx)
                        .copied()
                        .unwrap_or(f64::NEG_INFINITY);
                    if cur >= lz {
                        continue;
                    }
                    let cx = win_x0 + (gx as f64) * sib_step;
                    if let Ok(pt) = Point2::from_mm(cx, cy)
                        && ex.contains_point(pt)
                    {
                        grid.raise_cell(gx, gy, lz);
                    }
                }
            }

            let mut sample_poly_edges = |poly: &Polygon| {
                let n = poly.points.len();
                if n < 2 {
                    return;
                }
                for i in 0..n {
                    let (Some(&pa), Some(&pb)) = (poly.points.get(i), poly.points.get((i + 1) % n))
                    else {
                        continue;
                    };
                    let (ax, ay) = pa.to_mm();
                    let (bx, by) = pb.to_mm();
                    if ax.max(bx) < win_x0
                        || ax.min(bx) > win_x1
                        || ay.max(by) < win_y0
                        || ay.min(by) > win_y1
                    {
                        continue;
                    }
                    let dist = (bx - ax).hypot(by - ay);
                    let segs = ((dist / sib_step).ceil() as usize).clamp(1, 256);
                    for s in 0..=segs {
                        let t = (s as f64) / (segs as f64);
                        let px = ax + t * (bx - ax);
                        let py = ay + t * (by - ay);
                        if px >= win_x0 && px <= win_x1 && py >= win_y0 && py <= win_y1 {
                            grid.raise_world(px, py, lz);
                        }
                    }
                }
            };
            sample_poly_edges(&ex.outer);
            for hole in &ex.holes {
                sample_poly_edges(hole);
            }
        }
    }

    grid.finalize_blocks();
    if !grid.max_z.is_finite() {
        return None;
    }

    let mut sib_pts = Vec::new();
    for gy in 0..grid.ny {
        let py = grid.origin_y + (gy as f64) * grid.step;
        for gx in 0..grid.nx {
            let pz = grid
                .cells
                .get(gy * grid.nx + gx)
                .copied()
                .unwrap_or(f64::NEG_INFINITY);
            if pz.is_finite() && pz > min_rel_z {
                let px = grid.origin_x + (gx as f64) * grid.step;
                sib_pts.push((px, py, pz));
            }
        }
    }
    Some(SiblingObstacleData {
        grid,
        points: sib_pts,
    })
}

#[allow(clippy::too_many_arguments)]
fn analyze_conformal_regions(
    mesh: &TriangleMesh,
    planar_layers: &[SlicedLayer],
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
    toolhead_env: &ToolheadEnvelope,
    sibling_layers: &[SiblingLayerFootprint<'_>],
) -> Result<Option<ConformalAnalysis>, SliceError> {
    let sampler = TopSurfaceHeightfield::rasterize(mesh);
    let Some(aabb) = sampler.aabb() else {
        return Ok(None);
    };

    let np = &config.non_planar;
    let span_x = (aabb.max.x - aabb.min.x).max(0.1);
    let span_y = (aabb.max.y - aabb.min.y).max(0.1);
    let max_span = span_x.max(span_y);
    let min_step = (0.65 * np.chord_length_mm).clamp(0.30, 0.50);
    let step = (max_span / 220.0).max(min_step).max(max_span / 316.0);
    let nx = ((span_x / step).ceil() as usize).clamp(1, 317);
    let ny = ((span_y / step).ceil() as usize).clamp(1, 317);
    // Add 1 exterior border ring on all 4 sides so Marching Squares loops always close cleanly,
    // keeping total grid dimensions <= 320.
    let vx_n = nx + 3;
    let vy_n = ny + 3;
    let origin_x = aabb.min.x - step;
    let origin_y = aabb.min.y - step;
    let total = vx_n.saturating_mul(vy_n);

    let mut samples: Vec<Option<TopSurfaceSample>> = Vec::with_capacity(total);
    let mut has_surface_mask = vec![false; total];
    for vy in 0..vy_n {
        let cy = origin_y + (vy as f64) * step;
        for vx in 0..vx_n {
            let s = if vx == 0 || vx + 1 == vx_n || vy == 0 || vy + 1 == vy_n {
                None
            } else {
                let cx = origin_x + (vx as f64) * step;
                sampler.sample_at(cx, cy)
            };
            if s.is_some()
                && let Some(slot) = has_surface_mask.get_mut(vy * vx_n + vx)
            {
                *slot = true;
            }
            samples.push(s);
        }
    }

    let effective_max_slope_deg = np
        .max_slope_deg
        .min((toolhead_env.cone_deg() - 0.25).max(0.5))
        .clamp(0.5, 89.5);
    let neighbor_slope_cap_deg = (effective_max_slope_deg + 2.0).clamp(1.0, 89.0);
    let tan_smooth_jump = neighbor_slope_cap_deg.to_radians().tan();

    let mut vertex_info: Vec<Option<SurfaceVertexInfo>> = vec![None; total];
    let mut visited: Vec<bool> = vec![false; total];
    let mut bfs_queue: Vec<usize> = Vec::new();
    let mut comp_indices: Vec<usize> = Vec::new();
    let mut qual_min_z = f64::INFINITY;
    let mut qual_max_z = f64::NEG_INFINITY;

    for vy in 1..(vy_n - 1) {
        for vx in 1..(vx_n - 1) {
            let idx = vy * vx_n + vx;
            if visited.get(idx).copied().unwrap_or(true) {
                continue;
            }
            let Some(Some(seed_s)) = samples.get(idx).copied() else {
                continue;
            };
            if let Some(slot) = visited.get_mut(idx) {
                *slot = true;
            }
            if !seed_s.slope_deg.is_finite() || seed_s.slope_deg > effective_max_slope_deg {
                if let Some(slot) = vertex_info.get_mut(idx) {
                    *slot = Some(SurfaceVertexInfo {
                        sample: seed_s,
                        relief_mm: 0.0,
                        any_sloped_nb: false,
                        qualifying: false,
                    });
                }
                continue;
            }

            bfs_queue.clear();
            comp_indices.clear();
            bfs_queue.push(idx);
            let mut head = 0usize;
            let mut comp_min_z = seed_s.z_mm;
            let mut comp_max_z = seed_s.z_mm;
            let mut comp_any_sloped = seed_s.slope_deg > 0.5;

            while let Some(&cur_idx) = bfs_queue.get(head) {
                head += 1;
                comp_indices.push(cur_idx);
                let Some(Some(cur_s)) = samples.get(cur_idx).copied() else {
                    continue;
                };
                comp_min_z = comp_min_z.min(cur_s.z_mm);
                comp_max_z = comp_max_z.max(cur_s.z_mm);
                if cur_s.slope_deg > 0.5 {
                    comp_any_sloped = true;
                }

                let cur_vx = (cur_idx % vx_n) as isize;
                let cur_vy = (cur_idx / vx_n) as isize;
                for dy in -1_isize..=1 {
                    let ny = cur_vy + dy;
                    if ny < 1 || ny >= (vy_n as isize) - 1 {
                        continue;
                    }
                    for dx in -1_isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = cur_vx + dx;
                        if nx < 1 || nx >= (vx_n as isize) - 1 {
                            continue;
                        }
                        let nb_idx = (ny as usize) * vx_n + (nx as usize);
                        if visited.get(nb_idx).copied().unwrap_or(true) {
                            continue;
                        }
                        let Some(Some(nb_s)) = samples.get(nb_idx).copied() else {
                            continue;
                        };
                        if !nb_s.slope_deg.is_finite() || nb_s.slope_deg > effective_max_slope_deg {
                            continue;
                        }
                        let d_xy = if dx != 0 && dy != 0 {
                            SQRT_2 * step
                        } else {
                            step
                        };
                        if (nb_s.z_mm - cur_s.z_mm).abs() <= d_xy * tan_smooth_jump + 0.08 {
                            if let Some(slot) = visited.get_mut(nb_idx) {
                                *slot = true;
                            }
                            bfs_queue.push(nb_idx);
                        }
                    }
                }
            }

            let comp_relief = (comp_max_z - comp_min_z).max(0.0);
            let qualifying = comp_relief > 0.05 && comp_any_sloped;
            for &v_idx in &comp_indices {
                let Some(Some(s)) = samples.get(v_idx).copied() else {
                    continue;
                };
                if let Some(slot) = vertex_info.get_mut(v_idx) {
                    *slot = Some(SurfaceVertexInfo {
                        sample: s,
                        relief_mm: comp_relief,
                        any_sloped_nb: comp_any_sloped,
                        qualifying,
                    });
                }
            }
            if qualifying {
                qual_min_z = qual_min_z.min(comp_min_z);
                qual_max_z = qual_max_z.max(comp_max_z);
            }
        }
    }

    if !qual_min_z.is_finite() || !qual_max_z.is_finite() {
        return Ok(None);
    }

    // Extrapolate 1 ring outward from valid mesh boundary vertices so Marching Squares contours
    // cross cleanly past outer rims and get clipped exactly by `slice_union`.
    let mut ext_info = vertex_info.clone();
    for vy in 1..(vy_n - 1) {
        for vx in 1..(vx_n - 1) {
            let idx = vy * vx_n + vx;
            if vertex_info.get(idx).copied().flatten().is_some() {
                continue;
            }
            let mut best_nb: Option<(f64, SurfaceVertexInfo)> = None;
            for dy in -1_isize..=1 {
                for dx in -1_isize..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let n_idx =
                        ((vy as isize + dy) as usize) * vx_n + ((vx as isize + dx) as usize);
                    if let Some(Some(info)) = vertex_info.get(n_idx).copied() {
                        let dist2 = (dx * dx + dy * dy) as f64;
                        if best_nb.is_none_or(|(bd, _)| dist2 < bd) {
                            best_nb = Some((dist2, info));
                        }
                    }
                }
            }
            if let Some((_, info)) = best_nb
                && let Some(slot) = ext_info.get_mut(idx)
            {
                *slot = Some(info);
            }
        }
    }

    let planar_z_eff: Vec<f64> = planar_layers
        .iter()
        .map(|l| l.z_top_mm - z_shift_mm)
        .collect();
    let nom_h = config.process.layer_height_mm;
    let n_conf = np.conformal_layers as usize;
    let shell_thickness = (n_conf as f64) * nom_h;
    let lower_shell_depth_mm = ((n_conf.saturating_sub(1)) as f64) * nom_h;
    let solid_w = config.process.solid_infill_width_mm;
    let pad_xy = 0.5 * SQRT_2 * step + 0.5 * solid_w + 0.05;
    let env_padded = if toolhead_env.is_isotropic_cone() && toolhead_env.tip_radius_mm() <= 1e-6 {
        toolhead_env.padded(pad_xy)
    } else {
        toolhead_env
            .padded(pad_xy)
            .with_tip_radius(toolhead_env.tip_radius_mm() + 0.05)
    };
    let band_specs = partition_z_bands_geometry_aware(
        qual_min_z,
        qual_max_z,
        &planar_z_eff,
        &vertex_info,
        vx_n,
        vy_n,
        origin_x,
        origin_y,
        step,
        &env_padded,
        np.nozzle_tip_clearance_mm,
        nom_h,
        shell_thickness,
        lower_shell_depth_mm,
        toolhead_env.min_overhang_z_mm(),
    );
    if band_specs.is_empty() {
        return Ok(None);
    }
    let simp_nm = mm_to_nm(0.03)?;
    let lower_min_area = (0.20 * np.min_region_area_mm2)
        .max(1.5)
        .min(np.min_region_area_mm2);
    let is_multi_band = band_specs.len() > 1;
    let band_min_area = if is_multi_band {
        (0.04 * np.min_region_area_mm2).clamp(0.25, np.min_region_area_mm2)
    } else {
        np.min_region_area_mm2
    };

    // Global qualifying conformal surface mask (across all Z) rejects tiny isolated islands
    // while allowing narrow lower-corner Z-stripes of a large surface in multi-band mode.
    let mut phi_global_qual = vec![-1.0_f64; total];
    for vy in 1..(vy_n - 1) {
        for vx in 1..(vx_n - 1) {
            let idx = vy * vx_n + vx;
            let Some(Some(info)) = ext_info.get(idx).copied() else {
                continue;
            };
            let s = info.sample;
            let phi_slope =
                (effective_max_slope_deg - s.slope_deg) / effective_max_slope_deg.max(1.0);
            let phi_relief = if s.slope_deg <= 0.5 && !info.any_sloped_nb {
                -0.25
            } else {
                ((info.relief_mm - 0.05) / 0.15).clamp(-1.0, 1.0)
            };
            if let Some(slot) = phi_global_qual.get_mut(idx) {
                *slot = phi_slope.min(phi_relief);
            }
        }
    }
    let keep_global_hole = |h: &Polygon| -> bool {
        if h.points.len() < 3 || h.area_mm2().abs() < 0.25 {
            return false;
        }
        if h.area_mm2().abs() >= 100.0 {
            return true;
        }
        let Some(bb) = h.aabb() else {
            return false;
        };
        let (min_x, min_y) = bb.min.to_mm();
        let (max_x, max_y) = bb.max.to_mm();
        let vx0 =
            (((min_x - origin_x) / step).floor() as isize).clamp(1, (vx_n as isize) - 2) as usize;
        let vx1 =
            (((max_x - origin_x) / step).ceil() as isize).clamp(1, (vx_n as isize) - 2) as usize;
        let vy0 =
            (((min_y - origin_y) / step).floor() as isize).clamp(1, (vy_n as isize) - 2) as usize;
        let vy1 =
            (((max_y - origin_y) / step).ceil() as isize).clamp(1, (vy_n as isize) - 2) as usize;
        let mut checked = 0usize;
        for vy in vy0..=vy1 {
            let cy = origin_y + (vy as f64) * step;
            for vx in vx0..=vx1 {
                let cx = origin_x + (vx as f64) * step;
                let Ok(pt) = Point2::from_mm(cx, cy) else {
                    continue;
                };
                if !h.contains_point(pt) {
                    continue;
                }
                checked += 1;
                let idx = vy * vx_n + vx;
                if !has_surface_mask.get(idx).copied().unwrap_or(false) {
                    return true;
                }
                let Some(Some(info)) = vertex_info.get(idx).copied() else {
                    return true;
                };
                if info.sample.slope_deg > effective_max_slope_deg {
                    return true;
                }
            }
        }
        if checked == 0 {
            for vy in vy0..=vy1 {
                for vx in vx0..=vx1 {
                    let idx = vy * vx_n + vx;
                    if phi_global_qual.get(idx).copied().unwrap_or(0.0) < 0.0 {
                        if !has_surface_mask.get(idx).copied().unwrap_or(false) {
                            return true;
                        }
                        let Some(Some(info)) = vertex_info.get(idx).copied() else {
                            return true;
                        };
                        if info.sample.slope_deg > effective_max_slope_deg {
                            return true;
                        }
                    }
                }
            }
            let mx = 0.5 * (min_x + max_x);
            let my = 0.5 * (min_y + max_y);
            return match sampler.sample_at(mx, my) {
                None => true,
                Some(s) => s.slope_deg > effective_max_slope_deg,
            };
        }
        false
    };
    let global_qual_loops =
        marching_squares_loops(&phi_global_qual, vx_n, vy_n, origin_x, origin_y, step)?;
    let global_qual_mask: Vec<ExPolygon> = if global_qual_loops.is_empty() {
        Vec::new()
    } else {
        union_polygons(&global_qual_loops)?
            .into_iter()
            .filter_map(|ex| {
                let outer = simplify(&ex.outer, simp_nm);
                if outer.points.len() < 3 {
                    return None;
                }
                let holes = ex
                    .holes
                    .into_iter()
                    .filter(|h| keep_global_hole(h))
                    .map(|h| simplify(&h, simp_nm))
                    .filter(|h| h.points.len() >= 3 && h.area_mm2().abs() >= 0.25)
                    .collect();
                let cleaned = ExPolygon::new(outer, holes);
                (cleaned.area_mm2() >= np.min_region_area_mm2).then_some(cleaned)
            })
            .collect()
    };
    if global_qual_mask.is_empty() {
        return Ok(None);
    }

    let mut footprint_cache: Option<Vec<ExPolygon>> = None;
    let mut prior_conformal_top: Vec<Option<f64>> = vec![None; total];
    let mut prior_pass_covered: Vec<Vec<bool>> = vec![vec![false; total]; n_conf];
    let mut prior_band_pass_regions: Vec<Vec<ExPolygon>> = vec![Vec::new(); n_conf];
    let mut prev_band_hi_eff: Option<f64> = None;
    let mut global_min_region_z = f64::INFINITY;
    let mut analyzed_bands = Vec::with_capacity(band_specs.len());
    let mut all_regions = Vec::new();
    let mut block_scratch: Vec<(f64, usize, usize)> = Vec::new();

    let trim_tol = planar_trim_tolerance_mm(n_conf, nom_h);

    for (band_idx, spec) in band_specs.iter().enumerate() {
        let is_last_band = band_idx + 1 == band_specs.len();
        let max_d_k = if is_last_band {
            0.0
        } else {
            ((n_conf.saturating_sub(1)) as f64) * nom_h
        };
        let seam_overlap_z = 0.020_f64;
        let in_band_surf_z = |z: f64| -> bool {
            let lo_ok = if band_idx == 0 || spec.is_trailing_single {
                z >= spec.z_lo - 1e-6
            } else {
                z >= spec.z_lo - seam_overlap_z - 1e-6
            };
            lo_ok && z <= spec.z_hi + max_d_k + 1e-6
        };

        // Build unified obstacle heightfield H_obs^{(b)}(u, v):
        // (i) non-conformal / above-band upward surface heights capped at z_band_hi,
        // (ii) planar path heights <= z_band_hi at non-conformal cells,
        // (iii) prior conformal bands' top heights,
        // (iv) sibling plate objects' footprints <= z_band_hi in ByLayer mode.
        let mut h_obs = ObstacleHeightGrid::new(origin_x, origin_y, step, vx_n, vy_n);
        let mut any_cand_in_band = false;
        let mut band_cand_min_z = f64::INFINITY;
        let mut band_cand_max_z = f64::NEG_INFINITY;

        let highest_untrimmed_planar = |z_surf: f64| -> f64 {
            let cutoff = z_surf - shell_thickness + trim_tol;
            let mut best = 0.0_f64;
            for &pz in &planar_z_eff {
                if pz <= spec.z_hi + 1e-4 && pz < cutoff && pz > best {
                    best = pz;
                }
            }
            best
        };
        for vy in 1..(vy_n - 1) {
            for vx in 1..(vx_n - 1) {
                let idx = vy * vx_n + vx;
                if let Some(prev_z) = prior_conformal_top.get(idx).copied().flatten()
                    && prev_z > spec.z_lo + 0.02
                {
                    h_obs.raise_cell(vx, vy, prev_z);
                }
                let Some(Some(info)) = vertex_info.get(idx).copied() else {
                    continue;
                };
                if info.qualifying {
                    if in_band_surf_z(info.sample.z_mm) {
                        if info.sample.z_mm <= spec.z_hi + 1e-6 {
                            any_cand_in_band = true;
                            band_cand_min_z = band_cand_min_z.min(info.sample.z_mm);
                            band_cand_max_z = band_cand_max_z.max(info.sample.z_mm);
                        } else {
                            let shelf_floor = highest_untrimmed_planar(info.sample.z_mm);
                            h_obs.raise_cell(vx, vy, shelf_floor);
                        }
                    } else if info.sample.z_mm > spec.z_hi + max_d_k {
                        // Uphill future-band conformal surface: planar bulk at or above
                        // `z_surf - shell_thickness + 0.02` is trimmed away by `trim_planar_layers_for_conformal`.
                        let trimmed_bulk = highest_untrimmed_planar(info.sample.z_mm);
                        h_obs.raise_cell(vx, vy, trimmed_bulk);
                    }
                } else {
                    h_obs.raise_cell(vx, vy, info.sample.z_mm.min(spec.z_hi));
                }
            }
        }

        if !any_cand_in_band {
            continue;
        }

        // Incorporate planar paths <= z_band_hi at non-conformal vertices (vertical walls/supports).
        for layer in planar_layers {
            let z_eff = layer.z_top_mm - z_shift_mm;
            if z_eff <= spec.z_lo - shell_thickness - 0.1 || z_eff > spec.z_hi + 1e-4 {
                continue;
            }
            for path in &layer.paths {
                let same_obj = match (object_id, path.object_id) {
                    (Some(expected), Some(actual)) => expected == actual,
                    (None, _) => true,
                    (Some(_), None) => false,
                };
                if !same_obj || !is_part_extrusion_role(path.role) || path.points.len() < 2 {
                    continue;
                }
                let n = path.points.len();
                let edges = if path.closed { n } else { n - 1 };
                for i in 0..edges {
                    let (Some(&a), Some(&b)) = (path.points.get(i), path.points.get((i + 1) % n))
                    else {
                        continue;
                    };
                    let (ax, ay) = a.to_mm();
                    let (bx, by) = b.to_mm();
                    let dist = a.distance_mm(b);
                    let steps = ((dist / step).ceil() as usize).clamp(1, 256);
                    for s in 0..=steps {
                        let t = (s as f64) / (steps as f64);
                        let px = ax + t * (bx - ax);
                        let py = ay + t * (by - ay);
                        let gx_i = ((px - origin_x) / step).round() as isize;
                        let gy_i = ((py - origin_y) / step).round() as isize;
                        if gx_i > 0
                            && gx_i < (vx_n as isize) - 1
                            && gy_i > 0
                            && gy_i < (vy_n as isize) - 1
                        {
                            let idx = (gy_i as usize) * vx_n + (gx_i as usize);
                            let skip_trimmed_planar = match vertex_info.get(idx).copied().flatten()
                            {
                                Some(info) => {
                                    info.qualifying
                                        && (in_band_surf_z(info.sample.z_mm)
                                            || z_eff > info.sample.z_mm - shell_thickness + 0.02)
                                }
                                None => ext_info.get(idx).copied().flatten().is_some_and(|ext| {
                                    ext.qualifying
                                        && sampler.sample_at(px, py).is_some_and(|sp| {
                                            sp.slope_deg <= effective_max_slope_deg
                                                && (in_band_surf_z(sp.z_mm)
                                                    || z_eff > sp.z_mm - shell_thickness + 0.02)
                                        })
                                }),
                            };
                            if !skip_trimmed_planar {
                                h_obs.raise_cell(gx_i as usize, gy_i as usize, z_eff);
                            }
                        }
                    }
                }
            }
        }

        h_obs.finalize_blocks();

        let sibling_data = build_sibling_obstacle_grid(
            sibling_layers,
            aabb.min.x,
            aabb.max.x,
            aabb.min.y,
            aabb.max.y,
            spec.z_lo,
            spec.z_hi,
            shell_thickness,
            step,
            &env_padded,
        );
        let sib_max_z = sibling_data
            .as_ref()
            .map(|s| s.grid.max_z)
            .unwrap_or(f64::NEG_INFINITY);

        let max_obs_z = h_obs.max_z.max(sib_max_z);
        let gantry_floor = if env_padded.gantry_z_mm().is_finite() && max_obs_z.is_finite() {
            max_obs_z - env_padded.gantry_z_mm()
        } else {
            f64::NEG_INFINITY
        };
        let min_band_z_floor = spec.z_lo.min(band_cand_min_z);
        let reach = if max_obs_z.is_finite() {
            env_padded.max_xy_reach_mm((max_obs_z - min_band_z_floor).max(0.0))
        } else {
            0.0
        };

        let mut z_env: Vec<Option<f64>> = vec![None; total];
        for vy in 1..(vy_n - 1) {
            let y_mm = origin_y + (vy as f64) * step;
            for vx in 1..(vx_n - 1) {
                let idx = vy * vx_n + vx;
                let Some(Some(info)) = ext_info.get(idx).copied() else {
                    continue;
                };
                if info.sample.z_mm < spec.z_lo - 0.5
                    || info.sample.z_mm > spec.z_hi + max_d_k + 0.5
                {
                    continue;
                }
                let x_mm = origin_x + (vx as f64) * step;
                let v_min_nozzle_z = (info.sample.z_mm.min(spec.z_hi) - lower_shell_depth_mm)
                    .max(min_band_z_floor)
                    + 0.02;
                let mut cur_env_z = gantry_floor;
                if reach > 0.0 {
                    h_obs.update_z_env_at(
                        x_mm,
                        y_mm,
                        v_min_nozzle_z,
                        reach,
                        &env_padded,
                        &mut cur_env_z,
                        &mut block_scratch,
                    );
                    if let Some(ref sib) = sibling_data {
                        sib.grid.update_z_env_at(
                            x_mm,
                            y_mm,
                            v_min_nozzle_z,
                            reach,
                            &env_padded,
                            &mut cur_env_z,
                            &mut block_scratch,
                        );
                    }
                }
                if let Some(slot) = z_env.get_mut(idx) {
                    *slot = Some(cur_env_z);
                }
            }
        }

        // Build planar slice footprint union for this band's Z window.
        let fp_min_z = band_cand_min_z.min(spec.z_lo - 0.25);
        let mut slice_polys = Vec::new();
        for l in planar_layers {
            let z_eff = l.z_top_mm - z_shift_mm;
            if z_eff >= fp_min_z - 0.25 && z_eff <= band_cand_max_z + max_d_k + 0.25 {
                slice_polys.extend(l.slice_regions.iter().cloned());
            }
        }
        let clip_footprint = if !slice_polys.is_empty() {
            union(&slice_polys)?
        } else {
            let fp = match footprint_cache.as_ref() {
                Some(cached) => cached,
                None => {
                    let built = grid_mask_to_expolygons(
                        &has_surface_mask,
                        vx_n,
                        vy_n,
                        origin_x - 0.5 * step,
                        origin_y - 0.5 * step,
                        step,
                    )?;
                    footprint_cache.insert(built)
                }
            };
            fp.clone()
        };
        if clip_footprint.is_empty() {
            continue;
        }

        let hi_slack = if is_last_band { 0.05 } else { 0.0 };
        let vertex_z_lo_for_pass = |pass_k: usize, d_k: f64, idx: usize| -> f64 {
            if band_idx == 0 || spec.is_trailing_single {
                spec.z_lo
            } else if prior_pass_covered
                .get(pass_k)
                .and_then(|v| v.get(idx))
                .copied()
                .unwrap_or(false)
            {
                spec.z_lo + d_k - seam_overlap_z
            } else {
                // Reclaim uncovered pockets just below the seam so Band b-1 obstructions
                // never leave an uncovered moat between bands.
                (spec.z_lo + d_k - 0.25).max(spec.z_lo - 0.25)
            }
        };
        let compute_phi_for_pass = |pass_k: usize, d_k: f64| -> Vec<f64> {
            let z_hi_k = if is_last_band {
                spec.z_hi + hi_slack
            } else {
                spec.z_hi + d_k
            };
            let mut phi = vec![-1.0_f64; total];
            for vy in 1..(vy_n - 1) {
                for vx in 1..(vx_n - 1) {
                    let idx = vy * vx_n + vx;
                    let Some(Some(info)) = ext_info.get(idx).copied() else {
                        continue;
                    };
                    let s = info.sample;
                    let z_lo_k = vertex_z_lo_for_pass(pass_k, d_k, idx);
                    let z_cap_k = if is_last_band {
                        s.z_mm.min(spec.z_hi)
                    } else {
                        s.z_mm.min(z_hi_k)
                    };
                    let z_nozzle = z_cap_k - d_k;
                    let Some(env_z) = z_env.get(idx).copied().flatten() else {
                        continue;
                    };
                    let w_k = z_nozzle - (env_z + 0.03);
                    let phi_clear = w_k / 0.5;
                    let phi_slope =
                        (effective_max_slope_deg - s.slope_deg) / effective_max_slope_deg.max(1.0);
                    let phi_relief = if s.slope_deg <= 0.5 && !info.any_sloped_nb {
                        -0.25
                    } else {
                        ((info.relief_mm - 0.05) / 0.15).clamp(-1.0, 1.0)
                    };
                    let phi_z_lo = (s.z_mm - z_lo_k) / 0.5;
                    let phi_z_hi = (z_hi_k - s.z_mm) / 0.5;
                    if let Some(slot) = phi.get_mut(idx) {
                        *slot = phi_clear
                            .min(phi_slope)
                            .min(phi_relief)
                            .min(phi_z_lo)
                            .min(phi_z_hi);
                    }
                }
            }
            phi
        };

        let keep_pass_hole = |h: &Polygon, pass_k: usize, d_k: f64| -> bool {
            if h.points.len() < 3 || h.area_mm2().abs() < 0.25 {
                return false;
            }
            if h.area_mm2().abs() >= 100.0 {
                return true;
            }
            let Some(bb) = h.aabb() else {
                return false;
            };
            let z_hi_k = if is_last_band {
                spec.z_hi + hi_slack
            } else {
                spec.z_hi + d_k
            };
            let (min_x, min_y) = bb.min.to_mm();
            let (max_x, max_y) = bb.max.to_mm();
            let vx0 = (((min_x - origin_x) / step).floor() as isize).clamp(1, (vx_n as isize) - 2)
                as usize;
            let vx1 = (((max_x - origin_x) / step).ceil() as isize).clamp(1, (vx_n as isize) - 2)
                as usize;
            let vy0 = (((min_y - origin_y) / step).floor() as isize).clamp(1, (vy_n as isize) - 2)
                as usize;
            let vy1 = (((max_y - origin_y) / step).ceil() as isize).clamp(1, (vy_n as isize) - 2)
                as usize;
            let mut checked = 0usize;
            for vy in vy0..=vy1 {
                let cy = origin_y + (vy as f64) * step;
                for vx in vx0..=vx1 {
                    let cx = origin_x + (vx as f64) * step;
                    let Ok(pt) = Point2::from_mm(cx, cy) else {
                        continue;
                    };
                    if !h.contains_point(pt) {
                        continue;
                    }
                    checked += 1;
                    let idx = vy * vx_n + vx;
                    if !has_surface_mask.get(idx).copied().unwrap_or(false) {
                        return true;
                    }
                    let Some(Some(info)) = vertex_info.get(idx).copied() else {
                        return true;
                    };
                    let s = info.sample;
                    let z_lo_k = vertex_z_lo_for_pass(pass_k, d_k, idx);
                    if s.slope_deg > effective_max_slope_deg
                        || s.z_mm < z_lo_k
                        || (!is_last_band && s.z_mm > z_hi_k)
                    {
                        return true;
                    }
                    let z_cap_k = if is_last_band {
                        s.z_mm.min(spec.z_hi)
                    } else {
                        s.z_mm.min(z_hi_k)
                    };
                    let z_nozzle = z_cap_k - d_k;
                    let env_z = z_env
                        .get(idx)
                        .copied()
                        .flatten()
                        .unwrap_or(f64::NEG_INFINITY);
                    let w_k = z_nozzle - (env_z + 0.03);
                    if (info.qualifying && w_k < 0.0)
                        || (!info.qualifying && env_z > z_nozzle + 0.01)
                    {
                        return true;
                    }
                }
            }
            if checked == 0 {
                for vy in vy0..=vy1 {
                    for vx in vx0..=vx1 {
                        let idx = vy * vx_n + vx;
                        if !has_surface_mask.get(idx).copied().unwrap_or(false) {
                            return true;
                        }
                        let Some(Some(info)) = vertex_info.get(idx).copied() else {
                            return true;
                        };
                        let s = info.sample;
                        let z_lo_k = vertex_z_lo_for_pass(pass_k, d_k, idx);
                        if s.slope_deg > effective_max_slope_deg
                            || s.z_mm < z_lo_k
                            || (!is_last_band && s.z_mm > z_hi_k)
                        {
                            return true;
                        }
                        let z_cap_k = if is_last_band {
                            s.z_mm.min(spec.z_hi)
                        } else {
                            s.z_mm.min(z_hi_k)
                        };
                        let z_nozzle = z_cap_k - d_k;
                        let env_z = z_env
                            .get(idx)
                            .copied()
                            .flatten()
                            .unwrap_or(f64::NEG_INFINITY);
                        let w_k = z_nozzle - (env_z + 0.03);
                        if (info.qualifying && w_k < 0.0)
                            || (!info.qualifying && env_z > z_nozzle + 0.01)
                        {
                            return true;
                        }
                    }
                }
                let mx = 0.5 * (min_x + max_x);
                let my = 0.5 * (min_y + max_y);
                let mvx = (((mx - origin_x) / step).round() as isize).clamp(1, (vx_n as isize) - 2)
                    as usize;
                let mvy = (((my - origin_y) / step).round() as isize).clamp(1, (vy_n as isize) - 2)
                    as usize;
                let mid_z_lo = vertex_z_lo_for_pass(pass_k, d_k, mvy * vx_n + mvx);
                return match sampler.sample_at(mx, my) {
                    None => true,
                    Some(s) => {
                        s.slope_deg > effective_max_slope_deg
                            || s.z_mm < mid_z_lo
                            || (!is_last_band && s.z_mm > z_hi_k)
                    }
                };
            }
            false
        };

        let extract_pass_regions = |phi: &[f64],
                                    min_area: f64,
                                    nest_mask: Option<&[ExPolygon]>,
                                    pass_k: usize,
                                    d_k: f64|
         -> Result<Vec<ExPolygon>, SliceError> {
            let loops = marching_squares_loops(phi, vx_n, vy_n, origin_x, origin_y, step)?;
            if loops.is_empty() {
                return Ok(Vec::new());
            }
            let raw_polys = union_polygons(&loops)?;
            if raw_polys.is_empty() {
                return Ok(Vec::new());
            }
            let mut clipped = intersection(&raw_polys, &clip_footprint)?;
            if !clipped.is_empty() {
                clipped = intersection(&clipped, &global_qual_mask)?;
            }
            if let Some(upper) = nest_mask
                && !clipped.is_empty()
            {
                clipped = intersection(&clipped, upper)?;
            }
            let mut cleaned_out = Vec::new();
            for ex in clipped {
                if ex.area_mm2() < min_area {
                    continue;
                }
                let outer = simplify(&ex.outer, simp_nm);
                if outer.points.len() < 3 {
                    continue;
                }
                let holes = ex
                    .holes
                    .into_iter()
                    .filter(|h| keep_pass_hole(h, pass_k, d_k))
                    .map(|h| simplify(&h, simp_nm))
                    .filter(|h| h.points.len() >= 3 && h.area_mm2().abs() >= 0.25)
                    .collect();
                let cleaned = ExPolygon::new(outer, holes);
                if cleaned.area_mm2() >= min_area {
                    cleaned_out.push(cleaned);
                }
            }
            Ok(cleaned_out)
        };

        let mut pass_regions: Vec<Vec<ExPolygon>> = vec![Vec::new(); n_conf];
        let top_k = n_conf - 1;
        let phi_top = compute_phi_for_pass(top_k, 0.0);
        let top_regions = extract_pass_regions(&phi_top, band_min_area, None, top_k, 0.0)?;
        if !is_multi_band && top_regions.is_empty() {
            continue;
        }
        if let Some(slot) = pass_regions.get_mut(top_k) {
            *slot = top_regions;
        }

        for k in (0..top_k).rev() {
            let d_k = ((n_conf - 1 - k) as f64) * nom_h;
            let phi_k = compute_phi_for_pass(k, d_k);
            let regs_k = if is_multi_band {
                extract_pass_regions(&phi_k, band_min_area, None, k, d_k)?
            } else {
                let upper = pass_regions.get(k + 1).map(Vec::as_slice).unwrap_or(&[]);
                if upper.is_empty() {
                    continue;
                }
                extract_pass_regions(&phi_k, lower_min_area, Some(upper), k, d_k)?
            };
            if let Some(slot) = pass_regions.get_mut(k) {
                *slot = regs_k;
            }
        }
        if band_idx > 0 {
            let subtract_join = JoinType::Round {
                arc_tolerance_nm: mm_to_nm(0.02)?,
            };
            let weld_margin_mm = if n_conf <= 1 { 0.12 } else { 0.08 };
            for k in 0..n_conf {
                let Some(prior_k) = prior_band_pass_regions.get(k) else {
                    continue;
                };
                if prior_k.is_empty() {
                    continue;
                }
                let Some(cur_k) = pass_regions.get(k) else {
                    continue;
                };
                if cur_k.is_empty() {
                    continue;
                }
                let shrunk_prior = offset(prior_k, mm_to_nm(-weld_margin_mm)?, subtract_join)?;
                if !shrunk_prior.is_empty() {
                    let diffed = difference(cur_k, &shrunk_prior)?;
                    let filtered: Vec<ExPolygon> = diffed
                        .into_iter()
                        .filter(|ex| ex.area_mm2() >= band_min_area)
                        .collect();
                    if let Some(slot) = pass_regions.get_mut(k) {
                        *slot = filtered;
                    }
                }
            }
        }
        if pass_regions.iter().all(Vec::is_empty) {
            continue;
        }
        for (k, regs_k) in pass_regions.iter().enumerate() {
            if !regs_k.is_empty()
                && let Some(slot) = prior_band_pass_regions.get_mut(k)
            {
                if slot.is_empty() {
                    *slot = regs_k.clone();
                } else {
                    *slot = union(&[slot.as_slice(), regs_k.as_slice()].concat())?;
                }
            }
        }

        let band_regions = pass_regions.get(top_k).cloned().unwrap_or_default();
        let pass_aabbs: Vec<Vec<Option<layercraft_geom::Aabb2>>> = pass_regions
            .iter()
            .map(|regs| regs.iter().map(ExPolygon::aabb).collect())
            .collect();
        let point_in_pass = |k: usize, pt: Point2| -> bool {
            let Some(regs) = pass_regions.get(k) else {
                return false;
            };
            let Some(aabbs) = pass_aabbs.get(k) else {
                return false;
            };
            regs.iter().zip(aabbs.iter()).any(|(r, bb_opt)| {
                bb_opt.is_some_and(|bb| {
                    pt.x >= bb.min.x
                        && pt.x <= bb.max.x
                        && pt.y >= bb.min.y
                        && pt.y <= bb.max.y
                        && r.contains_point(pt)
                })
            })
        };

        let mut min_region_z = f64::INFINITY;
        let mut max_region_z = f64::NEG_INFINITY;
        let mut trim_shell_bottom: Vec<Option<f64>> = vec![None; total];
        for vy in 1..(vy_n - 1) {
            let cy = origin_y + (vy as f64) * step;
            for vx in 1..(vx_n - 1) {
                let idx = vy * vx_n + vx;
                let Some(Some(info)) = vertex_info.get(idx).copied() else {
                    continue;
                };
                let cx = origin_x + (vx as f64) * step;
                let Ok(pt) = Point2::from_mm(cx, cy) else {
                    continue;
                };
                let mut lowest_k = None;
                let mut highest_k = None;
                for k in 0..n_conf {
                    if point_in_pass(k, pt) {
                        if let Some(cov_k) = prior_pass_covered.get_mut(k)
                            && let Some(flag) = cov_k.get_mut(idx)
                        {
                            *flag = true;
                        }
                        if lowest_k.is_none() {
                            lowest_k = Some(k);
                        }
                        highest_k = Some(k);
                    }
                }
                let (Some(lo_k), Some(hi_k)) = (lowest_k, highest_k) else {
                    continue;
                };
                let z = info.sample.z_mm;
                min_region_z = min_region_z.min(z);
                global_min_region_z = global_min_region_z.min(z);
                if hi_k == top_k {
                    max_region_z = max_region_z.max(z);
                }

                let d_hi = ((n_conf - 1 - hi_k) as f64) * nom_h;
                let z_cap_hi = if is_last_band {
                    z.min(spec.z_hi)
                } else {
                    z.min(spec.z_hi + d_hi)
                };
                let printed_top = z_cap_hi - d_hi;
                if let Some(slot) = prior_conformal_top.get_mut(idx) {
                    *slot = Some(slot.map_or(printed_top, |p| p.max(printed_top)));
                }

                let d_lo = ((n_conf - 1 - lo_k) as f64) * nom_h;
                let z_cap_lo = if is_last_band {
                    z.min(spec.z_hi)
                } else {
                    z.min(spec.z_hi + d_lo)
                };
                let active_thick = ((n_conf - lo_k) as f64) * nom_h;
                let env_z = z_env
                    .get(idx)
                    .copied()
                    .flatten()
                    .unwrap_or(f64::NEG_INFINITY);
                let shell_bot = (z_cap_lo - active_thick).max(env_z + 0.03 - nom_h);
                if let Some(slot) = trim_shell_bottom.get_mut(idx) {
                    *slot = Some(shell_bot);
                }
            }
        }

        if !min_region_z.is_finite() {
            continue;
        }
        if !max_region_z.is_finite() {
            max_region_z = spec.z_hi;
        }

        let sibling_points = sibling_data.map(|s| s.points).unwrap_or_default();
        all_regions.extend(band_regions.iter().cloned());
        analyzed_bands.push(AnalyzedBand {
            z_band_hi_eff: spec.z_hi,
            prev_band_hi_eff,
            is_last_band,
            regions: band_regions,
            pass_regions,
            min_region_z,
            max_region_z: max_region_z.min(spec.z_hi),
            trim_shell_bottom,
            sibling_points,
            z_env,
        });
        prev_band_hi_eff = Some(spec.z_hi);
    }

    if analyzed_bands.is_empty() || !global_min_region_z.is_finite() {
        return Ok(None);
    }

    let mut global_pass_union = Vec::with_capacity(n_conf);
    if analyzed_bands.len() <= 1 {
        if let Some(only) = analyzed_bands.first() {
            global_pass_union = only.pass_regions.clone();
        }
    } else {
        let close_join = JoinType::Round {
            arc_tolerance_nm: mm_to_nm(0.03)?,
        };
        let close_nm = mm_to_nm(0.08)?;
        for k in 0..n_conf {
            let mut combined_k = Vec::new();
            for band in &analyzed_bands {
                if let Some(regs_k) = band.pass_regions.get(k) {
                    combined_k.extend(regs_k.iter().cloned());
                }
            }
            if combined_k.is_empty() {
                global_pass_union.push(Vec::new());
                continue;
            }
            let raw_u = union(&combined_k)?;
            let closed = if !raw_u.is_empty() {
                let expanded = offset(&raw_u, close_nm, close_join)?;
                if !expanded.is_empty() {
                    offset(&expanded, -close_nm, close_join)?
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };
            global_pass_union.push(if closed.is_empty() { raw_u } else { closed });
        }
    }

    Ok(Some(ConformalAnalysis {
        sampler,
        origin_x,
        origin_y,
        step,
        vx_n,
        vy_n,
        all_regions,
        global_pass_union,
        min_region_z: global_min_region_z,
        bands: analyzed_bands,
    }))
}

fn partition_z_bands(
    z_min: f64,
    z_max: f64,
    planar_z_eff: &[f64],
    tip_clearance_mm: f64,
    shell_thickness_mm: f64,
    lower_shell_depth_mm: f64,
    min_overhang_z_mm: Option<f64>,
) -> Vec<ZBandSpec> {
    if planar_z_eff.is_empty() {
        return Vec::new();
    }
    let base_band_h = (tip_clearance_mm - shell_thickness_mm).clamp(0.8, 2.0);
    let (max_band_h, single_band_limit) = if let Some(min_oh) = min_overhang_z_mm {
        let capped = base_band_h.min((min_oh - lower_shell_depth_mm - 0.10).clamp(0.60, 2.0));
        (capped, capped)
    } else {
        (base_band_h, tip_clearance_mm)
    };

    if z_max - z_min <= single_band_limit + 1e-6 {
        let last_planar = planar_z_eff.last().copied().unwrap_or(z_max);
        return vec![ZBandSpec {
            z_lo: z_min - 0.5,
            z_hi: last_planar.max(z_max),
            is_trailing_single: true,
        }];
    }

    let mut bands = Vec::new();
    let mut cur_lo = z_min - 0.05;
    let mut start_idx = 0usize;

    while cur_lo < z_max - 1e-4 && start_idx < planar_z_eff.len() {
        let target_hi = cur_lo + max_band_h;
        let mut hi_idx_opt = None;
        for (idx, &pz) in planar_z_eff.iter().enumerate().skip(start_idx) {
            if pz <= target_hi + 1e-6 {
                hi_idx_opt = Some(idx);
            } else {
                break;
            }
        }
        let hi_idx = hi_idx_opt.unwrap_or(start_idx);
        let snapped_hi = planar_z_eff.get(hi_idx).copied().unwrap_or(z_max);
        let is_last_planar = hi_idx + 1 >= planar_z_eff.len();
        let z_hi = if is_last_planar {
            snapped_hi.max(z_max)
        } else {
            snapped_hi
        };

        if z_hi > cur_lo + 1e-4 {
            bands.push(ZBandSpec {
                z_lo: cur_lo,
                z_hi,
                is_trailing_single: false,
            });
            cur_lo = z_hi;
        } else {
            // Advance past any planar layers below z_min without looping.
            cur_lo = snapped_hi;
        }
        start_idx = hi_idx + 1;
    }

    bands
}

/// Geometry-aware Z-band splitter that finds the fewest physically collision-free Z-bands
/// under `env_padded`, avoiding unnecessary stripes when the real toolhead clears a taller span.
#[allow(clippy::too_many_arguments)]
fn partition_z_bands_geometry_aware(
    z_min: f64,
    z_max: f64,
    planar_z_eff: &[f64],
    vertex_info: &[Option<SurfaceVertexInfo>],
    vx_n: usize,
    vy_n: usize,
    origin_x: f64,
    origin_y: f64,
    step: f64,
    env_padded: &ToolheadEnvelope,
    fallback_tip_clearance_mm: f64,
    nom_h: f64,
    shell_thickness_mm: f64,
    lower_shell_depth_mm: f64,
    min_overhang_z_mm: Option<f64>,
) -> Vec<ZBandSpec> {
    if planar_z_eff.is_empty() {
        return Vec::new();
    }

    let safe_base_h = (fallback_tip_clearance_mm - shell_thickness_mm).max(0.60);
    let safe_floor_h = if let Some(min_oh) = min_overhang_z_mm {
        safe_base_h.min((min_oh - lower_shell_depth_mm - 0.10).max(0.60))
    } else {
        safe_base_h.min(2.0)
    };

    // Downsample onto a <= 64x64 coarse grid so band search stays sub-millisecond even on
    // large high-relief terrain meshes in unoptimized debug builds.
    let c_stride = vx_n.max(vy_n).div_ceil(64).max(1);
    let c_step = step * (c_stride as f64);
    let c_origin_x = origin_x + step;
    let c_origin_y = origin_y + step;
    let c_vx = vx_n.saturating_sub(2).div_ceil(c_stride).max(1);
    let c_vy = vy_n.saturating_sub(2).div_ceil(c_stride).max(1);
    let mut coarse_verts: Vec<(usize, usize, f64)> = Vec::new();
    for cy in 0..c_vy {
        let vy = 1 + cy * c_stride;
        if vy >= vy_n.saturating_sub(1) {
            continue;
        }
        for cx in 0..c_vx {
            let vx = 1 + cx * c_stride;
            if vx >= vx_n.saturating_sub(1) {
                continue;
            }
            if let Some(Some(info)) = vertex_info.get(vy * vx_n + vx).copied()
                && info.qualifying
            {
                coarse_verts.push((cx, cy, info.sample.z_mm));
            }
        }
    }
    if coarse_verts.is_empty() {
        return partition_z_bands(
            z_min,
            z_max,
            planar_z_eff,
            fallback_tip_clearance_mm,
            shell_thickness_mm,
            lower_shell_depth_mm,
            min_overhang_z_mm,
        );
    }
    coarse_verts.sort_by(|a, b| a.2.total_cmp(&b.2));

    // Preserve cone/shroud/gantry/zone clearances while clearing intra-band slopes cleanly.
    let band_env = env_padded.with_tip_radius(0.0);
    let mut scratch: Vec<(f64, usize, usize)> = Vec::new();

    // Precompute sorted unique planar Z list for O(log L) ceiling lookup.
    let mut sorted_planar = planar_z_eff.to_vec();
    sorted_planar.sort_by(f64::total_cmp);
    sorted_planar.dedup_by(|a, b| (*a - *b).abs() <= 1e-6);

    let n_conf_est = (shell_thickness_mm / nom_h.max(1e-6)).round().max(1.0) as usize;
    let trim_tol = planar_trim_tolerance_mm(n_conf_est, nom_h);
    let highest_untrimmed_planar = |z_surf: f64, z_hi: f64| -> f64 {
        let cap = (z_surf - shell_thickness_mm + trim_tol - 1e-9).min(z_hi + 1e-4);
        let pos = sorted_planar.partition_point(|&pz| pz <= cap);
        if pos == 0 {
            0.0
        } else {
            sorted_planar.get(pos - 1).copied().unwrap_or(0.0)
        }
    };

    let mut band_ceiling_is_clear = |cur_lo: f64, z_hi: f64| -> bool {
        if band_env.gantry_z_mm().is_finite() && (z_hi - cur_lo) > band_env.gantry_z_mm() - 0.05 {
            return false;
        }
        let mut h_test = ObstacleHeightGrid::new(c_origin_x, c_origin_y, c_step, c_vx, c_vy);
        for &(cx, cy, zu) in &coarse_verts {
            let hb = highest_untrimmed_planar(zu, z_hi);
            let obs_z = if zu <= z_hi + 1e-6 {
                zu.max(hb + lower_shell_depth_mm)
            } else {
                hb + lower_shell_depth_mm
            };
            h_test.raise_cell(cx, cy, obs_z);
        }
        h_test.finalize_blocks();
        let max_obs = h_test.max_z;
        if !max_obs.is_finite() {
            return true;
        }
        let gantry_floor = if band_env.gantry_z_mm().is_finite() {
            max_obs - band_env.gantry_z_mm()
        } else {
            f64::NEG_INFINITY
        };

        for &(cx, cy, zv) in &coarse_verts {
            if zv < cur_lo - 1e-6 {
                continue;
            }
            if zv > z_hi + 1e-6 {
                break;
            }
            if gantry_floor + 0.03 > zv {
                return false;
            }
            let dz_up = max_obs - zv;
            if dz_up <= 0.03 {
                continue;
            }
            let reach = band_env.max_xy_reach_mm(dz_up);
            if reach <= 0.0 {
                continue;
            }
            let x_mm = c_origin_x + (cx as f64) * c_step;
            let y_mm = c_origin_y + (cy as f64) * c_step;
            let mut cur_env_z = gantry_floor;
            h_test.update_z_env_at(
                x_mm,
                y_mm,
                zv + 0.02,
                reach,
                &band_env,
                &mut cur_env_z,
                &mut scratch,
            );
            if cur_env_z + 0.03 > zv {
                return false;
            }
        }
        true
    };

    let last_idx = planar_z_eff.len() - 1;
    let last_planar = planar_z_eff.get(last_idx).copied().unwrap_or(z_max);
    let full_hi = last_planar.max(z_max);
    let max_band_span_h = if env_padded.is_isotropic_cone() {
        env_padded.tip_clearance_mm().max(0.8)
    } else {
        env_padded.gantry_z_mm().clamp(0.8, 4.0)
    };

    if (z_max - z_min) <= max_band_span_h + 1e-6 && band_ceiling_is_clear(z_min - 0.05, full_hi) {
        return vec![ZBandSpec {
            z_lo: z_min - 0.5,
            z_hi: full_hi,
            is_trailing_single: true,
        }];
    }

    let mut bands = Vec::new();
    let mut cur_lo = z_min - 0.05;
    let mut start_idx = 0usize;

    while cur_lo < z_max - 1e-4 && start_idx < planar_z_eff.len() {
        while start_idx < planar_z_eff.len()
            && planar_z_eff
                .get(start_idx)
                .copied()
                .is_some_and(|pz| pz <= cur_lo + 1e-4)
        {
            start_idx += 1;
        }
        if start_idx >= planar_z_eff.len() {
            break;
        }

        // Fast check: can the entire remaining conformal span fit in one final band?
        if (z_max - cur_lo) <= max_band_span_h + 1e-6 && band_ceiling_is_clear(cur_lo, full_hi) {
            bands.push(ZBandSpec {
                z_lo: cur_lo,
                z_hi: full_hi,
                is_trailing_single: false,
            });
            break;
        }

        // Safe floor ceiling index (>= cur_lo + safe_floor_h when available, capped below last_idx).
        let floor_target = cur_lo + safe_floor_h.max(nom_h);
        let mut min_hi_idx = start_idx;
        let mut span_cap_idx = start_idx;
        for (idx, &pz) in planar_z_eff.iter().enumerate().skip(start_idx) {
            if pz <= floor_target + 1e-6 {
                min_hi_idx = idx;
            }
            if pz <= cur_lo + max_band_span_h + 1e-6 {
                span_cap_idx = idx;
            } else {
                break;
            }
        }
        let low_base = min_hi_idx.min(span_cap_idx);
        let hi_cap = span_cap_idx.min(last_idx.saturating_sub(1)).max(low_base);

        // Binary search [low_base .. hi_cap] for the tallest collision-free ceiling.
        let mut lo = low_base;
        let mut hi = hi_cap;
        let mut best_idx = low_base;
        while lo <= hi {
            let mid = lo + (hi - lo) / 2;
            let cand_z = planar_z_eff.get(mid).copied().unwrap_or(full_hi);
            if band_ceiling_is_clear(cur_lo, cand_z) {
                best_idx = mid;
                if mid == usize::MAX {
                    break;
                }
                lo = mid + 1;
            } else if mid == 0 {
                break;
            } else {
                hi = mid - 1;
            }
        }

        let snapped_hi = planar_z_eff.get(best_idx).copied().unwrap_or(z_max);
        let z_hi = if best_idx >= last_idx {
            snapped_hi.max(z_max)
        } else {
            snapped_hi
        };
        if z_hi > cur_lo + 1e-4 {
            bands.push(ZBandSpec {
                z_lo: cur_lo,
                z_hi,
                is_trailing_single: false,
            });
            cur_lo = z_hi;
        } else {
            cur_lo = snapped_hi;
        }
        start_idx = best_idx + 1;
    }

    bands
}

/// Extract closed CCW outer / CW hole zero-contour polygons (`phi >= 0`) via Marching Squares
/// with bilinear saddle disambiguation and shared edge-ID chaining.
fn marching_squares_loops(
    phi: &[f64],
    vx_n: usize,
    vy_n: usize,
    origin_x: f64,
    origin_y: f64,
    step: f64,
) -> Result<Vec<Polygon>, SliceError> {
    if vx_n < 2 || vy_n < 2 || phi.len() < vx_n.saturating_mul(vy_n) {
        return Ok(Vec::new());
    }

    let n_h = (vx_n - 1).saturating_mul(vy_n);
    let n_v = vx_n.saturating_mul(vy_n - 1);
    let total_edges = n_h.saturating_add(n_v);
    let mut h_pts: Vec<Option<Point2>> = vec![None; n_h];
    let mut v_pts: Vec<Option<Point2>> = vec![None; n_v];

    let interp_t = |va: f64, vb: f64| -> f64 {
        let denom = vb - va;
        if denom.abs() <= 1e-12 {
            0.5
        } else {
            (-va / denom).clamp(1e-4, 1.0 - 1e-4)
        }
    };

    for hy in 0..vy_n {
        let y_mm = origin_y + (hy as f64) * step;
        for hx in 0..(vx_n - 1) {
            let va = phi.get(hy * vx_n + hx).copied().unwrap_or(-1.0);
            let vb = phi.get(hy * vx_n + hx + 1).copied().unwrap_or(-1.0);
            if (va >= 0.0) != (vb >= 0.0) {
                let t = interp_t(va, vb);
                let x_mm = origin_x + ((hx as f64) + t) * step;
                if let Some(slot) = h_pts.get_mut(hy * (vx_n - 1) + hx) {
                    *slot = Some(Point2::from_mm(x_mm, y_mm)?);
                }
            }
        }
    }

    for vy in 0..(vy_n - 1) {
        for vx in 0..vx_n {
            let va = phi.get(vy * vx_n + vx).copied().unwrap_or(-1.0);
            let vb = phi.get((vy + 1) * vx_n + vx).copied().unwrap_or(-1.0);
            if (va >= 0.0) != (vb >= 0.0) {
                let t = interp_t(va, vb);
                let x_mm = origin_x + (vx as f64) * step;
                let y_mm = origin_y + ((vy as f64) + t) * step;
                if let Some(slot) = v_pts.get_mut(vy * vx_n + vx) {
                    *slot = Some(Point2::from_mm(x_mm, y_mm)?);
                }
            }
        }
    }

    let h_id = |hx: usize, hy: usize| -> usize { hy * (vx_n - 1) + hx };
    let v_id = |vx: usize, vy: usize| -> usize { n_h + vy * vx_n + vx };

    let mut next_edge: Vec<Option<usize>> = vec![None; total_edges];
    let mut active_edges: Vec<usize> = Vec::new();

    for cy in 0..(vy_n - 1) {
        for cx in 0..(vx_n - 1) {
            let v0 = phi.get(cy * vx_n + cx).copied().unwrap_or(-1.0);
            let v1 = phi.get(cy * vx_n + cx + 1).copied().unwrap_or(-1.0);
            let v2 = phi.get((cy + 1) * vx_n + cx + 1).copied().unwrap_or(-1.0);
            let v3 = phi.get((cy + 1) * vx_n + cx).copied().unwrap_or(-1.0);
            let case = (u8::from(v0 >= 0.0))
                | (u8::from(v1 >= 0.0) << 1)
                | (u8::from(v2 >= 0.0) << 2)
                | (u8::from(v3 >= 0.0) << 3);
            if case == 0 || case == 15 {
                continue;
            }
            let e0 = h_id(cx, cy);
            let e1 = v_id(cx + 1, cy);
            let e2 = h_id(cx, cy + 1);
            let e3 = v_id(cx, cy);

            type EdgeSegment = (usize, usize);
            let (seg_a, seg_b): (Option<EdgeSegment>, Option<EdgeSegment>) = match case {
                1 => (Some((e0, e3)), None),
                2 => (Some((e1, e0)), None),
                3 => (Some((e1, e3)), None),
                4 => (Some((e2, e1)), None),
                5 => {
                    if v0 * v2 - v1 * v3 >= 0.0 {
                        (Some((e0, e1)), Some((e2, e3)))
                    } else {
                        (Some((e0, e3)), Some((e2, e1)))
                    }
                }
                6 => (Some((e2, e0)), None),
                7 => (Some((e2, e3)), None),
                8 => (Some((e3, e2)), None),
                9 => (Some((e0, e2)), None),
                10 => {
                    if v1 * v3 - v0 * v2 >= 0.0 {
                        (Some((e3, e0)), Some((e1, e2)))
                    } else {
                        (Some((e1, e0)), Some((e3, e2)))
                    }
                }
                11 => (Some((e1, e2)), None),
                12 => (Some((e3, e1)), None),
                13 => (Some((e0, e1)), None),
                14 => (Some((e3, e0)), None),
                _ => (None, None),
            };
            for seg in [seg_a, seg_b].into_iter().flatten() {
                if let Some(slot) = next_edge.get_mut(seg.0) {
                    *slot = Some(seg.1);
                }
                active_edges.push(seg.0);
            }
        }
    }

    let edge_pt = |eid: usize| -> Option<Point2> {
        if eid < n_h {
            h_pts.get(eid).copied().flatten()
        } else {
            v_pts.get(eid - n_h).copied().flatten()
        }
    };

    let mut visited = vec![false; total_edges];
    let mut loops = Vec::new();
    for start in active_edges {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut pts = Vec::new();
        let mut cur = start;
        let mut closed = false;
        for _ in 0..=total_edges {
            if visited.get(cur).copied().unwrap_or(true) {
                break;
            }
            if let Some(slot) = visited.get_mut(cur) {
                *slot = true;
            }
            if let Some(pt) = edge_pt(cur) {
                pts.push(pt);
            }
            let Some(nxt) = next_edge.get(cur).copied().flatten() else {
                break;
            };
            cur = nxt;
            if cur == start {
                closed = true;
                break;
            }
        }
        if closed && pts.len() >= 3 {
            let poly = Polygon::new(pts);
            if poly.area_mm2() >= 1e-4 {
                loops.push(poly);
            }
        }
    }

    Ok(loops)
}

/// Trace a binary grid mask directly into CCW outer + CW hole [`ExPolygon`] contours
/// in `O(nx * ny)` time with collinear edge merging and zero polygon-boolean square unions.
fn grid_mask_to_expolygons(
    mask: &[bool],
    nx: usize,
    ny: usize,
    min_x: f64,
    min_y: f64,
    step: f64,
) -> Result<Vec<ExPolygon>, SliceError> {
    if nx == 0 || ny == 0 || mask.len() < nx.saturating_mul(ny) || !mask.iter().any(|&b| b) {
        return Ok(Vec::new());
    }

    let vx_stride = nx + 1;
    let mut x_nm = Vec::with_capacity(vx_stride);
    for vx in 0..=nx {
        x_nm.push(mm_to_nm(min_x + (vx as f64) * step)?);
    }
    let mut y_nm = Vec::with_capacity(ny + 1);
    for vy in 0..=ny {
        y_nm.push(mm_to_nm(min_y + (vy as f64) * step)?);
    }

    let cell_on =
        |gx: usize, gy: usize| -> bool { mask.get(gy * nx + gx).copied().unwrap_or(false) };

    // Bitmask of outgoing directed boundary edges at each vertex (vx, vy):
    // bit 0: +X (right), bit 1: +Y (up), bit 2: -X (left), bit 3: -Y (down).
    // Occupied interior is always to the LEFT of every directed edge.
    let mut edges = vec![0u8; vx_stride.saturating_mul(ny + 1)];
    for vy in 0..=ny {
        for vx in 0..=nx {
            let ne = vx < nx && vy < ny && cell_on(vx, vy);
            let nw = vx > 0 && vy < ny && cell_on(vx - 1, vy);
            let sw = vx > 0 && vy > 0 && cell_on(vx - 1, vy - 1);
            let se = vx < nx && vy > 0 && cell_on(vx, vy - 1);

            let mut mask_bits = 0u8;
            if ne && !se {
                mask_bits |= 1 << 0;
            }
            if nw && !ne {
                mask_bits |= 1 << 1;
            }
            if sw && !nw {
                mask_bits |= 1 << 2;
            }
            if se && !sw {
                mask_bits |= 1 << 3;
            }
            if mask_bits != 0
                && let Some(slot) = edges.get_mut(vy * vx_stride + vx)
            {
                *slot = mask_bits;
            }
        }
    }

    let step_dir = |vx: usize, vy: usize, dir: usize| -> Option<(usize, usize)> {
        match dir {
            0 => (vx < nx).then(|| (vx + 1, vy)),
            1 => (vy < ny).then(|| (vx, vy + 1)),
            2 => vx.checked_sub(1).map(|nxv| (nxv, vy)),
            3 => vy.checked_sub(1).map(|nyv| (vx, nyv)),
            _ => None,
        }
    };

    let mut outers: Vec<(Polygon, i128, layercraft_geom::Aabb2)> = Vec::new();
    let mut holes: Vec<(Polygon, Point2)> = Vec::new();
    let max_steps = vx_stride.saturating_mul(ny + 1).saturating_mul(4) + 4;

    for svy in 0..=ny {
        for svx in 0..=nx {
            loop {
                let start_v = svy * vx_stride + svx;
                let bits = edges.get(start_v).copied().unwrap_or(0);
                if bits == 0 {
                    break;
                }
                let start_dir = bits.trailing_zeros() as usize;
                if let Some(slot) = edges.get_mut(start_v) {
                    *slot &= !(1u8 << start_dir);
                }

                // Point strictly inside the empty cell immediately to the right of `start_dir`.
                let (seed_dx, seed_dy) = match start_dir {
                    0 => (0.5, -0.5),
                    1 => (0.5, 0.5),
                    2 => (-0.5, 0.5),
                    _ => (-0.5, -0.5),
                };
                let seed_pt = Point2::from_mm(
                    min_x + ((svx as f64) + seed_dx) * step,
                    min_y + ((svy as f64) + seed_dy) * step,
                )?;

                let Some((mut vx, mut vy)) = step_dir(svx, svy, start_dir) else {
                    break;
                };
                let mut dir = start_dir;
                let mut loop_pts: Vec<Point2> = Vec::new();

                for _ in 0..max_steps {
                    if vx == svx && vy == svy {
                        if dir != start_dir
                            && let (Some(&px), Some(&py)) = (x_nm.get(svx), y_nm.get(svy))
                        {
                            loop_pts.push(Point2::new(px, py));
                        }
                        break;
                    }
                    let v_idx = vy * vx_stride + vx;
                    let v_bits = edges.get(v_idx).copied().unwrap_or(0);
                    // Prefer turning left (+1 mod 4) to hug the occupied interior on the left
                    // and resolve diagonal checkerboard pinch vertices into simple loops.
                    let candidates = [(dir + 1) & 3, dir, (dir + 3) & 3];
                    let Some(next_dir) =
                        candidates.into_iter().find(|&d| (v_bits & (1u8 << d)) != 0)
                    else {
                        break;
                    };
                    if let Some(slot) = edges.get_mut(v_idx) {
                        *slot &= !(1u8 << next_dir);
                    }
                    if next_dir != dir
                        && let (Some(&px), Some(&py)) = (x_nm.get(vx), y_nm.get(vy))
                    {
                        loop_pts.push(Point2::new(px, py));
                    }
                    dir = next_dir;
                    let Some((nvx, nvy)) = step_dir(vx, vy, dir) else {
                        break;
                    };
                    vx = nvx;
                    vy = nvy;
                }

                if loop_pts.len() >= 3 {
                    let poly = Polygon::new(loop_pts);
                    let area2 = poly.twice_signed_area_nm2();
                    if area2 > 0 {
                        if let Some(bb) = poly.aabb() {
                            outers.push((poly, area2, bb));
                        }
                    } else if area2 < 0 {
                        holes.push((poly, seed_pt));
                    }
                }
            }
        }
    }

    if outers.is_empty() {
        return Ok(Vec::new());
    }

    outers.sort_by_key(|(_, area2, _)| *area2);
    let mut ex_list: Vec<(ExPolygon, layercraft_geom::Aabb2)> = outers
        .into_iter()
        .map(|(outer, _, bb)| (ExPolygon::new(outer, Vec::new()), bb))
        .collect();

    for (hole, seed) in holes {
        for (ex, bb) in &mut ex_list {
            if seed.x >= bb.min.x
                && seed.x <= bb.max.x
                && seed.y >= bb.min.y
                && seed.y <= bb.max.y
                && ex.outer.contains_point(seed)
            {
                ex.holes.push(hole);
                break;
            }
        }
    }

    Ok(ex_list.into_iter().map(|(ex, _)| ex).collect())
}

fn is_part_extrusion_role(role: ExtrusionRole) -> bool {
    !matches!(
        role,
        ExtrusionRole::Skirt
            | ExtrusionRole::Brim
            | ExtrusionRole::Raft
            | ExtrusionRole::Support
            | ExtrusionRole::SupportInterface
    )
}

fn trim_planar_layers_for_conformal(
    analysis: &ConformalAnalysis,
    planar_layers: &mut Vec<SlicedLayer>,
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
    compact_emptied: bool,
) -> Result<(), SliceError> {
    let shell_thickness =
        (config.non_planar.conformal_layers as f64) * config.process.layer_height_mm;
    let trim_tol = planar_trim_tolerance_mm(
        config.non_planar.conformal_layers as usize,
        config.process.layer_height_mm,
    );
    let z_cutoff_min = (analysis.min_region_z - shell_thickness + trim_tol)
        .max(config.process.first_layer_height_mm + 0.02);

    // Trim planar bulk ONLY inside smooth Omega_{P-1} inset by -0.05 mm for clean seam overlap.
    let omega_top_union = match analysis.global_pass_union.last() {
        Some(top_u) if !top_u.is_empty() => top_u.clone(),
        _ => union(&analysis.all_regions)?,
    };
    let region_clip = offset(
        &omega_top_union,
        mm_to_nm(-0.05)?,
        JoinType::Round {
            arc_tolerance_nm: mm_to_nm(0.03)?,
        },
    )?;
    if region_clip.is_empty() {
        return Ok(());
    }

    let total_cells = analysis.vx_n.saturating_mul(analysis.vy_n);
    let simp_nm = mm_to_nm(0.03)?;
    let mut emptied_by_trim = vec![false; planar_layers.len()];

    let mut prev_z_key: Option<i64> = None;
    let mut prev_trim_mask: Vec<ExPolygon> = Vec::new();
    let mut trim_field = vec![-1.0_f64; total_cells];
    let mut has_active_cell = vec![false; total_cells];

    for (layer_idx, layer) in planar_layers.iter_mut().enumerate() {
        let z_eff = layer.z_top_mm - z_shift_mm;
        if z_eff <= z_cutoff_min || layer.paths.is_empty() {
            continue;
        }

        let z_key = (z_eff * 1000.0).round() as i64;
        if prev_z_key != Some(z_key) {
            trim_field.fill(-1.0);
            has_active_cell.fill(false);
            let mut any_positive = false;

            for band in &analysis.bands {
                if z_eff > band.z_band_hi_eff + 0.05 {
                    continue;
                }
                for (idx, &bot_opt) in band.trim_shell_bottom.iter().enumerate() {
                    let Some(z_shell_bot) = bot_opt else {
                        continue;
                    };
                    if let Some(flag) = has_active_cell.get_mut(idx) {
                        *flag = true;
                    }
                    let val = z_eff - (z_shell_bot + trim_tol);
                    if let Some(slot) = trim_field.get_mut(idx) {
                        *slot = slot.max(val);
                    }
                    if val >= 0.0 {
                        any_positive = true;
                    }
                }
            }

            if !any_positive {
                prev_z_key = Some(z_key);
                prev_trim_mask.clear();
                continue;
            }

            // Soften negative sentinel next to positive trim cells so Marching Squares
            // transitions across steep/blocked or rim boundaries stay well-conditioned.
            for vy in 0..analysis.vy_n {
                for vx in 0..analysis.vx_n {
                    let idx = vy * analysis.vx_n + vx;
                    if has_active_cell.get(idx).copied().unwrap_or(false) {
                        continue;
                    }
                    let mut adj_pos = false;
                    for dy in -1_isize..=1 {
                        let ny = vy as isize + dy;
                        if ny < 0 || ny >= analysis.vy_n as isize {
                            continue;
                        }
                        for dx in -1_isize..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            let nx = vx as isize + dx;
                            if nx < 0 || nx >= analysis.vx_n as isize {
                                continue;
                            }
                            let n_idx = (ny as usize) * analysis.vx_n + (nx as usize);
                            if has_active_cell.get(n_idx).copied().unwrap_or(false)
                                && trim_field.get(n_idx).copied().unwrap_or(-1.0) >= 0.0
                            {
                                adj_pos = true;
                                break;
                            }
                        }
                        if adj_pos {
                            break;
                        }
                    }
                    if adj_pos && let Some(slot) = trim_field.get_mut(idx) {
                        *slot = -0.25;
                    }
                }
            }

            let loops = marching_squares_loops(
                &trim_field,
                analysis.vx_n,
                analysis.vy_n,
                analysis.origin_x,
                analysis.origin_y,
                analysis.step,
            )?;
            let mask = if loops.is_empty() {
                Vec::new()
            } else {
                let raw_polys = union_polygons(&loops)?;
                let mut cleaned_polys = Vec::with_capacity(raw_polys.len());
                for ex in raw_polys {
                    let outer = simplify(&ex.outer, simp_nm);
                    if outer.points.len() < 3 {
                        continue;
                    }
                    let holes = ex
                        .holes
                        .into_iter()
                        .map(|h| simplify(&h, simp_nm))
                        .filter(|h| h.points.len() >= 3 && h.area_mm2().abs() >= 1e-3)
                        .collect();
                    let cleaned = ExPolygon::new(outer, holes);
                    if cleaned.area_mm2() >= 1e-4 {
                        cleaned_polys.push(cleaned);
                    }
                }
                if cleaned_polys.is_empty() {
                    Vec::new()
                } else {
                    intersection(&cleaned_polys, &region_clip)?
                }
            };
            prev_trim_mask = mask;
            prev_z_key = Some(z_key);
        }

        if prev_trim_mask.is_empty() {
            continue;
        }

        let had_paths = !layer.paths.is_empty();
        let eroded_trim = offset(
            &prev_trim_mask,
            mm_to_nm(-0.08)?,
            JoinType::Miter { limit: 2.0 },
        )
        .ok()
        .unwrap_or_default();
        let old_paths = std::mem::take(&mut layer.paths);
        let mut new_paths = Vec::with_capacity(old_paths.len());
        let mut first_infill_idx: Option<usize> = None;
        for path in old_paths {
            let same_obj = match (object_id, path.object_id) {
                (Some(expected), Some(actual)) => expected == actual,
                (None, _) => true,
                (Some(_), None) => false,
            };
            if !same_obj || !is_part_extrusion_role(path.role) {
                new_paths.push(path);
                continue;
            }
            let is_infill_role = matches!(
                path.role,
                ExtrusionRole::InternalSolidInfill | ExtrusionRole::InternalBridge
            );
            let was_closed = path.closed;
            let trimmed = trim_path_against_mask(path, &prev_trim_mask)?;
            let final_frags = if is_infill_role && !was_closed && trimmed.len() >= 2 {
                let mut stitched: Vec<ExtrusionPath> = Vec::with_capacity(trimmed.len());
                for frag in trimmed {
                    if let Some(prev) = stitched.last_mut()
                        && prev.point_widths_mm.is_empty()
                        && prev.point_z_mm.is_empty()
                        && frag.point_widths_mm.is_empty()
                        && frag.point_z_mm.is_empty()
                        && let (Some(&a), Some(&b)) = (prev.points.last(), frag.points.first())
                    {
                        let max_stitch = (2.8 * prev.width_mm).max(1.2);
                        if a.distance_mm(b) <= max_stitch {
                            let mid_pt = Point2::new((a.x + b.x) / 2, (a.y + b.y) / 2);
                            if !eroded_trim.iter().any(|ex| ex.contains_point(mid_pt)) {
                                if b == a {
                                    prev.points.extend(frag.points.into_iter().skip(1));
                                } else {
                                    prev.points.extend(frag.points);
                                }
                                continue;
                            }
                        }
                    }
                    stitched.push(frag);
                }
                stitched
            } else {
                trimmed
            };
            if is_infill_role && !final_frags.is_empty() && first_infill_idx.is_none() {
                first_infill_idx = Some(new_paths.len());
            }
            new_paths.extend(final_frags);
        }
        // Emit 1 smooth anchor contour along trimmed cut boundaries so exposed solid infill ends
        // never curl up unsupported over sparse infill pockets.
        if let Some(insert_at) = first_infill_idx
            && !layer.slice_regions.is_empty()
        {
            let solid_w = config.process.solid_infill_width_mm;
            let anchor_join = JoinType::Round {
                arc_tolerance_nm: mm_to_nm(0.03)?,
            };
            if let Ok(remaining) = difference(&layer.slice_regions, &prev_trim_mask)
                && !remaining.is_empty()
                && let Ok(cut_walls) = offset(&remaining, mm_to_nm(-0.5 * solid_w)?, anchor_join)
                && !cut_walls.is_empty()
                && let Ok(cut_zone) = offset(&prev_trim_mask, mm_to_nm(1.5 * solid_w)?, anchor_join)
                && !cut_zone.is_empty()
            {
                let anchor_speed = config.process.effective_solid_infill_speed_mm_s().min(60.0);
                let mut anchors = Vec::new();
                for ex in &cut_walls {
                    for frag in clip_polylines(std::slice::from_ref(&ex.outer.points), &cut_zone)? {
                        if polyline_length_mm(&frag, false) >= 2.0 {
                            anchors.push(ExtrusionPath {
                                role: ExtrusionRole::InternalSolidInfill,
                                width_mm: solid_w,
                                point_widths_mm: Vec::new(),
                                height_mm: layer.height_mm,
                                speed_mm_s: anchor_speed,
                                flow_ratio: 1.0,
                                points: frag,
                                closed: false,
                                object_id,
                                fan_percent: None,
                                point_z_mm: Vec::new(),
                                point_heights_mm: Vec::new(),
                                z_top_mm_override: None,
                            });
                        }
                    }
                    for hole in &ex.holes {
                        for frag in clip_polylines(std::slice::from_ref(&hole.points), &cut_zone)? {
                            if polyline_length_mm(&frag, false) >= 2.0 {
                                anchors.push(ExtrusionPath {
                                    role: ExtrusionRole::InternalSolidInfill,
                                    width_mm: solid_w,
                                    point_widths_mm: Vec::new(),
                                    height_mm: layer.height_mm,
                                    speed_mm_s: anchor_speed,
                                    flow_ratio: 1.0,
                                    points: frag,
                                    closed: false,
                                    object_id,
                                    fan_percent: None,
                                    point_z_mm: Vec::new(),
                                    point_heights_mm: Vec::new(),
                                    z_top_mm_override: None,
                                });
                            }
                        }
                    }
                }
                if !anchors.is_empty() {
                    new_paths.splice(insert_at..insert_at, anchors);
                }
            }
        }
        layer.paths = new_paths;
        if had_paths
            && layer.paths.is_empty()
            && let Some(flag) = emptied_by_trim.get_mut(layer_idx)
        {
            *flag = true;
        }
    }

    if compact_emptied {
        let mut kept = Vec::with_capacity(planar_layers.len());
        for (idx, layer) in planar_layers.drain(..).enumerate() {
            if emptied_by_trim.get(idx).copied().unwrap_or(false) {
                continue;
            }
            kept.push(layer);
        }
        while kept
            .last()
            .is_some_and(|l| l.paths.is_empty() && l.slice_regions.is_empty())
        {
            kept.pop();
        }
        for (idx, layer) in kept.iter_mut().enumerate() {
            layer.index = idx;
        }
        *planar_layers = kept;
    }
    Ok(())
}

fn trim_path_against_mask(
    path: ExtrusionPath,
    trim_mask: &[ExPolygon],
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if path.points.len() < 2 {
        return Ok(Vec::new());
    }
    let aabb_hits = path.points.iter().any(|&p| {
        trim_mask.iter().any(|ex| {
            ex.aabb().is_some_and(|bb| {
                p.x >= bb.min.x - 1_000_000
                    && p.x <= bb.max.x + 1_000_000
                    && p.y >= bb.min.y - 1_000_000
                    && p.y <= bb.max.y + 1_000_000
            })
        })
    });
    if !aabb_hits && !path.closed {
        // Still check bounding box intersection in case a long line crosses the mask without endpoints inside.
        let mut min_x = i64::MAX;
        let mut max_x = i64::MIN;
        let mut min_y = i64::MAX;
        let mut max_y = i64::MIN;
        for &p in &path.points {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        let crosses_any = trim_mask.iter().any(|ex| {
            ex.aabb().is_some_and(|bb| {
                max_x >= bb.min.x && min_x <= bb.max.x && max_y >= bb.min.y && min_y <= bb.max.y
            })
        });
        if !crosses_any {
            return Ok(vec![path]);
        }
    }

    let mut input_pts = path.points.clone();
    if path.closed
        && let (Some(&first), Some(&last)) = (input_pts.first(), input_pts.last())
        && first != last
    {
        input_pts.push(first);
    }

    let clipped = clip_polylines_difference(std::slice::from_ref(&input_pts), trim_mask)?;
    if clipped.is_empty() {
        return Ok(Vec::new());
    }

    // Preserve the exact original path (including closed flag & variable widths) when unclipped.
    if clipped.len() == 1
        && let Some(only) = clipped.first()
        && only.len() == input_pts.len()
        && only.iter().zip(input_pts.iter()).all(|(a, b)| a == b)
    {
        return Ok(vec![path]);
    }

    let min_len_mm = if matches!(
        path.role,
        ExtrusionRole::SparseInfill
            | ExtrusionRole::InternalSolidInfill
            | ExtrusionRole::InternalBridge
            | ExtrusionRole::TopSurface
    ) {
        (5.0 * path.width_mm).max(2.20)
    } else {
        (0.5 * path.width_mm).max(0.20)
    };
    let mut out = Vec::with_capacity(clipped.len());
    for pts in clipped {
        if pts.len() < 2 {
            continue;
        }
        let mut len = 0.0_f64;
        for w in pts.windows(2) {
            if let (Some(&a), Some(&b)) = (w.first(), w.get(1)) {
                len += a.distance_mm(b);
            }
        }
        if len < min_len_mm {
            continue;
        }
        out.push(ExtrusionPath {
            role: path.role,
            width_mm: path.width_mm,
            point_widths_mm: Vec::new(),
            height_mm: path.height_mm,
            speed_mm_s: path.speed_mm_s,
            flow_ratio: path.flow_ratio,
            points: pts,
            closed: false,
            object_id: path.object_id,
            fan_percent: path.fan_percent,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        });
    }
    Ok(out)
}

struct PlanarObstructionGrid {
    min_x: f64,
    min_y: f64,
    cell_size: f64,
    nx: usize,
    ny: usize,
    max_z: f64,
    points: Vec<(f64, f64, f64, bool)>,
    cells: Vec<Vec<usize>>,
}

impl PlanarObstructionGrid {
    fn is_clear_envelope(&self, vx: f64, vy: f64, vz: f64, env: &ToolheadEnvelope) -> bool {
        const EPS: f64 = 0.02;
        const CONFORMAL_SEAM_EPS: f64 = 0.05;
        if self.points.is_empty() || self.max_z <= vz + EPS {
            return true;
        }
        let padded_env = env.padded(0.03);
        let seam_r = env.tip_radius_mm() + 0.15;
        let max_dz = (self.max_z - vz).max(0.0);
        let (gx0, gx1, gy0, gy1) =
            if padded_env.gantry_z_mm().is_finite() && max_dz > padded_env.gantry_z_mm() + EPS {
                (0, self.nx - 1, 0, self.ny - 1)
            } else {
                let max_r = padded_env.max_xy_reach_mm(max_dz);
                let gx0 = (((vx - max_r - self.min_x) / self.cell_size).floor() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let gx1 = (((vx + max_r - self.min_x) / self.cell_size).floor() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let gy0 = (((vy - max_r - self.min_y) / self.cell_size).floor() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                let gy1 = (((vy + max_r - self.min_y) / self.cell_size).floor() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                (gx0, gx1, gy0, gy1)
            };

        for gy in gy0..=gy1 {
            for gx in gx0..=gx1 {
                let Some(cell) = self.cells.get(gy * self.nx + gx) else {
                    continue;
                };
                for &p_idx in cell {
                    let Some(&(px, py, pz, is_prior_conf)) = self.points.get(p_idx) else {
                        continue;
                    };
                    let dz = pz - vz;
                    if dz <= EPS {
                        continue;
                    }
                    let dx = px - vx;
                    let dy = py - vy;
                    let d_xy = dx.hypot(dy);
                    let max_adj_slope = env.cone_deg().min(30.75).to_radians().tan();
                    let max_adj_dz = (d_xy * max_adj_slope).clamp(CONFORMAL_SEAM_EPS, 0.25);
                    if is_prior_conf && d_xy <= seam_r && dz <= max_adj_dz {
                        continue;
                    }
                    if padded_env.min_dz_at(dx, dy) < dz {
                        return false;
                    }
                }
            }
        }
        true
    }
}

#[allow(clippy::too_many_arguments)]
fn collect_planar_obstructions(
    min_band_z: f64,
    z_band_hi_eff: f64,
    planar_layers: &[SlicedLayer],
    prior_conformal_layers: &[SlicedLayer],
    sibling_points: &[(f64, f64, f64)],
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
) -> PlanarObstructionGrid {
    let shell_thickness =
        (config.non_planar.conformal_layers as f64) * config.process.layer_height_mm;
    let min_relevant_z = min_band_z + z_shift_mm - shell_thickness - 0.1;
    let max_relevant_z = z_band_hi_eff + z_shift_mm + 0.05;

    let mut points = Vec::new();
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;

    let mut push_layer_points = |layer: &SlicedLayer, check_z_window: bool, is_prior_conf: bool| {
        if check_z_window && (layer.z_top_mm <= min_relevant_z || layer.z_top_mm > max_relevant_z) {
            return;
        }
        let default_pz = layer.z_top_mm;
        for path in &layer.paths {
            let same_obj = match (object_id, path.object_id) {
                (Some(expected), Some(actual)) => expected == actual,
                (None, _) => true,
                (Some(_), None) => false,
            };
            if !same_obj || !is_part_extrusion_role(path.role) || path.points.len() < 2 {
                continue;
            }
            let n = path.points.len();
            let edges = if path.closed { n } else { n - 1 };
            let has_var_z = path.point_z_mm.len() == n;
            for i in 0..edges {
                let next_i = (i + 1) % n;
                let (Some(&a), Some(&b)) = (path.points.get(i), path.points.get(next_i)) else {
                    continue;
                };
                let za = if has_var_z {
                    path.point_z_mm.get(i).copied().unwrap_or(default_pz)
                } else {
                    default_pz
                };
                let zb = if has_var_z {
                    path.point_z_mm.get(next_i).copied().unwrap_or(default_pz)
                } else {
                    default_pz
                };
                if za.max(zb) <= min_relevant_z {
                    continue;
                }
                let dist = a.distance_mm(b);
                let steps = (dist / 0.25).ceil().max(1.0) as usize;
                let (ax, ay) = a.to_mm();
                let (bx, by) = b.to_mm();
                for s in 0..=steps {
                    if s == 0 && i > 0 {
                        continue;
                    }
                    let t = (s as f64) / (steps as f64);
                    let px = ax + t * (bx - ax);
                    let py = ay + t * (by - ay);
                    let pz = za + t * (zb - za);
                    min_x = min_x.min(px);
                    min_y = min_y.min(py);
                    max_x = max_x.max(px);
                    max_y = max_y.max(py);
                    max_z = max_z.max(pz);
                    points.push((px, py, pz, is_prior_conf));
                }
            }
        }
    };

    for layer in planar_layers {
        push_layer_points(layer, true, false);
    }
    for layer in prior_conformal_layers {
        push_layer_points(layer, false, true);
    }
    for &(px, py, pz_eff) in sibling_points {
        let pz = pz_eff + z_shift_mm;
        if pz > min_relevant_z && pz <= max_relevant_z {
            min_x = min_x.min(px);
            min_y = min_y.min(py);
            max_x = max_x.max(px);
            max_y = max_y.max(py);
            max_z = max_z.max(pz);
            points.push((px, py, pz, false));
        }
    }

    if points.is_empty() || !min_x.is_finite() || !max_x.is_finite() {
        return PlanarObstructionGrid {
            min_x: 0.0,
            min_y: 0.0,
            cell_size: 2.0,
            nx: 0,
            ny: 0,
            max_z: f64::NEG_INFINITY,
            points: Vec::new(),
            cells: Vec::new(),
        };
    }

    let span_x = (max_x - min_x).max(1.0);
    let span_y = (max_y - min_y).max(1.0);
    let cell_size = (span_x / 128.0).max(span_y / 128.0).max(1.0);
    let nx = ((span_x / cell_size).ceil() as usize).clamp(1, 128);
    let ny = ((span_y / cell_size).ceil() as usize).clamp(1, 128);
    let mut cells: Vec<Vec<usize>> = vec![Vec::new(); nx.saturating_mul(ny)];
    let mut dedup_points: Vec<(f64, f64, f64, bool)> = Vec::with_capacity(points.len().min(32_768));
    // Keep only the tallest obstruction Z for coincident XY samples across stacked planar layers
    // without shifting XY coordinates (<= 0.02 mm tolerance).
    for (px, py, pz, is_prior_conf) in points {
        let gx = (((px - min_x) / cell_size).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
        let gy = (((py - min_y) / cell_size).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
        let Some(cell) = cells.get_mut(gy * nx + gx) else {
            continue;
        };
        let mut merged = false;
        for &existing_idx in cell.iter() {
            if let Some(existing) = dedup_points.get_mut(existing_idx)
                && (existing.0 - px).abs() <= 0.02
                && (existing.1 - py).abs() <= 0.02
            {
                if pz > existing.2 {
                    existing.2 = pz;
                    existing.3 = is_prior_conf;
                } else if (pz - existing.2).abs() <= 1e-6 && !is_prior_conf {
                    existing.3 = false;
                }
                merged = true;
                break;
            }
        }
        if !merged {
            let new_idx = dedup_points.len();
            dedup_points.push((px, py, pz, is_prior_conf));
            cell.push(new_idx);
        }
    }

    PlanarObstructionGrid {
        min_x,
        min_y,
        cell_size,
        nx,
        ny,
        max_z,
        points: dedup_points,
        cells,
    }
}

impl ConformalAnalysis {
    /// Bilinear `Z_env` estimate inside `(vx_n, vy_n)` when all 4 enclosing corners were evaluated.
    fn local_z_env_bilinear(&self, band: &AnalyzedBand, x_mm: f64, y_mm: f64) -> Option<f64> {
        if self.vx_n < 2 || self.vy_n < 2 || !x_mm.is_finite() || !y_mm.is_finite() {
            return None;
        }
        let fx = (x_mm - self.origin_x) / self.step;
        let fy = (y_mm - self.origin_y) / self.step;
        let vx0 = (fx.floor() as isize).clamp(0, (self.vx_n - 2) as isize) as usize;
        let vy0 = (fy.floor() as isize).clamp(0, (self.vy_n - 2) as isize) as usize;
        let tx = (fx - (vx0 as f64)).clamp(0.0, 1.0);
        let ty = (fy - (vy0 as f64)).clamp(0.0, 1.0);
        let z00 = band.z_env.get(vy0 * self.vx_n + vx0).copied().flatten()?;
        let z10 = band
            .z_env
            .get(vy0 * self.vx_n + vx0 + 1)
            .copied()
            .flatten()?;
        let z01 = band
            .z_env
            .get((vy0 + 1) * self.vx_n + vx0)
            .copied()
            .flatten()?;
        let z11 = band
            .z_env
            .get((vy0 + 1) * self.vx_n + vx0 + 1)
            .copied()
            .flatten()?;
        if z00.is_finite() && z10.is_finite() && z01.is_finite() && z11.is_finite() {
            let zx0 = z00 + tx * (z10 - z00);
            let zx1 = z01 + tx * (z11 - z01);
            Some(zx0 + ty * (zx1 - zx0))
        } else {
            Some(z00.max(z10).max(z01).max(z11))
        }
    }
}

struct GlobalPassToolpaths {
    contours_1: Vec<ExPolygon>,
    contours_2: Vec<ExPolygon>,
    hatch_rows: Vec<(i64, f64, f64, f64)>,
    hatch_k_start: i64,
    hatch_row_count: usize,
    hatch_angle_rad: f64,
}

#[derive(Debug, Clone)]
struct BandHatchFrag {
    row_key: i64,
    u_mid: f64,
    points: Vec<Point2>,
    handoff_start: bool,
    handoff_end: bool,
    allow_below_prev_hi: bool,
}

#[derive(Debug, Clone, Copy)]
struct HatchInterval {
    row_key: i64,
    v_mm: f64,
    u0: f64,
    u1: f64,
    handoff_lo: bool,
    handoff_hi: bool,
    zipper_lo: bool,
    zipper_hi: bool,
}

fn zipper_stagger_mm(row_key: i64, phase_idx: usize, max_stagger_mm: f64) -> f64 {
    let r = row_key as f64;
    let p = (phase_idx as f64) * 1.91;
    let w = 0.42 * (r * 2.399_963 + p).sin()
        + 0.34 * (r * 0.61 + p * 1.63 + 0.7).cos()
        + 0.24 * (r * 1.31 + p * 2.17 + 1.9).sin();
    (0.5 * (1.0 + w)).clamp(0.0, 1.0) * max_stagger_mm
}

fn build_global_pass_toolpaths(
    global_pass_union: &[Vec<ExPolygon>],
    config: &PrintConfig,
) -> Result<Vec<GlobalPassToolpaths>, SliceError> {
    let n_conf = config.non_planar.conformal_layers as usize;
    let h_nom = config.process.layer_height_mm;
    let solid_w = config.process.solid_infill_width_mm;
    let solid_spacing = stadium_spacing_mm(solid_w, h_nom);
    let round_join = JoinType::Round {
        arc_tolerance_nm: mm_to_nm(0.04)?,
    };

    let mut out = Vec::with_capacity(n_conf);
    for k in 0..n_conf {
        let rev_k = n_conf - 1 - k;
        let hatch_angle = if rev_k.is_multiple_of(2) {
            FRAC_PI_4
        } else {
            -FRAC_PI_4
        };
        let regions_k = global_pass_union.get(k).map(Vec::as_slice).unwrap_or(&[]);
        if regions_k.is_empty() {
            out.push(GlobalPassToolpaths {
                contours_1: Vec::new(),
                contours_2: Vec::new(),
                hatch_rows: Vec::new(),
                hatch_k_start: 0,
                hatch_row_count: 0,
                hatch_angle_rad: hatch_angle,
            });
            continue;
        }
        let c1 = offset(regions_k, mm_to_nm(-0.5 * solid_w)?, round_join)?;
        let contours_1 = if c1.is_empty() {
            regions_k.to_vec()
        } else {
            c1
        };
        let contours_2 = offset(regions_k, mm_to_nm(-1.5 * solid_w)?, round_join)?;
        let n_contours = if contours_2.is_empty() {
            1usize
        } else {
            2usize
        };
        let infill_inset_mm = -((n_contours as f64) - 0.25) * solid_w;
        let infill_inset = offset(regions_k, mm_to_nm(infill_inset_mm)?, round_join)?;
        let (hatch_rows, hatch_k_start, hatch_row_count) = if infill_inset.is_empty() {
            (Vec::new(), 0, 0)
        } else if let Some(HatchSegmentsGrid {
            k_start,
            count,
            segs,
            ..
        }) = extract_rectilinear_hatch_segments(
            &infill_inset,
            hatch_angle,
            solid_spacing,
            0.0,
            0.08,
        )? {
            let rows = segs
                .into_iter()
                .map(|s| (s.row, s.v_mid, s.u0, s.u1))
                .collect();
            (rows, k_start, count)
        } else {
            (Vec::new(), 0, 0)
        };
        out.push(GlobalPassToolpaths {
            contours_1,
            contours_2,
            hatch_rows,
            hatch_k_start,
            hatch_row_count,
            hatch_angle_rad: hatch_angle,
        });
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn partition_multi_band_global_hatch(
    analysis: &ConformalAnalysis,
    planar_grids: &[PlanarObstructionGrid],
    global_pass_toolpaths: &[GlobalPassToolpaths],
    toolhead_env: &ToolheadEnvelope,
    config: &PrintConfig,
    z_shift_mm: f64,
) -> Result<Vec<Vec<Vec<BandHatchFrag>>>, SliceError> {
    let n_bands = analysis.bands.len();
    let n_conf = config.non_planar.conformal_layers as usize;
    let h_nom = config.process.layer_height_mm;
    let solid_w = config.process.solid_infill_width_mm;
    let solid_spacing = stadium_spacing_mm(solid_w, h_nom);
    let min_frag_len = (0.35 * solid_w).clamp(0.14, 0.22);
    let weld_margin_mm = if n_conf <= 1 { 0.12 } else { 0.08 };
    let weld_ov = if n_conf <= 1 { 0.10 } else { 0.08 };
    let safe_max_slope_deg = config
        .non_planar
        .max_slope_deg
        .min((toolhead_env.cone_deg() - 0.25).max(0.5))
        .clamp(0.5, 89.5);
    let intra_band_env = toolhead_env.with_tip_radius(0.0);

    let mut out: Vec<Vec<Vec<BandHatchFrag>>> = vec![vec![Vec::new(); n_conf]; n_bands];

    for k in 0..n_conf {
        let Some(gp) = global_pass_toolpaths.get(k) else {
            continue;
        };
        if gp.hatch_rows.is_empty() {
            continue;
        }
        let rev_k = n_conf - 1 - k;
        let d_k = (rev_k as f64) * h_nom;
        let z_offset_eff = -d_k;
        let z_offset = z_offset_eff + z_shift_mm;
        let cos_a = gp.hatch_angle_rad.cos();
        let sin_a = gp.hatch_angle_rad.sin();

        let mut band_row_hits: Vec<Vec<Vec<f64>>> = Vec::with_capacity(n_bands);
        let mut band_aabbs: Vec<Vec<Option<layercraft_geom::Aabb2>>> = Vec::with_capacity(n_bands);
        for band in &analysis.bands {
            let regions_k = band
                .pass_regions
                .get(k)
                .map(Vec::as_slice)
                .unwrap_or(band.regions.as_slice());
            let hits = if regions_k.is_empty() {
                Vec::new()
            } else {
                build_scanline_row_hits(
                    regions_k,
                    cos_a,
                    sin_a,
                    solid_spacing,
                    gp.hatch_k_start,
                    gp.hatch_row_count,
                )
            };
            band_row_hits.push(hits);
            band_aabbs.push(regions_k.iter().map(ExPolygon::aabb).collect());
        }

        let mut per_band_rows: Vec<std::collections::BTreeMap<i64, Vec<HatchInterval>>> =
            vec![std::collections::BTreeMap::new(); n_bands];
        for &(row_key, v_mm, g_u0, g_u1) in &gp.hatch_rows {
            let row_off = (row_key - gp.hatch_k_start).max(0) as usize;
            for b in 0..n_bands {
                let hits = band_row_hits
                    .get(b)
                    .and_then(|v| v.get(row_off))
                    .map(Vec::as_slice)
                    .unwrap_or(&[]);
                for &[r0, r1] in hits.as_chunks::<2>().0 {
                    let u0 = g_u0.max(r0);
                    let u1 = g_u1.min(r1);
                    if u1 - u0 >= min_frag_len
                        && let Some(row_map) = per_band_rows.get_mut(b)
                    {
                        row_map.entry(row_key).or_default().push(HatchInterval {
                            row_key,
                            v_mm,
                            u0,
                            u1,
                            handoff_lo: false,
                            handoff_hi: false,
                            zipper_lo: false,
                            zipper_hi: false,
                        });
                    }
                }
            }
        }
        for row_map in &mut per_band_rows {
            for ivs in row_map.values_mut() {
                ivs.sort_by(|a, b| a.u0.total_cmp(&b.u0));
            }
        }

        let point_in_band_pass = |band_i: usize, px: f64, py: f64| -> bool {
            let Ok(pt) = Point2::from_mm(px, py) else {
                return false;
            };
            let Some(band) = analysis.bands.get(band_i) else {
                return false;
            };
            let regs = band
                .pass_regions
                .get(k)
                .map(Vec::as_slice)
                .unwrap_or(band.regions.as_slice());
            let Some(aabbs) = band_aabbs.get(band_i) else {
                return false;
            };
            regs.iter().zip(aabbs.iter()).any(|(r, bb_opt)| {
                bb_opt.is_some_and(|bb| {
                    pt.x >= bb.min.x
                        && pt.x <= bb.max.x
                        && pt.y >= bb.min.y
                        && pt.y <= bb.max.y
                        && r.contains_point(pt)
                })
            })
        };

        for b in 0..n_bands.saturating_sub(1) {
            let (Some(band_lo), Some(band_hi), Some(grid_hi)) = (
                analysis.bands.get(b),
                analysis.bands.get(b + 1),
                planar_grids.get(b + 1),
            ) else {
                continue;
            };
            let z_cap_surf_hi = if band_hi.is_last_band {
                band_hi.z_band_hi_eff
            } else {
                band_hi.z_band_hi_eff + d_k
            };
            let max_stagger_mm = if k + 1 == n_conf { 1.6 } else { 1.0 };
            let min_z_zipper = if k + 1 == n_conf {
                band_lo.z_band_hi_eff - 0.45
            } else {
                band_lo.z_band_hi_eff + ((n_conf - 1 - (k + 1)) as f64) * h_nom + 0.02
            };
            let min_keep_len = (3.5 * solid_w).max(1.5);

            let (left, right) = per_band_rows.split_at_mut(b + 1);
            let (Some(lo_map), Some(hi_map)) = (left.get_mut(b), right.first_mut()) else {
                continue;
            };

            for (&row_key, lo_ivs) in lo_map.iter_mut() {
                let Some(hi_ivs) = hi_map.get_mut(&row_key) else {
                    continue;
                };
                for lo_iv in lo_ivs.iter_mut() {
                    for hi_iv in hi_ivs.iter_mut() {
                        let case1 = !lo_iv.handoff_hi
                            && !hi_iv.handoff_lo
                            && (hi_iv.u0 - lo_iv.u1).abs() <= weld_margin_mm + 0.35
                            && lo_iv.u0 < hi_iv.u0
                            && lo_iv.u1 < hi_iv.u1;
                        let case2 = !lo_iv.handoff_lo
                            && !hi_iv.handoff_hi
                            && (lo_iv.u0 - hi_iv.u1).abs() <= weld_margin_mm + 0.35
                            && hi_iv.u0 < lo_iv.u0
                            && hi_iv.u1 < lo_iv.u1;
                        if !case1 && !case2 {
                            continue;
                        }

                        let (dir, u_seam, phase_idx) = if case1 {
                            (-1.0_f64, lo_iv.u1, k * 2)
                        } else {
                            (1.0_f64, lo_iv.u0, k * 2 + 1)
                        };
                        let desired_shift = zipper_stagger_mm(row_key, phase_idx, max_stagger_mm);
                        let max_geom_shift = (lo_iv.u1 - lo_iv.u0 - min_keep_len).max(0.0);
                        let target_s = desired_shift.min(max_geom_shift);

                        let mut actual_shift = 0.0_f64;
                        let max_steps = (target_s / 0.20).ceil() as usize;
                        for step_i in 1..=max_steps {
                            let s = ((step_i as f64) * 0.20).min(target_s);
                            let u_test = u_seam + dir * s;
                            let px = u_test * cos_a - lo_iv.v_mm * sin_a;
                            let py = u_test * sin_a + lo_iv.v_mm * cos_a;
                            if !point_in_band_pass(b, px, py) {
                                break;
                            }
                            let Some(sample) =
                                sample_surface_with_fallback(&analysis.sampler, px, py)
                            else {
                                break;
                            };
                            if sample.slope_deg > safe_max_slope_deg
                                || sample.z_mm < band_lo.min_region_z
                                || sample.z_mm < min_z_zipper
                                || sample.z_mm > z_cap_surf_hi + 0.05
                            {
                                break;
                            }
                            let vz_abs = sample.z_mm.min(z_cap_surf_hi) + z_offset;
                            let clear_hi = is_band_point_envelope_clear(
                                &analysis.sampler,
                                analysis,
                                band_hi,
                                grid_hi,
                                toolhead_env,
                                &intra_band_env,
                                px,
                                py,
                                vz_abs,
                                z_shift_mm,
                                z_offset_eff,
                                safe_max_slope_deg,
                                band_hi.min_region_z,
                                band_hi.z_band_hi_eff,
                            );
                            let clear_slack = is_band_point_envelope_clear(
                                &analysis.sampler,
                                analysis,
                                band_hi,
                                grid_hi,
                                toolhead_env,
                                &intra_band_env,
                                px,
                                py,
                                vz_abs - 0.05,
                                z_shift_mm,
                                z_offset_eff,
                                safe_max_slope_deg,
                                band_hi.min_region_z,
                                band_hi.z_band_hi_eff,
                            );
                            if !clear_hi || !clear_slack {
                                break;
                            }
                            actual_shift = s;
                        }

                        if case1 {
                            let u_cut = u_seam - actual_shift;
                            lo_iv.u1 = u_cut;
                            lo_iv.handoff_hi = true;
                            hi_iv.u0 = (u_cut - weld_ov).max(lo_iv.u0);
                            hi_iv.handoff_lo = true;
                            if actual_shift > 0.02 {
                                hi_iv.zipper_lo = true;
                            }
                        } else {
                            let u_cut = u_seam + actual_shift;
                            lo_iv.u0 = u_cut;
                            lo_iv.handoff_lo = true;
                            hi_iv.u1 = (u_cut + weld_ov).min(lo_iv.u1);
                            hi_iv.handoff_hi = true;
                            if actual_shift > 0.02 {
                                hi_iv.zipper_hi = true;
                            }
                        }
                    }
                }
            }
        }

        for (b, row_map) in per_band_rows.into_iter().enumerate() {
            let Some(band_out) = out.get_mut(b).and_then(|v| v.get_mut(k)) else {
                continue;
            };
            for ivs in row_map.into_values() {
                for iv in ivs {
                    if iv.u1 - iv.u0 < min_frag_len {
                        continue;
                    }
                    let ax = iv.u0 * cos_a - iv.v_mm * sin_a;
                    let ay = iv.u0 * sin_a + iv.v_mm * cos_a;
                    let bx = iv.u1 * cos_a - iv.v_mm * sin_a;
                    let by = iv.u1 * sin_a + iv.v_mm * cos_a;
                    let pa = Point2::from_mm(ax, ay)?;
                    let pb = Point2::from_mm(bx, by)?;
                    band_out.push(BandHatchFrag {
                        row_key: iv.row_key,
                        u_mid: 0.5 * (iv.u0 + iv.u1),
                        points: vec![pa, pb],
                        handoff_start: iv.handoff_lo,
                        handoff_end: iv.handoff_hi,
                        allow_below_prev_hi: iv.zipper_lo || iv.zipper_hi,
                    });
                }
            }
        }
    }

    Ok(out)
}

fn clip_closed_ring_to_band(
    ring: &[Point2],
    clip_mask: &[ExPolygon],
) -> Result<Vec<(Vec<Point2>, bool)>, SliceError> {
    if ring.len() < 3 || clip_mask.is_empty() {
        return Ok(Vec::new());
    }
    let mut ring_closed = ring.to_vec();
    if let (Some(&first), Some(&last)) = (ring_closed.first(), ring_closed.last())
        && first != last
    {
        ring_closed.push(first);
    }
    let mut clipped = clip_polylines(std::slice::from_ref(&ring_closed), clip_mask)?;
    if clipped.is_empty() {
        return Ok(Vec::new());
    }
    if clipped.len() == 1
        && let Some(only) = clipped.first()
        && let (Some(&s), Some(&e)) = (only.first(), only.last())
        && s.distance_mm(e) <= 0.02
    {
        let len_clipped = polyline_length_mm(only, false);
        let len_orig = polyline_length_mm(ring, true);
        if (len_clipped - len_orig).abs() <= 0.05 {
            return Ok(vec![(ring.to_vec(), true)]);
        }
    }
    if clipped.len() >= 2
        && let (Some(first), Some(last)) = (clipped.first(), clipped.last())
        && let (Some(&fp), Some(&lp)) = (first.first(), last.last())
        && fp.distance_mm(lp) <= 0.02
    {
        let first_seg = clipped.remove(0);
        if let Some(last_seg) = clipped.last_mut() {
            let skip_dup = first_seg
                .first()
                .zip(last_seg.last())
                .is_some_and(|(&a, &b)| a == b);
            if skip_dup {
                last_seg.extend(first_seg.into_iter().skip(1));
            } else {
                last_seg.extend(first_seg);
            }
        }
    }
    Ok(clipped.into_iter().map(|pts| (pts, false)).collect())
}

fn order_conformal_hatch_serpentine(
    mut frags: Vec<BandHatchFrag>,
    solid_w: f64,
) -> Vec<BandHatchFrag> {
    if frags.len() <= 1 {
        return frags;
    }
    frags.sort_by(|a, b| {
        a.row_key
            .cmp(&b.row_key)
            .then_with(|| a.u_mid.total_cmp(&b.u_mid))
    });
    let max_link = 3.2 * solid_w;
    let n = frags.len();
    let mut used = vec![false; n];
    let mut ordered = Vec::with_capacity(n);

    for start_idx in 0..n {
        if used.get(start_idx).copied().unwrap_or(true) {
            continue;
        }
        if let Some(slot) = used.get_mut(start_idx) {
            *slot = true;
        }
        let Some(first_frag) = frags.get(start_idx).cloned() else {
            continue;
        };
        let mut cur_row = first_frag.row_key;
        let mut last_pt = match first_frag.points.last() {
            Some(&pt) => pt,
            None => continue,
        };
        ordered.push(first_frag);

        loop {
            let mut best_cand: Option<(usize, i64, bool, f64)> = None;
            for (cand_idx, cand) in frags.iter().enumerate() {
                if used.get(cand_idx).copied().unwrap_or(true) {
                    continue;
                }
                let row_delta = cand.row_key - cur_row;
                if row_delta <= 0 {
                    continue;
                }
                if row_delta > 1 {
                    break;
                }
                let (Some(&p_first), Some(&p_last)) = (cand.points.first(), cand.points.last())
                else {
                    continue;
                };
                for (rev, entry_pt) in [(false, p_first), (true, p_last)] {
                    let d = last_pt.distance_mm(entry_pt);
                    if d <= max_link && best_cand.is_none_or(|(_, _, _, bd)| d < bd) {
                        best_cand = Some((cand_idx, cand.row_key, rev, d));
                    }
                }
            }
            let Some((chosen, chosen_row, rev, _)) = best_cand else {
                break;
            };
            if let Some(slot) = used.get_mut(chosen) {
                *slot = true;
            }
            cur_row = chosen_row;
            if let Some(next_frag) = frags.get(chosen) {
                let emitted = if rev {
                    BandHatchFrag {
                        row_key: next_frag.row_key,
                        u_mid: next_frag.u_mid,
                        points: next_frag.points.iter().rev().copied().collect(),
                        handoff_start: next_frag.handoff_end,
                        handoff_end: next_frag.handoff_start,
                        allow_below_prev_hi: next_frag.allow_below_prev_hi,
                    }
                } else {
                    next_frag.clone()
                };
                if let Some(&new_last) = emitted.points.last() {
                    last_pt = new_last;
                    ordered.push(emitted);
                }
            }
        }
    }
    ordered
}

#[allow(clippy::too_many_arguments)]
fn generate_conformal_layers_for_band(
    sampler: &TopSurfaceHeightfield,
    analysis: &ConformalAnalysis,
    band: &AnalyzedBand,
    planar_obstructions: &PlanarObstructionGrid,
    toolhead_env: &ToolheadEnvelope,
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
    start_layer_idx: usize,
    global_pass_toolpaths: Option<&[GlobalPassToolpaths]>,
    band_hatch_frags: Option<&[Vec<BandHatchFrag>]>,
) -> Result<Vec<SlicedLayer>, SliceError> {
    let n_conf = config.non_planar.conformal_layers as usize;
    let h_nom = config.process.layer_height_mm;
    let solid_w = config.process.solid_infill_width_mm;
    let solid_spacing = stadium_spacing_mm(solid_w, h_nom);
    let top_speed = config
        .non_planar
        .speed_mm_s
        .min(config.process.effective_top_surface_speed_mm_s())
        .max(5.0);
    let chord_mm = config.non_planar.chord_length_mm.max(0.05);

    let mut out = Vec::with_capacity(n_conf);
    for k in 0..n_conf {
        let rev_k = n_conf - 1 - k;
        let pass_speed = if k + 1 == n_conf {
            top_speed
        } else {
            (top_speed * 0.80).max(15.0)
        };
        let d_k = (rev_k as f64) * h_nom;
        let z_offset_eff = -d_k;
        let z_offset = z_offset_eff + z_shift_mm;
        let z_cap_surf_eff = if band.is_last_band {
            band.z_band_hi_eff
        } else {
            band.z_band_hi_eff + d_k
        };
        let hatch_angle = if rev_k.is_multiple_of(2) {
            FRAC_PI_4
        } else {
            -FRAC_PI_4
        };

        let regions_k = band
            .pass_regions
            .get(k)
            .map(Vec::as_slice)
            .unwrap_or(band.regions.as_slice());
        if regions_k.is_empty() {
            continue;
        }

        let mut layer_paths = Vec::new();
        if let Some(global_pass) = global_pass_toolpaths.and_then(|gps| gps.get(k)) {
            let emit_ring_clipped =
                |ring: &[Point2], out_paths: &mut Vec<ExtrusionPath>| -> Result<(), SliceError> {
                    for (pts, is_closed) in clip_closed_ring_to_band(ring, regions_k)? {
                        out_paths.extend(build_non_planar_paths(
                            sampler,
                            analysis,
                            band,
                            planar_obstructions,
                            toolhead_env,
                            config,
                            &pts,
                            is_closed,
                            chord_mm,
                            z_offset,
                            z_offset_eff,
                            z_shift_mm,
                            band.min_region_z,
                            band.z_band_hi_eff,
                            z_cap_surf_eff,
                            h_nom,
                            solid_w,
                            pass_speed,
                            object_id,
                            true,
                            (false, false),
                            false,
                        )?);
                    }
                    Ok(())
                };

            for ex in &global_pass.contours_1 {
                emit_ring_clipped(&ex.outer.points, &mut layer_paths)?;
                for hole in &ex.holes {
                    emit_ring_clipped(&hole.points, &mut layer_paths)?;
                }
            }
            for ex in &global_pass.contours_2 {
                emit_ring_clipped(&ex.outer.points, &mut layer_paths)?;
                for hole in &ex.holes {
                    emit_ring_clipped(&hole.points, &mut layer_paths)?;
                }
            }

            let raw_frags = band_hatch_frags
                .and_then(|per_k| per_k.get(k))
                .cloned()
                .unwrap_or_default();
            let ordered_runs = order_conformal_hatch_serpentine(raw_frags, solid_w);
            for frag in ordered_runs {
                layer_paths.extend(build_non_planar_paths(
                    sampler,
                    analysis,
                    band,
                    planar_obstructions,
                    toolhead_env,
                    config,
                    &frag.points,
                    false,
                    chord_mm,
                    z_offset,
                    z_offset_eff,
                    z_shift_mm,
                    band.min_region_z,
                    band.z_band_hi_eff,
                    z_cap_surf_eff,
                    h_nom,
                    solid_w,
                    pass_speed,
                    object_id,
                    true,
                    (frag.handoff_start, frag.handoff_end),
                    frag.allow_below_prev_hi,
                )?);
            }
        } else {
            for region in regions_k {
                // 1. Emit 1..2 closed conformal boundary contour loops around smooth Omega_k.
                let round_join = JoinType::Round {
                    arc_tolerance_nm: mm_to_nm(0.04)?,
                };
                let contour_inset_1 = offset(
                    std::slice::from_ref(region),
                    mm_to_nm(-0.5 * solid_w)?,
                    round_join,
                )?;
                let contours_1 = if contour_inset_1.is_empty() {
                    std::slice::from_ref(region)
                } else {
                    contour_inset_1.as_slice()
                };
                for ex in contours_1 {
                    layer_paths.extend(build_non_planar_paths(
                        sampler,
                        analysis,
                        band,
                        planar_obstructions,
                        toolhead_env,
                        config,
                        &ex.outer.points,
                        true,
                        chord_mm,
                        z_offset,
                        z_offset_eff,
                        z_shift_mm,
                        band.min_region_z,
                        band.z_band_hi_eff,
                        z_cap_surf_eff,
                        h_nom,
                        solid_w,
                        top_speed,
                        object_id,
                        false,
                        (false, false),
                        false,
                    )?);
                    for hole in &ex.holes {
                        layer_paths.extend(build_non_planar_paths(
                            sampler,
                            analysis,
                            band,
                            planar_obstructions,
                            toolhead_env,
                            config,
                            &hole.points,
                            true,
                            chord_mm,
                            z_offset,
                            z_offset_eff,
                            z_shift_mm,
                            band.min_region_z,
                            band.z_band_hi_eff,
                            z_cap_surf_eff,
                            h_nom,
                            solid_w,
                            pass_speed,
                            object_id,
                            false,
                            (false, false),
                            false,
                        )?);
                    }
                }

                let contour_inset_2 = offset(
                    std::slice::from_ref(region),
                    mm_to_nm(-1.5 * solid_w)?,
                    round_join,
                )?;
                let n_contours = if contour_inset_2.is_empty() {
                    1usize
                } else {
                    for ex in &contour_inset_2 {
                        layer_paths.extend(build_non_planar_paths(
                            sampler,
                            analysis,
                            band,
                            planar_obstructions,
                            toolhead_env,
                            config,
                            &ex.outer.points,
                            true,
                            chord_mm,
                            z_offset,
                            z_offset_eff,
                            z_shift_mm,
                            band.min_region_z,
                            band.z_band_hi_eff,
                            z_cap_surf_eff,
                            h_nom,
                            solid_w,
                            pass_speed,
                            object_id,
                            false,
                            (false, false),
                            false,
                        )?);
                        for hole in &ex.holes {
                            layer_paths.extend(build_non_planar_paths(
                                sampler,
                                analysis,
                                band,
                                planar_obstructions,
                                toolhead_env,
                                config,
                                &hole.points,
                                true,
                                chord_mm,
                                z_offset,
                                z_offset_eff,
                                z_shift_mm,
                                band.min_region_z,
                                band.z_band_hi_eff,
                                z_cap_surf_eff,
                                h_nom,
                                solid_w,
                                pass_speed,
                                object_id,
                                false,
                                (false, false),
                                false,
                            )?);
                        }
                    }
                    2usize
                };

                // 2. Monotonic rectilinear hatch inset by -(n_contours - 0.15) * solid_w for 15% overlap.
                let infill_inset_mm = -((n_contours as f64) - 0.25) * solid_w;
                let infill_inset = offset(
                    std::slice::from_ref(region),
                    mm_to_nm(infill_inset_mm)?,
                    round_join,
                )?;
                if infill_inset.is_empty() {
                    continue;
                }
                let hatched = generate_rectilinear_hatch(
                    &infill_inset,
                    hatch_angle,
                    solid_spacing,
                    0.0,
                    true,
                    ExtrusionRole::TopSurface,
                    solid_w,
                    h_nom,
                    pass_speed,
                    1.0,
                )?;
                for hp in hatched {
                    layer_paths.extend(build_non_planar_paths(
                        sampler,
                        analysis,
                        band,
                        planar_obstructions,
                        toolhead_env,
                        config,
                        &hp.points,
                        false,
                        chord_mm,
                        z_offset,
                        z_offset_eff,
                        z_shift_mm,
                        band.min_region_z,
                        band.z_band_hi_eff,
                        z_cap_surf_eff,
                        h_nom,
                        solid_w,
                        pass_speed,
                        object_id,
                        false,
                        (false, false),
                        false,
                    )?);
                }
            }
        }

        if layer_paths.is_empty() {
            continue;
        }
        let max_emitted_z = layer_paths
            .iter()
            .flat_map(|p| p.point_z_mm.iter().copied())
            .reduce(f64::max)
            .unwrap_or(band.max_region_z.min(band.z_band_hi_eff) + z_offset);
        let layer_idx = start_layer_idx + out.len();
        let (fan_percent, estimated_time_s) =
            apply_flow_and_cooling(layer_idx, &mut layer_paths, config);
        out.push(SlicedLayer {
            index: layer_idx,
            z_top_mm: max_emitted_z,
            height_mm: h_nom,
            slice_regions: regions_k.to_vec(),
            paths: layer_paths,
            fan_percent,
            estimated_time_s,
            object_id: None,
        });
    }

    Ok(out)
}

/// Compute transverse-slope Cavalieri bead width compensation so sloped conformal passes
/// maintain continuous lateral shoulder overlap without under-extrusion.
fn build_transverse_widths(
    pts: &[Point2],
    zs: &[f64],
    hs: &[f64],
    width_mm: f64,
    nominal_height_mm: f64,
    closed: bool,
) -> Vec<f64> {
    let n = pts.len();
    if n < 2 || zs.len() != n || hs.len() != n || nominal_height_mm <= 1e-4 {
        return Vec::new();
    }
    let mut ws = Vec::with_capacity(n);
    let mut min_w = f64::INFINITY;
    let mut max_w = 0.0_f64;
    for i in 0..n {
        let prev = if i > 0 {
            i - 1
        } else if closed {
            n - 1
        } else {
            0
        };
        let next = if i + 1 < n {
            i + 1
        } else if closed {
            0
        } else {
            n - 1
        };
        let (Some(&pa), Some(&pb), Some(&za), Some(&zb), Some(&hi)) = (
            pts.get(prev),
            pts.get(next),
            zs.get(prev),
            zs.get(next),
            hs.get(i),
        ) else {
            return Vec::new();
        };
        let ds_xy = pa.distance_mm(pb);
        let dz_abs = (zb - za).abs();
        let cos_alpha = if ds_xy > 1e-5 {
            ds_xy / ds_xy.hypot(dz_abs)
        } else {
            1.0
        };
        let cos_theta = (hi / nominal_height_mm).clamp(0.25, 1.0);
        let cos_beta = (cos_theta / cos_alpha.max(1e-4)).clamp(0.82, 1.0);
        let wi = width_mm / cos_beta;
        min_w = min_w.min(wi);
        max_w = max_w.max(wi);
        ws.push(wi);
    }
    if max_w - min_w > 0.005 {
        ws
    } else {
        Vec::new()
    }
}

/// Check toolhead envelope clearance against the intra-band conformal surface, optionally
/// including non-conformal cells, without treating uphill future-band conformal cells
/// (`z > z_surf_cap` and `slope <= max_slope_deg`) as untrimmed vertical cliffs.
#[allow(clippy::too_many_arguments)]
fn is_intra_band_surface_clear(
    sampler: &TopSurfaceHeightfield,
    x_mm: f64,
    y_mm: f64,
    vz_eff: f64,
    z_cap_mm: f64,
    z_offset_eff_mm: f64,
    max_slope_deg: f64,
    min_band_z_mm: f64,
    env: &ToolheadEnvelope,
    check_steep_non_conformal: bool,
) -> bool {
    const EPS: f64 = 0.02;
    if !x_mm.is_finite()
        || !y_mm.is_finite()
        || !vz_eff.is_finite()
        || !z_cap_mm.is_finite()
        || !z_offset_eff_mm.is_finite()
    {
        return false;
    }
    let (nx, ny) = sampler.grid_dims();
    let Some(aabb) = sampler.aabb() else {
        return true;
    };
    if nx == 0 || ny == 0 || z_cap_mm <= vz_eff + EPS {
        return true;
    }
    let cell_size = sampler.cell_size_mm().max(0.1);
    let half_cell = 0.5 * cell_size;
    let cell_margin = (0.07 * cell_size).clamp(0.02, 0.06);
    let padded_env = env.padded(cell_margin);
    let max_dz = (z_cap_mm - vz_eff).max(0.0);
    let (gx0, gx1, gy0, gy1) = if env.gantry_z_mm().is_finite() && max_dz > env.gantry_z_mm() + EPS
    {
        (0, nx - 1, 0, ny - 1)
    } else {
        let max_r = env.max_xy_reach_mm(max_dz) + half_cell;
        let gx0 = (((x_mm - max_r - aabb.min.x) / cell_size - 0.5).floor() as isize)
            .clamp(0, (nx - 1) as isize) as usize;
        let gx1 = (((x_mm + max_r - aabb.min.x) / cell_size - 0.5).ceil() as isize)
            .clamp(0, (nx - 1) as isize) as usize;
        let gy0 = (((y_mm - max_r - aabb.min.y) / cell_size - 0.5).floor() as isize)
            .clamp(0, (ny - 1) as isize) as usize;
        let gy1 = (((y_mm + max_r - aabb.min.y) / cell_size - 0.5).ceil() as isize)
            .clamp(0, (ny - 1) as isize) as usize;
        (gx0, gx1, gy0, gy1)
    };
    let z_surf_cap = z_cap_mm - z_offset_eff_mm.min(0.0);
    for gy in gy0..=gy1 {
        let cy = aabb.min.y + ((gy as f64) + 0.5) * cell_size;
        let dy = cy - y_mm;
        for gx in gx0..=gx1 {
            let cx = aabb.min.x + ((gx as f64) + 0.5) * cell_size;
            let Some(s) = sampler.sample_at(cx, cy) else {
                continue;
            };
            let is_non_conformal = s.slope_deg > max_slope_deg || s.z_mm < min_band_z_mm;
            if s.z_mm > z_surf_cap || is_non_conformal {
                if s.z_mm > z_surf_cap && s.slope_deg <= max_slope_deg {
                    // Qualifying uphill future-band conformal surface: its remaining planar bulk
                    // is already validated by `Z_env` and `PlanarObstructionGrid`.
                    continue;
                }
                if !check_steep_non_conformal {
                    continue;
                }
                let obs_z = if s.z_mm > z_surf_cap {
                    z_cap_mm
                } else {
                    s.z_mm.min(z_cap_mm)
                };
                let dz = obs_z - vz_eff;
                if dz > EPS {
                    let dx = cx - x_mm;
                    if padded_env.min_dz_over_box(
                        dx - half_cell,
                        dx + half_cell,
                        dy - half_cell,
                        dy + half_cell,
                    ) < dz
                    {
                        return false;
                    }
                }
                continue;
            }
            let obs_z = (s.z_mm + z_offset_eff_mm).min(z_cap_mm);
            let dz = obs_z - vz_eff;
            if dz <= EPS {
                continue;
            }
            let dx = cx - x_mm;
            let d_xy = dx.hypot(dy);
            if d_xy <= 0.25 {
                continue;
            }
            let min_dz = if d_xy <= 1.0 {
                env.min_dz_at(dx, dy)
            } else {
                padded_env.min_dz_over_box(
                    dx - half_cell,
                    dx + half_cell,
                    dy - half_cell,
                    dy + half_cell,
                )
            };
            if min_dz < dz {
                return false;
            }
        }
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn is_band_point_envelope_clear(
    sampler: &TopSurfaceHeightfield,
    analysis: &ConformalAnalysis,
    band: &AnalyzedBand,
    planar_obstructions: &PlanarObstructionGrid,
    toolhead_env: &ToolheadEnvelope,
    intra_band_env: &ToolheadEnvelope,
    x_mm: f64,
    y_mm: f64,
    vz_abs: f64,
    z_shift_mm: f64,
    z_offset_eff_mm: f64,
    safe_max_slope_deg: f64,
    min_band_z_mm: f64,
    planar_ceiling_eff_mm: f64,
) -> bool {
    if !planar_obstructions.is_clear_envelope(x_mm, y_mm, vz_abs, toolhead_env) {
        return false;
    }
    let vz_eff = vz_abs - z_shift_mm;
    if let Some(env_ceil) = analysis.local_z_env_bilinear(band, x_mm, y_mm)
        && vz_eff >= env_ceil + 0.03
    {
        return is_intra_band_surface_clear(
            sampler,
            x_mm,
            y_mm,
            vz_eff,
            (band.max_region_z + 0.05).min(planar_ceiling_eff_mm),
            z_offset_eff_mm,
            safe_max_slope_deg,
            min_band_z_mm,
            intra_band_env,
            false,
        );
    }
    is_intra_band_surface_clear(
        sampler,
        x_mm,
        y_mm,
        vz_eff,
        planar_ceiling_eff_mm,
        z_offset_eff_mm,
        safe_max_slope_deg,
        min_band_z_mm,
        toolhead_env,
        true,
    )
}

fn apply_handoff_height_taper(
    pts: &[Point2],
    hs: &mut [f64],
    taper_start: bool,
    taper_end: bool,
    taper_len_mm: f64,
) {
    if (!taper_start && !taper_end) || pts.len() < 2 || hs.len() != pts.len() || taper_len_mm <= 0.0
    {
        return;
    }
    let total_len = polyline_length_mm(pts, false);
    if total_len < 1.5 {
        return;
    }
    let mut dists = Vec::with_capacity(pts.len());
    let mut acc = 0.0_f64;
    dists.push(0.0);
    for w in pts.windows(2) {
        if let (Some(&a), Some(&b)) = (w.first(), w.get(1)) {
            acc += a.distance_mm(b);
        }
        dists.push(acc);
    }
    for (i, h_slot) in hs.iter_mut().enumerate() {
        let d_start = dists.get(i).copied().unwrap_or(total_len);
        let d_end = (total_len - d_start).max(0.0);
        let mut scale = 1.0_f64;
        if taper_start && d_start < taper_len_mm {
            scale = scale.min(0.72 + 0.28 * (d_start / taper_len_mm).clamp(0.0, 1.0));
        }
        if taper_end && d_end < taper_len_mm {
            scale = scale.min(0.72 + 0.28 * (d_end / taper_len_mm).clamp(0.0, 1.0));
        }
        if scale < 1.0 {
            *h_slot = (*h_slot * scale).max(0.02);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_non_planar_paths(
    sampler: &TopSurfaceHeightfield,
    analysis: &ConformalAnalysis,
    band: &AnalyzedBand,
    planar_obstructions: &PlanarObstructionGrid,
    toolhead_env: &ToolheadEnvelope,
    config: &PrintConfig,
    points: &[Point2],
    closed: bool,
    chord_mm: f64,
    z_offset_mm: f64,
    z_offset_eff_mm: f64,
    z_shift_mm: f64,
    min_band_z_mm: f64,
    planar_ceiling_eff_mm: f64,
    z_cap_surf_eff_mm: f64,
    nominal_height_mm: f64,
    width_mm: f64,
    speed_mm_s: f64,
    object_id: Option<u64>,
    allow_short_seam_frags: bool,
    handoff_taper: (bool, bool),
    allow_below_prev_hi: bool,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if points.len() < 2 || (closed && points.len() < 3) {
        return Ok(Vec::new());
    }

    let sub_pts = subdivide_polyline(points, closed, chord_mm)?;
    if sub_pts.len() < 2 || (closed && sub_pts.len() < 3) {
        return Ok(Vec::new());
    }

    let safe_max_slope_deg = config
        .non_planar
        .max_slope_deg
        .min((toolhead_env.cone_deg() - 0.25).max(0.5))
        .clamp(0.5, 89.5);
    let max_tan_slope = safe_max_slope_deg.to_radians().tan();
    let min_frag_len_mm = if allow_short_seam_frags {
        (0.35 * width_mm).clamp(0.14, 0.22)
    } else {
        (1.5 * width_mm).max(0.60)
    };
    let taper_len_mm = chord_mm.clamp(0.45, 0.75);
    let intra_band_env = toolhead_env.with_tip_radius(0.0);

    let point_is_envelope_clear = |x: f64, y: f64, vz_abs: f64| -> bool {
        is_band_point_envelope_clear(
            sampler,
            analysis,
            band,
            planar_obstructions,
            toolhead_env,
            &intra_band_env,
            x,
            y,
            vz_abs,
            z_shift_mm,
            z_offset_eff_mm,
            safe_max_slope_deg,
            min_band_z_mm,
            planar_ceiling_eff_mm,
        )
    };

    let eval_vertex = |pt: Point2| -> Option<(Point2, f64, f64)> {
        let (xmm, ymm) = pt.to_mm();
        let sample = sample_surface_with_fallback(sampler, xmm, ymm)?;
        if sample.z_mm > z_cap_surf_eff_mm + 0.30 || sample.slope_deg > safe_max_slope_deg {
            return None;
        }
        let eff_z = sample.z_mm.min(z_cap_surf_eff_mm);
        let mut vz = eff_z + z_offset_mm;
        if !allow_below_prev_hi && let Some(prev_hi) = band.prev_band_hi_eff {
            vz = vz.max(prev_hi + z_offset_mm - 0.005);
        }
        if !point_is_envelope_clear(xmm, ymm, vz) {
            return None;
        }
        let cos_slope = sample.normal[2].clamp(0.25, 1.0);
        let local_h = (nominal_height_mm * cos_slope).max(0.02);
        Some((pt, vz, local_h))
    };

    let mut valid_verts: Vec<Option<(Point2, f64, f64)>> = Vec::with_capacity(sub_pts.len());
    let mut all_clear = true;
    for &pt in &sub_pts {
        if let Some(v) = eval_vertex(pt) {
            valid_verts.push(Some(v));
        } else {
            all_clear = false;
            valid_verts.push(None);
        }
    }

    let segment_is_clear = |a: (Point2, f64, f64), b: (Point2, f64, f64)| -> bool {
        let (ax, ay) = a.0.to_mm();
        let (bx, by) = b.0.to_mm();
        let len_xy = (bx - ax).hypot(by - ay);
        if len_xy > 1e-6 && (b.1 - a.1).abs() / len_xy > max_tan_slope {
            return false;
        }
        let steps = ((len_xy / 0.25).ceil() as usize).clamp(1, 32);
        for s in 1..steps {
            let t = (s as f64) / (steps as f64);
            let mx = ax + t * (bx - ax);
            let my = ay + t * (by - ay);
            let mz = a.1 + t * (b.1 - a.1);
            if !point_is_envelope_clear(mx, my, mz) {
                return false;
            }
        }
        true
    };

    let bisect_valid_toward_invalid = |ok_v: (Point2, f64, f64),
                                       bad_pt: Point2,
                                       is_leading: bool|
     -> Option<(Point2, f64, f64)> {
        let (ox, oy) = ok_v.0.to_mm();
        let (bx, by) = bad_pt.to_mm();
        if (bx - ox).hypot(by - oy) < 0.04 {
            return None;
        }
        if sample_surface_with_fallback(sampler, bx, by)
            .is_none_or(|s| s.slope_deg > safe_max_slope_deg)
        {
            return None;
        }
        let mut lo = 0.0_f64;
        let mut hi = 1.0_f64;
        let mut best: Option<(Point2, f64, f64)> = None;
        for _ in 0..4 {
            let mid = 0.5 * (lo + hi);
            let cx = ox + mid * (bx - ox);
            let cy = oy + mid * (by - oy);
            let Ok(cand_pt) = Point2::from_mm(cx, cy) else {
                hi = mid;
                continue;
            };
            if sample_surface_with_fallback(sampler, cx, cy)
                .is_some_and(|s| s.slope_deg <= safe_max_slope_deg - 0.5)
                && let Some(cv) = eval_vertex(cand_pt)
                && if is_leading {
                    segment_is_clear(cv, ok_v)
                } else {
                    segment_is_clear(ok_v, cv)
                }
            {
                best = Some(cv);
                lo = mid;
            } else {
                hi = mid;
            }
        }
        best.filter(|cv| cv.0.distance_mm(ok_v.0) >= 0.05)
    };

    if all_clear {
        let mut all_segs_clear = true;
        for w in valid_verts.windows(2) {
            if let (Some(Some(a)), Some(Some(b))) = (w.first().copied(), w.get(1).copied())
                && !segment_is_clear(a, b)
            {
                all_segs_clear = false;
                break;
            }
        }
        if all_segs_clear
            && closed
            && let (Some(Some(last)), Some(Some(first))) =
                (valid_verts.last().copied(), valid_verts.first().copied())
            && !segment_is_clear(last, first)
        {
            all_segs_clear = false;
        }
        if all_segs_clear {
            let mut pts = Vec::with_capacity(valid_verts.len());
            let mut zs = Vec::with_capacity(valid_verts.len());
            let mut hs = Vec::with_capacity(valid_verts.len());
            for (pt, vz, local_h) in valid_verts.into_iter().flatten() {
                pts.push(pt);
                zs.push(vz);
                hs.push(local_h);
            }
            let total_len = polyline_length_mm(&pts, closed);
            if total_len < min_frag_len_mm {
                return Ok(Vec::new());
            }
            let point_widths_mm =
                build_transverse_widths(&pts, &zs, &hs, width_mm, nominal_height_mm, closed);
            if !closed {
                apply_handoff_height_taper(
                    &pts,
                    &mut hs,
                    handoff_taper.0,
                    handoff_taper.1,
                    taper_len_mm,
                );
            }
            return Ok(vec![ExtrusionPath {
                role: ExtrusionRole::TopSurface,
                width_mm,
                point_widths_mm,
                height_mm: nominal_height_mm,
                speed_mm_s,
                flow_ratio: 1.0,
                points: pts,
                closed,
                object_id,
                fan_percent: None,
                point_z_mm: zs,
                point_heights_mm: hs,
                z_top_mm_override: None,
            }]);
        }
    }

    // Split around any obstructed vertices or segments so we never emit a colliding move.
    struct ClearRun {
        at_start: bool,
        at_end: bool,
        verts: Vec<(Point2, f64, f64)>,
    }
    let mut runs: Vec<ClearRun> = Vec::new();
    let mut cur: Vec<(Point2, f64, f64)> = Vec::new();
    let mut cur_at_start = false;
    let last_pt_idx = sub_pts.len().saturating_sub(1);
    for i in 0..sub_pts.len() {
        if let Some(v) = valid_verts.get(i).copied().flatten() {
            if cur.is_empty() {
                cur_at_start = i == 0;
                if i > 0
                    && valid_verts.get(i - 1).copied().flatten().is_none()
                    && let Some(&bad_prev) = sub_pts.get(i - 1)
                    && let Some(lead_v) = bisect_valid_toward_invalid(v, bad_prev, true)
                {
                    cur.push(lead_v);
                }
            } else if let Some(&prev) = cur.last()
                && !segment_is_clear(prev, v)
            {
                if cur.len() >= 2 {
                    runs.push(ClearRun {
                        at_start: cur_at_start,
                        at_end: false,
                        verts: std::mem::take(&mut cur),
                    });
                } else {
                    cur.clear();
                }
                cur_at_start = false;
            }
            cur.push(v);
        } else {
            if let (Some(&last_ok), Some(&bad_pt)) = (cur.last(), sub_pts.get(i))
                && let Some(trail_v) = bisect_valid_toward_invalid(last_ok, bad_pt, false)
            {
                cur.push(trail_v);
            }
            if cur.len() >= 2 {
                runs.push(ClearRun {
                    at_start: cur_at_start,
                    at_end: false,
                    verts: std::mem::take(&mut cur),
                });
            } else {
                cur.clear();
            }
            cur_at_start = false;
        }
    }
    if cur.len() >= 2 {
        runs.push(ClearRun {
            at_start: cur_at_start,
            at_end: valid_verts.get(last_pt_idx).is_some_and(Option::is_some),
            verts: cur,
        });
    }
    if closed
        && runs.len() >= 2
        && let (Some(first), Some(last)) = (runs.first(), runs.last())
        && let (Some(&fp), Some(&lp)) = (first.verts.first(), last.verts.last())
        && fp.0.distance_mm(lp.0) <= chord_mm + 0.05
        && segment_is_clear(lp, fp)
    {
        let first_run = runs.remove(0);
        if let Some(last_run) = runs.last_mut() {
            last_run.at_end = false;
            last_run.verts.extend(first_run.verts);
        }
    }

    let mut out = Vec::with_capacity(runs.len());
    for ClearRun {
        at_start,
        at_end,
        verts: run,
    } in runs
    {
        if run.len() < 2 {
            continue;
        }
        let mut pts = Vec::with_capacity(run.len());
        let mut zs = Vec::with_capacity(run.len());
        let mut hs = Vec::with_capacity(run.len());
        for (pt, vz, local_h) in run {
            pts.push(pt);
            zs.push(vz);
            hs.push(local_h);
        }
        if polyline_length_mm(&pts, false) < min_frag_len_mm {
            continue;
        }
        let point_widths_mm =
            build_transverse_widths(&pts, &zs, &hs, width_mm, nominal_height_mm, false);
        if !closed {
            apply_handoff_height_taper(
                &pts,
                &mut hs,
                handoff_taper.0 && at_start,
                handoff_taper.1 && at_end,
                taper_len_mm,
            );
        }
        out.push(ExtrusionPath {
            role: ExtrusionRole::TopSurface,
            width_mm,
            point_widths_mm,
            height_mm: nominal_height_mm,
            speed_mm_s,
            flow_ratio: 1.0,
            points: pts,
            closed: false,
            object_id,
            fan_percent: None,
            point_z_mm: zs,
            point_heights_mm: hs,
            z_top_mm_override: None,
        });
    }
    Ok(out)
}

pub(crate) fn polyline_length_mm(pts: &[Point2], closed: bool) -> f64 {
    let n = pts.len();
    if n < 2 {
        return 0.0;
    }
    let edges = if closed { n } else { n - 1 };
    let mut len = 0.0_f64;
    for i in 0..edges {
        if let (Some(&a), Some(&b)) = (pts.get(i), pts.get((i + 1) % n)) {
            len += a.distance_mm(b);
        }
    }
    len
}

fn subdivide_polyline(
    points: &[Point2],
    closed: bool,
    max_chord_mm: f64,
) -> Result<Vec<Point2>, SliceError> {
    let n = points.len();
    if n < 2 {
        return Ok(Vec::new());
    }
    let step = max_chord_mm.max(0.05);
    let mut out = Vec::with_capacity(n * 2);
    let edge_count = if closed { n } else { n - 1 };

    for i in 0..edge_count {
        let (Some(&a), Some(&b)) = (points.get(i), points.get((i + 1) % n)) else {
            continue;
        };
        if i == 0 {
            out.push(a);
        }
        let dist = a.distance_mm(b);
        let (ax, ay) = a.to_mm();
        let (bx, by) = b.to_mm();
        let segs = if dist > step {
            (dist / step).ceil() as usize
        } else {
            1
        };
        for s in 1..segs {
            let t = (s as f64) / (segs as f64);
            out.push(Point2::from_mm(ax + t * (bx - ax), ay + t * (by - ay))?);
        }
        if !(closed && i + 1 == edge_count) {
            out.push(b);
        }
    }
    Ok(out)
}

fn sample_surface_with_fallback(
    sampler: &TopSurfaceHeightfield,
    x_mm: f64,
    y_mm: f64,
) -> Option<TopSurfaceSample> {
    if let Some(s) = sampler.sample_at(x_mm, y_mm) {
        return Some(s);
    }
    for radius in [0.05, 0.2, 0.5] {
        for k in 0..8 {
            let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
            if let Some(s) = sampler.sample_at(x_mm + radius * ang.cos(), y_mm + radius * ang.sin())
            {
                return Some(s);
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{PlateSliceObject, slice_plate_objects, slice_single_mesh};
    use layercraft_clip::difference;
    use layercraft_config::PrintSequence;
    use layercraft_geom::{Point3, Triangle};
    use layercraft_mesh::{SampleShape, build_sample_shape, prepare_for_plate};

    #[test]
    fn wave_crest_tile_conformal_slicing_emits_smooth_3d_top_surface_and_trims_bulk() {
        let mesh = build_sample_shape(SampleShape::WaveCrestTile).unwrap();

        let mut cfg_off = PrintConfig::default();
        cfg_off.non_planar.enabled = false;
        let baseline = slice_single_mesh(&mesh, &cfg_off).unwrap();

        let mut cfg_mode_off = PrintConfig::default();
        cfg_mode_off.non_planar.enabled = true;
        cfg_mode_off.non_planar.mode = NonPlanarMode::Off;
        let mode_off_plate = slice_single_mesh(&mesh, &cfg_mode_off).unwrap();
        assert_eq!(baseline, mode_off_plate);

        let mut cfg_on = PrintConfig::default();
        cfg_on.non_planar.enabled = true;
        cfg_on.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg_on.non_planar.conformal_layers = 2;
        cfg_on.non_planar.chord_length_mm = 0.6;
        let conformal_plate = slice_single_mesh(&mesh, &cfg_on).unwrap();

        let mut non_planar_paths = Vec::new();
        for layer in &conformal_plate.layers {
            for path in &layer.paths {
                if path.has_non_planar_z() {
                    non_planar_paths.push((layer.index, path));
                }
            }
        }
        assert!(
            !non_planar_paths.is_empty(),
            "expected conformal non-planar TopSurface paths on WaveCrestTile"
        );

        let n_layers = conformal_plate.layers.len();
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for (layer_idx, path) in &non_planar_paths {
            assert_eq!(path.role, ExtrusionRole::TopSurface);
            // Must appear in trailing layers after planar bulk.
            assert!(*layer_idx >= n_layers - 2);
            assert_eq!(path.point_z_mm.len(), path.points.len());
            assert_eq!(path.point_heights_mm.len(), path.points.len());

            for i in 0..path.points.len() {
                let z = path.vertex_z_mm(i, 0.0);
                let h = path.vertex_height_mm(i);
                assert!(z.is_finite() && (5.5..=8.5).contains(&z), "z={z}");
                assert!(h.is_finite() && (0.05..=0.25).contains(&h), "h={h}");
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }

            // Check chord length <= configured chord_length_mm (with small float tolerance).
            let edge_count = if path.closed {
                path.points.len()
            } else {
                path.points.len().saturating_sub(1)
            };
            for i in 0..edge_count {
                let a = path.points[i];
                let b = path.points[(i + 1) % path.points.len()];
                let d2d = a.distance_mm(b);
                assert!(
                    d2d <= cfg_on.non_planar.chord_length_mm + 1e-4,
                    "chord length {d2d} exceeded limit"
                );
                let seg_h = path.segment_height_mm(i, (i + 1) % path.points.len());
                assert!(seg_h.is_finite() && seg_h > 0.0);
            }
        }

        assert!(
            max_z > 8.15 && min_z < 6.45,
            "expected conformal wave spanning crest to trough/rim, got [{min_z}, {max_z}]"
        );

        // Planar bulk above Z = 8.05 mm at the crest is trimmed into the conformal shell zone.
        let planar_peak_paths: usize = conformal_plate
            .layers
            .iter()
            .filter(|l| l.z_top_mm > 8.05 && l.paths.iter().all(|p| !p.has_non_planar_z()))
            .map(|l| l.paths.len())
            .sum();
        assert_eq!(planar_peak_paths, 0);

        // Regression check: no untrimmed planar path stands taller inside the nozzle
        // clearance cone above any conformal vertex on WaveCrestTile.
        let mut untrimmed_planar_pts: Vec<(f64, f64, f64)> = Vec::new();
        for layer in &conformal_plate.layers {
            for path in &layer.paths {
                if path.has_non_planar_z() || !is_part_extrusion_role(path.role) {
                    continue;
                }
                let n = path.points.len();
                let edges = if path.closed { n } else { n.saturating_sub(1) };
                for i in 0..edges {
                    let a = path.points[i];
                    let b = path.points[(i + 1) % n];
                    let steps = (a.distance_mm(b) / 0.25).ceil().max(1.0) as usize;
                    let (ax, ay) = a.to_mm();
                    let (bx, by) = b.to_mm();
                    for s in 0..=steps {
                        let t = (s as f64) / (steps as f64);
                        untrimmed_planar_pts.push((
                            ax + t * (bx - ax),
                            ay + t * (by - ay),
                            layer.z_top_mm,
                        ));
                    }
                }
            }
        }
        let tan_clear = cfg_on.non_planar.nozzle_clearance_deg.to_radians().tan();
        for (_, path) in &non_planar_paths {
            for i in 0..path.points.len() {
                let (vx, vy) = path.points[i].to_mm();
                let vz = path.vertex_z_mm(i, 0.0);
                for &(px, py, pz) in &untrimmed_planar_pts {
                    let dz = pz - vz;
                    if dz <= 0.02 {
                        continue;
                    }
                    let r = (px - vx).hypot(py - vy);
                    let r_cone = dz / tan_clear;
                    assert!(
                        r >= r_cone - 1e-4,
                        "conformal vertex ({vx:.2}, {vy:.2}, {vz:.3}) collided with planar point ({px:.2}, {py:.2}, {pz:.3}): r={r:.3} < r_cone={r_cone:.3}"
                    );
                }
            }
        }
    }

    #[test]
    fn flat_roof_and_stepped_block_collision_rejection_stay_planar() {
        let mut cfg = PrintConfig::default();
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;

        let cube = build_sample_shape(SampleShape::Cube20).unwrap();
        let cube_on = slice_single_mesh(&cube, &cfg).unwrap();
        cfg.non_planar.enabled = false;
        let cube_off = slice_single_mesh(&cube, &cfg).unwrap();
        assert_eq!(cube_on, cube_off);

        cfg.non_planar.enabled = true;
        let stepped = build_sample_shape(SampleShape::SteppedBlock).unwrap();
        let stepped_on = slice_single_mesh(&stepped, &cfg).unwrap();
        assert!(
            stepped_on
                .layers
                .iter()
                .all(|l| l.paths.iter().all(|p| !p.has_non_planar_z())),
            "SteppedBlock must stay planar"
        );

        // Tall wall next to a gentle sloped valley: shadowed valley must be rejected.
        let mut valley_tris = Vec::new();
        let push_box = |tris: &mut Vec<Triangle>, x0: f64, x1: f64, y0: f64, y1: f64, z1: f64| {
            let b = build_sample_shape(SampleShape::Cube20).unwrap();
            let sx = (x1 - x0) / 20.0;
            let sy = (y1 - y0) / 20.0;
            let sz = z1 / 20.0;
            for t in b.triangles {
                let map = |p: Point3| Point3::new(x0 + p.x * sx, y0 + p.y * sy, p.z * sz);
                tris.push(Triangle::new(map(t.a), map(t.b), map(t.c)));
            }
        };
        // Tall tower from x=[0..8], y=[0..20], z=[0..18]
        push_box(&mut valley_tris, 0.0, 8.0, 0.0, 20.0, 18.0);
        // Gentle sloped wedge beside tower: x=[8..16], y=[0..20], z rises from 4.0 to 5.2 (~8.5 deg)
        // Completely shadowed by the 18 mm tall wall at x=8 (< 20 deg nozzle cone).
        let p = Point3::new;
        let quads = [
            (
                p(8.0, 0.0, 0.0),
                p(8.0, 20.0, 0.0),
                p(16.0, 20.0, 0.0),
                p(16.0, 0.0, 0.0),
            ),
            (
                p(8.0, 0.0, 4.0),
                p(16.0, 0.0, 5.2),
                p(16.0, 20.0, 5.2),
                p(8.0, 20.0, 4.0),
            ),
            (
                p(8.0, 0.0, 0.0),
                p(16.0, 0.0, 0.0),
                p(16.0, 0.0, 5.2),
                p(8.0, 0.0, 4.0),
            ),
            (
                p(8.0, 20.0, 0.0),
                p(8.0, 20.0, 4.0),
                p(16.0, 20.0, 5.2),
                p(16.0, 20.0, 0.0),
            ),
            (
                p(8.0, 0.0, 0.0),
                p(8.0, 0.0, 4.0),
                p(8.0, 20.0, 4.0),
                p(8.0, 20.0, 0.0),
            ),
            (
                p(16.0, 0.0, 0.0),
                p(16.0, 20.0, 0.0),
                p(16.0, 20.0, 5.2),
                p(16.0, 0.0, 5.2),
            ),
        ];
        for (a, b, c, d) in quads {
            valley_tris.push(Triangle::new(a, b, c));
            valley_tris.push(Triangle::new(a, c, d));
        }
        let valley_mesh = TriangleMesh::new(valley_tris).unwrap();
        let valley_plate = slice_single_mesh(&valley_mesh, &cfg).unwrap();
        assert!(
            valley_plate
                .layers
                .iter()
                .all(|l| l.paths.iter().all(|p| !p.has_non_planar_z())),
            "shadowed sloped valley next to tall wall must remain planar"
        );
    }

    #[test]
    fn plate_objects_preserve_object_id_on_conformal_paths() {
        let mut cfg = PrintConfig::default();
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;

        let wave = prepare_for_plate(
            &build_sample_shape(SampleShape::WaveCrestTile).unwrap(),
            250.0,
            210.0,
        )
        .unwrap();
        let mut cube = build_sample_shape(SampleShape::Cube20).unwrap();
        for t in &mut cube.triangles {
            t.a.x += 20.0;
            t.b.x += 20.0;
            t.c.x += 20.0;
            t.a.y += 20.0;
            t.b.y += 20.0;
            t.c.y += 20.0;
        }

        for seq in [PrintSequence::ByLayer, PrintSequence::ByObject] {
            cfg.process.print_sequence = seq;
            let objs = [
                PlateSliceObject {
                    id: 42,
                    name: "wave",
                    prepared_mesh: &wave,
                    overrides: &Default::default(),
                },
                PlateSliceObject {
                    id: 99,
                    name: "cube",
                    prepared_mesh: &cube,
                    overrides: &Default::default(),
                },
            ];
            let plate = slice_plate_objects(&objs, &cfg, &[]).unwrap();
            let conf_paths: Vec<&ExtrusionPath> = plate
                .layers
                .iter()
                .flat_map(|l| l.paths.iter())
                .filter(|p| p.has_non_planar_z())
                .collect();
            assert!(!conf_paths.is_empty());
            assert!(conf_paths.iter().all(|p| p.object_id == Some(42)));
        }
    }

    #[test]
    fn hostile_non_planar_params_never_panic() {
        let mesh = build_sample_shape(SampleShape::WaveCrestTile).unwrap();
        let mut layers = Vec::new();
        let mut bad = PrintConfig::default();
        bad.non_planar.enabled = true;
        bad.non_planar.conformal_layers = 0;
        bad.non_planar.max_slope_deg = f64::NAN;
        bad.non_planar.chord_length_mm = -1.0;
        bad.non_planar.min_region_area_mm2 = f64::INFINITY;
        assert!(
            apply_conformal_top_to_object_layers(&mesh, &mut layers, &bad, None, 0.0, true)
                .unwrap()
                .is_empty()
        );

        let empty = TriangleMesh::default();
        let mut ok_cfg = PrintConfig::default();
        ok_cfg.non_planar.enabled = true;
        assert!(
            apply_conformal_top_to_object_layers(&empty, &mut layers, &ok_cfg, None, 0.0, true)
                .unwrap()
                .is_empty()
        );
    }

    fn build_tall_terrain_test_mesh() -> TriangleMesh {
        let nx = 64usize;
        let ny = 64usize;
        let w = 80.0_f64;
        let d = 80.0_f64;
        let height_at = |x: f64, y: f64| -> f64 {
            let z_roll = 8.8
                + 1.9 * (std::f64::consts::TAU * x / 72.0).sin()
                + 1.5 * (std::f64::consts::TAU * y / 72.0).cos()
                + 0.5 * (std::f64::consts::TAU * (x - y) / 96.0).sin();
            let r_peak = (x - 20.0).hypot(y - 60.0);
            let peak_r = 19.5_f64;
            let bump = if r_peak < peak_r {
                let c = (0.5 * std::f64::consts::PI * r_peak / peak_r).cos();
                8.829 * c * c
            } else {
                0.0
            };
            z_roll + bump
        };

        let mut tris = Vec::with_capacity(nx * ny * 2 + 2 * (nx + ny) * 4);
        let grid_pt = |ix: usize, iy: usize| -> Point3 {
            let x = w * (ix as f64) / (nx as f64);
            let y = d * (iy as f64) / (ny as f64);
            Point3::new(x, y, height_at(x, y))
        };
        let bot_pt = |ix: usize, iy: usize| -> Point3 {
            let x = w * (ix as f64) / (nx as f64);
            let y = d * (iy as f64) / (ny as f64);
            Point3::new(x, y, 0.0)
        };

        // Top terrain surface (CCW looking from +Z).
        for iy in 0..ny {
            for ix in 0..nx {
                let p00 = grid_pt(ix, iy);
                let p10 = grid_pt(ix + 1, iy);
                let p11 = grid_pt(ix + 1, iy + 1);
                let p01 = grid_pt(ix, iy + 1);
                tris.push(Triangle::new(p00, p10, p11));
                tris.push(Triangle::new(p00, p11, p01));
            }
        }

        // Side walls.
        for ix in 0..nx {
            let b0 = bot_pt(ix, 0);
            let b1 = bot_pt(ix + 1, 0);
            let t1 = grid_pt(ix + 1, 0);
            let t0 = grid_pt(ix, 0);
            tris.push(Triangle::new(b0, b1, t1));
            tris.push(Triangle::new(b0, t1, t0));

            let b0 = bot_pt(ix + 1, ny);
            let b1 = bot_pt(ix, ny);
            let t1 = grid_pt(ix, ny);
            let t0 = grid_pt(ix + 1, ny);
            tris.push(Triangle::new(b0, b1, t1));
            tris.push(Triangle::new(b0, t1, t0));
        }
        for iy in 0..ny {
            let b0 = bot_pt(nx, iy);
            let b1 = bot_pt(nx, iy + 1);
            let t1 = grid_pt(nx, iy + 1);
            let t0 = grid_pt(nx, iy);
            tris.push(Triangle::new(b0, b1, t1));
            tris.push(Triangle::new(b0, t1, t0));

            let b0 = bot_pt(0, iy + 1);
            let b1 = bot_pt(0, iy);
            let t1 = grid_pt(0, iy);
            let t0 = grid_pt(0, iy + 1);
            tris.push(Triangle::new(b0, b1, t1));
            tris.push(Triangle::new(b0, t1, t0));
        }

        // Bottom fan from center (CW from +Z = normal -Z).
        let bc = Point3::new(0.5 * w, 0.5 * d, 0.0);
        for ix in 0..nx {
            tris.push(Triangle::new(bc, bot_pt(ix + 1, 0), bot_pt(ix, 0)));
            tris.push(Triangle::new(bc, bot_pt(ix, ny), bot_pt(ix + 1, ny)));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(bc, bot_pt(nx, iy + 1), bot_pt(nx, iy)));
            tris.push(Triangle::new(bc, bot_pt(0, iy), bot_pt(0, iy + 1)));
        }

        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn grid_mask_to_expolygons_traces_holes_and_pinch_vertices_accurately() {
        // 5x5 ring with a 1x1 hole at (2,2) and a detached diagonal 1x1 cell at (4,4) pinching?
        // Actually test: 4x4 ring with 1x1 hole at (1,1), plus diagonal touching cell at (4,4).
        let nx = 5;
        let ny = 5;
        let mut mask = vec![false; nx * ny];
        for y in 0..4 {
            for x in 0..4 {
                if !((1..=2).contains(&x) && (1..=2).contains(&y)) {
                    mask[y * nx + x] = true;
                }
            }
        }
        // Diagonal pinch cell at (4,4) touching (3,3) corner.
        mask[4 * nx + 4] = true;

        let exs = grid_mask_to_expolygons(&mask, nx, ny, 0.0, 0.0, 1.0).unwrap();
        assert_eq!(
            exs.len(),
            2,
            "expected 2 outer polygons: ring + diagonal cell"
        );
        let total_area: f64 = exs.iter().map(|e| e.area_mm2()).sum();
        assert!((total_area - 13.0).abs() < 1e-6, "area={total_area}");
        let ring = exs.iter().find(|e| e.outer.area_mm2() > 5.0).unwrap();
        assert_eq!(ring.holes.len(), 1);
        assert!((ring.holes[0].area_mm2() - 4.0).abs() < 1e-6);
    }

    #[test]
    fn tall_terrain_produces_interleaved_z_bands_across_valleys_and_hills() {
        let terrain = build_tall_terrain_test_mesh();
        assert!(terrain.triangles.len() >= 8000);
        let bb = terrain.aabb().unwrap();
        assert!((bb.max.x - bb.min.x - 80.0).abs() < 1e-6);
        assert!((bb.max.y - bb.min.y - 80.0).abs() < 1e-6);
        assert!((bb.max.z - bb.min.z - 20.0).abs() < 0.25);

        let mut cfg = PrintConfig::default();
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.max_slope_deg = 15.0;
        cfg.non_planar.nozzle_clearance_deg = 20.0;
        cfg.non_planar.nozzle_tip_clearance_mm = 2.5;
        cfg.non_planar.chord_length_mm = 0.6;

        let t0 = std::time::Instant::now();
        let plate = slice_single_mesh(&terrain, &cfg).unwrap();
        let slice_ms = t0.elapsed().as_secs_f64() * 1000.0;

        // Count contiguous groups of non-planar layers (interleaved bands) and verify ordering.
        let mut band_count = 0usize;
        let mut in_band = false;
        let mut saw_planar_after_band = false;
        let mut np_paths = 0usize;
        let mut min_np_z = f64::INFINITY;
        let mut max_np_z = f64::NEG_INFINITY;
        let mut max_planar_before = 0.0_f64;

        for (i, layer) in plate.layers.iter().enumerate() {
            assert_eq!(layer.index, i);
            let is_np = layer.paths.iter().any(|p| p.has_non_planar_z());
            let has_later_planar = plate
                .layers
                .iter()
                .skip(i + 1)
                .any(|later| later.paths.iter().all(|p| !p.has_non_planar_z()));
            if is_np {
                if !in_band {
                    band_count += 1;
                    in_band = true;
                }
                for p in &layer.paths {
                    if p.has_non_planar_z() {
                        np_paths += 1;
                        for idx in 0..p.points.len() {
                            let z = p.vertex_z_mm(idx, 0.0);
                            min_np_z = min_np_z.min(z);
                            max_np_z = max_np_z.max(z);
                            if has_later_planar {
                                assert!(
                                    z <= max_planar_before + 1e-4,
                                    "interleaved conformal vertex z={z:.3} exceeded preceding planar ceiling {max_planar_before:.3}"
                                );
                            }
                        }
                    }
                }
            } else {
                if in_band {
                    saw_planar_after_band = true;
                    in_band = false;
                }
                max_planar_before = max_planar_before.max(layer.z_top_mm);
            }
        }

        assert!(
            band_count >= 3,
            "expected >= 3 interleaved conformal bands on tall terrain, got {band_count}"
        );
        assert!(
            saw_planar_after_band,
            "expected planar layers interleaved after conformal bands"
        );
        assert!(
            np_paths > 100,
            "expected rich conformal paths, got {np_paths}"
        );
        assert!(
            max_np_z - min_np_z > 5.0,
            "expected conformal coverage across valleys and hills, got [{min_np_z:.2}, {max_np_z:.2}]"
        );
        println!(
            "TallTerrain(slice): tris={}, bands={}, layers={}, np_paths={}, np_z=[{min_np_z:.2}, {max_np_z:.2}], slice_time={slice_ms:.1}ms",
            terrain.triangles.len(),
            band_count,
            plate.layers.len(),
            np_paths,
        );
    }

    fn append_box_tris(tris: &mut Vec<Triangle>, x0: f64, x1: f64, y0: f64, y1: f64, z1: f64) {
        let b = build_sample_shape(SampleShape::Cube20).unwrap();
        let sx = (x1 - x0) / 20.0;
        let sy = (y1 - y0) / 20.0;
        let sz = z1 / 20.0;
        for t in b.triangles {
            let map = |p: Point3| Point3::new(x0 + p.x * sx, y0 + p.y * sy, p.z * sz);
            tris.push(Triangle::new(map(t.a), map(t.b), map(t.c)));
        }
    }

    fn append_sloped_apron_tris(
        tris: &mut Vec<Triangle>,
        x0: f64,
        x1: f64,
        y0: f64,
        y1: f64,
        z_fn: impl Fn(f64, f64) -> f64,
    ) {
        append_sloped_apron_tris_grid(tris, x0, x1, y0, y1, 24, 24, z_fn);
    }

    #[allow(clippy::too_many_arguments)]
    fn append_sloped_apron_tris_grid(
        tris: &mut Vec<Triangle>,
        x0: f64,
        x1: f64,
        y0: f64,
        y1: f64,
        nx: usize,
        ny: usize,
        z_fn: impl Fn(f64, f64) -> f64,
    ) {
        let top_pt = |ix: usize, iy: usize| -> Point3 {
            let x = x0 + (x1 - x0) * (ix as f64) / (nx as f64);
            let y = y0 + (y1 - y0) * (iy as f64) / (ny as f64);
            Point3::new(x, y, z_fn(x, y))
        };
        let bot_pt = |ix: usize, iy: usize| -> Point3 {
            let x = x0 + (x1 - x0) * (ix as f64) / (nx as f64);
            let y = y0 + (y1 - y0) * (iy as f64) / (ny as f64);
            Point3::new(x, y, 0.0)
        };
        for iy in 0..ny {
            for ix in 0..nx {
                let p00 = top_pt(ix, iy);
                let p10 = top_pt(ix + 1, iy);
                let p11 = top_pt(ix + 1, iy + 1);
                let p01 = top_pt(ix, iy + 1);
                tris.push(Triangle::new(p00, p10, p11));
                tris.push(Triangle::new(p00, p11, p01));
            }
        }
        for ix in 0..nx {
            tris.push(Triangle::new(
                bot_pt(ix, 0),
                bot_pt(ix + 1, 0),
                top_pt(ix + 1, 0),
            ));
            tris.push(Triangle::new(
                bot_pt(ix, 0),
                top_pt(ix + 1, 0),
                top_pt(ix, 0),
            ));
            tris.push(Triangle::new(
                bot_pt(ix + 1, ny),
                bot_pt(ix, ny),
                top_pt(ix, ny),
            ));
            tris.push(Triangle::new(
                bot_pt(ix + 1, ny),
                top_pt(ix, ny),
                top_pt(ix + 1, ny),
            ));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(
                bot_pt(nx, iy),
                bot_pt(nx, iy + 1),
                top_pt(nx, iy + 1),
            ));
            tris.push(Triangle::new(
                bot_pt(nx, iy),
                top_pt(nx, iy + 1),
                top_pt(nx, iy),
            ));
            tris.push(Triangle::new(
                bot_pt(0, iy + 1),
                bot_pt(0, iy),
                top_pt(0, iy),
            ));
            tris.push(Triangle::new(
                bot_pt(0, iy + 1),
                top_pt(0, iy),
                top_pt(0, iy + 1),
            ));
        }
        let bc = Point3::new(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0);
        for ix in 0..nx {
            tris.push(Triangle::new(bc, bot_pt(ix + 1, 0), bot_pt(ix, 0)));
            tris.push(Triangle::new(bc, bot_pt(ix, ny), bot_pt(ix + 1, ny)));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(bc, bot_pt(nx, iy + 1), bot_pt(nx, iy)));
            tris.push(Triangle::new(bc, bot_pt(0, iy), bot_pt(0, iy + 1)));
        }
    }

    #[test]
    fn progressive_stepping_omega0_subset_omega1_closed_contours_and_no_stubs() {
        // 6.5 mm tall wall along y=[0..4] next to a gentle sloped apron y=[4..36], z in [3.2..4.0].
        // With 20 deg / 2.5 mm isotropic cone, clearance grows smoothly away from y=4 so pass k=0
        // (W >= 0.2) steps back further from the wall than top pass k=1 (W >= 0.0): Omega_0 subset Omega_1.
        let mut tris = Vec::new();
        append_box_tris(&mut tris, 0.0, 36.0, 0.0, 4.0, 6.5);
        append_sloped_apron_tris(&mut tris, 0.0, 36.0, 4.0, 36.0, |x, _y| {
            3.2 + 0.8 * (x / 36.0)
        });
        let mesh = TriangleMesh::new(tris).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.max_slope_deg = 15.0;
        cfg.non_planar.nozzle_clearance_deg = 20.0;
        cfg.non_planar.nozzle_tip_clearance_mm = 2.5;
        cfg.non_planar.chord_length_mm = 0.6;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let np_layers: Vec<&SlicedLayer> = plate
            .layers
            .iter()
            .filter(|l| l.paths.iter().any(|p| p.has_non_planar_z()))
            .collect();
        assert_eq!(
            np_layers.len(),
            2,
            "expected 2 progressive conformal passes"
        );

        let pass0 = np_layers[0];
        let pass1 = np_layers[1];
        let area0: f64 = pass0.slice_regions.iter().map(ExPolygon::area_mm2).sum();
        let area1: f64 = pass1.slice_regions.iter().map(ExPolygon::area_mm2).sum();
        assert!(
            area0 > 10.0 && area1 > area0 + 10.0,
            "area0={area0:.2}, area1={area1:.2}"
        );

        let min_y_of = |layer: &SlicedLayer| -> f64 {
            layer
                .paths
                .iter()
                .filter(|p| p.has_non_planar_z())
                .flat_map(|p| p.points.iter())
                .map(|pt| pt.to_mm().1)
                .fold(f64::INFINITY, f64::min)
        };
        let min_y0 = min_y_of(pass0);
        let min_y1 = min_y_of(pass1);
        assert!(
            min_y1 + 0.5 < min_y0,
            "expected top pass k=1 to step closer to wall than k=0: min_y1={min_y1:.2}, min_y0={min_y0:.2}"
        );

        // Verify strict nesting Omega_0 subset Omega_1 via polygon difference.
        let diff = difference(&pass0.slice_regions, &pass1.slice_regions).unwrap();
        let diff_area: f64 = diff.iter().map(ExPolygon::area_mm2).sum();
        assert!(
            diff_area < 1e-3,
            "expected Omega_0 subset Omega_1, diff_area={diff_area}"
        );

        // Verify closed smooth perimeter loops and no sub-0.6mm turnaround stubs.
        let mut closed_loops = 0usize;
        for layer in &np_layers {
            for p in &layer.paths {
                if !p.has_non_planar_z() {
                    continue;
                }
                if p.closed {
                    closed_loops += 1;
                }
                let len = polyline_length_mm(&p.points, p.closed);
                let min_allowed = (1.5 * p.width_mm).max(0.60);
                assert!(
                    len >= min_allowed - 1e-6,
                    "found short conformal stub len={len:.3} < {min_allowed:.3}"
                );
            }
        }
        assert!(
            closed_loops >= 2,
            "expected closed conformal outer loops, got {closed_loops}"
        );
    }

    #[test]
    fn core_one_directional_clearance_neg_y_vs_pos_x_near_10mm_wall() {
        // Wall in -Y relative to nozzle: wall y=[0..4], sloped apron y=[4..36], z=[3.2..3.9].
        let mut tris_neg_y = Vec::new();
        append_box_tris(&mut tris_neg_y, 0.0, 32.0, 0.0, 4.0, 10.0);
        append_sloped_apron_tris(&mut tris_neg_y, 0.0, 32.0, 4.0, 36.0, |x, _y| {
            3.2 + 0.7 * (x / 32.0)
        });
        let mesh_neg_y = TriangleMesh::new(tris_neg_y).unwrap();

        // Wall in +X relative to nozzle: wall x=[32..36], sloped apron x=[0..32], z=[3.2..3.9].
        let mut tris_pos_x = Vec::new();
        append_box_tris(&mut tris_pos_x, 32.0, 36.0, 0.0, 32.0, 10.0);
        append_sloped_apron_tris(&mut tris_pos_x, 0.0, 32.0, 0.0, 32.0, |_x, y| {
            3.2 + 0.7 * (y / 32.0)
        });
        let mesh_pos_x = TriangleMesh::new(tris_pos_x).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.machine.printer_model = Some("COREONE".to_string());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.max_slope_deg = 15.0;
        cfg.non_planar.chord_length_mm = 0.6;

        let plate_neg_y = crate::slice_prepared_mesh(&mesh_neg_y, &cfg).unwrap();
        let plate_pos_x = crate::slice_prepared_mesh(&mesh_pos_x, &cfg).unwrap();

        let mut min_dist_neg_y = f64::INFINITY;
        let mut area_neg_y = 0.0_f64;
        for l in &plate_neg_y.layers {
            if l.paths.iter().any(|p| p.has_non_planar_z()) {
                area_neg_y = area_neg_y.max(l.slice_regions.iter().map(ExPolygon::area_mm2).sum());
                for p in l.paths.iter().filter(|p| p.has_non_planar_z()) {
                    for pt in &p.points {
                        min_dist_neg_y = min_dist_neg_y.min(pt.to_mm().1 - 4.0);
                    }
                }
            }
        }

        let mut min_dist_pos_x = f64::INFINITY;
        let mut area_pos_x = 0.0_f64;
        for l in &plate_pos_x.layers {
            if l.paths.iter().any(|p| p.has_non_planar_z()) {
                area_pos_x = area_pos_x.max(l.slice_regions.iter().map(ExPolygon::area_mm2).sum());
                for p in l.paths.iter().filter(|p| p.has_non_planar_z()) {
                    for pt in &p.points {
                        min_dist_pos_x = min_dist_pos_x.min(32.0 - pt.to_mm().0);
                    }
                }
            }
        }

        assert!(
            area_neg_y > 300.0 && (10.0..=14.5).contains(&min_dist_neg_y),
            "-Y open front corridor should reach close to 10mm wall: area={area_neg_y:.1}, standoff={min_dist_neg_y:.2}"
        );
        assert!(
            min_dist_pos_x >= 21.5 && area_pos_x < area_neg_y * 0.6,
            "+X right fan horn must stay far from 10mm wall: area={area_pos_x:.1}, standoff={min_dist_pos_x:.2}"
        );

        // Band height cap on CORE One+: WaveCrestTile (2.4 mm span) splits into >= 2 bands instead of 1.
        let wave = build_sample_shape(SampleShape::WaveCrestTile).unwrap();
        let wave_core = slice_single_mesh(&wave, &cfg).unwrap();
        let mut wave_bands = 0usize;
        let mut in_band = false;
        for l in &wave_core.layers {
            let is_np = l.paths.iter().any(|p| p.has_non_planar_z());
            if is_np && !in_band {
                wave_bands += 1;
                in_band = true;
            } else if !is_np {
                in_band = false;
            }
        }
        assert!(
            wave_bands >= 2,
            "CORE One+ band cap should interleave WaveCrestTile into >= 2 bands, got {wave_bands}"
        );
    }

    #[test]
    fn by_layer_sibling_tall_wall_constrains_conformal_clearance() {
        // Object 1 ("apron"): small 2x2 post at x=[40..42], y=[20..22] rising to z=6.0 mm
        // (so its trailing single band has z_band_hi = 6.0) plus a gentle sloped apron
        // x=[42..72], y=[20..52], z=[2.0..2.7].
        let mut apron_tris = Vec::new();
        append_box_tris(&mut apron_tris, 40.0, 42.0, 20.0, 22.0, 6.0);
        append_sloped_apron_tris(&mut apron_tris, 42.0, 72.0, 20.0, 52.0, |_x, y| {
            2.0 + 0.7 * ((y - 20.0) / 32.0)
        });
        let apron = TriangleMesh::new(apron_tris).unwrap();

        // Object 2 ("sibling_wall"): separate object 2 mm past apron's +X edge (x=[74..82], z=10.0).
        // Under ByLayer, sibling_wall reaches z=6.0 by the time apron's band prints (dz >= 3.3 mm > 1.5 mm),
        // so CORE One+'s +X fan horn (+22 mm) must block apron conformal paths past x ~= 52 mm.
        let mut wall_tris = Vec::new();
        append_box_tris(&mut wall_tris, 74.0, 82.0, 20.0, 52.0, 10.0);
        let sibling_wall = TriangleMesh::new(wall_tris).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.process.print_sequence = PrintSequence::ByLayer;
        cfg.machine.printer_model = Some("COREONE".to_string());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;

        let objs = [
            PlateSliceObject {
                id: 1,
                name: "apron",
                prepared_mesh: &apron,
                overrides: &Default::default(),
            },
            PlateSliceObject {
                id: 2,
                name: "sibling_wall",
                prepared_mesh: &sibling_wall,
                overrides: &Default::default(),
            },
        ];
        let plate = slice_plate_objects(&objs, &cfg, &[]).unwrap();
        let np_max_x = plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| p.has_non_planar_z() && p.object_id == Some(1))
            .flat_map(|p| p.points.iter())
            .map(|pt| pt.to_mm().0)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            np_max_x.is_finite() && np_max_x <= 53.5,
            "expected ByLayer sibling wall at x=74 to block CORE One+ +X horn out to ~52 mm, got np_max_x={np_max_x:.2}"
        );
    }

    #[test]
    fn partition_z_bands_keeps_100mm_relief_in_single_band_under_core_one_overhang_cap() {
        let planar_z_eff: Vec<f64> = (1..=20).map(|i| (i as f64) * 0.2).collect();
        // 1.00 mm relief under CORE One+ Nextruder (`min_overhang_z_mm = Some(1.4)` with 0.20 mm lower shell):
        // cap = (1.4 - 0.2 - 0.10).clamp(0.60, 2.0) = 1.10 mm -> single band!
        let single = partition_z_bands(2.0, 3.0, &planar_z_eff, 2.5, 0.4, 0.2, Some(1.4));
        assert_eq!(
            single.len(),
            1,
            "1.00 mm relief should stay in 1 band under CORE One+ cap, got {}",
            single.len()
        );
        assert!(single[0].is_trailing_single);

        // 2.40 mm relief splits into >= 2 bands under the 1.10 mm cap.
        let multi = partition_z_bands(1.6, 4.0, &planar_z_eff, 2.5, 0.4, 0.2, Some(1.4));
        assert!(
            multi.len() >= 2,
            "2.40 mm relief should split into >= 2 bands under 1.10 mm cap, got {}",
            multi.len()
        );
    }

    #[test]
    fn smooth_marching_squares_planar_trim_avoids_fragmented_slivers() {
        let mesh = build_sample_shape(SampleShape::WaveCrestTile).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.chord_length_mm = 0.6;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mut max_upper_trim_paths = 0usize;
        let mut total_micro_bridge_runs = 0usize;
        for layer in &plate.layers {
            if layer.paths.iter().any(|p| p.has_non_planar_z()) {
                continue;
            }
            if layer.z_top_mm >= 5.5 && layer.z_top_mm <= 8.2 {
                if layer.z_top_mm >= 6.4 {
                    max_upper_trim_paths = max_upper_trim_paths.max(layer.paths.len());
                }
                for path in &layer.paths {
                    if path.role == ExtrusionRole::InternalBridge && path.points.len() <= 2 {
                        let len_mm: f64 =
                            path.points.windows(2).map(|w| w[0].distance_mm(w[1])).sum();
                        if len_mm < 1.0 {
                            total_micro_bridge_runs += 1;
                        }
                    }
                }
            }
        }
        assert!(
            max_upper_trim_paths <= 60,
            "expected smooth planar trim in upper wave layers without fragmented runs, got max {max_upper_trim_paths} paths"
        );
        assert_eq!(
            total_micro_bridge_runs, 0,
            "expected zero micro InternalBridge slivers from smooth MS trim, got {total_micro_bridge_runs}"
        );
    }

    fn build_steep_corner_ramp_mesh() -> TriangleMesh {
        let mut tris = Vec::new();
        append_sloped_apron_tris_grid(&mut tris, 0.0, 50.0, 0.0, 25.0, 64, 32, |x, y| {
            let r = (50.0 - x).hypot(y);
            let t = (r / 12.0).clamp(0.0, 1.0);
            let smooth = 1.0 - (1.0 - t).powi(2);
            0.60 + 2.44 * smooth
        });
        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn interleaved_z_stripe_continuation_steep_corner_core_one() {
        let mesh = build_steep_corner_ramp_mesh();
        let mut cfg = PrintConfig::default();
        cfg.machine.printer_model = Some("COREONE".to_string());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.chord_length_mm = 0.6;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();

        let mut raw_groups: Vec<Vec<&SlicedLayer>> = Vec::new();
        let mut in_band = false;
        for layer in &plate.layers {
            let is_np = layer.paths.iter().any(|p| p.has_non_planar_z());
            if is_np {
                if !in_band {
                    raw_groups.push(Vec::new());
                    in_band = true;
                }
                if let Some(last) = raw_groups.last_mut() {
                    last.push(layer);
                }
            } else {
                in_band = false;
            }
        }
        // Adjacent conformal bands with no intervening non-empty planar layers still sit in
        // `n_conf = 2`-layer chunks in print order.
        let mut bands: Vec<Vec<&SlicedLayer>> = Vec::new();
        for g in raw_groups {
            for chunk in g.chunks(2) {
                bands.push(chunk.to_vec());
            }
        }
        assert!(
            bands.len() >= 2,
            "expected >= 2 interleaved Z bands on steep corner, got {}",
            bands.len()
        );

        let min_emitted_z = bands
            .iter()
            .flat_map(|b| b.iter())
            .flat_map(|l| l.paths.iter())
            .filter(|p| p.has_non_planar_z())
            .flat_map(|p| p.point_z_mm.iter().copied())
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_emitted_z <= 0.85,
            "expected conformal coverage down into steep corner <= 0.85 mm, got {min_emitted_z:.3}"
        );

        // No closed perimeter loop may lie purely inside the interior Z-handoff band boundary.
        let mut handoff_welds = 0usize;
        for w in bands.windows(2) {
            let Some(top_b0) = w[0].last() else {
                continue;
            };
            let Some(top_b1) = w[1].last() else {
                continue;
            };
            let mut b0_interior_ends = Vec::new();
            for p in top_b0.paths.iter().filter(|p| p.has_non_planar_z()) {
                assert!(
                    !p.closed,
                    "inter-band open arc must not remain a closed loop around Band 0 boundary"
                );
                if let (Some(&first), Some(&last)) = (p.points.first(), p.points.last()) {
                    b0_interior_ends.push(first.to_mm());
                    b0_interior_ends.push(last.to_mm());
                }
            }
            for p in top_b1.paths.iter().filter(|p| p.has_non_planar_z()) {
                for &pt in &[p.points.first(), p.points.last()] {
                    if let Some(&q) = pt {
                        let (qx, qy) = q.to_mm();
                        if b0_interior_ends
                            .iter()
                            .any(|&(bx, by)| (bx - qx).hypot(by - qy) <= 0.35)
                        {
                            handoff_welds += 1;
                        }
                    }
                }
            }
        }
        assert!(
            handoff_welds >= 2,
            "expected >= 2 collinear endpoint handoff overlaps between consecutive Z bands, got {handoff_welds}"
        );
    }

    #[test]
    fn default_max_slope_clamps_safely_to_generic_cone() {
        let mesh = build_steep_corner_ramp_mesh();
        let mut cfg = PrintConfig::default();
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.nozzle_clearance_deg = 20.0;
        cfg.non_planar.nozzle_tip_clearance_mm = 2.5;
        assert!((cfg.non_planar.max_slope_deg - 30.0).abs() < 1e-9);

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let max_allowed_tan = 20.0_f64.to_radians().tan() + 1e-3;
        for layer in &plate.layers {
            for p in &layer.paths {
                if !p.has_non_planar_z() || p.point_z_mm.len() != p.points.len() {
                    continue;
                }
                for (i, pair) in p.points.windows(2).enumerate() {
                    let len_xy = pair[0].distance_mm(pair[1]);
                    if len_xy > 1e-4 {
                        let dz = (p.point_z_mm[i + 1] - p.point_z_mm[i]).abs();
                        assert!(
                            dz / len_xy <= max_allowed_tan,
                            "segment slope dz/dxy={:.4} exceeds 20 deg cone clamp ({max_allowed_tan:.4})",
                            dz / len_xy
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn wave_crest_tile_has_zero_potholes_and_unbroken_hatch_single_and_multi_band() {
        let wave = build_sample_shape(SampleShape::WaveCrestTile).unwrap();

        // 1. Single-band (PrintConfig::default() with non_planar enabled).
        let mut def_cfg = PrintConfig::default();
        def_cfg.non_planar.enabled = true;
        let def_plate = slice_single_mesh(&wave, &def_cfg).unwrap();
        let top_np = def_plate
            .layers
            .iter()
            .rev()
            .find(|l| l.paths.iter().any(|p| p.has_non_planar_z()))
            .expect("expected conformal top layer on WaveCrestTile");
        assert!(
            top_np.slice_regions.iter().all(|ex| ex.holes.is_empty()),
            "single-band WaveCrestTile top pass must have zero interior potholes, got {:?}",
            top_np
                .slice_regions
                .iter()
                .map(|ex| ex.holes.len())
                .collect::<Vec<_>>()
        );
        assert!(
            top_np.paths.len() <= 12,
            "expected <= 12 total paths (2 contours + unbroken monotonic hatch) on single-band WaveCrestTile top pass, got {}",
            top_np.paths.len()
        );
        let mut def_interior_non_45 = 0usize;
        for path in top_np.paths.iter().filter(|p| p.has_non_planar_z()) {
            for w in path.points.windows(2) {
                let (ax, ay) = w[0].to_mm();
                let (bx, by) = w[1].to_mm();
                let d = (bx - ax).hypot(by - ay);
                if d > 0.25 && (99.0..=151.0).contains(&ax) && (109.0..=141.0).contains(&ay) {
                    let ang = (by - ay).atan2(bx - ax).to_degrees().rem_euclid(180.0);
                    if (ang - 45.0).abs() > 15.0 && (ang - 135.0).abs() > 15.0 {
                        def_interior_non_45 += 1;
                    }
                }
            }
        }
        assert_eq!(
            def_interior_non_45, 0,
            "expected 0 interior turnaround/pothole contour segments on single-band WaveCrestTile, got {def_interior_non_45}"
        );
        for l in &def_plate.layers {
            if l.z_top_mm > 8.05 && l.paths.iter().all(|p| !p.has_non_planar_z()) {
                assert!(
                    l.paths.is_empty(),
                    "summit planar layer at z={:.3} should have zero untrimmed stubs, got {} paths",
                    l.z_top_mm,
                    l.paths.len()
                );
            }
        }

        // 2. Multi-band (COREONE with non_planar enabled).
        let mut core_cfg = PrintConfig::default();
        core_cfg.machine.printer_model = Some("COREONE".to_string());
        core_cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        core_cfg.non_planar.enabled = true;
        let core_plate = slice_single_mesh(&wave, &core_cfg).unwrap();

        let mut bands: Vec<Vec<&SlicedLayer>> = Vec::new();
        let mut in_band = false;
        for l in &core_plate.layers {
            let is_np = l.paths.iter().any(|p| p.has_non_planar_z());
            if is_np {
                if !in_band {
                    bands.push(Vec::new());
                    in_band = true;
                }
                if let Some(last) = bands.last_mut() {
                    last.push(l);
                }
            } else {
                in_band = false;
            }
        }
        assert!(
            bands.len() >= 2,
            "expected >= 2 interleaved conformal bands on COREONE WaveCrestTile, got {}",
            bands.len()
        );

        let mut all_np_union_in = Vec::new();
        let mut interior_non_45 = 0usize;
        for band in &bands {
            for layer in band {
                all_np_union_in.extend(layer.slice_regions.iter().cloned());
                for path in layer.paths.iter().filter(|p| p.has_non_planar_z()) {
                    for w in path.points.windows(2) {
                        let (ax, ay) = w[0].to_mm();
                        let (bx, by) = w[1].to_mm();
                        let d = (bx - ax).hypot(by - ay);
                        if d > 0.25 && (99.0..=151.0).contains(&ax) && (109.0..=141.0).contains(&ay)
                        {
                            let ang = (by - ay).atan2(bx - ax).to_degrees().rem_euclid(180.0);
                            if (ang - 45.0).abs() > 15.0 && (ang - 135.0).abs() > 15.0 {
                                interior_non_45 += 1;
                            }
                        }
                    }
                }
            }
        }
        let global_top_union = union(&all_np_union_in).unwrap();
        let mut global_union_closed = offset(
            &global_top_union,
            mm_to_nm(0.08).unwrap(),
            JoinType::Round {
                arc_tolerance_nm: mm_to_nm(0.03).unwrap(),
            },
        )
        .unwrap();
        global_union_closed = offset(
            &global_union_closed,
            mm_to_nm(-0.08).unwrap(),
            JoinType::Round {
                arc_tolerance_nm: mm_to_nm(0.03).unwrap(),
            },
        )
        .unwrap();
        assert!(
            global_union_closed.iter().all(|ex| ex.holes.is_empty()),
            "multi-band WaveCrestTile global union must have zero interior potholes, got {:?}",
            global_union_closed
                .iter()
                .map(|ex| ex.holes.len())
                .collect::<Vec<_>>()
        );
        assert_eq!(
            interior_non_45, 0,
            "expected 0 interior turnaround/pothole contour segments on COREONE WaveCrestTile, got {interior_non_45}"
        );
    }

    #[test]
    fn wave_crest_tile_conformal_covers_flat_blended_rounded_corners() {
        let wave = build_sample_shape(SampleShape::WaveCrestTile).unwrap();
        let corner_pts: [(f64, f64); 4] = [
            (125.0 - 27.0, 125.0 - 17.0),
            (125.0 + 27.0, 125.0 - 17.0),
            (125.0 - 27.0, 125.0 + 17.0),
            (125.0 + 27.0, 125.0 + 17.0),
        ];

        for (label, printer, n_conf) in [
            ("default-cl2", None, 2u32),
            ("COREONE-cl1", Some("COREONE"), 1u32),
            ("COREONE-cl2", Some("COREONE"), 2u32),
        ] {
            let mut cfg = PrintConfig::default();
            cfg.machine.printer_model = printer.map(str::to_string);
            if printer == Some("COREONE") {
                cfg.machine.toolhead_clearance =
                    Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
            }
            cfg.non_planar.enabled = true;
            cfg.non_planar.conformal_layers = n_conf;
            let plate = slice_single_mesh(&wave, &cfg).unwrap();

            let mut np_regions = Vec::new();
            for l in &plate.layers {
                if l.paths.iter().any(|p| p.has_non_planar_z()) {
                    np_regions.extend(l.slice_regions.iter().cloned());
                } else if (l.z_top_mm - 6.0).abs() <= 0.12 {
                    for p in &l.paths {
                        assert!(
                            matches!(
                                p.role,
                                ExtrusionRole::SparseInfill
                                    | ExtrusionRole::InternalSolidInfill
                                    | ExtrusionRole::InternalBridge
                            ),
                            "[{label}] planar layer at z={:.2} must have zero leftover corner walls/top surface, found {:?}",
                            l.z_top_mm,
                            p.role
                        );
                    }
                }
            }
            let global_top_union = union(&np_regions).unwrap();
            for &(cx, cy) in &corner_pts {
                let pt = Point2::from_mm(cx, cy).unwrap();
                assert!(
                    global_top_union.iter().any(|ex| ex.contains_point(pt)),
                    "[{label}] rounded corner ({cx}, {cy}) must be covered by conformal top surface"
                );
            }
        }
    }

    fn build_wavy_ramp_mesh(x0: f64, y0: f64, w: f64, d: f64, z_span: f64) -> TriangleMesh {
        use layercraft_geom::{Point3, Triangle, TriangleMesh};

        let nx = 100usize;
        let ny = 50usize;
        let height_at = |x: f64, y: f64| -> f64 {
            let edge_t = ((x - x0) / w).clamp(0.0, 1.0);
            let sym_x = (2.0 * (edge_t - 0.5)).abs();
            let base = 0.55 + z_span * (1.0 - sym_x.powi(2));
            let wave = 0.34
                * (std::f64::consts::TAU * (x - x0) / 16.0).cos()
                * (std::f64::consts::PI * (y - y0) / d).sin();
            (base + wave).clamp(0.52, 0.55 + z_span + 0.34)
        };

        let mut tris = Vec::new();
        let p = |ix: usize, iy: usize, z: f64| -> Point3 {
            Point3::new(
                x0 + (ix as f64) / (nx as f64) * w,
                y0 + (iy as f64) / (ny as f64) * d,
                z,
            )
        };
        for iy in 0..ny {
            for ix in 0..nx {
                let t00 = p(
                    ix,
                    iy,
                    height_at(
                        x0 + (ix as f64) / (nx as f64) * w,
                        y0 + (iy as f64) / (ny as f64) * d,
                    ),
                );
                let t10 = p(
                    ix + 1,
                    iy,
                    height_at(
                        x0 + ((ix + 1) as f64) / (nx as f64) * w,
                        y0 + (iy as f64) / (ny as f64) * d,
                    ),
                );
                let t11 = p(
                    ix + 1,
                    iy + 1,
                    height_at(
                        x0 + ((ix + 1) as f64) / (nx as f64) * w,
                        y0 + ((iy + 1) as f64) / (ny as f64) * d,
                    ),
                );
                let t01 = p(
                    ix,
                    iy + 1,
                    height_at(
                        x0 + (ix as f64) / (nx as f64) * w,
                        y0 + ((iy + 1) as f64) / (ny as f64) * d,
                    ),
                );
                tris.push(Triangle::new(t00, t10, t11));
                tris.push(Triangle::new(t00, t11, t01));

                let b00 = p(ix, iy, 0.0);
                let b10 = p(ix + 1, iy, 0.0);
                let b11 = p(ix + 1, iy + 1, 0.0);
                let b01 = p(ix, iy + 1, 0.0);
                tris.push(Triangle::new(b00, b11, b10));
                tris.push(Triangle::new(b00, b01, b11));
            }
        }
        for ix in 0..nx {
            let tf0 = p(ix, 0, height_at(x0 + (ix as f64) / (nx as f64) * w, y0));
            let tf1 = p(
                ix + 1,
                0,
                height_at(x0 + ((ix + 1) as f64) / (nx as f64) * w, y0),
            );
            tris.push(Triangle::new(p(ix, 0, 0.0), p(ix + 1, 0, 0.0), tf1));
            tris.push(Triangle::new(p(ix, 0, 0.0), tf1, tf0));

            let tb0 = p(
                ix,
                ny,
                height_at(x0 + (ix as f64) / (nx as f64) * w, y0 + d),
            );
            let tb1 = p(
                ix + 1,
                ny,
                height_at(x0 + ((ix + 1) as f64) / (nx as f64) * w, y0 + d),
            );
            tris.push(Triangle::new(p(ix, ny, 0.0), tb1, p(ix + 1, ny, 0.0)));
            tris.push(Triangle::new(p(ix, ny, 0.0), tb0, tb1));
        }
        for iy in 0..ny {
            let tl0 = p(0, iy, height_at(x0, y0 + (iy as f64) / (ny as f64) * d));
            let tl1 = p(
                0,
                iy + 1,
                height_at(x0, y0 + ((iy + 1) as f64) / (ny as f64) * d),
            );
            tris.push(Triangle::new(p(0, iy, 0.0), tl1, p(0, iy + 1, 0.0)));
            tris.push(Triangle::new(p(0, iy, 0.0), tl0, tl1));

            let tr0 = p(
                nx,
                iy,
                height_at(x0 + w, y0 + (iy as f64) / (ny as f64) * d),
            );
            let tr1 = p(
                nx,
                iy + 1,
                height_at(x0 + w, y0 + ((iy + 1) as f64) / (ny as f64) * d),
            );
            tris.push(Triangle::new(p(nx, iy, 0.0), p(nx, iy + 1, 0.0), tr1));
            tris.push(Triangle::new(p(nx, iy, 0.0), tr1, tr0));
        }
        TriangleMesh::new(tris).unwrap()
    }

    fn rasterize_conformal_layers(
        layers: &[&SlicedLayer],
        bounds: (f64, f64, f64, f64),
        cs: f64,
        bead_r: f64,
    ) -> (usize, usize, Vec<bool>) {
        let (x0, y0, w, d) = bounds;
        let gx_n = ((w / cs).floor() as usize).max(1);
        let gy_n = ((d / cs).floor() as usize).max(1);
        let mut grid = vec![false; gx_n * gy_n];
        let r2 = bead_r * bead_r;
        for l in layers {
            for path in l.paths.iter().filter(|p| p.has_non_planar_z()) {
                let n = path.points.len();
                let edges = if path.closed { n } else { n.saturating_sub(1) };
                for i in 0..edges {
                    let (ax, ay) = path.points[i].to_mm();
                    let (bx, by) = path.points[(i + 1) % n].to_mm();
                    let dist = (bx - ax).hypot(by - ay);
                    let steps = ((dist / (0.5 * cs)).ceil() as usize).max(1);
                    for s in 0..=steps {
                        let t = (s as f64) / (steps as f64);
                        let px = ax + t * (bx - ax);
                        let py = ay + t * (by - ay);
                        let ix0 = (((px - bead_r - x0) / cs).floor() as isize)
                            .clamp(0, (gx_n - 1) as isize)
                            as usize;
                        let ix1 = (((px + bead_r - x0) / cs).ceil() as isize)
                            .clamp(0, (gx_n - 1) as isize)
                            as usize;
                        let iy0 = (((py - bead_r - y0) / cs).floor() as isize)
                            .clamp(0, (gy_n - 1) as isize)
                            as usize;
                        let iy1 = (((py + bead_r - y0) / cs).ceil() as isize)
                            .clamp(0, (gy_n - 1) as isize)
                            as usize;
                        for iy in iy0..=iy1 {
                            let cy = y0 + ((iy as f64) + 0.5) * cs;
                            for ix in ix0..=ix1 {
                                let cx = x0 + ((ix as f64) + 0.5) * cs;
                                if (cx - px).powi(2) + (cy - py).powi(2) <= r2 {
                                    grid[iy * gx_n + ix] = true;
                                }
                            }
                        }
                    }
                }
            }
        }
        (gx_n, gy_n, grid)
    }

    fn count_interior_pinholes(
        layers: &[&SlicedLayer],
        bounds: (f64, f64, f64, f64),
        cs: f64,
        bead_r: f64,
        margin: f64,
        min_area_mm2: f64,
    ) -> Vec<(f64, f64, f64)> {
        use std::collections::VecDeque;

        let (x0, y0, w, d) = bounds;
        let (gx_n, gy_n, cov) = rasterize_conformal_layers(layers, bounds, cs, bead_r);
        let mut vis = vec![false; gx_n * gy_n];
        let mut holes = Vec::new();
        let cell_area = cs * cs;
        for iy in 0..gy_n {
            let cy = y0 + ((iy as f64) + 0.5) * cs;
            if cy < y0 + margin || cy > y0 + d - margin {
                continue;
            }
            for ix in 0..gx_n {
                let cx = x0 + ((ix as f64) + 0.5) * cs;
                if cx < x0 + margin || cx > x0 + w - margin {
                    continue;
                }
                let idx = iy * gx_n + ix;
                if cov[idx] || vis[idx] {
                    continue;
                }
                let mut q = VecDeque::new();
                q.push_back((ix, iy));
                vis[idx] = true;
                let mut count = 0usize;
                let mut sum_x = 0.0_f64;
                let mut sum_y = 0.0_f64;
                let mut touches_margin = false;
                while let Some((qx, qy)) = q.pop_front() {
                    let px = x0 + ((qx as f64) + 0.5) * cs;
                    let py = y0 + ((qy as f64) + 0.5) * cs;
                    if px < x0 + margin + cs
                        || px > x0 + w - margin - cs
                        || py < y0 + margin + cs
                        || py > y0 + d - margin - cs
                    {
                        touches_margin = true;
                    }
                    count += 1;
                    sum_x += px;
                    sum_y += py;
                    for (dx, dy) in [(1_isize, 0_isize), (-1, 0), (0, 1), (0, -1)] {
                        let nx = qx as isize + dx;
                        let ny = qy as isize + dy;
                        if nx >= 0 && nx < gx_n as isize && ny >= 0 && ny < gy_n as isize {
                            let nux = nx as usize;
                            let nuy = ny as usize;
                            let n_px = x0 + ((nux as f64) + 0.5) * cs;
                            let n_py = y0 + ((nuy as f64) + 0.5) * cs;
                            if n_px < x0 + margin
                                || n_px > x0 + w - margin
                                || n_py < y0 + margin
                                || n_py > y0 + d - margin
                            {
                                continue;
                            }
                            let nidx = nuy * gx_n + nux;
                            if !cov[nidx] && !vis[nidx] {
                                vis[nidx] = true;
                                q.push_back((nux, nuy));
                            }
                        }
                    }
                }
                let area = (count as f64) * cell_area;
                if !touches_margin && area >= min_area_mm2 {
                    holes.push((area, sum_x / (count as f64), sum_y / (count as f64)));
                }
            }
        }
        holes
    }

    #[test]
    fn multi_band_wavy_ramp_has_zero_seam_pinholes_and_full_lower_pass_backing() {
        // 50 x 25 mm wavy sloped ramp (Z = 0.55..3.04 mm, max slope ~25 deg) similar to Kobra_3.
        let x0 = 100.0_f64;
        let y0 = 112.5_f64;
        let w = 50.0_f64;
        let d = 25.0_f64;
        let mesh = build_wavy_ramp_mesh(x0, y0, w, d, 2.15);
        let mut cfg = PrintConfig::default();
        cfg.machine.printer_model = Some("COREONE".to_string());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.non_planar.enabled = true;
        let plate = slice_single_mesh(&mesh, &cfg).unwrap();

        let mut top_layers: Vec<&SlicedLayer> = Vec::new();
        let mut lower_layers: Vec<&SlicedLayer> = Vec::new();
        for l in &plate.layers {
            if !l.paths.iter().any(|p| p.has_non_planar_z()) {
                continue;
            }
            let mut len_45 = 0.0_f64;
            let mut len_135 = 0.0_f64;
            for path in l.paths.iter().filter(|p| p.has_non_planar_z()) {
                let n = path.points.len();
                let edges = if path.closed { n } else { n.saturating_sub(1) };
                for i in 0..edges {
                    let (ax, ay) = path.points[i].to_mm();
                    let (bx, by) = path.points[(i + 1) % n].to_mm();
                    let d = (bx - ax).hypot(by - ay);
                    if d <= 1e-6 {
                        continue;
                    }
                    let ang = (by - ay).atan2(bx - ax).to_degrees().rem_euclid(180.0);
                    if (ang - 45.0).abs() <= 15.0 {
                        len_45 += d;
                    } else if (ang - 135.0).abs() <= 15.0 {
                        len_135 += d;
                    }
                }
            }
            if len_45 >= len_135 {
                top_layers.push(l);
            } else {
                lower_layers.push(l);
            }
        }
        assert!(
            top_layers.len() >= 2 && lower_layers.len() >= 2,
            "expected multi-band top and lower conformal layers on wavy COREONE ramp, got top={}, lower={}",
            top_layers.len(),
            lower_layers.len()
        );

        let (gx_n, gy_n, top_cov) =
            rasterize_conformal_layers(&top_layers, (x0, y0, w, d), 0.15, 0.22);
        let mut uncovered_pinholes = 0usize;
        for iy in 0..gy_n {
            let cy = y0 + ((iy as f64) + 0.5) * 0.15;
            if cy < y0 + 0.8 || cy > y0 + d - 0.8 {
                continue;
            }
            for ix in 0..gx_n {
                let cx = x0 + ((ix as f64) + 0.5) * 0.15;
                if cx < x0 + 0.8 || cx > x0 + w - 0.8 {
                    continue;
                }
                if !top_cov[iy * gx_n + ix] {
                    uncovered_pinholes += 1;
                }
            }
        }
        assert_eq!(
            uncovered_pinholes, 0,
            "expected 0 uncovered interior cells on multi-band wavy ramp, got {uncovered_pinholes}"
        );

        let fine_top_holes =
            count_interior_pinholes(&top_layers, (x0, y0, w, d), 0.08, 0.19, 0.60, 0.015);
        assert!(
            fine_top_holes.is_empty(),
            "expected 0 fine-grid (>=0.015 mm^2) top-pass pinholes on cl=2 wavy ramp, got {fine_top_holes:?}"
        );

        let (lx_n, ly_n, k1_cov) =
            rasterize_conformal_layers(&top_layers, (x0, y0, w, d), 0.50, 0.30);
        let (_, _, k0_cov) = rasterize_conformal_layers(&lower_layers, (x0, y0, w, d), 0.50, 0.30);
        let mut k1_count = 0usize;
        let mut both_count = 0usize;
        for iy in 0..ly_n {
            let cy = y0 + ((iy as f64) + 0.5) * 0.50;
            if cy < y0 + 0.6 || cy > y0 + d - 0.6 {
                continue;
            }
            for ix in 0..lx_n {
                let cx = x0 + ((ix as f64) + 0.5) * 0.50;
                if cx < x0 + 0.6 || cx > x0 + w - 0.6 {
                    continue;
                }
                if k1_cov[iy * lx_n + ix] {
                    k1_count += 1;
                    if k0_cov[iy * lx_n + ix] {
                        both_count += 1;
                    }
                }
            }
        }
        let backing_ratio = (both_count as f64) / (k1_count.max(1) as f64);
        assert!(
            backing_ratio >= 0.98,
            "expected >= 98% lower-pass k=0 backing under top pass k=1, got {:.2}% ({both_count}/{k1_count})",
            backing_ratio * 100.0
        );
    }

    #[test]
    fn multi_band_wavy_ramp_cl1_fine_grid_has_zero_seam_pinholes() {
        let x0 = 100.0_f64;
        let y0 = 112.5_f64;
        let w = 50.0_f64;
        let d = 25.0_f64;
        let mesh = build_wavy_ramp_mesh(x0, y0, w, d, 3.60);
        let mut cfg = PrintConfig::default();
        cfg.machine.printer_model = Some("COREONE".to_string());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.non_planar.enabled = true;
        cfg.non_planar.conformal_layers = 1;
        let plate = slice_single_mesh(&mesh, &cfg).unwrap();

        let np_layers: Vec<&SlicedLayer> = plate
            .layers
            .iter()
            .filter(|l| l.paths.iter().any(|p| p.has_non_planar_z()))
            .collect();
        assert!(
            np_layers.len() >= 3,
            "expected >= 3 multi-band conformal layers at cl=1 on wavy COREONE ramp, got {}",
            np_layers.len()
        );

        let holes = count_interior_pinholes(&np_layers, (x0, y0, w, d), 0.08, 0.19, 0.60, 0.015);
        assert!(
            holes.is_empty(),
            "expected 0 fine-grid (>=0.015 mm^2) seam pinholes at cl=1 on multi-band wavy ramp, got {holes:?}"
        );
    }

    #[test]
    fn geometry_aware_z_bands_minimize_stripes_for_clear_toolheads() {
        let wave = build_sample_shape(SampleShape::WaveCrestTile).unwrap();

        let count_bands = |layers: &[SlicedLayer]| -> usize {
            let mut bands = 0usize;
            let mut in_band = false;
            for l in layers {
                let is_np = l.paths.iter().any(|p| p.has_non_planar_z());
                if is_np && !in_band {
                    bands += 1;
                    in_band = true;
                } else if !is_np {
                    in_band = false;
                }
            }
            bands
        };

        // 1. CORE One+ 2.5D envelope on WaveCrestTile (2.4 mm span) fits in 2 bands (down from 3).
        let mut core_cfg = PrintConfig::default();
        core_cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        core_cfg.non_planar.enabled = true;
        let core_plate = slice_single_mesh(&wave, &core_cfg).unwrap();
        assert_eq!(
            count_bands(&core_plate.layers),
            2,
            "CORE One+ 2.5D envelope should partition WaveCrestTile into 2 minimal bands"
        );

        // 2. Open toolhead clearance (tip_clearance >= 3.0 mm, no low overhang zones) -> 1 band.
        let mut open_cfg = PrintConfig::default();
        open_cfg.machine.toolhead_clearance = Some(layercraft_config::ToolheadClearanceConfig {
            tip_radius_mm: 0.4,
            cone_deg: 57.0,
            tip_clearance_mm: 3.0,
            gantry_z_mm: 20.0,
            zones: Vec::new(),
        });
        open_cfg.non_planar.enabled = true;
        let open_plate = slice_single_mesh(&wave, &open_cfg).unwrap();
        assert_eq!(
            count_bands(&open_plate.layers),
            1,
            "Open 3.0 mm 57-deg clearance should keep WaveCrestTile in 1 seamless band"
        );

        let non_planar_len = |layers: &[SlicedLayer]| -> f64 {
            layers
                .iter()
                .flat_map(|l| l.paths.iter())
                .filter(|p| p.has_non_planar_z())
                .map(|p| {
                    p.points
                        .windows(2)
                        .filter_map(|w| Some(w.first()?.distance_mm(*w.get(1)?)))
                        .sum::<f64>()
                })
                .sum()
        };
        let core_len = non_planar_len(&core_plate.layers);
        let open_len = non_planar_len(&open_plate.layers);
        assert!(
            open_len >= core_len * 0.90,
            "Open 3.0 mm 57-deg clearance should cover full WaveCrestTile without center cutout: open_len={open_len:.1}, core_len={core_len:.1}"
        );

        // 3. Gentle 1.5 mm ramp under CORE One+ fits in 1 single band (only 2-layer passes).
        let gentle_mesh = build_wavy_ramp_mesh(100.0, 112.5, 50.0, 25.0, 1.50);
        let gentle_plate = slice_single_mesh(&gentle_mesh, &core_cfg).unwrap();
        assert_eq!(
            count_bands(&gentle_plate.layers),
            1,
            "Gentle 1.5 mm wavy ramp should clear CORE One+ in 1 single band"
        );

        // 4. Generic isotropic cone: increasing tip clearance reduces bands on a 3.6 mm gentle ramp.
        let tall_gentle = build_wavy_ramp_mesh(100.0, 112.5, 60.0, 30.0, 3.60);
        let mut tight_cone = PrintConfig::default();
        tight_cone.non_planar.enabled = true;
        tight_cone.non_planar.nozzle_clearance_deg = 16.0;
        tight_cone.non_planar.nozzle_tip_clearance_mm = 1.4;
        let tight_bands =
            count_bands(&slice_single_mesh(&tall_gentle, &tight_cone).unwrap().layers);
        let mut tall_cone = tight_cone.clone();
        tall_cone.non_planar.nozzle_tip_clearance_mm = 5.0;
        let tall_bands = count_bands(&slice_single_mesh(&tall_gentle, &tall_cone).unwrap().layers);
        assert!(
            tight_bands >= 3 && tall_bands < tight_bands,
            "raising generic nozzle_tip_clearance_mm should reduce bands cleanly: tight={tight_bands}, tall={tall_bands}"
        );
    }

    #[test]
    fn multi_band_handoff_has_minimal_radial_overlap_and_clean_planar_trim() {
        let wave = build_sample_shape(SampleShape::WaveCrestTile).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.non_planar.enabled = true;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.speed_mm_s = 45.0;

        let mut planar_cfg = cfg.clone();
        planar_cfg.non_planar.enabled = false;
        let planar_plate = slice_single_mesh(&wave, &planar_cfg).unwrap();
        let count_short_solid_infill = |layers: &[SlicedLayer]| -> usize {
            layers
                .iter()
                .filter(|l| !l.paths.iter().any(|p| p.has_non_planar_z()) && l.z_top_mm >= 5.8)
                .flat_map(|l| l.paths.iter())
                .filter(|p| {
                    p.role == ExtrusionRole::InternalSolidInfill
                        && polyline_length_mm(&p.points, p.closed) < 2.0
                })
                .count()
        };
        let planar_short = count_short_solid_infill(&planar_plate.layers);

        let plate = slice_single_mesh(&wave, &cfg).unwrap();
        let np_short = count_short_solid_infill(&plate.layers);
        assert!(
            np_short <= planar_short,
            "conformal planar trim must add 0 short (<2.0 mm) InternalSolidInfill stubs: planar={planar_short}, np={np_short}"
        );
        let mut bands: Vec<Vec<&SlicedLayer>> = Vec::new();
        let mut cur_band: Vec<&SlicedLayer> = Vec::new();
        for layer in &plate.layers {
            if layer.paths.iter().any(|p| p.has_non_planar_z()) {
                cur_band.push(layer);
            } else if !cur_band.is_empty() {
                bands.push(std::mem::take(&mut cur_band));
            }
        }
        if !cur_band.is_empty() {
            bands.push(cur_band);
        }
        assert_eq!(
            bands.len(),
            2,
            "expected 2 conformal bands on COREONE WaveCrestTile"
        );
        assert_eq!(bands[0].len(), 2);
        assert_eq!(bands[1].len(), 2);

        let b1_top = bands[0][1];
        let b2_lo = bands[1][0];
        let b2_top = bands[1][1];
        let overlap_area: f64 = intersection(&b1_top.slice_regions, &b2_top.slice_regions)
            .unwrap()
            .iter()
            .map(ExPolygon::area_mm2)
            .sum();
        assert!(
            overlap_area <= 15.0,
            "Band 1 <-> Band 2 top-pass radial overlap should stay small, got {overlap_area:.2} mm^2"
        );

        let max_z = |l: &SlicedLayer| -> f64 {
            l.paths
                .iter()
                .filter(|p| p.has_non_planar_z())
                .flat_map(|p| p.point_z_mm.iter().copied())
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let min_z = |l: &SlicedLayer| -> f64 {
            l.paths
                .iter()
                .filter(|p| p.has_non_planar_z())
                .flat_map(|p| p.point_z_mm.iter().copied())
                .fold(f64::INFINITY, f64::min)
        };
        let b1_top_max = max_z(b1_top);
        assert!(
            min_z(b2_top) >= b1_top_max - 0.50,
            "Band 2 top pass stagger must stay within bounded window below b1_top_max={b1_top_max:.3}, got min={:.3}",
            min_z(b2_top)
        );
        let b1_long_jumps = b1_top
            .paths
            .windows(2)
            .filter(|w| {
                let (Some(a_pt), Some(b_pt)) = (w[0].points.last(), w[1].points.first()) else {
                    return false;
                };
                a_pt.distance_mm(*b_pt) > 1.5
            })
            .count();
        assert!(
            b1_long_jumps <= 25,
            "expected compact serpentine Band 1 top pass without hole-crossing shattering (<= 25 long jumps), got {b1_long_jumps}"
        );

        let b1_segs: Vec<(f64, f64, f64, f64, f64, f64)> = b1_top
            .paths
            .iter()
            .filter(|p| {
                p.has_non_planar_z() && p.points.len() >= 2 && p.point_z_mm.len() == p.points.len()
            })
            .flat_map(|p| {
                let n = p.points.len();
                let edges = if p.closed { n } else { n - 1 };
                (0..edges).map(move |i| {
                    let ni = (i + 1) % n;
                    let (ax, ay) = p.points[i].to_mm();
                    let (bx, by) = p.points[ni].to_mm();
                    (ax, ay, p.point_z_mm[i], bx, by, p.point_z_mm[ni])
                })
            })
            .collect();

        let mut handoff_end_z_min = f64::INFINITY;
        let mut handoff_end_z_max = f64::NEG_INFINITY;
        let mut min_taper_h = f64::INFINITY;

        for p in b2_top.paths.iter().filter(|p| p.has_non_planar_z()) {
            for (pt, &pz) in p.points.iter().zip(p.point_z_mm.iter()) {
                let (px, py) = pt.to_mm();
                let mut best_d = f64::INFINITY;
                let mut best_z = f64::NEG_INFINITY;
                for &(ax, ay, az, bx, by, bz) in &b1_segs {
                    let abx = bx - ax;
                    let aby = by - ay;
                    let ab2 = abx * abx + aby * aby;
                    let t = if ab2 > 1e-12 {
                        (((px - ax) * abx + (py - ay) * aby) / ab2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let qx = ax + t * abx;
                    let qy = ay + t * aby;
                    let d = (px - qx).hypot(py - qy);
                    if d < best_d {
                        best_d = d;
                        best_z = az + t * (bz - az);
                    }
                }
                if best_d <= 0.15 {
                    assert!(
                        pz >= best_z - 0.02,
                        "Band 2 top pass vertex at ({px:.2},{py:.2}) plowed z={pz:.3} below Band 1 z={best_z:.3}"
                    );
                }
            }
            if !p.closed && !p.point_z_mm.is_empty() {
                for &ez in [p.point_z_mm[0], p.point_z_mm[p.point_z_mm.len() - 1]].iter() {
                    if ez <= b1_top_max + 0.15 {
                        handoff_end_z_min = handoff_end_z_min.min(ez);
                        handoff_end_z_max = handoff_end_z_max.max(ez);
                    }
                }
                for &eh in &p.point_heights_mm {
                    assert!(
                        eh >= 0.02,
                        "handoff point height must remain >= 0.02, got {eh}"
                    );
                    min_taper_h = min_taper_h.min(eh);
                }
            }
        }
        assert!(
            handoff_end_z_max - handoff_end_z_min >= 0.08,
            "expected zippered Band 1 <-> 2 handoff Z spread >= 0.08 mm, got [{handoff_end_z_min:.3}, {handoff_end_z_max:.3}]"
        );
        assert!(
            min_taper_h < 0.90 * cfg.process.layer_height_mm,
            "expected tapered endpoint height < {:.3}, got {min_taper_h:.3}",
            0.90 * cfg.process.layer_height_mm
        );
        assert!(
            min_z(b2_lo) <= b1_top_max + 0.02 && max_z(b2_lo) <= max_z(b2_top) - 0.15,
            "Band 2 lower pass k=0 must start seamlessly below Band 1 top (b1_top_max={b1_top_max:.3}, b2_lo_min={:.3}, b2_lo_max={:.3}, b2_top_max={:.3})",
            min_z(b2_lo),
            max_z(b2_lo),
            max_z(b2_top)
        );

        for band in &bands {
            for p in &band[0].paths {
                assert!(
                    p.speed_mm_s <= 36.0 + 1e-6,
                    "lower pass speed should be <= 36 mm/s, got {:.2}",
                    p.speed_mm_s
                );
            }
            for p in &band[1].paths {
                assert!(
                    p.speed_mm_s <= 45.0 + 1e-6,
                    "top pass speed should be <= 45 mm/s, got {:.2}",
                    p.speed_mm_s
                );
            }
        }
    }
}
