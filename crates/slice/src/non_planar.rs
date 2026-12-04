//! Conformal non-planar top-surface detection, planar bulk trimming, and 3D toolpath generation.

use std::collections::VecDeque;
use std::f64::consts::FRAC_PI_4;

use layercraft_clip::{
    JoinType, clip_polylines_difference, intersection, offset, simplify, union_polygons,
};
use layercraft_config::{NonPlanarMode, PrintConfig};
use layercraft_geom::{ExPolygon, Point2, Polygon, TriangleMesh, mm_to_nm};
use layercraft_mesh::{MeshTopSurfaceSampler, TopSurfaceSample};

use crate::{
    ExtrusionPath, ExtrusionRole, SliceError, SlicedLayer, apply_flow_and_cooling,
    generate_rectilinear_hatch, stadium_spacing_mm,
};

struct ConformalAnalysis {
    sampler: MeshTopSurfaceSampler,
    regions: Vec<ExPolygon>,
    min_x: f64,
    min_y: f64,
    step: f64,
    nx: usize,
    ny: usize,
    cell_z: Vec<Option<f64>>,
    cell_in_region: Vec<bool>,
    min_region_z: f64,
    max_region_z: f64,
}

/// Detect conformal non-planar top regions, trim overlapping planar bulk, and generate
/// trailing non-planar [`ExtrusionRole::TopSurface`] layers for a single prepared object mesh.
pub(crate) fn apply_conformal_top_to_object_layers(
    prepared_mesh: &TriangleMesh,
    planar_layers: &mut Vec<SlicedLayer>,
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
) -> Result<Vec<SlicedLayer>, SliceError> {
    if !config.non_planar.enabled || config.non_planar.mode != NonPlanarMode::ConformalTop {
        return Ok(Vec::new());
    }
    if !non_planar_params_sane(config) {
        return Ok(Vec::new());
    }

    let Some(analysis) =
        analyze_conformal_regions(prepared_mesh, planar_layers, config, z_shift_mm)?
    else {
        return Ok(Vec::new());
    };

    trim_planar_layers_for_conformal(&analysis, planar_layers, config, object_id, z_shift_mm)?;

    let planar_obstructions =
        collect_planar_obstructions(&analysis, planar_layers, config, object_id, z_shift_mm);
    let start_idx = planar_layers.len();
    generate_conformal_layers(
        &analysis,
        &planar_obstructions,
        config,
        object_id,
        z_shift_mm,
        start_idx,
    )
}

/// Shift every layer's `z_top_mm` and any per-vertex `point_z_mm` by `z_shift_mm`.
pub(crate) fn shift_conformal_layers_z(layers: &mut [SlicedLayer], z_shift_mm: f64) {
    if z_shift_mm.abs() <= 1e-9 {
        return;
    }
    for layer in layers {
        layer.z_top_mm += z_shift_mm;
        for path in &mut layer.paths {
            for z in &mut path.point_z_mm {
                *z += z_shift_mm;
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

fn analyze_conformal_regions(
    mesh: &TriangleMesh,
    planar_layers: &[SlicedLayer],
    config: &PrintConfig,
    z_shift_mm: f64,
) -> Result<Option<ConformalAnalysis>, SliceError> {
    let sampler = MeshTopSurfaceSampler::new(mesh);
    let Some(aabb) = sampler.aabb() else {
        return Ok(None);
    };

    let np = &config.non_planar;
    let span_x = (aabb.max.x - aabb.min.x).max(0.1);
    let span_y = (aabb.max.y - aabb.min.y).max(0.1);
    let step = (span_x / 180.0)
        .max(span_y / 180.0)
        .max(np.chord_length_mm.clamp(0.45, 1.0));
    let nx = ((span_x / step).ceil() as usize).clamp(1, 200);
    let ny = ((span_y / step).ceil() as usize).clamp(1, 200);
    let total = nx.saturating_mul(ny);

    let mut samples: Vec<Option<TopSurfaceSample>> = Vec::with_capacity(total);
    let mut cell_z: Vec<Option<f64>> = Vec::with_capacity(total);
    for gy in 0..ny {
        let cy = aabb.min.y + ((gy as f64) + 0.5) * step;
        for gx in 0..nx {
            let cx = aabb.min.x + ((gx as f64) + 0.5) * step;
            let s = sampler.sample_at(cx, cy);
            cell_z.push(s.map(|v| v.z_mm));
            samples.push(s);
        }
    }

    let r_relief_mm = 2.5_f64;
    let k_relief = ((r_relief_mm / step).ceil() as isize).max(1);
    let tan_clear = np.nozzle_clearance_deg.clamp(1.0, 85.0).to_radians().tan();
    let r_peak_mm = (np.nozzle_tip_clearance_mm / tan_clear).clamp(3.0, 8.0);
    let k_peak = ((r_peak_mm / step).ceil() as isize).max(1);

    let mut accepted = vec![false; total];
    let mut valid_footprint_polys: Vec<Polygon> = Vec::new();
    let mut accepted_polys: Vec<Polygon> = Vec::new();

    for gy in 0..ny {
        let cy = aabb.min.y + ((gy as f64) + 0.5) * step;
        for gx in 0..nx {
            let idx = gy * nx + gx;
            let Some(Some(s)) = samples.get(idx).copied() else {
                continue;
            };
            let cx = aabb.min.x + ((gx as f64) + 0.5) * step;
            valid_footprint_polys.push(cell_square_polygon(cx, cy, step)?);

            if !s.slope_deg.is_finite() || s.slope_deg > np.max_slope_deg {
                continue;
            }
            if !sampler.is_cone_clear(
                cx,
                cy,
                s.z_mm,
                np.nozzle_clearance_deg,
                np.nozzle_tip_clearance_mm,
            ) {
                continue;
            }

            let (rel_min, rel_max) = window_z_minmax(
                &cell_z,
                nx,
                ny,
                gx as isize,
                gy as isize,
                k_relief,
                step,
                r_relief_mm,
            );
            if rel_max - rel_min <= 0.05 {
                continue;
            }

            let (pv_min, pv_max) = window_z_minmax(
                &cell_z,
                nx,
                ny,
                gx as isize,
                gy as isize,
                k_peak,
                step,
                r_peak_mm,
            );
            if pv_max - pv_min > np.nozzle_tip_clearance_mm + 1e-6 {
                continue;
            }

            if let Some(slot) = accepted.get_mut(idx) {
                *slot = true;
            }
        }
    }

    // Keep only connected seed components whose area could meet min_region_area_mm2,
    // then grow smoothly into adjacent cone-clear rim cells (up to 4.5 mm) so flush
    // rim-bounded tops extend cleanly to the part boundary without leaving standing walls.
    let mut validated_seeds = vec![false; total];
    let mut visited = vec![false; total];
    let cell_area = step * step;
    for start in 0..total {
        if !accepted.get(start).copied().unwrap_or(false)
            || visited.get(start).copied().unwrap_or(true)
        {
            continue;
        }
        let mut comp = Vec::new();
        let mut queue = VecDeque::new();
        queue.push_back(start);
        if let Some(v) = visited.get_mut(start) {
            *v = true;
        }
        while let Some(cur) = queue.pop_front() {
            comp.push(cur);
            let cx_i = cur % nx;
            let cy_i = cur / nx;
            let neighbors = [
                (cx_i > 0).then(|| cur - 1),
                (cx_i + 1 < nx).then(|| cur + 1),
                (cy_i > 0).then(|| cur - nx),
                (cy_i + 1 < ny).then(|| cur + nx),
            ];
            for nb_opt in neighbors.into_iter().flatten() {
                if accepted.get(nb_opt).copied().unwrap_or(false)
                    && !visited.get(nb_opt).copied().unwrap_or(true)
                {
                    if let Some(v) = visited.get_mut(nb_opt) {
                        *v = true;
                    }
                    queue.push_back(nb_opt);
                }
            }
        }

        // Allow slight margin before exact polygon area filtering.
        if (comp.len() as f64) * cell_area < np.min_region_area_mm2 * 0.5 {
            continue;
        }
        for idx in comp {
            if let Some(slot) = validated_seeds.get_mut(idx) {
                *slot = true;
            }
        }
    }

    let max_rim_steps = (4.5 / step).ceil() as usize;
    let max_step_dz = step * np.max_slope_deg.clamp(1.0, 60.0).to_radians().tan() + 0.08;
    let mut rim_dist = vec![usize::MAX; total];
    let mut rim_queue = VecDeque::new();
    for idx in 0..total {
        if validated_seeds.get(idx).copied().unwrap_or(false) {
            if let Some(d) = rim_dist.get_mut(idx) {
                *d = 0;
            }
            rim_queue.push_back(idx);
        }
    }
    while let Some(cur) = rim_queue.pop_front() {
        let cur_dist = rim_dist.get(cur).copied().unwrap_or(usize::MAX);
        if cur_dist >= max_rim_steps {
            continue;
        }
        let Some(cur_z) = cell_z.get(cur).copied().flatten() else {
            continue;
        };
        let cx_i = cur % nx;
        let cy_i = cur / nx;
        let neighbors = [
            (cx_i > 0).then(|| cur - 1),
            (cx_i + 1 < nx).then(|| cur + 1),
            (cy_i > 0).then(|| cur - nx),
            (cy_i + 1 < ny).then(|| cur + nx),
        ];
        for nb_opt in neighbors.into_iter().flatten() {
            if rim_dist.get(nb_opt).copied().unwrap_or(0) <= cur_dist + 1 {
                continue;
            }
            let Some(Some(nb_s)) = samples.get(nb_opt).copied() else {
                continue;
            };
            if !nb_s.slope_deg.is_finite()
                || nb_s.slope_deg > np.max_slope_deg
                || (nb_s.z_mm - cur_z).abs() > max_step_dz
            {
                continue;
            }
            let gx = nb_opt % nx;
            let gy = nb_opt / nx;
            let nx_mm = aabb.min.x + ((gx as f64) + 0.5) * step;
            let ny_mm = aabb.min.y + ((gy as f64) + 0.5) * step;
            if !sampler.is_cone_clear(
                nx_mm,
                ny_mm,
                nb_s.z_mm,
                np.nozzle_clearance_deg,
                np.nozzle_tip_clearance_mm,
            ) {
                continue;
            }
            let (pv_min, pv_max) = window_z_minmax(
                &cell_z,
                nx,
                ny,
                gx as isize,
                gy as isize,
                k_peak,
                step,
                r_peak_mm,
            );
            if pv_max - pv_min > np.nozzle_tip_clearance_mm + 1e-6 {
                continue;
            }
            if let Some(d) = rim_dist.get_mut(nb_opt) {
                *d = cur_dist + 1;
            }
            if let Some(slot) = validated_seeds.get_mut(nb_opt) {
                *slot = true;
            }
            rim_queue.push_back(nb_opt);
        }
    }

    let mut min_ext_z = f64::INFINITY;
    let mut max_ext_z = f64::NEG_INFINITY;
    for idx in 0..total {
        if !validated_seeds.get(idx).copied().unwrap_or(false) {
            continue;
        }
        let gx = idx % nx;
        let gy = idx / nx;
        let cx = aabb.min.x + ((gx as f64) + 0.5) * step;
        let cy = aabb.min.y + ((gy as f64) + 0.5) * step;
        accepted_polys.push(cell_square_polygon(cx, cy, step)?);
        if let Some(Some(z)) = cell_z.get(idx).copied() {
            min_ext_z = min_ext_z.min(z);
            max_ext_z = max_ext_z.max(z);
        }
    }

    if accepted_polys.is_empty() || !min_ext_z.is_finite() {
        return Ok(None);
    }

    let raw_union = union_polygons(&accepted_polys)?;
    if raw_union.is_empty() {
        return Ok(None);
    }

    // Morphological smooth (round open/close) to eliminate grid stair-stepping,
    // expanding slightly by half a cell before clipping to the exact mesh slice boundary.
    let smooth_r_nm = mm_to_nm(0.55 * step)?;
    let expanded = offset(
        &raw_union,
        smooth_r_nm,
        JoinType::Round {
            arc_tolerance_nm: mm_to_nm(0.05)?,
        },
    )?;

    let mut slice_polys = Vec::new();
    for l in planar_layers {
        let z_eff = l.z_top_mm - z_shift_mm;
        if z_eff >= min_ext_z - 0.25 && z_eff <= max_ext_z + 0.25 {
            slice_polys.extend(l.slice_regions.iter().cloned());
        }
    }
    let clipped = if !slice_polys.is_empty() {
        let slice_union = layercraft_clip::union(&slice_polys)?;
        intersection(&expanded, &slice_union)?
    } else {
        let smoothed = offset(
            &expanded,
            -smooth_r_nm,
            JoinType::Round {
                arc_tolerance_nm: mm_to_nm(0.05)?,
            },
        )?;
        let footprint = union_polygons(&valid_footprint_polys)?;
        if footprint.is_empty() {
            smoothed
        } else {
            intersection(&smoothed, &footprint)?
        }
    };

    let simp_nm = mm_to_nm(0.08)?;
    let mut regions = Vec::new();
    for ex in clipped {
        if ex.area_mm2() < np.min_region_area_mm2 {
            continue;
        }
        let outer = simplify(&ex.outer, simp_nm);
        if outer.points.len() < 3 {
            continue;
        }
        let holes = ex
            .holes
            .into_iter()
            .map(|h| simplify(&h, simp_nm))
            .filter(|h| h.points.len() >= 3 && h.area_mm2().abs() >= 0.25)
            .collect();
        let cleaned = ExPolygon::new(outer, holes);
        if cleaned.area_mm2() >= np.min_region_area_mm2 {
            regions.push(cleaned);
        }
    }

    if regions.is_empty() {
        return Ok(None);
    }

    // Mark grid cells inside the final conformal polygons and measure exact Z bounds.
    let mut cell_in_region = vec![false; total];
    let mut min_region_z = f64::INFINITY;
    let mut max_region_z = f64::NEG_INFINITY;
    for gy in 0..ny {
        let cy = aabb.min.y + ((gy as f64) + 0.5) * step;
        for gx in 0..nx {
            let idx = gy * nx + gx;
            let Some(z) = cell_z.get(idx).copied().flatten() else {
                continue;
            };
            let cx = aabb.min.x + ((gx as f64) + 0.5) * step;
            let Ok(pt) = Point2::from_mm(cx, cy) else {
                continue;
            };
            if regions.iter().any(|r| r.contains_point(pt)) {
                if let Some(slot) = cell_in_region.get_mut(idx) {
                    *slot = true;
                }
                min_region_z = min_region_z.min(z);
                max_region_z = max_region_z.max(z);
            }
        }
    }

    if !min_region_z.is_finite() || !max_region_z.is_finite() {
        return Ok(None);
    }

    Ok(Some(ConformalAnalysis {
        sampler,
        regions,
        min_x: aabb.min.x,
        min_y: aabb.min.y,
        step,
        nx,
        ny,
        cell_z,
        cell_in_region,
        min_region_z,
        max_region_z,
    }))
}

#[allow(clippy::too_many_arguments)]
fn window_z_minmax(
    cell_z: &[Option<f64>],
    nx: usize,
    ny: usize,
    gx: isize,
    gy: isize,
    k: isize,
    step: f64,
    radius_mm: f64,
) -> (f64, f64) {
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let r2 = radius_mm * radius_mm + 1e-9;
    let y0 = (gy - k).max(0) as usize;
    let y1 = (gy + k).min((ny - 1) as isize) as usize;
    let x0 = (gx - k).max(0) as usize;
    let x1 = (gx + k).min((nx - 1) as isize) as usize;
    for ny_i in y0..=y1 {
        let dy = ((ny_i as isize - gy) as f64) * step;
        for nx_i in x0..=x1 {
            let dx = ((nx_i as isize - gx) as f64) * step;
            if dx * dx + dy * dy > r2 {
                continue;
            }
            if let Some(Some(z)) = cell_z.get(ny_i * nx + nx_i).copied() {
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }
        }
    }
    if min_z.is_finite() && max_z.is_finite() {
        (min_z, max_z)
    } else {
        (0.0, 0.0)
    }
}

fn cell_square_polygon(cx: f64, cy: f64, step: f64) -> Result<Polygon, SliceError> {
    let half = 0.5 * step;
    let pts = vec![
        Point2::from_mm(cx - half, cy - half)?,
        Point2::from_mm(cx + half, cy - half)?,
        Point2::from_mm(cx + half, cy + half)?,
        Point2::from_mm(cx - half, cy + half)?,
    ];
    Ok(Polygon::new(pts))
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
) -> Result<(), SliceError> {
    let shell_thickness =
        (config.non_planar.conformal_layers as f64) * config.process.layer_height_mm;
    let z_cutoff_min = analysis.min_region_z - shell_thickness + 0.02;

    let mut emptied_by_trim = vec![false; planar_layers.len()];

    for (layer_idx, layer) in planar_layers.iter_mut().enumerate() {
        let z_eff = layer.z_top_mm - z_shift_mm;
        if z_eff <= z_cutoff_min {
            continue;
        }

        let mut trim_cells = Vec::new();
        for gy in 0..analysis.ny {
            let cy = analysis.min_y + ((gy as f64) + 0.5) * analysis.step;
            for gx in 0..analysis.nx {
                let idx = gy * analysis.nx + gx;
                if !analysis.cell_in_region.get(idx).copied().unwrap_or(false) {
                    continue;
                }
                let Some(z_top) = analysis.cell_z.get(idx).copied().flatten() else {
                    continue;
                };
                if z_eff > z_top - shell_thickness + 0.02 {
                    let cx = analysis.min_x + ((gx as f64) + 0.5) * analysis.step;
                    trim_cells.push(cell_square_polygon(cx, cy, analysis.step)?);
                }
            }
        }
        if trim_cells.is_empty() {
            continue;
        }
        let trim_union = union_polygons(&trim_cells)?;
        let trim_expanded = offset(
            &trim_union,
            mm_to_nm(0.5 * analysis.step)?,
            JoinType::Square,
        )?;
        let region_expanded = offset(&analysis.regions, mm_to_nm(0.05)?, JoinType::Square)?;
        let trim_mask = intersection(&trim_expanded, &region_expanded)?;
        if trim_mask.is_empty() {
            continue;
        }

        let had_paths = !layer.paths.is_empty();
        let old_paths = std::mem::take(&mut layer.paths);
        let mut new_paths = Vec::with_capacity(old_paths.len());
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
            new_paths.extend(trim_path_against_mask(path, &trim_mask)?);
        }
        layer.paths = new_paths;
        if had_paths
            && layer.paths.is_empty()
            && let Some(flag) = emptied_by_trim.get_mut(layer_idx)
        {
            *flag = true;
        }
    }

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

    let min_len_mm = (0.25 * path.width_mm).max(0.05);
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
    points: Vec<(f64, f64, f64)>,
    cells: Vec<Vec<usize>>,
}

impl PlanarObstructionGrid {
    fn is_clear(
        &self,
        vx: f64,
        vy: f64,
        vz: f64,
        clearance_deg: f64,
        tip_clearance_mm: f64,
    ) -> bool {
        let eps = 0.02;
        if self.points.is_empty() || self.max_z <= vz + eps {
            return true;
        }
        let clamped = clearance_deg.clamp(0.5, 89.5);
        let tip_clear = tip_clearance_mm.max(0.0);
        let tan_tip = clamped.to_radians().tan();
        let tan_shroud = (clamped * 0.5).clamp(0.5, 89.5).to_radians().tan();
        let max_dz = (self.max_z - vz).max(0.0);
        let max_r = if max_dz <= tip_clear {
            max_dz / tan_tip
        } else {
            tip_clear / tan_tip + (max_dz - tip_clear) / tan_shroud
        };

        let gx0 = (((vx - max_r - self.min_x) / self.cell_size).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let gx1 = (((vx + max_r - self.min_x) / self.cell_size).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let gy0 = (((vy - max_r - self.min_y) / self.cell_size).floor() as isize)
            .clamp(0, (self.ny - 1) as isize) as usize;
        let gy1 = (((vy + max_r - self.min_y) / self.cell_size).floor() as isize)
            .clamp(0, (self.ny - 1) as isize) as usize;

        for gy in gy0..=gy1 {
            for gx in gx0..=gx1 {
                let Some(cell) = self.cells.get(gy * self.nx + gx) else {
                    continue;
                };
                for &p_idx in cell {
                    let Some(&(px, py, pz)) = self.points.get(p_idx) else {
                        continue;
                    };
                    let dz = pz - vz;
                    if dz <= eps {
                        continue;
                    }
                    let r = (px - vx).hypot(py - vy);
                    let r_cone = if dz <= tip_clear {
                        dz / tan_tip
                    } else {
                        tip_clear / tan_tip + (dz - tip_clear) / tan_shroud
                    };
                    if r < r_cone - 1e-4 {
                        return false;
                    }
                }
            }
        }
        true
    }
}

fn collect_planar_obstructions(
    analysis: &ConformalAnalysis,
    planar_layers: &[SlicedLayer],
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
) -> PlanarObstructionGrid {
    let shell_thickness =
        (config.non_planar.conformal_layers as f64) * config.process.layer_height_mm;
    let min_relevant_z = analysis.min_region_z + z_shift_mm - shell_thickness - 0.1;

    let mut points = Vec::new();
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;

    for layer in planar_layers {
        if layer.z_top_mm <= min_relevant_z {
            continue;
        }
        let pz = layer.z_top_mm;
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
                let dist = a.distance_mm(b);
                let steps = (dist / 0.4).ceil().max(1.0) as usize;
                let (ax, ay) = a.to_mm();
                let (bx, by) = b.to_mm();
                for s in 0..=steps {
                    if s == 0 && i > 0 {
                        continue;
                    }
                    let t = (s as f64) / (steps as f64);
                    let px = ax + t * (bx - ax);
                    let py = ay + t * (by - ay);
                    min_x = min_x.min(px);
                    min_y = min_y.min(py);
                    max_x = max_x.max(px);
                    max_y = max_y.max(py);
                    max_z = max_z.max(pz);
                    points.push((px, py, pz));
                }
            }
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
    let cell_size = (span_x / 64.0).max(span_y / 64.0).max(1.5);
    let nx = ((span_x / cell_size).ceil() as usize).clamp(1, 64);
    let ny = ((span_y / cell_size).ceil() as usize).clamp(1, 64);
    let mut cells = vec![Vec::new(); nx.saturating_mul(ny)];
    for (idx, &(px, py, _)) in points.iter().enumerate() {
        let gx = (((px - min_x) / cell_size).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
        let gy = (((py - min_y) / cell_size).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
        if let Some(cell) = cells.get_mut(gy * nx + gx) {
            cell.push(idx);
        }
    }

    PlanarObstructionGrid {
        min_x,
        min_y,
        cell_size,
        nx,
        ny,
        max_z,
        points,
        cells,
    }
}

fn generate_conformal_layers(
    analysis: &ConformalAnalysis,
    planar_obstructions: &PlanarObstructionGrid,
    config: &PrintConfig,
    object_id: Option<u64>,
    z_shift_mm: f64,
    start_layer_idx: usize,
) -> Result<Vec<SlicedLayer>, SliceError> {
    let n_conf = config.non_planar.conformal_layers as usize;
    let h_nom = config.process.layer_height_mm;
    let solid_w = config.process.solid_infill_width_mm;
    let solid_spacing = stadium_spacing_mm(solid_w, h_nom);
    let top_speed = config.process.effective_top_surface_speed_mm_s();
    let chord_mm = config.non_planar.chord_length_mm.max(0.05);

    let mut out = Vec::with_capacity(n_conf);
    for k in 0..n_conf {
        let rev_k = n_conf - 1 - k;
        let z_offset = -((rev_k as f64) * h_nom) + z_shift_mm;
        let hatch_angle = if rev_k.is_multiple_of(2) {
            FRAC_PI_4
        } else {
            -FRAC_PI_4
        };

        let mut layer_paths = Vec::new();
        for region in &analysis.regions {
            // 1. Outer & hole conformal contours.
            let contour_inset = offset(
                std::slice::from_ref(region),
                mm_to_nm(-0.5 * solid_w)?,
                JoinType::Round {
                    arc_tolerance_nm: mm_to_nm(0.04)?,
                },
            )?;
            let contours = if contour_inset.is_empty() {
                std::slice::from_ref(region)
            } else {
                contour_inset.as_slice()
            };

            for ex in contours {
                layer_paths.extend(build_non_planar_paths(
                    &analysis.sampler,
                    planar_obstructions,
                    config,
                    &ex.outer.points,
                    true,
                    chord_mm,
                    z_offset,
                    h_nom,
                    solid_w,
                    top_speed,
                    object_id,
                )?);
                for hole in &ex.holes {
                    layer_paths.extend(build_non_planar_paths(
                        &analysis.sampler,
                        planar_obstructions,
                        config,
                        &hole.points,
                        true,
                        chord_mm,
                        z_offset,
                        h_nom,
                        solid_w,
                        top_speed,
                        object_id,
                    )?);
                }
            }

            // 2. Monotonic scanlines clipped inside the conformal region.
            let infill_inset = offset(
                std::slice::from_ref(region),
                mm_to_nm(-0.9 * solid_w)?,
                JoinType::Round {
                    arc_tolerance_nm: mm_to_nm(0.04)?,
                },
            )?;
            let hatch_target = if infill_inset.is_empty() {
                contours
            } else {
                infill_inset.as_slice()
            };
            let hatched = generate_rectilinear_hatch(
                hatch_target,
                hatch_angle,
                solid_spacing,
                0.0,
                true,
                ExtrusionRole::TopSurface,
                solid_w,
                h_nom,
                top_speed,
                1.0,
            )?;
            for hp in hatched {
                layer_paths.extend(build_non_planar_paths(
                    &analysis.sampler,
                    planar_obstructions,
                    config,
                    &hp.points,
                    false,
                    chord_mm,
                    z_offset,
                    h_nom,
                    solid_w,
                    top_speed,
                    object_id,
                )?);
            }
        }

        if layer_paths.is_empty() {
            continue;
        }
        let layer_idx = start_layer_idx + out.len();
        let (fan_percent, estimated_time_s) =
            apply_flow_and_cooling(layer_idx, &mut layer_paths, config);
        out.push(SlicedLayer {
            index: layer_idx,
            z_top_mm: analysis.max_region_z + z_offset,
            height_mm: h_nom,
            slice_regions: analysis.regions.clone(),
            paths: layer_paths,
            fan_percent,
            estimated_time_s,
            object_id: None,
        });
    }

    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn build_non_planar_paths(
    sampler: &MeshTopSurfaceSampler,
    planar_obstructions: &PlanarObstructionGrid,
    config: &PrintConfig,
    points: &[Point2],
    closed: bool,
    chord_mm: f64,
    z_offset_mm: f64,
    nominal_height_mm: f64,
    width_mm: f64,
    speed_mm_s: f64,
    object_id: Option<u64>,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if points.len() < 2 || (closed && points.len() < 3) {
        return Ok(Vec::new());
    }

    let sub_pts = subdivide_polyline(points, closed, chord_mm)?;
    if sub_pts.len() < 2 || (closed && sub_pts.len() < 3) {
        return Ok(Vec::new());
    }

    let mut valid_verts: Vec<Option<(Point2, f64, f64)>> = Vec::with_capacity(sub_pts.len());
    let mut all_clear = true;
    for &pt in &sub_pts {
        let (xmm, ymm) = pt.to_mm();
        let Some(sample) = sample_surface_with_fallback(sampler, xmm, ymm) else {
            all_clear = false;
            valid_verts.push(None);
            continue;
        };
        let vz = sample.z_mm + z_offset_mm;
        if !planar_obstructions.is_clear(
            xmm,
            ymm,
            vz,
            config.non_planar.nozzle_clearance_deg,
            config.non_planar.nozzle_tip_clearance_mm,
        ) {
            all_clear = false;
            valid_verts.push(None);
            continue;
        }
        let cos_slope = sample.normal[2].clamp(0.25, 1.0);
        let local_h = (nominal_height_mm * cos_slope).max(0.02);
        valid_verts.push(Some((pt, vz, local_h)));
    }

    if all_clear {
        let mut pts = Vec::with_capacity(valid_verts.len());
        let mut zs = Vec::with_capacity(valid_verts.len());
        let mut hs = Vec::with_capacity(valid_verts.len());
        for (pt, vz, local_h) in valid_verts.into_iter().flatten() {
            pts.push(pt);
            zs.push(vz);
            hs.push(local_h);
        }
        return Ok(vec![ExtrusionPath {
            role: ExtrusionRole::TopSurface,
            width_mm,
            point_widths_mm: Vec::new(),
            height_mm: nominal_height_mm,
            speed_mm_s,
            flow_ratio: 1.0,
            points: pts,
            closed,
            object_id,
            fan_percent: None,
            point_z_mm: zs,
            point_heights_mm: hs,
        }]);
    }

    // Split around any obstructed vertices so we never emit a colliding move.
    let mut runs: Vec<Vec<(Point2, f64, f64)>> = Vec::new();
    let mut cur: Vec<(Point2, f64, f64)> = Vec::new();
    for entry in valid_verts {
        if let Some(v) = entry {
            cur.push(v);
        } else if cur.len() >= 2 {
            runs.push(std::mem::take(&mut cur));
        } else {
            cur.clear();
        }
    }
    if cur.len() >= 2 {
        runs.push(cur);
    }
    if closed
        && runs.len() >= 2
        && let (Some(first), Some(last)) = (runs.first(), runs.last())
        && let (Some((fp, _, _)), Some((lp, _, _))) = (first.first(), last.last())
        && fp.distance_mm(*lp) <= chord_mm + 0.05
    {
        let first_run = runs.remove(0);
        if let Some(last_run) = runs.last_mut() {
            last_run.extend(first_run);
        }
    }

    let mut out = Vec::with_capacity(runs.len());
    for run in runs {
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
        out.push(ExtrusionPath {
            role: ExtrusionRole::TopSurface,
            width_mm,
            point_widths_mm: Vec::new(),
            height_mm: nominal_height_mm,
            speed_mm_s,
            flow_ratio: 1.0,
            points: pts,
            closed: false,
            object_id,
            fan_percent: None,
            point_z_mm: zs,
            point_heights_mm: hs,
        });
    }
    Ok(out)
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
    sampler: &MeshTopSurfaceSampler,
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
            apply_conformal_top_to_object_layers(&mesh, &mut layers, &bad, None, 0.0)
                .unwrap()
                .is_empty()
        );

        let empty = TriangleMesh::default();
        let mut ok_cfg = PrintConfig::default();
        ok_cfg.non_planar.enabled = true;
        assert!(
            apply_conformal_top_to_object_layers(&empty, &mut layers, &ok_cfg, None, 0.0)
                .unwrap()
                .is_empty()
        );
    }
}
