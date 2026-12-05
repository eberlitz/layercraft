//! Conformal non-planar top-surface detection, planar bulk trimming, and 3D toolpath generation.

use std::collections::VecDeque;
use std::f64::consts::FRAC_PI_4;

use layercraft_clip::{
    JoinType, clip_polylines_difference, difference, intersection, offset, simplify,
};
use layercraft_config::{NonPlanarMode, PrintConfig};
use layercraft_geom::{ExPolygon, Point2, Polygon, TriangleMesh, mm_to_nm};
use layercraft_mesh::{TopSurfaceHeightfield, TopSurfaceSample};

use crate::{
    ExtrusionPath, ExtrusionRole, SliceError, SlicedLayer, apply_flow_and_cooling,
    generate_rectilinear_hatch, stadium_spacing_mm,
};

/// One Z-banded set of conformal non-planar top layers anchored after a planar ceiling.
pub(crate) struct ConformalBand {
    /// Planar Z ceiling (`z_top_mm - z_shift_mm`) immediately after which these layers interleave.
    pub(crate) z_band_hi_eff: f64,
    /// Ordered conformal layers (`ExtrusionRole::TopSurface`) for this band.
    pub(crate) layers: Vec<SlicedLayer>,
}

#[derive(Debug, Clone, Copy)]
struct ZBandSpec {
    z_lo: f64,
    z_hi: f64,
    is_trailing_single: bool,
}

struct AnalyzedBand {
    z_band_hi_eff: f64,
    regions: Vec<ExPolygon>,
    min_region_z: f64,
    max_region_z: f64,
}

struct ConformalAnalysis {
    sampler: TopSurfaceHeightfield,
    min_x: f64,
    min_y: f64,
    step: f64,
    nx: usize,
    ny: usize,
    cell_z: Vec<Option<f64>>,
    has_surface_mask: Vec<bool>,
    cell_in_region: Vec<bool>,
    all_regions: Vec<ExPolygon>,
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
    if !config.non_planar.enabled || config.non_planar.mode != NonPlanarMode::ConformalTop {
        return Ok(Vec::new());
    }
    if !non_planar_params_sane(config) || planar_layers.is_empty() {
        return Ok(Vec::new());
    }

    let Some(analysis) =
        analyze_conformal_regions(prepared_mesh, planar_layers, config, z_shift_mm)?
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

    let mut out_bands = Vec::with_capacity(analysis.bands.len());
    let mut prior_conformal_layers: Vec<SlicedLayer> = Vec::new();
    for band in &analysis.bands {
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
            config,
            object_id,
            z_shift_mm,
        );
        let layers = generate_conformal_layers_for_band(
            &analysis.sampler,
            band,
            &planar_obstructions,
            config,
            object_id,
            z_shift_mm,
            planar_end_idx + 1,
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

fn analyze_conformal_regions(
    mesh: &TriangleMesh,
    planar_layers: &[SlicedLayer],
    config: &PrintConfig,
    z_shift_mm: f64,
) -> Result<Option<ConformalAnalysis>, SliceError> {
    let sampler = TopSurfaceHeightfield::rasterize(mesh);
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
    let mut has_surface_mask = vec![false; total];
    for gy in 0..ny {
        let cy = aabb.min.y + ((gy as f64) + 0.5) * step;
        for gx in 0..nx {
            let cx = aabb.min.x + ((gx as f64) + 0.5) * step;
            let s = sampler.sample_at(cx, cy);
            if s.is_some()
                && let Some(slot) = has_surface_mask.get_mut(gy * nx + gx)
            {
                *slot = true;
            }
            cell_z.push(s.map(|v| v.z_mm));
            samples.push(s);
        }
    }

    let r_relief_mm = 2.5_f64;
    let k_relief = ((r_relief_mm / step).ceil() as isize).max(1);
    let neighbor_slope_cap_deg = (np.max_slope_deg + 10.0).clamp(1.0, 75.0);
    let tan_smooth_jump = neighbor_slope_cap_deg.to_radians().tan();

    let mut qualifying = vec![false; total];
    let mut qual_min_z = f64::INFINITY;
    let mut qual_max_z = f64::NEG_INFINITY;

    for gy in 0..ny {
        for gx in 0..nx {
            let idx = gy * nx + gx;
            let Some(Some(s)) = samples.get(idx).copied() else {
                continue;
            };
            if !s.slope_deg.is_finite() || s.slope_deg > np.max_slope_deg {
                continue;
            }
            let (rel_min, rel_max, any_sloped_nb) = smooth_window_z_minmax(
                &samples,
                nx,
                ny,
                gx as isize,
                gy as isize,
                k_relief,
                step,
                r_relief_mm,
                s.z_mm,
                neighbor_slope_cap_deg,
                tan_smooth_jump,
            );
            if rel_max - rel_min <= 0.05 || (s.slope_deg <= 0.5 && !any_sloped_nb) {
                continue;
            }
            if let Some(slot) = qualifying.get_mut(idx) {
                *slot = true;
            }
            qual_min_z = qual_min_z.min(s.z_mm);
            qual_max_z = qual_max_z.max(s.z_mm);
        }
    }

    if !qual_min_z.is_finite() || !qual_max_z.is_finite() {
        return Ok(None);
    }

    let planar_z_eff: Vec<f64> = planar_layers
        .iter()
        .map(|l| l.z_top_mm - z_shift_mm)
        .collect();
    let shell_thickness = (np.conformal_layers as f64) * config.process.layer_height_mm;
    let band_specs = partition_z_bands(
        qual_min_z,
        qual_max_z,
        &planar_z_eff,
        np.nozzle_tip_clearance_mm,
        shell_thickness,
    );
    if band_specs.is_empty() {
        return Ok(None);
    }

    let cell_area = step * step;
    let max_rim_steps = (4.5 / step).ceil() as usize;
    let max_step_dz = step * np.max_slope_deg.clamp(1.0, 60.0).to_radians().tan() + 0.08;
    let smooth_r_nm = mm_to_nm(0.55 * step)?;
    let round_arc_nm = mm_to_nm(0.05)?;
    let simp_nm = mm_to_nm(0.08)?;

    let mut footprint_cache: Option<Vec<ExPolygon>> = None;
    let mut global_cell_in_region = vec![false; total];
    let mut global_min_region_z = f64::INFINITY;
    let mut analyzed_bands = Vec::with_capacity(band_specs.len());
    let mut all_regions = Vec::new();

    for (band_idx, spec) in band_specs.iter().enumerate() {
        let in_band_z = |z: f64| -> bool {
            if band_idx == 0 || spec.is_trailing_single {
                z >= spec.z_lo - 1e-6 && z <= spec.z_hi + 1e-6
            } else {
                z > spec.z_lo + 1e-6 && z <= spec.z_hi + 1e-6
            }
        };

        let mut band_accepted = vec![false; total];
        for gy in 0..ny {
            for gx in 0..nx {
                let idx = gy * nx + gx;
                if !qualifying.get(idx).copied().unwrap_or(false) {
                    continue;
                }
                let Some(z_mm) = cell_z.get(idx).copied().flatten() else {
                    continue;
                };
                if !in_band_z(z_mm) {
                    continue;
                }
                if heightfield_cone_clear(
                    &cell_z,
                    nx,
                    ny,
                    gx as isize,
                    gy as isize,
                    z_mm,
                    spec.z_hi,
                    step,
                    np.nozzle_clearance_deg,
                    np.nozzle_tip_clearance_mm,
                ) && let Some(slot) = band_accepted.get_mut(idx)
                {
                    *slot = true;
                }
            }
        }

        // Keep only connected seed components whose area could meet min_region_area_mm2,
        // then grow smoothly into adjacent cone-clear rim cells inside this Z band.
        let mut band_mask = vec![false; total];
        let mut visited = vec![false; total];
        for start in 0..total {
            if !band_accepted.get(start).copied().unwrap_or(false)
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
                    if band_accepted.get(nb_opt).copied().unwrap_or(false)
                        && !visited.get(nb_opt).copied().unwrap_or(true)
                    {
                        if let Some(v) = visited.get_mut(nb_opt) {
                            *v = true;
                        }
                        queue.push_back(nb_opt);
                    }
                }
            }

            if (comp.len() as f64) * cell_area < np.min_region_area_mm2 * 0.5 {
                continue;
            }
            for idx in comp {
                if let Some(slot) = band_mask.get_mut(idx) {
                    *slot = true;
                }
            }
        }

        let mut rim_dist = vec![usize::MAX; total];
        let mut rim_queue = VecDeque::new();
        for idx in 0..total {
            if band_mask.get(idx).copied().unwrap_or(false) {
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
                    || !in_band_z(nb_s.z_mm)
                {
                    continue;
                }
                let gx = nb_opt % nx;
                let gy = nb_opt / nx;
                if !heightfield_cone_clear(
                    &cell_z,
                    nx,
                    ny,
                    gx as isize,
                    gy as isize,
                    nb_s.z_mm,
                    spec.z_hi,
                    step,
                    np.nozzle_clearance_deg,
                    np.nozzle_tip_clearance_mm,
                ) {
                    continue;
                }
                if let Some(d) = rim_dist.get_mut(nb_opt) {
                    *d = cur_dist + 1;
                }
                if let Some(slot) = band_mask.get_mut(nb_opt) {
                    *slot = true;
                }
                rim_queue.push_back(nb_opt);
            }
        }

        let mut band_min_ext_z = f64::INFINITY;
        let mut band_max_ext_z = f64::NEG_INFINITY;
        for (idx, &in_b) in band_mask.iter().enumerate() {
            if in_b && let Some(Some(z)) = cell_z.get(idx).copied() {
                band_min_ext_z = band_min_ext_z.min(z);
                band_max_ext_z = band_max_ext_z.max(z);
            }
        }
        if !band_min_ext_z.is_finite() {
            continue;
        }

        let raw_union = grid_mask_to_expolygons(&band_mask, nx, ny, aabb.min.x, aabb.min.y, step)?;
        if raw_union.is_empty() {
            continue;
        }

        let expanded = offset(
            &raw_union,
            smooth_r_nm,
            JoinType::Round {
                arc_tolerance_nm: round_arc_nm,
            },
        )?;

        let mut slice_polys = Vec::new();
        for l in planar_layers {
            let z_eff = l.z_top_mm - z_shift_mm;
            if z_eff >= band_min_ext_z - 0.25 && z_eff <= band_max_ext_z + 0.25 {
                slice_polys.extend(l.slice_regions.iter().cloned());
            }
        }
        let mut clipped = if !slice_polys.is_empty() {
            let slice_union = layercraft_clip::union(&slice_polys)?;
            intersection(&expanded, &slice_union)?
        } else {
            let smoothed = offset(
                &expanded,
                -smooth_r_nm,
                JoinType::Round {
                    arc_tolerance_nm: round_arc_nm,
                },
            )?;
            let fp = match footprint_cache.as_ref() {
                Some(cached) => cached,
                None => {
                    let built = grid_mask_to_expolygons(
                        &has_surface_mask,
                        nx,
                        ny,
                        aabb.min.x,
                        aabb.min.y,
                        step,
                    )?;
                    footprint_cache.insert(built)
                }
            };
            if fp.is_empty() {
                smoothed
            } else {
                intersection(&smoothed, fp)?
            }
        };

        // Keep adjacent bands and rejected steeper peaks cleanly separated without
        // clipping outer mesh rims (where has_surface_mask is false).
        let mut not_band_surface = vec![false; total];
        let mut any_non_band = false;
        for idx in 0..total {
            if has_surface_mask.get(idx).copied().unwrap_or(false)
                && !band_mask.get(idx).copied().unwrap_or(false)
            {
                if let Some(slot) = not_band_surface.get_mut(idx) {
                    *slot = true;
                }
                any_non_band = true;
            }
        }
        if any_non_band {
            let non_band_polys =
                grid_mask_to_expolygons(&not_band_surface, nx, ny, aabb.min.x, aabb.min.y, step)?;
            if !non_band_polys.is_empty() {
                clipped = difference(&clipped, &non_band_polys)?;
            }
        }

        let mut band_regions = Vec::new();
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
                band_regions.push(cleaned);
            }
        }
        if band_regions.is_empty() {
            continue;
        }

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
                if band_regions.iter().any(|r| r.contains_point(pt)) {
                    if let Some(slot) = global_cell_in_region.get_mut(idx) {
                        *slot = true;
                    }
                    min_region_z = min_region_z.min(z);
                    max_region_z = max_region_z.max(z);
                    global_min_region_z = global_min_region_z.min(z);
                }
            }
        }

        if !min_region_z.is_finite() || !max_region_z.is_finite() {
            continue;
        }

        all_regions.extend(band_regions.iter().cloned());
        analyzed_bands.push(AnalyzedBand {
            z_band_hi_eff: spec.z_hi,
            regions: band_regions,
            min_region_z,
            max_region_z: max_region_z.min(spec.z_hi),
        });
    }

    if analyzed_bands.is_empty() || !global_min_region_z.is_finite() {
        return Ok(None);
    }

    Ok(Some(ConformalAnalysis {
        sampler,
        min_x: aabb.min.x,
        min_y: aabb.min.y,
        step,
        nx,
        ny,
        cell_z,
        has_surface_mask,
        cell_in_region: global_cell_in_region,
        all_regions,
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
) -> Vec<ZBandSpec> {
    if planar_z_eff.is_empty() {
        return Vec::new();
    }
    if z_max - z_min <= tip_clearance_mm + 1e-6 {
        let last_planar = planar_z_eff.last().copied().unwrap_or(z_max);
        return vec![ZBandSpec {
            z_lo: z_min - 0.5,
            z_hi: last_planar.max(z_max),
            is_trailing_single: true,
        }];
    }

    let max_band_h = (tip_clearance_mm - shell_thickness_mm).clamp(0.8, 2.0);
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

#[allow(clippy::too_many_arguments)]
fn smooth_window_z_minmax(
    samples: &[Option<TopSurfaceSample>],
    nx: usize,
    ny: usize,
    gx: isize,
    gy: isize,
    k: isize,
    step: f64,
    radius_mm: f64,
    center_z: f64,
    slope_cap_deg: f64,
    tan_slope_cap: f64,
) -> (f64, f64, bool) {
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut any_sloped = false;
    let r2 = radius_mm * radius_mm + 1e-9;
    let y0 = (gy - k).max(0) as usize;
    let y1 = (gy + k).min((ny - 1) as isize) as usize;
    let x0 = (gx - k).max(0) as usize;
    let x1 = (gx + k).min((nx - 1) as isize) as usize;
    for ny_i in y0..=y1 {
        let dy = ((ny_i as isize - gy) as f64) * step;
        for nx_i in x0..=x1 {
            let dx = ((nx_i as isize - gx) as f64) * step;
            let d2 = dx * dx + dy * dy;
            if d2 > r2 {
                continue;
            }
            if let Some(Some(nb)) = samples.get(ny_i * nx + nx_i).copied() {
                let d_xy = d2.sqrt();
                let max_dz = d_xy * tan_slope_cap + 0.12;
                if nb.slope_deg <= slope_cap_deg && (nb.z_mm - center_z).abs() <= max_dz {
                    min_z = min_z.min(nb.z_mm);
                    max_z = max_z.max(nb.z_mm);
                    if nb.slope_deg > 0.5 {
                        any_sloped = true;
                    }
                }
            }
        }
    }
    if min_z.is_finite() && max_z.is_finite() {
        (min_z, max_z, any_sloped)
    } else {
        (0.0, 0.0, false)
    }
}

#[allow(clippy::too_many_arguments)]
fn heightfield_cone_clear(
    cell_z: &[Option<f64>],
    nx: usize,
    ny: usize,
    gx: isize,
    gy: isize,
    z_mm: f64,
    z_cap_mm: f64,
    step: f64,
    clearance_deg: f64,
    tip_clearance_mm: f64,
) -> bool {
    const EPS: f64 = 0.02;
    if z_cap_mm <= z_mm + EPS {
        return true;
    }
    let clamped_deg = clearance_deg.clamp(0.5, 89.5);
    let tip_clear = tip_clearance_mm.max(0.0);
    let tan_tip = clamped_deg.to_radians().tan();
    let tan_shroud = (clamped_deg * 0.5).clamp(0.5, 89.5).to_radians().tan();
    let max_dz = (z_cap_mm - z_mm).max(0.0);
    let max_r = if max_dz <= tip_clear {
        max_dz / tan_tip
    } else {
        tip_clear / tan_tip + (max_dz - tip_clear) / tan_shroud
    };
    let k = ((max_r / step).ceil() as isize).max(1);
    let max_r2 = max_r * max_r + 1e-6;

    let y0 = (gy - k).max(0) as usize;
    let y1 = (gy + k).min((ny - 1) as isize) as usize;
    let x0 = (gx - k).max(0) as usize;
    let x1 = (gx + k).min((nx - 1) as isize) as usize;

    for ny_i in y0..=y1 {
        let dy = ((ny_i as isize - gy) as f64) * step;
        for nx_i in x0..=x1 {
            let dx = ((nx_i as isize - gx) as f64) * step;
            let d2 = dx * dx + dy * dy;
            if d2 > max_r2 {
                continue;
            }
            let Some(raw_nb_z) = cell_z.get(ny_i * nx + nx_i).copied().flatten() else {
                continue;
            };
            let nb_z = raw_nb_z.min(z_cap_mm);
            let dz = nb_z - z_mm;
            if dz <= EPS {
                continue;
            }
            let r_cone = if dz <= tip_clear {
                dz / tan_tip
            } else {
                tip_clear / tan_tip + (dz - tip_clear) / tan_shroud
            };
            if d2.sqrt() < r_cone - 1e-4 {
                return false;
            }
        }
    }
    true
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
    let z_cutoff_min = analysis.min_region_z - shell_thickness + 0.02;

    let total_cells = analysis.nx.saturating_mul(analysis.ny);
    let mut non_conformal_mask = vec![false; total_cells];
    let mut any_non_conformal = false;
    for idx in 0..total_cells {
        if analysis.has_surface_mask.get(idx).copied().unwrap_or(false)
            && !analysis.cell_in_region.get(idx).copied().unwrap_or(false)
        {
            if let Some(slot) = non_conformal_mask.get_mut(idx) {
                *slot = true;
            }
            any_non_conformal = true;
        }
    }
    let non_conformal_polys = if any_non_conformal {
        grid_mask_to_expolygons(
            &non_conformal_mask,
            analysis.nx,
            analysis.ny,
            analysis.min_x,
            analysis.min_y,
            analysis.step,
        )?
    } else {
        Vec::new()
    };

    // Expand outer flush mesh rims by +0.05 mm so edge perimeters trim cleanly without
    // encroaching into adjacent non-conformal steep-cliff walls or skins.
    let region_expanded = offset(&analysis.all_regions, mm_to_nm(0.05)?, JoinType::Square)?;
    let region_clip = if non_conformal_polys.is_empty() {
        region_expanded
    } else {
        difference(&region_expanded, &non_conformal_polys)?
    };
    if region_clip.is_empty() {
        return Ok(());
    }
    let trim_expand_nm = mm_to_nm(0.5 * analysis.step)?;
    let mut emptied_by_trim = vec![false; planar_layers.len()];

    let mut prev_trim_bits: Vec<bool> = Vec::new();
    let mut prev_trim_mask: Vec<ExPolygon> = Vec::new();

    for (layer_idx, layer) in planar_layers.iter_mut().enumerate() {
        let z_eff = layer.z_top_mm - z_shift_mm;
        if z_eff <= z_cutoff_min || layer.paths.is_empty() {
            continue;
        }

        let mut trim_bits = vec![false; total_cells];
        let mut untrimmed_conf_bits = vec![false; total_cells];
        let mut any_trim = false;
        let mut any_untrimmed_conf = false;
        for idx in 0..total_cells {
            if !analysis.cell_in_region.get(idx).copied().unwrap_or(false) {
                continue;
            }
            let Some(z_top) = analysis.cell_z.get(idx).copied().flatten() else {
                continue;
            };
            if z_eff > z_top - shell_thickness + 0.02 {
                if let Some(slot) = trim_bits.get_mut(idx) {
                    *slot = true;
                    any_trim = true;
                }
            } else if let Some(slot) = untrimmed_conf_bits.get_mut(idx) {
                *slot = true;
                any_untrimmed_conf = true;
            }
        }
        if !any_trim {
            continue;
        }

        if trim_bits != prev_trim_bits {
            let trim_union = grid_mask_to_expolygons(
                &trim_bits,
                analysis.nx,
                analysis.ny,
                analysis.min_x,
                analysis.min_y,
                analysis.step,
            )?;
            if trim_union.is_empty() {
                prev_trim_bits = trim_bits;
                prev_trim_mask.clear();
                continue;
            }
            let trim_expanded = offset(&trim_union, trim_expand_nm, JoinType::Square)?;
            let mut mask = intersection(&trim_expanded, &region_clip)?;
            if any_untrimmed_conf && !mask.is_empty() {
                let untrimmed_polys = grid_mask_to_expolygons(
                    &untrimmed_conf_bits,
                    analysis.nx,
                    analysis.ny,
                    analysis.min_x,
                    analysis.min_y,
                    analysis.step,
                )?;
                if !untrimmed_polys.is_empty() {
                    mask = difference(&mask, &untrimmed_polys)?;
                }
            }
            prev_trim_mask = mask;
            prev_trim_bits = trim_bits;
        }

        if prev_trim_mask.is_empty() {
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
            new_paths.extend(trim_path_against_mask(path, &prev_trim_mask)?);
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
                    if r < r_cone + 0.03 {
                        return false;
                    }
                }
            }
        }
        true
    }
}

fn collect_planar_obstructions(
    min_band_z: f64,
    z_band_hi_eff: f64,
    planar_layers: &[SlicedLayer],
    prior_conformal_layers: &[SlicedLayer],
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

    let mut push_layer_points = |layer: &SlicedLayer, check_z_window: bool| {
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
                    points.push((px, py, pz));
                }
            }
        }
    };

    for layer in planar_layers {
        push_layer_points(layer, true);
    }
    for layer in prior_conformal_layers {
        push_layer_points(layer, false);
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

fn generate_conformal_layers_for_band(
    sampler: &TopSurfaceHeightfield,
    band: &AnalyzedBand,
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
        let z_offset_eff = -((rev_k as f64) * h_nom);
        let z_offset = z_offset_eff + z_shift_mm;
        let hatch_angle = if rev_k.is_multiple_of(2) {
            FRAC_PI_4
        } else {
            -FRAC_PI_4
        };

        let mut layer_paths = Vec::new();
        for region in &band.regions {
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
                    sampler,
                    planar_obstructions,
                    config,
                    &ex.outer.points,
                    true,
                    chord_mm,
                    z_offset,
                    z_offset_eff,
                    z_shift_mm,
                    band.min_region_z,
                    band.z_band_hi_eff,
                    h_nom,
                    solid_w,
                    top_speed,
                    object_id,
                )?);
                for hole in &ex.holes {
                    layer_paths.extend(build_non_planar_paths(
                        sampler,
                        planar_obstructions,
                        config,
                        &hole.points,
                        true,
                        chord_mm,
                        z_offset,
                        z_offset_eff,
                        z_shift_mm,
                        band.min_region_z,
                        band.z_band_hi_eff,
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
                    sampler,
                    planar_obstructions,
                    config,
                    &hp.points,
                    false,
                    chord_mm,
                    z_offset,
                    z_offset_eff,
                    z_shift_mm,
                    band.min_region_z,
                    band.z_band_hi_eff,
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
            z_top_mm: band.max_region_z.min(band.z_band_hi_eff) + z_offset,
            height_mm: h_nom,
            slice_regions: band.regions.clone(),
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
    sampler: &TopSurfaceHeightfield,
    planar_obstructions: &PlanarObstructionGrid,
    config: &PrintConfig,
    points: &[Point2],
    closed: bool,
    chord_mm: f64,
    z_offset_mm: f64,
    z_offset_eff_mm: f64,
    z_shift_mm: f64,
    min_band_z_mm: f64,
    z_cap_eff_mm: f64,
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

    let safe_max_slope_deg = config
        .non_planar
        .max_slope_deg
        .min((config.non_planar.nozzle_clearance_deg - 0.25).max(0.5))
        .clamp(0.5, 89.5);
    let max_tan_slope = safe_max_slope_deg.to_radians().tan();

    let mut valid_verts: Vec<Option<(Point2, f64, f64)>> = Vec::with_capacity(sub_pts.len());
    let mut all_clear = true;
    for &pt in &sub_pts {
        let (xmm, ymm) = pt.to_mm();
        let Some(sample) = sample_surface_with_fallback(sampler, xmm, ymm) else {
            all_clear = false;
            valid_verts.push(None);
            continue;
        };
        if sample.z_mm > z_cap_eff_mm + 0.30 {
            all_clear = false;
            valid_verts.push(None);
            continue;
        }
        let eff_z = sample.z_mm.min(z_cap_eff_mm);
        let vz = eff_z + z_offset_mm;
        let vz_eff = vz - z_shift_mm;
        if !planar_obstructions.is_clear(
            xmm,
            ymm,
            vz,
            config.non_planar.nozzle_clearance_deg,
            config.non_planar.nozzle_tip_clearance_mm,
        ) || !sampler.is_cone_clear_in_band(
            xmm,
            ymm,
            vz_eff,
            z_cap_eff_mm,
            z_offset_eff_mm,
            config.non_planar.max_slope_deg,
            min_band_z_mm,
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
            if !planar_obstructions.is_clear(
                mx,
                my,
                mz,
                config.non_planar.nozzle_clearance_deg,
                config.non_planar.nozzle_tip_clearance_mm,
            ) || !sampler.is_cone_clear_in_band(
                mx,
                my,
                mz - z_shift_mm,
                z_cap_eff_mm,
                z_offset_eff_mm,
                config.non_planar.max_slope_deg,
                min_band_z_mm,
                config.non_planar.nozzle_clearance_deg,
                config.non_planar.nozzle_tip_clearance_mm,
            ) {
                return false;
            }
        }
        true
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
                z_top_mm_override: None,
            }]);
        }
    }

    // Split around any obstructed vertices or segments so we never emit a colliding move.
    let mut runs: Vec<Vec<(Point2, f64, f64)>> = Vec::new();
    let mut cur: Vec<(Point2, f64, f64)> = Vec::new();
    for entry in valid_verts {
        if let Some(v) = entry {
            if let Some(&prev) = cur.last()
                && !segment_is_clear(prev, v)
            {
                if cur.len() >= 2 {
                    runs.push(std::mem::take(&mut cur));
                } else {
                    cur.clear();
                }
            }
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
        && let (Some(&fp), Some(&lp)) = (first.first(), last.last())
        && fp.0.distance_mm(lp.0) <= chord_mm + 0.05
        && segment_is_clear(lp, fp)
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
            z_top_mm_override: None,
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
}
