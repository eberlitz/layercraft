//! Printability and Design-for-Manufacturing (DFM) analysis for meshes and sliced plates.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use layercraft_clip::{difference, intersection};
use layercraft_config::{BrimType, PrintConfig, WallGenerator};
use layercraft_geom::{ExPolygon, NM_PER_MM, Point2, Point3, Polygon, TriangleMesh};
use layercraft_mesh::inspect_mesh;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::spatial::MaskClipIndex;
use crate::{ExtrusionPath, ExtrusionRole, SlicedLayer, SlicedPlate, bead_area_mm2};

const CHAMFER_ANGLE_TOLERANCE_DEG: f64 = 2.5;
const SHORT_BRIDGE_MAX_SPAN_MM: f64 = 20.0;
const SMALL_BORE_MAX_GAP_MM: f64 = 6.0;
const SMALL_BORE_MAX_STRIP_MM: f64 = 1.5;
const COUNTERBORE_MAX_LEDGE_MM: f64 = 2.5;
const SIGNIFICANT_OVERHANG_AREA_MM2: f64 = 10.0;

/// Overall printability risk level summarized across detected issues.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PrintabilityRisk {
    Low,
    Medium,
    High,
}

/// Severity of an individual DFM finding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum IssueSeverity {
    Info,
    Warning,
    Critical,
}

/// Domain category for an individual DFM finding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum IssueCategory {
    Overhang,
    FloatingIsland,
    ThinWall,
    BedAdhesion,
    Bridge,
    Manifold,
    Bounds,
}

/// Actionable printability finding with affected layers and remediation guidance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct PrintabilityIssue {
    pub severity: IssueSeverity,
    pub category: IssueCategory,
    pub summary: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub affected_layers: Vec<usize>,
    pub suggestion: String,
}

/// Unsupported cross-section island appearing in mid-air above a gap.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct FloatingIslandInfo {
    pub layer_index: usize,
    pub z_mm: f64,
    pub area_mm2: f64,
    pub center_xy_mm: [f64; 2],
}

/// Filament length, volume, share, and estimated print time for one extrusion role.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct FeatureBreakdown {
    pub role: String,
    pub length_mm: f64,
    pub volume_mm3: f64,
    pub volume_percent: f64,
    pub estimated_time_s: f64,
}

/// Comprehensive DFM & printability report for a plate mesh and optional sliced toolpaths.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct PrintabilityReport {
    pub overall_risk: PrintabilityRisk,
    pub fits_bed: bool,
    pub bounds_mm: [f64; 6],
    pub size_mm: [f64; 3],
    pub is_manifold: bool,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub bed_contact_area_mm2: f64,
    pub footprint_area_mm2: f64,
    pub bed_contact_ratio: f64,
    pub height_to_base_ratio: f64,
    pub overhang_threshold_deg: f64,
    pub overhang_triangle_area_mm2: f64,
    pub max_overhang_angle_deg: f64,
    pub overhang_wall_length_mm: f64,
    pub floating_islands: Vec<FloatingIslandInfo>,
    pub bridge_count: usize,
    pub max_bridge_span_mm: f64,
    pub total_bridge_length_mm: f64,
    pub thin_wall_dropped_layers: Vec<usize>,
    pub min_wall_width_mm: Option<f64>,
    pub sliced: bool,
    pub layer_count: usize,
    pub total_filament_volume_mm3: f64,
    pub total_filament_mass_g: f64,
    pub total_estimated_time_s: f64,
    pub by_feature: Vec<FeatureBreakdown>,
    pub issues: Vec<PrintabilityIssue>,
}

type QuantPt3 = (i64, i64, i64);

fn quantize_pt3_micron(p: Point3) -> QuantPt3 {
    (
        (p.x * 1000.0).round() as i64,
        (p.y * 1000.0).round() as i64,
        (p.z * 1000.0).round() as i64,
    )
}

fn edge_key(a: QuantPt3, b: QuantPt3) -> (QuantPt3, QuantPt3) {
    if a <= b { (a, b) } else { (b, a) }
}

fn count_edge_defects(mesh: &TriangleMesh) -> (usize, usize) {
    let mut edge_counts: HashMap<(QuantPt3, QuantPt3), usize> = HashMap::new();
    for tri in &mesh.triangles {
        if tri.area_mm2() <= 1e-12 || !tri.is_finite() {
            continue;
        }
        let qa = quantize_pt3_micron(tri.a);
        let qb = quantize_pt3_micron(tri.b);
        let qc = quantize_pt3_micron(tri.c);
        if qa == qb || qb == qc || qc == qa {
            continue;
        }
        for (u, v) in [(qa, qb), (qb, qc), (qc, qa)] {
            *edge_counts.entry(edge_key(u, v)).or_insert(0) += 1;
        }
    }
    let mut boundary_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    for &c in edge_counts.values() {
        if c == 1 {
            boundary_edges += 1;
        } else if c > 2 {
            non_manifold_edges += 1;
        }
    }
    (boundary_edges, non_manifold_edges)
}

fn path_length_and_volume(path: &ExtrusionPath) -> (f64, f64, f64) {
    let n = path.points.len();
    if n < 2 {
        return (0.0, 0.0, 0.0);
    }
    let segs = if path.closed { n } else { n - 1 };
    let mut len_mm = 0.0_f64;
    let mut vol_mm3 = 0.0_f64;
    for i in 0..segs {
        let (Some(&pa), Some(&pb)) = (path.points.get(i), path.points.get((i + 1) % n)) else {
            continue;
        };
        let seg_len = pa.distance_mm(pb);
        let width = path.segment_width_mm(i);
        len_mm += seg_len;
        vol_mm3 += bead_area_mm2(width, path.height_mm) * seg_len;
    }
    let time_s = len_mm / path.speed_mm_s.max(1.0);
    (len_mm, vol_mm3, time_s)
}

fn path_max_segment_mm(path: &ExtrusionPath) -> f64 {
    let n = path.points.len();
    if n < 2 {
        return 0.0;
    }
    let segs = if path.closed { n } else { n - 1 };
    let mut max_seg = 0.0_f64;
    for i in 0..segs {
        if let (Some(&pa), Some(&pb)) = (path.points.get(i), path.points.get((i + 1) % n)) {
            max_seg = max_seg.max(pa.distance_mm(pb));
        }
    }
    max_seg
}

fn is_supported_by_paths(reg: &ExPolygon, support_layers: &[&SlicedLayer]) -> bool {
    let Some(aabb) = reg.aabb() else {
        return false;
    };
    let margin_nm = NM_PER_MM; // 1.0 mm tolerance around support contact perimeter
    let min_x = aabb.min.x - margin_nm;
    let min_y = aabb.min.y - margin_nm;
    let max_x = aabb.max.x + margin_nm;
    let max_y = aabb.max.y + margin_nm;

    for sl in support_layers {
        for p in &sl.paths {
            if !matches!(
                p.role,
                ExtrusionRole::Support | ExtrusionRole::SupportInterface | ExtrusionRole::Raft
            ) {
                continue;
            }
            if p.role == ExtrusionRole::Raft && p.points.len() >= 2 {
                for pair in p.points.windows(2) {
                    if let (Some(&pa), Some(&pb)) = (pair.first(), pair.get(1))
                        && pa.x.min(pb.x) <= max_x
                        && pa.x.max(pb.x) >= min_x
                        && pa.y.min(pb.y) <= max_y
                        && pa.y.max(pb.y) >= min_y
                    {
                        return true;
                    }
                }
            }
            for pt in &p.points {
                if pt.x >= min_x
                    && pt.x <= max_x
                    && pt.y >= min_y
                    && pt.y <= max_y
                    && (reg.contains_point(*pt)
                        || p.role == ExtrusionRole::SupportInterface
                        || p.role == ExtrusionRole::Raft)
                {
                    return true;
                }
            }
        }
    }
    false
}

fn regions_aabb_min_span_mm(regions: &[ExPolygon]) -> Option<f64> {
    let mut min_x = i64::MAX;
    let mut min_y = i64::MAX;
    let mut max_x = i64::MIN;
    let mut max_y = i64::MIN;
    let mut any = false;
    for reg in regions {
        if let Some(a) = reg.aabb() {
            any = true;
            min_x = min_x.min(a.min.x);
            min_y = min_y.min(a.min.y);
            max_x = max_x.max(a.max.x);
            max_y = max_y.max(a.max.y);
        }
    }
    if !any {
        return None;
    }
    let dx = (max_x - min_x) as f64 / (NM_PER_MM as f64);
    let dy = (max_y - min_y) as f64 / (NM_PER_MM as f64);
    Some(dx.min(dy))
}

#[derive(Debug, Clone, Copy)]
struct OverhangCandidate {
    centroid_xy: [f64; 2],
    centroid_z: f64,
    area_mm2: f64,
    angle_deg: f64,
}

fn point_to_segment_dist_mm(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = bx - ax;
    let dy = by - ay;
    let len_sq = dx * dx + dy * dy;
    let t = if len_sq > 1e-18 {
        (((px - ax) * dx + (py - ay) * dy) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let cx = ax + t * dx;
    let cy = ay + t * dy;
    (px - cx).hypot(py - cy)
}

fn point_to_polygon_distance_mm(pt: Point2, poly: &Polygon) -> f64 {
    let n = poly.points.len();
    if n == 0 {
        return f64::INFINITY;
    }
    let (px, py) = pt.to_mm();
    let mut best = f64::INFINITY;
    for i in 0..n {
        if let (Some(&pa), Some(&pb)) = (poly.points.get(i), poly.points.get((i + 1) % n)) {
            let (ax, ay) = pa.to_mm();
            let (bx, by) = pb.to_mm();
            best = best.min(point_to_segment_dist_mm(px, py, ax, ay, bx, by));
        }
    }
    best
}

fn point_near_expolygon_mm(pt: Point2, poly: &ExPolygon, tol_mm: f64) -> bool {
    let Some(aabb) = poly.outer.aabb() else {
        return false;
    };
    let tol_nm = (tol_mm * (NM_PER_MM as f64)).round() as i64;
    if pt.x < aabb.min.x - tol_nm
        || pt.x > aabb.max.x + tol_nm
        || pt.y < aabb.min.y - tol_nm
        || pt.y > aabb.max.y + tol_nm
    {
        return false;
    }
    if poly.contains_point(pt) {
        return true;
    }
    point_to_polygon_distance_mm(pt, &poly.outer) <= tol_mm
}

fn is_enclosed_counterbore_ceiling(poly: &ExPolygon, prev_mask: &MaskClipIndex) -> bool {
    let Some(aabb) = poly.outer.aabb() else {
        return false;
    };
    let dx = ((aabb.max.x - aabb.min.x) as f64) / (NM_PER_MM as f64);
    let dy = ((aabb.max.y - aabb.min.y) as f64) / (NM_PER_MM as f64);
    if dx.max(dy) > SHORT_BRIDGE_MAX_SPAN_MM {
        return false;
    }
    let n = poly.outer.points.len();
    if n < 3 {
        return false;
    }
    let ccw_sign = if poly.outer.signed_area_mm2() >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let mut total_perim_len = 0.0_f64;
    let mut anchored_len = 0.0_f64;
    for i in 0..n {
        let (Some(&pa), Some(&pb)) = (poly.outer.points.get(i), poly.outer.points.get((i + 1) % n))
        else {
            continue;
        };
        let (ax, ay) = pa.to_mm();
        let (bx, by) = pb.to_mm();
        let ex = bx - ax;
        let ey = by - ay;
        let seg_len = ex.hypot(ey);
        if seg_len <= 1e-6 {
            continue;
        }
        total_perim_len += seg_len;
        let nx = ccw_sign * (ey / seg_len);
        let ny = ccw_sign * (-ex / seg_len);
        let mx = 0.5 * (ax + bx) + 0.35 * nx;
        let my = 0.5 * (ay + by) + 0.35 * ny;
        if let Ok(probe) = Point2::from_mm(mx, my)
            && prev_mask.contains_point(probe)
        {
            anchored_len += seg_len;
        }
    }
    if total_perim_len <= 1e-6 || anchored_len < 0.85 * total_perim_len {
        return false;
    }
    for hole in &poly.holes {
        for &pt in &hole.points {
            if point_to_polygon_distance_mm(pt, &poly.outer) > COUNTERBORE_MAX_LEDGE_MM {
                return false;
            }
        }
    }
    true
}

fn probe_anchored(x: f64, y: f64, dx: f64, dy: f64, prev_mask: &MaskClipIndex) -> bool {
    [0.12, 0.45].into_iter().any(|dist| {
        Point2::from_mm(x + dist * dx, y + dist * dy).is_ok_and(|pt| prev_mask.contains_point(pt))
    })
}

fn mask_hits_opposing_wall(ray_a: Point2, ray_b: Point2, mask: &MaskClipIndex) -> bool {
    for (p0, p1, inside) in mask.split_segment(ray_a, ray_b) {
        if inside && p0.distance_mm(p1) > 0.05 && ray_a.distance_mm(p0) > 0.02 {
            return true;
        }
    }
    false
}

fn has_opposing_wall_within_gap(
    end_mm: (f64, f64),
    dir_mm: (f64, f64),
    prev_mask: &MaskClipIndex,
    layer_mask: &MaskClipIndex,
) -> bool {
    let Ok(ray_a) = Point2::from_mm(end_mm.0 + 0.10 * dir_mm.0, end_mm.1 + 0.10 * dir_mm.1) else {
        return false;
    };
    let Ok(ray_b) = Point2::from_mm(
        end_mm.0 + SMALL_BORE_MAX_GAP_MM * dir_mm.0,
        end_mm.1 + SMALL_BORE_MAX_GAP_MM * dir_mm.1,
    ) else {
        return false;
    };
    mask_hits_opposing_wall(ray_a, ray_b, prev_mask)
        || mask_hits_opposing_wall(ray_a, ray_b, layer_mask)
}

fn is_segment_supported_at_dir(
    sa_pt: Point2,
    sb_pt: Point2,
    ca: f64,
    sa: f64,
    prev_mask: &MaskClipIndex,
    layer_mask: &MaskClipIndex,
) -> bool {
    let span_len = sa_pt.distance_mm(sb_pt);
    if span_len < 0.05 || span_len > SHORT_BRIDGE_MAX_SPAN_MM {
        return false;
    }
    let (sx0, sy0) = sa_pt.to_mm();
    let (sx1, sy1) = sb_pt.to_mm();
    let start_ok = probe_anchored(sx0, sy0, -ca, -sa, prev_mask);
    let end_ok = probe_anchored(sx1, sy1, ca, sa, prev_mask);
    if start_ok && end_ok {
        return true;
    }
    if span_len <= SMALL_BORE_MAX_STRIP_MM && (start_ok ^ end_ok) {
        if !start_ok {
            return has_opposing_wall_within_gap((sx0, sy0), (-ca, -sa), prev_mask, layer_mask);
        }
        return has_opposing_wall_within_gap((sx1, sy1), (ca, sa), prev_mask, layer_mask);
    }
    false
}

fn is_anchored_short_bridge_or_small_bore(
    poly: &ExPolygon,
    poly_mask: &MaskClipIndex,
    prev_mask: &MaskClipIndex,
    layer_mask: &MaskClipIndex,
) -> bool {
    let mut candidates: Vec<f64> = Vec::with_capacity(24);
    let push_angle = |list: &mut Vec<f64>, raw: f64| {
        if !raw.is_finite() {
            return;
        }
        let a = raw.rem_euclid(PI);
        if !list
            .iter()
            .any(|&x| (x - a).abs() < 0.02 || (PI - (x - a).abs()) < 0.02)
        {
            list.push(a);
        }
    };
    for step in 0..12 {
        push_angle(&mut candidates, (step as f64) * (PI / 12.0));
    }
    let outer_n = poly.outer.points.len();
    for i in 0..outer_n {
        if let (Some(&p0), Some(&p1)) = (
            poly.outer.points.get(i),
            poly.outer.points.get((i + 1) % outer_n),
        ) {
            let (x0, y0) = p0.to_mm();
            let (x1, y1) = p1.to_mm();
            let dx = x1 - x0;
            let dy = y1 - y0;
            if dx.hypot(dy) > 0.25 {
                push_angle(&mut candidates, dy.atan2(dx));
            }
        }
    }

    for angle in candidates {
        let ca = angle.cos();
        let sa = angle.sin();
        let nx = -sa;
        let ny = ca;
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;
        for pt in &poly.outer.points {
            let (px, py) = pt.to_mm();
            let u = px * ca + py * sa;
            let v = px * nx + py * ny;
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }
        let v_span = v_max - v_min;
        if v_span <= 1e-4 {
            continue;
        }

        let mut segment_count = 0usize;
        let mut supported_segments = 0usize;
        let mut max_span = 0.0_f64;
        for s in 1..=7 {
            let frac = (s as f64) / 8.0;
            let v = v_min + frac * v_span;
            let ax = (u_min - 1.0) * ca + v * nx;
            let ay = (u_min - 1.0) * sa + v * ny;
            let bx = (u_max + 1.0) * ca + v * nx;
            let by = (u_max + 1.0) * sa + v * ny;
            let (Ok(pa), Ok(pb)) = (Point2::from_mm(ax, ay), Point2::from_mm(bx, by)) else {
                continue;
            };
            for (sa_pt, sb_pt, inside) in poly_mask.split_segment(pa, pb) {
                if !inside {
                    continue;
                }
                let span_len = sa_pt.distance_mm(sb_pt);
                if span_len < 0.05 {
                    continue;
                }
                segment_count += 1;
                max_span = max_span.max(span_len);
                if is_segment_supported_at_dir(sa_pt, sb_pt, ca, sa, prev_mask, layer_mask) {
                    supported_segments += 1;
                }
            }
        }
        if segment_count > 0
            && max_span <= SHORT_BRIDGE_MAX_SPAN_MM
            && supported_segments * 4 >= segment_count * 3
        {
            return true;
        }
    }
    false
}

fn is_point_locally_supported_on_patch(
    pt: Point2,
    poly: &ExPolygon,
    poly_mask: &MaskClipIndex,
    prev_mask: &MaskClipIndex,
    layer_mask: &MaskClipIndex,
) -> bool {
    if !point_near_expolygon_mm(pt, poly, 0.25) {
        return false;
    }
    let (px, py) = pt.to_mm();
    let half_ray = SHORT_BRIDGE_MAX_SPAN_MM + 2.0;
    for angle in [0.0, FRAC_PI_4, FRAC_PI_2, 3.0 * FRAC_PI_4] {
        let ca = angle.cos();
        let sa = angle.sin();
        let (Ok(ra), Ok(rb)) = (
            Point2::from_mm(px - half_ray * ca, py - half_ray * sa),
            Point2::from_mm(px + half_ray * ca, py + half_ray * sa),
        ) else {
            continue;
        };
        for (sa_pt, sb_pt, inside) in poly_mask.split_segment(ra, rb) {
            if !inside {
                continue;
            }
            let (sx0, sy0) = sa_pt.to_mm();
            let (sx1, sy1) = sb_pt.to_mm();
            if point_to_segment_dist_mm(px, py, sx0, sy0, sx1, sy1) <= 0.35
                && is_segment_supported_at_dir(sa_pt, sb_pt, ca, sa, prev_mask, layer_mask)
            {
                return true;
            }
        }
    }
    false
}

struct LayerSelfSupportCacheEntry {
    accepted: Vec<(ExPolygon, bool)>,
    rejected: Vec<(ExPolygon, MaskClipIndex)>,
    prev_mask: MaskClipIndex,
    layer_mask: MaskClipIndex,
}

fn self_supporting_entry_for_layer<'a>(
    plate: &SlicedPlate,
    layer_idx: usize,
    cache: &'a mut HashMap<usize, LayerSelfSupportCacheEntry>,
) -> &'a LayerSelfSupportCacheEntry {
    cache.entry(layer_idx).or_insert_with(|| {
        if layer_idx == 0 {
            return LayerSelfSupportCacheEntry {
                accepted: Vec::new(),
                rejected: Vec::new(),
                prev_mask: MaskClipIndex::default(),
                layer_mask: MaskClipIndex::default(),
            };
        }
        let (Some(layer), Some(prev)) =
            (plate.layers.get(layer_idx), plate.layers.get(layer_idx - 1))
        else {
            return LayerSelfSupportCacheEntry {
                accepted: Vec::new(),
                rejected: Vec::new(),
                prev_mask: MaskClipIndex::default(),
                layer_mask: MaskClipIndex::default(),
            };
        };
        let Ok(unsupported_2d) = difference(&layer.slice_regions, &prev.slice_regions) else {
            return LayerSelfSupportCacheEntry {
                accepted: Vec::new(),
                rejected: Vec::new(),
                prev_mask: MaskClipIndex::default(),
                layer_mask: MaskClipIndex::default(),
            };
        };
        if unsupported_2d.is_empty() {
            return LayerSelfSupportCacheEntry {
                accepted: Vec::new(),
                rejected: Vec::new(),
                prev_mask: MaskClipIndex::default(),
                layer_mask: MaskClipIndex::default(),
            };
        }
        let prev_mask = MaskClipIndex::from_regions(&prev.slice_regions);
        let layer_mask = MaskClipIndex::from_regions(&layer.slice_regions);
        let mut accepted = Vec::new();
        let mut rejected = Vec::new();
        for poly in unsupported_2d {
            let poly_mask = MaskClipIndex::from_regions(std::slice::from_ref(&poly));
            if is_anchored_short_bridge_or_small_bore(&poly, &poly_mask, &prev_mask, &layer_mask) {
                accepted.push((poly, false));
            } else if is_enclosed_counterbore_ceiling(&poly, &prev_mask) {
                accepted.push((poly, true));
            } else {
                rejected.push((poly, poly_mask));
            }
        }
        LayerSelfSupportCacheEntry {
            accepted,
            rejected,
            prev_mask,
            layer_mask,
        }
    })
}

/// Analyze a prepared plate mesh and optional sliced layers for DFM risks and resource usage.
pub fn analyze_printability(
    mesh: &TriangleMesh,
    sliced: Option<&SlicedPlate>,
    config: &PrintConfig,
) -> PrintabilityReport {
    let insp = inspect_mesh(mesh);
    let (boundary_edges, multi_sheet_edges) = count_edge_defects(mesh);
    let is_manifold = insp.non_manifold_edges == 0 && boundary_edges == 0 && multi_sheet_edges == 0;

    let (bounds_mm, size_mm, fits_bed) = match insp.aabb {
        Some(a) => {
            let sz = a.size();
            let fits = a.min.x >= -1e-4
                && a.min.y >= -1e-4
                && a.min.z >= -1e-4
                && a.max.x <= config.machine.bed_width_mm + 1e-4
                && a.max.y <= config.machine.bed_depth_mm + 1e-4
                && a.max.z <= config.machine.bed_height_mm + 1e-4;
            (
                [a.min.x, a.min.y, a.min.z, a.max.x, a.max.y, a.max.z],
                [sz.x, sz.y, sz.z],
                fits,
            )
        }
        None => ([0.0; 6], [0.0; 3], false),
    };

    let mut mesh_bed_contact_area_mm2 = 0.0_f64;
    let mut overhang_triangle_area_mm2 = 0.0_f64;
    let mut max_overhang_angle_deg = 0.0_f64;
    let threshold_deg = config.process.overhang_threshold_deg;
    let effective_threshold_deg = threshold_deg + CHAMFER_ANGLE_TOLERANCE_DEG;
    let mut overhang_candidates: Vec<OverhangCandidate> = Vec::new();

    for tri in &mesh.triangles {
        let dv = tri.double_area_vec();
        let len = dv.length();
        if len <= 1e-12 {
            continue;
        }
        let n = dv / len;
        let area = 0.5 * len;
        let max_tri_z = tri.a.z.max(tri.b.z).max(tri.c.z);
        if n.z < -0.5 && max_tri_z <= 0.05 {
            mesh_bed_contact_area_mm2 += area;
        } else if n.z < -1e-6 && max_tri_z > 0.05 {
            let angle_deg = (-n.z).clamp(0.0, 1.0).asin().to_degrees();
            if angle_deg > effective_threshold_deg {
                overhang_candidates.push(OverhangCandidate {
                    centroid_xy: [
                        (tri.a.x + tri.b.x + tri.c.x) / 3.0,
                        (tri.a.y + tri.b.y + tri.c.y) / 3.0,
                    ],
                    centroid_z: (tri.a.z + tri.b.z + tri.c.z) / 3.0,
                    area_mm2: area,
                    angle_deg,
                });
            }
        }
    }

    if let Some(plate) = sliced {
        let mut self_support_cache: HashMap<usize, LayerSelfSupportCacheEntry> = HashMap::new();
        for cand in overhang_candidates {
            let base_idx = plate
                .layers
                .partition_point(|l| l.z_top_mm <= cand.centroid_z + 1e-4);
            if base_idx == 0 {
                continue;
            }
            let Ok(pt) = Point2::from_mm(cand.centroid_xy[0], cand.centroid_xy[1]) else {
                overhang_triangle_area_mm2 += cand.area_mm2;
                max_overhang_angle_deg = max_overhang_angle_deg.max(cand.angle_deg);
                continue;
            };
            let mut covered = false;
            for offset_idx in [0usize, 1usize] {
                let layer_idx = base_idx + offset_idx;
                if layer_idx >= plate.layers.len() {
                    break;
                }
                let entry =
                    self_supporting_entry_for_layer(plate, layer_idx, &mut self_support_cache);
                let matched_accepted = entry.accepted.iter().any(|(patch, horizontal_only)| {
                    (!*horizontal_only || cand.angle_deg >= 80.0)
                        && point_near_expolygon_mm(pt, patch, 0.25)
                });
                let matched_local = !matched_accepted
                    && entry.rejected.iter().any(|(poly, poly_mask)| {
                        is_point_locally_supported_on_patch(
                            pt,
                            poly,
                            poly_mask,
                            &entry.prev_mask,
                            &entry.layer_mask,
                        )
                    });
                if matched_accepted || matched_local {
                    covered = true;
                    break;
                }
            }
            if !covered {
                overhang_triangle_area_mm2 += cand.area_mm2;
                max_overhang_angle_deg = max_overhang_angle_deg.max(cand.angle_deg);
            }
        }
    } else {
        for cand in overhang_candidates {
            overhang_triangle_area_mm2 += cand.area_mm2;
            max_overhang_angle_deg = max_overhang_angle_deg.max(cand.angle_deg);
        }
    }

    let footprint_area_mm2 = (size_mm[0].max(0.0)) * (size_mm[1].max(0.0));
    let mut bed_contact_area_mm2 = mesh_bed_contact_area_mm2;
    let mut base_min_span_mm = size_mm[0].min(size_mm[1]);

    let mut overhang_wall_length_mm = 0.0_f64;
    let mut floating_islands = Vec::new();
    let mut bridge_count = 0usize;
    let mut max_bridge_span_mm = 0.0_f64;
    let mut total_bridge_length_mm = 0.0_f64;
    let mut thin_wall_dropped_layers = Vec::new();
    let mut min_wall_width_mm: Option<f64> = None;

    let mut role_totals: BTreeMap<ExtrusionRole, (f64, f64, f64)> = BTreeMap::new();
    let mut total_filament_volume_mm3 = 0.0_f64;
    let mut total_estimated_time_s = 0.0_f64;
    let mut layer_count = 0usize;

    if let Some(plate) = sliced {
        layer_count = plate.layers.len();
        if let Some(layer0) = plate.layers.first()
            && (layer0.z_top_mm - layer0.height_mm) <= 0.15
            && !layer0.slice_regions.is_empty()
        {
            bed_contact_area_mm2 = layer0.slice_regions.iter().map(ExPolygon::area_mm2).sum();
            if let Some(span) = regions_aabb_min_span_mm(&layer0.slice_regions) {
                base_min_span_mm = span;
            }
        }

        let raft_gap = if config.process.raft_layers > 0 {
            config.process.raft_contact_z_distance_mm
        } else {
            0.0
        };
        let support_z_window = config.process.support.top_z_distance_mm.max(raft_gap)
            + config.process.layer_height_mm
            + 0.25;

        for (idx, layer) in plate.layers.iter().enumerate() {
            let layer_bottom_z = layer.z_top_mm - layer.height_mm;
            let mut layer_path_time_s = 0.0_f64;

            let area_sum: f64 = layer.slice_regions.iter().map(ExPolygon::area_mm2).sum();
            let has_wall = layer.paths.iter().any(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::OuterWall
                        | ExtrusionRole::InnerWall
                        | ExtrusionRole::OverhangWall
                )
            });
            if area_sum > 0.25 && !has_wall {
                thin_wall_dropped_layers.push(layer.index);
            }

            for path in &layer.paths {
                let (len, vol, time_s) = path_length_and_volume(path);
                layer_path_time_s += time_s;
                total_filament_volume_mm3 += vol;

                let entry = role_totals.entry(path.role).or_insert((0.0, 0.0, 0.0));
                entry.0 += len;
                entry.1 += vol;
                entry.2 += time_s;

                if matches!(
                    path.role,
                    ExtrusionRole::OuterWall
                        | ExtrusionRole::InnerWall
                        | ExtrusionRole::OverhangWall
                ) {
                    let mw = path.min_width_mm();
                    min_wall_width_mm = Some(min_wall_width_mm.map_or(mw, |cur| cur.min(mw)));
                }
                if path.role == ExtrusionRole::OverhangWall {
                    overhang_wall_length_mm += len;
                } else if path.role == ExtrusionRole::Bridge {
                    bridge_count += 1;
                    total_bridge_length_mm += len;
                    let span_mm = path_max_segment_mm(path);
                    if span_mm > max_bridge_span_mm {
                        max_bridge_span_mm = span_mm;
                    }
                }
            }

            total_estimated_time_s += if layer.estimated_time_s > 0.0 {
                layer.estimated_time_s
            } else {
                layer_path_time_s
            };

            if idx > 0
                && let Some(prev) = plate.layers.get(idx - 1)
            {
                let support_layers: Vec<&SlicedLayer> = plate
                    .layers
                    .get(..idx)
                    .unwrap_or(&[])
                    .iter()
                    .rev()
                    .take_while(|l| (layer_bottom_z - l.z_top_mm) <= support_z_window)
                    .collect();

                for reg in &layer.slice_regions {
                    let area = reg.area_mm2();
                    if area <= 0.25 {
                        continue;
                    }
                    let overlap_area: f64 =
                        intersection(std::slice::from_ref(reg), &prev.slice_regions)
                            .map(|ov| ov.iter().map(ExPolygon::area_mm2).sum())
                            .unwrap_or(0.0);
                    if overlap_area < 0.05 * area && !is_supported_by_paths(reg, &support_layers) {
                        let center = reg
                            .aabb()
                            .map(|b| {
                                let (x0, y0) = b.min.to_mm();
                                let (x1, y1) = b.max.to_mm();
                                [0.5 * (x0 + x1), 0.5 * (y0 + y1)]
                            })
                            .unwrap_or([0.0, 0.0]);
                        floating_islands.push(FloatingIslandInfo {
                            layer_index: layer.index,
                            z_mm: layer.z_top_mm,
                            area_mm2: area,
                            center_xy_mm: center,
                        });
                    }
                }
            }
        }
    }

    let bed_contact_ratio = if footprint_area_mm2 > 1e-6 {
        (bed_contact_area_mm2 / footprint_area_mm2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let height_to_base_ratio = if base_min_span_mm > 1e-3 {
        size_mm[2] / base_min_span_mm
    } else {
        0.0
    };

    let total_filament_mass_g =
        total_filament_volume_mm3 * 1e-3 * config.filament.density_g_cm3.max(0.0);

    let time_scale = if config.machine.time_estimate_scale.is_finite() {
        config.machine.time_estimate_scale.clamp(0.25, 4.0)
    } else {
        1.0
    };
    let startup_overhead_s = if sliced.is_some() && config.machine.startup_overhead_s.is_finite() {
        config.machine.startup_overhead_s.max(0.0)
    } else {
        0.0
    };
    total_estimated_time_s = total_estimated_time_s * time_scale + startup_overhead_s;

    let by_feature = role_totals
        .into_iter()
        .map(|(role, (len, vol, time_s))| {
            let pct = if total_filament_volume_mm3 > 1e-9 {
                (vol / total_filament_volume_mm3) * 100.0
            } else {
                0.0
            };
            FeatureBreakdown {
                role: role.label().to_owned(),
                length_mm: len,
                volume_mm3: vol,
                volume_percent: pct,
                estimated_time_s: time_s * time_scale,
            }
        })
        .collect();

    let mut issues = Vec::new();
    if !fits_bed {
        issues.push(PrintabilityIssue {
            severity: IssueSeverity::Critical,
            category: IssueCategory::Bounds,
            summary: format!(
                "Part extends outside the {:.0}x{:.0}x{:.0} mm build volume.",
                config.machine.bed_width_mm,
                config.machine.bed_depth_mm,
                config.machine.bed_height_mm
            ),
            affected_layers: Vec::new(),
            suggestion: "Run `plate.auto_arrange`, scale down via `plate.transform_object`, or select a larger machine profile.".to_owned(),
        });
    }

    if !is_manifold {
        issues.push(PrintabilityIssue {
            severity: IssueSeverity::Warning,
            category: IssueCategory::Manifold,
            summary: format!(
                "Mesh is non-manifold ({boundary_edges} boundary edges, {multi_sheet_edges} >2-face edges)."
            ),
            affected_layers: Vec::new(),
            suggestion: "Repair open edges / self-intersections in CAD before slicing if slice regions look incomplete.".to_owned(),
        });
    }

    if !floating_islands.is_empty() {
        let layers: Vec<usize> = floating_islands.iter().map(|i| i.layer_index).collect();
        issues.push(PrintabilityIssue {
            severity: IssueSeverity::Critical,
            category: IssueCategory::FloatingIsland,
            summary: format!(
                "Detected {} unsupported floating island(s) starting above a gap.",
                floating_islands.len()
            ),
            affected_layers: layers,
            suggestion: "Enable supports (`process.support.enabled = true`, e.g. `style: \"tree\"` or `\"snug\"`) or reorient the part flat on the bed.".to_owned(),
        });
    }

    if !thin_wall_dropped_layers.is_empty() {
        let severity = if config.process.wall_generator == WallGenerator::Classic {
            IssueSeverity::Warning
        } else {
            IssueSeverity::Info
        };
        issues.push(PrintabilityIssue {
            severity,
            category: IssueCategory::ThinWall,
            summary: format!(
                "{} layer(s) have solid cross-section area (>0.25 mm2) but no perimeter wall paths.",
                thin_wall_dropped_layers.len()
            ),
            affected_layers: thin_wall_dropped_layers.clone(),
            suggestion: "Enable Arachne variable-width walls (`process.wall_generator = \"arachne\"`) or reduce `process.outer_wall_width_mm`.".to_owned(),
        });
    }

    if overhang_triangle_area_mm2 > SIGNIFICANT_OVERHANG_AREA_MM2 && !config.process.support.enabled
    {
        issues.push(PrintabilityIssue {
            severity: IssueSeverity::Warning,
            category: IssueCategory::Overhang,
            summary: format!(
                "{overhang_triangle_area_mm2:.1} mm2 of downward surface exceeds {threshold_deg:.0} deg overhang (max {max_overhang_angle_deg:.1} deg) with supports disabled."
            ),
            affected_layers: Vec::new(),
            suggestion: "Enable supports (`process.support.enabled = true`) or lower overhang speed / add cooling.".to_owned(),
        });
    }

    let has_bed_adhesion = config.process.raft_layers > 0
        || matches!(config.process.effective_brim_type(), BrimType::MouseEars)
        || (matches!(
            config.process.effective_brim_type(),
            BrimType::OuterOnly | BrimType::OuterAndInner
        ) && config.process.brim_width_mm >= 2.0);
    if (bed_contact_area_mm2 < 25.0 || height_to_base_ratio > 3.5) && !has_bed_adhesion {
        issues.push(PrintabilityIssue {
            severity: IssueSeverity::Warning,
            category: IssueCategory::BedAdhesion,
            summary: format!(
                "Low bed stability (contact {bed_contact_area_mm2:.1} mm2, height/base ratio {height_to_base_ratio:.1})."
            ),
            affected_layers: vec![0],
            suggestion: "Add a brim (`process.brim_width_mm = 5.0`), mouse ears, or a raft to prevent warping or tipping.".to_owned(),
        });
    }

    if bridge_count > 0 && max_bridge_span_mm > 20.0 && !config.process.support.enabled {
        issues.push(PrintabilityIssue {
            severity: IssueSeverity::Info,
            category: IssueCategory::Bridge,
            summary: format!(
                "Detected {bridge_count} unsupported bridge segment(s) up to {max_bridge_span_mm:.1} mm."
            ),
            affected_layers: Vec::new(),
            suggestion: "Inspect bridge layer screenshots; enable supports or lower `process.bridge_speed_mm_s` if sagging occurs.".to_owned(),
        });
    }

    let overall_risk = if issues.iter().any(|i| i.severity == IssueSeverity::Critical) {
        PrintabilityRisk::High
    } else if issues.iter().any(|i| i.severity == IssueSeverity::Warning) {
        PrintabilityRisk::Medium
    } else {
        PrintabilityRisk::Low
    };

    PrintabilityReport {
        overall_risk,
        fits_bed,
        bounds_mm,
        size_mm,
        is_manifold,
        boundary_edges,
        non_manifold_edges: multi_sheet_edges,
        bed_contact_area_mm2,
        footprint_area_mm2,
        bed_contact_ratio,
        height_to_base_ratio,
        overhang_threshold_deg: threshold_deg,
        overhang_triangle_area_mm2,
        max_overhang_angle_deg,
        overhang_wall_length_mm,
        floating_islands,
        bridge_count,
        max_bridge_span_mm,
        total_bridge_length_mm,
        thin_wall_dropped_layers,
        min_wall_width_mm,
        sliced: sliced.is_some(),
        layer_count,
        total_filament_volume_mm3,
        total_filament_mass_g,
        total_estimated_time_s,
        by_feature,
        issues,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use layercraft_config::SupportStyle;
    use layercraft_geom::Triangle;
    use layercraft_mesh::prepare_for_plate;

    fn add_box(tris: &mut Vec<Triangle>, x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64) {
        let p000 = Point3::new(x0, y0, z0);
        let p100 = Point3::new(x1, y0, z0);
        let p110 = Point3::new(x1, y1, z0);
        let p010 = Point3::new(x0, y1, z0);
        let p001 = Point3::new(x0, y0, z1);
        let p101 = Point3::new(x1, y0, z1);
        let p111 = Point3::new(x1, y1, z1);
        let p011 = Point3::new(x0, y1, z1);
        // Bottom (normal -Z)
        tris.push(Triangle::new(p000, p110, p100));
        tris.push(Triangle::new(p000, p010, p110));
        // Top (normal +Z)
        tris.push(Triangle::new(p001, p101, p111));
        tris.push(Triangle::new(p001, p111, p011));
        // -Y
        tris.push(Triangle::new(p000, p100, p101));
        tris.push(Triangle::new(p000, p101, p001));
        // +Y
        tris.push(Triangle::new(p010, p111, p110));
        tris.push(Triangle::new(p010, p011, p111));
        // -X
        tris.push(Triangle::new(p000, p001, p011));
        tris.push(Triangle::new(p000, p011, p010));
        // +X
        tris.push(Triangle::new(p100, p110, p111));
        tris.push(Triangle::new(p100, p111, p101));
    }

    #[test]
    fn dfm_detects_overhangs_and_floating_islands_and_clears_with_supports() {
        // Vertical pillar + top beam + hanging block at X=16..24, Z=4..8 starting in mid-air.
        let mut tris = Vec::new();
        add_box(&mut tris, 0.0, 10.0, 0.0, 10.0, 0.0, 10.0);
        add_box(&mut tris, 10.0, 24.0, 0.0, 10.0, 8.0, 10.0);
        add_box(&mut tris, 16.0, 24.0, 0.0, 10.0, 4.0, 8.0);
        let raw = TriangleMesh::new(tris).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.4;
        cfg.process.first_layer_height_mm = 0.4;
        cfg.process.support.enabled = false;
        let mesh =
            prepare_for_plate(&raw, cfg.machine.bed_width_mm, cfg.machine.bed_depth_mm).unwrap();

        let unsup = crate::slice_single_mesh(&mesh, &cfg).unwrap();
        let rep_unsup = analyze_printability(&mesh, Some(&unsup), &cfg);
        assert_eq!(rep_unsup.overall_risk, PrintabilityRisk::High);
        assert!(!rep_unsup.floating_islands.is_empty());
        assert!(rep_unsup.overhang_triangle_area_mm2 > 50.0);

        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Snug;
        cfg.process.support.top_z_distance_mm = 0.0;
        let sup = crate::slice_single_mesh(&mesh, &cfg).unwrap();
        let rep_sup = analyze_printability(&mesh, Some(&sup), &cfg);
        assert!(
            rep_sup.floating_islands.len() < rep_unsup.floating_islands.len(),
            "supports should eliminate floating islands (unsup={}, sup={})",
            rep_unsup.floating_islands.len(),
            rep_sup.floating_islands.len()
        );
    }

    #[test]
    fn dfm_detects_thin_wall_collapse_in_classic_and_improves_with_arachne() {
        // Narrow 0.35 mm wall rib that collapses with 2x 0.42 mm classic walls.
        let mut tris = Vec::new();
        add_box(&mut tris, 0.0, 20.0, 0.0, 12.0, 0.0, 2.0);
        add_box(&mut tris, 0.0, 20.0, 5.825, 6.175, 2.0, 8.0);
        let raw = TriangleMesh::new(tris).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.4;
        cfg.process.first_layer_height_mm = 0.4;
        cfg.process.wall_generator = WallGenerator::Classic;
        let mesh =
            prepare_for_plate(&raw, cfg.machine.bed_width_mm, cfg.machine.bed_depth_mm).unwrap();

        let classic = crate::slice_single_mesh(&mesh, &cfg).unwrap();
        let rep_classic = analyze_printability(&mesh, Some(&classic), &cfg);
        assert!(!rep_classic.thin_wall_dropped_layers.is_empty());

        cfg.process.wall_generator = WallGenerator::Arachne;
        let arachne = crate::slice_single_mesh(&mesh, &cfg).unwrap();
        let rep_arachne = analyze_printability(&mesh, Some(&arachne), &cfg);
        assert!(
            rep_arachne.thin_wall_dropped_layers.len() < rep_classic.thin_wall_dropped_layers.len()
        );
    }

    #[test]
    fn dfm_reports_bed_contact_and_per_feature_breakdown() {
        let mut tris = Vec::new();
        add_box(&mut tris, 0.0, 20.0, 0.0, 20.0, 0.0, 10.0);
        let raw = TriangleMesh::new(tris).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.4;
        cfg.process.first_layer_height_mm = 0.4;
        let mesh =
            prepare_for_plate(&raw, cfg.machine.bed_width_mm, cfg.machine.bed_depth_mm).unwrap();
        let sliced = crate::slice_single_mesh(&mesh, &cfg).unwrap();
        let rep = analyze_printability(&mesh, Some(&sliced), &cfg);

        assert!(rep.fits_bed);
        assert!(rep.is_manifold);
        assert!((rep.bed_contact_area_mm2 - 400.0).abs() < 5.0);
        assert!((rep.bed_contact_ratio - 1.0).abs() < 0.05);
        assert!(rep.total_filament_volume_mm3 > 100.0);
        assert!(rep.total_filament_mass_g > 0.1);
        assert!(!rep.by_feature.is_empty());
        assert_eq!(rep.overall_risk, PrintabilityRisk::Low);
    }

    #[test]
    fn dfm_measures_max_bridge_span_as_single_segment_not_zigzag_sum() {
        let mut tris = Vec::new();
        add_box(&mut tris, 0.0, 20.0, 0.0, 20.0, 0.0, 10.0);
        let raw = TriangleMesh::new(tris).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.4;
        cfg.process.first_layer_height_mm = 0.4;
        let mesh =
            prepare_for_plate(&raw, cfg.machine.bed_width_mm, cfg.machine.bed_depth_mm).unwrap();
        let mut sliced = crate::slice_single_mesh(&mesh, &cfg).unwrap();

        let p = |x, y| layercraft_geom::Point2::from_mm(x, y).unwrap();
        let mut zig = Vec::new();
        for row in 0..10 {
            let y = 1.0 + (row as f64) * 0.45;
            if row % 2 == 0 {
                zig.push(p(116.0, y));
                zig.push(p(124.0, y));
            } else {
                zig.push(p(124.0, y));
                zig.push(p(116.0, y));
            }
        }
        sliced.layers[5].paths.push(ExtrusionPath {
            role: ExtrusionRole::Bridge,
            width_mm: 0.42,
            point_widths_mm: Vec::new(),
            height_mm: 0.4,
            speed_mm_s: 30.0,
            flow_ratio: 0.95,
            points: zig,
            closed: false,
            object_id: None,
            fan_percent: None,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        });

        let rep = analyze_printability(&mesh, Some(&sliced), &cfg);
        assert!(
            (rep.max_bridge_span_mm - 8.0).abs() < 1e-3,
            "expected max single bridge span ~8.0 mm, got {}",
            rep.max_bridge_span_mm
        );
        assert!(
            !rep.issues
                .iter()
                .any(|w| w.category == IssueCategory::Bridge)
        );
    }

    #[test]
    fn dfm_ignores_watertight_sub_micron_slivers_under_quantization() {
        // Closed 10x10x10 box with edge (p000, p100) subdivided by a vertex 0.3 um away from p000.
        // The mesh is strictly watertight (every edge has multiplicity 2), and the two sliver
        // triangles have area >> 1e-12 mm2 while collapsing to segments at 1 um quantization.
        let p000 = Point3::new(0.0, 0.0, 0.0);
        let p100 = Point3::new(10.0, 0.0, 0.0);
        let p110 = Point3::new(10.0, 10.0, 0.0);
        let p010 = Point3::new(0.0, 10.0, 0.0);
        let p001 = Point3::new(0.0, 0.0, 10.0);
        let p101 = Point3::new(10.0, 0.0, 10.0);
        let p111 = Point3::new(10.0, 10.0, 10.0);
        let p011 = Point3::new(0.0, 10.0, 10.0);
        let p_mid = Point3::new(3e-4, 0.0, 0.0);

        let tris = vec![
            // Bottom (-Z), splitting (p000, p110, p100) at p_mid
            Triangle::new(p000, p110, p_mid),
            Triangle::new(p_mid, p110, p100),
            Triangle::new(p000, p010, p110),
            // Top (+Z)
            Triangle::new(p001, p101, p111),
            Triangle::new(p001, p111, p011),
            // Front (-Y), splitting (p000, p100, p101) at p_mid
            Triangle::new(p000, p_mid, p101),
            Triangle::new(p_mid, p100, p101),
            Triangle::new(p000, p101, p001),
            // Back (+Y)
            Triangle::new(p010, p111, p110),
            Triangle::new(p010, p011, p111),
            // Left (-X)
            Triangle::new(p000, p001, p011),
            Triangle::new(p000, p011, p010),
            // Right (+X)
            Triangle::new(p100, p110, p111),
            Triangle::new(p100, p111, p101),
        ];

        let raw = TriangleMesh::new(tris).unwrap();
        let cfg = PrintConfig::default();
        let mesh =
            prepare_for_plate(&raw, cfg.machine.bed_width_mm, cfg.machine.bed_depth_mm).unwrap();
        let rep = analyze_printability(&mesh, None, &cfg);

        assert_eq!(rep.boundary_edges, 0);
        assert_eq!(rep.non_manifold_edges, 0);
        assert!(rep.is_manifold);
        assert!(
            !rep.issues
                .iter()
                .any(|w| w.category == IssueCategory::Manifold)
        );
    }

    fn extrude_xz_ccw(tris: &mut Vec<Triangle>, pts_xz: &[(f64, f64)], y0: f64, y1: f64) {
        let n = pts_xz.len();
        // Front face (y = y0, normal -Y): for CCW XZ loop (dx, dz), outward normal is -Y -> reverse winding
        // Fan triangulation assumes convex or star-shaped from v0; callers pass simple convex/monotone fans or we split into quads/tris.
        for i in 1..(n - 1) {
            let (x0, z0) = pts_xz[0];
            let (x1, z1) = pts_xz[i];
            let (x2, z2) = pts_xz[i + 1];
            tris.push(Triangle::new(
                Point3::new(x0, y0, z0),
                Point3::new(x1, y0, z1),
                Point3::new(x2, y0, z2),
            ));
            tris.push(Triangle::new(
                Point3::new(x0, y1, z0),
                Point3::new(x2, y1, z2),
                Point3::new(x1, y1, z1),
            ));
        }
        for i in 0..n {
            let (ax, az) = pts_xz[i];
            let (bx, bz) = pts_xz[(i + 1) % n];
            let a0 = Point3::new(ax, y0, az);
            let b0 = Point3::new(bx, y0, bz);
            let a1 = Point3::new(ax, y1, az);
            let b1 = Point3::new(bx, y1, bz);
            tris.push(Triangle::new(a0, a1, b1));
            tris.push(Triangle::new(a0, b1, b0));
        }
    }

    fn add_bridge_arch_mesh(
        span_mm: f64,
        pillar_w: f64,
        y_len: f64,
        h_gap: f64,
        h_beam: f64,
    ) -> Vec<Triangle> {
        let mut tris = Vec::new();
        let total_x = 2.0 * pillar_w + span_mm;
        let top_z = h_gap + h_beam;
        // Split cleanly into convex sub-regions? Just build outer shell directly via quads & y-cap rects!
        let mut add_quad = |a: Point3, b: Point3, c: Point3, d: Point3| {
            tris.push(Triangle::new(a, b, c));
            tris.push(Triangle::new(a, c, d));
        };
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        // Bottoms of pillars (normal -Z)
        add_quad(
            p(0.0, 0.0, 0.0),
            p(0.0, y_len, 0.0),
            p(pillar_w, y_len, 0.0),
            p(pillar_w, 0.0, 0.0),
        );
        add_quad(
            p(pillar_w + span_mm, 0.0, 0.0),
            p(pillar_w + span_mm, y_len, 0.0),
            p(total_x, y_len, 0.0),
            p(total_x, 0.0, 0.0),
        );
        // Top of beam (normal +Z)
        add_quad(
            p(0.0, 0.0, top_z),
            p(total_x, 0.0, top_z),
            p(total_x, y_len, top_z),
            p(0.0, y_len, top_z),
        );
        // Bridge ceiling at Z = h_gap (normal -Z)
        add_quad(
            p(pillar_w, 0.0, h_gap),
            p(pillar_w, y_len, h_gap),
            p(pillar_w + span_mm, y_len, h_gap),
            p(pillar_w + span_mm, 0.0, h_gap),
        );
        // Outer -X, +X
        add_quad(
            p(0.0, 0.0, 0.0),
            p(0.0, 0.0, top_z),
            p(0.0, y_len, top_z),
            p(0.0, y_len, 0.0),
        );
        add_quad(
            p(total_x, 0.0, 0.0),
            p(total_x, y_len, 0.0),
            p(total_x, y_len, top_z),
            p(total_x, 0.0, top_z),
        );
        // Inner arch walls (+X on left pillar, -X on right pillar)
        add_quad(
            p(pillar_w, 0.0, 0.0),
            p(pillar_w, y_len, 0.0),
            p(pillar_w, y_len, h_gap),
            p(pillar_w, 0.0, h_gap),
        );
        add_quad(
            p(pillar_w + span_mm, 0.0, 0.0),
            p(pillar_w + span_mm, 0.0, h_gap),
            p(pillar_w + span_mm, y_len, h_gap),
            p(pillar_w + span_mm, y_len, 0.0),
        );
        // -Y and +Y faces decomposed into 3 rectangles (left pillar, beam center, right pillar)
        for &(x0, x1, z0, z1) in &[
            (0.0, pillar_w, 0.0, top_z),
            (pillar_w, pillar_w + span_mm, h_gap, top_z),
            (pillar_w + span_mm, total_x, 0.0, top_z),
        ] {
            add_quad(
                p(x0, 0.0, z0),
                p(x1, 0.0, z0),
                p(x1, 0.0, z1),
                p(x0, 0.0, z1),
            );
            add_quad(
                p(x0, y_len, z0),
                p(x0, y_len, z1),
                p(x1, y_len, z1),
                p(x1, y_len, z0),
            );
        }
        tris
    }

    #[test]
    fn dfm_ignores_chamfers_short_bridges_and_counterbores() {
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.2;
        cfg.process.first_layer_height_mm = 0.2;

        // 1) Closed 46.5 deg bottom chamfer frustum + upper block (simulating 45 deg CAD chamfer faceting).
        let flare = (46.5_f64).to_radians().tan() * 1.0;
        let b0 = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(20.0, 0.0, 0.0),
            Point3::new(20.0, 20.0, 0.0),
            Point3::new(0.0, 20.0, 0.0),
        ];
        let b1 = [
            Point3::new(-flare, -flare, 1.0),
            Point3::new(20.0 + flare, -flare, 1.0),
            Point3::new(20.0 + flare, 20.0 + flare, 1.0),
            Point3::new(-flare, 20.0 + flare, 1.0),
        ];
        let b2 = [
            Point3::new(-flare, -flare, 6.0),
            Point3::new(20.0 + flare, -flare, 6.0),
            Point3::new(20.0 + flare, 20.0 + flare, 6.0),
            Point3::new(-flare, 20.0 + flare, 6.0),
        ];
        let mut chamfer_tris = vec![
            // Bottom (-Z)
            Triangle::new(b0[0], b0[2], b0[1]),
            Triangle::new(b0[0], b0[3], b0[2]),
            // Top (+Z)
            Triangle::new(b2[0], b2[1], b2[2]),
            Triangle::new(b2[0], b2[2], b2[3]),
        ];
        for i in 0..4 {
            let j = (i + 1) % 4;
            chamfer_tris.push(Triangle::new(b0[i], b0[j], b1[j]));
            chamfer_tris.push(Triangle::new(b0[i], b1[j], b1[i]));
            chamfer_tris.push(Triangle::new(b1[i], b1[j], b2[j]));
            chamfer_tris.push(Triangle::new(b1[i], b2[j], b2[i]));
        }
        let chamfer_mesh = prepare_for_plate(
            &TriangleMesh::new(chamfer_tris).unwrap(),
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        let chamfer_sliced = crate::slice_single_mesh(&chamfer_mesh, &cfg).unwrap();
        let chamfer_rep = analyze_printability(&chamfer_mesh, Some(&chamfer_sliced), &cfg);
        assert_eq!(chamfer_rep.overhang_triangle_area_mm2, 0.0);
        assert!(
            !chamfer_rep
                .issues
                .iter()
                .any(|w| w.category == IssueCategory::Overhang)
        );
        assert_eq!(chamfer_rep.overall_risk, PrintabilityRisk::Low);

        // 2) Anchored 10 mm bridge arch (well under 20 mm bridge limit).
        let bridge_mesh = prepare_for_plate(
            &TriangleMesh::new(add_bridge_arch_mesh(10.0, 5.0, 10.0, 4.0, 2.0)).unwrap(),
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        let bridge_sliced = crate::slice_single_mesh(&bridge_mesh, &cfg).unwrap();
        let bridge_rep = analyze_printability(&bridge_mesh, Some(&bridge_sliced), &cfg);
        assert!(bridge_rep.bridge_count > 0);
        assert_eq!(bridge_rep.overhang_triangle_area_mm2, 0.0);
        assert!(
            !bridge_rep
                .issues
                .iter()
                .any(|w| w.category == IssueCategory::Overhang)
        );

        // 3) Enclosed stepped square counterbore: outer [0..20]^2, lower hole [5..15]^2 (Z=0..4) stepping to [7..13]^2 (Z=4..8).
        let mut cb_tris = Vec::new();
        let mut add_quad = |a: Point3, b: Point3, c: Point3, d: Point3| {
            cb_tris.push(Triangle::new(a, b, c));
            cb_tris.push(Triangle::new(a, c, d));
        };
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        // Outer walls [0..20]^2, Z=0..8
        add_quad(
            p(0.0, 0.0, 0.0),
            p(20.0, 0.0, 0.0),
            p(20.0, 0.0, 8.0),
            p(0.0, 0.0, 8.0),
        );
        add_quad(
            p(20.0, 20.0, 0.0),
            p(0.0, 20.0, 0.0),
            p(0.0, 20.0, 8.0),
            p(20.0, 20.0, 8.0),
        );
        add_quad(
            p(0.0, 20.0, 0.0),
            p(0.0, 0.0, 0.0),
            p(0.0, 0.0, 8.0),
            p(0.0, 20.0, 8.0),
        );
        add_quad(
            p(20.0, 0.0, 0.0),
            p(20.0, 20.0, 0.0),
            p(20.0, 20.0, 8.0),
            p(20.0, 0.0, 8.0),
        );
        // Bottom Z=0 annulus [0..20]^2 \ [5..15]^2 (4 strips, normal -Z)
        for &(x0, x1, y0, y1) in &[
            (0.0, 20.0, 0.0, 5.0),
            (0.0, 20.0, 15.0, 20.0),
            (0.0, 5.0, 5.0, 15.0),
            (15.0, 20.0, 5.0, 15.0),
        ] {
            add_quad(
                p(x0, y0, 0.0),
                p(x0, y1, 0.0),
                p(x1, y1, 0.0),
                p(x1, y0, 0.0),
            );
        }
        // Top Z=8 annulus [0..20]^2 \ [7..13]^2 (4 strips, normal +Z)
        for &(x0, x1, y0, y1) in &[
            (0.0, 20.0, 0.0, 7.0),
            (0.0, 20.0, 13.0, 20.0),
            (0.0, 7.0, 7.0, 13.0),
            (13.0, 20.0, 7.0, 13.0),
        ] {
            add_quad(
                p(x0, y0, 8.0),
                p(x1, y0, 8.0),
                p(x1, y1, 8.0),
                p(x0, y1, 8.0),
            );
        }
        // Counterbore step ceiling Z=4 annulus [5..15]^2 \ [7..13]^2 (normal -Z)
        for &(x0, x1, y0, y1) in &[
            (5.0, 15.0, 5.0, 7.0),
            (5.0, 15.0, 13.0, 15.0),
            (5.0, 7.0, 7.0, 13.0),
            (13.0, 15.0, 7.0, 13.0),
        ] {
            add_quad(
                p(x0, y0, 4.0),
                p(x0, y1, 4.0),
                p(x1, y1, 4.0),
                p(x1, y0, 4.0),
            );
        }
        // Lower bore inner walls [5..15]^2, Z=0..4 (normals inward)
        add_quad(
            p(5.0, 5.0, 0.0),
            p(5.0, 5.0, 4.0),
            p(15.0, 5.0, 4.0),
            p(15.0, 5.0, 0.0),
        );
        add_quad(
            p(15.0, 15.0, 0.0),
            p(15.0, 15.0, 4.0),
            p(5.0, 15.0, 4.0),
            p(5.0, 15.0, 0.0),
        );
        add_quad(
            p(5.0, 15.0, 0.0),
            p(5.0, 15.0, 4.0),
            p(5.0, 5.0, 4.0),
            p(5.0, 5.0, 0.0),
        );
        add_quad(
            p(15.0, 5.0, 0.0),
            p(15.0, 5.0, 4.0),
            p(15.0, 15.0, 4.0),
            p(15.0, 15.0, 0.0),
        );
        // Upper bore inner walls [7..13]^2, Z=4..8 (normals inward)
        add_quad(
            p(7.0, 7.0, 4.0),
            p(7.0, 7.0, 8.0),
            p(13.0, 7.0, 8.0),
            p(13.0, 7.0, 4.0),
        );
        add_quad(
            p(13.0, 13.0, 4.0),
            p(13.0, 13.0, 8.0),
            p(7.0, 13.0, 8.0),
            p(7.0, 13.0, 4.0),
        );
        add_quad(
            p(7.0, 13.0, 4.0),
            p(7.0, 13.0, 8.0),
            p(7.0, 7.0, 8.0),
            p(7.0, 7.0, 4.0),
        );
        add_quad(
            p(13.0, 7.0, 4.0),
            p(13.0, 7.0, 8.0),
            p(13.0, 13.0, 8.0),
            p(13.0, 13.0, 4.0),
        );

        let cb_mesh = prepare_for_plate(
            &TriangleMesh::new(cb_tris).unwrap(),
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        let cb_sliced = crate::slice_single_mesh(&cb_mesh, &cfg).unwrap();
        let cb_rep = analyze_printability(&cb_mesh, Some(&cb_sliced), &cfg);
        assert_eq!(cb_rep.overhang_triangle_area_mm2, 0.0);
        assert!(
            !cb_rep
                .issues
                .iter()
                .any(|w| w.category == IssueCategory::Overhang)
        );
    }

    #[test]
    fn dfm_flags_steep_ramps_cantilevers_and_long_bridges() {
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.2;
        cfg.process.first_layer_height_mm = 0.2;

        // 1) 60 deg steep overhang ramp (Z = 0..6, overhang slope dx = 6 * tan(60 deg)).
        let dx = 6.0 * (60.0_f64).to_radians().tan();
        let mut ramp_tris = Vec::new();
        extrude_xz_ccw(
            &mut ramp_tris,
            &[(0.0, 0.0), (8.0, 0.0), (8.0 + dx, 6.0), (0.0, 6.0)],
            0.0,
            10.0,
        );
        let ramp_mesh = prepare_for_plate(
            &TriangleMesh::new(ramp_tris).unwrap(),
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        let ramp_sliced = crate::slice_single_mesh(&ramp_mesh, &cfg).unwrap();
        let ramp_rep = analyze_printability(&ramp_mesh, Some(&ramp_sliced), &cfg);
        assert!(ramp_rep.overhang_triangle_area_mm2 > 20.0);
        assert!(
            ramp_rep
                .issues
                .iter()
                .any(|w| w.category == IssueCategory::Overhang)
        );

        // 2) Unanchored 12 mm cantilever L-bracket (single connected solid per layer, no floating island).
        let mut cant_tris = Vec::new();
        let mut add_quad = |a: Point3, b: Point3, c: Point3, d: Point3| {
            cant_tris.push(Triangle::new(a, b, c));
            cant_tris.push(Triangle::new(a, c, d));
        };
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let y_len = 10.0;
        add_quad(
            p(0.0, 0.0, 0.0),
            p(0.0, y_len, 0.0),
            p(6.0, y_len, 0.0),
            p(6.0, 0.0, 0.0),
        );
        add_quad(
            p(0.0, 0.0, 6.0),
            p(18.0, 0.0, 6.0),
            p(18.0, y_len, 6.0),
            p(0.0, y_len, 6.0),
        );
        add_quad(
            p(6.0, 0.0, 4.0),
            p(6.0, y_len, 4.0),
            p(18.0, y_len, 4.0),
            p(18.0, 0.0, 4.0),
        );
        add_quad(
            p(0.0, 0.0, 0.0),
            p(0.0, 0.0, 6.0),
            p(0.0, y_len, 6.0),
            p(0.0, y_len, 0.0),
        );
        add_quad(
            p(6.0, 0.0, 0.0),
            p(6.0, y_len, 0.0),
            p(6.0, y_len, 4.0),
            p(6.0, 0.0, 4.0),
        );
        add_quad(
            p(18.0, 0.0, 4.0),
            p(18.0, y_len, 4.0),
            p(18.0, y_len, 6.0),
            p(18.0, 0.0, 6.0),
        );
        for &(x0, x1, z0, z1) in &[(0.0, 6.0, 0.0, 6.0), (6.0, 18.0, 4.0, 6.0)] {
            add_quad(
                p(x0, 0.0, z0),
                p(x1, 0.0, z0),
                p(x1, 0.0, z1),
                p(x0, 0.0, z1),
            );
            add_quad(
                p(x0, y_len, z0),
                p(x0, y_len, z1),
                p(x1, y_len, z1),
                p(x1, y_len, z0),
            );
        }
        let cant_mesh = prepare_for_plate(
            &TriangleMesh::new(cant_tris).unwrap(),
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        let cant_sliced = crate::slice_single_mesh(&cant_mesh, &cfg).unwrap();
        let cant_rep = analyze_printability(&cant_mesh, Some(&cant_sliced), &cfg);
        assert!(cant_rep.overhang_triangle_area_mm2 > 50.0);
        assert!(
            cant_rep
                .issues
                .iter()
                .any(|w| w.category == IssueCategory::Overhang)
        );

        // 3) Long 26 mm wide bridge (> 20 mm limit) must still trigger Overhang.
        let long_bridge_mesh = prepare_for_plate(
            &TriangleMesh::new(add_bridge_arch_mesh(26.0, 5.0, 10.0, 4.0, 2.0)).unwrap(),
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        let long_bridge_sliced = crate::slice_single_mesh(&long_bridge_mesh, &cfg).unwrap();
        let long_bridge_rep =
            analyze_printability(&long_bridge_mesh, Some(&long_bridge_sliced), &cfg);
        assert!(long_bridge_rep.overhang_triangle_area_mm2 > 200.0);
        assert!(
            long_bridge_rep
                .issues
                .iter()
                .any(|w| w.category == IssueCategory::Overhang)
        );
    }

    #[test]
    fn dfm_report_applies_machine_startup_overhead_and_time_scale() {
        let mut tris = Vec::new();
        add_box(&mut tris, 0.0, 20.0, 0.0, 20.0, 0.0, 4.0);
        let mesh = prepare_for_plate(&TriangleMesh::new(tris).unwrap(), 250.0, 250.0).unwrap();
        let base_cfg = PrintConfig::default();
        let sliced = crate::slice_single_mesh(&mesh, &base_cfg).unwrap();
        let base_rep = analyze_printability(&mesh, Some(&sliced), &base_cfg);
        assert!(base_rep.total_estimated_time_s > 0.0);

        let mut cal_cfg = base_cfg.clone();
        cal_cfg.machine.startup_overhead_s = 500.0;
        cal_cfg.machine.time_estimate_scale = 1.25;
        let cal_rep = analyze_printability(&mesh, Some(&sliced), &cal_cfg);
        assert!(
            (cal_rep.total_estimated_time_s - (base_rep.total_estimated_time_s * 1.25 + 500.0))
                .abs()
                < 1e-4
        );
        for (bf, cf) in base_rep.by_feature.iter().zip(cal_rep.by_feature.iter()) {
            assert_eq!(bf.role, cf.role);
            assert!((cf.estimated_time_s - bf.estimated_time_s * 1.25).abs() < 1e-4);
        }
    }
}
