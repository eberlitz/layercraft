//! 2D Voronoi medial-axis extraction and local thickness queries.
//!
//! Confined to `layercraft-clip` so the underlying `boostvoronoi` kernel never
//! leaks into higher crates; all public types use `layercraft-geom` primitives
//! and millimeter scalars.

use std::sync::{Arc, OnceLock};

use boostvoronoi::prelude::{Builder, Cell, Line, Point, SourceCategory};
use layercraft_geom::{ExPolygon, NM_PER_MM, Point2, Polygon};

use crate::ClipError;

#[inline]
fn fast_hypot(dx: f64, dy: f64) -> f64 {
    (dx * dx + dy * dy).sqrt()
}

/// Internal Voronoi quantization step in nanometers (`1_000 nm = 1 µm`).
const VORONOI_SCALE_NM: i64 = 1_000;
const VORONOI_UNIT_MM: f64 = (VORONOI_SCALE_NM as f64) / (NM_PER_MM as f64);

/// Maximum chord deviation step (mm) when sampling parabolic Voronoi edges.
const PARABOLA_STEP_MM: f64 = 0.10;

/// Minimum clearance radius (mm) required for a Voronoi vertex anchor.
const MIN_ANCHOR_RADIUS_MM: f64 = 0.005;

/// Corner-bisector slope threshold (`|dr| / chord_len > 0.50` removes bisectors
/// of boundary corners with opening angle `> 60°` whose endpoint lies on ∂R).
const CORNER_BISECTOR_SLOPE_LIMIT: f64 = 0.50;

/// A sampled point on the medial axis with its exact boundary clearance radius.
#[derive(Debug, Clone, PartialEq)]
pub struct MedialSample {
    pub point: Point2,
    pub radius_mm: f64,
}

/// A pruned interior medial-axis edge represented as a sampled polyline.
#[derive(Debug, Clone, PartialEq)]
pub struct MedialEdge {
    pub samples: Vec<MedialSample>,
}

#[derive(Debug, Clone, Copy)]
struct CachedMedialSeg {
    ax: f64,
    ay: f64,
    dx: f64,
    dy: f64,
    len2: f64,
    ra: f64,
    dr: f64,
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    r_max: f64,
}

#[derive(Debug, Clone)]
struct CachedMedialEdge {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    max_r: f64,
    segs: Vec<CachedMedialSeg>,
}

#[derive(Debug, Clone, Default)]
struct MedialQueryCache {
    anchors: Vec<(f64, f64, f64)>,
    edges: Vec<CachedMedialEdge>,
}

/// Pruned interior medial-axis skeleton and vertex thickness anchors for one `ExPolygon`.
#[derive(Debug, Clone, Default)]
pub struct MedialAxis {
    pub edges: Vec<MedialEdge>,
    pub anchors: Vec<MedialSample>,
    query_cache: Arc<OnceLock<MedialQueryCache>>,
}

impl PartialEq for MedialAxis {
    fn eq(&self, other: &Self) -> bool {
        self.edges == other.edges && self.anchors == other.anchors
    }
}

#[derive(Debug, Clone, Copy)]
struct SegMm {
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
}

impl SegMm {
    fn start(self) -> (f64, f64) {
        (self.ax, self.ay)
    }

    fn end(self) -> (f64, f64) {
        (self.bx, self.by)
    }
}

#[inline]
fn aabb_min_dist(px: f64, py: f64, min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> f64 {
    let dx = if px < min_x {
        min_x - px
    } else if px > max_x {
        px - max_x
    } else {
        0.0
    };
    let dy = if py < min_y {
        min_y - py
    } else if py > max_y {
        py - max_y
    } else {
        0.0
    };
    fast_hypot(dx, dy)
}

impl MedialAxis {
    fn get_or_build_query_cache(&self) -> &MedialQueryCache {
        self.query_cache.get_or_init(|| {
            let anchors = self
                .anchors
                .iter()
                .map(|a| {
                    let (mx, my) = a.point.to_mm();
                    (mx, my, a.radius_mm)
                })
                .collect();

            let mut edges = Vec::with_capacity(self.edges.len());
            for edge in &self.edges {
                let mut e_min_x = f64::INFINITY;
                let mut e_min_y = f64::INFINITY;
                let mut e_max_x = f64::NEG_INFINITY;
                let mut e_max_y = f64::NEG_INFINITY;
                let mut e_max_r = 0.0_f64;
                let mut segs = Vec::with_capacity(edge.samples.len().saturating_sub(1));

                for pair in edge.samples.windows(2) {
                    let (Some(sa), Some(sb)) = (pair.first(), pair.get(1)) else {
                        continue;
                    };
                    let (ax, ay) = sa.point.to_mm();
                    let (bx, by) = sb.point.to_mm();
                    let dx = bx - ax;
                    let dy = by - ay;
                    let len2 = dx * dx + dy * dy;
                    let min_x = ax.min(bx);
                    let min_y = ay.min(by);
                    let max_x = ax.max(bx);
                    let max_y = ay.max(by);
                    let r_max = sa.radius_mm.max(sb.radius_mm);
                    e_min_x = e_min_x.min(min_x);
                    e_min_y = e_min_y.min(min_y);
                    e_max_x = e_max_x.max(max_x);
                    e_max_y = e_max_y.max(max_y);
                    e_max_r = e_max_r.max(r_max);
                    segs.push(CachedMedialSeg {
                        ax,
                        ay,
                        dx,
                        dy,
                        len2,
                        ra: sa.radius_mm,
                        dr: sb.radius_mm - sa.radius_mm,
                        min_x,
                        min_y,
                        max_x,
                        max_y,
                        r_max,
                    });
                }
                if !segs.is_empty() {
                    edges.push(CachedMedialEdge {
                        min_x: e_min_x,
                        min_y: e_min_y,
                        max_x: e_max_x,
                        max_y: e_max_y,
                        max_r: e_max_r,
                        segs,
                    });
                }
            }

            MedialQueryCache { anchors, edges }
        })
    }

    /// Query the local wall thickness (`2 * radius_mm`, in mm) and nearest tangent
    /// medial-axis partner `(mx, my)` for a point `(px, py)` lying at inward offset
    /// `inset_mm` from the boundary of the source polygon.
    pub fn query_thickness_at(
        &self,
        px: f64,
        py: f64,
        inset_mm: f64,
        min_radius_mm: f64,
    ) -> Option<(f64, (f64, f64))> {
        let cache = self.get_or_build_query_cache();
        let mut best_score = f64::INFINITY;
        let mut best: Option<(f64, (f64, f64))> = None;

        for &(mx, my, r) in &cache.anchors {
            if r < min_radius_mm {
                continue;
            }
            let dist = fast_hypot(px - mx, py - my);
            let target = (r - inset_mm).max(0.0);
            let score = (dist - target).abs() + 1e-4 * dist;
            if score < best_score {
                best_score = score;
                best = Some((2.0 * r, (mx, my)));
            }
        }

        for edge in &cache.edges {
            if edge.max_r < min_radius_mm {
                continue;
            }
            let edge_box_dist =
                aabb_min_dist(px, py, edge.min_x, edge.min_y, edge.max_x, edge.max_y);
            if edge_box_dist - (edge.max_r - inset_mm).max(0.0) > best_score {
                continue;
            }

            for (seg_idx, seg) in edge.segs.iter().enumerate() {
                if seg.r_max < min_radius_mm {
                    continue;
                }
                let seg_box_dist =
                    aabb_min_dist(px, py, seg.min_x, seg.min_y, seg.max_x, seg.max_y);
                if seg_box_dist - (seg.r_max - inset_mm).max(0.0) > best_score {
                    continue;
                }

                let t = if seg.len2 > 1e-12 {
                    (((px - seg.ax) * seg.dx + (py - seg.ay) * seg.dy) / seg.len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };

                let candidates: &[f64] = if seg_idx == 0 {
                    &[0.0, t, 1.0]
                } else {
                    &[t, 1.0]
                };
                for &cand_t in candidates {
                    let r = seg.ra + cand_t * seg.dr;
                    if r < min_radius_mm {
                        continue;
                    }
                    let mx = seg.ax + cand_t * seg.dx;
                    let my = seg.ay + cand_t * seg.dy;
                    let dist = fast_hypot(px - mx, py - my);
                    let target = (r - inset_mm).max(0.0);
                    let score = (dist - target).abs() + 1e-4 * dist;
                    if score < best_score {
                        best_score = score;
                        best = Some((2.0 * r, (mx, my)));
                    }
                }
            }
        }

        best
    }
}

/// Compute the pruned interior Voronoi medial axis and vertex anchors for `region`.
pub fn medial_axis(region: &ExPolygon) -> Result<MedialAxis, ClipError> {
    if region.area_mm2() < 1e-4 {
        return Ok(MedialAxis::default());
    }
    match medial_axis_with_eps(region, 5_000) {
        Ok(axis)
            if !axis.edges.is_empty() || !axis.anchors.is_empty() || region.area_mm2() < 0.02 =>
        {
            Ok(axis)
        }
        _ => medial_axis_with_eps(region, 15_000),
    }
}

fn medial_axis_with_eps(region: &ExPolygon, simplify_eps_nm: i64) -> Result<MedialAxis, ClipError> {
    let mut simplified_outer = crate::simplify(&region.outer, simplify_eps_nm);
    simplified_outer.ensure_ccw();
    let mut contours: Vec<Polygon> = Vec::with_capacity(1 + region.holes.len());
    contours.push(simplified_outer);
    for hole in &region.holes {
        let mut sh = crate::simplify(hole, simplify_eps_nm);
        sh.ensure_cw();
        contours.push(sh);
    }

    let mut min_qx = i64::MAX;
    let mut min_qy = i64::MAX;
    let mut any_point = false;
    for poly in &contours {
        for p in &poly.points {
            let qx = p.x.div_euclid(VORONOI_SCALE_NM);
            let qy = p.y.div_euclid(VORONOI_SCALE_NM);
            min_qx = min_qx.min(qx);
            min_qy = min_qy.min(qy);
            any_point = true;
        }
    }
    if !any_point {
        return Ok(MedialAxis::default());
    }

    let mut segs_i32: Vec<Line<i32>> = Vec::new();
    let mut segs_mm: Vec<SegMm> = Vec::new();

    for poly in &contours {
        let mut qpts: Vec<(i32, i32)> = Vec::with_capacity(poly.points.len());
        for p in &poly.points {
            let qx64 = ((p.x as f64) / (VORONOI_SCALE_NM as f64)).round() as i64 - min_qx;
            let qy64 = ((p.y as f64) / (VORONOI_SCALE_NM as f64)).round() as i64 - min_qy;
            let qx = i32::try_from(qx64)
                .map_err(|_| ClipError::InvalidParameter("coordinates out of i32 Voronoi range"))?;
            let qy = i32::try_from(qy64)
                .map_err(|_| ClipError::InvalidParameter("coordinates out of i32 Voronoi range"))?;
            if qpts.last().copied() != Some((qx, qy)) {
                qpts.push((qx, qy));
            }
        }
        clean_quantized_contour(&mut qpts);
        if qpts.len() < 3 {
            continue;
        }
        let n = qpts.len();
        for i in 0..n {
            let (Some(&a), Some(&b)) = (qpts.get(i), qpts.get((i + 1) % n)) else {
                continue;
            };
            if a == b {
                continue;
            }
            segs_i32.push(Line::new(
                Point { x: a.0, y: a.1 },
                Point { x: b.0, y: b.1 },
            ));
            segs_mm.push(SegMm {
                ax: (a.0 as i64 + min_qx) as f64 * VORONOI_UNIT_MM,
                ay: (a.1 as i64 + min_qy) as f64 * VORONOI_UNIT_MM,
                bx: (b.0 as i64 + min_qx) as f64 * VORONOI_UNIT_MM,
                by: (b.1 as i64 + min_qy) as f64 * VORONOI_UNIT_MM,
            });
        }
    }

    if segs_i32.len() < 3 {
        return Ok(MedialAxis::default());
    }

    let mut contours_iter = contours.iter();
    let Some(outer_ring) = contours_iter.next().and_then(LoopMmAabb::from_polygon) else {
        return Ok(MedialAxis::default());
    };
    let hole_rings: Vec<LoopMmAabb> = contours_iter.filter_map(LoopMmAabb::from_polygon).collect();

    let diagram = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        Builder::<i32>::default()
            .with_segments(segs_i32.iter())
            .and_then(|b| b.build())
    }))
    .map_err(|_| ClipError::KernelFailure(-1))?
    .map_err(|_| ClipError::KernelFailure(-1))?;

    let to_world = |vx: f64, vy: f64| -> (f64, f64) {
        (
            (vx + min_qx as f64) * VORONOI_UNIT_MM,
            (vy + min_qy as f64) * VORONOI_UNIT_MM,
        )
    };

    let mut anchors = Vec::new();
    for v in diagram.vertices() {
        if v.is_site_point() {
            continue;
        }
        let (wx, wy) = to_world(v.x(), v.y());
        if !wx.is_finite()
            || !wy.is_finite()
            || !point_in_rings_mm(wx, wy, &outer_ring, &hole_rings)
        {
            continue;
        }
        let Ok(inc_edge) = v.get_incident_edge() else {
            continue;
        };
        let Ok(edge) = diagram.edge(inc_edge) else {
            continue;
        };
        let Ok(cell_id) = edge.cell() else {
            continue;
        };
        let Ok(cell) = diagram.cell(cell_id) else {
            continue;
        };
        let Some(r) = clearance_radius_mm(wx, wy, cell, &segs_mm) else {
            continue;
        };
        if r >= MIN_ANCHOR_RADIUS_MM
            && let Ok(pt) = Point2::from_mm(wx, wy)
        {
            anchors.push(MedialSample {
                point: pt,
                radius_mm: r,
            });
        }
    }

    let mut edges = Vec::new();
    for edge in diagram.edges() {
        if !edge.is_primary() {
            continue;
        }
        let Ok(twin_id) = edge.twin() else {
            continue;
        };
        if edge.id().usize() >= twin_id.usize() {
            continue;
        }
        let Some(v0_id) = edge.vertex0() else {
            continue;
        };
        let Ok(Some(v1_id)) = diagram.edge_get_vertex1(edge.id()) else {
            continue;
        };
        let (Ok(v0), Ok(v1)) = (diagram.vertex(v0_id), diagram.vertex(v1_id)) else {
            continue;
        };
        let p0 = to_world(v0.x(), v0.y());
        let p1 = to_world(v1.x(), v1.y());
        if !p0.0.is_finite() || !p0.1.is_finite() || !p1.0.is_finite() || !p1.1.is_finite() {
            continue;
        }
        let chord_len = fast_hypot(p1.0 - p0.0, p1.1 - p0.1);
        if chord_len < 1e-5 {
            continue;
        }

        let Ok(cell_a) = edge.cell().and_then(|cid| diagram.cell(cid)) else {
            continue;
        };
        let Ok(cell_b) = diagram
            .edge(twin_id)
            .and_then(|tw| tw.cell())
            .and_then(|cid| diagram.cell(cid))
        else {
            continue;
        };

        let pts_mm = if edge.is_curved() {
            discretize_curved_pair(p0, p1, cell_a, cell_b, &segs_mm, PARABOLA_STEP_MM)
        } else {
            vec![p0, p1]
        };
        if pts_mm.len() < 2 {
            continue;
        }

        let mid_idx = pts_mm.len() / 2;
        let mid_pt = if pts_mm.len() == 2 {
            (0.5 * (p0.0 + p1.0), 0.5 * (p0.1 + p1.1))
        } else if let Some(&mp) = pts_mm.get(mid_idx) {
            mp
        } else {
            continue;
        };
        if !point_in_rings_mm(mid_pt.0, mid_pt.1, &outer_ring, &hole_rings) {
            continue;
        }

        let mut samples = Vec::with_capacity(pts_mm.len());
        for (x, y) in pts_mm {
            let ra = clearance_radius_mm(x, y, cell_a, &segs_mm);
            let rb = clearance_radius_mm(x, y, cell_b, &segs_mm);
            let Some(r) = (match (ra, rb) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (Some(a), None) => Some(a),
                (None, Some(b)) => Some(b),
                (None, None) => None,
            }) else {
                samples.clear();
                break;
            };
            let Ok(pt) = Point2::from_mm(x, y) else {
                samples.clear();
                break;
            };
            samples.push(MedialSample {
                point: pt,
                radius_mm: r,
            });
        }
        if samples.len() < 2 {
            continue;
        }

        if let (Some(first), Some(last)) = (samples.first(), samples.last()) {
            let r_min = first.radius_mm.min(last.radius_mm);
            let dr = (last.radius_mm - first.radius_mm).abs();
            if r_min < MIN_ANCHOR_RADIUS_MM && (dr / chord_len) > CORNER_BISECTOR_SLOPE_LIMIT {
                continue;
            }
        }

        edges.push(MedialEdge { samples });
    }

    Ok(MedialAxis {
        edges,
        anchors,
        query_cache: Arc::new(OnceLock::new()),
    })
}

#[inline]
fn is_collinear_or_backtrack(prev: (i32, i32), curr: (i32, i32), next: (i32, i32)) -> bool {
    let cross = (curr.0 as i64 - prev.0 as i64) * (next.1 as i64 - curr.1 as i64)
        - (curr.1 as i64 - prev.1 as i64) * (next.0 as i64 - curr.0 as i64);
    prev == next || cross == 0
}

fn clean_quantized_contour(pts: &mut Vec<(i32, i32)>) {
    let mut stack: Vec<(i32, i32)> = Vec::with_capacity(pts.len());
    for &p in pts.iter() {
        while let Some(&curr) = stack.last() {
            if curr == p {
                stack.pop();
                continue;
            }
            if stack.len() >= 2
                && let Some(&prev) = stack.get(stack.len() - 2)
                && is_collinear_or_backtrack(prev, curr, p)
            {
                stack.pop();
                continue;
            }
            break;
        }
        stack.push(p);
    }

    let mut head = 0usize;
    while stack.len().saturating_sub(head) >= 3 {
        let len = stack.len();
        let (Some(&first), Some(&second), Some(&last)) =
            (stack.get(head), stack.get(head + 1), stack.last())
        else {
            break;
        };
        if last == first || is_collinear_or_backtrack(last, first, second) {
            head += 1;
            continue;
        }
        if let Some(&prev_last) = stack.get(len - 2)
            && is_collinear_or_backtrack(prev_last, last, first)
        {
            stack.pop();
            continue;
        }
        break;
    }
    if head > 0 {
        stack.drain(..head);
    }
    *pts = stack;
}

fn site_point_mm(cell: &Cell, segs_mm: &[SegMm]) -> Option<(f64, f64)> {
    let seg = segs_mm.get(cell.source_index().usize())?;
    match cell.source_category() {
        SourceCategory::SegmentStart | SourceCategory::SinglePoint => Some(seg.start()),
        SourceCategory::SegmentEnd => Some(seg.end()),
        SourceCategory::Segment => None,
    }
}

fn clearance_radius_mm(x: f64, y: f64, cell: &Cell, segs_mm: &[SegMm]) -> Option<f64> {
    let seg = segs_mm.get(cell.source_index().usize())?;
    let r = match cell.source_category() {
        SourceCategory::SegmentStart | SourceCategory::SinglePoint => {
            fast_hypot(x - seg.ax, y - seg.ay)
        }
        SourceCategory::SegmentEnd => fast_hypot(x - seg.bx, y - seg.by),
        SourceCategory::Segment => point_to_segment_dist_mm(x, y, *seg),
    };
    r.is_finite().then_some(r)
}

#[inline]
fn point_to_segment_dist_mm(px: f64, py: f64, seg: SegMm) -> f64 {
    let dx = seg.bx - seg.ax;
    let dy = seg.by - seg.ay;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-18 {
        return fast_hypot(px - seg.ax, py - seg.ay);
    }
    let t = (((px - seg.ax) * dx + (py - seg.ay) * dy) / len2).clamp(0.0, 1.0);
    let qx = seg.ax + t * dx;
    let qy = seg.ay + t * dy;
    fast_hypot(px - qx, py - qy)
}

fn discretize_curved_pair(
    v0: (f64, f64),
    v1: (f64, f64),
    cell_a: &Cell,
    cell_b: &Cell,
    segs_mm: &[SegMm],
    max_step_mm: f64,
) -> Vec<(f64, f64)> {
    let (focus_opt, seg_opt) = match (cell_a.source_category(), cell_b.source_category()) {
        (SourceCategory::Segment, _) => (
            site_point_mm(cell_b, segs_mm),
            segs_mm.get(cell_a.source_index().usize()).copied(),
        ),
        (_, SourceCategory::Segment) => (
            site_point_mm(cell_a, segs_mm),
            segs_mm.get(cell_b.source_index().usize()).copied(),
        ),
        _ => (None, None),
    };

    let (Some(focus), Some(seg)) = (focus_opt, seg_opt) else {
        return vec![v0, v1];
    };

    let ux = seg.bx - seg.ax;
    let uy = seg.by - seg.ay;
    let seg_len = fast_hypot(ux, uy);
    if seg_len <= 1e-12 {
        return vec![v0, v1];
    }
    let tx = ux / seg_len;
    let ty = uy / seg_len;
    let nx = -ty;
    let ny = tx;

    let to_local = |p: (f64, f64)| -> (f64, f64) {
        let rx = p.0 - seg.ax;
        let ry = p.1 - seg.ay;
        (rx * tx + ry * ty, rx * nx + ry * ny)
    };
    let to_world = |lx: f64, ly: f64| -> (f64, f64) {
        (seg.ax + lx * tx + ly * nx, seg.ay + lx * ty + ly * ny)
    };

    let (lfx, lfy) = to_local(focus);
    if lfy.abs() <= 1e-9 {
        return vec![v0, v1];
    }
    let (lx0, _) = to_local(v0);
    let (lx1, _) = to_local(v1);
    let span_x = (lx1 - lx0).abs();
    let steps = ((span_x / max_step_mm.max(0.01)).ceil() as usize).clamp(2, 48);

    let mut out = Vec::with_capacity(steps + 1);
    out.push(v0);
    for k in 1..steps {
        let u = (k as f64) / (steps as f64);
        let lx = lx0 + u * (lx1 - lx0);
        let dx = lx - lfx;
        let ly = (dx * dx + lfy * lfy) / (2.0 * lfy);
        out.push(to_world(lx, ly));
    }
    out.push(v1);
    out
}

struct LoopMmAabb {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    pts: Vec<(f64, f64)>,
}

impl LoopMmAabb {
    fn from_polygon(poly: &Polygon) -> Option<Self> {
        if poly.points.len() < 3 {
            return None;
        }
        let mut pts = Vec::with_capacity(poly.points.len());
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for p in &poly.points {
            let (x, y) = p.to_mm();
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            pts.push((x, y));
        }
        Some(Self {
            min_x,
            min_y,
            max_x,
            max_y,
            pts,
        })
    }

    #[inline]
    fn contains_point(&self, x: f64, y: f64) -> bool {
        if x < self.min_x || x > self.max_x || y < self.min_y || y > self.max_y {
            return false;
        }
        let n = self.pts.len();
        if n < 3 {
            return false;
        }
        let mut inside = false;
        let mut j = n - 1;
        for i in 0..n {
            let (Some(&(xi, yi)), Some(&(xj, yj))) = (self.pts.get(i), self.pts.get(j)) else {
                j = i;
                continue;
            };
            if (yi > y) != (yj > y) {
                let denom = yj - yi;
                if denom.abs() > 1e-18 {
                    let x_int = xi + (y - yi) * (xj - xi) / denom;
                    if x < x_int {
                        inside = !inside;
                    }
                }
            }
            j = i;
        }
        inside
    }
}

#[inline]
fn point_in_rings_mm(x: f64, y: f64, outer: &LoopMmAabb, holes: &[LoopMmAabb]) -> bool {
    if !outer.contains_point(x, y) {
        return false;
    }
    for hole in holes {
        if hole.contains_point(x, y) {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::new(vec![
            Point2::from_mm(x0, y0).unwrap(),
            Point2::from_mm(x1, y0).unwrap(),
            Point2::from_mm(x1, y1).unwrap(),
            Point2::from_mm(x0, y1).unwrap(),
        ])
    }

    fn circle_poly(cx: f64, cy: f64, r: f64, n: usize, cw: bool) -> Polygon {
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let idx = if cw { (n - i) % n } else { i };
            let ang = TAU * (idx as f64) / (n as f64);
            pts.push(Point2::from_mm(cx + r * ang.cos(), cy + r * ang.sin()).unwrap());
        }
        Polygon::new(pts)
    }

    #[test]
    fn square_20mm_has_center_anchor_radius_10() {
        let sq = ExPolygon::new(rect(0.0, 0.0, 20.0, 20.0), vec![]);
        let ma = medial_axis(&sq).unwrap();
        assert!(
            ma.anchors.iter().any(|a| {
                let (ax, ay) = a.point.to_mm();
                (ax - 10.0).abs() < 0.05
                    && (ay - 10.0).abs() < 0.05
                    && (a.radius_mm - 10.0).abs() < 0.05
            }),
            "expected center anchor with r ≈ 10.0 mm, got {:?}",
            ma.anchors
        );
        let (t, _) = ma.query_thickness_at(10.0, 0.21, 0.21, 0.05).unwrap();
        assert!((t - 20.0).abs() < 0.1, "thickness = {t}");
    }

    #[test]
    fn thin_rib_0_5mm_has_clean_spine() {
        let rib = ExPolygon::new(rect(0.0, 0.0, 20.0, 0.50), vec![]);
        let ma = medial_axis(&rib).unwrap();
        assert!(!ma.edges.is_empty(), "expected non-empty spine edges");
        let spine_len: f64 = ma
            .edges
            .iter()
            .map(|e| {
                e.samples
                    .windows(2)
                    .map(|w| w[0].point.distance_mm(w[1].point))
                    .sum::<f64>()
            })
            .sum();
        assert!(
            (spine_len - 19.5).abs() < 0.2,
            "expected spine length ~19.5 mm, got {spine_len:.3}"
        );
        for e in &ma.edges {
            for s in &e.samples {
                assert!(
                    (s.radius_mm - 0.25).abs() < 0.02,
                    "unexpected radius {:.4}",
                    s.radius_mm
                );
            }
        }
    }

    #[test]
    fn hollow_annulus_has_circular_medial_ring() {
        let outer = circle_poly(0.0, 0.0, 10.0, 48, false);
        let hole = circle_poly(0.0, 0.0, 9.4, 48, true);
        let ring = ExPolygon::new(outer, vec![hole]);
        let ma = medial_axis(&ring).unwrap();
        assert!(!ma.edges.is_empty());
        let total_len: f64 = ma
            .edges
            .iter()
            .map(|e| {
                e.samples
                    .windows(2)
                    .map(|w| w[0].point.distance_mm(w[1].point))
                    .sum::<f64>()
            })
            .sum();
        let expected_circ = TAU * 9.7;
        assert!(
            (total_len - expected_circ).abs() < 1.5,
            "ring len {total_len:.2} vs expected {expected_circ:.2}"
        );
        for e in &ma.edges {
            for s in &e.samples {
                assert!(
                    (s.radius_mm - 0.30).abs() < 0.04,
                    "annular radius {:.4} != 0.30",
                    s.radius_mm
                );
            }
        }

        // Check degree of every endpoint vertex in 64-gon at (125, 125)
        let o64 = circle_poly(125.0, 125.0, 10.0, 64, false);
        let h64 = circle_poly(125.0, 125.0, 9.4, 64, true);
        let ma64 = medial_axis(&ExPolygon::new(o64, vec![h64])).unwrap();
        let mut endpoints: Vec<(f64, f64)> = Vec::new();
        for e in &ma64.edges {
            endpoints.push(e.samples.first().unwrap().point.to_mm());
            endpoints.push(e.samples.last().unwrap().point.to_mm());
        }
        let mut odd_deg = Vec::new();
        for (i, &p) in endpoints.iter().enumerate() {
            let deg = endpoints
                .iter()
                .enumerate()
                .filter(|&(j, &q)| j != i && (p.0 - q.0).hypot(p.1 - q.1) < 1e-4)
                .count();
            if deg != 1 {
                odd_deg.push((p, deg));
            }
        }
        assert!(
            odd_deg.is_empty(),
            "medial ring at (125,125) has open endpoints: {odd_deg:?} (total edges {})",
            ma64.edges.len()
        );
    }

    #[test]
    fn tapered_wedge_spine_tapers_smoothly() {
        let wedge_poly = Polygon::new(vec![
            Point2::from_mm(0.0, -2.0).unwrap(),
            Point2::from_mm(20.0, -0.10).unwrap(),
            Point2::from_mm(20.0, 0.10).unwrap(),
            Point2::from_mm(0.0, 2.0).unwrap(),
        ]);
        let wedge = ExPolygon::new(wedge_poly, vec![]);
        let ma = medial_axis(&wedge).unwrap();
        assert!(!ma.edges.is_empty());
        let mut r_min = f64::INFINITY;
        let mut r_max = 0.0f64;
        for e in &ma.edges {
            for s in &e.samples {
                r_min = r_min.min(s.radius_mm);
                r_max = r_max.max(s.radius_mm);
            }
        }
        assert!(r_min < 0.20, "expected r_min < 0.20, got {r_min:.3}");
        assert!(r_max > 1.50, "expected r_max > 1.50, got {r_max:.3}");
    }
}
