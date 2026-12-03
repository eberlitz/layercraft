//! Intra-island travel combing to keep rapid moves inside printed regions when possible.

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::sync::{Arc, OnceLock};

use layercraft_clip::{JoinType, offset, simplify};
use layercraft_geom::{ExPolygon, Polygon, mm_to_nm};

const MAX_SAFE_NODES_PER_ISLAND: usize = 96;
type VisibilityGraph = Vec<Vec<(usize, f64)>>;

#[derive(Debug, Clone)]
struct LoopWithAabb {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    pts: Vec<(f64, f64)>,
}

impl LoopWithAabb {
    fn from_pts(pts: Vec<(f64, f64)>) -> Option<Self> {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &(x, y) in &pts {
            if !x.is_finite() || !y.is_finite() {
                continue;
            }
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
        if pts.len() < 3 || !min_x.is_finite() {
            return None;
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
    fn contains_aabb(&self, p: (f64, f64), pad: f64) -> bool {
        p.0 >= self.min_x - pad
            && p.0 <= self.max_x + pad
            && p.1 >= self.min_y - pad
            && p.1 <= self.max_y + pad
    }
}

#[derive(Debug, Clone, Copy)]
struct EdgeAabb {
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

impl EdgeAabb {
    #[inline]
    fn new(a: (f64, f64), b: (f64, f64)) -> Self {
        Self {
            ax: a.0,
            ay: a.1,
            bx: b.0,
            by: b.1,
            min_x: a.0.min(b.0),
            min_y: a.1.min(b.1),
            max_x: a.0.max(b.0),
            max_y: a.1.max(b.1),
        }
    }
}

#[derive(Debug, Clone)]
struct CombingIsland {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    outer_loop_mm: LoopWithAabb,
    hole_loops_mm: Vec<LoopWithAabb>,
    boundary_edges: Vec<EdgeAabb>,
    safe_nodes: Vec<(f64, f64)>,
    safe_adj: Arc<OnceLock<VisibilityGraph>>,
}

/// Precomputed per-layer polygon visibility graphs for perimeter-avoiding travel moves.
#[derive(Debug, Clone, Default)]
pub struct CombingLayer {
    islands: Vec<CombingIsland>,
    snap_margin_mm: f64,
}

impl CombingLayer {
    /// Build combing islands for one sliced layer.
    pub fn from_regions(regions: &[ExPolygon], outer_wall_width_mm: f64) -> Self {
        let inset_mm = (0.5 * outer_wall_width_mm).clamp(0.12, 0.35);
        let simplify_eps_mm = (0.15 * inset_mm).clamp(0.008, 0.03);
        let snap_margin_mm = (0.85 * outer_wall_width_mm).max(0.25);
        let mut islands = Vec::with_capacity(regions.len());

        for ex in regions {
            let outer_pts = poly_to_mm_capped(&ex.outer, 256);
            let Some(outer_loop_mm) = LoopWithAabb::from_pts(outer_pts) else {
                continue;
            };
            let mut hole_loops_mm = Vec::with_capacity(ex.holes.len());
            for hole in &ex.holes {
                let h_pts = poly_to_mm_capped(hole, 128);
                if let Some(hl) = LoopWithAabb::from_pts(h_pts) {
                    hole_loops_mm.push(hl);
                }
            }

            let min_x = outer_loop_mm.min_x;
            let min_y = outer_loop_mm.min_y;
            let max_x = outer_loop_mm.max_x;
            let max_y = outer_loop_mm.max_y;

            let total_edges =
                outer_loop_mm.pts.len() + hole_loops_mm.iter().map(|h| h.pts.len()).sum::<usize>();
            let mut boundary_edges = Vec::with_capacity(total_edges);
            push_loop_edges(&outer_loop_mm.pts, &mut boundary_edges);
            for h in &hole_loops_mm {
                push_loop_edges(&h.pts, &mut boundary_edges);
            }

            let mut safe_loops_mm = Vec::new();
            let single = std::slice::from_ref(ex);
            let inset_res = mm_to_nm(-inset_mm)
                .ok()
                .and_then(|delta| offset(single, delta, JoinType::Miter { limit: 2.0 }).ok());
            if let Some(shrunk) = inset_res
                && !shrunk.is_empty()
            {
                let eps_nm = mm_to_nm(simplify_eps_mm).unwrap_or(20_000);
                for s_ex in &shrunk {
                    let s_outer = simplify(&s_ex.outer, eps_nm);
                    let pts_o = poly_to_mm_capped(&s_outer, 96);
                    if pts_o.len() >= 3 {
                        safe_loops_mm.push(pts_o);
                    }
                    for h in &s_ex.holes {
                        let s_hole = simplify(h, eps_nm);
                        let pts_h = poly_to_mm_capped(&s_hole, 96);
                        if pts_h.len() >= 3 {
                            safe_loops_mm.push(pts_h);
                        }
                    }
                }
            }
            if safe_loops_mm.is_empty() {
                if outer_loop_mm.pts.len() >= 3 {
                    safe_loops_mm.push(cap_ring(&outer_loop_mm.pts, 96));
                }
                for h in &hole_loops_mm {
                    if h.pts.len() >= 3 {
                        safe_loops_mm.push(cap_ring(&h.pts, 96));
                    }
                }
            }

            let safe_nodes = flatten_and_cap_safe_nodes(&safe_loops_mm, MAX_SAFE_NODES_PER_ISLAND);

            islands.push(CombingIsland {
                min_x,
                min_y,
                max_x,
                max_y,
                outer_loop_mm,
                hole_loops_mm,
                boundary_edges,
                safe_nodes,
                safe_adj: Arc::new(OnceLock::new()),
            });
        }

        Self {
            islands,
            snap_margin_mm,
        }
    }

    /// Plan an interior travel polyline from `from_mm` to `to_mm`.
    ///
    /// Returns `None` if endpoints do not belong to the same island, if a direct line is already
    /// cleanly inside the island, if no valid interior route exists, or if `max_detour_mm > 0`
    /// is exceeded. Returned points exclude `from_mm` and always end at `to_mm`.
    pub fn plan_travel(
        &self,
        from_mm: (f64, f64),
        to_mm: (f64, f64),
        max_detour_mm: f64,
    ) -> Option<Vec<(f64, f64)>> {
        let direct_len = hypot_mm(from_mm, to_mm);
        if direct_len <= 1e-4 {
            return None;
        }

        let island = self.islands.iter().find(|isl| {
            isl.contains_near(from_mm, self.snap_margin_mm)
                && isl.contains_near(to_mm, self.snap_margin_mm)
        })?;

        // Fast check: if the straight move stays inside the island, no detour is needed.
        if island.segment_stays_inside(from_mm, to_mm) {
            return None;
        }

        let a_anchor = if island.contains_strict(from_mm) {
            from_mm
        } else {
            island.nearest_safe_point(from_mm).unwrap_or(from_mm)
        };
        let b_anchor = if island.contains_strict(to_mm) {
            to_mm
        } else {
            island.nearest_safe_point(to_mm).unwrap_or(to_mm)
        };

        let anchor_overhead = hypot_mm(from_mm, a_anchor) + hypot_mm(b_anchor, to_mm);
        let max_inner_len = if max_detour_mm > 0.0 {
            let limit = (direct_len + max_detour_mm) - anchor_overhead;
            if limit < hypot_mm(a_anchor, b_anchor) - 1e-6 {
                return None;
            }
            limit.max(0.0)
        } else {
            f64::INFINITY
        };

        let route = astar_interior_path(island, a_anchor, b_anchor, max_inner_len)?;
        let mut out = Vec::with_capacity(route.len() + 1);
        for pt in route {
            if out.last().is_none_or(|&prev| hypot_mm(prev, pt) > 1e-4)
                && hypot_mm(from_mm, pt) > 1e-4
            {
                out.push(pt);
            }
        }
        if out.last().is_none_or(|&last| hypot_mm(last, to_mm) > 1e-4) {
            out.push(to_mm);
        }
        if out.len() <= 1 {
            return None;
        }

        let mut combed_len = 0.0;
        let mut prev = from_mm;
        for &pt in &out {
            combed_len += hypot_mm(prev, pt);
            prev = pt;
        }
        if max_detour_mm > 0.0 && combed_len - direct_len > max_detour_mm {
            return None;
        }

        Some(out)
    }
}

impl CombingIsland {
    fn contains_strict(&self, p: (f64, f64)) -> bool {
        if p.0 < self.min_x - 1e-4
            || p.0 > self.max_x + 1e-4
            || p.1 < self.min_y - 1e-4
            || p.1 > self.max_y + 1e-4
        {
            return false;
        }
        if !point_in_ring(p, &self.outer_loop_mm.pts) {
            return false;
        }
        for hole in &self.hole_loops_mm {
            if hole.contains_aabb(p, 1e-4) && point_in_ring(p, &hole.pts) {
                return false;
            }
        }
        true
    }

    fn contains_near(&self, p: (f64, f64), margin: f64) -> bool {
        if p.0 < self.min_x - margin
            || p.0 > self.max_x + margin
            || p.1 < self.min_y - margin
            || p.1 > self.max_y + margin
        {
            return false;
        }
        if self.contains_strict(p) {
            return true;
        }
        min_dist_to_edges(p, &self.boundary_edges) <= margin
    }

    fn nearest_safe_point(&self, p: (f64, f64)) -> Option<(f64, f64)> {
        let mut best: Option<(f64, (f64, f64))> = None;
        for &v in &self.safe_nodes {
            let d = hypot_mm(p, v);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, v));
            }
        }
        best.map(|(_, pt)| pt)
    }

    fn segment_stays_inside(&self, a: (f64, f64), b: (f64, f64)) -> bool {
        let len = hypot_mm(a, b);
        if len <= 1e-6 {
            return true;
        }
        // Check midpoint and quartiles first for fast rejection across concave cutouts / holes.
        for &t in &[0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875] {
            let mx = a.0 + t * (b.0 - a.0);
            let my = a.1 + t * (b.1 - a.1);
            if !self.contains_strict((mx, my)) {
                return false;
            }
        }
        let s_min_x = a.0.min(b.0) - 1e-6;
        let s_max_x = a.0.max(b.0) + 1e-6;
        let s_min_y = a.1.min(b.1) - 1e-6;
        let s_max_y = a.1.max(b.1) + 1e-6;
        for e in &self.boundary_edges {
            if e.max_x < s_min_x || e.min_x > s_max_x || e.max_y < s_min_y || e.min_y > s_max_y {
                continue;
            }
            if segments_properly_intersect_unchecked_aabb(a, b, (e.ax, e.ay), (e.bx, e.by)) {
                return false;
            }
        }
        true
    }

    fn visibility_graph(&self) -> &[Vec<(usize, f64)>] {
        self.safe_adj
            .get_or_init(|| {
                let m = self.safe_nodes.len();
                let mut adj = vec![Vec::new(); m];
                for i in 0..m {
                    let Some(&pi) = self.safe_nodes.get(i) else {
                        continue;
                    };
                    for j in (i + 1)..m {
                        let Some(&pj) = self.safe_nodes.get(j) else {
                            continue;
                        };
                        if !self.segment_stays_inside(pi, pj) {
                            continue;
                        }
                        let d = hypot_mm(pi, pj);
                        if let Some(row_i) = adj.get_mut(i) {
                            row_i.push((j, d));
                        }
                        if let Some(row_j) = adj.get_mut(j) {
                            row_j.push((i, d));
                        }
                    }
                }
                adj
            })
            .as_slice()
    }
}

#[derive(Copy, Clone, Debug)]
struct HeapItem {
    f_score: f64,
    g_score: f64,
    idx: usize,
}

impl PartialEq for HeapItem {
    fn eq(&self, other: &Self) -> bool {
        self.idx == other.idx
            && self.f_score.to_bits() == other.f_score.to_bits()
            && self.g_score.to_bits() == other.g_score.to_bits()
    }
}

impl Eq for HeapItem {}

impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .total_cmp(&self.f_score)
            .then_with(|| other.g_score.total_cmp(&self.g_score))
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn astar_interior_path(
    island: &CombingIsland,
    a_anchor: (f64, f64),
    b_anchor: (f64, f64),
    max_total_len: f64,
) -> Option<Vec<(f64, f64)>> {
    let direct_anchor = hypot_mm(a_anchor, b_anchor);
    if direct_anchor <= max_total_len + 1e-9 && island.segment_stays_inside(a_anchor, b_anchor) {
        return Some(vec![a_anchor, b_anchor]);
    }

    let m = island.safe_nodes.len();
    if m == 0 {
        return None;
    }

    let mut h_goal = Vec::with_capacity(m);
    let mut eligible = Vec::with_capacity(m);
    let mut any_eligible = false;
    for &pt in &island.safe_nodes {
        let d_goal = hypot_mm(pt, b_anchor);
        let d_start = hypot_mm(a_anchor, pt);
        let ok = d_start + d_goal <= max_total_len + 1e-6;
        if ok {
            any_eligible = true;
        }
        h_goal.push(d_goal);
        eligible.push(ok);
    }
    if !any_eligible {
        return None;
    }

    let adj = island.visibility_graph();
    let mut g_score = vec![f64::INFINITY; m];
    let mut prev: Vec<Option<usize>> = vec![None; m];
    let mut closed = vec![false; m];
    let mut heap = BinaryHeap::new();

    for k in 0..m {
        if !eligible.get(k).copied().unwrap_or(false) {
            continue;
        }
        let Some(&nk) = island.safe_nodes.get(k) else {
            continue;
        };
        if !island.segment_stays_inside(a_anchor, nk) {
            continue;
        }
        let g = hypot_mm(a_anchor, nk);
        let h = h_goal.get(k).copied().unwrap_or(0.0);
        if g + h > max_total_len + 1e-6 {
            continue;
        }
        if let Some(gk) = g_score.get_mut(k) {
            *gk = g;
        }
        heap.push(HeapItem {
            f_score: g + h,
            g_score: g,
            idx: k,
        });
    }

    while let Some(HeapItem {
        f_score: cur_f,
        g_score: cur_g,
        idx: u,
    }) = heap.pop()
    {
        if cur_f > max_total_len + 1e-6 {
            return None;
        }
        if closed.get(u).copied().unwrap_or(true) {
            continue;
        }
        if let Some(cl) = closed.get_mut(u) {
            *cl = true;
        }
        let Some(&pu) = island.safe_nodes.get(u) else {
            continue;
        };

        // Because h_goal(u) is admissible and consistent and heap pops smallest f = g + h,
        // the first popped node u with direct line-of-sight to b_anchor yields the optimal route.
        if island.segment_stays_inside(pu, b_anchor) {
            let mut chain = Vec::new();
            let mut trace = Some(u);
            let mut guard = 0usize;
            while let Some(cur) = trace {
                guard += 1;
                if guard > m + 2 {
                    return None;
                }
                if let Some(&pt) = island.safe_nodes.get(cur) {
                    chain.push(pt);
                }
                trace = prev.get(cur).copied().flatten();
            }
            chain.push(a_anchor);
            chain.reverse();
            chain.push(b_anchor);
            return Some(chain);
        }

        let Some(neighbors) = adj.get(u) else {
            continue;
        };
        for &(v, edge_len) in neighbors {
            if closed.get(v).copied().unwrap_or(true) || !eligible.get(v).copied().unwrap_or(false)
            {
                continue;
            }
            let cand_g = cur_g + edge_len;
            let h_v = h_goal.get(v).copied().unwrap_or(0.0);
            let cand_f = cand_g + h_v;
            if cand_f > max_total_len + 1e-6
                || cand_g >= g_score.get(v).copied().unwrap_or(f64::INFINITY)
            {
                continue;
            }
            if let Some(gv) = g_score.get_mut(v) {
                *gv = cand_g;
            }
            if let Some(pv_slot) = prev.get_mut(v) {
                *pv_slot = Some(u);
            }
            heap.push(HeapItem {
                f_score: cand_f,
                g_score: cand_g,
                idx: v,
            });
        }
    }

    None
}

fn push_loop_edges(pts: &[(f64, f64)], out: &mut Vec<EdgeAabb>) {
    let n = pts.len();
    if n < 2 {
        return;
    }
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (pts.get(i), pts.get((i + 1) % n)) {
            out.push(EdgeAabb::new(a, b));
        }
    }
}

fn flatten_and_cap_safe_nodes(loops: &[Vec<(f64, f64)>], max_total: usize) -> Vec<(f64, f64)> {
    let total_raw: usize = loops.iter().map(Vec::len).sum();
    if total_raw <= max_total {
        let mut out = Vec::with_capacity(total_raw);
        for lp in loops {
            out.extend_from_slice(lp);
        }
        return out;
    }
    if loops.is_empty() || max_total == 0 {
        return Vec::new();
    }

    let mut out = Vec::with_capacity(max_total);
    let mut remaining = max_total;
    for (idx, lp) in loops.iter().enumerate() {
        let loops_left = loops.len() - idx;
        let min_keep = if remaining >= loops_left * 4 { 4 } else { 1 };
        let share = ((lp.len() * max_total) / total_raw)
            .max(min_keep)
            .min(lp.len())
            .min(remaining);
        if share >= 3 {
            let capped = cap_ring(lp, share);
            remaining = remaining.saturating_sub(capped.len());
            out.extend_from_slice(&capped);
        }
    }
    out
}

#[inline]
fn point_in_ring(p: (f64, f64), ring: &[(f64, f64)]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let px = p.0;
    let py = p.1;
    let mut inside = false;
    let mut prev_idx = n - 1;
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ring.get(i), ring.get(prev_idx)) else {
            prev_idx = i;
            continue;
        };
        if ((a.1 > py) != (b.1 > py)) && (px < (b.0 - a.0) * (py - a.1) / (b.1 - a.1) + a.0) {
            inside = !inside;
        }
        prev_idx = i;
    }
    inside
}

#[inline]
fn hypot_mm(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

#[inline]
fn orient2d(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

#[inline]
fn segments_properly_intersect_unchecked_aabb(
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
    d: (f64, f64),
) -> bool {
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);
    let eps = 1e-7;
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
}

fn point_to_segment_dist(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-12 {
        return hypot_mm(p, a);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    hypot_mm(p, (a.0 + t * dx, a.1 + t * dy))
}

fn min_dist_to_edges(p: (f64, f64), edges: &[EdgeAabb]) -> f64 {
    let mut best = f64::INFINITY;
    for e in edges {
        if best.is_finite()
            && (p.0 < e.min_x - best
                || p.0 > e.max_x + best
                || p.1 < e.min_y - best
                || p.1 > e.max_y + best)
        {
            continue;
        }
        best = best.min(point_to_segment_dist(p, (e.ax, e.ay), (e.bx, e.by)));
    }
    best
}

fn poly_to_mm_capped(poly: &Polygon, max_pts: usize) -> Vec<(f64, f64)> {
    let raw: Vec<(f64, f64)> = poly.points.iter().map(|p| p.to_mm()).collect();
    cap_ring(&raw, max_pts)
}

fn cap_ring(pts: &[(f64, f64)], max_pts: usize) -> Vec<(f64, f64)> {
    if pts.len() <= max_pts || max_pts < 3 {
        return pts.to_vec();
    }
    let step = (pts.len() as f64) / (max_pts as f64);
    let mut out = Vec::with_capacity(max_pts);
    for i in 0..max_pts {
        let idx = ((i as f64) * step).floor() as usize;
        if let Some(&pt) = pts.get(idx.min(pts.len() - 1)) {
            out.push(pt);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use layercraft_geom::Point2;

    fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64, ccw: bool) -> Polygon {
        let pts = if ccw {
            vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        } else {
            vec![(x0, y0), (x0, y1), (x1, y1), (x1, y0)]
        };
        Polygon {
            points: pts
                .into_iter()
                .map(|(x, y)| Point2::from_mm(x, y).unwrap())
                .collect(),
        }
    }

    #[test]
    fn combing_astar_routes_around_multiple_holes_respects_detour_and_caches_graph() {
        let ex = ExPolygon {
            outer: rect_poly(0.0, 0.0, 60.0, 30.0, true),
            holes: vec![
                rect_poly(12.0, 6.0, 24.0, 24.0, false),
                rect_poly(36.0, 6.0, 48.0, 24.0, false),
            ],
        };
        let layer = CombingLayer::from_regions(&[ex], 0.42);
        assert_eq!(layer.islands.len(), 1);
        assert!(layer.islands[0].safe_adj.get().is_none());

        let from = (6.0, 15.0);
        let to = (54.0, 15.0);
        let route1 = layer
            .plan_travel(from, to, 40.0)
            .expect("route around holes within detour budget");
        assert!(route1.len() >= 2);
        assert!(layer.islands[0].safe_adj.get().is_some());

        // Verify every segment of the routed path stays strictly inside the outer boundary and outside holes.
        let mut prev = from;
        let mut total_len = 0.0;
        for &pt in &route1 {
            assert!(layer.islands[0].segment_stays_inside(prev, pt));
            total_len += hypot_mm(prev, pt);
            prev = pt;
        }
        assert!(total_len - hypot_mm(from, to) <= 40.0 + 1e-6);

        // Tight detour limit must reject the detour cleanly.
        assert!(layer.plan_travel(from, to, 1.0).is_none());

        // Repeated query reuses the cached graph and returns an identical route.
        let route2 = layer.plan_travel(from, to, 40.0).expect("cached route");
        assert_eq!(route1, route2);
    }
}
