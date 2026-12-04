//! Grid-accelerated top-surface sampling and nozzle clearance cone queries.

use std::collections::HashSet;

use layercraft_geom::{Aabb3, Point3, Triangle, TriangleMesh};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Sampled upward-facing surface point from a triangle mesh.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct TopSurfaceSample {
    /// Interpolated Z height at `(x, y)` in millimeters.
    pub z_mm: f64,
    /// Angle of the surface normal from vertical (`+Z`) in degrees (`0°` = flat horizontal).
    pub slope_deg: f64,
    /// Outward unit normal `[nx, ny, nz]`.
    pub normal: [f64; 3],
}

#[derive(Debug, Clone, Copy)]
struct UpwardTri {
    a: Point3,
    b: Point3,
    c: Point3,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    normal: [f64; 3],
    slope_deg: f64,
}

#[derive(Debug, Clone, Copy)]
struct AllTri {
    a: Point3,
    b: Point3,
    c: Point3,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
}

/// 2D XY grid-accelerated ray-down top-surface sampler and nozzle clearance cone checker.
#[derive(Debug, Clone)]
pub struct MeshTopSurfaceSampler {
    aabb: Option<Aabb3>,
    min_x: f64,
    min_y: f64,
    cell_size: f64,
    nx: usize,
    ny: usize,
    upward_tris: Vec<UpwardTri>,
    upward_offsets: Vec<usize>,
    upward_indices: Vec<usize>,
    all_tris: Vec<AllTri>,
    all_offsets: Vec<usize>,
    all_indices: Vec<usize>,
    all_cell_max_z: Vec<f64>,
}

impl MeshTopSurfaceSampler {
    /// Build a spatial sampler over all finite, non-degenerate triangles of `mesh`.
    pub fn new(mesh: &TriangleMesh) -> Self {
        let mut upward_tris = Vec::new();
        let mut all_tris = Vec::with_capacity(mesh.triangles.len());
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut min_z = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut max_z = f64::NEG_INFINITY;

        for tri in &mesh.triangles {
            if !tri.is_finite() {
                continue;
            }
            let area2 = tri.double_area_vec();
            let len = area2.length();
            if !len.is_finite() || len <= 1e-12 {
                continue;
            }
            let n = area2 / len;
            let tmin_x = tri.a.x.min(tri.b.x).min(tri.c.x);
            let tmax_x = tri.a.x.max(tri.b.x).max(tri.c.x);
            let tmin_y = tri.a.y.min(tri.b.y).min(tri.c.y);
            let tmax_y = tri.a.y.max(tri.b.y).max(tri.c.y);
            let tmin_z = tri.a.z.min(tri.b.z).min(tri.c.z);
            let tmax_z = tri.a.z.max(tri.b.z).max(tri.c.z);

            min_x = min_x.min(tmin_x);
            min_y = min_y.min(tmin_y);
            min_z = min_z.min(tmin_z);
            max_x = max_x.max(tmax_x);
            max_y = max_y.max(tmax_y);
            max_z = max_z.max(tmax_z);

            all_tris.push(AllTri {
                a: tri.a,
                b: tri.b,
                c: tri.c,
                min_x: tmin_x,
                max_x: tmax_x,
                min_y: tmin_y,
                max_y: tmax_y,
                max_z: tmax_z,
            });

            if n.z > 1e-4 {
                let slope_deg = n.z.clamp(-1.0, 1.0).acos().to_degrees();
                upward_tris.push(UpwardTri {
                    a: tri.a,
                    b: tri.b,
                    c: tri.c,
                    min_x: tmin_x,
                    max_x: tmax_x,
                    min_y: tmin_y,
                    max_y: tmax_y,
                    normal: [n.x, n.y, n.z],
                    slope_deg,
                });
            }
        }

        if all_tris.is_empty()
            || !min_x.is_finite()
            || !min_y.is_finite()
            || !max_x.is_finite()
            || !max_y.is_finite()
        {
            return Self {
                aabb: None,
                min_x: 0.0,
                min_y: 0.0,
                cell_size: 2.0,
                nx: 0,
                ny: 0,
                upward_tris,
                upward_offsets: Vec::new(),
                upward_indices: Vec::new(),
                all_tris,
                all_offsets: Vec::new(),
                all_indices: Vec::new(),
                all_cell_max_z: Vec::new(),
            };
        }

        let aabb = Some(Aabb3 {
            min: Point3::new(min_x, min_y, min_z),
            max: Point3::new(max_x, max_y, max_z),
        });
        let span_x = (max_x - min_x).max(1.0);
        let span_y = (max_y - min_y).max(1.0);
        let max_dim = 128usize;
        let cell_size = (span_x / (max_dim as f64))
            .max(span_y / (max_dim as f64))
            .max(0.5);
        let nx = ((span_x / cell_size).ceil() as usize).clamp(1, max_dim);
        let ny = ((span_y / cell_size).ceil() as usize).clamp(1, max_dim);
        let total_cells = nx.saturating_mul(ny);

        let (upward_offsets, upward_indices) = build_csr_grid(
            total_cells,
            nx,
            ny,
            min_x,
            min_y,
            cell_size,
            upward_tris
                .iter()
                .map(|t| (t.min_x, t.max_x, t.min_y, t.max_y)),
        );

        let (all_offsets, all_indices) = build_csr_grid(
            total_cells,
            nx,
            ny,
            min_x,
            min_y,
            cell_size,
            all_tris
                .iter()
                .map(|t| (t.min_x, t.max_x, t.min_y, t.max_y)),
        );

        let mut all_cell_max_z = vec![f64::NEG_INFINITY; total_cells];
        for (cell_idx, max_slot) in all_cell_max_z.iter_mut().enumerate() {
            let start = all_offsets.get(cell_idx).copied().unwrap_or(0);
            let end = all_offsets.get(cell_idx + 1).copied().unwrap_or(start);
            if let Some(slice) = all_indices.get(start..end) {
                let mut mz = f64::NEG_INFINITY;
                for &tri_idx in slice {
                    if let Some(t) = all_tris.get(tri_idx) {
                        mz = mz.max(t.max_z);
                    }
                }
                *max_slot = mz;
            }
        }

        Self {
            aabb,
            min_x,
            min_y,
            cell_size,
            nx,
            ny,
            upward_tris,
            upward_offsets,
            upward_indices,
            all_tris,
            all_offsets,
            all_indices,
            all_cell_max_z,
        }
    }

    /// Bounding box of all valid triangles indexed by this sampler.
    pub fn aabb(&self) -> Option<Aabb3> {
        self.aabb
    }

    /// Sample the highest upward-facing surface at `(x_mm, y_mm)`.
    pub fn sample_at(&self, x_mm: f64, y_mm: f64) -> Option<TopSurfaceSample> {
        if !x_mm.is_finite() || !y_mm.is_finite() || self.nx == 0 || self.ny == 0 {
            return None;
        }
        let aabb = self.aabb?;
        if x_mm < aabb.min.x - 1e-6
            || x_mm > aabb.max.x + 1e-6
            || y_mm < aabb.min.y - 1e-6
            || y_mm > aabb.max.y + 1e-6
        {
            return None;
        }

        let gx = (((x_mm - self.min_x) / self.cell_size).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let gy = (((y_mm - self.min_y) / self.cell_size).floor() as isize)
            .clamp(0, (self.ny - 1) as isize) as usize;
        let cell_idx = gy * self.nx + gx;
        let start = self.upward_offsets.get(cell_idx).copied()?;
        let end = self.upward_offsets.get(cell_idx + 1).copied()?;
        let cell = self.upward_indices.get(start..end)?;

        let mut best: Option<TopSurfaceSample> = None;
        for &tri_idx in cell {
            let Some(tri) = self.upward_tris.get(tri_idx) else {
                continue;
            };
            if x_mm < tri.min_x - 1e-7
                || x_mm > tri.max_x + 1e-7
                || y_mm < tri.min_y - 1e-7
                || y_mm > tri.max_y + 1e-7
            {
                continue;
            }
            let Some(z_hit) = barycentric_z_if_inside(tri.a, tri.b, tri.c, x_mm, y_mm) else {
                continue;
            };
            let is_higher = best.is_none_or(|b| z_hit > b.z_mm);
            if is_higher {
                best = Some(TopSurfaceSample {
                    z_mm: z_hit,
                    slope_deg: tri.slope_deg,
                    normal: tri.normal,
                });
            }
        }
        best
    }

    /// Check whether a nozzle tip at `(x_mm, y_mm, z_mm)` is clear of all higher mesh
    /// triangles inside a truncated nozzle clearance cone (`clearance_deg` from horizontal,
    /// widening above `tip_clearance_mm` for the heater block / fan shroud).
    pub fn is_cone_clear(
        &self,
        x_mm: f64,
        y_mm: f64,
        z_mm: f64,
        clearance_deg: f64,
        tip_clearance_mm: f64,
    ) -> bool {
        if !x_mm.is_finite()
            || !y_mm.is_finite()
            || !z_mm.is_finite()
            || !clearance_deg.is_finite()
            || !tip_clearance_mm.is_finite()
            || clearance_deg <= 0.0
        {
            return false;
        }
        let Some(aabb) = self.aabb else {
            return true;
        };
        if self.nx == 0 || self.ny == 0 {
            return true;
        }
        let eps = 0.02;
        if aabb.max.z <= z_mm + eps {
            return true;
        }

        let clamped_deg = clearance_deg.clamp(0.5, 89.5);
        let tip_clear = tip_clearance_mm.max(0.0);
        let tan_tip = clamped_deg.to_radians().tan();
        let tan_shroud = (clamped_deg * 0.5).clamp(0.5, 89.5).to_radians().tan();
        let max_dz = (aabb.max.z - z_mm).max(0.0);
        let max_r = cone_radius_at_dz(max_dz, tip_clear, tan_tip, tan_shroud);

        let (gx0, gx1, gy0, gy1) = cell_range(
            x_mm - max_r,
            x_mm + max_r,
            y_mm - max_r,
            y_mm + max_r,
            self.min_x,
            self.min_y,
            self.cell_size,
            self.nx,
            self.ny,
        );

        let mut visited: Option<HashSet<usize>> = None;
        for gy in gy0..=gy1 {
            let cy0 = self.min_y + (gy as f64) * self.cell_size;
            let cy1 = cy0 + self.cell_size;
            let dy_cell = if y_mm < cy0 {
                cy0 - y_mm
            } else if y_mm > cy1 {
                y_mm - cy1
            } else {
                0.0
            };
            for gx in gx0..=gx1 {
                let cell_idx = gy * self.nx + gx;
                let cell_mz = self
                    .all_cell_max_z
                    .get(cell_idx)
                    .copied()
                    .unwrap_or(f64::NEG_INFINITY);
                if cell_mz <= z_mm + eps {
                    continue;
                }
                let cx0 = self.min_x + (gx as f64) * self.cell_size;
                let cx1 = cx0 + self.cell_size;
                let dx_cell = if x_mm < cx0 {
                    cx0 - x_mm
                } else if x_mm > cx1 {
                    x_mm - cx1
                } else {
                    0.0
                };
                let cell_r_max = cone_radius_at_dz(cell_mz - z_mm, tip_clear, tan_tip, tan_shroud);
                if dx_cell.hypot(dy_cell) > cell_r_max + 1e-4 {
                    continue;
                }

                let start = self.all_offsets.get(cell_idx).copied().unwrap_or(0);
                let end = self.all_offsets.get(cell_idx + 1).copied().unwrap_or(start);
                let Some(cell) = self.all_indices.get(start..end) else {
                    continue;
                };
                let seen_set = visited.get_or_insert_with(HashSet::new);
                for &tri_idx in cell {
                    if !seen_set.insert(tri_idx) {
                        continue;
                    }

                    let Some(tri) = self.all_tris.get(tri_idx) else {
                        continue;
                    };
                    if tri.max_z <= z_mm + eps {
                        continue;
                    }
                    let tri_r_max =
                        cone_radius_at_dz(tri.max_z - z_mm, tip_clear, tan_tip, tan_shroud);
                    if tri.max_x < x_mm - tri_r_max
                        || tri.min_x > x_mm + tri_r_max
                        || tri.max_y < y_mm - tri_r_max
                        || tri.min_y > y_mm + tri_r_max
                    {
                        continue;
                    }
                    if triangle_hits_cone(
                        Triangle::new(tri.a, tri.b, tri.c),
                        x_mm,
                        y_mm,
                        z_mm,
                        eps,
                        tip_clear,
                        tan_tip,
                        tan_shroud,
                    ) {
                        return false;
                    }
                }
            }
        }
        true
    }
}

fn build_csr_grid<I>(
    total_cells: usize,
    nx: usize,
    ny: usize,
    min_x: f64,
    min_y: f64,
    cell_size: f64,
    boxes: I,
) -> (Vec<usize>, Vec<usize>)
where
    I: Iterator<Item = (f64, f64, f64, f64)> + Clone,
{
    let mut counts = vec![0usize; total_cells];
    for (tmin_x, tmax_x, tmin_y, tmax_y) in boxes.clone() {
        let (gx0, gx1, gy0, gy1) = cell_range(
            tmin_x, tmax_x, tmin_y, tmax_y, min_x, min_y, cell_size, nx, ny,
        );
        for gy in gy0..=gy1 {
            for gx in gx0..=gx1 {
                if let Some(c) = counts.get_mut(gy * nx + gx) {
                    *c += 1;
                }
            }
        }
    }

    let mut offsets = Vec::with_capacity(total_cells + 1);
    let mut running = 0usize;
    offsets.push(0);
    for &c in &counts {
        running = running.saturating_add(c);
        offsets.push(running);
    }

    let mut cursors = offsets.get(..total_cells).unwrap_or(&[]).to_vec();
    let mut indices = vec![0usize; running];
    for (tri_idx, (tmin_x, tmax_x, tmin_y, tmax_y)) in boxes.enumerate() {
        let (gx0, gx1, gy0, gy1) = cell_range(
            tmin_x, tmax_x, tmin_y, tmax_y, min_x, min_y, cell_size, nx, ny,
        );
        for gy in gy0..=gy1 {
            for gx in gx0..=gx1 {
                let cell_idx = gy * nx + gx;
                if let Some(pos) = cursors.get_mut(cell_idx) {
                    let write_at = *pos;
                    *pos += 1;
                    if let Some(slot) = indices.get_mut(write_at) {
                        *slot = tri_idx;
                    }
                }
            }
        }
    }

    (offsets, indices)
}

fn cone_radius_at_dz(dz: f64, tip_clear: f64, tan_tip: f64, tan_shroud: f64) -> f64 {
    if dz <= 0.0 {
        return 0.0;
    }
    if dz <= tip_clear {
        dz / tan_tip
    } else {
        tip_clear / tan_tip + (dz - tip_clear) / tan_shroud
    }
}

#[allow(clippy::too_many_arguments)]
fn cell_range(
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    grid_min_x: f64,
    grid_min_y: f64,
    cell_size: f64,
    nx: usize,
    ny: usize,
) -> (usize, usize, usize, usize) {
    let gx0 =
        (((min_x - grid_min_x) / cell_size).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
    let gx1 =
        (((max_x - grid_min_x) / cell_size).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
    let gy0 =
        (((min_y - grid_min_y) / cell_size).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
    let gy1 =
        (((max_y - grid_min_y) / cell_size).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
    (gx0.min(gx1), gx0.max(gx1), gy0.min(gy1), gy0.max(gy1))
}

fn barycentric_z_if_inside(a: Point3, b: Point3, c: Point3, x: f64, y: f64) -> Option<f64> {
    let v0x = b.x - a.x;
    let v0y = b.y - a.y;
    let v1x = c.x - a.x;
    let v1y = c.y - a.y;
    let denom = v0x * v1y - v1x * v0y;
    if denom.abs() <= 1e-12 {
        return None;
    }
    let inv = 1.0 / denom;
    let px = x - a.x;
    let py = y - a.y;
    let u = (px * v1y - v1x * py) * inv;
    let v = (v0x * py - px * v0y) * inv;
    let w = 1.0 - u - v;
    let tol = -1e-7;
    if u >= tol && v >= tol && w >= tol {
        Some(w * a.z + u * b.z + v * c.z)
    } else {
        None
    }
}

#[allow(clippy::too_many_arguments)]
fn triangle_hits_cone(
    tri: Triangle,
    ox: f64,
    oy: f64,
    oz: f64,
    eps: f64,
    tip_clear: f64,
    tan_tip: f64,
    tan_shroud: f64,
) -> bool {
    let z_cut = oz + eps;
    let clipped = clip_triangle_above_z([tri.a, tri.b, tri.c], z_cut);
    if clipped.len() < 3 {
        return false;
    }

    // 1. Check clipped polygon vertices.
    for p in &clipped {
        let dz = p.z - oz;
        if dz > eps {
            let r = (p.x - ox).hypot(p.y - oy);
            let r_cone = cone_radius_at_dz(dz, tip_clear, tan_tip, tan_shroud);
            if r < r_cone - 1e-5 {
                return true;
            }
        }
    }

    // 2. Check if vertical ray at (ox, oy) passes through the clipped triangle above oz + eps.
    for i in 1..(clipped.len() - 1) {
        if let (Some(&p0), Some(&p1), Some(&p2)) =
            (clipped.first(), clipped.get(i), clipped.get(i + 1))
            && let Some(z_hit) = barycentric_z_if_inside(p0, p1, p2, ox, oy)
            && z_hit > z_cut
        {
            return true;
        }
    }

    // 3. Check minimum of r(t) - cone_radius(dz(t)) along each boundary edge of the clipped polygon.
    let n = clipped.len();
    for i in 0..n {
        let (Some(&p0), Some(&p1)) = (clipped.get(i), clipped.get((i + 1) % n)) else {
            continue;
        };
        if segment_hits_cone(p0, p1, ox, oy, oz, eps, tip_clear, tan_tip, tan_shroud) {
            return true;
        }
    }

    false
}

fn clip_triangle_above_z(verts: [Point3; 3], z_cut: f64) -> Vec<Point3> {
    let mut out = Vec::with_capacity(4);
    for i in 0..3 {
        let (Some(&cur), Some(&nxt)) = (verts.get(i), verts.get((i + 1) % 3)) else {
            continue;
        };
        let cur_in = cur.z >= z_cut;
        let nxt_in = nxt.z >= z_cut;
        if cur_in {
            out.push(cur);
        }
        if cur_in != nxt_in {
            let dz = nxt.z - cur.z;
            if dz.abs() > 1e-12 {
                let t = ((z_cut - cur.z) / dz).clamp(0.0, 1.0);
                out.push(Point3::new(
                    cur.x + t * (nxt.x - cur.x),
                    cur.y + t * (nxt.y - cur.y),
                    z_cut,
                ));
            }
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn segment_hits_cone(
    p0: Point3,
    p1: Point3,
    ox: f64,
    oy: f64,
    oz: f64,
    eps: f64,
    tip_clear: f64,
    tan_tip: f64,
    tan_shroud: f64,
) -> bool {
    // Split segment at z == oz + tip_clear so each sub-segment sees a linear cone radius function.
    let z_split = oz + tip_clear;
    let dz0 = p0.z - z_split;
    let dz1 = p1.z - z_split;
    if dz0 * dz1 < 0.0 && (p1.z - p0.z).abs() > 1e-12 {
        let t = ((z_split - p0.z) / (p1.z - p0.z)).clamp(0.0, 1.0);
        let pm = Point3::new(p0.x + t * (p1.x - p0.x), p0.y + t * (p1.y - p0.y), z_split);
        return segment_piece_hits_cone(p0, pm, ox, oy, oz, eps, tip_clear, tan_tip, tan_shroud)
            || segment_piece_hits_cone(pm, p1, ox, oy, oz, eps, tip_clear, tan_tip, tan_shroud);
    }
    segment_piece_hits_cone(p0, p1, ox, oy, oz, eps, tip_clear, tan_tip, tan_shroud)
}

#[allow(clippy::too_many_arguments)]
fn segment_piece_hits_cone(
    p0: Point3,
    p1: Point3,
    ox: f64,
    oy: f64,
    oz: f64,
    eps: f64,
    tip_clear: f64,
    tan_tip: f64,
    tan_shroud: f64,
) -> bool {
    // On a single linear regime, gap(t) = r(t) - r_cone(z(t)) is convex on [0, 1].
    let eval = |t: f64| -> f64 {
        let x = p0.x + t * (p1.x - p0.x) - ox;
        let y = p0.y + t * (p1.y - p0.y) - oy;
        let z = p0.z + t * (p1.z - p0.z);
        let dz = z - oz;
        if dz <= eps {
            return f64::INFINITY;
        }
        x.hypot(y) - cone_radius_at_dz(dz, tip_clear, tan_tip, tan_shroud)
    };

    let mut lo = 0.0;
    let mut hi = 1.0;
    let phi = 0.618_033_988_749_894_9;
    let mut x1 = hi - phi * (hi - lo);
    let mut x2 = lo + phi * (hi - lo);
    let mut f1 = eval(x1);
    let mut f2 = eval(x2);
    for _ in 0..24 {
        if f1 < f2 {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - phi * (hi - lo);
            f1 = eval(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + phi * (hi - lo);
            f2 = eval(x2);
        }
    }
    let best = eval(0.0).min(eval(1.0)).min(eval(0.5 * (lo + hi)));
    best < -1e-5
}
