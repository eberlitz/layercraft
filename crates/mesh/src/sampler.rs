//! Grid-accelerated top-surface sampling and nozzle clearance cone queries.

use std::collections::HashSet;

use layercraft_geom::{Aabb3, Point3, ToolheadEnvelope, ToolheadZone, Triangle, TriangleMesh};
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

/// Single-pass streaming 2D heightfield of upward-facing mesh surfaces (`<= 256 x 256` cells).
///
/// Rasterizes triangles directly into a flat `nx * ny` grid of `Option<(f64, f64)>` (`z_mm`,
/// `slope_deg`) without cloning triangle or cell-bucket vectors.
#[derive(Debug, Clone)]
pub struct TopSurfaceHeightfield {
    aabb: Option<Aabb3>,
    min_x: f64,
    min_y: f64,
    cell_size: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Option<(f64, f64)>>,
}

impl TopSurfaceHeightfield {
    /// Rasterize all upward-facing finite triangles of `mesh` in one streaming `O(N_tris)` pass.
    pub fn rasterize(mesh: &TriangleMesh) -> Self {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut min_z = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        let mut any_valid = false;

        for tri in &mesh.triangles {
            if !tri.is_finite() {
                continue;
            }
            let len = tri.double_area_vec().length();
            if !len.is_finite() || len <= 1e-12 {
                continue;
            }
            min_x = min_x.min(tri.a.x.min(tri.b.x).min(tri.c.x));
            max_x = max_x.max(tri.a.x.max(tri.b.x).max(tri.c.x));
            min_y = min_y.min(tri.a.y.min(tri.b.y).min(tri.c.y));
            max_y = max_y.max(tri.a.y.max(tri.b.y).max(tri.c.y));
            min_z = min_z.min(tri.a.z.min(tri.b.z).min(tri.c.z));
            max_z = max_z.max(tri.a.z.max(tri.b.z).max(tri.c.z));
            any_valid = true;
        }

        if !any_valid
            || !min_x.is_finite()
            || !min_y.is_finite()
            || !max_x.is_finite()
            || !max_y.is_finite()
        {
            return Self {
                aabb: None,
                min_x: 0.0,
                min_y: 0.0,
                cell_size: 1.0,
                nx: 0,
                ny: 0,
                cells: Vec::new(),
            };
        }

        let aabb = Some(Aabb3 {
            min: Point3::new(min_x, min_y, min_z),
            max: Point3::new(max_x, max_y, max_z),
        });
        let span_x = (max_x - min_x).max(1.0);
        let span_y = (max_y - min_y).max(1.0);
        let max_dim = 256usize;
        let cell_size = (span_x / (max_dim as f64))
            .max(span_y / (max_dim as f64))
            .max(0.1);
        let nx = ((span_x / cell_size).ceil() as usize).clamp(1, max_dim);
        let ny = ((span_y / cell_size).ceil() as usize).clamp(1, max_dim);
        let mut cells: Vec<Option<(f64, f64)>> = vec![None; nx.saturating_mul(ny)];

        for tri in &mesh.triangles {
            if !tri.is_finite() {
                continue;
            }
            let area2 = tri.double_area_vec();
            let len = area2.length();
            if !len.is_finite() || len <= 1e-12 {
                continue;
            }
            let nz = area2.z / len;
            if nz <= 1e-4 {
                continue;
            }
            let slope_deg = nz.clamp(-1.0, 1.0).acos().to_degrees();
            let tmin_x = tri.a.x.min(tri.b.x).min(tri.c.x);
            let tmax_x = tri.a.x.max(tri.b.x).max(tri.c.x);
            let tmin_y = tri.a.y.min(tri.b.y).min(tri.c.y);
            let tmax_y = tri.a.y.max(tri.b.y).max(tri.c.y);

            let gx_start = (((tmin_x - 1e-7 - min_x) / cell_size - 0.5).ceil() as isize).max(0);
            let gx_end = (((tmax_x + 1e-7 - min_x) / cell_size - 0.5).floor() as isize)
                .min((nx - 1) as isize);
            let gy_start = (((tmin_y - 1e-7 - min_y) / cell_size - 0.5).ceil() as isize).max(0);
            let gy_end = (((tmax_y + 1e-7 - min_y) / cell_size - 0.5).floor() as isize)
                .min((ny - 1) as isize);

            let mut hit_any = false;
            if gx_start <= gx_end && gy_start <= gy_end {
                for gy in (gy_start as usize)..=(gy_end as usize) {
                    let cy = min_y + ((gy as f64) + 0.5) * cell_size;
                    for gx in (gx_start as usize)..=(gx_end as usize) {
                        let cx = min_x + ((gx as f64) + 0.5) * cell_size;
                        if let Some(z_hit) = barycentric_z_if_inside(tri.a, tri.b, tri.c, cx, cy) {
                            hit_any = true;
                            if let Some(slot) = cells.get_mut(gy * nx + gx)
                                && slot.is_none_or(|(prev_z, _)| z_hit > prev_z)
                            {
                                *slot = Some((z_hit, slope_deg));
                            }
                        }
                    }
                }
            }

            // For sub-cell micro-triangles that fall between cell centers, update the centroid cell
            // so dense terrain peaks are never dropped.
            if !hit_any {
                let mx = (tri.a.x + tri.b.x + tri.c.x) / 3.0;
                let my = (tri.a.y + tri.b.y + tri.c.y) / 3.0;
                let mz = (tri.a.z + tri.b.z + tri.c.z) / 3.0;
                let cgx = (((mx - min_x) / cell_size).floor() as isize).clamp(0, (nx - 1) as isize)
                    as usize;
                let cgy = (((my - min_y) / cell_size).floor() as isize).clamp(0, (ny - 1) as isize)
                    as usize;
                if let Some(slot) = cells.get_mut(cgy * nx + cgx)
                    && slot.is_none_or(|(prev_z, _)| mz > prev_z)
                {
                    *slot = Some((mz, slope_deg));
                }
            }
        }

        Self {
            aabb,
            min_x,
            min_y,
            cell_size,
            nx,
            ny,
            cells,
        }
    }

    /// Bounding box of all valid triangles in the rasterized mesh.
    pub fn aabb(&self) -> Option<Aabb3> {
        self.aabb
    }

    /// Grid dimensions `(nx, ny)`.
    pub fn grid_dims(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    /// Grid cell size in millimeters.
    pub fn cell_size_mm(&self) -> f64 {
        self.cell_size
    }

    /// Sample Z height and local slope at `(x_mm, y_mm)` in `O(1)` via bilinear interpolation.
    pub fn sample_at(&self, x_mm: f64, y_mm: f64) -> Option<TopSurfaceSample> {
        self.sample_bilinear(x_mm, y_mm)
    }

    /// Bilinear `O(1)` Z interpolation across valid neighbor cells (falling back cleanly at edges)
    /// and returning exact local slope.
    pub fn sample_bilinear(&self, x_mm: f64, y_mm: f64) -> Option<TopSurfaceSample> {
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

        let fx = ((x_mm - self.min_x) / self.cell_size - 0.5).clamp(0.0, (self.nx - 1) as f64);
        let fy = ((y_mm - self.min_y) / self.cell_size - 0.5).clamp(0.0, (self.ny - 1) as f64);
        let gx0 = (fx.floor() as usize).min(self.nx - 1);
        let gy0 = (fy.floor() as usize).min(self.ny - 1);
        let gx1 = (gx0 + 1).min(self.nx - 1);
        let gy1 = (gy0 + 1).min(self.ny - 1);
        let tx = (fx - (gx0 as f64)).clamp(0.0, 1.0);
        let ty = (fy - (gy0 as f64)).clamp(0.0, 1.0);

        let corners = [
            (gx0, gy0, (1.0 - tx) * (1.0 - ty)),
            (gx1, gy0, tx * (1.0 - ty)),
            (gx0, gy1, (1.0 - tx) * ty),
            (gx1, gy1, tx * ty),
        ];

        let mut w_sum = 0.0_f64;
        let mut z_acc = 0.0_f64;
        let mut slope_acc = 0.0_f64;

        for (gx, gy, w) in corners {
            if w <= 0.0 {
                continue;
            }
            let Some(Some((cz, cslope))) = self.cells.get(gy * self.nx + gx).copied() else {
                continue;
            };
            w_sum += w;
            z_acc += w * cz;
            slope_acc += w * cslope;
        }

        if w_sum <= 1e-9 {
            return None;
        }

        let z_mm = z_acc / w_sum;
        let slope_deg = slope_acc / w_sum;
        let rad = slope_deg.clamp(0.0, 90.0).to_radians();
        Some(TopSurfaceSample {
            z_mm,
            slope_deg,
            normal: [rad.sin(), 0.0, rad.cos()],
        })
    }

    /// Check whether a nozzle tip at `(x_mm, y_mm, z_mm)` clears the banded heightfield
    /// up to `z_cap_mm` (planar ceiling) within a 2.5D [`ToolheadEnvelope`].
    pub fn is_envelope_clear_in_band(
        &self,
        x_mm: f64,
        y_mm: f64,
        z_mm: f64,
        z_cap_mm: f64,
        env: &ToolheadEnvelope,
    ) -> bool {
        self.is_envelope_clear_in_band_conformal(
            x_mm,
            y_mm,
            z_mm,
            z_cap_mm,
            0.0,
            f64::INFINITY,
            f64::NEG_INFINITY,
            env,
        )
    }

    /// Check whether a conformal nozzle tip at `(x_mm, y_mm, z_mm)` clears the banded heightfield
    /// up to `z_cap_mm` within a 2.5D [`ToolheadEnvelope`], accounting for conformal band filtering.
    #[allow(clippy::too_many_arguments)]
    pub fn is_envelope_clear_in_band_conformal(
        &self,
        x_mm: f64,
        y_mm: f64,
        z_mm: f64,
        z_cap_mm: f64,
        z_offset_eff_mm: f64,
        max_slope_deg: f64,
        min_band_z_mm: f64,
        env: &ToolheadEnvelope,
    ) -> bool {
        const EPS: f64 = 0.02;
        if !x_mm.is_finite()
            || !y_mm.is_finite()
            || !z_mm.is_finite()
            || !z_cap_mm.is_finite()
            || !z_offset_eff_mm.is_finite()
            || max_slope_deg.is_nan()
            || min_band_z_mm.is_nan()
        {
            return false;
        }
        if self.nx == 0 || self.ny == 0 || z_cap_mm <= z_mm + EPS {
            return true;
        }

        let max_dz = (z_cap_mm - z_mm).max(0.0);
        let cell_margin = (0.07 * self.cell_size).clamp(0.02, 0.06);
        let padded_env = env.padded(cell_margin);

        let (gx0, gx1, gy0, gy1) =
            if env.gantry_z_mm().is_finite() && max_dz > env.gantry_z_mm() + EPS {
                (0, self.nx - 1, 0, self.ny - 1)
            } else {
                let max_r = env.max_xy_reach_mm(max_dz) + 0.5 * self.cell_size;
                cell_range(
                    x_mm - max_r,
                    x_mm + max_r,
                    y_mm - max_r,
                    y_mm + max_r,
                    self.min_x,
                    self.min_y,
                    self.cell_size,
                    self.nx,
                    self.ny,
                )
            };

        let half_cell = 0.5 * self.cell_size;
        for gy in gy0..=gy1 {
            let cy = self.min_y + ((gy as f64) + 0.5) * self.cell_size;
            let dy_signed = cy - y_mm;
            for gx in gx0..=gx1 {
                let Some(Some((raw_z, cell_slope))) = self.cells.get(gy * self.nx + gx).copied()
                else {
                    continue;
                };
                let z_surf_cap = z_cap_mm - z_offset_eff_mm.min(0.0);
                let is_non_conformal =
                    raw_z > z_surf_cap || cell_slope > max_slope_deg || raw_z < min_band_z_mm;
                let obs_z = if raw_z > z_surf_cap {
                    z_cap_mm
                } else if is_non_conformal {
                    raw_z.min(z_cap_mm)
                } else {
                    (raw_z + z_offset_eff_mm).min(z_cap_mm)
                };
                let dz = obs_z - z_mm;
                if dz <= EPS {
                    continue;
                }
                let cx = self.min_x + ((gx as f64) + 0.5) * self.cell_size;
                let dx_signed = cx - x_mm;
                let min_dz = if is_non_conformal {
                    padded_env.min_dz_over_box(
                        dx_signed - half_cell,
                        dx_signed + half_cell,
                        dy_signed - half_cell,
                        dy_signed + half_cell,
                    )
                } else {
                    let d_xy = dx_signed.hypot(dy_signed);
                    if d_xy <= 0.25 {
                        continue;
                    }
                    if d_xy <= 1.0 {
                        env.min_dz_at(dx_signed, dy_signed)
                    } else {
                        padded_env.min_dz_over_box(
                            dx_signed - half_cell,
                            dx_signed + half_cell,
                            dy_signed - half_cell,
                            dy_signed + half_cell,
                        )
                    }
                };
                if min_dz < dz {
                    return false;
                }
            }
        }
        true
    }

    /// Check whether a conformal nozzle tip at `(x_mm, y_mm, z_mm)` clears the banded heightfield
    /// up to `z_cap_mm` (planar ceiling) within the truncated nozzle clearance cone.
    #[allow(clippy::too_many_arguments)]
    pub fn is_cone_clear_in_band(
        &self,
        x_mm: f64,
        y_mm: f64,
        z_mm: f64,
        z_cap_mm: f64,
        z_offset_eff_mm: f64,
        max_slope_deg: f64,
        min_band_z_mm: f64,
        clearance_deg: f64,
        tip_clearance_mm: f64,
    ) -> bool {
        if !clearance_deg.is_finite() || !tip_clearance_mm.is_finite() || clearance_deg <= 0.0 {
            return false;
        }
        let env = ToolheadEnvelope::from_cone(clearance_deg, tip_clearance_mm);
        self.is_envelope_clear_in_band_conformal(
            x_mm,
            y_mm,
            z_mm,
            z_cap_mm,
            z_offset_eff_mm,
            max_slope_deg,
            min_band_z_mm,
            &env,
        )
    }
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
    /// triangles inside the given 2.5D [`ToolheadEnvelope`].
    pub fn is_envelope_clear(
        &self,
        x_mm: f64,
        y_mm: f64,
        z_mm: f64,
        env: &ToolheadEnvelope,
    ) -> bool {
        if !x_mm.is_finite() || !y_mm.is_finite() || !z_mm.is_finite() {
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
        if env.gantry_z_mm().is_finite() && aabb.max.z > z_mm + env.gantry_z_mm() + eps {
            return false;
        }

        let max_dz = (aabb.max.z - z_mm).max(0.0);
        let max_r = env.max_xy_reach_mm(max_dz);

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
                let cell_r_max = env.max_xy_reach_mm(cell_mz - z_mm);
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
                    let tri_r_max = env.max_xy_reach_mm(tri.max_z - z_mm);
                    if tri.max_x < x_mm - tri_r_max
                        || tri.min_x > x_mm + tri_r_max
                        || tri.max_y < y_mm - tri_r_max
                        || tri.min_y > y_mm + tri_r_max
                    {
                        continue;
                    }
                    if triangle_hits_envelope(
                        Triangle::new(tri.a, tri.b, tri.c),
                        x_mm,
                        y_mm,
                        z_mm,
                        eps,
                        env,
                    ) {
                        return false;
                    }
                }
            }
        }
        true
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
        if !clearance_deg.is_finite() || !tip_clearance_mm.is_finite() || clearance_deg <= 0.0 {
            return false;
        }
        let env = ToolheadEnvelope::from_cone(clearance_deg, tip_clearance_mm);
        self.is_envelope_clear(x_mm, y_mm, z_mm, &env)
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
fn triangle_hits_envelope(
    tri: Triangle,
    ox: f64,
    oy: f64,
    oz: f64,
    eps: f64,
    env: &ToolheadEnvelope,
) -> bool {
    let z_cut = oz + eps;
    let clipped = clip_triangle_above_z([tri.a, tri.b, tri.c], z_cut);
    if clipped.len() < 3 {
        return false;
    }

    let rel_clipped: Vec<Point3> = clipped
        .iter()
        .map(|p| Point3::new(p.x - ox, p.y - oy, p.z - oz))
        .collect();

    if env.gantry_z_mm().is_finite() && rel_clipped.iter().any(|p| p.z > env.gantry_z_mm() + 1e-5) {
        return true;
    }

    // Vertical ray at nozzle axis `(0, 0)` through the clipped triangle above `oz + eps`.
    for i in 1..(rel_clipped.len() - 1) {
        if let (Some(&p0), Some(&p1), Some(&p2)) = (
            rel_clipped.first(),
            rel_clipped.get(i),
            rel_clipped.get(i + 1),
        ) && let Some(dz_hit) = barycentric_z_if_inside(p0, p1, p2, 0.0, 0.0)
            && dz_hit > eps
        {
            return true;
        }
    }

    // Tip cone / isotropic shroud check.
    let tip_radius = env.tip_radius_mm();
    let tan_tip = env.cone_deg().to_radians().tan();
    let tip_clear = env.tip_clearance_mm();
    let tan_shroud = env
        .shroud_deg()
        .map_or(tan_tip, |deg| deg.to_radians().tan());

    if env.shroud_deg().is_some() || env.zones().is_empty() {
        if rel_polygon_hits_cone(
            &rel_clipped,
            eps,
            tip_radius,
            tip_clear,
            tan_tip,
            tan_shroud,
        ) {
            return true;
        }
    } else if tip_clear > eps {
        let mut tip_poly = rel_clipped.clone();
        clip_poly_halfspace(&mut tip_poly, |p| tip_clear - p.z);
        if tip_poly.len() >= 2
            && rel_polygon_hits_cone(&tip_poly, eps, tip_radius, tip_clear, tan_tip, tan_tip)
        {
            return true;
        }
    }

    let max_dz = rel_clipped
        .iter()
        .map(|p| p.z)
        .fold(f64::NEG_INFINITY, f64::max);
    for zone in env.zones() {
        if max_dz <= zone.z_min_mm + 1e-5 {
            continue;
        }
        if rel_polygon_hits_zone(&rel_clipped, zone) {
            return true;
        }
    }

    false
}

fn rel_polygon_hits_cone(
    poly: &[Point3],
    eps: f64,
    tip_radius: f64,
    tip_clear: f64,
    tan_tip: f64,
    tan_shroud: f64,
) -> bool {
    for p in poly {
        if p.z > eps {
            let r = p.x.hypot(p.y);
            let r_cone = tip_radius + cone_radius_at_dz(p.z, tip_clear, tan_tip, tan_shroud);
            if r < r_cone - 1e-5 {
                return true;
            }
        }
    }

    let n = poly.len();
    for i in 0..n {
        let (Some(&p0), Some(&p1)) = (poly.get(i), poly.get((i + 1) % n)) else {
            continue;
        };
        if rel_segment_hits_cone(p0, p1, eps, tip_radius, tip_clear, tan_tip, tan_shroud) {
            return true;
        }
    }
    false
}

fn rel_polygon_hits_zone(poly: &[Point3], zone: &ToolheadZone) -> bool {
    const TOL: f64 = 1e-5;
    let mut work = poly.to_vec();
    clip_poly_halfspace(&mut work, |p| p.x - (zone.min_dx_mm + TOL));
    if work.is_empty() {
        return false;
    }
    clip_poly_halfspace(&mut work, |p| (zone.max_dx_mm - TOL) - p.x);
    if work.is_empty() {
        return false;
    }
    clip_poly_halfspace(&mut work, |p| p.y - (zone.min_dy_mm + TOL));
    if work.is_empty() {
        return false;
    }
    clip_poly_halfspace(&mut work, |p| (zone.max_dy_mm - TOL) - p.y);
    if work.is_empty() {
        return false;
    }
    clip_poly_halfspace(&mut work, |p| p.z - (zone.z_min_mm + TOL));
    if work.is_empty() {
        return false;
    }
    if zone.chamfer_mm > 0.0 {
        let base = zone.z_min_mm + zone.chamfer_mm + TOL;
        clip_poly_halfspace(&mut work, |p| p.z + p.x - (base + zone.min_dx_mm));
        if work.is_empty() {
            return false;
        }
        clip_poly_halfspace(&mut work, |p| p.z - p.x - (base - zone.max_dx_mm));
        if work.is_empty() {
            return false;
        }
        clip_poly_halfspace(&mut work, |p| p.z + p.y - (base + zone.min_dy_mm));
        if work.is_empty() {
            return false;
        }
        clip_poly_halfspace(&mut work, |p| p.z - p.y - (base - zone.max_dy_mm));
        if work.is_empty() {
            return false;
        }
    }
    !work.is_empty()
}

fn clip_poly_halfspace<F>(poly: &mut Vec<Point3>, eval: F)
where
    F: Fn(Point3) -> f64,
{
    let n = poly.len();
    if n == 0 {
        return;
    }
    let mut out = Vec::with_capacity(n + 2);
    for i in 0..n {
        let (Some(&cur), Some(&nxt)) = (poly.get(i), poly.get((i + 1) % n)) else {
            continue;
        };
        let d_cur = eval(cur);
        let d_nxt = eval(nxt);
        let cur_in = d_cur >= 0.0;
        let nxt_in = d_nxt >= 0.0;
        if cur_in {
            out.push(cur);
        }
        if cur_in != nxt_in {
            let denom = d_cur - d_nxt;
            if denom.abs() > 1e-12 {
                let t = (d_cur / denom).clamp(0.0, 1.0);
                out.push(Point3::new(
                    cur.x + t * (nxt.x - cur.x),
                    cur.y + t * (nxt.y - cur.y),
                    cur.z + t * (nxt.z - cur.z),
                ));
            }
        }
    }
    *poly = out;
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

fn rel_segment_hits_cone(
    p0: Point3,
    p1: Point3,
    eps: f64,
    tip_radius: f64,
    tip_clear: f64,
    tan_tip: f64,
    tan_shroud: f64,
) -> bool {
    // Split segment at dz == tip_clear so each sub-segment sees a linear cone radius function.
    let dz0 = p0.z - tip_clear;
    let dz1 = p1.z - tip_clear;
    if dz0 * dz1 < 0.0 && (p1.z - p0.z).abs() > 1e-12 {
        let t = ((tip_clear - p0.z) / (p1.z - p0.z)).clamp(0.0, 1.0);
        let pm = Point3::new(
            p0.x + t * (p1.x - p0.x),
            p0.y + t * (p1.y - p0.y),
            tip_clear,
        );
        return rel_segment_piece_hits_cone(
            p0, pm, eps, tip_radius, tip_clear, tan_tip, tan_shroud,
        ) || rel_segment_piece_hits_cone(
            pm, p1, eps, tip_radius, tip_clear, tan_tip, tan_shroud,
        );
    }
    rel_segment_piece_hits_cone(p0, p1, eps, tip_radius, tip_clear, tan_tip, tan_shroud)
}

fn rel_segment_piece_hits_cone(
    p0: Point3,
    p1: Point3,
    eps: f64,
    tip_radius: f64,
    tip_clear: f64,
    tan_tip: f64,
    tan_shroud: f64,
) -> bool {
    // On a single linear regime, gap(t) = r(t) - r_cone(dz(t)) is convex on [0, 1].
    let eval = |t: f64| -> f64 {
        let x = p0.x + t * (p1.x - p0.x);
        let y = p0.y + t * (p1.y - p0.y);
        let dz = p0.z + t * (p1.z - p0.z);
        if dz <= eps {
            return f64::INFINITY;
        }
        x.hypot(y) - (tip_radius + cone_radius_at_dz(dz, tip_clear, tan_tip, tan_shroud))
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

#[cfg(test)]
mod tests {
    use super::*;

    fn make_box_mesh(
        min_x: f64,
        max_x: f64,
        min_y: f64,
        max_y: f64,
        min_z: f64,
        max_z: f64,
    ) -> TriangleMesh {
        let p000 = Point3::new(min_x, min_y, min_z);
        let p100 = Point3::new(max_x, min_y, min_z);
        let p110 = Point3::new(max_x, max_y, min_z);
        let p010 = Point3::new(min_x, max_y, min_z);
        let p001 = Point3::new(min_x, min_y, max_z);
        let p101 = Point3::new(max_x, min_y, max_z);
        let p111 = Point3::new(max_x, max_y, max_z);
        let p011 = Point3::new(min_x, max_y, max_z);
        TriangleMesh::new(vec![
            Triangle::new(p000, p010, p110),
            Triangle::new(p000, p110, p100),
            Triangle::new(p001, p101, p111),
            Triangle::new(p001, p111, p011),
            Triangle::new(p000, p100, p101),
            Triangle::new(p000, p101, p001),
            Triangle::new(p010, p011, p111),
            Triangle::new(p010, p111, p110),
            Triangle::new(p000, p001, p011),
            Triangle::new(p000, p011, p010),
            Triangle::new(p100, p110, p111),
            Triangle::new(p100, p111, p101),
        ])
        .unwrap()
    }

    #[test]
    fn sampler_and_heightfield_anisotropic_core_one_clearance() {
        // 10 mm tall central tower `[40, 60] x [40, 60] x [0, 10]` surrounded by a flat baseplate.
        let mut tris = make_box_mesh(0.0, 100.0, 0.0, 100.0, 0.0, 1.0).triangles;
        tris.extend(make_box_mesh(40.0, 60.0, 40.0, 60.0, 0.0, 10.0).triangles);
        let mesh = TriangleMesh::new(tris).unwrap();
        let sampler = MeshTopSurfaceSampler::new(&mesh);
        let hf = TopSurfaceHeightfield::rasterize(&mesh);

        let core_env = ToolheadEnvelope::prusa_core_one_nextruder();
        let cone_env = ToolheadEnvelope::from_cone(20.0, 2.5);

        // Nozzle at z = 1.0 (dz = 9.0 to tower top at 10.0).
        // Front -Y corridor: nozzle at y = 70.6 => wall max_y = 60.0 is at dy = -10.6 (CLEAR).
        assert!(sampler.is_envelope_clear(50.0, 70.6, 1.0, &core_env));
        assert!(hf.is_envelope_clear_in_band(50.0, 70.6, 1.0, 10.0, &core_env));
        // Legacy 20 deg cone would falsely block out to ~44 mm!
        assert!(!sampler.is_envelope_clear(50.0, 70.6, 1.0, &cone_env));
        assert!(!sampler.is_cone_clear(50.0, 70.6, 1.0, 20.0, 2.5));

        // Moving inside sock front edge (dy = -9.8): COLLIDES.
        assert!(!sampler.is_envelope_clear(50.0, 69.8, 1.0, &core_env));
        assert!(!hf.is_envelope_clear_in_band(50.0, 69.8, 1.0, 10.0, &core_env));

        // Rear +Y U-duct / fan plenum: nozzle at y = 29.4 => wall min_y = 40.0 is at dy = +10.6 (COLLIDES).
        assert!(!sampler.is_envelope_clear(50.0, 29.4, 1.0, &core_env));
        assert!(!hf.is_envelope_clear_in_band(50.0, 29.4, 1.0, 10.0, &core_env));
        // Rear clear past fan plenum (dy = +17.0, y = 23.0): CLEAR.
        assert!(sampler.is_envelope_clear(50.0, 23.0, 1.0, &core_env));
        assert!(hf.is_envelope_clear_in_band(50.0, 23.0, 1.0, 10.0, &core_env));

        // Left -X fan horn (`[-18.5, -12.5]`): nozzle at x = 75.0 => wall max_x = 60.0 is at dx = -15.0 (COLLIDES).
        assert!(!sampler.is_envelope_clear(75.0, 50.0, 1.0, &core_env));
        assert!(!hf.is_envelope_clear_in_band(75.0, 50.0, 1.0, 10.0, &core_env));
        // Left clear past -18.5 (dx = -19.2, x = 79.2): CLEAR.
        assert!(sampler.is_envelope_clear(79.2, 50.0, 1.0, &core_env));
        assert!(hf.is_envelope_clear_in_band(79.2, 50.0, 1.0, 10.0, &core_env));

        // Right +X fan horn (`[12.0, 22.0]`): nozzle at x = 20.0 => wall min_x = 40.0 is at dx = +20.0 (COLLIDES).
        assert!(!sampler.is_envelope_clear(20.0, 50.0, 1.0, &core_env));
        assert!(!hf.is_envelope_clear_in_band(20.0, 50.0, 1.0, 10.0, &core_env));
        // Right clear past +22.0 (dx = +22.8, x = 17.2): CLEAR.
        assert!(sampler.is_envelope_clear(17.2, 50.0, 1.0, &core_env));
        assert!(hf.is_envelope_clear_in_band(17.2, 50.0, 1.0, 10.0, &core_env));
    }

    #[test]
    fn triangle_spanning_across_zone_with_external_vertices_is_detected() {
        // Large horizontal triangle at z = 5.0 whose vertices are far outside the rear U-duct,
        // but whose interior spans straight across `dx in [-18.5, 22.0], dy in [2.5, 12.0]`.
        let mesh = TriangleMesh::new(vec![Triangle::new(
            Point3::new(-40.0, 8.0, 5.0),
            Point3::new(40.0, 8.0, 5.0),
            Point3::new(0.0, 40.0, 5.0),
        )])
        .unwrap();
        let sampler = MeshTopSurfaceSampler::new(&mesh);
        let core_env = ToolheadEnvelope::prusa_core_one_nextruder();
        assert!(!sampler.is_envelope_clear(0.0, 0.0, 0.0, &core_env));
    }
}
