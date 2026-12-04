//! Coarse 2D max-printed-Z heightfield for collision-safe travel planning and nozzle-cone checks.

/// One cell in the coarse 2D deposited-Z heightfield, storing the highest deposited sample.
#[derive(Debug, Clone, Copy)]
struct HeightCell {
    max_z: f64,
    x: f64,
    y: f64,
}

impl HeightCell {
    const EMPTY: Self = Self {
        max_z: f64::NEG_INFINITY,
        x: 0.0,
        y: 0.0,
    };
}

/// Coarse 2D grid tracking maximum deposited Z and sample coordinates across the build plate.
#[derive(Debug, Clone)]
pub(crate) struct PrintedHeightfield {
    min_x: f64,
    min_y: f64,
    cell_size: f64,
    nx: usize,
    ny: usize,
    cells: Vec<HeightCell>,
    global_max_z: f64,
}

impl PrintedHeightfield {
    /// Allocate a heightfield covering `[-2, bed_width_mm + 2] x [-2, bed_depth_mm + 2]`.
    pub(crate) fn new(bed_width_mm: f64, bed_depth_mm: f64, preferred_cell_mm: f64) -> Self {
        let safe_w = if bed_width_mm.is_finite() && bed_width_mm > 1.0 {
            bed_width_mm
        } else {
            250.0
        };
        let safe_d = if bed_depth_mm.is_finite() && bed_depth_mm > 1.0 {
            bed_depth_mm
        } else {
            250.0
        };
        let min_x = -2.0;
        let min_y = -2.0;
        let span_x = safe_w + 4.0;
        let span_y = safe_d + 4.0;
        let cell_size = (span_x.max(span_y) / 800.0).max(preferred_cell_mm.max(0.25));
        let nx = ((span_x / cell_size).ceil() as usize).clamp(1, 1024);
        let ny = ((span_y / cell_size).ceil() as usize).clamp(1, 1024);
        Self {
            min_x,
            min_y,
            cell_size,
            nx,
            ny,
            cells: vec![HeightCell::EMPTY; nx * ny],
            global_max_z: f64::NEG_INFINITY,
        }
    }

    fn cell_coords(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let gx = ((x - self.min_x) / self.cell_size).floor() as isize;
        let gy = ((y - self.min_y) / self.cell_size).floor() as isize;
        if gx < 0 || gy < 0 || gx >= self.nx as isize || gy >= self.ny as isize {
            return None;
        }
        Some((gx as usize, gy as usize))
    }

    fn cell_range(
        &self,
        min_x: f64,
        max_x: f64,
        min_y: f64,
        max_y: f64,
    ) -> Option<(usize, usize, usize, usize)> {
        if !min_x.is_finite() || !max_x.is_finite() || !min_y.is_finite() || !max_y.is_finite() {
            return None;
        }
        let gx0 = ((min_x - self.min_x) / self.cell_size).floor() as isize;
        let gx1 = ((max_x - self.min_x) / self.cell_size).floor() as isize;
        let gy0 = ((min_y - self.min_y) / self.cell_size).floor() as isize;
        let gy1 = ((max_y - self.min_y) / self.cell_size).floor() as isize;
        if gx1 < 0 || gy1 < 0 || gx0 >= self.nx as isize || gy0 >= self.ny as isize {
            return None;
        }
        let x0 = gx0.clamp(0, (self.nx - 1) as isize) as usize;
        let x1 = gx1.clamp(0, (self.nx - 1) as isize) as usize;
        let y0 = gy0.clamp(0, (self.ny - 1) as isize) as usize;
        let y1 = gy1.clamp(0, (self.ny - 1) as isize) as usize;
        Some((x0.min(x1), x0.max(x1), y0.min(y1), y0.max(y1)))
    }

    fn record_point(&mut self, x: f64, y: f64, z: f64) {
        if !z.is_finite() {
            return;
        }
        if let Some((gx, gy)) = self.cell_coords(x, y)
            && let Some(cell) = self.cells.get_mut(gy * self.nx + gx)
            && z > cell.max_z
        {
            *cell = HeightCell { max_z: z, x, y };
        }
        self.global_max_z = self.global_max_z.max(z);
    }

    /// Record an extruded 3D segment `(x0, y0, z0) -> (x1, y1, z1)` into the heightfield.
    pub(crate) fn deposit_segment(&mut self, x0: f64, y0: f64, z0: f64, x1: f64, y1: f64, z1: f64) {
        if !x0.is_finite()
            || !y0.is_finite()
            || !z0.is_finite()
            || !x1.is_finite()
            || !y1.is_finite()
            || !z1.is_finite()
        {
            return;
        }
        let len_xy = (x1 - x0).hypot(y1 - y0);
        let step = 0.4 * self.cell_size;
        let steps = ((len_xy / step).ceil() as usize).clamp(1, 512);
        for i in 0..=steps {
            let t = (i as f64) / (steps as f64);
            self.record_point(x0 + t * (x1 - x0), y0 + t * (y1 - y0), z0 + t * (z1 - z0));
        }
    }

    /// Return the maximum deposited Z found within `pad_mm` of any point along `pts`, if any.
    pub(crate) fn max_z_along_polyline(&self, pts: &[(f64, f64)], pad_mm: f64) -> Option<f64> {
        if !self.global_max_z.is_finite() || pts.len() < 2 {
            return None;
        }
        let pad = pad_mm.max(0.0);
        let mut best = f64::NEG_INFINITY;
        for pair in pts.windows(2) {
            let (Some(&a), Some(&b)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let steps = ((len / (0.5 * self.cell_size)).ceil() as usize).clamp(1, 512);
            for i in 0..=steps {
                let t = (i as f64) / (steps as f64);
                let x = a.0 + t * (b.0 - a.0);
                let y = a.1 + t * (b.1 - a.1);
                let Some((gx0, gx1, gy0, gy1)) =
                    self.cell_range(x - pad, x + pad, y - pad, y + pad)
                else {
                    continue;
                };
                for gy in gy0..=gy1 {
                    for gx in gx0..=gx1 {
                        if let Some(cell) = self.cells.get(gy * self.nx + gx)
                            && cell.max_z > best
                        {
                            best = cell.max_z;
                        }
                    }
                }
            }
        }
        best.is_finite().then_some(best)
    }

    /// Check whether moving the nozzle tip along `(x0, y0, z0) -> (x1, y1, z1)` intersects any
    /// previously deposited cell inside the truncated nozzle clearance cone.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn segment_hits_cone(
        &self,
        x0: f64,
        y0: f64,
        z0: f64,
        x1: f64,
        y1: f64,
        z1: f64,
        clearance_deg: f64,
        tip_clearance_mm: f64,
    ) -> bool {
        const EPS: f64 = 0.025;
        let min_seg_z = z0.min(z1);
        if !self.global_max_z.is_finite() || self.global_max_z <= min_seg_z + EPS {
            return false;
        }
        if !x0.is_finite()
            || !y0.is_finite()
            || !z0.is_finite()
            || !x1.is_finite()
            || !y1.is_finite()
            || !z1.is_finite()
        {
            return true;
        }
        let clamped_deg = clearance_deg.clamp(0.5, 89.5);
        let tip_clear = tip_clearance_mm.max(0.0);
        let tan_tip = clamped_deg.to_radians().tan();
        let tan_shroud = (clamped_deg * 0.5).clamp(0.5, 89.5).to_radians().tan();

        let len_xy = (x1 - x0).hypot(y1 - y0);
        let steps = ((len_xy / 0.25).ceil() as usize).clamp(1, 256);
        for i in 0..=steps {
            let t = (i as f64) / (steps as f64);
            let nx = x0 + t * (x1 - x0);
            let ny = y0 + t * (y1 - y0);
            let nz = z0 + t * (z1 - z0);
            let max_dz = self.global_max_z - nz;
            if max_dz <= EPS {
                continue;
            }
            let max_r = cone_radius_at_dz(max_dz, tip_clear, tan_tip, tan_shroud);
            let Some((gx0, gx1, gy0, gy1)) =
                self.cell_range(nx - max_r, nx + max_r, ny - max_r, ny + max_r)
            else {
                continue;
            };
            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    let Some(cell) = self.cells.get(gy * self.nx + gx) else {
                        continue;
                    };
                    if cell.max_z <= nz + EPS {
                        continue;
                    }
                    let dz = cell.max_z - nz;
                    let r_cone = cone_radius_at_dz(dz, tip_clear, tan_tip, tan_shroud);
                    let d_xy = (cell.x - nx).hypot(cell.y - ny);
                    if d_xy < r_cone - 1e-4 {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[inline]
fn cone_radius_at_dz(dz: f64, tip_clear: f64, tan_tip: f64, tan_shroud: f64) -> f64 {
    if dz <= 0.0 {
        0.0
    } else if dz <= tip_clear {
        dz / tan_tip
    } else {
        tip_clear / tan_tip + (dz - tip_clear) / tan_shroud
    }
}
