//! Coarse 2D max-printed-Z heightfield for collision-safe travel planning and nozzle-cone checks.

use layercraft_geom::ToolheadEnvelope;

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
    max_deposited_z: f64,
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
            max_deposited_z: 0.0,
        }
    }

    /// Maximum deposited Z recorded in this heightfield (`0.0` when empty).
    #[inline]
    pub fn max_deposited_z(&self) -> f64 {
        self.max_deposited_z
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
        if z > 0.0 {
            self.max_deposited_z = self.max_deposited_z.max(z);
        }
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

    /// Compute the minimum safe travel Z (`req_z`) along XY polyline `pts` against `env`, if any
    /// deposited cell imposes a positive Z clearance requirement (`cell_z - clearance_dz > 0`).
    pub fn required_travel_z_along_polyline(
        &self,
        pts: &[(f64, f64)],
        env: &ToolheadEnvelope,
    ) -> Option<f64> {
        if pts.is_empty() || self.max_deposited_z <= 0.0 {
            return None;
        }
        let reach = env.max_xy_reach_mm(self.max_deposited_z);
        let sample_step = (0.5 * self.cell_size).max(0.4);
        let mut best_req_z = 0.0_f64;

        let mut check_point = |nx: f64, ny: f64| {
            if !nx.is_finite() || !ny.is_finite() {
                return;
            }
            let Some((gx0, gx1, gy0, gy1)) =
                self.cell_range(nx - reach, nx + reach, ny - reach, ny + reach)
            else {
                return;
            };
            for gy in gy0..=gy1 {
                let cell_y0 = self.min_y + (gy as f64) * self.cell_size - ny;
                let cell_y1 = cell_y0 + self.cell_size;
                for gx in gx0..=gx1 {
                    let Some(cell) = self.cells.get(gy * self.nx + gx) else {
                        continue;
                    };
                    if !cell.max_z.is_finite() || cell.max_z <= 0.0 || cell.max_z <= best_req_z {
                        continue;
                    }
                    let cell_x0 = self.min_x + (gx as f64) * self.cell_size - nx;
                    let cell_x1 = cell_x0 + self.cell_size;
                    let clearance_dz = env.min_dz_over_box(cell_x0, cell_x1, cell_y0, cell_y1);
                    let req_z = cell.max_z - clearance_dz;
                    if req_z > best_req_z {
                        best_req_z = req_z;
                    }
                }
            }
        };

        if let Some(&first) = pts.first() {
            check_point(first.0, first.1);
        }
        for pair in pts.windows(2) {
            let (Some(&a), Some(&b)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            if !a.0.is_finite() || !a.1.is_finite() || !b.0.is_finite() || !b.1.is_finite() {
                continue;
            }
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let steps = ((len / sample_step).ceil() as usize).clamp(1, 4096);
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let nx = a.0 + t * (b.0 - a.0);
                let ny = a.1 + t * (b.1 - a.1);
                check_point(nx, ny);
            }
        }

        (best_req_z > 0.0).then_some(best_req_z)
    }

    /// Check whether moving the nozzle tip along `p0 -> p1` intersects any previously deposited
    /// cell inside the 2.5D toolhead clearance envelope `env` (with vertical tolerance `margin_mm`).
    pub fn segment_hits_envelope(
        &self,
        p0: (f64, f64, f64),
        p1: (f64, f64, f64),
        env: &ToolheadEnvelope,
        margin_mm: f64,
        is_travel: bool,
    ) -> bool {
        if !p0.0.is_finite()
            || !p0.1.is_finite()
            || !p0.2.is_finite()
            || !p1.0.is_finite()
            || !p1.1.is_finite()
            || !p1.2.is_finite()
        {
            return true;
        }
        let safe_margin = if margin_mm.is_finite() {
            margin_mm.max(0.0)
        } else {
            0.0
        };
        let min_seg_z = p0.2.min(p1.2);
        if !self.global_max_z.is_finite() || self.max_deposited_z <= min_seg_z + safe_margin {
            return false;
        }

        let len_xy = (p1.0 - p0.0).hypot(p1.1 - p0.1);
        let len_z = (p1.2 - p0.2).abs();
        let step_mm = if !is_travel && env.is_isotropic_cone() {
            0.25
        } else {
            0.5
        };
        let steps = ((len_xy / step_mm).max(len_z / 0.5).ceil() as usize).clamp(1, 2048);
        let local_skip_r = if !is_travel && env.tip_radius_mm() > 0.0 {
            (env.tip_radius_mm() + std::f64::consts::FRAC_1_SQRT_2 * self.cell_size).max(0.45)
        } else {
            (0.5 * env.tip_radius_mm()).max(0.35)
        };

        for i in 0..=steps {
            let t = (i as f64) / (steps as f64);
            let nx = p0.0 + t * (p1.0 - p0.0);
            let ny = p0.1 + t * (p1.1 - p0.1);
            let nz = p0.2 + t * (p1.2 - p0.2);
            if self.max_deposited_z - nz <= safe_margin {
                continue;
            }
            let reach = env.max_xy_reach_mm((self.max_deposited_z - nz.min(p1.2)).max(0.0));
            let Some((gx0, gx1, gy0, gy1)) =
                self.cell_range(nx - reach, nx + reach, ny - reach, ny + reach)
            else {
                continue;
            };
            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    let Some(cell) = self.cells.get(gy * self.nx + gx) else {
                        continue;
                    };
                    if !cell.max_z.is_finite() || cell.max_z <= nz + safe_margin {
                        continue;
                    }
                    if is_travel {
                        let d0 = (cell.x - p0.0).hypot(cell.y - p0.1);
                        if d0 <= 0.75 && cell.max_z <= p0.2 + 0.25 {
                            continue;
                        }
                        let d1 = (cell.x - p1.0).hypot(cell.y - p1.1);
                        if d1 <= 0.75 && cell.max_z <= p1.2 + 0.25 {
                            continue;
                        }
                        let clearance_dz = env.min_dz_at(cell.x - nx, cell.y - ny);
                        if cell.max_z - nz > clearance_dz + safe_margin {
                            return true;
                        }
                    } else {
                        let dx = cell.x - nx;
                        let dy = cell.y - ny;
                        let d_xy = dx.hypot(dy);
                        let max_adj_slope = env.cone_deg().min(30.75).to_radians().tan();
                        let max_adj_dz = (d_xy * max_adj_slope).clamp(0.22, 0.45);
                        if d_xy <= local_skip_r && cell.max_z <= nz + max_adj_dz {
                            continue;
                        }
                        let clearance_dz = env.min_dz_at(dx, dy);
                        let eff_margin = if env.is_isotropic_cone() {
                            safe_margin.max(1e-4)
                        } else {
                            safe_margin
                        };
                        if cell.max_z - nz > clearance_dz + eff_margin {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// Check whether moving the nozzle tip along `(x0, y0, z0) -> (x1, y1, z1)` intersects any
    /// previously deposited cell inside the truncated nozzle clearance cone.
    #[allow(clippy::too_many_arguments, dead_code)]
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
        let env = ToolheadEnvelope::from_cone(clearance_deg, tip_clearance_mm);
        self.segment_hits_envelope((x0, y0, z0), (x1, y1, z1), &env, 0.025, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nextruder_tip_radius_allows_adjacent_sloped_beads_while_catching_fan_horn_wall() {
        let mut hf = PrintedHeightfield::new(250.0, 220.0, 0.5);
        let env = ToolheadEnvelope::prusa_core_one_nextruder();

        // Adjacent uphill bead at d_xy = 0.5 mm, dz = +0.14 mm must not self-collide.
        hf.deposit_segment(50.0, 50.5, 2.14, 60.0, 50.5, 2.14);
        assert!(
            !hf.segment_hits_envelope((50.0, 50.0, 2.0), (60.0, 50.0, 2.0), &env, 0.025, false),
            "adjacent sloped bead within tip clearance should not self-collide"
        );

        // Adjacent ~24 deg sloped bead at d_xy = 0.58 mm, dz = +0.26 mm must also be allowed.
        hf.deposit_segment(50.0, 50.58, 2.26, 60.0, 50.58, 2.26);
        assert!(
            !hf.segment_hits_envelope((50.0, 50.0, 2.0), (60.0, 50.0, 2.0), &env, 0.025, false),
            "adjacent ~24 deg sloped bead within tip clearance should not self-collide"
        );

        // A steep vertical step >= 0.30 mm at d_xy = 0.50 mm beside the nozzle still hits.
        hf.deposit_segment(50.0, 51.0, 2.30, 60.0, 51.0, 2.30);
        assert!(
            hf.segment_hits_envelope((50.0, 50.5, 2.0), (60.0, 50.5, 2.0), &env, 0.025, false),
            "vertical step >= 0.30 mm beside nozzle should still trigger collision"
        );

        // A 2.2 mm tall wall under the cooling fan horn (dx = 15.0 mm, dz = 2.0 mm > 1.5 mm) hits.
        let mut hf_horn = PrintedHeightfield::new(250.0, 220.0, 0.5);
        hf_horn.deposit_segment(65.0, 48.0, 2.2, 65.0, 52.0, 2.2);
        assert!(
            hf_horn.segment_hits_envelope((50.0, 50.0, 0.2), (50.0, 51.0, 0.2), &env, 0.025, false),
            "wall exceeding fan horn overhang clearance at dx=15 mm should trigger collision"
        );
    }
}
