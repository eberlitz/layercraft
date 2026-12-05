//! 2.5D toolhead collision envelope for non-planar and travel clearance checks.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Axis-aligned rectangular toolhead obstruction zone relative to the nozzle tip `(0, 0, 0)`.
///
/// Coordinates use the slicer build-plate frame (`-Y` = front of toolhead, `+Y` = rear of toolhead),
/// with `z_min_mm` measured upward from the nozzle orifice plane (`dz = 0`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct ToolheadZone {
    pub min_dx_mm: f64,
    pub max_dx_mm: f64,
    pub min_dy_mm: f64,
    pub max_dy_mm: f64,
    pub z_min_mm: f64,
    pub chamfer_mm: f64,
}

impl ToolheadZone {
    /// Construct a sanitized toolhead obstruction zone.
    pub fn new(
        min_dx_mm: f64,
        max_dx_mm: f64,
        min_dy_mm: f64,
        max_dy_mm: f64,
        z_min_mm: f64,
        chamfer_mm: f64,
    ) -> Self {
        let (x0, x1) = if min_dx_mm <= max_dx_mm {
            (min_dx_mm, max_dx_mm)
        } else {
            (max_dx_mm, min_dx_mm)
        };
        let (y0, y1) = if min_dy_mm <= max_dy_mm {
            (min_dy_mm, max_dy_mm)
        } else {
            (max_dy_mm, min_dy_mm)
        };
        Self {
            min_dx_mm: if x0.is_finite() { x0 } else { 0.0 },
            max_dx_mm: if x1.is_finite() { x1 } else { 0.0 },
            min_dy_mm: if y0.is_finite() { y0 } else { 0.0 },
            max_dy_mm: if y1.is_finite() { y1 } else { 0.0 },
            z_min_mm: if z_min_mm.is_finite() {
                z_min_mm.max(0.0)
            } else {
                0.0
            },
            chamfer_mm: if chamfer_mm.is_finite() {
                chamfer_mm.max(0.0)
            } else {
                0.0
            },
        }
    }

    /// Expand the zone outward in XY by `pad_xy_mm` (clamped at 0).
    #[must_use]
    pub fn padded(&self, pad_xy_mm: f64) -> Self {
        let pad = if pad_xy_mm.is_finite() {
            pad_xy_mm.max(0.0)
        } else {
            0.0
        };
        Self {
            min_dx_mm: self.min_dx_mm - pad,
            max_dx_mm: self.max_dx_mm + pad,
            min_dy_mm: self.min_dy_mm - pad,
            max_dy_mm: self.max_dy_mm + pad,
            z_min_mm: self.z_min_mm,
            chamfer_mm: self.chamfer_mm,
        }
    }

    /// Minimum vertical clearance above nozzle tip at `(dx_mm, dy_mm)`, or `None` if outside.
    pub fn min_dz_at(&self, dx_mm: f64, dy_mm: f64) -> Option<f64> {
        if !dx_mm.is_finite() || !dy_mm.is_finite() {
            return Some(0.0);
        }
        if dx_mm < self.min_dx_mm
            || dx_mm > self.max_dx_mm
            || dy_mm < self.min_dy_mm
            || dy_mm > self.max_dy_mm
        {
            return None;
        }
        if self.chamfer_mm <= 0.0 {
            return Some(self.z_min_mm.max(0.0));
        }
        let inward_d = (dx_mm - self.min_dx_mm)
            .min(self.max_dx_mm - dx_mm)
            .min(dy_mm - self.min_dy_mm)
            .min(self.max_dy_mm - dy_mm)
            .max(0.0);
        let bevel = (self.chamfer_mm - inward_d).max(0.0);
        Some((self.z_min_mm + bevel).max(0.0))
    }

    /// Minimum height of this zone inside an axis-aligned box `[bx0, bx1] x [by0, by1]`, if overlapping.
    pub fn min_dz_over_box(&self, bx0: f64, bx1: f64, by0: f64, by1: f64) -> Option<f64> {
        if !bx0.is_finite() || !bx1.is_finite() || !by0.is_finite() || !by1.is_finite() {
            return Some(0.0);
        }
        let ox0 = bx0.max(self.min_dx_mm);
        let ox1 = bx1.min(self.max_dx_mm);
        let oy0 = by0.max(self.min_dy_mm);
        let oy1 = by1.min(self.max_dy_mm);
        if ox0 > ox1 || oy0 > oy1 {
            return None;
        }
        if self.chamfer_mm <= 0.0 {
            return Some(self.z_min_mm.max(0.0));
        }
        let px = (0.5 * (self.min_dx_mm + self.max_dx_mm)).clamp(ox0, ox1);
        let py = (0.5 * (self.min_dy_mm + self.max_dy_mm)).clamp(oy0, oy1);
        self.min_dz_at(px, py)
    }

    /// Maximum radial distance from `(0, 0)` to any corner of this zone.
    pub fn max_corner_radius_mm(&self) -> f64 {
        let rx = self.min_dx_mm.abs().max(self.max_dx_mm.abs());
        let ry = self.min_dy_mm.abs().max(self.max_dy_mm.abs());
        rx.hypot(ry)
    }
}

/// 2.5D toolhead lower-bound height envelope `H(dx, dy)` relative to the nozzle tip `(0, 0, 0)`.
///
/// Supports both legacy isotropic two-slope cones ([`ToolheadEnvelope::from_cone`]) and
/// anisotropic multi-zone toolheads such as [`ToolheadEnvelope::prusa_core_one_nextruder`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct ToolheadEnvelope {
    tip_radius_mm: f64,
    cone_deg: f64,
    tip_clearance_mm: f64,
    shroud_deg: Option<f64>,
    gantry_z_mm: f64,
    zones: Vec<ToolheadZone>,
}

impl ToolheadEnvelope {
    /// Construct LayerCraft's legacy isotropic two-slope clearance cone.
    ///
    /// Below `tip_clearance_mm`, the cone widens at `clearance_deg.clamp(0.5, 89.5)` from horizontal;
    /// above `tip_clearance_mm`, it widens at `(0.5 * theta_tip).clamp(0.5, 89.5)`.
    pub fn from_cone(clearance_deg: f64, tip_clearance_mm: f64) -> Self {
        let theta_tip = if clearance_deg.is_finite() {
            clearance_deg.clamp(0.5, 89.5)
        } else {
            20.0
        };
        let theta_shroud = (0.5 * theta_tip).clamp(0.5, 89.5);
        let tip_mm = if tip_clearance_mm.is_finite() {
            tip_clearance_mm.max(0.0)
        } else {
            0.0
        };
        Self {
            tip_radius_mm: 0.0,
            cone_deg: theta_tip,
            tip_clearance_mm: tip_mm,
            shroud_deg: Some(theta_shroud),
            gantry_z_mm: f64::INFINITY,
            zones: Vec::new(),
        }
    }

    /// Construct a 2.5D toolhead envelope from a nozzle tip cone, gantry ceiling, and obstruction zones.
    pub fn new(
        tip_radius_mm: f64,
        cone_deg: f64,
        tip_clearance_mm: f64,
        gantry_z_mm: f64,
        zones: Vec<ToolheadZone>,
    ) -> Self {
        let tip_r = if tip_radius_mm.is_finite() {
            tip_radius_mm.max(0.0)
        } else {
            0.0
        };
        let theta = if cone_deg.is_finite() {
            cone_deg.clamp(0.5, 89.5)
        } else {
            20.0
        };
        let tip_clear = if tip_clearance_mm.is_finite() {
            tip_clearance_mm.max(0.0)
        } else {
            0.0
        };
        let gantry_z = if gantry_z_mm.is_nan() {
            0.0
        } else {
            gantry_z_mm.max(0.0)
        };
        let clean_zones = zones
            .into_iter()
            .map(|z| {
                ToolheadZone::new(
                    z.min_dx_mm,
                    z.max_dx_mm,
                    z.min_dy_mm,
                    z.max_dy_mm,
                    z.z_min_mm,
                    z.chamfer_mm,
                )
            })
            .collect();
        Self {
            tip_radius_mm: tip_r,
            cone_deg: theta,
            tip_clearance_mm: tip_clear,
            shroud_deg: None,
            gantry_z_mm: gantry_z,
            zones: clean_zones,
        }
    }

    /// Calibrated 2.5D toolhead clearance envelope for the Prusa CORE One+ Nextruder.
    ///
    /// Measurements are relative to the nozzle tip `(0, 0, 0)` with `-Y` = open front corridor
    /// and `+Y` = rear U-duct / fan plenum / X-carriage.
    pub fn prusa_core_one_nextruder() -> Self {
        let zones = vec![
            // Brass hex nozzle flange (`[-3.0, +3.0] x [-3.0, +3.0]`, dz = 1.4 mm).
            ToolheadZone::new(-3.0, 3.0, -3.0, 3.0, 1.4, 0.0),
            // Asymmetric silicone heater sock (`1.2 mm` 45° chamfer along outer rim).
            ToolheadZone::new(-8.7, 6.6, -10.3, 5.4, 2.0, 1.2),
            // Left (-X) cooling fan horn (`0.5 mm` 45° bevel).
            ToolheadZone::new(-18.5, -12.5, -8.0, 6.0, 1.5, 0.5),
            // Left (-X) duct neck bridging sock to left horn.
            ToolheadZone::new(-12.5, -8.7, -4.0, 5.5, 4.0, 0.0),
            // Right (+X) cooling fan horn (`0.5 mm` 45° bevel).
            ToolheadZone::new(12.0, 22.0, -8.0, 6.0, 1.5, 0.5),
            // Right (+X) duct neck bridging sock to right horn.
            ToolheadZone::new(6.6, 12.0, -4.0, 5.5, 3.8, 0.0),
            // Rear (+Y) U-duct connecting both shroud horns behind sock.
            ToolheadZone::new(-18.5, 22.0, 2.5, 12.0, 3.8, 0.0),
            // Rear (+Y) fan plenum extending behind the U-duct before rising to carriage height.
            ToolheadZone::new(-18.5, 22.0, 5.4, 16.5, 4.5, 0.0),
            // Rear (+Y) X-carriage body.
            ToolheadZone::new(-25.0, 25.0, 16.5, 45.0, 16.5, 0.0),
        ];
        Self::new(0.5, 57.0, 1.4, 16.5, zones)
    }

    /// Flat tip radius (mm) around the nozzle orifice where `min_dz = 0`.
    #[inline]
    pub fn tip_radius_mm(&self) -> f64 {
        self.tip_radius_mm
    }

    /// Primary nozzle tip cone angle from horizontal (degrees).
    #[inline]
    pub fn cone_deg(&self) -> f64 {
        self.cone_deg
    }

    /// Height (mm) at which the primary tip cone terminates or transitions to the shroud slope.
    #[inline]
    pub fn tip_clearance_mm(&self) -> f64 {
        self.tip_clearance_mm
    }

    /// Optional secondary shroud cone angle (degrees) for isotropic two-slope cones.
    #[inline]
    pub fn shroud_deg(&self) -> Option<f64> {
        self.shroud_deg
    }

    /// Global gantry/carriage ceiling clearance above the nozzle tip (mm).
    #[inline]
    pub fn gantry_z_mm(&self) -> f64 {
        self.gantry_z_mm
    }

    /// Rectangular obstruction zones relative to the nozzle tip.
    #[inline]
    pub fn zones(&self) -> &[ToolheadZone] {
        &self.zones
    }

    /// Returns `true` when this envelope has no directional obstruction zones.
    #[inline]
    pub fn is_isotropic_cone(&self) -> bool {
        self.zones.is_empty()
    }

    /// Lowest zone overhang height (mm) above the nozzle tip, or `None` for zone-free cones.
    pub fn min_overhang_z_mm(&self) -> Option<f64> {
        self.zones
            .iter()
            .map(|z| z.z_min_mm)
            .filter(|z| z.is_finite())
            .reduce(f64::min)
    }

    /// Return a copy of this envelope with a different flat orifice tip radius (mm),
    /// preserving cone angle, tip clearance height, shroud slope, gantry ceiling, and zones.
    #[must_use]
    pub fn with_tip_radius(&self, tip_radius_mm: f64) -> Self {
        let tip_r = if tip_radius_mm.is_finite() {
            tip_radius_mm.max(0.0)
        } else {
            0.0
        };
        Self {
            tip_radius_mm: tip_r,
            cone_deg: self.cone_deg,
            tip_clearance_mm: self.tip_clearance_mm,
            shroud_deg: self.shroud_deg,
            gantry_z_mm: self.gantry_z_mm,
            zones: self.zones.clone(),
        }
    }

    /// Expand the envelope footprint outward in XY by `pad_xy_mm`.
    #[must_use]
    pub fn padded(&self, pad_xy_mm: f64) -> Self {
        let pad = if pad_xy_mm.is_finite() {
            pad_xy_mm.max(0.0)
        } else {
            0.0
        };
        if pad <= 0.0 {
            return self.clone();
        }
        Self {
            tip_radius_mm: self.tip_radius_mm + pad,
            cone_deg: self.cone_deg,
            tip_clearance_mm: self.tip_clearance_mm,
            shroud_deg: self.shroud_deg,
            gantry_z_mm: self.gantry_z_mm,
            zones: self.zones.iter().map(|z| z.padded(pad)).collect(),
        }
    }

    /// Minimum vertical clearance above nozzle tip (mm) at relative offset `(dx_mm, dy_mm)`.
    pub fn min_dz_at(&self, dx_mm: f64, dy_mm: f64) -> f64 {
        if !dx_mm.is_finite() || !dy_mm.is_finite() {
            return 0.0;
        }
        let r = dx_mm.hypot(dy_mm);
        let r_eff = (r - self.tip_radius_mm).max(0.0);

        let mut min_z = if let Some(shroud_deg) = self.shroud_deg {
            let tan_tip = self.cone_deg.to_radians().tan();
            let tan_shroud = shroud_deg.to_radians().tan();
            let r_knee = self.tip_clearance_mm / tan_tip;
            if r_eff <= r_knee {
                r_eff * tan_tip
            } else {
                self.tip_clearance_mm + (r_eff - r_knee) * tan_shroud
            }
        } else {
            let dz_cone = r_eff * self.cone_deg.to_radians().tan();
            if self.zones.is_empty() || dz_cone <= self.tip_clearance_mm {
                dz_cone
            } else {
                self.gantry_z_mm
            }
        };

        min_z = min_z.min(self.gantry_z_mm);

        for zone in &self.zones {
            if let Some(z) = zone.min_dz_at(dx_mm, dy_mm) {
                min_z = min_z.min(z);
            }
        }

        min_z.max(0.0)
    }

    /// Minimum vertical clearance over an axis-aligned relative box `[bx0, bx1] x [by0, by1]`.
    pub fn min_dz_over_box(&self, bx0: f64, bx1: f64, by0: f64, by1: f64) -> f64 {
        if !bx0.is_finite() || !bx1.is_finite() || !by0.is_finite() || !by1.is_finite() {
            return 0.0;
        }
        let (x0, x1) = if bx0 <= bx1 { (bx0, bx1) } else { (bx1, bx0) };
        let (y0, y1) = if by0 <= by1 { (by0, by1) } else { (by1, by0) };
        let closest_dx = 0.0_f64.clamp(x0, x1);
        let closest_dy = 0.0_f64.clamp(y0, y1);
        let r = closest_dx.hypot(closest_dy);
        let r_eff = (r - self.tip_radius_mm).max(0.0);

        let mut min_z = if let Some(shroud_deg) = self.shroud_deg {
            let tan_tip = self.cone_deg.to_radians().tan();
            let tan_shroud = shroud_deg.to_radians().tan();
            let r_knee = self.tip_clearance_mm / tan_tip;
            if r_eff <= r_knee {
                r_eff * tan_tip
            } else {
                self.tip_clearance_mm + (r_eff - r_knee) * tan_shroud
            }
        } else {
            let dz_cone = r_eff * self.cone_deg.to_radians().tan();
            if self.zones.is_empty() || dz_cone <= self.tip_clearance_mm {
                dz_cone
            } else {
                self.gantry_z_mm
            }
        };

        min_z = min_z.min(self.gantry_z_mm);

        for zone in &self.zones {
            if let Some(z) = zone.min_dz_over_box(x0, x1, y0, y1) {
                min_z = min_z.min(z);
            }
        }

        min_z.max(0.0)
    }

    /// Maximum XY radial reach (mm) from the nozzle tip where any cone/zone sits at `dz <= max_dz_mm`.
    pub fn max_xy_reach_mm(&self, max_dz_mm: f64) -> f64 {
        if !max_dz_mm.is_finite() || max_dz_mm <= 0.0 {
            return 0.0;
        }
        let tan_tip = self.cone_deg.to_radians().tan();
        let r_cone = if let Some(shroud_deg) = self.shroud_deg {
            let tan_shroud = shroud_deg.to_radians().tan();
            if max_dz_mm <= self.tip_clearance_mm {
                max_dz_mm / tan_tip
            } else {
                self.tip_clearance_mm / tan_tip + (max_dz_mm - self.tip_clearance_mm) / tan_shroud
            }
        } else if self.zones.is_empty() {
            max_dz_mm.min(self.gantry_z_mm) / tan_tip
        } else {
            max_dz_mm.min(self.tip_clearance_mm) / tan_tip
        };

        let mut max_r = self.tip_radius_mm + r_cone;
        for zone in &self.zones {
            if zone.z_min_mm <= max_dz_mm {
                max_r = max_r.max(zone.max_corner_radius_mm());
            }
        }
        max_r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn legacy_cone_radius_at_dz(dz: f64, clearance_deg: f64, tip_clearance_mm: f64) -> f64 {
        if dz <= 0.0 {
            return 0.0;
        }
        let clamped_deg = clearance_deg.clamp(0.5, 89.5);
        let tip_clear = tip_clearance_mm.max(0.0);
        let tan_tip = clamped_deg.to_radians().tan();
        let tan_shroud = (clamped_deg * 0.5).clamp(0.5, 89.5).to_radians().tan();
        if dz <= tip_clear {
            dz / tan_tip
        } else {
            tip_clear / tan_tip + (dz - tip_clear) / tan_shroud
        }
    }

    #[test]
    fn from_cone_matches_legacy_two_slope_cone_and_inverse_reach() {
        let env = ToolheadEnvelope::from_cone(20.0, 2.5);
        assert!(env.is_isotropic_cone());
        assert_eq!(env.min_overhang_z_mm(), None);

        for dz in [0.1, 1.0, 2.5, 4.0, 10.0, 20.0] {
            let expected_r = legacy_cone_radius_at_dz(dz, 20.0, 2.5);
            let actual_r = env.max_xy_reach_mm(dz);
            assert!(
                (actual_r - expected_r).abs() < 1e-9,
                "dz={dz}: actual_r={actual_r} expected={expected_r}"
            );
            let back_dz = env.min_dz_at(actual_r, 0.0);
            assert!(
                (back_dz - dz).abs() < 1e-9,
                "dz={dz}: back_dz={back_dz} at r={actual_r}"
            );
            let diag_dz = env.min_dz_at(actual_r * 0.6, actual_r * 0.8);
            assert!((diag_dz - dz).abs() < 1e-9);
        }

        let padded = env.padded(0.35);
        assert!(padded.is_isotropic_cone());
        assert!((padded.max_xy_reach_mm(2.5) - (env.max_xy_reach_mm(2.5) + 0.35)).abs() < 1e-9);
        assert!((padded.min_dz_at(0.35, 0.0) - 0.0).abs() < 1e-9);
        assert!((padded.min_dz_at(env.max_xy_reach_mm(4.0) + 0.35, 0.0) - 4.0).abs() < 1e-9);
    }

    #[test]
    fn core_one_nextruder_profile_zones_chamfers_and_10mm_standoffs() {
        let env = ToolheadEnvelope::prusa_core_one_nextruder();
        assert!(!env.is_isotropic_cone());
        assert_eq!(env.min_overhang_z_mm(), Some(1.4));

        // Nozzle tip flat & brass cone.
        assert!((env.min_dz_at(0.0, 0.0) - 0.0).abs() < 1e-9);
        assert!((env.min_dz_at(0.5, 0.0) - 0.0).abs() < 1e-9);
        assert!(env.min_dz_at(1.0, 0.0) > 0.7 && env.min_dz_at(1.0, 0.0) < 0.8);
        assert!((env.min_dz_at(2.0, 0.0) - 1.4).abs() < 1e-9);

        // Silicone sock flat bottom vs 45-degree chamfered outer rim.
        assert!((env.min_dz_at(0.0, -5.0) - 2.0).abs() < 1e-9);
        assert!((env.min_dz_at(0.0, -9.1) - 2.0).abs() < 1e-9);
        assert!((env.min_dz_at(0.0, -9.7) - 2.6).abs() < 1e-9);
        assert!((env.min_dz_at(0.0, -10.3) - 3.2).abs() < 1e-9);

        // Fan horns and duct necks.
        assert!((env.min_dz_at(-15.5, 0.0) - 1.5).abs() < 1e-9);
        assert!((env.min_dz_at(-10.5, 0.0) - 4.0).abs() < 1e-9);
        assert!((env.min_dz_at(17.0, 0.0) - 1.5).abs() < 1e-9);
        assert!((env.min_dz_at(9.0, 0.0) - 3.8).abs() < 1e-9);

        // Rear U-duct, fan plenum, and X-carriage.
        assert!((env.min_dz_at(0.0, 8.0) - 3.8).abs() < 1e-9);
        assert!((env.min_dz_at(0.0, 14.0) - 4.5).abs() < 1e-9);
        assert!((env.min_dz_at(0.0, 20.0) - 16.5).abs() < 1e-9);

        // Open -Y front corridor clear up to gantry_z_mm = 16.5.
        assert!((env.min_dz_at(0.0, -10.5) - 16.5).abs() < 1e-9);
        assert!((env.min_dz_at(8.0, -8.5) - 16.5).abs() < 1e-9);

        // Audited 10 mm wall standoff distances in all 4 quadrants.
        let min_standoff = |dx_dir: f64, dy_dir: f64| -> f64 {
            let mut d = 0.0;
            while d <= 40.0 {
                if env.min_dz_at(dx_dir * d, dy_dir * d) >= 10.0 {
                    return d;
                }
                d += 0.1;
            }
            f64::INFINITY
        };
        let front_neg_y = min_standoff(0.0, -1.0);
        let rear_pos_y = min_standoff(0.0, 1.0);
        let left_neg_x = min_standoff(-1.0, 0.0);
        let right_pos_x = min_standoff(1.0, 0.0);
        assert!(
            (10.3..=10.6).contains(&front_neg_y),
            "front -Y standoff={front_neg_y}"
        );
        assert!(
            (16.5..=16.7).contains(&rear_pos_y),
            "rear +Y standoff={rear_pos_y}"
        );
        assert!(
            (18.5..=18.7).contains(&left_neg_x),
            "left -X standoff={left_neg_x}"
        );
        assert!(
            (22.0..=22.2).contains(&right_pos_x),
            "right +X standoff={right_pos_x}"
        );
    }

    #[test]
    fn hostile_inputs_never_panic() {
        let env = ToolheadEnvelope::from_cone(f64::NAN, f64::NEG_INFINITY);
        assert!((env.min_dz_at(f64::NAN, 0.0) - 0.0).abs() < 1e-9);
        assert!((env.min_dz_at(0.0, f64::INFINITY) - 0.0).abs() < 1e-9);
        assert!((env.max_xy_reach_mm(f64::NAN) - 0.0).abs() < 1e-9);
        assert!((env.max_xy_reach_mm(-5.0) - 0.0).abs() < 1e-9);

        let custom = ToolheadEnvelope::new(
            -1.0,
            200.0,
            f64::NAN,
            f64::NAN,
            vec![ToolheadZone::new(5.0, -5.0, 2.0, -2.0, -3.0, -1.0)],
        );
        assert!(custom.min_dz_at(0.0, 0.0).is_finite());
        assert_eq!(custom.padded(-2.0), custom);
    }
}
