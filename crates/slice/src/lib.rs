//! Deterministic FDM slicing pipeline: slice -> perimeters -> skins -> infill -> adhesion.

mod arachne;
pub mod dfm;
mod modifiers;
mod non_planar;
mod spatial;
mod tree_support;

pub use dfm::*;
pub use modifiers::ModifierVolume;
use spatial::MaskClipIndex;

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, SQRT_2, TAU};

use layercraft_clip::{
    ClipError, JoinType, clip_polylines, difference, intersection, offset, simplify, union,
};
use layercraft_config::{
    BrimType, DraftShieldMode, InfillPattern, IroningType, ModifierOverrides, PrintConfig,
    PrintSequence, SupportStyle, SurfacePattern, WallGenerator, WallOrder,
};
use layercraft_geom::{
    Aabb2, ExPolygon, GeomError, Point2, Polygon, TriangleMesh, convex_hull_2d, mm_to_nm,
};
use layercraft_mesh::{
    ExplicitHeightRange, MeshError, RawSliceLayer, VariableScheduleParams, build_layer_schedule,
    build_variable_layer_schedule, prepare_for_plate, slice_mesh, slice_mesh_with_schedule,
};
use modifiers::{EffectiveLayerParams, partition_regions, slice_modifier_volumes};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors produced by the slicing pipeline.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SliceError {
    #[error(transparent)]
    Geom(#[from] GeomError),
    #[error(transparent)]
    Clip(#[from] ClipError),
    #[error(transparent)]
    Mesh(#[from] MeshError),
    #[error("configuration error: {0}")]
    Config(#[from] layercraft_config::ConfigError),
    #[error(
        "sequential print clearance violation between `{object_a}` and `{object_b}` ({clearance_mm:.1} mm < required {required_mm:.1} mm)"
    )]
    SequentialClearanceViolation {
        object_a: String,
        object_b: String,
        clearance_mm: f64,
        required_mm: f64,
    },
    #[error(
        "sequential print height violation on `{object}` ({height_mm:.1} mm > gantry clearance {max_clearance_height_mm:.1} mm)"
    )]
    SequentialHeightViolation {
        object: String,
        height_mm: f64,
        max_clearance_height_mm: f64,
    },
    #[error("slicing cancelled")]
    Cancelled,
}

/// Cooperative cancellation flag and per-layer progress counters shared with slicing workers.
#[derive(Default)]
pub struct SliceProgress {
    completed_layers: std::sync::atomic::AtomicUsize,
    total_layers: std::sync::atomic::AtomicUsize,
    cancelled: std::sync::atomic::AtomicBool,
    on_update: Option<Box<dyn Fn(usize, usize) + Send + Sync>>,
}

impl std::fmt::Debug for SliceProgress {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SliceProgress")
            .field(
                "completed_layers",
                &self
                    .completed_layers
                    .load(std::sync::atomic::Ordering::Relaxed),
            )
            .field(
                "total_layers",
                &self.total_layers.load(std::sync::atomic::Ordering::Relaxed),
            )
            .field(
                "cancelled",
                &self.cancelled.load(std::sync::atomic::Ordering::Relaxed),
            )
            .field("has_callback", &self.on_update.is_some())
            .finish()
    }
}

impl SliceProgress {
    /// Construct a fresh zeroed progress/cancellation handle.
    pub fn new() -> Self {
        Self::default()
    }

    /// Construct a progress handle that invokes `on_update(completed_layers, total_layers)` whenever counters change.
    pub fn with_callback<F>(on_update: F) -> Self
    where
        F: Fn(usize, usize) + Send + Sync + 'static,
    {
        Self {
            completed_layers: std::sync::atomic::AtomicUsize::new(0),
            total_layers: std::sync::atomic::AtomicUsize::new(0),
            cancelled: std::sync::atomic::AtomicBool::new(false),
            on_update: Some(Box::new(on_update)),
        }
    }

    fn notify(&self) {
        if let Some(cb) = &self.on_update {
            let (done, total) = self.snapshot();
            cb(done, total);
        }
    }

    /// Request cooperative cancellation at the next layer or stage boundary.
    pub fn cancel(&self) {
        self.cancelled
            .store(true, std::sync::atomic::Ordering::Relaxed);
    }

    /// Return `true` if cancellation has been requested.
    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Set the total expected layer work count.
    pub fn set_total_layers(&self, total: usize) {
        self.total_layers
            .store(total, std::sync::atomic::Ordering::Relaxed);
        self.notify();
    }

    /// Increment the total expected layer work count.
    pub fn add_total_layers(&self, delta: usize) {
        self.total_layers
            .fetch_add(delta, std::sync::atomic::Ordering::Relaxed);
        self.notify();
    }

    /// Increment completed layer count by 1.
    pub fn inc_completed_layers(&self) {
        self.completed_layers
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        self.notify();
    }

    /// Increment completed layer count by `delta`.
    pub fn add_completed_layers(&self, delta: usize) {
        if delta > 0 {
            self.completed_layers
                .fetch_add(delta, std::sync::atomic::Ordering::Relaxed);
            self.notify();
        }
    }

    /// Read `(completed_layers, total_layers)`.
    pub fn snapshot(&self) -> (usize, usize) {
        (
            self.completed_layers
                .load(std::sync::atomic::Ordering::Relaxed),
            self.total_layers.load(std::sync::atomic::Ordering::Relaxed),
        )
    }
}

/// Classification of an extruded toolpath segment.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, JsonSchema,
)]
pub enum ExtrusionRole {
    OuterWall,
    InnerWall,
    OverhangWall,
    GapFill,
    BottomSurface,
    TopSurface,
    Ironing,
    InternalSolidInfill,
    Bridge,
    InternalBridge,
    SparseInfill,
    Support,
    SupportInterface,
    Skirt,
    Brim,
    Raft,
}

impl ExtrusionRole {
    /// Human-readable feature tag matching standard slicer G-code `;TYPE:` conventions.
    pub fn label(self) -> &'static str {
        match self {
            Self::OuterWall => "Outer wall",
            Self::InnerWall => "Inner wall",
            Self::OverhangWall => "Overhang wall",
            Self::GapFill => "Gap fill",
            Self::BottomSurface => "Bottom surface",
            Self::TopSurface => "Top surface",
            Self::Ironing => "Ironing",
            Self::InternalSolidInfill => "Internal solid infill",
            Self::Bridge => "Bridge",
            Self::InternalBridge => "Internal Bridge",
            Self::SparseInfill => "Sparse infill",
            Self::Support => "Support",
            Self::SupportInterface => "Support interface",
            Self::Skirt => "Skirt",
            Self::Brim => "Brim",
            Self::Raft => "Raft",
        }
    }
}

fn default_flow_ratio() -> f64 {
    1.0
}

/// A 2D toolpath polyline at a single layer height.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct ExtrusionPath {
    pub role: ExtrusionRole,
    pub width_mm: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub point_widths_mm: Vec<f64>,
    pub height_mm: f64,
    pub speed_mm_s: f64,
    #[serde(default = "default_flow_ratio")]
    pub flow_ratio: f64,
    pub points: Vec<Point2>,
    pub closed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fan_percent: Option<u8>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub point_z_mm: Vec<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub point_heights_mm: Vec<f64>,
    /// Optional per-path top-Z override (mm) when printing fractional Z support contact layers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_top_mm_override: Option<f64>,
}

impl ExtrusionPath {
    /// True if per-vertex extrusion widths are populated and aligned with [`Self::points`].
    #[inline]
    pub fn has_variable_width(&self) -> bool {
        !self.point_widths_mm.is_empty() && self.point_widths_mm.len() == self.points.len()
    }

    /// Extrusion width (mm) at vertex `idx` (falls back to nominal [`Self::width_mm`]).
    #[inline]
    pub fn vertex_width_mm(&self, idx: usize) -> f64 {
        if self.has_variable_width() {
            self.point_widths_mm
                .get(idx)
                .copied()
                .unwrap_or(self.width_mm)
        } else {
            self.width_mm
        }
    }

    /// Mean extrusion width (mm) across segment `seg_idx -> next`.
    #[inline]
    pub fn segment_width_mm(&self, seg_idx: usize) -> f64 {
        let n = self.points.len();
        if n == 0 || !self.has_variable_width() {
            return self.width_mm;
        }
        let w0 = self.vertex_width_mm(seg_idx);
        let next_idx = if self.closed {
            (seg_idx + 1) % n
        } else {
            (seg_idx + 1).min(n - 1)
        };
        let w1 = self.vertex_width_mm(next_idx);
        0.5 * (w0 + w1)
    }

    /// Minimum vertex width along this path (mm).
    pub fn min_width_mm(&self) -> f64 {
        if self.has_variable_width() {
            self.point_widths_mm
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min)
        } else {
            self.width_mm
        }
    }

    /// Maximum vertex width along this path (mm).
    pub fn max_width_mm(&self) -> f64 {
        if self.has_variable_width() {
            self.point_widths_mm.iter().copied().fold(0.0, f64::max)
        } else {
            self.width_mm
        }
    }

    /// True if per-vertex non-planar Z coordinates are populated and aligned with [`Self::points`].
    #[inline]
    pub fn has_non_planar_z(&self) -> bool {
        !self.point_z_mm.is_empty() && self.point_z_mm.len() == self.points.len()
    }

    /// Effective top Z coordinate (mm) for planar or fractional-Z override paths.
    #[inline]
    pub fn effective_z_top_mm(&self, layer_z_mm: f64) -> f64 {
        self.z_top_mm_override.unwrap_or(layer_z_mm)
    }

    /// Z coordinate (mm) at vertex `idx`, falling back to [`Self::effective_z_top_mm`].
    #[inline]
    pub fn vertex_z_mm(&self, idx: usize, layer_z_mm: f64) -> f64 {
        let base_z = self.effective_z_top_mm(layer_z_mm);
        if self.has_non_planar_z() {
            self.point_z_mm.get(idx).copied().unwrap_or(base_z)
        } else {
            base_z
        }
    }

    /// Local layer height (mm) at vertex `idx`, falling back to nominal [`Self::height_mm`].
    #[inline]
    pub fn vertex_height_mm(&self, idx: usize) -> f64 {
        if !self.point_heights_mm.is_empty() && self.point_heights_mm.len() == self.points.len() {
            self.point_heights_mm
                .get(idx)
                .copied()
                .unwrap_or(self.height_mm)
        } else {
            self.height_mm
        }
    }

    /// Mean extrusion layer height (mm) across segment `(i, j)`.
    #[inline]
    pub fn segment_height_mm(&self, i: usize, j: usize) -> f64 {
        if !self.point_heights_mm.is_empty() && self.point_heights_mm.len() == self.points.len() {
            0.5 * (self.vertex_height_mm(i) + self.vertex_height_mm(j))
        } else {
            self.height_mm
        }
    }
}

/// Metadata describing one logical print object for Cancel-Object (`EXCLUDE_OBJECT` / `M486`) output.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct SlicedObjectInfo {
    pub id: u64,
    pub name: String,
    pub gcode_id: String,
    pub center_xy_mm: [f64; 2],
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub polygon_xy_mm: Vec<[f64; 2]>,
    pub max_z_mm: f64,
}

/// Prepared world-space plate object passed to [`slice_plate_objects`].
#[derive(Debug, Clone, Copy)]
pub struct PlateSliceObject<'a> {
    pub id: u64,
    pub name: &'a str,
    pub prepared_mesh: &'a TriangleMesh,
    pub overrides: &'a ModifierOverrides,
}

/// One sliced layer with cross-section regions and generated extrusion paths.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct SlicedLayer {
    pub index: usize,
    pub z_top_mm: f64,
    pub height_mm: f64,
    pub slice_regions: Vec<ExPolygon>,
    pub paths: Vec<ExtrusionPath>,
    #[serde(default)]
    pub fan_percent: u8,
    #[serde(default)]
    pub estimated_time_s: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object_id: Option<u64>,
}

/// Output of slicing a single plate.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize, JsonSchema)]
pub struct SlicedPlate {
    pub layers: Vec<SlicedLayer>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub objects: Vec<SlicedObjectInfo>,
    #[serde(default)]
    pub print_sequence: PrintSequence,
}

/// Stadium cross-sectional area (`mm^2`) of an extrusion bead of width `w` and height `h`.
#[inline]
pub fn bead_area_mm2(width_mm: f64, height_mm: f64) -> f64 {
    if width_mm >= height_mm {
        (width_mm - height_mm) * height_mm + PI * (0.5 * height_mm) * (0.5 * height_mm)
    } else {
        PI * (0.5 * width_mm) * (0.5 * width_mm)
    }
}

/// Stadium cross-section line spacing between adjacent beads of width `w` and height `h`.
#[inline]
pub fn stadium_spacing_mm(width_mm: f64, height_mm: f64) -> f64 {
    let overlap = height_mm * (1.0 - FRAC_PI_4);
    (width_mm - overlap).max(0.05 * width_mm)
}

/// Run the full slicing pipeline for a single mesh, centering and grounding it on the configured bed.
pub fn slice_single_mesh(
    mesh: &TriangleMesh,
    config: &PrintConfig,
) -> Result<SlicedPlate, SliceError> {
    slice_single_mesh_with_modifiers(mesh, config, &[])
}

/// Run the full slicing pipeline for a single mesh with modifier volumes and/or support masks.
pub fn slice_single_mesh_with_modifiers(
    mesh: &TriangleMesh,
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
) -> Result<SlicedPlate, SliceError> {
    config.validate()?;
    let prepared = prepare_for_plate(
        mesh,
        config.machine.bed_width_mm,
        config.machine.bed_depth_mm,
    )?;
    slice_prepared_mesh_with_modifiers(&prepared, config, modifiers)
}

/// Run the full slicing pipeline on an already positioned/grounded plate mesh without re-centering.
pub fn slice_prepared_mesh(
    prepared: &TriangleMesh,
    config: &PrintConfig,
) -> Result<SlicedPlate, SliceError> {
    slice_prepared_mesh_with_modifiers(prepared, config, &[])
}

/// Run the full slicing pipeline on a prepared plate mesh with optional modifier volumes.
pub fn slice_prepared_mesh_with_modifiers(
    prepared: &TriangleMesh,
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
) -> Result<SlicedPlate, SliceError> {
    slice_prepared_mesh_with_progress(prepared, config, modifiers, None)
}

/// Run the full slicing pipeline on a prepared plate mesh with cooperative progress & cancellation.
pub fn slice_prepared_mesh_with_progress(
    prepared: &TriangleMesh,
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
    progress: Option<&SliceProgress>,
) -> Result<SlicedPlate, SliceError> {
    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    config.validate()?;
    for m in modifiers {
        m.overrides.validate()?;
    }

    let raw_layers = slice_mesh_with_config_schedule(prepared, config)?;
    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    if let Some(p) = progress {
        p.set_total_layers(raw_layers.len());
    }
    let mut layers =
        slice_raw_layers_internal(&raw_layers, config, modifiers, true, None, progress)?;
    let raft_z = config.process.raft_total_z_shift_mm();
    let conformal_bands = non_planar::apply_conformal_top_to_object_layers(
        prepared,
        &mut layers,
        config,
        None,
        raft_z,
        true,
    )?;
    non_planar::interleave_conformal_bands(&mut layers, conformal_bands, raft_z);
    Ok(SlicedPlate {
        layers,
        objects: Vec::new(),
        print_sequence: PrintSequence::ByLayer,
    })
}

fn slice_mesh_with_config_schedule(
    prepared: &TriangleMesh,
    config: &PrintConfig,
) -> Result<Vec<RawSliceLayer>, SliceError> {
    let al = &config.process.adaptive_layer_height;
    let explicit_ranges: Vec<ExplicitHeightRange> = config
        .process
        .height_ranges
        .iter()
        .filter_map(|hr| {
            hr.layer_height_mm.map(|h| ExplicitHeightRange {
                min_z_mm: hr.min_z_mm,
                max_z_mm: hr.max_z_mm,
                layer_height_mm: h,
            })
        })
        .collect();

    if al.enabled || !explicit_ranges.is_empty() {
        let nozzle_d = config.machine.nozzle_diameter_mm;
        let nom_h = config.process.layer_height_mm;
        let sched_params = VariableScheduleParams {
            first_layer_height_mm: config.process.first_layer_height_mm,
            nominal_layer_height_mm: nom_h,
            adaptive: al.enabled,
            min_layer_height_mm: al.effective_min_layer_height_mm(nozzle_d, nom_h),
            max_layer_height_mm: al.effective_max_layer_height_mm(nozzle_d, nom_h),
            quality: al.quality,
            smooth_radius_mm: al.smooth_radius_mm,
            max_step_ratio: al.max_step_ratio,
            explicit_ranges,
        };
        let schedule = build_variable_layer_schedule(prepared, &sched_params)?;
        Ok(slice_mesh_with_schedule(prepared, &schedule)?)
    } else {
        Ok(slice_mesh(
            prepared,
            config.process.first_layer_height_mm,
            config.process.layer_height_mm,
        )?)
    }
}

/// Merge multiple prepared plate meshes and slice them together while preserving their transforms.
pub fn slice_meshes(
    prepared_meshes: &[TriangleMesh],
    config: &PrintConfig,
) -> Result<SlicedPlate, SliceError> {
    slice_meshes_with_modifiers(prepared_meshes, config, &[])
}

/// Merge multiple prepared plate meshes and slice them together with optional modifier volumes.
pub fn slice_meshes_with_modifiers(
    prepared_meshes: &[TriangleMesh],
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
) -> Result<SlicedPlate, SliceError> {
    config.validate()?;
    let combined = TriangleMesh::merge(prepared_meshes)?;
    slice_prepared_mesh_with_modifiers(&combined, config, modifiers)
}

fn sanitize_gcode_object_id(id: u64, name: &str) -> String {
    let mut slug = String::new();
    let mut prev_underscore = false;
    for ch in name.trim().chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !prev_underscore && !slug.is_empty() {
            slug.push('_');
            prev_underscore = true;
        }
        if slug.len() >= 32 {
            break;
        }
    }
    while slug.ends_with('_') {
        slug.pop();
    }
    if slug.is_empty() {
        format!("obj_{id}")
    } else {
        format!("obj_{id}_{slug}")
    }
}

fn effective_object_config(base: &PrintConfig, overrides: &ModifierOverrides) -> PrintConfig {
    if overrides.is_empty() {
        return base.clone();
    }
    let mut params = EffectiveLayerParams::from_config(base);
    params.apply_overrides(overrides);
    params.to_layer_config(base)
}

fn build_sliced_object_info(obj: &PlateSliceObject<'_>) -> Result<SlicedObjectInfo, SliceError> {
    let bb = obj
        .prepared_mesh
        .aabb()
        .ok_or(SliceError::Geom(GeomError::EmptyMesh))?;
    let center_xy_mm = [0.5 * (bb.min.x + bb.max.x), 0.5 * (bb.min.y + bb.max.y)];
    let polygon_xy_mm = vec![
        [bb.min.x, bb.min.y],
        [bb.max.x, bb.min.y],
        [bb.max.x, bb.max.y],
        [bb.min.x, bb.max.y],
    ];
    Ok(SlicedObjectInfo {
        id: obj.id,
        name: obj.name.to_owned(),
        gcode_id: sanitize_gcode_object_id(obj.id, obj.name),
        center_xy_mm,
        polygon_xy_mm,
        max_z_mm: (bb.max.z - bb.min.z).max(0.0),
    })
}

fn validate_sequential_clearances(
    ordered: &[(&PlateSliceObject<'_>, layercraft_geom::Aabb3)],
    config: &PrintConfig,
) -> Result<(), SliceError> {
    if ordered.len() <= 1 {
        return Ok(());
    }
    let max_h = config.process.extruder_clearance_height_mm;
    let req_r = config.process.extruder_clearance_radius_mm;

    for (idx, (obj, bb)) in ordered.iter().enumerate() {
        let obj_cfg = effective_object_config(config, obj.overrides);
        let obj_h = (bb.max.z - bb.min.z).max(0.0) + obj_cfg.process.raft_total_z_shift_mm();
        if idx + 1 < ordered.len() && obj_h > max_h + 1e-4 {
            return Err(SliceError::SequentialHeightViolation {
                object: obj.name.to_owned(),
                height_mm: obj_h,
                max_clearance_height_mm: max_h,
            });
        }
        for (other, other_bb) in ordered.iter().skip(idx + 1) {
            let dx = (bb.min.x - other_bb.max.x)
                .max(other_bb.min.x - bb.max.x)
                .max(0.0);
            let dy = (bb.min.y - other_bb.max.y)
                .max(other_bb.min.y - bb.max.y)
                .max(0.0);
            let clearance = dx.hypot(dy);
            if clearance + 1e-4 < req_r {
                return Err(SliceError::SequentialClearanceViolation {
                    object_a: obj.name.to_owned(),
                    object_b: other.name.to_owned(),
                    clearance_mm: clearance,
                    required_mm: req_r,
                });
            }
        }
    }
    Ok(())
}

/// Slice a collection of distinct build-plate objects, preserving per-object IDs, overrides, and sequence mode.
pub fn slice_plate_objects(
    objects: &[PlateSliceObject<'_>],
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
) -> Result<SlicedPlate, SliceError> {
    slice_plate_objects_with_progress(objects, config, modifiers, None)
}

/// Slice a collection of distinct build-plate objects with cooperative layer progress and cancellation.
pub fn slice_plate_objects_with_progress(
    objects: &[PlateSliceObject<'_>],
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
    progress: Option<&SliceProgress>,
) -> Result<SlicedPlate, SliceError> {
    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    if objects.is_empty() {
        return Err(SliceError::Geom(GeomError::EmptyMesh));
    }
    config.validate()?;
    for m in modifiers {
        m.overrides.validate()?;
    }
    for obj in objects {
        obj.overrides.validate()?;
    }

    let mut obj_infos = Vec::with_capacity(objects.len());
    for obj in objects {
        obj_infos.push(build_sliced_object_info(obj)?);
    }

    match config.process.print_sequence {
        PrintSequence::ByObject => {
            let mut ranked: Vec<(&PlateSliceObject<'_>, layercraft_geom::Aabb3)> =
                Vec::with_capacity(objects.len());
            for obj in objects {
                let bb = obj
                    .prepared_mesh
                    .aabb()
                    .ok_or(SliceError::Geom(GeomError::EmptyMesh))?;
                ranked.push((obj, bb));
            }
            ranked.sort_by(|(a, a_bb), (b, b_bb)| {
                let az = a_bb.max.z - a_bb.min.z;
                let bz = b_bb.max.z - b_bb.min.z;
                az.total_cmp(&bz)
                    .then_with(|| a_bb.min.y.total_cmp(&b_bb.min.y))
                    .then_with(|| a_bb.min.x.total_cmp(&b_bb.min.x))
                    .then_with(|| a.id.cmp(&b.id))
            });
            validate_sequential_clearances(&ranked, config)?;

            let mut prepared_objs = Vec::with_capacity(ranked.len());
            let mut total_layers = 0_usize;
            for (obj, _) in ranked {
                if progress.is_some_and(SliceProgress::is_cancelled) {
                    return Err(SliceError::Cancelled);
                }
                let obj_cfg = effective_object_config(config, obj.overrides);
                let raw = slice_mesh_with_config_schedule(obj.prepared_mesh, &obj_cfg)?;
                total_layers = total_layers.saturating_add(raw.len());
                prepared_objs.push((obj, obj_cfg, raw));
            }
            if let Some(p) = progress {
                p.set_total_layers(total_layers);
            }

            let mut all_layers = Vec::with_capacity(total_layers);
            for (obj, obj_cfg, raw) in prepared_objs {
                if progress.is_some_and(SliceProgress::is_cancelled) {
                    return Err(SliceError::Cancelled);
                }
                let mut layers =
                    slice_raw_layers_internal(&raw, &obj_cfg, modifiers, true, None, progress)?;
                for layer in &mut layers {
                    layer.object_id = Some(obj.id);
                    for path in &mut layer.paths {
                        path.object_id = Some(obj.id);
                    }
                }
                let raft_z = obj_cfg.process.raft_total_z_shift_mm();
                let mut conformal_bands = non_planar::apply_conformal_top_to_object_layers(
                    obj.prepared_mesh,
                    &mut layers,
                    &obj_cfg,
                    Some(obj.id),
                    raft_z,
                    true,
                )?;
                for band in &mut conformal_bands {
                    for layer in &mut band.layers {
                        layer.object_id = Some(obj.id);
                        for path in &mut layer.paths {
                            path.object_id = Some(obj.id);
                        }
                    }
                }
                non_planar::interleave_conformal_bands(&mut layers, conformal_bands, raft_z);
                all_layers.extend(layers);
            }
            for (i, l) in all_layers.iter_mut().enumerate() {
                l.index = i;
            }
            Ok(SlicedPlate {
                layers: all_layers,
                objects: obj_infos,
                print_sequence: PrintSequence::ByObject,
            })
        }
        PrintSequence::ByLayer => {
            if objects.len() == 1
                && let Some(obj) = objects.first()
            {
                let obj_cfg = effective_object_config(config, obj.overrides);
                let mut plate = slice_prepared_mesh_with_progress(
                    obj.prepared_mesh,
                    &obj_cfg,
                    modifiers,
                    progress,
                )?;
                for layer in &mut plate.layers {
                    for path in &mut layer.paths {
                        if !matches!(
                            path.role,
                            ExtrusionRole::Skirt | ExtrusionRole::Brim | ExtrusionRole::Raft
                        ) {
                            path.object_id = Some(obj.id);
                        }
                    }
                }
                plate.objects = obj_infos;
                plate.print_sequence = PrintSequence::ByLayer;
                return Ok(plate);
            }

            let al = &config.process.adaptive_layer_height;
            let explicit_ranges: Vec<ExplicitHeightRange> = config
                .process
                .height_ranges
                .iter()
                .filter_map(|hr| {
                    hr.layer_height_mm.map(|h| ExplicitHeightRange {
                        min_z_mm: hr.min_z_mm,
                        max_z_mm: hr.max_z_mm,
                        layer_height_mm: h,
                    })
                })
                .collect();

            let max_z = obj_infos.iter().map(|o| o.max_z_mm).fold(0.0_f64, f64::max);
            let schedule = if al.enabled || !explicit_ranges.is_empty() {
                let merged_tris: Vec<layercraft_geom::Triangle> = objects
                    .iter()
                    .flat_map(|o| o.prepared_mesh.triangles.iter().copied())
                    .collect();
                let merged_mesh = TriangleMesh::new(merged_tris)?;
                let nozzle_d = config.machine.nozzle_diameter_mm;
                let nom_h = config.process.layer_height_mm;
                let sched_params = VariableScheduleParams {
                    first_layer_height_mm: config.process.first_layer_height_mm,
                    nominal_layer_height_mm: nom_h,
                    adaptive: al.enabled,
                    min_layer_height_mm: al.effective_min_layer_height_mm(nozzle_d, nom_h),
                    max_layer_height_mm: al.effective_max_layer_height_mm(nozzle_d, nom_h),
                    quality: al.quality,
                    smooth_radius_mm: al.smooth_radius_mm,
                    max_step_ratio: al.max_step_ratio,
                    explicit_ranges,
                };
                build_variable_layer_schedule(&merged_mesh, &sched_params)?
            } else {
                build_layer_schedule(
                    max_z,
                    config.process.first_layer_height_mm,
                    config.process.layer_height_mm,
                )?
            };

            let n_layers = schedule.len();
            let mut raw_per_obj = Vec::with_capacity(objects.len());
            let mut total_layers = 0_usize;
            for obj in objects {
                if progress.is_some_and(SliceProgress::is_cancelled) {
                    return Err(SliceError::Cancelled);
                }
                let obj_cfg = effective_object_config(config, obj.overrides);
                let mut raw = slice_mesh_with_schedule(obj.prepared_mesh, &schedule)?;
                while raw.last().is_some_and(|l| l.regions.is_empty()) {
                    raw.pop();
                }
                if raw.is_empty() {
                    continue;
                }
                total_layers = total_layers.saturating_add(raw.len());
                raw_per_obj.push((obj.id, obj_cfg, raw));
            }
            if let Some(p) = progress {
                p.set_total_layers(total_layers);
            }

            let mut per_obj_layers: Vec<(u64, Vec<SlicedLayer>)> =
                Vec::with_capacity(raw_per_obj.len());
            let mut conformal_per_obj: Vec<Vec<non_planar::ConformalBand>> = Vec::new();
            for (obj_idx, (obj_id, obj_cfg, raw)) in raw_per_obj.iter().enumerate() {
                if progress.is_some_and(SliceProgress::is_cancelled) {
                    return Err(SliceError::Cancelled);
                }
                let mut sliced_layers = slice_raw_layers_internal(
                    raw,
                    obj_cfg,
                    modifiers,
                    false,
                    Some(*obj_id),
                    progress,
                )?;
                if let Some(obj_entry) = objects.iter().find(|o| o.id == *obj_id) {
                    let sibling_layers: Vec<non_planar::SiblingLayerFootprint<'_>> = raw_per_obj
                        .iter()
                        .enumerate()
                        .filter(|(other_idx, _)| *other_idx != obj_idx)
                        .flat_map(|(_, (_, _, other_raw))| {
                            other_raw
                                .iter()
                                .map(|rl| non_planar::SiblingLayerFootprint {
                                    z_top_mm: rl.plane.z_top_mm,
                                    regions: &rl.regions,
                                })
                        })
                        .collect();
                    let conf = non_planar::apply_conformal_top_to_object_layers_with_siblings(
                        obj_entry.prepared_mesh,
                        &mut sliced_layers,
                        obj_cfg,
                        Some(*obj_id),
                        0.0,
                        false,
                        &sibling_layers,
                    )?;
                    if !conf.is_empty() {
                        conformal_per_obj.push(conf);
                    }
                }
                per_obj_layers.push((*obj_id, sliced_layers));
            }

            let mut combined_layers = Vec::with_capacity(n_layers);
            for idx in 0..n_layers {
                if progress.is_some_and(SliceProgress::is_cancelled) {
                    return Err(SliceError::Cancelled);
                }
                let Some(plane) = schedule.get(idx) else {
                    continue;
                };
                let mut slice_regions = Vec::new();
                let mut layer_paths = Vec::new();
                for (_id, obj_layers) in &per_obj_layers {
                    if let Some(ol) = obj_layers.get(idx) {
                        slice_regions.extend(ol.slice_regions.iter().cloned());
                        layer_paths.extend(ol.paths.iter().cloned());
                    }
                }
                let (fan_percent, estimated_time_s) =
                    apply_flow_and_cooling(idx, &mut layer_paths, config);
                combined_layers.push(SlicedLayer {
                    index: plane.index,
                    z_top_mm: plane.z_top_mm,
                    height_mm: plane.height_mm,
                    slice_regions,
                    paths: layer_paths,
                    fan_percent,
                    estimated_time_s,
                    object_id: None,
                });
            }
            while combined_layers
                .last()
                .is_some_and(|l| l.slice_regions.is_empty() && l.paths.is_empty())
            {
                combined_layers.pop();
            }
            apply_plate_adhesion(&mut combined_layers, config)?;

            if !conformal_per_obj.is_empty() {
                let raft_z = config.process.raft_total_z_shift_mm();
                for obj_bands in &mut conformal_per_obj {
                    non_planar::shift_conformal_bands_z(obj_bands, raft_z);
                }
                let n_planar = combined_layers.len();
                let mut per_planar_buckets: Vec<Vec<Vec<SlicedLayer>>> = vec![Vec::new(); n_planar];
                let mut trailing_buckets: Vec<Vec<SlicedLayer>> = Vec::new();
                for obj_bands in conformal_per_obj {
                    for band in obj_bands {
                        if band.layers.is_empty() {
                            continue;
                        }
                        if let Some(p_idx) = non_planar::find_planar_insertion_idx(
                            &combined_layers,
                            band.z_band_hi_eff,
                            raft_z,
                        ) && let Some(bucket) = per_planar_buckets.get_mut(p_idx)
                        {
                            bucket.push(band.layers);
                        } else {
                            trailing_buckets.push(band.layers);
                        }
                    }
                }

                let merge_bucket_layers =
                    |groups: Vec<Vec<SlicedLayer>>, out: &mut Vec<SlicedLayer>| {
                        let max_conf = groups.iter().map(Vec::len).max().unwrap_or(0);
                        for k in 0..max_conf {
                            let mut slice_regions = Vec::new();
                            let mut layer_paths = Vec::new();
                            let mut z_top_mm = 0.0_f64;
                            let mut height_mm = config.process.layer_height_mm;
                            for grp in &groups {
                                if let Some(cl) = grp.get(k) {
                                    z_top_mm = z_top_mm.max(cl.z_top_mm);
                                    height_mm = cl.height_mm;
                                    slice_regions.extend(cl.slice_regions.iter().cloned());
                                    layer_paths.extend(cl.paths.iter().cloned());
                                }
                            }
                            if layer_paths.is_empty() {
                                continue;
                            }
                            let idx = out.len();
                            let (fan_percent, estimated_time_s) =
                                apply_flow_and_cooling(idx, &mut layer_paths, config);
                            out.push(SlicedLayer {
                                index: idx,
                                z_top_mm,
                                height_mm,
                                slice_regions,
                                paths: layer_paths,
                                fan_percent,
                                estimated_time_s,
                                object_id: None,
                            });
                        }
                    };

                let planar = std::mem::take(&mut combined_layers);
                let mut final_layers = Vec::with_capacity(planar.len() + 8);
                for (p_idx, layer) in planar.into_iter().enumerate() {
                    final_layers.push(layer);
                    if let Some(groups) = per_planar_buckets.get_mut(p_idx)
                        && !groups.is_empty()
                    {
                        merge_bucket_layers(std::mem::take(groups), &mut final_layers);
                    }
                }
                if !trailing_buckets.is_empty() {
                    merge_bucket_layers(trailing_buckets, &mut final_layers);
                }
                for (i, l) in final_layers.iter_mut().enumerate() {
                    l.index = i;
                }
                combined_layers = final_layers;
            }

            Ok(SlicedPlate {
                layers: combined_layers,
                objects: obj_infos,
                print_sequence: PrintSequence::ByLayer,
            })
        }
    }
}

fn parallel_try_map_slice<T, R, F>(
    items: Vec<T>,
    progress: Option<&SliceProgress>,
    count_progress: bool,
    f: &F,
) -> Result<Vec<R>, SliceError>
where
    T: Send,
    R: Send,
    F: Fn(T) -> Result<R, SliceError> + Sync,
{
    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }

    #[cfg(not(target_arch = "wasm32"))]
    {
        let n = items.len();
        let workers = std::thread::available_parallelism()
            .map(|p| p.get())
            .unwrap_or(1)
            .clamp(1, 16)
            .min(n);
        if workers > 1 && n >= 4 {
            let next_idx = std::sync::atomic::AtomicUsize::new(0);
            let cancelled = std::sync::atomic::AtomicBool::new(false);
            let slots: Vec<std::sync::Mutex<Option<T>>> = items
                .into_iter()
                .map(|v| std::sync::Mutex::new(Some(v)))
                .collect();
            let results: Vec<std::sync::Mutex<Option<Result<R, SliceError>>>> =
                (0..n).map(|_| std::sync::Mutex::new(None)).collect();
            std::thread::scope(|scope| {
                for _ in 0..workers {
                    let next_ref = &next_idx;
                    let cancel_ref = &cancelled;
                    let slots_ref = &slots;
                    let results_ref = &results;
                    scope.spawn(move || {
                        loop {
                            if cancel_ref.load(std::sync::atomic::Ordering::Relaxed)
                                || progress.is_some_and(SliceProgress::is_cancelled)
                            {
                                cancel_ref.store(true, std::sync::atomic::Ordering::Relaxed);
                                break;
                            }
                            let idx = next_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            if idx >= n {
                                break;
                            }
                            let item = slots_ref
                                .get(idx)
                                .and_then(|m| m.lock().ok().and_then(|mut g| g.take()));
                            let Some(val) = item else {
                                continue;
                            };
                            let res = f(val);
                            if res.is_ok()
                                && count_progress
                                && let Some(p) = progress
                            {
                                p.inc_completed_layers();
                            }
                            if let Some(rm) = results_ref.get(idx)
                                && let Ok(mut g) = rm.lock()
                            {
                                *g = Some(res);
                            }
                        }
                    });
                }
            });
            if cancelled.load(std::sync::atomic::Ordering::Relaxed)
                || progress.is_some_and(SliceProgress::is_cancelled)
            {
                return Err(SliceError::Cancelled);
            }
            let mut out = Vec::with_capacity(n);
            for rm in results {
                if let Ok(mut g) = rm.into_inner()
                    && let Some(r) = g.take()
                {
                    out.push(r?);
                }
            }
            return Ok(out);
        }
    }

    let mut out = Vec::with_capacity(items.len());
    for item in items {
        if progress.is_some_and(SliceProgress::is_cancelled) {
            return Err(SliceError::Cancelled);
        }
        let val = f(item)?;
        if count_progress && let Some(p) = progress {
            p.inc_completed_layers();
        }
        out.push(val);
    }
    Ok(out)
}

/// Execute perimeters, skin detection, infill, supports, and adhesion from pre-sliced Z layers.
pub fn slice_from_raw_layers(
    raw_layers: &[RawSliceLayer],
    config: &PrintConfig,
) -> Result<SlicedPlate, SliceError> {
    slice_from_raw_layers_with_modifiers(raw_layers, config, &[])
}

fn union_if_multi(mut polys: Vec<ExPolygon>) -> Result<Vec<ExPolygon>, SliceError> {
    if polys.len() > 1 {
        polys = union(&polys)?;
    }
    Ok(polys)
}

fn bottom_shell_start_idx(
    raw_layers: &[RawSliceLayer],
    idx: usize,
    min_layers: usize,
    min_thickness_mm: Option<f64>,
) -> usize {
    if min_layers == 0 {
        return idx + 1;
    }
    let mut start = idx.saturating_sub(min_layers - 1);
    if let Some(thick) = min_thickness_mm
        && thick > 0.0
        && let Some(cur) = raw_layers.get(idx)
    {
        let z_top_idx = cur.plane.z_top_mm;
        for j in (0..idx).rev() {
            let Some(cand) = raw_layers.get(j) else {
                continue;
            };
            let z_bot_j = cand.plane.z_top_mm - cand.plane.height_mm;
            if z_top_idx - z_bot_j <= thick + 1e-4 {
                start = start.min(j);
            } else {
                break;
            }
        }
    }
    start
}

fn top_shell_end_idx(
    raw_layers: &[RawSliceLayer],
    idx: usize,
    min_layers: usize,
    min_thickness_mm: Option<f64>,
) -> usize {
    let n = raw_layers.len();
    if min_layers == 0 || n == 0 {
        return idx;
    }
    let mut end = (idx + min_layers - 1).min(n - 1);
    if let Some(thick) = min_thickness_mm
        && thick > 0.0
        && let Some(cur) = raw_layers.get(idx)
    {
        let z_bot_idx = cur.plane.z_top_mm - cur.plane.height_mm;
        for j in (idx + 1)..n {
            let Some(cand) = raw_layers.get(j) else {
                continue;
            };
            if cand.plane.z_top_mm - z_bot_idx <= thick + 1e-4 {
                end = end.max(j);
            } else {
                break;
            }
        }
    }
    end
}

#[allow(clippy::too_many_arguments)]
fn generate_sparse_infill_for_region(
    sparse_region: &[ExPolygon],
    layer_idx: usize,
    z_top_mm: f64,
    height_mm: f64,
    density: f64,
    pattern: InfillPattern,
    width_mm: f64,
    speed_mm_s: f64,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if sparse_region.is_empty() || density <= 1e-6 {
        return Ok(Vec::new());
    }
    if density >= 0.999 {
        let pitch = stadium_spacing_mm(width_mm, height_mm);
        let angle = if layer_idx.is_multiple_of(2) {
            FRAC_PI_4
        } else {
            -FRAC_PI_4
        };
        return generate_rectilinear_hatch(
            sparse_region,
            angle,
            pitch,
            0.0,
            false,
            ExtrusionRole::SparseInfill,
            width_mm,
            height_mm,
            speed_mm_s,
            1.0,
        );
    }
    match pattern {
        InfillPattern::Rectilinear => {
            let pitch = (width_mm / density).max(width_mm);
            let angle = if layer_idx.is_multiple_of(2) {
                FRAC_PI_4
            } else {
                -FRAC_PI_4
            };
            generate_rectilinear_hatch(
                sparse_region,
                angle,
                pitch,
                0.0,
                false,
                ExtrusionRole::SparseInfill,
                width_mm,
                height_mm,
                speed_mm_s,
                1.0,
            )
        }
        InfillPattern::Grid => {
            // Two orthogonal hatch families at pitch = 2 * width / density yield effective
            // area fill density = density.
            let pitch = (2.0 * width_mm / density).max(width_mm);
            let mut out = Vec::new();
            for angle in [FRAC_PI_4, -FRAC_PI_4] {
                let hatched = generate_rectilinear_hatch(
                    sparse_region,
                    angle,
                    pitch,
                    0.0,
                    false,
                    ExtrusionRole::SparseInfill,
                    width_mm,
                    height_mm,
                    speed_mm_s,
                    1.0,
                )?;
                out.extend(hatched);
            }
            Ok(out)
        }
        InfillPattern::Cubic => {
            let pitch = (3.0 * width_mm / density).max(width_mm);
            let phase = -z_top_mm / SQRT_2;
            let mut out = Vec::new();
            for j in 0..3 {
                let theta = (j as f64) * (2.0 * PI / 3.0);
                let hatch_angle = theta - FRAC_PI_2;
                let hatched = generate_rectilinear_hatch(
                    sparse_region,
                    hatch_angle,
                    pitch,
                    phase,
                    false,
                    ExtrusionRole::SparseInfill,
                    width_mm,
                    height_mm,
                    speed_mm_s,
                    1.0,
                )?;
                out.extend(hatched);
            }
            Ok(out)
        }
        InfillPattern::Gyroid => generate_gyroid_infill(
            sparse_region,
            z_top_mm,
            density,
            width_mm,
            height_mm,
            speed_mm_s,
        ),
    }
}

/// Execute perimeters, skin detection, infill, supports, and adhesion from pre-sliced Z layers with modifiers.
pub fn slice_from_raw_layers_with_modifiers(
    raw_layers: &[RawSliceLayer],
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
) -> Result<SlicedPlate, SliceError> {
    let layers = slice_raw_layers_internal(raw_layers, config, modifiers, true, None, None)?;
    Ok(SlicedPlate {
        layers,
        objects: Vec::new(),
        print_sequence: PrintSequence::ByLayer,
    })
}

fn slice_raw_layers_internal(
    raw_layers: &[RawSliceLayer],
    config: &PrintConfig,
    modifiers: &[ModifierVolume],
    emit_adhesion: bool,
    object_id: Option<u64>,
    progress: Option<&SliceProgress>,
) -> Result<Vec<SlicedLayer>, SliceError> {
    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    config.validate()?;
    for m in modifiers {
        m.overrides.validate()?;
    }

    let n = raw_layers.len();
    let contour_comp = config.process.xy_contour_compensation_mm;
    let hole_comp = config.process.xy_hole_compensation_mm;
    let elephant_comp = if config.process.raft_layers > 0 {
        0.0
    } else {
        config.process.elephant_foot_compensation_mm
    };
    let has_uniform_xy = contour_comp.abs() > 1e-6 || hole_comp.abs() > 1e-6;
    let comp_raw_holder: Option<Vec<RawSliceLayer>> = if has_uniform_xy {
        let indices: Vec<usize> = (0..n).collect();
        let layers_vec = parallel_try_map_slice(indices, progress, false, &|idx| -> Result<
            RawSliceLayer,
            SliceError,
        > {
            let Some(raw) = raw_layers.get(idx) else {
                return Err(SliceError::Geom(GeomError::EmptyMesh));
            };
            Ok(RawSliceLayer {
                plane: raw.plane,
                regions: apply_xy_compensations(&raw.regions, contour_comp, hole_comp, 0.0)?,
            })
        })?;
        Some(layers_vec)
    } else {
        None
    };
    let base_comp_layers: &[RawSliceLayer] = comp_raw_holder.as_deref().unwrap_or(raw_layers);
    let mut layer0_effective: Option<Vec<ExPolygon>> = if elephant_comp.abs() > 1e-6 {
        raw_layers
            .first()
            .map(|raw0| {
                apply_xy_compensations(&raw0.regions, contour_comp, hole_comp, elephant_comp)
            })
            .transpose()?
    } else {
        None
    };

    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    let sliced_mods = slice_modifier_volumes(modifiers, base_comp_layers)?;
    let has_negatives = sliced_mods.negative_masks.iter().any(|m| !m.is_empty());
    let cut_layers_holder: Option<Vec<RawSliceLayer>> = if has_negatives {
        let indices: Vec<usize> = (0..n).collect();
        let cut_vec = parallel_try_map_slice(indices, progress, false, &|idx| -> Result<
            RawSliceLayer,
            SliceError,
        > {
            let Some(raw) = base_comp_layers.get(idx) else {
                return Err(SliceError::Geom(GeomError::EmptyMesh));
            };
            let neg = sliced_mods
                .negative_masks
                .get(idx)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let regions = if neg.is_empty() || raw.regions.is_empty() {
                raw.regions.clone()
            } else {
                difference(&raw.regions, neg)?
            };
            Ok(RawSliceLayer {
                plane: raw.plane,
                regions,
            })
        })?;
        if let Some(l0) = &mut layer0_effective
            && let Some(neg0) = sliced_mods.negative_masks.first()
            && !neg0.is_empty()
            && !l0.is_empty()
        {
            *l0 = difference(l0, neg0)?;
        }
        Some(cut_vec)
    } else {
        None
    };
    let comp_layers: &[RawSliceLayer] = cut_layers_holder.as_deref().unwrap_or(base_comp_layers);

    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    let support_paths_per_layer = generate_support_paths(
        comp_layers,
        config,
        &sliced_mods.blocker_masks,
        &sliced_mods.enforcer_masks,
    )?;

    let mut per_layer_base_params: Vec<EffectiveLayerParams> = Vec::with_capacity(n);
    for raw in comp_layers {
        let mut base_p = EffectiveLayerParams::from_config(config);
        base_p.apply_height_ranges(&config.process.height_ranges, raw.plane.z_slice_mm);
        per_layer_base_params.push(base_p);
    }

    let layer_indices: Vec<usize> = (0..n).collect();
    let effective_for = |idx: usize| -> &[ExPolygon] {
        if idx == 0 {
            layer0_effective
                .as_deref()
                .or_else(|| comp_layers.first().map(|r| r.regions.as_slice()))
                .unwrap_or(&[])
        } else {
            comp_layers
                .get(idx)
                .map(|r| r.regions.as_slice())
                .unwrap_or(&[])
        }
    };

    // Stage 2: Perimeters & infill boundary extraction (per-layer independent),
    // deduplicating consecutive/recurring identical vertical-wall layers (idx >= 1).
    let mut layer_to_canon_slot: Vec<usize> = Vec::with_capacity(n);
    let mut unique_indices: Vec<usize> = Vec::with_capacity(n);
    let mut stage2_budget_by_slot: Vec<usize> = Vec::with_capacity(n);
    let mut canon_by_sig: std::collections::HashMap<u64, Vec<usize>> =
        std::collections::HashMap::new();

    for idx in 0..n {
        let active_empty = sliced_mods
            .active_param_mods(idx, |ov| ov.affects_perimeters())
            .is_empty();
        let matched_slot = if idx >= 1 && active_empty {
            let sig = stage2_layer_signature(
                comp_layers,
                &per_layer_base_params,
                effective_for(idx),
                idx,
                config,
            );
            canon_by_sig.get(&sig).and_then(|cands| {
                cands.iter().copied().find(|&slot| {
                    unique_indices.get(slot).copied().is_some_and(|c_idx| {
                        stage2_layers_equivalent(
                            comp_layers,
                            &per_layer_base_params,
                            &effective_for,
                            c_idx,
                            idx,
                            config,
                        )
                    })
                })
            })
        } else {
            None
        };

        if let Some(slot) = matched_slot {
            layer_to_canon_slot.push(slot);
            if idx % 2 == 0
                && let Some(b) = stage2_budget_by_slot.get_mut(slot)
            {
                *b += 1;
            }
        } else {
            let slot = unique_indices.len();
            unique_indices.push(idx);
            layer_to_canon_slot.push(slot);
            stage2_budget_by_slot.push(usize::from(idx % 2 == 0));
            if idx >= 1 && active_empty {
                let sig = stage2_layer_signature(
                    comp_layers,
                    &per_layer_base_params,
                    effective_for(idx),
                    idx,
                    config,
                );
                canon_by_sig.entry(sig).or_default().push(slot);
            }
        }
    }

    let canon_jobs: Vec<(usize, usize)> = unique_indices
        .iter()
        .copied()
        .enumerate()
        .map(|(slot, idx)| {
            let budget = stage2_budget_by_slot.get(slot).copied().unwrap_or(0);
            (idx, budget)
        })
        .collect();

    let canon_results =
        parallel_try_map_slice(canon_jobs, progress, false, &|(idx, progress_budget)| {
            let Some(raw) = comp_layers.get(idx) else {
                if let Some(p) = progress {
                    p.add_completed_layers(progress_budget);
                }
                return Ok((Vec::new(), Vec::new()));
            };
            let Some(base_p) = per_layer_base_params.get(idx) else {
                if let Some(p) = progress {
                    p.add_completed_layers(progress_budget);
                }
                return Ok((Vec::new(), Vec::new()));
            };
            let effective_regions = effective_for(idx);
            let above_regions = comp_layers
                .get(idx + 1)
                .map(|l| l.regions.as_slice())
                .unwrap_or(&[]);
            let h = raw.plane.height_mm;
            let bridge_support_below = if idx > 0 && config.process.detect_bridges {
                comp_layers.get(idx - 1).map(|l| l.regions.as_slice())
            } else {
                None
            };
            let active_perim = sliced_mods.active_param_mods(idx, |ov| ov.affects_perimeters());
            let res = if active_perim.is_empty() {
                build_perimeters_for_bucket(
                    effective_regions,
                    above_regions,
                    raw.plane.index,
                    h,
                    base_p,
                    config,
                    bridge_support_below,
                )?
            } else {
                let buckets = partition_regions(effective_regions, base_p, &active_perim)?;
                let mut layer_walls = Vec::new();
                let mut combined_infill = Vec::new();
                for (sub_regs, b_params) in buckets {
                    let (walls, sub_infill) = build_perimeters_for_bucket(
                        &sub_regs,
                        above_regions,
                        raw.plane.index,
                        h,
                        &b_params,
                        config,
                        bridge_support_below,
                    )?;
                    layer_walls.extend(walls);
                    combined_infill.extend(sub_infill);
                }
                (layer_walls, union_if_multi(combined_infill)?)
            };
            if let Some(p) = progress {
                p.add_completed_layers(progress_budget);
            }
            Ok(res)
        })?;

    let mut per_layer_walls: Vec<Vec<ExtrusionPath>> = Vec::with_capacity(n);
    let mut per_layer_infill_areas: Vec<Vec<ExPolygon>> = Vec::with_capacity(n);
    for slot in layer_to_canon_slot {
        if let Some((walls, infill_area)) = canon_results.get(slot) {
            per_layer_walls.push(walls.clone());
            per_layer_infill_areas.push(infill_area.clone());
        } else {
            per_layer_walls.push(Vec::new());
            per_layer_infill_areas.push(Vec::new());
        }
    }

    // Stage 3: Top / bottom exposed surface detection & shell propagation (per-layer independent).
    let stage3_results =
        parallel_try_map_slice(layer_indices.clone(), progress, false, &|idx| -> Result<
            (Vec<ExPolygon>, Vec<ExPolygon>),
            SliceError,
        > {
            let Some(infill_here) = per_layer_infill_areas.get(idx) else {
                return Ok((Vec::new(), Vec::new()));
            };
            let below = idx
                .checked_sub(1)
                .and_then(|j| comp_layers.get(j))
                .map(|l| l.regions.as_slice())
                .unwrap_or(&[]);
            let above = comp_layers
                .get(idx + 1)
                .map(|l| l.regions.as_slice())
                .unwrap_or(&[]);
            Ok((
                difference(infill_here, below)?,
                difference(infill_here, above)?,
            ))
        })?;
    let mut bottom_exposed: Vec<Vec<ExPolygon>> = Vec::with_capacity(n);
    let mut top_exposed: Vec<Vec<ExPolygon>> = Vec::with_capacity(n);
    for (b, t) in stage3_results {
        bottom_exposed.push(b);
        top_exposed.push(t);
    }

    // Stage 4A: Shell classification, bridge anchoring, and sparse region prep per layer.
    struct LayerShellPrep {
        top_here: Vec<ExPolygon>,
        bottom_here: Vec<ExPolygon>,
        internal_solid: Vec<ExPolygon>,
        sparse_region: Vec<ExPolygon>,
        bridge_paths: Vec<ExtrusionPath>,
        sparse_buckets: Vec<(Vec<ExPolygon>, EffectiveLayerParams)>,
        next_prev_sparse: Vec<ExPolygon>,
    }

    let stage4a =
        parallel_try_map_slice(layer_indices.clone(), progress, false, &|idx| -> Result<
            LayerShellPrep,
            SliceError,
        > {
            let Some(raw) = comp_layers.get(idx) else {
                return Err(SliceError::Geom(GeomError::EmptyMesh));
            };
            let Some(infill_here) = per_layer_infill_areas.get(idx) else {
                return Err(SliceError::Geom(GeomError::EmptyMesh));
            };
            let Some(base_p) = per_layer_base_params.get(idx) else {
                return Err(SliceError::Geom(GeomError::EmptyMesh));
            };
            let h = raw.plane.height_mm;
            let is_bridge_layer = idx > 0 && config.process.detect_bridges;
            let active_shells = sliced_mods.active_param_mods(idx, |ov| ov.affects_shells());
            let (mut top_here, mut bottom_here, mut internal_solid, mut sparse_region) =
                if active_shells.is_empty() {
                    let bottom_shells = base_p.bottom_shell_layers as usize;
                    let top_shells = base_p.top_shell_layers as usize;

                    let mut shell_sources: Vec<ExPolygon> = Vec::new();
                    if bottom_shells > 0 {
                        let min_j = bottom_shell_start_idx(
                            comp_layers,
                            idx,
                            bottom_shells,
                            config.process.bottom_shell_thickness_mm,
                        );
                        for j in min_j..=idx {
                            if let Some(exp) = bottom_exposed.get(j) {
                                shell_sources.extend(exp.iter().cloned());
                            }
                        }
                    }
                    if top_shells > 0 {
                        let max_j = top_shell_end_idx(
                            comp_layers,
                            idx,
                            top_shells,
                            config.process.top_shell_thickness_mm,
                        );
                        for j in idx..=max_j {
                            if let Some(exp) = top_exposed.get(j) {
                                shell_sources.extend(exp.iter().cloned());
                            }
                        }
                    }

                    let solid_union = if shell_sources.is_empty() {
                        Vec::new()
                    } else {
                        intersection(infill_here, &union(&shell_sources)?)?
                    };

                    let raw_top = if top_shells > 0 {
                        top_exposed.get(idx).cloned().unwrap_or_default()
                    } else {
                        Vec::new()
                    };
                    let raw_bot = if bottom_shells > 0 {
                        bottom_exposed.get(idx).cloned().unwrap_or_default()
                    } else {
                        Vec::new()
                    };
                    let (top_h, bot_h) = if is_bridge_layer {
                        let t = if !raw_top.is_empty() && !raw_bot.is_empty() {
                            difference(&raw_top, &raw_bot)?
                        } else {
                            raw_top
                        };
                        (t, raw_bot)
                    } else {
                        let b = if !raw_bot.is_empty() && !raw_top.is_empty() {
                            difference(&raw_bot, &raw_top)?
                        } else {
                            raw_bot
                        };
                        (raw_top, b)
                    };
                    let exposed_h = union(&[top_h.as_slice(), bot_h.as_slice()].concat())?;
                    let internal_h = difference(&solid_union, &exposed_h)?;
                    let sparse_h = difference(infill_here, &solid_union)?;
                    (top_h, bot_h, internal_h, sparse_h)
                } else {
                    let shell_buckets = partition_regions(infill_here, base_p, &active_shells)?;
                    let top_exp_here = top_exposed.get(idx).map(Vec::as_slice).unwrap_or(&[]);
                    let bot_exp_here = bottom_exposed.get(idx).map(Vec::as_slice).unwrap_or(&[]);
                    let mut acc_top = Vec::new();
                    let mut acc_bot = Vec::new();
                    let mut acc_int = Vec::new();
                    let mut acc_spr = Vec::new();

                    for (sub_infill, b_params) in shell_buckets {
                        let b_bottom_n = b_params.bottom_shell_layers as usize;
                        let b_top_n = b_params.top_shell_layers as usize;

                        let mut shell_sources: Vec<ExPolygon> = Vec::new();
                        if b_bottom_n > 0 {
                            let min_j = bottom_shell_start_idx(
                                comp_layers,
                                idx,
                                b_bottom_n,
                                config.process.bottom_shell_thickness_mm,
                            );
                            for j in min_j..=idx {
                                if let Some(exp) = bottom_exposed.get(j) {
                                    shell_sources.extend(exp.iter().cloned());
                                }
                            }
                        }
                        if b_top_n > 0 {
                            let max_j = top_shell_end_idx(
                                comp_layers,
                                idx,
                                b_top_n,
                                config.process.top_shell_thickness_mm,
                            );
                            for j in idx..=max_j {
                                if let Some(exp) = top_exposed.get(j) {
                                    shell_sources.extend(exp.iter().cloned());
                                }
                            }
                        }

                        let solid_union = if shell_sources.is_empty() {
                            Vec::new()
                        } else {
                            intersection(&sub_infill, &union(&shell_sources)?)?
                        };
                        let raw_top = if b_top_n > 0 && !top_exp_here.is_empty() {
                            intersection(&sub_infill, top_exp_here)?
                        } else {
                            Vec::new()
                        };
                        let raw_bot = if b_bottom_n > 0 && !bot_exp_here.is_empty() {
                            intersection(&sub_infill, bot_exp_here)?
                        } else {
                            Vec::new()
                        };
                        let (b_top, b_bot) = if is_bridge_layer {
                            let t = if !raw_top.is_empty() && !raw_bot.is_empty() {
                                difference(&raw_top, &raw_bot)?
                            } else {
                                raw_top
                            };
                            (t, raw_bot)
                        } else {
                            let b = if !raw_bot.is_empty() && !raw_top.is_empty() {
                                difference(&raw_bot, &raw_top)?
                            } else {
                                raw_bot
                            };
                            (raw_top, b)
                        };
                        let b_exposed = union(&[b_top.as_slice(), b_bot.as_slice()].concat())?;
                        let b_internal = difference(&solid_union, &b_exposed)?;
                        let b_sparse = difference(&sub_infill, &solid_union)?;

                        acc_top.extend(b_top);
                        acc_bot.extend(b_bot);
                        acc_int.extend(b_internal);
                        acc_spr.extend(b_sparse);
                    }

                    (
                        union_if_multi(acc_top)?,
                        union_if_multi(acc_bot)?,
                        union_if_multi(acc_int)?,
                        union_if_multi(acc_spr)?,
                    )
                };

            let solid_w = config.process.solid_infill_width_mm;
            let solid_spacing = stadium_spacing_mm(solid_w, h);

            let mut bridge_paths = Vec::new();
            if idx > 0 && config.process.detect_bridges && !bottom_here.is_empty() {
                let below = comp_layers
                    .get(idx - 1)
                    .map(|l| l.regions.as_slice())
                    .unwrap_or(&[]);
                let bridge_raw = std::mem::take(&mut bottom_here);
                let anchor_mm = 2.0 * solid_w;
                let expanded = offset(
                    &bridge_raw,
                    mm_to_nm(anchor_mm)?,
                    JoinType::Miter { limit: 2.0 },
                )?;
                let anchor_ext = intersection(&expanded, below)?;
                let bridge_union = union(&[bridge_raw.as_slice(), anchor_ext.as_slice()].concat())?;
                let anchored_bridges = intersection(infill_here, &bridge_union)?;

                top_here = difference(&top_here, &anchored_bridges)?;
                internal_solid = difference(&internal_solid, &anchored_bridges)?;
                sparse_region = difference(&sparse_region, &anchored_bridges)?;

                for bridge_poly in &anchored_bridges {
                    let bridge_angle = compute_bridge_angle(bridge_poly, below)?;
                    let hatched = generate_rectilinear_hatch(
                        std::slice::from_ref(bridge_poly),
                        bridge_angle,
                        solid_spacing,
                        0.0,
                        false,
                        ExtrusionRole::Bridge,
                        solid_w,
                        h,
                        config.process.bridge_speed_mm_s,
                        config.process.bridge_flow_ratio,
                    )?;
                    bridge_paths.extend(hatched);
                }
            }

            let mut next_prev_sparse_src = Vec::new();
            let sparse_buckets = if !sparse_region.is_empty() {
                let active_infill = sliced_mods.active_param_mods(idx, |ov| {
                    ov.sparse_infill_density.is_some()
                        || ov.sparse_infill_pattern.is_some()
                        || ov.infill_speed_mm_s.is_some()
                });
                let buckets = partition_regions(&sparse_region, base_p, &active_infill)?;
                for (sub_sparse, b_params) in &buckets {
                    if !sub_sparse.is_empty() && b_params.sparse_infill_density < 0.99 {
                        next_prev_sparse_src.extend(sub_sparse.iter().cloned());
                    }
                }
                buckets
            } else {
                Vec::new()
            };
            let next_prev_sparse = if next_prev_sparse_src.is_empty() {
                Vec::new()
            } else {
                union_if_multi(next_prev_sparse_src)?
            };

            Ok(LayerShellPrep {
                top_here,
                bottom_here,
                internal_solid,
                sparse_region,
                bridge_paths,
                sparse_buckets,
                next_prev_sparse,
            })
        })?;

    // Stage 4B-1: Overhang splitting, shell solid/sparse classification prep, and initial hatching (per-layer parallel).
    struct Stage4bLayerOut {
        solid_and_wall_paths: Vec<ExtrusionPath>,
        internal_solid_rem_or_full: Vec<ExtrusionPath>,
        sparse_paths: Vec<ExtrusionPath>,
        has_ib_candidate: bool,
        dominant_infill_pattern: InfillPattern,
        dominant_infill_density: f64,
    }

    let stage4b_prep =
        parallel_try_map_slice(layer_indices.clone(), progress, false, &|idx| -> Result<
            Stage4bLayerOut,
            SliceError,
        > {
            let Some(raw) = comp_layers.get(idx) else {
                return Ok(Stage4bLayerOut {
                    solid_and_wall_paths: Vec::new(),
                    internal_solid_rem_or_full: Vec::new(),
                    sparse_paths: Vec::new(),
                    has_ib_candidate: false,
                    dominant_infill_pattern: config.process.sparse_infill_pattern,
                    dominant_infill_density: config.process.sparse_infill_density,
                });
            };
            let Some(prep) = stage4a.get(idx) else {
                return Ok(Stage4bLayerOut {
                    solid_and_wall_paths: Vec::new(),
                    internal_solid_rem_or_full: Vec::new(),
                    sparse_paths: Vec::new(),
                    has_ib_candidate: false,
                    dominant_infill_pattern: config.process.sparse_infill_pattern,
                    dominant_infill_density: config.process.sparse_infill_density,
                });
            };
            let Some(base_p) = per_layer_base_params.get(idx) else {
                return Ok(Stage4bLayerOut {
                    solid_and_wall_paths: Vec::new(),
                    internal_solid_rem_or_full: Vec::new(),
                    sparse_paths: Vec::new(),
                    has_ib_candidate: false,
                    dominant_infill_pattern: config.process.sparse_infill_pattern,
                    dominant_infill_density: config.process.sparse_infill_density,
                });
            };
            let effective_regions = effective_for(idx);
            let h = raw.plane.height_mm;
            let is_first = idx == 0;
            let mut solid_and_wall_paths = Vec::new();

            if let Some(spaths) = support_paths_per_layer.get(idx) {
                solid_and_wall_paths.extend(spaths.iter().cloned());
            }

            if let Some(wpaths) = per_layer_walls.get(idx) {
                if idx > 0 && config.process.detect_overhangs {
                    let below = comp_layers
                        .get(idx - 1)
                        .map(|l| l.regions.as_slice())
                        .unwrap_or(&[]);
                    let split_walls = split_overhang_wall_paths(wpaths, below, h, config)?;
                    solid_and_wall_paths.extend(split_walls);
                } else {
                    solid_and_wall_paths.extend(wpaths.iter().cloned());
                }
            }

            let solid_speed = if is_first {
                config.process.effective_first_layer_infill_speed_mm_s()
            } else {
                config.process.effective_solid_infill_speed_mm_s()
            };
            let top_speed = if is_first {
                config.process.effective_first_layer_infill_speed_mm_s()
            } else {
                config.process.effective_top_surface_speed_mm_s()
            };
            let solid_w = config.process.solid_infill_width_mm;
            let solid_spacing = stadium_spacing_mm(solid_w, h);
            let solid_angle = if idx % 2 == 0 { FRAC_PI_4 } else { -FRAC_PI_4 };

            let has_ib_candidate =
                idx > 0 && config.process.detect_bridges && !prep.internal_solid.is_empty();

            let bottom_pat = config.process.effective_bottom_surface_pattern();
            let top_pat = config.process.effective_top_surface_pattern();
            for (region, role, speed, pat) in [
                (
                    prep.bottom_here.as_slice(),
                    ExtrusionRole::BottomSurface,
                    solid_speed,
                    bottom_pat,
                ),
                (
                    prep.top_here.as_slice(),
                    ExtrusionRole::TopSurface,
                    top_speed,
                    top_pat,
                ),
            ] {
                if !region.is_empty() {
                    let fill_paths = match pat {
                        SurfacePattern::Concentric => {
                            generate_concentric_fill(region, role, solid_w, h, speed, 1.0)?
                        }
                        SurfacePattern::Monotonic => generate_rectilinear_hatch(
                            region,
                            solid_angle,
                            solid_spacing,
                            0.0,
                            true,
                            role,
                            solid_w,
                            h,
                            speed,
                            1.0,
                        )?,
                        SurfacePattern::Rectilinear => generate_rectilinear_hatch(
                            region,
                            solid_angle,
                            solid_spacing,
                            0.0,
                            false,
                            role,
                            solid_w,
                            h,
                            speed,
                            1.0,
                        )?,
                    };
                    solid_and_wall_paths.extend(fill_paths);
                }
            }

            let internal_solid_rem_or_full = if !has_ib_candidate && !prep.internal_solid.is_empty()
            {
                generate_rectilinear_hatch(
                    &prep.internal_solid,
                    solid_angle,
                    solid_spacing,
                    0.0,
                    false,
                    ExtrusionRole::InternalSolidInfill,
                    solid_w,
                    h,
                    solid_speed,
                    1.0,
                )?
            } else {
                Vec::new()
            };

            solid_and_wall_paths.extend(prep.bridge_paths.iter().cloned());

            let mut sparse_paths = Vec::new();
            let mut dominant_infill_pattern = base_p.sparse_infill_pattern;
            let mut dominant_infill_density = base_p.sparse_infill_density;
            if let Some((_, first_bp)) = prep.sparse_buckets.first() {
                dominant_infill_pattern = first_bp.sparse_infill_pattern;
                dominant_infill_density = first_bp.sparse_infill_density;
            }
            if !has_ib_candidate && !prep.sparse_region.is_empty() {
                let (bucket_solid, bucket_sparse) = emit_sparse_buckets_paths(
                    &prep.sparse_buckets,
                    &[],
                    idx,
                    raw.plane.z_top_mm,
                    h,
                    solid_angle,
                    solid_spacing,
                    solid_w,
                    config.process.sparse_infill_width_mm,
                    solid_speed,
                    config,
                )?;
                solid_and_wall_paths.extend(bucket_solid);
                sparse_paths.extend(bucket_sparse);
            }

            let iron = &config.process.ironing;
            let active_iron = sliced_mods.active_param_mods(idx, |ov| ov.ironing_mode.is_some());
            let any_iron = base_p.ironing_mode != IroningType::Off
                || active_iron
                    .iter()
                    .any(|(_, ov)| ov.ironing_mode.is_some_and(|m| m != IroningType::Off));
            if any_iron && !effective_regions.is_empty() {
                let above = comp_layers
                    .get(idx + 1)
                    .map(|l| l.regions.as_slice())
                    .unwrap_or(&[]);
                let exposed_top = difference(effective_regions, above)?;
                if !exposed_top.is_empty() {
                    let iron_regions = if iron.inset_mm > 1e-4 {
                        offset(
                            &exposed_top,
                            -mm_to_nm(iron.inset_mm)?,
                            JoinType::Miter { limit: 2.0 },
                        )?
                    } else {
                        exposed_top
                    };
                    if !iron_regions.is_empty() {
                        let iron_buckets = partition_regions(&iron_regions, base_p, &active_iron)?;
                        let iron_angle = solid_angle + iron.angle_offset_deg.to_radians();
                        let capsule_area =
                            (solid_w - h).max(0.0) * h + std::f64::consts::FRAC_PI_4 * h * h;
                        let target_area = iron.flow_ratio * iron.line_spacing_mm * h;
                        let scaled_flow = if capsule_area > 1e-9 {
                            (target_area / capsule_area).max(0.005)
                        } else {
                            (iron.flow_ratio * iron.line_spacing_mm / solid_w).max(0.005)
                        };
                        for (sub_iron, b_params) in iron_buckets {
                            let iron_here = match b_params.ironing_mode {
                                IroningType::Off => false,
                                IroningType::TopmostSurface => idx + 1 == n,
                                IroningType::AllTopSurfaces => true,
                            };
                            if iron_here && !sub_iron.is_empty() {
                                let iron_paths = generate_rectilinear_hatch(
                                    &sub_iron,
                                    iron_angle,
                                    iron.line_spacing_mm,
                                    0.0,
                                    true,
                                    ExtrusionRole::Ironing,
                                    solid_w,
                                    h,
                                    iron.speed_mm_s,
                                    scaled_flow,
                                )?;
                                solid_and_wall_paths.extend(iron_paths);
                            }
                        }
                    }
                }
            }

            if idx % 2 == 1
                && let Some(p) = progress
            {
                p.inc_completed_layers();
            }
            Ok(Stage4bLayerOut {
                solid_and_wall_paths,
                internal_solid_rem_or_full,
                sparse_paths,
                has_ib_candidate,
                dominant_infill_pattern,
                dominant_infill_density,
            })
        })?;

    // Stage 4B-2: Sequential internal-bridge anchoring against actual L_{i-1} solid + sparse support.
    let mut stage4b_paths: Vec<Vec<ExtrusionPath>> = Vec::with_capacity(n);
    let mut prev_final_sparse_region: Vec<ExPolygon> = Vec::new();
    let mut prev_final_sparse_paths: Vec<ExtrusionPath> = Vec::new();
    for (idx, mut layer_out) in stage4b_prep.into_iter().enumerate() {
        let Some(raw) = comp_layers.get(idx) else {
            stage4b_paths.push(Vec::new());
            prev_final_sparse_region = Vec::new();
            prev_final_sparse_paths = Vec::new();
            continue;
        };
        let Some(prep) = stage4a.get(idx) else {
            stage4b_paths.push(layer_out.solid_and_wall_paths);
            prev_final_sparse_region = Vec::new();
            prev_final_sparse_paths = Vec::new();
            continue;
        };

        let mut layer_final_sparse_region = prep.next_prev_sparse.clone();
        let mut paths = layer_out.solid_and_wall_paths;

        if layer_out.has_ib_candidate {
            let h = raw.plane.height_mm;
            let solid_w = config.process.solid_infill_width_mm;
            let sparse_w = config.process.sparse_infill_width_mm;
            let solid_spacing = stadium_spacing_mm(solid_w, h);
            let solid_angle = if idx % 2 == 0 { FRAC_PI_4 } else { -FRAC_PI_4 };
            let solid_speed = if idx == 0 {
                config.process.effective_first_layer_infill_speed_mm_s()
            } else {
                config.process.effective_solid_infill_speed_mm_s()
            };

            let raw_ib = if prev_final_sparse_region.is_empty() {
                Vec::new()
            } else {
                intersection(&prep.internal_solid, &prev_final_sparse_region)?
            };
            let infill_here = per_layer_infill_areas
                .get(idx)
                .map(Vec::as_slice)
                .unwrap_or(&[]);

            let filtered_raw_ib = if raw_ib.is_empty() {
                Vec::new()
            } else {
                let miter_join = JoinType::Miter { limit: 2.0 };
                let min_bridge_r = (1.6 * solid_w).clamp(0.65, 0.90);
                let wide_core = offset(&raw_ib, mm_to_nm(-min_bridge_r)?, miter_join)?;
                let wide_ib = if wide_core.is_empty() {
                    Vec::new()
                } else {
                    let reopened = offset(&wide_core, mm_to_nm(min_bridge_r + 0.25)?, miter_join)?;
                    intersection(&raw_ib, &reopened)?
                };
                let frontier_ib = if prep.sparse_region.is_empty() {
                    Vec::new()
                } else {
                    let halo_join = JoinType::Round {
                        arc_tolerance_nm: mm_to_nm(0.04)?,
                    };
                    let sparse_halo = offset(
                        &prep.sparse_region,
                        mm_to_nm(min_bridge_r * 2.2)?,
                        halo_join,
                    )?;
                    let mut f_ib = intersection(&raw_ib, &sparse_halo)?;
                    f_ib.retain(|ex| ex.area_mm2() >= 0.8);
                    f_ib
                };
                match (wide_ib.is_empty(), frontier_ib.is_empty()) {
                    (true, true) => Vec::new(),
                    (false, true) => wide_ib,
                    (true, false) => frontier_ib,
                    (false, false) => {
                        union(&[wide_ib.as_slice(), frontier_ib.as_slice()].concat())?
                    }
                }
            };

            let mut extended_ib_mask: Vec<ExPolygon> = Vec::new();
            if filtered_raw_ib.is_empty() {
                if !prep.internal_solid.is_empty() {
                    paths.extend(generate_rectilinear_hatch(
                        &prep.internal_solid,
                        solid_angle,
                        solid_spacing,
                        0.0,
                        false,
                        ExtrusionRole::InternalSolidInfill,
                        solid_w,
                        h,
                        solid_speed,
                        1.0,
                    )?);
                }
            } else {
                let sparse_pitch =
                    (sparse_w / layer_out.dominant_infill_density.max(0.05)).clamp(1.5, 8.0);
                let anchor_mm = 1.5 * solid_w;
                let expanded_ib = offset(
                    &filtered_raw_ib,
                    mm_to_nm(anchor_mm)?,
                    JoinType::Miter { limit: 2.0 },
                )?;
                let close_join = JoinType::Round {
                    arc_tolerance_nm: mm_to_nm(0.04)?,
                };
                let close_r = (1.15 * sparse_pitch).clamp(2.2, 4.0);
                let close_pos_nm = mm_to_nm(close_r)?;
                let close_neg_nm = mm_to_nm(-close_r)?;
                let smoothed_expanded_ib = offset(&expanded_ib, close_pos_nm, close_join)
                    .ok()
                    .filter(|d| !d.is_empty())
                    .and_then(|d| offset(&d, close_neg_nm, close_join).ok())
                    .filter(|s| !s.is_empty())
                    .unwrap_or(expanded_ib);
                let mut anchored_ib = intersection(&prep.internal_solid, &smoothed_expanded_ib)?;

                // Promote tiny trapped sparse pockets inside bridge rings so small roofs close solidly.
                let mut small_holes: Vec<ExPolygon> = Vec::new();
                for ex in &anchored_ib {
                    for hole in &ex.holes {
                        let hole_area = hole.area_mm2().abs();
                        if hole_area < 45.0 {
                            let mut ccw = hole.clone();
                            ccw.ensure_ccw();
                            small_holes.push(ExPolygon::new(ccw, Vec::new()));
                        } else {
                            let mut ccw = hole.clone();
                            ccw.ensure_ccw();
                            let h_ex = ExPolygon::new(ccw, Vec::new());
                            if let Ok(shrunk) = offset(
                                std::slice::from_ref(&h_ex),
                                -mm_to_nm(1.5 * sparse_pitch)?,
                                JoinType::Miter { limit: 2.0 },
                            ) && shrunk.is_empty()
                            {
                                small_holes.push(h_ex);
                            }
                        }
                    }
                }
                if !small_holes.is_empty() && !infill_here.is_empty() {
                    let clipped_holes = intersection(&union(&small_holes)?, infill_here)?;
                    if !clipped_holes.is_empty() {
                        anchored_ib =
                            union(&[anchored_ib.as_slice(), clipped_holes.as_slice()].concat())?;
                    }
                }

                let internal_solid_rem = difference(&prep.internal_solid, &anchored_ib)?;
                if !internal_solid_rem.is_empty() {
                    paths.extend(generate_rectilinear_hatch(
                        &internal_solid_rem,
                        solid_angle,
                        solid_spacing,
                        0.0,
                        false,
                        ExtrusionRole::InternalSolidInfill,
                        solid_w,
                        h,
                        solid_speed,
                        1.0,
                    )?);
                }

                if !anchored_ib.is_empty() {
                    let prev_raw_regions = idx
                        .checked_sub(1)
                        .and_then(|j| comp_layers.get(j))
                        .map(|l| l.regions.as_slice())
                        .unwrap_or(&[]);
                    let prev_solid_support = if prev_final_sparse_region.is_empty() {
                        prev_raw_regions.to_vec()
                    } else {
                        difference(prev_raw_regions, &prev_final_sparse_region)?
                    };

                    let (ib_paths, ext_mask) = generate_anchored_internal_bridges(
                        idx,
                        &anchored_ib,
                        infill_here,
                        &prev_solid_support,
                        &prev_final_sparse_paths,
                        layer_out.dominant_infill_pattern,
                        sparse_pitch,
                        solid_w,
                        sparse_w,
                        solid_spacing,
                        h,
                        config.process.bridge_speed_mm_s,
                        config.process.bridge_flow_ratio,
                    )?;
                    paths.extend(ib_paths);
                    extended_ib_mask = ext_mask;
                }
            }

            if !extended_ib_mask.is_empty() {
                layer_final_sparse_region =
                    difference(&layer_final_sparse_region, &extended_ib_mask)?;
            }
            if !prep.sparse_region.is_empty() {
                let clip_mask = if extended_ib_mask.is_empty() {
                    Vec::new()
                } else {
                    offset(
                        &extended_ib_mask,
                        mm_to_nm(-0.20 * solid_w)?,
                        JoinType::Miter { limit: 2.0 },
                    )
                    .unwrap_or_default()
                };
                let (bucket_solid, bucket_sparse) = emit_sparse_buckets_paths(
                    &prep.sparse_buckets,
                    &clip_mask,
                    idx,
                    raw.plane.z_top_mm,
                    h,
                    solid_angle,
                    solid_spacing,
                    solid_w,
                    sparse_w,
                    solid_speed,
                    config,
                )?;
                paths.extend(bucket_solid);
                layer_out.sparse_paths = bucket_sparse;
            }
        } else {
            paths.extend(layer_out.internal_solid_rem_or_full);
        }

        paths.extend(layer_out.sparse_paths.iter().cloned());
        stage4b_paths.push(paths);

        prev_final_sparse_region = layer_final_sparse_region;
        prev_final_sparse_paths = layer_out.sparse_paths;
    }

    // Stage 4C: Deterministic sequential island travel ordering & cooling flow/speed calculation.
    if progress.is_some_and(SliceProgress::is_cancelled) {
        return Err(SliceError::Cancelled);
    }
    let mut cursor_xy = (0.0_f64, 0.0_f64);
    let mut layers = Vec::with_capacity(n);
    for (idx, raw_paths) in stage4b_paths.into_iter().enumerate() {
        let Some(raw) = comp_layers.get(idx) else {
            continue;
        };
        let effective_regions = effective_for(idx);
        let h = raw.plane.height_mm;
        let ordered =
            order_layer_paths_by_island(idx, raw_paths, effective_regions, &mut cursor_xy, config);
        let mut paths = ordered;
        if let Some(oid) = object_id {
            for path in &mut paths {
                if !matches!(
                    path.role,
                    ExtrusionRole::Skirt | ExtrusionRole::Brim | ExtrusionRole::Raft
                ) {
                    path.object_id = Some(oid);
                }
            }
        }
        let (fan_percent, estimated_time_s) = apply_flow_and_cooling(idx, &mut paths, config);

        layers.push(SlicedLayer {
            index: raw.plane.index,
            z_top_mm: raw.plane.z_top_mm,
            height_mm: h,
            slice_regions: effective_regions.to_vec(),
            paths,
            fan_percent,
            estimated_time_s,
            object_id: None,
        });
    }

    smooth_outer_wall_transitions(&mut layers, config);

    if emit_adhesion {
        apply_plate_adhesion(&mut layers, config)?;
    }

    Ok(layers)
}

fn path_length_mm(path: &ExtrusionPath) -> f64 {
    let mut len = 0.0;
    for pair in path.points.windows(2) {
        if let (Some(&a), Some(&b)) = (pair.first(), pair.get(1)) {
            len += a.distance_mm(b);
        }
    }
    if path.closed
        && let (Some(&first), Some(&last)) = (path.points.first(), path.points.last())
    {
        len += last.distance_mm(first);
    }
    len
}

/// Fallback extrusion acceleration (mm/s^2) when config leaves accelerations unset.
pub const DEFAULT_EXTRUSION_ACCEL_MM_S2: f64 = 3000.0;
/// Fallback travel acceleration (mm/s^2) when config leaves travel/default acceleration unset.
pub const DEFAULT_TRAVEL_ACCEL_MM_S2: f64 = 5000.0;
/// Conservative Z-axis acceleration (mm/s^2) used for layer changes and Z-hops.
pub const DEFAULT_Z_ACCEL_MM_S2: f64 = 500.0;
/// Classical junction-deviation cornering tolerance (mm).
pub const DEFAULT_JUNCTION_DEVIATION_MM: f64 = 0.05;

/// Effective XY acceleration (mm/s^2) for extruding `role` on `layer_idx`.
pub fn effective_role_accel_mm_s2(
    layer_idx: usize,
    role: ExtrusionRole,
    config: &PrintConfig,
) -> f64 {
    let raw = if layer_idx == 0 {
        config
            .process
            .first_layer_acceleration_mm_s2
            .or(config.process.default_acceleration_mm_s2)
    } else {
        match role {
            ExtrusionRole::OuterWall | ExtrusionRole::OverhangWall => config
                .process
                .outer_wall_acceleration_mm_s2
                .or(config.process.default_acceleration_mm_s2),
            ExtrusionRole::InnerWall => config
                .process
                .inner_wall_acceleration_mm_s2
                .or(config.process.default_acceleration_mm_s2),
            _ => config.process.default_acceleration_mm_s2,
        }
    };
    raw.unwrap_or(DEFAULT_EXTRUSION_ACCEL_MM_S2).max(10.0)
}

/// Effective XY travel acceleration (mm/s^2).
pub fn effective_travel_accel_mm_s2(config: &PrintConfig) -> f64 {
    config
        .process
        .travel_acceleration_mm_s2
        .or(config.process.default_acceleration_mm_s2)
        .unwrap_or(DEFAULT_TRAVEL_ACCEL_MM_S2)
        .max(10.0)
}

/// Estimate rest-to-rest 1D trapezoidal (or triangular) move duration in seconds.
pub fn estimate_trapezoid_move_time_s(
    dist_mm: f64,
    cruise_speed_mm_s: f64,
    accel_mm_s2: f64,
) -> f64 {
    if !dist_mm.is_finite()
        || dist_mm <= 1e-9
        || !cruise_speed_mm_s.is_finite()
        || cruise_speed_mm_s <= 1e-9
    {
        return 0.0;
    }
    if !accel_mm_s2.is_finite() || accel_mm_s2 <= 1e-9 {
        return dist_mm / cruise_speed_mm_s;
    }
    let d_ramp = (cruise_speed_mm_s * cruise_speed_mm_s) / accel_mm_s2;
    if dist_mm >= d_ramp {
        dist_mm / cruise_speed_mm_s + cruise_speed_mm_s / accel_mm_s2
    } else {
        2.0 * (dist_mm / accel_mm_s2).sqrt()
    }
}

#[derive(Clone, Copy)]
struct KinSeg {
    len: f64,
    ux: f64,
    uy: f64,
    v: f64,
}

/// Estimate polyline duration (s) with junction-deviation cornering and forward/backward lookahead.
pub fn estimate_polyline_kinematic_time_s(
    pts_mm: &[(f64, f64)],
    seg_speeds_mm_s: &[f64],
    accel_mm_s2: f64,
    junction_dev_mm: f64,
) -> f64 {
    if pts_mm.len() < 2 || seg_speeds_mm_s.is_empty() {
        return 0.0;
    }
    let seg_count = pts_mm.len().saturating_sub(1).min(seg_speeds_mm_s.len());
    let mut segs: Vec<KinSeg> = Vec::with_capacity(seg_count);
    for i in 0..seg_count {
        let (Some(&a), Some(&b), Some(&spd_raw)) =
            (pts_mm.get(i), pts_mm.get(i + 1), seg_speeds_mm_s.get(i))
        else {
            continue;
        };
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy);
        if len <= 1e-9 || !len.is_finite() {
            continue;
        }
        let v = if spd_raw.is_finite() && spd_raw > 1e-6 {
            spd_raw
        } else {
            1e-3
        };
        segs.push(KinSeg {
            len,
            ux: dx / len,
            uy: dy / len,
            v,
        });
    }
    let m = segs.len();
    if m == 0 {
        return 0.0;
    }
    if !accel_mm_s2.is_finite() || accel_mm_s2 <= 1e-9 {
        return segs.iter().map(|s| s.len / s.v).sum();
    }

    let a = accel_mm_s2;
    let mut v_junc = vec![0.0_f64; m + 1];
    for k in 1..m {
        let (Some(&prev_s), Some(&cur_s)) = (segs.get(k - 1), segs.get(k)) else {
            continue;
        };
        let cos_phi = (prev_s.ux * cur_s.ux + prev_s.uy * cur_s.uy).clamp(-1.0, 1.0);
        let sin_half_alpha = (0.5 * (1.0 + cos_phi)).max(0.0).sqrt();
        let v_cap = prev_s.v.min(cur_s.v);
        let v_c = if sin_half_alpha >= 0.9999 {
            v_cap
        } else if sin_half_alpha <= 1e-4 || junction_dev_mm <= 1e-9 {
            0.0
        } else {
            ((a * junction_dev_mm * sin_half_alpha) / (1.0 - sin_half_alpha))
                .sqrt()
                .min(v_cap)
        };
        if let Some(slot) = v_junc.get_mut(k) {
            *slot = v_c;
        }
    }

    for i in 0..m {
        let Some(seg) = segs.get(i) else {
            continue;
        };
        let v0 = v_junc.get(i).copied().unwrap_or(0.0);
        let reachable = (v0 * v0 + 2.0 * a * seg.len).max(0.0).sqrt();
        if let Some(next_slot) = v_junc.get_mut(i + 1) {
            *next_slot = next_slot.min(reachable);
        }
    }
    for i in (0..m).rev() {
        let Some(seg) = segs.get(i) else {
            continue;
        };
        let v1 = v_junc.get(i + 1).copied().unwrap_or(0.0);
        let reachable = (v1 * v1 + 2.0 * a * seg.len).max(0.0).sqrt();
        if let Some(cur_slot) = v_junc.get_mut(i) {
            *cur_slot = cur_slot.min(reachable);
        }
    }

    let mut total = 0.0_f64;
    for i in 0..m {
        let Some(seg) = segs.get(i) else {
            continue;
        };
        let v = seg.v;
        let v0 = v_junc.get(i).copied().unwrap_or(0.0).min(v);
        let v1 = v_junc.get(i + 1).copied().unwrap_or(0.0).min(v);
        let d_acc = ((v * v - v0 * v0) / (2.0 * a)).max(0.0);
        let d_dec = ((v * v - v1 * v1) / (2.0 * a)).max(0.0);
        let dt = if d_acc + d_dec <= seg.len {
            ((v - v0) / a).max(0.0) + ((v - v1) / a).max(0.0) + (seg.len - d_acc - d_dec) / v
        } else {
            let v_peak = (0.5 * (2.0 * a * seg.len + v0 * v0 + v1 * v1))
                .max(v0 * v0)
                .max(v1 * v1)
                .sqrt();
            ((v_peak - v0) / a).max(0.0) + ((v_peak - v1) / a).max(0.0)
        };
        total += dt;
    }
    total
}

fn estimate_path_kinematic_time_s(
    layer_idx: usize,
    path: &ExtrusionPath,
    config: &PrintConfig,
) -> f64 {
    if path.points.len() < 2 {
        return 0.0;
    }
    let n = path.points.len();
    let seg_count = if path.closed { n } else { n.saturating_sub(1) };
    let mut pts_mm = Vec::with_capacity(seg_count + 1);
    for pt in &path.points {
        pts_mm.push(pt.to_mm());
    }
    if path.closed
        && let Some(&first) = path.points.first()
    {
        pts_mm.push(first.to_mm());
    }

    let max_vol_flow = config.filament.max_volumetric_speed_mm3_s;
    let fil_flow = config.filament.flow_ratio.max(0.001);
    let flow = path.flow_ratio.max(0.001) * fil_flow;
    let var_w = path.has_variable_width() && max_vol_flow.is_finite() && max_vol_flow > 0.0;
    let mut speeds = Vec::with_capacity(seg_count);
    for si in 0..seg_count {
        let s = if var_w {
            let sw = path.segment_width_mm(si);
            let sarea = bead_area_mm2(sw, path.height_mm) * flow;
            if sarea > 1e-9 {
                path.speed_mm_s.min(max_vol_flow / sarea)
            } else {
                path.speed_mm_s
            }
        } else {
            path.speed_mm_s
        };
        speeds.push(s.max(1e-3));
    }

    let accel = effective_role_accel_mm_s2(layer_idx, path.role, config);
    estimate_polyline_kinematic_time_s(&pts_mm, &speeds, accel, DEFAULT_JUNCTION_DEVIATION_MM)
}

fn compute_layer_timing_s(
    layer_idx: usize,
    paths: &[ExtrusionPath],
    config: &PrintConfig,
) -> (f64, f64) {
    let travel_speed = config.machine.travel_speed_mm_s.max(1e-6);
    let travel_accel = effective_travel_accel_mm_s2(config);
    let mut extrusion_time_s = 0.0;
    let mut travel_time_s = 0.0;
    let mut prev_end: Option<Point2> = None;

    for path in paths {
        extrusion_time_s += estimate_path_kinematic_time_s(layer_idx, path, config);
        if let Some(&start) = path.points.first() {
            if let Some(prev) = prev_end {
                travel_time_s += estimate_trapezoid_move_time_s(
                    prev.distance_mm(start),
                    travel_speed,
                    travel_accel,
                );
            }
            prev_end = if path.closed {
                Some(start)
            } else {
                path.points.last().copied()
            };
        }
    }
    (extrusion_time_s, travel_time_s)
}

fn recompute_layer_time_s(layer_idx: usize, paths: &[ExtrusionPath], config: &PrintConfig) -> f64 {
    let (ext_s, travel_s) = compute_layer_timing_s(layer_idx, paths, config);
    ext_s + travel_s
}

fn apply_flow_and_cooling(
    layer_idx: usize,
    paths: &mut [ExtrusionPath],
    config: &PrintConfig,
) -> (u8, f64) {
    let max_vol_flow = config.filament.max_volumetric_speed_mm3_s;
    let fil_flow = config.filament.flow_ratio.max(0.001);
    for path in paths.iter_mut() {
        let min_w = path.min_width_mm();
        let eff_area = bead_area_mm2(min_w, path.height_mm) * path.flow_ratio.max(0.001) * fil_flow;
        if eff_area > 1e-9 && max_vol_flow.is_finite() && max_vol_flow > 0.0 {
            path.speed_mm_s = path.speed_mm_s.min(max_vol_flow / eff_area);
        }
    }
    let (extrusion_time_s, travel_time_s) = compute_layer_timing_s(layer_idx, paths, config);

    let raw_time_s = extrusion_time_s + travel_time_s;
    let disable_first = config.filament.disable_fan_first_layers as usize;
    let full_layer = config.filament.full_fan_speed_layer as usize;
    let min_fan = config.filament.fan_min_percent as f64;
    let max_fan = config.filament.fan_max_percent as f64;

    let base_fan_pct = if layer_idx < disable_first {
        0.0
    } else if full_layer <= disable_first || layer_idx >= full_layer {
        min_fan
    } else {
        let span = (full_layer - disable_first + 1) as f64;
        let step = (layer_idx - disable_first + 1) as f64;
        min_fan * (step / span)
    };

    let mut fan_pct = base_fan_pct;
    let target = config.filament.slow_down_layer_time_s;
    if layer_idx >= disable_first && target > 0.0 && raw_time_s > 1e-6 && raw_time_s < target {
        let t = ((target - raw_time_s) / target).clamp(0.0, 1.0);
        fan_pct = base_fan_pct + t * (max_fan - base_fan_pct).max(0.0);

        let needed_ext = (target - travel_time_s).max(extrusion_time_s);
        if needed_ext > extrusion_time_s + 1e-9 {
            for _ in 0..3 {
                let cur_ext_time: f64 = paths
                    .iter()
                    .map(|p| estimate_path_kinematic_time_s(layer_idx, p, config))
                    .sum();
                if cur_ext_time >= needed_ext * 0.99 || cur_ext_time <= 1e-9 {
                    break;
                }
                let scale = (cur_ext_time / needed_ext).clamp(0.0, 0.999);
                let mut any_changed = false;
                for path in paths.iter_mut() {
                    let floor_speed = config
                        .filament
                        .slow_down_min_speed_mm_s
                        .min(path.speed_mm_s);
                    let next_s = (path.speed_mm_s * scale).max(floor_speed);
                    if (next_s - path.speed_mm_s).abs() > 1e-6 {
                        path.speed_mm_s = next_s;
                        any_changed = true;
                    }
                }
                if !any_changed {
                    break;
                }
            }
        }
    }

    let base_fan_u8 = fan_pct.round().clamp(0.0, 100.0) as u8;
    let boost_fan = config.filament.bridge_fan_percent;
    for path in paths.iter_mut() {
        if layer_idx >= disable_first
            && boost_fan > base_fan_u8
            && matches!(
                path.role,
                ExtrusionRole::Bridge | ExtrusionRole::InternalBridge | ExtrusionRole::OverhangWall
            )
        {
            path.fan_percent = Some(boost_fan);
        } else {
            path.fan_percent = None;
        }
    }

    let final_ext_time_s: f64 = paths
        .iter()
        .map(|p| estimate_path_kinematic_time_s(layer_idx, p, config))
        .sum();
    (base_fan_u8, final_ext_time_s + travel_time_s)
}

/// Smooth abrupt cross-layer outer-wall speed and fan jumps across floor/shelf transitions.
fn smooth_outer_wall_transitions(layers: &mut [SlicedLayer], config: &PrintConfig) {
    const MAX_FAN_STEP: u8 = 10;
    let n = layers.len();
    if !config.process.outer_wall_speed_smoothing || n < 3 {
        return;
    }

    let max_step = config.process.outer_wall_max_speed_step_mm_s.max(1.0);
    let small_cutoff = if config.process.small_perimeter_threshold_mm > 0.0
        && config.process.small_perimeter_speed_mm_s.is_some()
    {
        TAU * config.process.small_perimeter_threshold_mm + 1e-6
    } else {
        0.0
    };

    let mut v_outer: Vec<Option<f64>> = vec![None; n];
    for i in 1..n {
        let Some(layer) = layers.get(i) else {
            continue;
        };
        let mut best_large: Option<f64> = None;
        let mut best_any: Option<f64> = None;
        for p in &layer.paths {
            if p.role != ExtrusionRole::OuterWall {
                continue;
            }
            best_any = Some(best_any.map_or(p.speed_mm_s, |b| b.max(p.speed_mm_s)));
            let is_small = small_cutoff > 0.0 && p.closed && path_length_mm(p) <= small_cutoff;
            if !is_small {
                best_large = Some(best_large.map_or(p.speed_mm_s, |b| b.max(p.speed_mm_s)));
            }
        }
        if let Some(slot) = v_outer.get_mut(i) {
            *slot = best_large.or(best_any);
        }
    }

    let mut v_cap = v_outer;
    for i in 2..n {
        let prev = v_cap.get(i - 1).copied().flatten();
        if let (Some(cur), Some(pv)) = (v_cap.get_mut(i).and_then(|s| s.as_mut()), prev) {
            *cur = cur.min(pv + max_step);
        }
    }
    for i in (1..n - 1).rev() {
        let next = v_cap.get(i + 1).copied().flatten();
        if let (Some(cur), Some(nv)) = (v_cap.get_mut(i).and_then(|s| s.as_mut()), next) {
            *cur = cur.min(nv + max_step);
        }
    }

    let disable_first = (config.filament.disable_fan_first_layers as usize).max(1);
    let fan_max = config.filament.fan_max_percent;
    let mut fan_smooth: Vec<u8> = layers.iter().map(|l| l.fan_percent).collect();
    if disable_first < n {
        for i in (disable_first + 1)..n {
            let prev = fan_smooth.get(i - 1).copied().unwrap_or(0);
            if let Some(slot) = fan_smooth.get_mut(i) {
                *slot = (*slot).max(prev.saturating_sub(MAX_FAN_STEP)).min(fan_max);
            }
        }
        for i in (disable_first..n - 1).rev() {
            let next = fan_smooth.get(i + 1).copied().unwrap_or(0);
            if let Some(slot) = fan_smooth.get_mut(i) {
                *slot = (*slot).max(next.saturating_sub(MAX_FAN_STEP)).min(fan_max);
            }
        }
    }

    let boost_fan = config.filament.bridge_fan_percent;
    for i in 1..n {
        let Some(layer) = layers.get_mut(i) else {
            continue;
        };
        let mut speed_changed = false;
        if let Some(cap) = v_cap.get(i).copied().flatten() {
            for p in &mut layer.paths {
                if p.role == ExtrusionRole::OuterWall && p.speed_mm_s > cap + 1e-6 {
                    p.speed_mm_s = cap;
                    speed_changed = true;
                }
            }
        }
        let target_fan = fan_smooth.get(i).copied().unwrap_or(layer.fan_percent);
        if target_fan != layer.fan_percent {
            layer.fan_percent = target_fan;
            if boost_fan <= target_fan {
                for p in &mut layer.paths {
                    p.fan_percent = None;
                }
            }
        }
        if speed_changed {
            layer.estimated_time_s = recompute_layer_time_s(layer.index, &layer.paths, config);
        }
    }
}

fn is_midair_bridge_segment(bridge_wall_mask: &MaskClipIndex, a: Point2, b: Point2) -> bool {
    let ax = a.x as f64;
    let ay = a.y as f64;
    let dx = (b.x as f64) - ax;
    let dy = (b.y as f64) - ay;
    for t in [0.25, 0.5, 0.75] {
        let pt = Point2::new((ax + t * dx).round() as i64, (ay + t * dy).round() as i64);
        if bridge_wall_mask.contains_point(pt) {
            return false;
        }
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn flush_split_wall_segment(
    active_role: Option<(ExtrusionRole, f64, f64)>,
    active_pts: &mut Vec<Point2>,
    active_widths: &mut Vec<f64>,
    has_var_w: bool,
    base_width_mm: f64,
    height_mm: f64,
    out: &mut Vec<ExtrusionPath>,
) {
    if let Some((prev_role, prev_speed, prev_flow)) = active_role
        && active_pts.len() >= 2
    {
        let pts = std::mem::take(active_pts);
        let ws = std::mem::take(active_widths);
        let mean_w = if has_var_w && !ws.is_empty() {
            ws.iter().sum::<f64>() / (ws.len() as f64)
        } else {
            base_width_mm
        };
        let pw = if has_var_w && ws.len() == pts.len() {
            ws
        } else {
            Vec::new()
        };
        out.push(ExtrusionPath {
            role: prev_role,
            width_mm: mean_w,
            point_widths_mm: pw,
            height_mm,
            speed_mm_s: prev_speed,
            flow_ratio: prev_flow,
            points: pts,
            closed: false,
            object_id: None,
            fan_percent: None,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        });
    } else {
        active_pts.clear();
        active_widths.clear();
    }
}

struct SplitWallPiece {
    t: f64,
    role: ExtrusionRole,
    speed: f64,
    flow: f64,
    p0: Point2,
    w0: f64,
    p1: Point2,
    w1: f64,
}

struct ProgressiveOverhangMasks {
    m10: MaskClipIndex,
    m25: MaskClipIndex,
    m50: MaskClipIndex,
    m75: MaskClipIndex,
}

fn build_progressive_overhang_masks(
    below: &[ExPolygon],
    outer_w: f64,
) -> Result<ProgressiveOverhangMasks, SliceError> {
    let join = JoinType::Miter { limit: 2.0 };
    let make_idx = |delta_mm: f64| -> Result<MaskClipIndex, SliceError> {
        let polys = if delta_mm.abs() <= 1e-4 {
            below.to_vec()
        } else {
            offset(below, mm_to_nm(delta_mm)?, join)?
        };
        Ok(MaskClipIndex::from_regions(&polys))
    };
    Ok(ProgressiveOverhangMasks {
        m10: make_idx(-0.40 * outer_w + 0.015)?,
        m25: make_idx(-0.25 * outer_w + 0.015)?,
        m50: make_idx(0.015)?,
        m75: make_idx(0.25 * outer_w + 0.015)?,
    })
}

fn refine_subsegment_with_mask(
    segs: Vec<(Point2, Point2, bool)>,
    mask: &MaskClipIndex,
) -> Vec<(Point2, Point2, bool)> {
    let mut out = Vec::new();
    for (p0, p1, _prev_inside) in segs {
        for (sa, sb, inside) in mask.split_segment(p0, p1) {
            if sa.distance_mm(sb) > 1e-6 {
                out.push((sa, sb, inside));
            }
        }
    }
    out
}

struct ProgressiveOverhangContext<'a> {
    masks: ProgressiveOverhangMasks,
    outer_support: &'a MaskClipIndex,
    bridge_mask: &'a MaskClipIndex,
    bridge_wall_speed: f64,
}

fn split_outer_edge_progressive(
    a: Point2,
    b: Point2,
    nominal_speed: f64,
    nominal_flow: f64,
    ctx: &ProgressiveOverhangContext<'_>,
    config: &PrintConfig,
) -> Vec<(Point2, Point2, ExtrusionRole, f64, f64)> {
    let s1 = config.process.overhang_1_4_speed_mm_s;
    let s2 = config.process.overhang_2_4_speed_mm_s;
    let s3 = config.process.overhang_speed_mm_s;
    let s4 = config.process.overhang_4_4_speed_mm_s;
    let bridge_flow = config.process.bridge_flow_ratio;
    let prog = &ctx.masks;
    let outer_support_mask = ctx.outer_support;
    let bridge_mask_idx = ctx.bridge_mask;
    let bridge_wall_speed = ctx.bridge_wall_speed;

    let band4_speed = s4.unwrap_or(s3);
    let band2_speed = s2.unwrap_or_else(|| s1.unwrap_or(nominal_speed));
    let band1_speed = s1.unwrap_or(nominal_speed);

    let mut out = Vec::new();
    for (p0, p1, in_m10) in prog.m10.split_segment(a, b) {
        if p0.distance_mm(p1) <= 1e-6 {
            continue;
        }
        if in_m10 {
            out.push((
                p0,
                p1,
                ExtrusionRole::OuterWall,
                nominal_speed,
                nominal_flow,
            ));
            continue;
        }
        for (q0, q1, in_m25) in refine_subsegment_with_mask(vec![(p0, p1, false)], &prog.m25) {
            if in_m25 {
                let is_supported = outer_support_mask
                    .split_segment(q0, q1)
                    .into_iter()
                    .all(|(_, _, sup)| sup);
                let (role, spd) = if let Some(sp) = s1 {
                    (ExtrusionRole::OverhangWall, sp.min(nominal_speed))
                } else if !is_supported {
                    (ExtrusionRole::OverhangWall, s3)
                } else {
                    (ExtrusionRole::OuterWall, band1_speed)
                };
                out.push((q0, q1, role, spd, nominal_flow));
                continue;
            }
            for (r0, r1, in_m50) in refine_subsegment_with_mask(vec![(q0, q1, false)], &prog.m50) {
                if in_m50 {
                    let is_supported = outer_support_mask
                        .split_segment(r0, r1)
                        .into_iter()
                        .all(|(_, _, sup)| sup);
                    let (role, spd) = if let Some(sp) = s2 {
                        (ExtrusionRole::OverhangWall, sp.min(nominal_speed))
                    } else if !is_supported {
                        (ExtrusionRole::OverhangWall, s3)
                    } else {
                        (ExtrusionRole::OuterWall, band2_speed)
                    };
                    out.push((r0, r1, role, spd, nominal_flow));
                    continue;
                }
                for (u0, u1, in_m75) in
                    refine_subsegment_with_mask(vec![(r0, r1, false)], &prog.m75)
                {
                    if in_m75 {
                        out.push((
                            u0,
                            u1,
                            ExtrusionRole::OverhangWall,
                            s3.min(nominal_speed),
                            nominal_flow,
                        ));
                        continue;
                    }
                    for (v0, v1, in_bridge) in
                        refine_subsegment_with_mask(vec![(u0, u1, false)], bridge_mask_idx)
                    {
                        if in_bridge {
                            out.push((
                                v0,
                                v1,
                                ExtrusionRole::OverhangWall,
                                band4_speed.min(nominal_speed),
                                nominal_flow,
                            ));
                        } else {
                            out.push((
                                v0,
                                v1,
                                ExtrusionRole::OverhangWall,
                                bridge_wall_speed.min(band4_speed),
                                bridge_flow,
                            ));
                        }
                    }
                }
            }
        }
    }
    out
}

fn split_overhang_wall_paths(
    walls: &[ExtrusionPath],
    below: &[ExPolygon],
    layer_height_mm: f64,
    config: &PrintConfig,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    let outer_margin_mm = layer_height_mm
        * config.process.overhang_threshold_deg.to_radians().tan()
        - 0.5 * config.process.outer_wall_width_mm
        + 0.015;
    let outer_support_mask = if outer_margin_mm.abs() <= 1e-4 {
        below.to_vec()
    } else {
        offset(
            below,
            mm_to_nm(outer_margin_mm)?,
            JoinType::Miter { limit: 2.0 },
        )?
    };
    let inner_support_mask = offset(below, mm_to_nm(0.015)?, JoinType::Miter { limit: 2.0 })?;
    let bridge_margin_mm = 0.5 * config.process.outer_wall_width_mm - 0.015;
    let bridge_wall_mask = if bridge_margin_mm.abs() <= 1e-4 {
        below.to_vec()
    } else {
        offset(
            below,
            mm_to_nm(bridge_margin_mm)?,
            JoinType::Miter { limit: 2.0 },
        )?
    };
    let bridge_wall_speed = config
        .process
        .overhang_speed_mm_s
        .min(config.process.bridge_speed_mm_s);
    let bridge_flow = config.process.bridge_flow_ratio;

    let outer_mask_idx = MaskClipIndex::from_regions(&outer_support_mask);
    let inner_mask_idx = MaskClipIndex::from_regions(&inner_support_mask);
    let bridge_mask_idx = MaskClipIndex::from_regions(&bridge_wall_mask);
    let has_progressive = config.process.overhang_1_4_speed_mm_s.is_some()
        || config.process.overhang_2_4_speed_mm_s.is_some()
        || config.process.overhang_4_4_speed_mm_s.is_some();
    let progressive_ctx = if has_progressive {
        Some(ProgressiveOverhangContext {
            masks: build_progressive_overhang_masks(below, config.process.outer_wall_width_mm)?,
            outer_support: &outer_mask_idx,
            bridge_mask: &bridge_mask_idx,
            bridge_wall_speed,
        })
    } else {
        None
    };

    let mut out = Vec::with_capacity(walls.len());
    for path in walls {
        if !matches!(
            path.role,
            ExtrusionRole::OuterWall | ExtrusionRole::InnerWall
        ) || path.points.len() < 2
            || (path.closed && path.points.len() < 3)
        {
            out.push(path.clone());
            continue;
        }

        let is_inner = path.role == ExtrusionRole::InnerWall;
        let support_mask: &MaskClipIndex = if is_inner {
            &inner_mask_idx
        } else {
            &outer_mask_idx
        };
        let supported_role = path.role;

        let n = path.points.len();
        let edge_count = if path.closed { n } else { n.saturating_sub(1) };
        let has_var_w = path.has_variable_width();
        let mut active_role: Option<(ExtrusionRole, f64, f64)> = None;
        let mut active_pts: Vec<Point2> = Vec::new();
        let mut active_widths: Vec<f64> = Vec::new();
        let mut split_out: Vec<ExtrusionPath> = Vec::new();
        let mut any_overhang = false;

        for i in 0..edge_count {
            let (Some(&a), Some(&b)) = (path.points.get(i), path.points.get((i + 1) % n)) else {
                continue;
            };
            if a == b {
                continue;
            }
            let wa = path.vertex_width_mm(i);
            let wb = path.vertex_width_mm((i + 1) % n);
            let (ax, ay) = a.to_mm();
            let (bx, by) = b.to_mm();
            let edx = bx - ax;
            let edy = by - ay;
            let elen2 = edx * edx + edy * edy;
            if elen2 <= 1e-12 {
                continue;
            }

            let mut edge_pieces: Vec<SplitWallPiece> = Vec::new();
            if !is_inner && let Some(prog_ctx) = progressive_ctx.as_ref() {
                for (sp0, sp1, role, speed, flow) in split_outer_edge_progressive(
                    a,
                    b,
                    path.speed_mm_s,
                    path.flow_ratio,
                    prog_ctx,
                    config,
                ) {
                    if role == ExtrusionRole::OverhangWall {
                        any_overhang = true;
                    }
                    let (p0x, p0y) = sp0.to_mm();
                    let (p1x, p1y) = sp1.to_mm();
                    let t0 = (((p0x - ax) * edx + (p0y - ay) * edy) / elen2).clamp(0.0, 1.0);
                    let t1 = (((p1x - ax) * edx + (p1y - ay) * edy) / elen2).clamp(0.0, 1.0);
                    let w0 = wa + t0 * (wb - wa);
                    let w1 = wa + t1 * (wb - wa);
                    let (ta, pa, w_pa, pb, w_pb) = if t1 < t0 {
                        (t1, sp1, w1, sp0, w0)
                    } else {
                        (t0, sp0, w0, sp1, w1)
                    };
                    edge_pieces.push(SplitWallPiece {
                        t: ta,
                        role,
                        speed,
                        flow,
                        p0: pa,
                        w0: w_pa,
                        p1: pb,
                        w1: w_pb,
                    });
                }
            } else {
                let split_pieces = support_mask.split_segment(a, b);
                edge_pieces.reserve(split_pieces.len());
                for (sp0, sp1, is_supported) in split_pieces {
                    if sp0.distance_mm(sp1) <= 1e-6 {
                        continue;
                    }
                    let (role, speed, flow) = if is_supported {
                        (supported_role, path.speed_mm_s, path.flow_ratio)
                    } else {
                        any_overhang = true;
                        if is_inner || is_midair_bridge_segment(&bridge_mask_idx, sp0, sp1) {
                            (ExtrusionRole::OverhangWall, bridge_wall_speed, bridge_flow)
                        } else {
                            (
                                ExtrusionRole::OverhangWall,
                                config.process.overhang_speed_mm_s,
                                path.flow_ratio,
                            )
                        }
                    };
                    let (p0x, p0y) = sp0.to_mm();
                    let (p1x, p1y) = sp1.to_mm();
                    let t0 = (((p0x - ax) * edx + (p0y - ay) * edy) / elen2).clamp(0.0, 1.0);
                    let t1 = (((p1x - ax) * edx + (p1y - ay) * edy) / elen2).clamp(0.0, 1.0);
                    let w0 = wa + t0 * (wb - wa);
                    let w1 = wa + t1 * (wb - wa);
                    let (ta, pa, w_pa, pb, w_pb) = if t1 < t0 {
                        (t1, sp1, w1, sp0, w0)
                    } else {
                        (t0, sp0, w0, sp1, w1)
                    };
                    edge_pieces.push(SplitWallPiece {
                        t: ta,
                        role,
                        speed,
                        flow,
                        p0: pa,
                        w0: w_pa,
                        p1: pb,
                        w1: w_pb,
                    });
                }
            }
            edge_pieces.sort_by(|x, y| x.t.total_cmp(&y.t));

            for piece in edge_pieces {
                let can_extend = active_role.is_some_and(|(r, s, f)| {
                    r == piece.role
                        && (s - piece.speed).abs() <= 1e-6
                        && (f - piece.flow).abs() <= 1e-6
                }) && active_pts
                    .last()
                    .is_some_and(|&lp| lp.distance_mm(piece.p0) <= 1e-3);
                if can_extend {
                    if active_pts
                        .last()
                        .is_none_or(|&lp| lp.distance_mm(piece.p0) > 1e-6)
                    {
                        active_pts.push(piece.p0);
                        active_widths.push(piece.w0);
                    }
                    active_pts.push(piece.p1);
                    active_widths.push(piece.w1);
                } else {
                    flush_split_wall_segment(
                        active_role,
                        &mut active_pts,
                        &mut active_widths,
                        has_var_w,
                        path.width_mm,
                        path.height_mm,
                        &mut split_out,
                    );
                    active_role = Some((piece.role, piece.speed, piece.flow));
                    active_pts = vec![piece.p0, piece.p1];
                    active_widths = vec![piece.w0, piece.w1];
                }
            }
        }

        if !any_overhang {
            out.push(path.clone());
            continue;
        }
        flush_split_wall_segment(
            active_role,
            &mut active_pts,
            &mut active_widths,
            has_var_w,
            path.width_mm,
            path.height_mm,
            &mut split_out,
        );
        if path.closed
            && split_out.len() >= 2
            && let (Some(first), Some(last)) = (split_out.first(), split_out.last())
            && first.role == last.role
            && (first.speed_mm_s - last.speed_mm_s).abs() <= 1e-6
            && (first.flow_ratio - last.flow_ratio).abs() <= 1e-6
            && last
                .points
                .last()
                .zip(first.points.first())
                .is_some_and(|(a, b)| a.distance_mm(*b) <= 1e-3)
        {
            let first = split_out.remove(0);
            if let Some(last) = split_out.last_mut() {
                last.points.extend(first.points.iter().skip(1).copied());
                if !last.point_widths_mm.is_empty() && !first.point_widths_mm.is_empty() {
                    last.point_widths_mm
                        .extend(first.point_widths_mm.iter().skip(1).copied());
                }
            }
        }
        anchor_bridge_wall_landings(
            &mut split_out,
            path.closed,
            supported_role,
            bridge_wall_speed,
            bridge_flow,
        );
        if path.closed
            && let Some(first_sup) = split_out.iter().position(|p| p.role == supported_role)
            && first_sup > 0
        {
            split_out.rotate_left(first_sup);
        }
        out.extend(split_out);
    }

    Ok(out)
}

fn join_touching_open_paths(dst: &mut ExtrusionPath, addition: &ExtrusionPath, prepend: bool) {
    let has_var = !dst.point_widths_mm.is_empty() || !addition.point_widths_mm.is_empty();
    let expand_widths = |p: &ExtrusionPath| -> Vec<f64> {
        if !p.point_widths_mm.is_empty() && p.point_widths_mm.len() == p.points.len() {
            p.point_widths_mm.clone()
        } else {
            vec![p.width_mm; p.points.len()]
        }
    };
    if prepend {
        let mut pts = addition.points.clone();
        if pts
            .last()
            .zip(dst.points.first())
            .is_some_and(|(a, b)| a.distance_mm(*b) <= 1e-4)
        {
            pts.pop();
        }
        let add_len = pts.len();
        pts.append(&mut dst.points);
        dst.points = pts;
        if has_var {
            let mut ws = expand_widths(addition);
            ws.truncate(add_len);
            ws.extend(expand_widths(dst));
            if ws.len() == dst.points.len() && !ws.is_empty() {
                dst.width_mm = ws.iter().sum::<f64>() / (ws.len() as f64);
                dst.point_widths_mm = ws;
            }
        }
    } else {
        let skip = usize::from(
            dst.points
                .last()
                .zip(addition.points.first())
                .is_some_and(|(a, b)| a.distance_mm(*b) <= 1e-4),
        );
        if has_var {
            let mut ws = expand_widths(dst);
            let add_ws = expand_widths(addition);
            ws.extend(add_ws.into_iter().skip(skip));
            dst.points
                .extend(addition.points.iter().skip(skip).copied());
            if ws.len() == dst.points.len() && !ws.is_empty() {
                dst.width_mm = ws.iter().sum::<f64>() / (ws.len() as f64);
                dst.point_widths_mm = ws;
            }
        } else {
            dst.points
                .extend(addition.points.iter().skip(skip).copied());
        }
    }
}

fn split_open_path_at_dist(
    path: &ExtrusionPath,
    dist_from_start_mm: f64,
) -> Option<(ExtrusionPath, ExtrusionPath)> {
    if path.closed || path.points.len() < 2 || dist_from_start_mm <= 0.0 {
        return None;
    }
    let has_var =
        !path.point_widths_mm.is_empty() && path.point_widths_mm.len() == path.points.len();
    let mut acc = 0.0_f64;
    for i in 0..path.points.len().saturating_sub(1) {
        let (Some(&a), Some(&b)) = (path.points.get(i), path.points.get(i + 1)) else {
            continue;
        };
        let seg_len = a.distance_mm(b);
        if acc + seg_len + 1e-9 >= dist_from_start_mm {
            let rem = (dist_from_start_mm - acc).clamp(0.0, seg_len);
            let t = if seg_len > 1e-9 { rem / seg_len } else { 0.0 };
            let split_pt = if t <= 1e-6 {
                a
            } else if t >= 1.0 - 1e-6 {
                b
            } else {
                let (ax, ay) = a.to_mm();
                let (bx, by) = b.to_mm();
                Point2::from_mm(ax + t * (bx - ax), ay + t * (by - ay)).ok()?
            };
            let split_w = if has_var {
                let wa = path.vertex_width_mm(i);
                let wb = path.vertex_width_mm(i + 1);
                wa + t * (wb - wa)
            } else {
                path.width_mm
            };

            let mut left_pts: Vec<Point2> = path.points.iter().take(i + 1).copied().collect();
            let mut left_ws: Vec<f64> = if has_var {
                path.point_widths_mm.iter().take(i + 1).copied().collect()
            } else {
                Vec::new()
            };
            if left_pts
                .last()
                .is_none_or(|&lp| lp.distance_mm(split_pt) > 1e-6)
            {
                left_pts.push(split_pt);
                if has_var {
                    left_ws.push(split_w);
                }
            }

            let mut right_pts = Vec::new();
            let mut right_ws = Vec::new();
            if split_pt.distance_mm(b) > 1e-6 {
                right_pts.push(split_pt);
                if has_var {
                    right_ws.push(split_w);
                }
            }
            right_pts.extend(path.points.iter().skip(i + 1).copied());
            if has_var {
                right_ws.extend(path.point_widths_mm.iter().skip(i + 1).copied());
            }

            if left_pts.len() < 2 || right_pts.len() < 2 {
                return None;
            }
            let make_sub = |pts: Vec<Point2>, ws: Vec<f64>| -> ExtrusionPath {
                let mean_w = if has_var && !ws.is_empty() {
                    ws.iter().sum::<f64>() / (ws.len() as f64)
                } else {
                    path.width_mm
                };
                ExtrusionPath {
                    role: path.role,
                    width_mm: mean_w,
                    point_widths_mm: ws,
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
                }
            };
            let left = make_sub(left_pts, left_ws);
            let right = make_sub(right_pts, right_ws);
            if path_length_mm(&left) < 1e-4 || path_length_mm(&right) < 1e-4 {
                return None;
            }
            return Some((left, right));
        }
        acc += seg_len;
    }
    None
}

/// Absorb tiny overhang transition slivers into adjacent mid-air bridge walls and extend
/// slow anchor lead-in / lead-out segments onto adjacent supported wall shoulders.
fn anchor_bridge_wall_landings(
    split_out: &mut Vec<ExtrusionPath>,
    is_closed: bool,
    supported_role: ExtrusionRole,
    bridge_wall_speed: f64,
    bridge_flow: f64,
) {
    if split_out.len() < 2 {
        return;
    }
    let is_midair = |p: &ExtrusionPath| -> bool {
        p.role == ExtrusionRole::OverhangWall
            && (p.speed_mm_s - bridge_wall_speed).abs() <= 1e-5
            && (p.flow_ratio - bridge_flow).abs() <= 1e-5
            && path_length_mm(p) >= 2.0 * p.width_mm
    };

    // 1. Absorb tiny overhang transition slivers touching a mid-air bridge wall.
    for _ in 0..split_out.len() {
        let len = split_out.len();
        let mut changed = false;
        let mut idx = 0usize;
        while idx < len {
            let Some(cur) = split_out.get(idx) else {
                break;
            };
            if !is_midair(cur) {
                idx += 1;
                continue;
            }
            let cur_start = cur.points.first().copied();
            let cur_end = cur.points.last().copied();
            let prev_idx = if idx > 0 {
                Some(idx - 1)
            } else if is_closed && len >= 2 {
                Some(len - 1)
            } else {
                None
            };
            if let Some(pi) = prev_idx
                && pi != idx
                && let Some(prev) = split_out.get(pi)
                && prev.role == ExtrusionRole::OverhangWall
                && !is_midair(prev)
                && path_length_mm(prev) <= 0.6 * cur.width_mm
                && prev
                    .points
                    .last()
                    .zip(cur_start)
                    .is_some_and(|(a, b)| a.distance_mm(b) <= 1e-3)
            {
                let sliver = split_out.remove(pi);
                let target_idx = if pi < idx { idx - 1 } else { idx };
                if let Some(target) = split_out.get_mut(target_idx) {
                    join_touching_open_paths(target, &sliver, true);
                }
                changed = true;
                break;
            }
            let next_idx = if idx + 1 < len {
                Some(idx + 1)
            } else if is_closed && len >= 2 {
                Some(0)
            } else {
                None
            };
            if let Some(ni) = next_idx
                && ni != idx
                && let Some(next) = split_out.get(ni)
                && next.role == ExtrusionRole::OverhangWall
                && !is_midair(next)
                && path_length_mm(next) <= 0.6 * cur.width_mm
                && cur_end
                    .zip(next.points.first().copied())
                    .is_some_and(|(a, b)| a.distance_mm(b) <= 1e-3)
            {
                let sliver = split_out.remove(ni);
                let target_idx = if ni < idx { idx - 1 } else { idx };
                if let Some(target) = split_out.get_mut(target_idx) {
                    join_touching_open_paths(target, &sliver, false);
                }
                changed = true;
                break;
            }
            idx += 1;
        }
        if !changed {
            break;
        }
    }

    // 2. Extend slow anchor lead-in / lead-out segments onto adjacent supported walls.
    let len = split_out.len();
    if len < 2 {
        return;
    }
    let bridge_flags: Vec<bool> = split_out.iter().map(is_midair).collect();
    let mut need_end_anchor = vec![false; len];
    let mut need_start_anchor = vec![false; len];

    for (bi, &is_b) in bridge_flags.iter().enumerate() {
        if !is_b {
            continue;
        }
        let Some(b_path) = split_out.get(bi) else {
            continue;
        };
        let b_start = b_path.points.first().copied();
        let b_end = b_path.points.last().copied();
        let prev_i = if bi > 0 {
            Some(bi - 1)
        } else if is_closed {
            Some(len - 1)
        } else {
            None
        };
        if let Some(pi) = prev_i
            && pi != bi
            && let Some(prev) = split_out.get(pi)
            && prev.role == supported_role
            && prev
                .points
                .last()
                .zip(b_start)
                .is_some_and(|(a, b)| a.distance_mm(b) <= 1e-3)
            && let Some(slot) = need_end_anchor.get_mut(pi)
        {
            *slot = true;
        }
        let next_i = if bi + 1 < len {
            Some(bi + 1)
        } else if is_closed {
            Some(0)
        } else {
            None
        };
        if let Some(ni) = next_i
            && ni != bi
            && let Some(next) = split_out.get(ni)
            && next.role == supported_role
            && b_end
                .zip(next.points.first().copied())
                .is_some_and(|(a, b)| a.distance_mm(b) <= 1e-3)
            && let Some(slot) = need_start_anchor.get_mut(ni)
        {
            *slot = true;
        }
    }

    let taken = std::mem::take(split_out);
    let mut anchored = Vec::with_capacity(taken.len() + 4);
    for (idx, piece) in taken.into_iter().enumerate() {
        let trim_start = need_start_anchor.get(idx).copied().unwrap_or(false);
        let trim_end = need_end_anchor.get(idx).copied().unwrap_or(false);
        if (!trim_start && !trim_end) || piece.closed || piece.role != supported_role {
            anchored.push(piece);
            continue;
        }
        let total_len = path_length_mm(&piece);
        let anchor_target = (1.5 * piece.width_mm).min(0.35 * total_len);
        if total_len <= 0.5 * piece.width_mm || anchor_target < 0.1 * piece.width_mm {
            anchored.push(piece);
            continue;
        }
        let anchor_speed = bridge_wall_speed.min(piece.speed_mm_s);
        let mut work = piece;
        if trim_start
            && let Some((mut lead_out, rest)) = split_open_path_at_dist(&work, anchor_target)
        {
            lead_out.role = ExtrusionRole::OverhangWall;
            lead_out.speed_mm_s = anchor_speed;
            anchored.push(lead_out);
            work = rest;
        }
        if trim_end {
            let rem_len = path_length_mm(&work);
            let split_at = rem_len - anchor_target;
            if rem_len > anchor_target + 0.1 * work.width_mm
                && split_at >= 0.1 * work.width_mm
                && let Some((kept, mut lead_in)) = split_open_path_at_dist(&work, split_at)
            {
                anchored.push(kept);
                lead_in.role = ExtrusionRole::OverhangWall;
                lead_in.speed_mm_s = anchor_speed;
                anchored.push(lead_in);
                continue;
            }
        }
        anchored.push(work);
    }
    *split_out = anchored;
}

fn polygon_centroid(poly: &Polygon) -> (f64, f64) {
    let n = poly.points.len();
    if n == 0 {
        return (0.0, 0.0);
    }
    let mut area2 = 0.0;
    let mut cx = 0.0;
    let mut cy = 0.0;
    let mut sum_x = 0.0;
    let mut sum_y = 0.0;
    for i in 0..n {
        let (Some(&p0), Some(&p1)) = (poly.points.get(i), poly.points.get((i + 1) % n)) else {
            continue;
        };
        let (x0, y0) = p0.to_mm();
        let (x1, y1) = p1.to_mm();
        sum_x += x0;
        sum_y += y0;
        let cross = x0 * y1 - x1 * y0;
        area2 += cross;
        cx += (x0 + x1) * cross;
        cy += (y0 + y1) * cross;
    }
    if area2.abs() > 1e-9 {
        (cx / (3.0 * area2), cy / (3.0 * area2))
    } else {
        let nf = n as f64;
        (sum_x / nf, sum_y / nf)
    }
}

fn compute_bridge_angle(bridge: &ExPolygon, below: &[ExPolygon]) -> Result<f64, SliceError> {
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

    let expanded = offset(
        std::slice::from_ref(bridge),
        mm_to_nm(1.0)?,
        JoinType::Miter { limit: 2.0 },
    )?;
    let mut anchors = intersection(&expanded, below)?;
    if anchors.len() >= 2 {
        anchors.sort_by(|a, b| b.area_mm2().total_cmp(&a.area_mm2()));
        if let (Some(a0), Some(a1)) = (anchors.first(), anchors.get(1)) {
            let c0 = polygon_centroid(&a0.outer);
            let c1 = polygon_centroid(&a1.outer);
            let dx = c1.0 - c0.0;
            let dy = c1.1 - c0.1;
            if dx.hypot(dy) > 1e-6 {
                push_angle(&mut candidates, dy.atan2(dx));
            }
        }
    }
    for step in 0..12 {
        push_angle(&mut candidates, (step as f64) * (PI / 12.0));
    }
    let outer_n = bridge.outer.points.len();
    for i in 0..outer_n {
        if let (Some(&p0), Some(&p1)) = (
            bridge.outer.points.get(i),
            bridge.outer.points.get((i + 1) % outer_n),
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

    let below_mask = MaskClipIndex::from_regions(below);
    let bridge_mask = MaskClipIndex::from_regions(std::slice::from_ref(bridge));
    let anchor_probe_mm = 0.8;
    let probe_half = 0.5 * anchor_probe_mm;

    let mut evals: Vec<(f64, f64, f64)> = Vec::with_capacity(candidates.len());
    for angle in &candidates {
        let ca = angle.cos();
        let sa = angle.sin();
        let nx = -sa;
        let ny = ca;
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;
        for pt in &bridge.outer.points {
            let (px, py) = pt.to_mm();
            let u = px * ca + py * sa;
            let v = px * nx + py * ny;
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }
        let u_span = u_max - u_min;
        let v_span = v_max - v_min;
        if v_span <= 1e-4 {
            evals.push((*angle, 0.0, u_span));
            continue;
        }

        let mut anchored_end_score = 0usize;
        let mut span_count = 0usize;
        let mut span_len_sum = 0.0_f64;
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
            for (sa_pt, sb_pt, inside) in bridge_mask.split_segment(pa, pb) {
                if !inside {
                    continue;
                }
                let span_len = sa_pt.distance_mm(sb_pt);
                if span_len < 0.1 {
                    continue;
                }
                let (sx0, sy0) = sa_pt.to_mm();
                let (sx1, sy1) = sb_pt.to_mm();
                span_count += 1;
                span_len_sum += span_len;
                let probe_start = Point2::from_mm(sx0 - probe_half * ca, sy0 - probe_half * sa);
                let probe_end = Point2::from_mm(sx1 + probe_half * ca, sy1 + probe_half * sa);
                if probe_start.is_ok_and(|pt| below_mask.contains_point(pt)) {
                    anchored_end_score += 1;
                }
                if probe_end.is_ok_and(|pt| below_mask.contains_point(pt)) {
                    anchored_end_score += 1;
                }
            }
        }
        let anchored_frac = if span_count > 0 {
            (anchored_end_score as f64) / (2.0 * (span_count as f64))
        } else {
            0.0
        };
        let avg_len = if span_count > 0 {
            span_len_sum / (span_count as f64)
        } else {
            u_span
        };
        evals.push((*angle, anchored_frac, avg_len));
    }

    let best_frac = evals
        .iter()
        .map(|(_, frac, _)| *frac)
        .fold(0.0_f64, f64::max);
    let mut best_angle = 0.0_f64;
    let mut best_len = f64::INFINITY;
    for &(angle, frac, avg_len) in &evals {
        if frac + 0.05 >= best_frac && avg_len < best_len {
            best_len = avg_len;
            best_angle = angle;
        }
    }
    Ok(best_angle)
}

pub(crate) fn bed_clamp_expolygon(config: &PrintConfig) -> Result<ExPolygon, SliceError> {
    let bw = config.machine.bed_width_mm;
    let bd = config.machine.bed_depth_mm;
    let pad = if bw > 2.0 && bd > 2.0 { 0.5 } else { 0.0 };
    let outer = Polygon::new(vec![
        Point2::from_mm(pad, pad)?,
        Point2::from_mm(bw - pad, pad)?,
        Point2::from_mm(bw - pad, bd - pad)?,
        Point2::from_mm(pad, bd - pad)?,
    ]);
    Ok(ExPolygon::new(outer, Vec::new()))
}

pub(crate) const SUPPORT_INTERFACE_FLOW_RATIO: f64 = 0.92;
const MIN_FRACTIONAL_SUPPORT_HEIGHT_MM: f64 = 0.08;
const SUPPORT_PLANAR_SNAP_EPS_MM: f64 = 0.005;

/// Resolve `(target_layer_idx, z_top_mm_override, effective_height_mm)` for an overhang at
/// `overhang_idx` with requested top Z gap `gap_mm`.
pub(crate) fn resolve_support_contact_layer(
    raw_layers: &[RawSliceLayer],
    overhang_idx: usize,
    gap_mm: f64,
) -> Option<(usize, Option<f64>, f64)> {
    if overhang_idx == 0 {
        return None;
    }
    let ovh_layer = raw_layers.get(overhang_idx)?;
    let z_ovh_bot = ovh_layer.plane.z_top_mm - ovh_layer.plane.height_mm;
    if gap_mm <= 1e-6 {
        let prev_idx = overhang_idx - 1;
        let h = raw_layers.get(prev_idx)?.plane.height_mm;
        return Some((prev_idx, None, h));
    }

    let z_target = z_ovh_bot - gap_mm;
    if z_target <= 1e-6 {
        return None;
    }

    for j in 0..overhang_idx {
        let Some(cand) = raw_layers.get(j) else {
            continue;
        };
        let z_prev_top = cand.plane.z_top_mm - cand.plane.height_mm;
        if z_target > z_prev_top - 1e-9 && z_target <= cand.plane.z_top_mm + 1e-9 {
            if (cand.plane.z_top_mm - z_target).abs() <= SUPPORT_PLANAR_SNAP_EPS_MM {
                return Some((j, None, cand.plane.height_mm));
            }
            let eff_h = z_target - z_prev_top;
            if eff_h >= MIN_FRACTIONAL_SUPPORT_HEIGHT_MM - 1e-9 {
                return Some((j, Some(z_target), eff_h));
            }
            if j > 0
                && let Some(below) = raw_layers.get(j - 1)
            {
                return Some((j - 1, None, below.plane.height_mm));
            }
            return Some((0, None, cand.plane.height_mm));
        }
    }

    let last_idx = overhang_idx - 1;
    let last_h = raw_layers.get(last_idx)?.plane.height_mm;
    Some((last_idx, None, last_h))
}

pub(crate) fn find_support_contact_layer(
    raw_layers: &[RawSliceLayer],
    overhang_idx: usize,
    gap_mm: f64,
) -> Option<usize> {
    resolve_support_contact_layer(raw_layers, overhang_idx, gap_mm).map(|(idx, _, _)| idx)
}

pub(crate) fn bottom_gap_exclusion_range(
    raw_layers: &[RawSliceLayer],
    idx: usize,
    gap_mm: f64,
) -> std::ops::Range<usize> {
    if idx == 0 || gap_mm <= 1e-6 {
        return 0..0;
    }
    let start = match find_support_contact_layer(raw_layers, idx, gap_mm) {
        Some(keep_below) => keep_below + 1,
        None => 0,
    };
    start..idx
}

pub(crate) type ContactOverhangsResult = (Vec<Vec<ExPolygon>>, Vec<Option<(f64, f64)>>);

pub(crate) fn detect_contact_overhangs_with_overrides(
    raw_layers: &[RawSliceLayer],
    bed_slice: &[ExPolygon],
    config: &PrintConfig,
    blocker_masks: &[Vec<ExPolygon>],
    enforcer_masks: &[Vec<ExPolygon>],
) -> Result<ContactOverhangsResult, SliceError> {
    let n = raw_layers.len();
    let s = &config.process.support;
    let join = JoinType::Miter { limit: 2.0 };
    let mut contact_overhangs: Vec<Vec<ExPolygon>> = vec![Vec::new(); n];
    let mut contact_z_overrides: Vec<Option<(f64, f64)>> = vec![None; n];

    for idx in 1..n {
        let Some(here_layer) = raw_layers.get(idx) else {
            continue;
        };
        let Some(below_layer) = raw_layers.get(idx - 1) else {
            continue;
        };
        if here_layer.regions.is_empty() {
            continue;
        }
        let h = here_layer.plane.height_mm;
        let mut ovh = if s.enabled {
            let dx_safe = h * s.threshold_angle_deg.to_radians().tan();
            let supported = offset(&below_layer.regions, mm_to_nm(dx_safe)?, join)?;
            difference(&here_layer.regions, &supported)?
        } else {
            Vec::new()
        };

        let enf_here = enforcer_masks.get(idx).map(Vec::as_slice).unwrap_or(&[]);
        let enf_below = enforcer_masks
            .get(idx - 1)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        if !enf_here.is_empty() || !enf_below.is_empty() {
            let raw_unsupported = difference(&here_layer.regions, &below_layer.regions)?;
            if !raw_unsupported.is_empty() {
                let combined_enf = if enf_here.is_empty() {
                    enf_below.to_vec()
                } else if enf_below.is_empty() {
                    enf_here.to_vec()
                } else {
                    union(&[enf_here, enf_below].concat())?
                };
                let forced = intersection(&raw_unsupported, &combined_enf)?;
                if !forced.is_empty() {
                    if ovh.is_empty() {
                        ovh = forced;
                    } else {
                        ovh.extend(forced);
                        ovh = union(&ovh)?;
                    }
                }
            }
        }

        let blocker_here = blocker_masks.get(idx).map(Vec::as_slice).unwrap_or(&[]);
        if !blocker_here.is_empty() && !ovh.is_empty() {
            ovh = difference(&ovh, blocker_here)?;
        }
        if ovh.is_empty() {
            continue;
        }

        if s.style == SupportStyle::Grid {
            let expanded = offset(&ovh, mm_to_nm(0.5 * s.line_width_mm)?, join)?;
            ovh = intersection(&expanded, bed_slice)?;
        }

        if let Some((target_idx, z_ov, eff_h)) =
            resolve_support_contact_layer(raw_layers, idx, s.top_z_distance_mm)
        {
            let blocker_target = blocker_masks
                .get(target_idx)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            if !blocker_target.is_empty() {
                ovh = difference(&ovh, blocker_target)?;
            }
            if !ovh.is_empty()
                && let Some(slot) = contact_overhangs.get_mut(target_idx)
            {
                slot.extend(ovh);
                if let Some(z_target) = z_ov
                    && let Some(z_slot) = contact_z_overrides.get_mut(target_idx)
                {
                    *z_slot = Some(match *z_slot {
                        Some((prev_z, prev_h)) if prev_z <= z_target => (prev_z, prev_h),
                        _ => (z_target, eff_h),
                    });
                }
            }
        }
    }

    for slot in &mut contact_overhangs {
        if slot.len() > 1 {
            *slot = union(slot)?;
        }
    }

    Ok((contact_overhangs, contact_z_overrides))
}

fn generate_support_paths(
    raw_layers: &[RawSliceLayer],
    config: &PrintConfig,
    blocker_masks: &[Vec<ExPolygon>],
    enforcer_masks: &[Vec<ExPolygon>],
) -> Result<Vec<Vec<ExtrusionPath>>, SliceError> {
    let n = raw_layers.len();
    let mut per_layer = vec![Vec::new(); n];
    let s = &config.process.support;
    let has_enforcer = enforcer_masks.iter().any(|m| !m.is_empty());
    if (!s.enabled && !has_enforcer) || n < 2 {
        return Ok(per_layer);
    }
    if s.style == SupportStyle::Tree {
        return tree_support::generate_tree_support_paths(
            raw_layers,
            config,
            blocker_masks,
            enforcer_masks,
        );
    }

    let join = JoinType::Miter { limit: 2.0 };
    let bed_box = bed_clamp_expolygon(config)?;
    let bed_slice = std::slice::from_ref(&bed_box);

    // Pass 1: Overhang detection & top Z contact mapping.
    let (contact_overhangs, contact_z_overrides) = detect_contact_overhangs_with_overrides(
        raw_layers,
        bed_slice,
        config,
        blocker_masks,
        enforcer_masks,
    )?;

    // Pass 2: Top-down column projection with XY & bottom-Z model clearance.
    let mut support_volume: Vec<Vec<ExPolygon>> = vec![Vec::new(); n];
    let mut carried: Vec<ExPolygon> = Vec::new();

    for idx in (0..n).rev() {
        let mut combined = contact_overhangs.get(idx).cloned().unwrap_or_default();
        combined.extend(carried.iter().cloned());
        if combined.is_empty() {
            carried.clear();
            continue;
        }
        let combined = union(&combined)?;

        let mut excl_sources = if let Some(cur_layer) = raw_layers.get(idx) {
            offset(&cur_layer.regions, mm_to_nm(s.xy_distance_mm)?, join)?
        } else {
            Vec::new()
        };
        for j in bottom_gap_exclusion_range(raw_layers, idx, s.bottom_z_distance_mm) {
            if let Some(rl) = raw_layers.get(j) {
                excl_sources.extend(rl.regions.iter().cloned());
            }
        }
        if let Some(bm) = blocker_masks.get(idx)
            && !bm.is_empty()
        {
            excl_sources.extend(bm.iter().cloned());
        }
        let clipped = if excl_sources.is_empty() {
            combined
        } else {
            let excl = union(&excl_sources)?;
            difference(&combined, &excl)?
        };
        let mut clamped = intersection(&clipped, bed_slice)?;
        clamped.retain(|ex| ex.area_mm2() >= 0.05);

        carried = clamped.clone();
        if let Some(slot) = support_volume.get_mut(idx) {
            *slot = clamped;
        }
    }

    // Pass 3: Optional build-plate-only reachability filter.
    if s.on_build_plate_only {
        let mut reachable = support_volume.first().cloned().unwrap_or_default();
        for idx in 1..n {
            if let Some(vol) = support_volume.get_mut(idx) {
                if reachable.is_empty() || vol.is_empty() {
                    vol.clear();
                    reachable.clear();
                } else {
                    reachable = intersection(vol, &reachable)?;
                    *vol = reachable.clone();
                }
            }
        }
    }

    // Pass 4: Interface vs base splitting & hatching.
    let iface = s.interface_layers as usize;
    let mut bottom_contacts: Vec<Vec<ExPolygon>> = vec![Vec::new(); n];
    if iface > 0 {
        for j in 1..n {
            let (Some(cur), Some(prev)) = (support_volume.get(j), support_volume.get(j - 1)) else {
                continue;
            };
            if !cur.is_empty() {
                let bc = difference(cur, prev)?;
                if let Some(slot) = bottom_contacts.get_mut(j) {
                    *slot = bc;
                }
            }
        }
    }

    for idx in 0..n {
        let Some(vol) = support_volume.get(idx) else {
            continue;
        };
        if vol.is_empty() {
            continue;
        }
        let h = raw_layers
            .get(idx)
            .map(|l| l.plane.height_mm)
            .unwrap_or(config.process.layer_height_mm);

        let interface_here = if iface > 0 {
            let mut iface_sources: Vec<ExPolygon> = Vec::new();
            let top_end = (idx + iface - 1).min(n.saturating_sub(1));
            for j in idx..=top_end {
                if let Some(co) = contact_overhangs.get(j) {
                    iface_sources.extend(co.iter().cloned());
                }
            }
            if idx >= 1 {
                let bot_start = idx.saturating_sub(iface - 1).max(1);
                for j in bot_start..=idx {
                    if let Some(bc) = bottom_contacts.get(j) {
                        iface_sources.extend(bc.iter().cloned());
                    }
                }
            }
            if iface_sources.is_empty() {
                Vec::new()
            } else {
                intersection(vol, &union(&iface_sources)?)?
            }
        } else {
            Vec::new()
        };

        let base_here = if interface_here.is_empty() {
            vol.clone()
        } else {
            difference(vol, &interface_here)?
        };

        let mut layer_paths = Vec::new();
        let base_speed = if idx == 0 {
            s.speed_mm_s
                .min(config.process.effective_first_layer_infill_speed_mm_s())
        } else {
            s.speed_mm_s
        };
        let iface_speed = if idx == 0 {
            s.interface_speed_mm_s
                .min(config.process.effective_first_layer_infill_speed_mm_s())
        } else {
            s.interface_speed_mm_s
        };

        if !base_here.is_empty() {
            match s.style {
                SupportStyle::Grid => {
                    for angle in [0.0, FRAC_PI_2] {
                        let hatched = generate_rectilinear_hatch(
                            &base_here,
                            angle,
                            s.base_pattern_spacing_mm,
                            0.0,
                            false,
                            ExtrusionRole::Support,
                            s.line_width_mm,
                            h,
                            base_speed,
                            1.0,
                        )?;
                        layer_paths.extend(hatched);
                    }
                }
                SupportStyle::Snug | SupportStyle::Tree => {
                    let angle = if idx % 2 == 0 { 0.0 } else { FRAC_PI_2 };
                    let hatched = generate_rectilinear_hatch(
                        &base_here,
                        angle,
                        s.base_pattern_spacing_mm,
                        0.0,
                        false,
                        ExtrusionRole::Support,
                        s.line_width_mm,
                        h,
                        base_speed,
                        1.0,
                    )?;
                    layer_paths.extend(hatched);
                }
            }
        }

        if !interface_here.is_empty() {
            let (iface_h, iface_z_override) = match contact_z_overrides.get(idx).copied().flatten()
            {
                Some((z_ov, eff_h)) => (eff_h, Some(z_ov)),
                None => (h, None),
            };
            let dense_floor = stadium_spacing_mm(s.line_width_mm, iface_h);
            let iface_spacing = if s.interface_spacing_mm <= 1e-6 {
                dense_floor
            } else {
                (s.line_width_mm + s.interface_spacing_mm).max(dense_floor)
            };
            let angle = if idx % 2 == 0 { FRAC_PI_4 } else { -FRAC_PI_4 };
            let mut hatched = generate_rectilinear_hatch(
                &interface_here,
                angle,
                iface_spacing,
                0.0,
                false,
                ExtrusionRole::SupportInterface,
                s.line_width_mm,
                iface_h,
                iface_speed,
                SUPPORT_INTERFACE_FLOW_RATIO,
            )?;
            if iface_z_override.is_some() {
                for p in &mut hatched {
                    p.z_top_mm_override = iface_z_override;
                }
            }
            layer_paths.extend(hatched);
        }

        if let Some(slot) = per_layer.get_mut(idx) {
            *slot = layer_paths;
        }
    }

    Ok(per_layer)
}

fn region_aabb(region: &[ExPolygon]) -> Option<Aabb2> {
    let mut bounds: Option<Aabb2> = None;
    for ex in region {
        if let Some(bb) = ex.aabb() {
            bounds = Some(match bounds {
                Some(cur) => cur.union(bb),
                None => bb,
            });
        }
    }
    bounds
}

fn segment_inside_same_region(
    region: &[ExPolygon],
    a: Point2,
    b: Point2,
    check_endpoints: bool,
) -> bool {
    if a == b {
        return true;
    }
    let ax = a.x as f64;
    let ay = a.y as f64;
    let dx = (b.x as f64) - ax;
    let dy = (b.y as f64) - ay;
    let (start_step, end_step) = if check_endpoints { (0, 6) } else { (1, 5) };
    for ex in region {
        let mut all_in = true;
        for step in start_step..=end_step {
            let t = (step as f64) / 6.0;
            let px = (ax + t * dx).round() as i64;
            let py = (ay + t * dy).round() as i64;
            if !ex.contains_point(Point2::new(px, py)) {
                all_in = false;
                break;
            }
        }
        if all_in {
            return true;
        }
    }
    false
}

fn generate_gyroid_infill(
    region: &[ExPolygon],
    z_mm: f64,
    density: f64,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if region.is_empty() || density <= 1e-6 {
        return Ok(Vec::new());
    }
    let Some(aabb) = region_aabb(region) else {
        return Ok(Vec::new());
    };
    let (min_x, min_y) = aabb.min.to_mm();
    let (max_x, max_y) = aabb.max.to_mm();

    let l = (2.44 * width_mm / density).max(2.0 * width_mm);
    let k = TAU / l;
    let kz = k * z_mm;
    let cos_z = kz.cos();
    let sin_z = kz.sin();

    let x0 = min_x - l;
    let x1 = max_x + l;
    let y0 = min_y - l;
    let y1 = max_y + l;

    let ds = (l / 16.0).clamp(0.25, 1.2);
    let mut raw_waves: Vec<Vec<Point2>> = Vec::new();

    if cos_z.abs() >= sin_z.abs() {
        let sign = if cos_z >= 0.0 { 1.0 } else { -1.0 };
        let a = sign * cos_z;
        let samples = (((x1 - x0) / ds).ceil() as usize + 1).clamp(2, 2000);
        let dx = (x1 - x0) / ((samples - 1) as f64);

        let c_start = ((k * y0) / TAU).floor() as i64 - 1;
        let c_end = ((k * y1) / TAU).ceil() as i64 + 1;
        let cell_count = c_end.saturating_sub(c_start).clamp(0, 1000);

        for c_off in 0..=cell_count {
            let cell = c_start + c_off;
            for odd in [false, true] {
                let mut wave = Vec::with_capacity(samples);
                for s in 0..samples {
                    let x = x0 + (s as f64) * dx;
                    let kx = k * x;
                    let b = sign * kx.sin();
                    let c = -sign * sin_z * kx.cos();
                    let r = a.hypot(b);
                    let alpha = b.atan2(a);
                    let beta = (c / r).clamp(-1.0, 1.0).asin();
                    let ky =
                        TAU * (cell as f64) + if odd { PI - beta - alpha } else { beta - alpha };
                    wave.push(Point2::from_mm(x, ky / k)?);
                }
                raw_waves.push(wave);
            }
        }
    } else {
        let sign = if sin_z >= 0.0 { 1.0 } else { -1.0 };
        let a = sign * sin_z;
        let samples = (((y1 - y0) / ds).ceil() as usize + 1).clamp(2, 2000);
        let dy = (y1 - y0) / ((samples - 1) as f64);

        let c_start = ((k * x0) / TAU).floor() as i64 - 1;
        let c_end = ((k * x1) / TAU).ceil() as i64 + 1;
        let cell_count = c_end.saturating_sub(c_start).clamp(0, 1000);

        for c_off in 0..=cell_count {
            let cell = c_start + c_off;
            for odd in [false, true] {
                let mut wave = Vec::with_capacity(samples);
                for s in 0..samples {
                    let y = y0 + (s as f64) * dy;
                    let ky = k * y;
                    let b = sign * ky.cos();
                    let c = -sign * cos_z * ky.sin();
                    let r = a.hypot(b);
                    let gamma = b.atan2(a);
                    let delta = (c / r).clamp(-1.0, 1.0).acos();
                    let kx = TAU * (cell as f64) + if odd { gamma - delta } else { gamma + delta };
                    wave.push(Point2::from_mm(kx / k, y)?);
                }
                raw_waves.push(wave);
            }
        }
    }

    let clipped = clip_polylines(&raw_waves, region)?;
    let mut waves: Vec<Vec<Point2>> = clipped.into_iter().filter(|pts| pts.len() >= 2).collect();
    if waves.is_empty() {
        return Ok(Vec::new());
    }

    let chain_region_owned = match offset(region, mm_to_nm(0.02)?, JoinType::Miter { limit: 2.0 }) {
        Ok(expanded) if !expanded.is_empty() => Some(expanded),
        _ => None,
    };
    let chain_region: &[ExPolygon] = chain_region_owned.as_deref().unwrap_or(region);
    let check_endpoints = chain_region_owned.is_some();

    let max_link_mm = (1.15 * l).max(2.0 * width_mm);
    let mut start_idx = 0usize;
    let mut start_rev = false;
    let mut start_dist = f64::INFINITY;
    for (idx, w) in waves.iter().enumerate() {
        if let Some(&s) = w.first() {
            let d = aabb.min.distance_mm(s);
            if d < start_dist {
                start_dist = d;
                start_idx = idx;
                start_rev = false;
            }
        }
        if let Some(&e) = w.last() {
            let d = aabb.min.distance_mm(e);
            if d < start_dist {
                start_dist = d;
                start_idx = idx;
                start_rev = true;
            }
        }
    }
    let mut cur_pts = waves.remove(start_idx);
    if start_rev {
        cur_pts.reverse();
    }
    let mut paths = Vec::new();
    while !waves.is_empty() {
        let Some(&last_pt) = cur_pts.last() else {
            cur_pts = waves.remove(0);
            continue;
        };
        let mut best_chain: Option<(usize, bool, f64)> = None;
        let mut best_jump: Option<(usize, bool, f64)> = None;
        for (idx, w) in waves.iter().enumerate() {
            for (rev, pt_opt) in [(false, w.first().copied()), (true, w.last().copied())] {
                let Some(pt) = pt_opt else {
                    continue;
                };
                let d = last_pt.distance_mm(pt);
                if best_jump.is_none_or(|(_, _, bd)| d < bd) {
                    best_jump = Some((idx, rev, d));
                }
                if d <= max_link_mm
                    && best_chain.is_none_or(|(_, _, bd)| d < bd)
                    && segment_inside_same_region(chain_region, last_pt, pt, check_endpoints)
                {
                    best_chain = Some((idx, rev, d));
                }
            }
        }
        if let Some((idx, rev, _)) = best_chain {
            let mut chosen = waves.remove(idx);
            if rev {
                chosen.reverse();
            }
            if let Some(&first_pt) = chosen.first() {
                if first_pt != last_pt {
                    cur_pts.push(first_pt);
                }
                cur_pts.extend(chosen.into_iter().skip(1));
            }
        } else {
            paths.push(ExtrusionPath {
                role: ExtrusionRole::SparseInfill,
                width_mm,
                point_widths_mm: Vec::new(),
                height_mm,
                speed_mm_s,
                flow_ratio: 1.0,
                points: std::mem::take(&mut cur_pts),
                closed: false,
                object_id: None,
                fan_percent: None,
                point_z_mm: Vec::new(),
                point_heights_mm: Vec::new(),
                z_top_mm_override: None,
            });
            if let Some((idx, rev, _)) = best_jump {
                let mut chosen = waves.remove(idx);
                if rev {
                    chosen.reverse();
                }
                cur_pts = chosen;
            } else {
                cur_pts = waves.remove(0);
            }
        }
    }
    if cur_pts.len() >= 2 {
        paths.push(ExtrusionPath {
            role: ExtrusionRole::SparseInfill,
            width_mm,
            point_widths_mm: Vec::new(),
            height_mm,
            speed_mm_s,
            flow_ratio: 1.0,
            points: cur_pts,
            closed: false,
            object_id: None,
            fan_percent: None,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        });
    }
    Ok(paths)
}

fn apply_small_perimeter_slowdown(
    paths: &mut [ExtrusionPath],
    layer_idx: usize,
    config: &PrintConfig,
) {
    if layer_idx == 0 || config.process.small_perimeter_threshold_mm <= 0.0 {
        return;
    }
    let Some(small_speed) = config.process.small_perimeter_speed_mm_s else {
        return;
    };
    let max_len = TAU * config.process.small_perimeter_threshold_mm;
    for path in paths.iter_mut() {
        if path.closed
            && matches!(
                path.role,
                ExtrusionRole::OuterWall | ExtrusionRole::InnerWall
            )
            && path_length_mm(path) <= max_len + 1e-6
        {
            path.speed_mm_s = path.speed_mm_s.min(small_speed);
        }
    }
}

fn regions_signature(regions: &[ExPolygon]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ (regions.len() as u64);
    let mix = |h: &mut u64, v: u64| {
        *h ^= v;
        *h = h.wrapping_mul(0x100_0000_01b3);
    };
    for ex in regions {
        mix(&mut h, ex.outer.points.len() as u64);
        mix(&mut h, ex.holes.len() as u64);
        if let Some(p) = ex.outer.points.first() {
            mix(&mut h, p.x as u64);
            mix(&mut h, p.y as u64);
        }
        if let Some(p) = ex.outer.points.get(ex.outer.points.len() / 2) {
            mix(&mut h, p.x as u64);
            mix(&mut h, p.y as u64);
        }
    }
    h
}

fn stage2_layer_signature(
    comp_layers: &[RawSliceLayer],
    per_layer_base_params: &[EffectiveLayerParams],
    effective_regions: &[ExPolygon],
    idx: usize,
    config: &PrintConfig,
) -> u64 {
    let mut h = regions_signature(effective_regions);
    let mix = |h: &mut u64, v: u64| {
        *h ^= v;
        *h = h.wrapping_mul(0x100_0000_01b3);
    };
    if let Some(raw) = comp_layers.get(idx) {
        mix(&mut h, raw.plane.height_mm.to_bits());
    }
    if let Some(p) = per_layer_base_params.get(idx) {
        mix(&mut h, u64::from(p.wall_loops));
        mix(&mut h, u64::from(p.top_shell_layers));
        mix(&mut h, p.outer_wall_speed_mm_s.to_bits());
        mix(&mut h, p.inner_wall_speed_mm_s.to_bits());
    }
    if config.process.detect_bridges {
        let below = comp_layers
            .get(idx.saturating_sub(1))
            .map(|l| l.regions.as_slice())
            .unwrap_or(&[]);
        mix(&mut h, regions_signature(below));
    }
    if config.process.only_one_wall_top {
        let above = comp_layers
            .get(idx + 1)
            .map(|l| l.regions.as_slice())
            .unwrap_or(&[]);
        mix(&mut h, regions_signature(above));
    }
    h
}

fn stage2_layers_equivalent<'a, F>(
    comp_layers: &[RawSliceLayer],
    per_layer_base_params: &[EffectiveLayerParams],
    effective_for: &F,
    a: usize,
    b: usize,
    config: &PrintConfig,
) -> bool
where
    F: Fn(usize) -> &'a [ExPolygon],
{
    let (Some(ra), Some(rb)) = (comp_layers.get(a), comp_layers.get(b)) else {
        return false;
    };
    if ra.plane.height_mm.to_bits() != rb.plane.height_mm.to_bits() {
        return false;
    }
    let (Some(pa), Some(pb)) = (per_layer_base_params.get(a), per_layer_base_params.get(b)) else {
        return false;
    };
    if pa.wall_loops != pb.wall_loops
        || pa.top_shell_layers != pb.top_shell_layers
        || pa.outer_wall_speed_mm_s.to_bits() != pb.outer_wall_speed_mm_s.to_bits()
        || pa.inner_wall_speed_mm_s.to_bits() != pb.inner_wall_speed_mm_s.to_bits()
    {
        return false;
    }
    if effective_for(a) != effective_for(b) {
        return false;
    }
    if config.process.detect_bridges
        && a > 0
        && b > 0
        && comp_layers.get(a - 1).map(|l| &l.regions) != comp_layers.get(b - 1).map(|l| &l.regions)
    {
        return false;
    }
    if config.process.only_one_wall_top
        && comp_layers.get(a + 1).map(|l| &l.regions) != comp_layers.get(b + 1).map(|l| &l.regions)
    {
        return false;
    }
    true
}

fn build_perimeters_for_bucket(
    effective_regions: &[ExPolygon],
    above_regions: &[ExPolygon],
    layer_idx: usize,
    layer_height_mm: f64,
    params: &EffectiveLayerParams,
    base_cfg: &PrintConfig,
    bridge_support_below: Option<&[ExPolygon]>,
) -> Result<(Vec<ExtrusionPath>, Vec<ExPolygon>), SliceError> {
    let one_wall_top = layer_idx > 0
        && base_cfg.process.only_one_wall_top
        && params.top_shell_layers > 0
        && params.wall_loops > 1
        && !effective_regions.is_empty();
    let need_top_override = one_wall_top && above_regions.is_empty();
    let params_differ = params.wall_loops != base_cfg.process.wall_loops
        || (params.outer_wall_speed_mm_s - base_cfg.process.outer_wall_speed_mm_s).abs() > 1e-9
        || (params.inner_wall_speed_mm_s - base_cfg.process.inner_wall_speed_mm_s).abs() > 1e-9;

    let layer_cfg = if params_differ || need_top_override {
        let mut adjusted = params.clone();
        if need_top_override {
            adjusted.wall_loops = 1;
        }
        Some(adjusted.to_layer_config(base_cfg))
    } else {
        None
    };
    let cfg_ref = layer_cfg.as_ref().unwrap_or(base_cfg);

    let (mut walls, mut infill_area) = build_perimeters(
        effective_regions,
        layer_idx,
        layer_height_mm,
        cfg_ref,
        bridge_support_below,
    )?;
    apply_small_perimeter_slowdown(&mut walls, layer_idx, cfg_ref);

    if one_wall_top && !above_regions.is_empty() {
        let exposed_top = difference(effective_regions, above_regions)?;
        if !exposed_top.is_empty() {
            let join = JoinType::Miter { limit: 2.0 };
            let keep_inner_polys = offset(above_regions, mm_to_nm(0.02)?, join)?;
            let keep_inner_mask = MaskClipIndex::from_regions(&keep_inner_polys);
            let min_inner = 0.25 * cfg_ref.process.inner_wall_width_mm;
            let min_gap = 0.25 * cfg_ref.process.gap_fill_min_width_mm;
            let mut filtered_walls = Vec::with_capacity(walls.len());
            for w in walls {
                match w.role {
                    ExtrusionRole::InnerWall => {
                        if w.closed {
                            filtered_walls.extend(clip_closed_path_to_support(
                                w,
                                &keep_inner_mask,
                                min_inner,
                            ));
                        } else {
                            filtered_walls.extend(clip_open_path_to_support(
                                w,
                                &keep_inner_mask,
                                min_inner,
                            ));
                        }
                    }
                    ExtrusionRole::GapFill => {
                        if w.closed {
                            filtered_walls.extend(clip_closed_path_to_support(
                                w,
                                &keep_inner_mask,
                                min_gap,
                            ));
                        } else {
                            filtered_walls.extend(clip_open_path_to_support(
                                w,
                                &keep_inner_mask,
                                min_gap,
                            ));
                        }
                    }
                    _ => filtered_walls.push(w),
                }
            }
            walls = filtered_walls;

            let outer_w = cfg_ref.process.outer_wall_width_mm;
            let ring0_interior = offset(effective_regions, -mm_to_nm(outer_w)?, join)?;
            if !ring0_interior.is_empty() {
                let infill_overlap = cfg_ref.process.infill_wall_overlap_ratio
                    * cfg_ref.process.solid_infill_width_mm;
                let ring0_fill = offset(&ring0_interior, mm_to_nm(infill_overlap)?, join)?;
                let shelf_raw = difference(&ring0_fill, above_regions)?;
                if !shelf_raw.is_empty() {
                    let shelf_expanded = if infill_overlap.abs() > 1e-6 {
                        offset(&shelf_raw, mm_to_nm(infill_overlap)?, join)?
                    } else {
                        shelf_raw
                    };
                    let shelf_fill = intersection(&shelf_expanded, &ring0_fill)?;
                    if !shelf_fill.is_empty() {
                        let mut combined = infill_area;
                        combined.extend(shelf_fill);
                        infill_area = union_if_multi(combined)?;
                    }
                }
            }
        }
    }

    Ok((walls, infill_area))
}

fn build_perimeters(
    regions: &[ExPolygon],
    layer_idx: usize,
    layer_height_mm: f64,
    config: &PrintConfig,
    bridge_support_below: Option<&[ExPolygon]>,
) -> Result<(Vec<ExtrusionPath>, Vec<ExPolygon>), SliceError> {
    match config.process.wall_generator {
        WallGenerator::Classic => build_perimeters_classic(
            regions,
            layer_idx,
            layer_height_mm,
            config,
            bridge_support_below,
        ),
        WallGenerator::Arachne => arachne::build_perimeters_arachne(
            regions,
            layer_idx,
            layer_height_mm,
            config,
            bridge_support_below,
        ),
    }
}

pub(crate) fn build_perimeters_classic(
    regions: &[ExPolygon],
    layer_idx: usize,
    layer_height_mm: f64,
    config: &PrintConfig,
    bridge_support_below: Option<&[ExPolygon]>,
) -> Result<(Vec<ExtrusionPath>, Vec<ExPolygon>), SliceError> {
    if regions.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }

    let join = JoinType::Miter { limit: 2.0 };
    let is_first = layer_idx == 0;
    let outer_w = config.process.outer_wall_width_mm;
    let inner_w = config.process.inner_wall_width_mm;
    let outer_speed = if is_first {
        config.process.first_layer_speed_mm_s
    } else {
        config.process.outer_wall_speed_mm_s
    };
    let inner_speed = if is_first {
        config.process.first_layer_speed_mm_s
    } else {
        config.process.inner_wall_speed_mm_s
    };

    let wall_loops = config.process.wall_loops;
    if wall_loops == 0 {
        return Ok((Vec::new(), regions.to_vec()));
    }

    let mut rings: Vec<(ExtrusionRole, f64, f64, Vec<ExPolygon>)> =
        Vec::with_capacity(wall_loops as usize);

    // Outer wall centerline sits 0.5 * outer_w inward from the model surface.
    let mut cumulative_inset_mm = 0.5 * outer_w;
    let outer_polys = offset(regions, -mm_to_nm(cumulative_inset_mm)?, join)?;
    if outer_polys.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    rings.push((ExtrusionRole::OuterWall, outer_w, outer_speed, outer_polys));

    // Each inner wall steps inward by the stadium pitch between adjacent beads.
    let mut prev_w = outer_w;
    let overlap_01 = layer_height_mm * (1.0 - FRAC_PI_4);
    let pitch_01 = (0.5 * outer_w + 0.5 * inner_w - overlap_01).max(0.05 * inner_w);
    let ring1_edge_inset_mm = 0.5 * outer_w + pitch_01 + 0.5 * inner_w;
    for _ in 1..wall_loops {
        let overlap = layer_height_mm * (1.0 - FRAC_PI_4);
        let pitch = (0.5 * prev_w + 0.5 * inner_w - overlap).max(0.05 * inner_w);
        cumulative_inset_mm += pitch;
        let inner_polys = offset(regions, -mm_to_nm(cumulative_inset_mm)?, join)?;
        if inner_polys.is_empty() {
            break;
        }
        rings.push((ExtrusionRole::InnerWall, inner_w, inner_speed, inner_polys));
        prev_w = inner_w;
    }

    // Compute the actual un-overlapped void left inside the innermost wall; if thin geometry
    // already fills the cross-section completely, do not synthesize an overlap sliver of infill.
    let inner_edge_inset_mm = cumulative_inset_mm + 0.5 * prev_w;
    let true_interior = offset(regions, -mm_to_nm(inner_edge_inset_mm)?, join)?;
    let mut infill_area = if true_interior.is_empty() {
        Vec::new()
    } else {
        let infill_overlap =
            config.process.infill_wall_overlap_ratio * config.process.solid_infill_width_mm;
        offset(&true_interior, mm_to_nm(infill_overlap)?, join)?
    };

    // Keep unsupported bridge cores clear of deep inner walls (>2) so straight anchored bridge
    // lines span cavities instead of being replaced by unsupported concentric inner wall loops.
    let mut bridge_infill_extra = Vec::new();
    let bridge_support_mask = if rings.len() > 2
        && let Some(below) = bridge_support_below
    {
        let extra = collect_unsupported_bridge_infill(regions, ring1_edge_inset_mm, below, config)?;
        if !extra.is_empty() {
            bridge_infill_extra = extra.clone();
            let mut combined = infill_area;
            combined.extend(extra);
            infill_area = union_if_multi(combined)?;
            Some(build_bridge_wall_clip_mask(below)?)
        } else {
            None
        }
    } else {
        None
    };

    // Build per-ring outer/hole closed loops, cluster nested perimeters by feature/hole, and
    // clip deep inner walls (>= ring 2) against support below over bridge pockets.
    let mut raw_rings: Vec<RawPerimeterRing> = Vec::with_capacity(rings.len());
    for (role, width_mm, speed_mm_s, poly_group) in &rings {
        let mut ring = RawPerimeterRing::default();
        for ex in poly_group {
            push_closed_poly(
                &ex.outer,
                *role,
                *width_mm,
                layer_height_mm,
                *speed_mm_s,
                &mut ring.outer,
            );
            for hole in &ex.holes {
                push_closed_poly(
                    hole,
                    *role,
                    *width_mm,
                    layer_height_mm,
                    *speed_mm_s,
                    &mut ring.holes,
                );
            }
        }
        raw_rings.push(ring);
    }
    let mut paths = group_and_order_perimeter_paths(
        raw_rings,
        config.process.wall_order,
        bridge_support_mask.as_ref(),
        0.25 * inner_w,
    );

    if config.process.gap_fill_enabled {
        let mut wall_ribbons = Vec::new();
        for (_, w_mm, _, poly_group) in &rings {
            let half_w = 0.5 * *w_mm;
            let outer_env = offset(poly_group, mm_to_nm(half_w + 0.005)?, join)?;
            let inner_void = offset(poly_group, -mm_to_nm((half_w - 0.005).max(0.01))?, join)?;
            wall_ribbons.extend(difference(&outer_env, &inner_void)?);
        }
        let covered_by_walls = union_if_multi(wall_ribbons)?;
        let uncovered = difference(regions, &covered_by_walls)?;
        if !uncovered.is_empty() {
            let solid_w = config.process.solid_infill_width_mm;
            let wide_eroded = offset(&infill_area, -mm_to_nm(0.5 * solid_w)?, join)?;
            let wide_infill = if wide_eroded.is_empty() {
                Vec::new()
            } else {
                offset(&wide_eroded, mm_to_nm(0.5 * solid_w)?, join)?
            };
            let mut raw_gap_regions = if wide_infill.is_empty() {
                uncovered
            } else {
                difference(&uncovered, &wide_infill)?
            };
            if !bridge_infill_extra.is_empty() && !raw_gap_regions.is_empty() {
                raw_gap_regions = difference(&raw_gap_regions, &bridge_infill_extra)?;
            }
            let open_r = (0.25 * config.process.gap_fill_min_width_mm).clamp(0.01, 0.04);
            let gap_regions = if raw_gap_regions.is_empty() {
                Vec::new()
            } else {
                let eroded = offset(&raw_gap_regions, -mm_to_nm(open_r)?, join)?;
                if eroded.is_empty() {
                    Vec::new()
                } else {
                    let opened = offset(&eroded, mm_to_nm(open_r + 0.002)?, join)?;
                    intersection(&raw_gap_regions, &opened)?
                }
            };
            if !gap_regions.is_empty() {
                let gap_speed = config
                    .process
                    .gap_fill_speed_mm_s
                    .unwrap_or((0.6 * inner_speed).max(10.0));
                let gap_paths = arachne::extract_gap_fill_paths(
                    &gap_regions,
                    &covered_by_walls,
                    regions,
                    config.process.gap_fill_min_width_mm,
                    1.8 * inner_w,
                    layer_height_mm,
                    gap_speed,
                )?;
                if !gap_paths.is_empty() {
                    if !infill_area.is_empty() {
                        let (narrow_infill, mut kept) = if wide_infill.is_empty() {
                            (infill_area, Vec::new())
                        } else {
                            let wide_padded = offset(&wide_infill, mm_to_nm(0.005)?, join)?;
                            let narrow = difference(&infill_area, &wide_padded)?;
                            (narrow, wide_infill)
                        };
                        for comp in narrow_infill {
                            let overlaps_bridge_extra = !bridge_infill_extra.is_empty()
                                && !intersection(
                                    std::slice::from_ref(&comp),
                                    &bridge_infill_extra,
                                )?
                                .is_empty();
                            let claimed_by_gap_fill = !overlaps_bridge_extra
                                && gap_paths.iter().any(|gp| {
                                    gp.points.iter().any(|&pt| comp.contains_point(pt))
                                        || gp.points.windows(2).any(|w| {
                                            if let (Some(&a), Some(&b)) = (w.first(), w.get(1)) {
                                                let (ax, ay) = a.to_mm();
                                                let (bx, by) = b.to_mm();
                                                Point2::from_mm(0.5 * (ax + bx), 0.5 * (ay + by))
                                                    .is_ok_and(|mid| comp.contains_point(mid))
                                            } else {
                                                false
                                            }
                                        })
                                });
                            if !claimed_by_gap_fill {
                                kept.push(comp);
                            }
                        }
                        infill_area = union_if_multi(kept)?;
                    }
                    paths.extend(gap_paths);
                }
            }
        }
    }

    Ok((paths, infill_area))
}

#[derive(Default)]
pub(crate) struct RawPerimeterRing {
    pub outer: Vec<ExtrusionPath>,
    pub holes: Vec<ExtrusionPath>,
    pub extra: Vec<ExtrusionPath>,
}

pub(crate) fn build_bridge_wall_clip_mask(
    below: &[ExPolygon],
) -> Result<MaskClipIndex, SliceError> {
    let join = JoinType::Miter { limit: 2.0 };
    let expanded = offset(below, mm_to_nm(0.015)?, join)?;
    Ok(MaskClipIndex::from_regions(&expanded))
}

pub(crate) fn collect_unsupported_bridge_infill(
    regions: &[ExPolygon],
    ring1_edge_inset_mm: f64,
    below: &[ExPolygon],
    config: &PrintConfig,
) -> Result<Vec<ExPolygon>, SliceError> {
    let join = JoinType::Miter { limit: 2.0 };
    let after_ring1 = offset(regions, -mm_to_nm(ring1_edge_inset_mm)?, join)?;
    if after_ring1.is_empty() {
        return Ok(Vec::new());
    }
    let unsupported_core = difference(&after_ring1, below)?;
    if unsupported_core.is_empty() {
        return Ok(Vec::new());
    }
    let infill_overlap =
        config.process.infill_wall_overlap_ratio * config.process.solid_infill_width_mm;
    let ring1_allow = offset(&after_ring1, mm_to_nm(infill_overlap)?, join)?;
    let anchor_overlap = 0.5 * config.process.solid_infill_width_mm;
    let expanded = offset(&unsupported_core, mm_to_nm(anchor_overlap)?, join)?;
    Ok(intersection(&expanded, &ring1_allow)?)
}

struct DisjointSet {
    parent: Vec<usize>,
}

impl DisjointSet {
    fn new(len: usize) -> Self {
        Self {
            parent: (0..len).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while let Some(&p) = self.parent.get(x) {
            if p == x {
                break;
            }
            let gp = self.parent.get(p).copied().unwrap_or(p);
            if let Some(slot) = self.parent.get_mut(x) {
                *slot = gp;
            }
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb
            && let Some(slot) = self.parent.get_mut(rb)
        {
            *slot = ra;
        }
    }
}

fn poly_contains_any_sample(
    outer: &Polygon,
    outer_aabb: Option<Aabb2>,
    inner: &Polygon,
    inner_aabb: Option<Aabb2>,
) -> bool {
    if let (Some(oa), Some(ia)) = (outer_aabb, inner_aabb)
        && (ia.max.x < oa.min.x
            || ia.min.x > oa.max.x
            || ia.max.y < oa.min.y
            || ia.min.y > oa.max.y)
    {
        return false;
    }
    let n = inner.points.len();
    if n == 0 {
        return false;
    }
    let step = (n / 8).max(1);
    for i in (0..n).step_by(step) {
        if let Some(&pt) = inner.points.get(i)
            && outer.contains_point(pt)
        {
            return true;
        }
    }
    for i in (0..n).step_by(step) {
        if let (Some(&a), Some(&b)) = (inner.points.get(i), inner.points.get((i + 1) % n)) {
            let mid = Point2::new((a.x + b.x) / 2, (a.y + b.y) / 2);
            if outer.contains_point(mid) {
                return true;
            }
        }
    }
    false
}

fn clip_path_to_support_impl(
    path: ExtrusionPath,
    support_mask: &MaskClipIndex,
    min_len_mm: f64,
    is_closed: bool,
) -> Vec<ExtrusionPath> {
    let n = path.points.len();
    if n < 2 || (is_closed && (n < 3 || !path.closed)) {
        return vec![path];
    }
    let edge_count = if is_closed { n } else { n.saturating_sub(1) };
    let has_var_w = path.has_variable_width();
    let mut chains: Vec<Vec<(Point2, f64)>> = Vec::new();
    let mut cur_chain: Vec<(Point2, f64)> = Vec::new();
    let mut any_clipped = false;

    for i in 0..edge_count {
        let (Some(&a), Some(&b)) = (path.points.get(i), path.points.get((i + 1) % n)) else {
            continue;
        };
        if a == b {
            continue;
        }
        let wa = path.vertex_width_mm(i);
        let wb = path.vertex_width_mm((i + 1) % n);
        let (ax, ay) = a.to_mm();
        let (bx, by) = b.to_mm();
        let edx = bx - ax;
        let edy = by - ay;
        let elen2 = edx * edx + edy * edy;
        let pieces = support_mask.split_segment(a, b);
        for (sp0, sp1, supported) in pieces {
            if sp0.distance_mm(sp1) <= 1e-6 {
                continue;
            }
            if !supported {
                any_clipped = true;
                if cur_chain.len() >= 2 {
                    chains.push(std::mem::take(&mut cur_chain));
                } else {
                    cur_chain.clear();
                }
                continue;
            }
            let (w0, w1) = if has_var_w && elen2 > 1e-12 {
                let (p0x, p0y) = sp0.to_mm();
                let (p1x, p1y) = sp1.to_mm();
                let t0 = (((p0x - ax) * edx + (p0y - ay) * edy) / elen2).clamp(0.0, 1.0);
                let t1 = (((p1x - ax) * edx + (p1y - ay) * edy) / elen2).clamp(0.0, 1.0);
                (wa + t0 * (wb - wa), wa + t1 * (wb - wa))
            } else {
                (path.width_mm, path.width_mm)
            };
            if let Some(&(last_pt, _)) = cur_chain.last() {
                if last_pt.distance_mm(sp0) <= 1e-3 {
                    if last_pt.distance_mm(sp0) > 1e-6 {
                        cur_chain.push((sp0, w0));
                    }
                    cur_chain.push((sp1, w1));
                } else {
                    if cur_chain.len() >= 2 {
                        chains.push(std::mem::take(&mut cur_chain));
                    } else {
                        cur_chain.clear();
                    }
                    cur_chain.push((sp0, w0));
                    cur_chain.push((sp1, w1));
                }
            } else {
                cur_chain.push((sp0, w0));
                cur_chain.push((sp1, w1));
            }
        }
    }

    if !any_clipped {
        return vec![path];
    }
    if cur_chain.len() >= 2 {
        chains.push(cur_chain);
    }
    if is_closed
        && chains.len() >= 2
        && let (Some(first_start), Some(last_end)) = (
            chains.first().and_then(|c| c.first()).map(|(p, _)| *p),
            chains.last().and_then(|c| c.last()).map(|(p, _)| *p),
        )
        && first_start.distance_mm(last_end) <= 1e-3
        && let Some(first_c) = chains.first().cloned()
        && let Some(last_c) = chains.last_mut()
    {
        last_c.extend(first_c.into_iter().skip(1));
        chains.remove(0);
    }

    let mut out = Vec::with_capacity(chains.len());
    for chain in chains {
        if chain.len() < 2 {
            continue;
        }
        let mut total_len = 0.0_f64;
        for w in chain.windows(2) {
            if let (Some((pa, _)), Some((pb, _))) = (w.first(), w.get(1)) {
                total_len += pa.distance_mm(*pb);
            }
        }
        if total_len < min_len_mm {
            continue;
        }
        let pts: Vec<Point2> = chain.iter().map(|(p, _)| *p).collect();
        let (width_mm, point_widths_mm) = if has_var_w {
            let ws: Vec<f64> = chain.iter().map(|(_, w)| *w).collect();
            let mean = ws.iter().sum::<f64>() / (ws.len() as f64);
            (mean, ws)
        } else {
            (path.width_mm, Vec::new())
        };
        out.push(ExtrusionPath {
            role: path.role,
            width_mm,
            point_widths_mm,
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
    out
}

fn clip_closed_path_to_support(
    path: ExtrusionPath,
    support_mask: &MaskClipIndex,
    min_len_mm: f64,
) -> Vec<ExtrusionPath> {
    clip_path_to_support_impl(path, support_mask, min_len_mm, true)
}

fn clip_open_path_to_support(
    path: ExtrusionPath,
    support_mask: &MaskClipIndex,
    min_len_mm: f64,
) -> Vec<ExtrusionPath> {
    clip_path_to_support_impl(path, support_mask, min_len_mm, false)
}

pub(crate) fn group_and_order_perimeter_paths(
    rings: Vec<RawPerimeterRing>,
    wall_order: WallOrder,
    bridge_support_mask: Option<&MaskClipIndex>,
    min_seg_mm: f64,
) -> Vec<ExtrusionPath> {
    struct LoopItem {
        ring_idx: usize,
        poly: Polygon,
        aabb: Option<Aabb2>,
        path: ExtrusionPath,
    }

    struct ClusterOut {
        paths: Vec<ExtrusionPath>,
        min_ord: usize,
        max_ord: usize,
        parent_cluster: Option<usize>,
    }

    let ring_count = rings.len();
    if ring_count == 0 {
        return Vec::new();
    }
    let order_seq = wall_order_indices(ring_count, wall_order);
    let mut ring_ord = vec![0usize; ring_count];
    for (pos, &r) in order_seq.iter().enumerate() {
        if let Some(slot) = ring_ord.get_mut(r) {
            *slot = pos;
        }
    }

    let mut holes: Vec<LoopItem> = Vec::new();
    let mut holes_by_ring: Vec<Vec<usize>> = (0..ring_count).map(|_| Vec::new()).collect();
    let mut outers: Vec<LoopItem> = Vec::new();
    let mut outers_by_ring: Vec<Vec<usize>> = (0..ring_count).map(|_| Vec::new()).collect();
    let mut extras_by_ring: Vec<Vec<ExtrusionPath>> = (0..ring_count).map(|_| Vec::new()).collect();

    for (r, ring) in rings.into_iter().enumerate() {
        for path in ring.holes {
            let poly = Polygon::new(path.points.clone());
            let aabb = poly.aabb();
            let idx = holes.len();
            holes.push(LoopItem {
                ring_idx: r,
                poly,
                aabb,
                path,
            });
            if let Some(bucket) = holes_by_ring.get_mut(r) {
                bucket.push(idx);
            }
        }
        for path in ring.outer {
            let poly = Polygon::new(path.points.clone());
            let aabb = poly.aabb();
            let idx = outers.len();
            outers.push(LoopItem {
                ring_idx: r,
                poly,
                aabb,
                path,
            });
            if let Some(bucket) = outers_by_ring.get_mut(r) {
                bucket.push(idx);
            }
        }
        if let Some(eb) = extras_by_ring.get_mut(r) {
            *eb = ring.extra;
        }
    }

    // 1. Cluster holes: inward offset makes ring r hole expand outward, containing ring r-1 holes.
    let mut hole_uf = DisjointSet::new(holes.len());
    for r in 1..ring_count {
        let Some(prev_ids) = holes_by_ring.get(r - 1) else {
            continue;
        };
        let Some(cur_ids) = holes_by_ring.get(r) else {
            continue;
        };
        for &hi in prev_ids {
            let Some(h_prev) = holes.get(hi) else {
                continue;
            };
            for &hj in cur_ids {
                if let Some(h_cur) = holes.get(hj)
                    && poly_contains_any_sample(&h_cur.poly, h_cur.aabb, &h_prev.poly, h_prev.aabb)
                {
                    hole_uf.union(hi, hj);
                    break;
                }
            }
        }
    }

    // 2. Link outer contours parent (r-1) -> child (r). Merge 1-to-1 chains; split multi-child
    //    inner branches into local corner clusters while recording parent relationships.
    let mut parent_of_outer: Vec<Option<usize>> = vec![None; outers.len()];
    let mut child_counts: Vec<usize> = vec![0usize; outers.len()];
    for r in 1..ring_count {
        let Some(prev_ids) = outers_by_ring.get(r - 1) else {
            continue;
        };
        let Some(cur_ids) = outers_by_ring.get(r) else {
            continue;
        };
        for &oi in cur_ids {
            let Some(o_cur) = outers.get(oi) else {
                continue;
            };
            for &op in prev_ids {
                if let Some(o_prev) = outers.get(op)
                    && poly_contains_any_sample(&o_prev.poly, o_prev.aabb, &o_cur.poly, o_cur.aabb)
                {
                    if let Some(slot) = parent_of_outer.get_mut(oi) {
                        *slot = Some(op);
                    }
                    if let Some(c) = child_counts.get_mut(op) {
                        *c += 1;
                    }
                    break;
                }
            }
        }
    }
    let mut outer_uf = DisjointSet::new(outers.len());
    for oi in 0..outers.len() {
        if let Some(p) = parent_of_outer.get(oi).copied().flatten()
            && child_counts.get(p).copied().unwrap_or(0) == 1
        {
            outer_uf.union(p, oi);
        }
    }

    // Helper to build ClusterOut lists from item buckets.
    let mut hole_groups: std::collections::BTreeMap<usize, Vec<(usize, ExtrusionPath)>> =
        std::collections::BTreeMap::new();
    for (idx, item) in holes.into_iter().enumerate() {
        let root = hole_uf.find(idx);
        hole_groups
            .entry(root)
            .or_default()
            .push((item.ring_idx, item.path));
    }

    let mut outer_groups: std::collections::BTreeMap<usize, Vec<(usize, ExtrusionPath)>> =
        std::collections::BTreeMap::new();
    let mut outer_parent_roots: std::collections::BTreeMap<usize, Option<usize>> =
        std::collections::BTreeMap::new();
    for (idx, item) in outers.into_iter().enumerate() {
        let root = outer_uf.find(idx);
        if let Some(p) = parent_of_outer.get(idx).copied().flatten() {
            let proot = outer_uf.find(p);
            if proot != root {
                outer_parent_roots.entry(root).or_insert(Some(proot));
            }
        }
        outer_groups
            .entry(root)
            .or_default()
            .push((item.ring_idx, item.path));
    }

    // Attach Arachne thin center extra beads to ring r inside outer_groups (or standalone if none).
    let mut standalone_extras: Vec<(usize, ExtrusionPath)> = Vec::new();
    for (r, ex_paths) in extras_by_ring.into_iter().enumerate() {
        if ex_paths.is_empty() {
            continue;
        }
        if outer_groups.len() == 1
            && let Some(only_group) = outer_groups.values_mut().next()
        {
            for p in ex_paths {
                only_group.push((r, p));
            }
        } else {
            for p in ex_paths {
                let pt = path_start_end_mm(&p).map(|(s, _)| s).unwrap_or((0.0, 0.0));
                let target_root = outer_groups
                    .iter()
                    .filter(|(_, items)| items.iter().any(|(ri, _)| *ri == r))
                    .min_by(|(_, a), (_, b)| {
                        let da = a
                            .first()
                            .and_then(|(_, lp)| path_start_end_mm(lp))
                            .map(|(s, _)| (s.0 - pt.0).hypot(s.1 - pt.1))
                            .unwrap_or(f64::INFINITY);
                        let db = b
                            .first()
                            .and_then(|(_, lp)| path_start_end_mm(lp))
                            .map(|(s, _)| (s.0 - pt.0).hypot(s.1 - pt.1))
                            .unwrap_or(f64::INFINITY);
                        da.total_cmp(&db)
                    })
                    .map(|(&k, _)| k);
                if let Some(rk) = target_root
                    && let Some(bucket) = outer_groups.get_mut(&rk)
                {
                    bucket.push((r, p));
                } else {
                    standalone_extras.push((r, p));
                }
            }
        }
    }

    let finalize_group =
        |items: Vec<(usize, ExtrusionPath)>| -> (Vec<ExtrusionPath>, usize, usize) {
            let mut by_ring: Vec<Vec<ExtrusionPath>> =
                (0..ring_count).map(|_| Vec::new()).collect();
            let mut min_ord = usize::MAX;
            let mut max_ord = 0usize;
            for (r, p) in items {
                let ord = ring_ord.get(r).copied().unwrap_or(r);
                min_ord = min_ord.min(ord);
                max_ord = max_ord.max(ord);
                if let Some(slot) = by_ring.get_mut(r) {
                    slot.push(p);
                }
            }
            let mut out_paths = Vec::new();
            let mut local_cursor = (0.0_f64, 0.0_f64);
            let mut has_cursor = false;
            for &r in &order_seq {
                let Some(ring_paths) = by_ring.get_mut(r) else {
                    continue;
                };
                if ring_paths.is_empty() {
                    continue;
                }
                let taken = std::mem::take(ring_paths);
                let ordered_ring = if taken.len() > 1 && has_cursor {
                    greedy_order_paths(taken, &mut local_cursor)
                } else {
                    taken
                };
                for p in ordered_ring {
                    let pieces = if r >= 2
                        && let Some(mask) = bridge_support_mask
                    {
                        clip_closed_path_to_support(p, mask, min_seg_mm)
                    } else {
                        vec![p]
                    };
                    for piece in pieces {
                        if let Some((_, end)) = path_start_end_mm(&piece) {
                            local_cursor = end;
                            has_cursor = true;
                        }
                        out_paths.push(piece);
                    }
                }
            }
            (out_paths, min_ord, max_ord)
        };

    let mut clusters: Vec<ClusterOut> = Vec::new();
    for (_root, items) in hole_groups {
        let (paths, min_ord, max_ord) = finalize_group(items);
        if !paths.is_empty() {
            clusters.push(ClusterOut {
                paths,
                min_ord,
                max_ord,
                parent_cluster: None,
            });
        }
    }

    let mut root_to_cluster_idx: std::collections::BTreeMap<usize, usize> =
        std::collections::BTreeMap::new();
    let mut pending_parent_links: Vec<(usize, usize)> = Vec::new();
    for (root, items) in outer_groups {
        let (paths, min_ord, max_ord) = finalize_group(items);
        if !paths.is_empty() {
            let cidx = clusters.len();
            root_to_cluster_idx.insert(root, cidx);
            if let Some(Some(proot)) = outer_parent_roots.get(&root) {
                pending_parent_links.push((cidx, *proot));
            }
            clusters.push(ClusterOut {
                paths,
                min_ord,
                max_ord,
                parent_cluster: None,
            });
        }
    }
    for (cidx, proot) in pending_parent_links {
        if let Some(&pcluster) = root_to_cluster_idx.get(&proot)
            && pcluster != cidx
            && let Some(slot) = clusters.get_mut(cidx)
        {
            slot.parent_cluster = Some(pcluster);
        }
    }

    if !standalone_extras.is_empty() {
        let (paths, min_ord, max_ord) = finalize_group(standalone_extras);
        if !paths.is_empty() {
            clusters.push(ClusterOut {
                paths,
                min_ord,
                max_ord,
                parent_cluster: None,
            });
        }
    }

    if clusters.len() <= 1 {
        return clusters.into_iter().flat_map(|c| c.paths).collect();
    }

    // Build acyclic prerequisite constraints from wall order over split outer branches.
    let m = clusters.len();
    let mut prereqs: Vec<Vec<usize>> = (0..m).map(|_| Vec::new()).collect();
    for cidx in 0..m {
        if let Some(pidx) = clusters.get(cidx).and_then(|c| c.parent_cluster)
            && let (Some(ch), Some(pr)) = (clusters.get(cidx), clusters.get(pidx))
        {
            if ch.max_ord < pr.min_ord {
                if let Some(slot) = prereqs.get_mut(pidx) {
                    slot.push(cidx);
                }
            } else if pr.max_ord < ch.min_ord
                && let Some(slot) = prereqs.get_mut(cidx)
            {
                slot.push(pidx);
            }
        }
    }

    let mut done = vec![false; m];
    let mut out = Vec::new();
    let mut cursor: Option<(f64, f64)> = None;

    for _ in 0..m {
        let mut best_idx: Option<usize> = None;
        let mut best_score = f64::INFINITY;
        for idx in 0..m {
            if done.get(idx).copied().unwrap_or(true) {
                continue;
            }
            let unlocked = prereqs
                .get(idx)
                .is_none_or(|reqs| reqs.iter().all(|&r| done.get(r).copied().unwrap_or(true)));
            if !unlocked {
                continue;
            }
            let start = clusters
                .get(idx)
                .and_then(|c| c.paths.first())
                .and_then(path_start_end_mm)
                .map(|(s, _)| s)
                .unwrap_or((0.0, 0.0));
            let score = match cursor {
                Some(cur) => (start.0 - cur.0).hypot(start.1 - cur.1),
                None => start.0 + start.1,
            };
            if score < best_score {
                best_score = score;
                best_idx = Some(idx);
            }
        }
        let Some(chosen_idx) = best_idx else {
            break;
        };
        if let Some(d) = done.get_mut(chosen_idx) {
            *d = true;
        }
        if let Some(cluster) = clusters.get_mut(chosen_idx) {
            let cpaths = std::mem::take(&mut cluster.paths);
            if let Some((_, end)) = cpaths.last().and_then(path_start_end_mm) {
                cursor = Some(end);
            }
            out.extend(cpaths);
        }
    }
    // Safety fallback if any item remained (cannot occur since prereqs follow strict ord DAG).
    for (idx, cluster) in clusters.into_iter().enumerate() {
        if !done.get(idx).copied().unwrap_or(true) {
            out.extend(cluster.paths);
        }
    }
    out
}

pub(crate) fn wall_order_indices(ring_count: usize, order: WallOrder) -> Vec<usize> {
    match order {
        WallOrder::InnerOuter => (0..ring_count).rev().collect(),
        WallOrder::OuterInner => (0..ring_count).collect(),
        WallOrder::InnerOuterInner => {
            if ring_count >= 2 {
                let mut order_vec = Vec::with_capacity(ring_count);
                order_vec.push(1);
                order_vec.push(0);
                order_vec.extend(2..ring_count);
                order_vec
            } else {
                (0..ring_count).collect()
            }
        }
    }
}

fn apply_xy_compensations(
    regions: &[ExPolygon],
    contour_delta_mm: f64,
    hole_delta_mm: f64,
    elephant_foot_mm: f64,
) -> Result<Vec<ExPolygon>, SliceError> {
    if regions.is_empty()
        || (contour_delta_mm.abs() <= 1e-6
            && hole_delta_mm.abs() <= 1e-6
            && elephant_foot_mm.abs() <= 1e-6)
    {
        return Ok(regions.to_vec());
    }
    let join = JoinType::Miter { limit: 2.0 };
    let outer_delta_mm = contour_delta_mm - elephant_foot_mm;
    let hole_expand_mm = hole_delta_mm + elephant_foot_mm;
    let mut out = Vec::with_capacity(regions.len());

    for ex in regions {
        let outer_only = vec![ExPolygon::new(ex.outer.clone(), Vec::new())];
        let outer_comp = if outer_delta_mm.abs() <= 1e-6 {
            outer_only
        } else {
            offset(&outer_only, mm_to_nm(outer_delta_mm)?, join)?
        };
        if outer_comp.is_empty() {
            continue;
        }
        if ex.holes.is_empty() {
            out.extend(outer_comp);
            continue;
        }
        let mut hole_polys = Vec::with_capacity(ex.holes.len());
        for hole in &ex.holes {
            let h_ex = [ExPolygon::new(hole.clone(), Vec::new())];
            if hole_expand_mm.abs() <= 1e-6 {
                hole_polys.extend(h_ex);
            } else {
                hole_polys.extend(offset(&h_ex, mm_to_nm(hole_expand_mm)?, join)?);
            }
        }
        if hole_polys.is_empty() {
            out.extend(outer_comp);
        } else {
            out.extend(difference(&outer_comp, &hole_polys)?);
        }
    }

    union_if_multi(out)
}

fn generate_concentric_fill(
    region: &[ExPolygon],
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    flow_ratio: f64,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if region.is_empty() || width_mm <= 0.0 || height_mm <= 0.0 {
        return Ok(Vec::new());
    }
    let spacing_mm = stadium_spacing_mm(width_mm, height_mm);
    let join = JoinType::Miter { limit: 2.0 };
    let mut inset_mm = 0.5 * width_mm;
    let mut current = offset(region, -mm_to_nm(inset_mm)?, join)?;
    if current.is_empty() {
        inset_mm = 0.25 * width_mm;
        current = offset(region, -mm_to_nm(inset_mm)?, join)?;
    }

    let mut out = Vec::new();
    for _ in 0..2000 {
        if current.is_empty() {
            break;
        }
        for ex in current {
            if ex.outer.points.len() >= 3 {
                out.push(ExtrusionPath {
                    role,
                    width_mm,
                    point_widths_mm: Vec::new(),
                    height_mm,
                    speed_mm_s,
                    flow_ratio,
                    points: ex.outer.points,
                    closed: true,
                    object_id: None,
                    fan_percent: None,
                    point_z_mm: Vec::new(),
                    point_heights_mm: Vec::new(),
                    z_top_mm_override: None,
                });
            }
            for hole in ex.holes {
                if hole.points.len() >= 3 {
                    out.push(ExtrusionPath {
                        role,
                        width_mm,
                        point_widths_mm: Vec::new(),
                        height_mm,
                        speed_mm_s,
                        flow_ratio,
                        points: hole.points,
                        closed: true,
                        object_id: None,
                        fan_percent: None,
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    });
                }
            }
        }
        inset_mm += spacing_mm;
        current = offset(region, -mm_to_nm(inset_mm)?, join)?;
    }
    Ok(out)
}

fn path_start_end_mm(path: &ExtrusionPath) -> Option<((f64, f64), (f64, f64))> {
    let first = path.points.first()?.to_mm();
    let last = if path.closed {
        first
    } else {
        path.points.last()?.to_mm()
    };
    Some((first, last))
}

fn nearest_island_idx(
    path: &ExtrusionPath,
    regions: &[ExPolygon],
    centers: &[(f64, f64)],
) -> usize {
    if regions.len() <= 1 || path.points.is_empty() {
        return 0;
    }
    let mut samples = Vec::with_capacity(4);
    if let Some(&first) = path.points.first() {
        samples.push(first);
    }
    if let Some(&mid) = path.points.get(path.points.len() / 2) {
        samples.push(mid);
    }
    if let (Some(&p0), Some(&p1)) = (path.points.first(), path.points.get(1)) {
        samples.push(Point2::new((p0.x + p1.x) / 2, (p0.y + p1.y) / 2));
    }
    for pt in &samples {
        if let Some(idx) = regions.iter().position(|ex| ex.contains_point(*pt)) {
            return idx;
        }
    }
    let ref_mm = samples.first().map(|p| p.to_mm()).unwrap_or((0.0, 0.0));
    centers
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a.0 - ref_mm.0).hypot(a.1 - ref_mm.1);
            let db = (b.0 - ref_mm.0).hypot(b.1 - ref_mm.1);
            da.total_cmp(&db)
        })
        .map(|(i, _)| i)
        .unwrap_or(0)
}

fn greedy_order_paths(mut pool: Vec<ExtrusionPath>, cursor: &mut (f64, f64)) -> Vec<ExtrusionPath> {
    let mut out = Vec::with_capacity(pool.len());
    while !pool.is_empty() {
        let mut best_idx = 0usize;
        let mut best_rev = false;
        let mut best_dist = f64::INFINITY;
        for (i, p) in pool.iter().enumerate() {
            let Some((s, e)) = path_start_end_mm(p) else {
                continue;
            };
            let ds = (s.0 - cursor.0).hypot(s.1 - cursor.1);
            if ds < best_dist {
                best_dist = ds;
                best_idx = i;
                best_rev = false;
            }
            if !p.closed {
                let de = (e.0 - cursor.0).hypot(e.1 - cursor.1);
                if de < best_dist {
                    best_dist = de;
                    best_idx = i;
                    best_rev = true;
                }
            }
        }
        let mut chosen = pool.swap_remove(best_idx);
        if best_rev && !chosen.closed {
            chosen.points.reverse();
            if !chosen.point_widths_mm.is_empty() {
                chosen.point_widths_mm.reverse();
            }
        }
        if let Some((_, end)) = path_start_end_mm(&chosen) {
            *cursor = end;
        }
        out.push(chosen);
    }
    out
}

#[derive(Default)]
struct IslandPathBucket {
    walls: Vec<ExtrusionPath>,
    gap_fill: Vec<ExtrusionPath>,
    surfaces: Vec<ExtrusionPath>,
    internal_solid: Vec<ExtrusionPath>,
    bridges: Vec<ExtrusionPath>,
    sparse: Vec<ExtrusionPath>,
    ironing: Vec<ExtrusionPath>,
}

impl IslandPathBucket {
    fn supports_infill_first(&self, layer_idx: usize, config: &PrintConfig) -> bool {
        layer_idx > 0
            && !layer_idx.is_multiple_of(2)
            && config.process.wall_loops >= 2
            && config.process.wall_order != WallOrder::OuterInner
            && !self.sparse.is_empty()
            && !self.walls.is_empty()
            && self.gap_fill.is_empty()
            && self.surfaces.is_empty()
            && self.bridges.is_empty()
            && self.internal_solid.is_empty()
            && self.ironing.is_empty()
            && !self
                .walls
                .iter()
                .any(|p| p.role == ExtrusionRole::OverhangWall)
    }

    fn first_anchor_mm(&self, infill_first: bool) -> Option<(f64, f64)> {
        let first = if infill_first {
            self.sparse
                .first()
                .or_else(|| self.walls.first())
                .or_else(|| self.gap_fill.first())
                .or_else(|| self.surfaces.first())
                .or_else(|| self.internal_solid.first())
                .or_else(|| self.bridges.first())
                .or_else(|| self.ironing.first())
        } else {
            self.walls
                .first()
                .or_else(|| self.gap_fill.first())
                .or_else(|| self.surfaces.first())
                .or_else(|| self.internal_solid.first())
                .or_else(|| self.bridges.first())
                .or_else(|| self.sparse.first())
                .or_else(|| self.ironing.first())
        };
        first.and_then(|p| path_start_end_mm(p).map(|(s, _)| s))
    }

    fn is_empty(&self) -> bool {
        self.walls.is_empty()
            && self.gap_fill.is_empty()
            && self.surfaces.is_empty()
            && self.internal_solid.is_empty()
            && self.bridges.is_empty()
            && self.sparse.is_empty()
            && self.ironing.is_empty()
    }
}

fn append_ordered_bucket_group(
    group: Vec<ExtrusionPath>,
    cursor_xy: &mut (f64, f64),
    out: &mut Vec<ExtrusionPath>,
) {
    for p in group {
        if let Some((_, end)) = path_start_end_mm(&p) {
            *cursor_xy = end;
        }
        out.push(p);
    }
}

fn order_layer_paths_by_island(
    layer_idx: usize,
    paths: Vec<ExtrusionPath>,
    slice_regions: &[ExPolygon],
    cursor_xy: &mut (f64, f64),
    config: &PrintConfig,
) -> Vec<ExtrusionPath> {
    if paths.is_empty() {
        return paths;
    }
    let island_count = slice_regions.len().max(1);
    let centers: Vec<(f64, f64)> = slice_regions
        .iter()
        .map(|ex| {
            ex.aabb()
                .map(|bb| {
                    let (x0, y0) = bb.min.to_mm();
                    let (x1, y1) = bb.max.to_mm();
                    (0.5 * (x0 + x1), 0.5 * (y0 + y1))
                })
                .unwrap_or((0.0, 0.0))
        })
        .collect();

    let mut adhesion = Vec::new();
    let mut raft = Vec::new();
    let mut support_base = Vec::new();
    let mut support_iface = Vec::new();
    let mut buckets: Vec<IslandPathBucket> = (0..island_count)
        .map(|_| IslandPathBucket::default())
        .collect();

    for path in paths {
        if path.points.len() < 2 {
            continue;
        }
        match path.role {
            ExtrusionRole::Skirt | ExtrusionRole::Brim => adhesion.push(path),
            ExtrusionRole::Raft => raft.push(path),
            ExtrusionRole::Support => support_base.push(path),
            ExtrusionRole::SupportInterface => support_iface.push(path),
            _ => {
                let idx = nearest_island_idx(&path, slice_regions, &centers);
                if let Some(bucket) = buckets.get_mut(idx) {
                    match path.role {
                        ExtrusionRole::OuterWall
                        | ExtrusionRole::InnerWall
                        | ExtrusionRole::OverhangWall => bucket.walls.push(path),
                        ExtrusionRole::GapFill => bucket.gap_fill.push(path),
                        ExtrusionRole::BottomSurface | ExtrusionRole::TopSurface => {
                            bucket.surfaces.push(path);
                        }
                        ExtrusionRole::InternalSolidInfill => bucket.internal_solid.push(path),
                        ExtrusionRole::Bridge | ExtrusionRole::InternalBridge => {
                            bucket.bridges.push(path)
                        }
                        ExtrusionRole::SparseInfill => bucket.sparse.push(path),
                        ExtrusionRole::Ironing => bucket.ironing.push(path),
                        ExtrusionRole::Support
                        | ExtrusionRole::SupportInterface
                        | ExtrusionRole::Skirt
                        | ExtrusionRole::Brim
                        | ExtrusionRole::Raft => {}
                    }
                }
            }
        }
    }

    let mut out = Vec::new();
    for p in adhesion {
        if let Some((_, end)) = path_start_end_mm(&p) {
            *cursor_xy = end;
        }
        out.push(p);
    }
    if !raft.is_empty() {
        let mut closed_raft = Vec::new();
        let mut open_raft = Vec::new();
        for p in raft {
            if p.closed {
                closed_raft.push(p);
            } else {
                open_raft.push(p);
            }
        }
        append_ordered_bucket_group(closed_raft, cursor_xy, &mut out);
        if !open_raft.is_empty() {
            out.extend(greedy_order_paths(open_raft, cursor_xy));
        }
    }
    let has_lowered_iface = support_iface.iter().any(|p| p.z_top_mm_override.is_some());
    if has_lowered_iface {
        let mut lower_iface = Vec::new();
        let mut normal_iface = Vec::new();
        for p in support_iface {
            if p.z_top_mm_override.is_some() {
                lower_iface.push(p);
            } else {
                normal_iface.push(p);
            }
        }
        lower_iface.sort_by(|a, b| {
            a.z_top_mm_override
                .unwrap_or(f64::INFINITY)
                .total_cmp(&b.z_top_mm_override.unwrap_or(f64::INFINITY))
        });
        out.extend(greedy_order_paths(lower_iface, cursor_xy));
        if !support_base.is_empty() {
            out.extend(greedy_order_paths(support_base, cursor_xy));
        }
        if !normal_iface.is_empty() {
            out.extend(greedy_order_paths(normal_iface, cursor_xy));
        }
    } else {
        if !support_base.is_empty() {
            out.extend(greedy_order_paths(support_base, cursor_xy));
        }
        if !support_iface.is_empty() {
            out.extend(greedy_order_paths(support_iface, cursor_xy));
        }
    }

    let mut remaining: Vec<IslandPathBucket> =
        buckets.into_iter().filter(|b| !b.is_empty()).collect();
    while !remaining.is_empty() {
        let mut best_i = 0usize;
        let mut best_dist = f64::INFINITY;
        for (i, b) in remaining.iter().enumerate() {
            let infill_first = b.supports_infill_first(layer_idx, config);
            if let Some(anchor) = b.first_anchor_mm(infill_first) {
                let d = (anchor.0 - cursor_xy.0).hypot(anchor.1 - cursor_xy.1);
                if d < best_dist {
                    best_dist = d;
                    best_i = i;
                }
            }
        }
        let chosen = remaining.swap_remove(best_i);
        if chosen.supports_infill_first(layer_idx, config) {
            if !chosen.sparse.is_empty() {
                out.extend(greedy_order_paths(chosen.sparse, cursor_xy));
            }
            append_ordered_bucket_group(chosen.walls, cursor_xy, &mut out);
        } else {
            append_ordered_bucket_group(chosen.walls, cursor_xy, &mut out);
            append_ordered_bucket_group(chosen.surfaces, cursor_xy, &mut out);
            if !chosen.internal_solid.is_empty() {
                out.extend(greedy_order_paths(chosen.internal_solid, cursor_xy));
            }
            if !chosen.bridges.is_empty() {
                out.extend(greedy_order_paths(chosen.bridges, cursor_xy));
            }
            if !chosen.gap_fill.is_empty() {
                out.extend(greedy_order_paths(chosen.gap_fill, cursor_xy));
            }
            if !chosen.sparse.is_empty() {
                out.extend(greedy_order_paths(chosen.sparse, cursor_xy));
            }
            append_ordered_bucket_group(chosen.ironing, cursor_xy, &mut out);
        }
    }

    out
}

pub(crate) fn push_closed_poly(
    poly: &Polygon,
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    out: &mut Vec<ExtrusionPath>,
) {
    if poly.points.len() >= 3 {
        out.push(ExtrusionPath {
            role,
            width_mm,
            point_widths_mm: Vec::new(),
            height_mm,
            speed_mm_s,
            flow_ratio: 1.0,
            points: poly.points.clone(),
            closed: true,
            object_id: None,
            fan_percent: None,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        });
    }
}

fn append_closed_border_loops(
    polys: &[ExPolygon],
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    out: &mut Vec<ExtrusionPath>,
) {
    for ex in polys {
        push_closed_poly(&ex.outer, role, width_mm, height_mm, speed_mm_s, out);
        for hole in &ex.holes {
            push_closed_poly(hole, role, width_mm, height_mm, speed_mm_s, out);
        }
    }
}

fn path_to_footprint_polys(path: &ExtrusionPath) -> Vec<ExPolygon> {
    if path.closed && path.points.len() >= 3 {
        let mut outer = Polygon::new(path.points.clone());
        outer.ensure_ccw();
        if outer.area_mm2() > 1e-4 {
            return vec![ExPolygon::new(outer, Vec::new())];
        }
    }
    let hw = 0.5 * path.width_mm.max(0.4);
    let mut rects = Vec::new();
    let seg_count = if path.closed {
        path.points.len()
    } else {
        path.points.len().saturating_sub(1)
    };
    let n = path.points.len();
    for i in 0..seg_count {
        let (Some(&a), Some(&b)) = (path.points.get(i), path.points.get((i + 1) % n)) else {
            continue;
        };
        let (ax, ay) = a.to_mm();
        let (bx, by) = b.to_mm();
        let dx = bx - ax;
        let dy = by - ay;
        let len = dx.hypot(dy);
        if len <= 1e-4 {
            continue;
        }
        let tx = (dx / len) * hw;
        let ty = (dy / len) * hw;
        let nx = -ty;
        let ny = tx;
        if let (Ok(c0), Ok(c1), Ok(c2), Ok(c3)) = (
            Point2::from_mm(ax - tx - nx, ay - ty - ny),
            Point2::from_mm(bx + tx - nx, by + ty - ny),
            Point2::from_mm(bx + tx + nx, by + ty + ny),
            Point2::from_mm(ax - tx + nx, ay - ty + ny),
        ) {
            rects.push(ExPolygon::new(
                Polygon::new(vec![c0, c1, c2, c3]),
                Vec::new(),
            ));
        }
    }
    rects
}

fn build_raft_layers(
    layers: &mut Vec<SlicedLayer>,
    config: &PrintConfig,
) -> Result<Vec<ExPolygon>, SliceError> {
    let n_raft = config.process.raft_layers as usize;
    if n_raft == 0 || layers.is_empty() {
        return Ok(layers
            .first()
            .map(|l| l.slice_regions.clone())
            .unwrap_or_default());
    }

    let seed_layer = layers
        .first()
        .filter(|l| !l.slice_regions.is_empty() || !l.paths.is_empty())
        .or_else(|| layers.iter().find(|l| !l.slice_regions.is_empty()));
    let mut seed_regions: Vec<ExPolygon> = Vec::new();
    if let Some(l0) = seed_layer {
        seed_regions.extend(l0.slice_regions.iter().cloned());
        for p in &l0.paths {
            if matches!(
                p.role,
                ExtrusionRole::Support | ExtrusionRole::SupportInterface
            ) {
                seed_regions.extend(path_to_footprint_polys(p));
            }
        }
    }
    if seed_regions.is_empty() {
        return Ok(Vec::new());
    }

    let join = JoinType::Round {
        arc_tolerance_nm: 25_000,
    };
    let unified_seed = union(&seed_regions)?;
    let raft_footprint = if config.process.raft_expansion_mm > 1e-6 {
        offset(
            &unified_seed,
            mm_to_nm(config.process.raft_expansion_mm)?,
            join,
        )?
    } else {
        unified_seed
    };
    if raft_footprint.is_empty() {
        return Ok(Vec::new());
    }

    let nom_h = config.process.layer_height_mm;
    let first_h = config.process.first_layer_height_mm;
    let solid_w = config.process.solid_infill_width_mm;
    let base_w = solid_w.max(config.machine.nozzle_diameter_mm * 1.25);
    let miter = JoinType::Miter { limit: 2.0 };
    let first_density = config.process.raft_first_layer_density.clamp(0.20, 1.0);

    let mut raft_layers = Vec::with_capacity(n_raft);
    let mut cur_z = 0.0_f64;
    let mut cursor = (0.0_f64, 0.0_f64);

    for r in 0..n_raft {
        let is_bottom = r == 0;
        let is_top = r + 1 == n_raft;
        let h = if is_bottom { first_h } else { nom_h };
        cur_z += h;

        let (w, spacing, speed, monotonic) = if is_bottom && n_raft == 1 {
            let base_sp = stadium_spacing_mm(solid_w, h);
            let sp = (base_sp / first_density).max(base_sp);
            (solid_w, sp, config.process.first_layer_speed_mm_s, true)
        } else if is_bottom {
            let base_sp = stadium_spacing_mm(base_w, h);
            let sp = (base_w / first_density).max(base_sp);
            (base_w, sp, config.process.first_layer_speed_mm_s, false)
        } else if is_top {
            let base_sp = stadium_spacing_mm(solid_w, h);
            let sp = (base_sp / 0.92).max(base_sp);
            let spd = config
                .process
                .support
                .interface_speed_mm_s
                .min(config.process.effective_solid_infill_speed_mm_s());
            (solid_w, sp, spd, true)
        } else {
            let base_sp = stadium_spacing_mm(solid_w, h);
            let sp = (solid_w / 0.65).max(base_sp);
            let spd = config
                .process
                .support
                .speed_mm_s
                .min(config.process.effective_solid_infill_speed_mm_s());
            (solid_w, sp, spd, false)
        };
        let angle = if r.is_multiple_of(2) { 0.0 } else { FRAC_PI_2 };

        let border_polys = offset(&raft_footprint, -mm_to_nm(0.5 * w)?, miter)?;
        let hatch_polys = offset(&raft_footprint, -mm_to_nm(w)?, miter)?;
        let hatch_region = if hatch_polys.is_empty() {
            border_polys.as_slice()
        } else {
            hatch_polys.as_slice()
        };

        let mut paths = Vec::new();
        append_closed_border_loops(&border_polys, ExtrusionRole::Raft, w, h, speed, &mut paths);
        for p in &paths {
            if let Some((_, end)) = path_start_end_mm(p) {
                cursor = end;
            }
        }
        let hatch_paths = generate_rectilinear_hatch(
            hatch_region,
            angle,
            spacing,
            0.0,
            monotonic,
            ExtrusionRole::Raft,
            w,
            h,
            speed,
            1.0,
        )?;
        paths.extend(greedy_order_paths(hatch_paths, &mut cursor));
        let (fan_percent, estimated_time_s) = apply_flow_and_cooling(r, &mut paths, config);

        raft_layers.push(SlicedLayer {
            index: r,
            z_top_mm: cur_z,
            height_mm: h,
            slice_regions: Vec::new(),
            paths,
            fan_percent,
            estimated_time_s,
            object_id: None,
        });
    }

    let z_shift = cur_z + config.process.raft_contact_z_distance_mm;
    for (p_idx, layer) in layers.iter_mut().enumerate() {
        layer.index = n_raft + p_idx;
        layer.z_top_mm += z_shift;
        for p in &mut layer.paths {
            if let Some(ref mut z_ov) = p.z_top_mm_override {
                *z_ov += z_shift;
            }
        }
        let (fan_percent, estimated_time_s) =
            apply_flow_and_cooling(layer.index, &mut layer.paths, config);
        layer.fan_percent = fan_percent;
        layer.estimated_time_s = estimated_time_s;
    }

    let part_layers = std::mem::take(layers);
    raft_layers.extend(part_layers);
    *layers = raft_layers;

    Ok(raft_footprint)
}

fn detect_mouse_ear_corners(outer: &Polygon, max_angle_deg: f64) -> Vec<Point2> {
    let mut simp = simplify(outer, 10_000);
    simp.ensure_ccw();
    let n = simp.points.len();
    if n < 3 {
        return Vec::new();
    }
    let mut corners = Vec::new();
    for i in 0..n {
        let prev = simp.points.get((i + n - 1) % n).copied();
        let curr = simp.points.get(i).copied();
        let next = simp.points.get((i + 1) % n).copied();
        let (Some(p_prev), Some(p_curr), Some(p_next)) = (prev, curr, next) else {
            continue;
        };
        let (x0, y0) = p_prev.to_mm();
        let (x1, y1) = p_curr.to_mm();
        let (x2, y2) = p_next.to_mm();
        let e_in = (x1 - x0, y1 - y0);
        let e_out = (x2 - x1, y2 - y1);
        if e_in.0.hypot(e_in.1) < 1e-3 || e_out.0.hypot(e_out.1) < 1e-3 {
            continue;
        }
        let cross = e_in.0 * e_out.1 - e_in.1 * e_out.0;
        if cross <= 0.0 {
            continue;
        }
        let dot = e_in.0 * e_out.0 + e_in.1 * e_out.1;
        let interior_deg = (PI - cross.atan2(dot)).to_degrees();
        if interior_deg <= max_angle_deg + 1e-6 {
            corners.push(p_curr);
        }
    }
    corners
}

fn circle_expolygon(center: Point2, radius_mm: f64) -> Result<ExPolygon, SliceError> {
    let (cx, cy) = center.to_mm();
    let n_segs = ((TAU * radius_mm / 0.4).ceil() as usize).clamp(24, 64);
    let mut pts = Vec::with_capacity(n_segs);
    for s in 0..n_segs {
        let ang = (s as f64) * TAU / (n_segs as f64);
        pts.push(Point2::from_mm(
            cx + radius_mm * ang.cos(),
            cy + radius_mm * ang.sin(),
        )?);
    }
    Ok(ExPolygon::new(Polygon::new(pts), Vec::new()))
}

struct BrimResult {
    paths: Vec<ExtrusionPath>,
    ear_regions: Vec<ExPolygon>,
    outer_clearance_mm: f64,
}

fn generate_brim_paths(
    layer0: &[ExPolygon],
    height_mm: f64,
    config: &PrintConfig,
) -> Result<BrimResult, SliceError> {
    if layer0.is_empty() || config.process.raft_layers > 0 {
        return Ok(BrimResult {
            paths: Vec::new(),
            ear_regions: Vec::new(),
            outer_clearance_mm: 0.0,
        });
    }
    let mode = config.process.effective_brim_type();
    if mode == BrimType::NoBrim {
        return Ok(BrimResult {
            paths: Vec::new(),
            ear_regions: Vec::new(),
            outer_clearance_mm: 0.0,
        });
    }

    let join = JoinType::Round {
        arc_tolerance_nm: 25_000,
    };
    let w = config.process.outer_wall_width_mm;
    let speed = config.process.first_layer_speed_mm_s;
    let gap = config.process.brim_object_gap_mm;
    let spacing = stadium_spacing_mm(w, height_mm);

    if mode == BrimType::MouseEars {
        let ear_r = 0.5 * config.process.brim_ear_diameter_mm;
        let mut discs = Vec::new();
        for ex in layer0 {
            for corner in detect_mouse_ear_corners(&ex.outer, config.process.brim_ear_max_angle_deg)
            {
                discs.push(circle_expolygon(corner, ear_r)?);
            }
        }
        if discs.is_empty() {
            return Ok(BrimResult {
                paths: Vec::new(),
                ear_regions: Vec::new(),
                outer_clearance_mm: 0.0,
            });
        }
        let ears_union = union(&discs)?;
        let exclusion = if gap > 1e-6 {
            offset(layer0, mm_to_nm(gap)?, join)?
        } else {
            layer0.to_vec()
        };
        let ear_regions = difference(&ears_union, &exclusion)?;
        let paths =
            generate_concentric_fill(&ear_regions, ExtrusionRole::Brim, w, height_mm, speed, 1.0)?;
        return Ok(BrimResult {
            paths,
            ear_regions,
            outer_clearance_mm: 0.0,
        });
    }

    let loops = ((config.process.brim_width_mm / spacing).ceil() as usize).max(1);
    let mut paths = Vec::new();
    let mut outer_clearance_mm = 0.0_f64;

    if matches!(mode, BrimType::OuterOnly | BrimType::OuterAndInner) {
        for i in (0..loops).rev() {
            let delta = gap + 0.5 * w + (i as f64) * spacing;
            let brim_polys = offset(layer0, mm_to_nm(delta)?, join)?;
            for ex in brim_polys {
                push_closed_poly(
                    &ex.outer,
                    ExtrusionRole::Brim,
                    w,
                    height_mm,
                    speed,
                    &mut paths,
                );
            }
        }
        outer_clearance_mm = gap + config.process.brim_width_mm;
    }

    if matches!(mode, BrimType::InnerOnly | BrimType::OuterAndInner) {
        let raw_holes: Vec<ExPolygon> = layer0
            .iter()
            .flat_map(|ex| ex.holes.iter())
            .filter(|h| h.points.len() >= 3)
            .map(|h| ExPolygon::new(h.clone(), Vec::new()))
            .collect();
        if !raw_holes.is_empty() {
            let hole_voids = difference(&raw_holes, layer0)?;
            if !hole_voids.is_empty() {
                let mut inner_rings = Vec::new();
                for i in 0..loops {
                    let delta = gap + 0.5 * w + (i as f64) * spacing;
                    let inset_polys = offset(&hole_voids, -mm_to_nm(delta)?, join)?;
                    if inset_polys.is_empty() {
                        break;
                    }
                    inner_rings.push(inset_polys);
                }
                for ring in inner_rings.into_iter().rev() {
                    for ex in ring {
                        push_closed_poly(
                            &ex.outer,
                            ExtrusionRole::Brim,
                            w,
                            height_mm,
                            speed,
                            &mut paths,
                        );
                    }
                }
            }
        }
    }

    Ok(BrimResult {
        paths,
        ear_regions: Vec::new(),
        outer_clearance_mm,
    })
}

fn append_skirt_and_draft_shield(
    layers: &mut [SlicedLayer],
    layer0_adhesion_base: &[ExPolygon],
    brim: BrimResult,
    config: &PrintConfig,
) -> Result<(), SliceError> {
    if layers.is_empty() {
        return Ok(());
    }
    let BrimResult {
        paths: brim_paths,
        ear_regions,
        outer_clearance_mm,
    } = brim;

    let skirt_layers = config.process.effective_skirt_layers(layers.len());
    let skirt_loops = config.process.effective_skirt_loops();
    let w = config.process.outer_wall_width_mm;

    let mut skirt_contour_loops: Vec<Vec<Polygon>> = Vec::new();
    if skirt_layers > 0 && skirt_loops > 0 {
        let join = JoinType::Round {
            arc_tolerance_nm: 25_000,
        };
        let layer0_h = layers
            .first()
            .map(|l| l.height_mm)
            .unwrap_or(config.process.first_layer_height_mm);
        let loop_spacing = if skirt_layers > 1 {
            stadium_spacing_mm(w, config.process.layer_height_mm)
        } else {
            stadium_spacing_mm(w, layer0_h)
        };

        let mut base_polys: Option<Vec<ExPolygon>> = None;
        let mut base_delta = outer_clearance_mm + config.process.skirt_distance_mm;

        if config.process.draft_shield != DraftShieldMode::Disabled {
            let mut hull_pts: Vec<Point2> = Vec::new();
            for ex in layer0_adhesion_base {
                hull_pts.extend(ex.outer.points.iter().copied());
            }
            for ex in &ear_regions {
                hull_pts.extend(ex.outer.points.iter().copied());
            }
            for bp in &brim_paths {
                hull_pts.extend(bp.points.iter().copied());
            }
            for layer in layers.iter().take(skirt_layers) {
                for ex in &layer.slice_regions {
                    hull_pts.extend(ex.outer.points.iter().copied());
                }
                for p in &layer.paths {
                    if matches!(
                        p.role,
                        ExtrusionRole::Support
                            | ExtrusionRole::SupportInterface
                            | ExtrusionRole::Raft
                    ) {
                        hull_pts.extend(p.points.iter().copied());
                    }
                }
            }
            if let Some(hull) = convex_hull_2d(&hull_pts) {
                base_polys = Some(vec![ExPolygon::new(hull, Vec::new())]);
                base_delta = config.process.skirt_distance_mm + 0.5 * w;
            }
        }

        let base = if let Some(b) = base_polys {
            b
        } else if skirt_layers > 1 {
            let mut covered: Vec<ExPolygon> = layer0_adhesion_base.to_vec();
            covered.extend(ear_regions.iter().cloned());
            for layer in layers.iter().take(skirt_layers) {
                covered.extend(layer.slice_regions.iter().cloned());
            }
            union(&covered)?
        } else if ear_regions.is_empty() {
            layer0_adhesion_base.to_vec()
        } else {
            union(&[layer0_adhesion_base, ear_regions.as_slice()].concat())?
        };

        if !base.is_empty() {
            for i in 0..skirt_loops {
                let delta = base_delta + (f64::from(i)) * loop_spacing;
                let skirt_polys = offset(&base, mm_to_nm(delta)?, join)?;
                let mut ring = Vec::new();
                for ex in skirt_polys {
                    if ex.outer.points.len() >= 3 {
                        ring.push(ex.outer);
                    }
                }
                if !ring.is_empty() {
                    skirt_contour_loops.push(ring);
                }
            }
        }
    }

    let mut brim_holder = Some(brim_paths);
    let max_touch = skirt_layers.max(usize::from(
        brim_holder.as_ref().is_some_and(|p| !p.is_empty()),
    ));
    for (k, layer) in layers.iter_mut().enumerate().take(max_touch) {
        let mut prefix = Vec::new();
        if k < skirt_layers {
            let speed = if k == 0 {
                config.process.first_layer_speed_mm_s
            } else {
                config.process.outer_wall_speed_mm_s
            };
            for ring in &skirt_contour_loops {
                for poly in ring {
                    push_closed_poly(
                        poly,
                        ExtrusionRole::Skirt,
                        w,
                        layer.height_mm,
                        speed,
                        &mut prefix,
                    );
                }
            }
        }
        if k == 0
            && let Some(bp) = brim_holder.take()
        {
            prefix.extend(bp);
        }
        if !prefix.is_empty() {
            prefix.extend(std::mem::take(&mut layer.paths));
            layer.paths = prefix;
            let (fan_percent, estimated_time_s) =
                apply_flow_and_cooling(layer.index, &mut layer.paths, config);
            layer.fan_percent = fan_percent;
            layer.estimated_time_s = estimated_time_s;
        }
    }

    Ok(())
}

fn apply_plate_adhesion(
    layers: &mut Vec<SlicedLayer>,
    config: &PrintConfig,
) -> Result<(), SliceError> {
    if layers.is_empty() {
        return Ok(());
    }
    let layer0_adhesion_base = build_raft_layers(layers, config)?;
    let layer0_h = layers
        .first()
        .map(|l| l.height_mm)
        .unwrap_or(config.process.first_layer_height_mm);
    let brim = if config.process.raft_layers == 0 {
        let regions0 = layers
            .first()
            .map(|l| l.slice_regions.as_slice())
            .unwrap_or(&[]);
        generate_brim_paths(regions0, layer0_h, config)?
    } else {
        BrimResult {
            paths: Vec::new(),
            ear_regions: Vec::new(),
            outer_clearance_mm: 0.0,
        }
    };
    append_skirt_and_draft_shield(layers, &layer0_adhesion_base, brim, config)
}

#[allow(clippy::too_many_arguments)]
fn flush_hatch_pts(
    pts: &mut Vec<Point2>,
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    flow_ratio: f64,
    paths: &mut Vec<ExtrusionPath>,
) {
    if pts.len() >= 2 {
        paths.push(ExtrusionPath {
            role,
            width_mm,
            point_widths_mm: Vec::new(),
            height_mm,
            speed_mm_s,
            flow_ratio,
            points: std::mem::take(pts),
            closed: false,
            object_id: None,
            fan_percent: None,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        });
    } else {
        pts.clear();
    }
}

#[cfg(test)]
fn point_in_region(region: &[ExPolygon], p: Point2) -> bool {
    region.iter().any(|ex| ex.contains_point(p))
}

pub(crate) struct HatchSeg {
    pub(crate) row: i64,
    pub(crate) u0: f64,
    pub(crate) u1: f64,
    u_mid: f64,
    pub(crate) v_mid: f64,
    pa: Point2,
    pb: Point2,
}

fn unlock_hatch_dependents(
    chosen: usize,
    deps: &[Vec<usize>],
    in_deg: &mut [usize],
    ready: &mut Vec<usize>,
) {
    let Some(nexts) = deps.get(chosen) else {
        return;
    };
    for &nxt in nexts {
        if let Some(deg) = in_deg.get_mut(nxt)
            && *deg > 0
        {
            *deg -= 1;
            if *deg == 0 {
                ready.push(nxt);
            }
        }
    }
}

fn build_monotonic_hatch_deps(
    segs: &[HatchSeg],
    row_runs: &[(i64, usize, usize)],
    spacing_mm: f64,
    cos_a: f64,
    sin_a: f64,
    chain_mask: &MaskClipIndex,
) -> (Vec<Vec<usize>>, Vec<usize>) {
    let n = segs.len();
    let mut deps: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut in_deg: Vec<usize> = vec![0; n];
    for w in row_runs.windows(2) {
        let (Some(&(r0, s0, e0)), Some(&(r1, s1, e1))) = (w.first(), w.get(1)) else {
            continue;
        };
        if r1 != r0 + 1 {
            continue;
        }
        for i in s0..e0 {
            let Some(si) = segs.get(i) else {
                continue;
            };
            for j in s1..e1 {
                let Some(sj) = segs.get(j) else {
                    continue;
                };
                let u_lo = si.u0.max(sj.u0);
                let u_hi = si.u1.min(sj.u1);
                if u_hi < u_lo - 0.5 * spacing_mm {
                    continue;
                }
                let v_test = 0.5 * (si.v_mid + sj.v_mid);
                let connected = if u_hi >= u_lo {
                    let span = u_hi - u_lo;
                    [u_lo + 0.25 * span, 0.5 * (u_lo + u_hi), u_lo + 0.75 * span]
                        .into_iter()
                        .any(|u_t| {
                            let x = u_t * cos_a - v_test * sin_a;
                            let y = u_t * sin_a + v_test * cos_a;
                            Point2::from_mm(x, y).is_ok_and(|pt| chain_mask.contains_point(pt))
                        })
                } else {
                    let u_t = 0.5 * (u_lo + u_hi);
                    let x = u_t * cos_a - v_test * sin_a;
                    let y = u_t * sin_a + v_test * cos_a;
                    Point2::from_mm(x, y).is_ok_and(|pt| chain_mask.contains_point(pt))
                };
                if connected {
                    if let Some(list) = deps.get_mut(i) {
                        list.push(j);
                    }
                    if let Some(deg) = in_deg.get_mut(j) {
                        *deg += 1;
                    }
                }
            }
        }
    }
    (deps, in_deg)
}

#[allow(clippy::too_many_arguments)]
fn chain_hatch_monotonic(
    segs: &[HatchSeg],
    row_runs: &[(i64, usize, usize)],
    spacing_mm: f64,
    cos_a: f64,
    sin_a: f64,
    max_link_mm: f64,
    chain_mask: &MaskClipIndex,
    check_endpoints: bool,
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    flow_ratio: f64,
) -> Vec<ExtrusionPath> {
    let n = segs.len();
    let (deps, mut in_deg) =
        build_monotonic_hatch_deps(segs, row_runs, spacing_mm, cos_a, sin_a, chain_mask);
    let mut ready: Vec<usize> = (0..n)
        .filter(|&i| in_deg.get(i).copied() == Some(0))
        .collect();
    let mut paths: Vec<ExtrusionPath> = Vec::new();
    let mut current_pts: Vec<Point2> = Vec::new();

    while !ready.is_empty() {
        if let Some(&last_pt) = current_pts.last() {
            let mut best_chain: Option<(usize, Point2, Point2, f64)> = None;
            let mut best_jump: Option<(usize, Point2, Point2, f64, i64)> = None;
            for (pos, &cand_idx) in ready.iter().enumerate() {
                let Some(seg) = segs.get(cand_idx) else {
                    continue;
                };
                for (entry_pt, exit_pt) in [(seg.pa, seg.pb), (seg.pb, seg.pa)] {
                    let d = last_pt.distance_mm(entry_pt);
                    let better_jump = best_jump.is_none_or(|(_, _, _, bd, br)| {
                        d < bd - 1e-6 || ((d - bd).abs() <= 1e-6 && seg.row < br)
                    });
                    if better_jump {
                        best_jump = Some((pos, entry_pt, exit_pt, d, seg.row));
                    }
                    if d <= max_link_mm
                        && best_chain.is_none_or(|(_, _, _, bd)| d < bd)
                        && chain_mask.segment_inside_same_region(last_pt, entry_pt, check_endpoints)
                    {
                        best_chain = Some((pos, entry_pt, exit_pt, d));
                    }
                }
            }
            if let Some((pos, entry_pt, exit_pt, _)) = best_chain {
                let chosen = ready.remove(pos);
                if entry_pt != last_pt {
                    current_pts.push(entry_pt);
                }
                current_pts.push(exit_pt);
                unlock_hatch_dependents(chosen, &deps, &mut in_deg, &mut ready);
            } else {
                flush_hatch_pts(
                    &mut current_pts,
                    role,
                    width_mm,
                    height_mm,
                    speed_mm_s,
                    flow_ratio,
                    &mut paths,
                );
                if let Some((pos, entry_pt, exit_pt, _, _)) = best_jump {
                    let chosen = ready.remove(pos);
                    current_pts = vec![entry_pt, exit_pt];
                    unlock_hatch_dependents(chosen, &deps, &mut in_deg, &mut ready);
                } else {
                    let chosen = ready.remove(0);
                    unlock_hatch_dependents(chosen, &deps, &mut in_deg, &mut ready);
                }
            }
        } else {
            let chosen = ready.remove(0);
            if let Some(seg) = segs.get(chosen) {
                current_pts = vec![seg.pa, seg.pb];
            }
            unlock_hatch_dependents(chosen, &deps, &mut in_deg, &mut ready);
        }
    }

    flush_hatch_pts(
        &mut current_pts,
        role,
        width_mm,
        height_mm,
        speed_mm_s,
        flow_ratio,
        &mut paths,
    );
    paths
}

#[allow(clippy::too_many_arguments)]
fn chain_hatch_strip(
    segs: &[HatchSeg],
    row_runs: &[(i64, usize, usize)],
    seg_run_idx: &[usize],
    max_link_mm: f64,
    chain_mask: &MaskClipIndex,
    check_endpoints: bool,
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    flow_ratio: f64,
) -> Vec<ExtrusionPath> {
    let n = segs.len();
    let Some(seg0) = segs.first() else {
        return Vec::new();
    };
    let mut visited = vec![false; n];
    if let Some(v0) = visited.first_mut() {
        *v0 = true;
    }
    let mut remaining = n - 1;
    let mut next_unvisited = 1usize;
    let mut cur_run_idx = seg_run_idx.first().copied().unwrap_or(0);
    let mut paths: Vec<ExtrusionPath> = Vec::new();
    let mut current_pts: Vec<Point2> = vec![seg0.pa, seg0.pb];

    while remaining > 0 {
        let Some(&last_pt) = current_pts.last() else {
            break;
        };
        let run_lo = cur_run_idx.saturating_sub(2);
        let run_hi = (cur_run_idx + 2).min(row_runs.len().saturating_sub(1));
        let mut best_chain: Option<(usize, Point2, Point2, f64)> = None;
        for run_idx in run_lo..=run_hi {
            let Some(&(_, s, e)) = row_runs.get(run_idx) else {
                continue;
            };
            for cand_idx in s..e {
                if visited.get(cand_idx).copied().unwrap_or(true) {
                    continue;
                }
                let Some(seg) = segs.get(cand_idx) else {
                    continue;
                };
                for (entry_pt, exit_pt) in [(seg.pa, seg.pb), (seg.pb, seg.pa)] {
                    let d = last_pt.distance_mm(entry_pt);
                    if d <= max_link_mm
                        && best_chain.is_none_or(|(_, _, _, bd)| d < bd)
                        && chain_mask.segment_inside_same_region(last_pt, entry_pt, check_endpoints)
                    {
                        best_chain = Some((cand_idx, entry_pt, exit_pt, d));
                    }
                }
            }
        }

        if let Some((chosen, entry_pt, exit_pt, _)) = best_chain {
            if let Some(v) = visited.get_mut(chosen) {
                *v = true;
            }
            remaining -= 1;
            cur_run_idx = seg_run_idx.get(chosen).copied().unwrap_or(cur_run_idx);
            if entry_pt != last_pt {
                current_pts.push(entry_pt);
            }
            current_pts.push(exit_pt);
        } else {
            flush_hatch_pts(
                &mut current_pts,
                role,
                width_mm,
                height_mm,
                speed_mm_s,
                flow_ratio,
                &mut paths,
            );
            while next_unvisited < n && visited.get(next_unvisited).copied().unwrap_or(true) {
                next_unvisited += 1;
            }
            let mut best_jump: Option<(usize, Point2, Point2, f64)> = None;
            for cand_idx in next_unvisited..n {
                if visited.get(cand_idx).copied().unwrap_or(true) {
                    continue;
                }
                let Some(seg) = segs.get(cand_idx) else {
                    continue;
                };
                for (entry_pt, exit_pt) in [(seg.pa, seg.pb), (seg.pb, seg.pa)] {
                    let d = last_pt.distance_mm(entry_pt);
                    if best_jump.is_none_or(|(_, _, _, bd)| d < bd) {
                        best_jump = Some((cand_idx, entry_pt, exit_pt, d));
                    }
                }
            }
            let Some((chosen, entry_pt, exit_pt, _)) = best_jump else {
                break;
            };
            if let Some(v) = visited.get_mut(chosen) {
                *v = true;
            }
            remaining -= 1;
            cur_run_idx = seg_run_idx.get(chosen).copied().unwrap_or(0);
            current_pts = vec![entry_pt, exit_pt];
        }
    }

    flush_hatch_pts(
        &mut current_pts,
        role,
        width_mm,
        height_mm,
        speed_mm_s,
        flow_ratio,
        &mut paths,
    );
    paths
}

fn scanline_intersect_ring(
    pts: &[Point2],
    cos_a: f64,
    sin_a: f64,
    spacing_mm: f64,
    phase_offset_mm: f64,
    k_min: i64,
    row_hits: &mut [Vec<f64>],
) {
    let n = pts.len();
    if n < 3 || row_hits.is_empty() {
        return;
    }
    let k_max = k_min + (row_hits.len() as i64) - 1;
    let rot_pts: Vec<(f64, f64)> = pts
        .iter()
        .map(|p| {
            let (x, y) = p.to_mm();
            (x * cos_a + y * sin_a, -x * sin_a + y * cos_a)
        })
        .collect();

    for i in 0..n {
        let (Some(&(u0, v0)), Some(&(u1, v1))) = (rot_pts.get(i), rot_pts.get((i + 1) % n)) else {
            continue;
        };
        let (lo_v, hi_v) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
        if hi_v - lo_v <= 1e-12 {
            continue;
        }
        let k0 = (((lo_v - phase_offset_mm) / spacing_mm).floor() as i64 - 1).max(k_min);
        let k1 = (((hi_v - phase_offset_mm) / spacing_mm).ceil() as i64 + 1).min(k_max);
        let inv_dv = 1.0 / (v1 - v0);
        for k in k0..=k1 {
            let vk = (k as f64) * spacing_mm + phase_offset_mm;
            if vk >= lo_v && vk < hi_v {
                let t = ((vk - v0) * inv_dv).clamp(0.0, 1.0);
                let u_hit = u0 + t * (u1 - u0);
                if let Some(bucket) = row_hits.get_mut((k - k_min) as usize) {
                    bucket.push(u_hit);
                }
            }
        }
    }
}

pub(crate) struct HatchSegmentsGrid {
    pub(crate) cos_a: f64,
    pub(crate) sin_a: f64,
    pub(crate) k_start: i64,
    pub(crate) count: usize,
    pub(crate) segs: Vec<HatchSeg>,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn extract_rectilinear_hatch_segments(
    region: &[ExPolygon],
    angle_rad: f64,
    spacing_mm: f64,
    phase_offset_mm: f64,
    min_seg_mm: f64,
) -> Result<Option<HatchSegmentsGrid>, SliceError> {
    if region.is_empty() || spacing_mm <= 0.0 {
        return Ok(None);
    }
    let Some(aabb) = region_aabb(region) else {
        return Ok(None);
    };
    let (min_x, min_y) = aabb.min.to_mm();
    let (max_x, max_y) = aabb.max.to_mm();
    let cos_a = angle_rad.cos();
    let sin_a = angle_rad.sin();

    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for (cx, cy) in [
        (min_x, min_y),
        (max_x, min_y),
        (max_x, max_y),
        (min_x, max_y),
    ] {
        let v = -cx * sin_a + cy * cos_a;
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }

    let k_start = ((v_min - phase_offset_mm) / spacing_mm).floor() as i64 - 1;
    let k_end = ((v_max - phase_offset_mm) / spacing_mm).ceil() as i64 + 1;
    let count = k_end.saturating_sub(k_start).clamp(0, 100_000) as usize;
    let mut row_hits: Vec<Vec<f64>> = (0..=count).map(|_| Vec::new()).collect();

    for ex in region {
        scanline_intersect_ring(
            &ex.outer.points,
            cos_a,
            sin_a,
            spacing_mm,
            phase_offset_mm,
            k_start,
            &mut row_hits,
        );
        for hole in &ex.holes {
            scanline_intersect_ring(
                &hole.points,
                cos_a,
                sin_a,
                spacing_mm,
                phase_offset_mm,
                k_start,
                &mut row_hits,
            );
        }
    }

    let mut segs: Vec<HatchSeg> = Vec::new();
    for (row_off, mut hits) in row_hits.into_iter().enumerate() {
        let k = k_start + (row_off as i64);
        let vk = (k as f64) * spacing_mm + phase_offset_mm;
        if vk < v_min - 1e-4 || vk > v_max + 1e-4 || hits.len() < 2 {
            continue;
        }
        hits.sort_by(f64::total_cmp);
        for &[u0_s, u1_s] in hits.as_chunks::<2>().0 {
            if u1_s - u0_s < min_seg_mm {
                continue;
            }
            let ax = u0_s * cos_a - vk * sin_a;
            let ay = u0_s * sin_a + vk * cos_a;
            let bx = u1_s * cos_a - vk * sin_a;
            let by = u1_s * sin_a + vk * cos_a;
            let pa = Point2::from_mm(ax, ay)?;
            let pb = Point2::from_mm(bx, by)?;
            segs.push(HatchSeg {
                row: k,
                u0: u0_s,
                u1: u1_s,
                u_mid: 0.5 * (u0_s + u1_s),
                v_mid: vk,
                pa,
                pb,
            });
        }
    }
    Ok(Some(HatchSegmentsGrid {
        cos_a,
        sin_a,
        k_start,
        count,
        segs,
    }))
}

struct SparseSegGrid {
    segs: Vec<(f64, f64, f64, f64)>,
    cells: std::collections::HashMap<(i32, i32), Vec<usize>>,
}

impl SparseSegGrid {
    fn from_paths(paths: &[ExtrusionPath]) -> Self {
        let mut segs = Vec::new();
        let mut cells: std::collections::HashMap<(i32, i32), Vec<usize>> =
            std::collections::HashMap::new();
        for p in paths {
            let n = p.points.len();
            if n < 2 {
                continue;
            }
            let edges = if p.closed { n } else { n - 1 };
            for i in 0..edges {
                let (Some(&a), Some(&b)) = (p.points.get(i), p.points.get((i + 1) % n)) else {
                    continue;
                };
                let (ax, ay) = a.to_mm();
                let (bx, by) = b.to_mm();
                if (bx - ax).hypot(by - ay) <= 1e-4 {
                    continue;
                }
                let s_idx = segs.len();
                segs.push((ax, ay, bx, by));
                let gx0 = ax.min(bx).floor() as i32;
                let gx1 = ax.max(bx).floor() as i32;
                let gy0 = ay.min(by).floor() as i32;
                let gy1 = ay.max(by).floor() as i32;
                for gx in gx0..=gx1 {
                    for gy in gy0..=gy1 {
                        cells.entry((gx, gy)).or_default().push(s_idx);
                    }
                }
            }
        }
        Self { segs, cells }
    }

    fn min_dist_to_pt(&self, px: f64, py: f64) -> f64 {
        let cx = px.floor() as i32;
        let cy = py.floor() as i32;
        let mut best2 = f64::INFINITY;
        for dx in -1..=1 {
            for dy in -1..=1 {
                let Some(list) = self.cells.get(&(cx + dx, cy + dy)) else {
                    continue;
                };
                for &s_idx in list {
                    let Some(&(ax, ay, bx, by)) = self.segs.get(s_idx) else {
                        continue;
                    };
                    let abx = bx - ax;
                    let aby = by - ay;
                    let ab2 = abx * abx + aby * aby;
                    let t = if ab2 > 1e-12 {
                        (((px - ax) * abx + (py - ay) * aby) / ab2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let qx = ax + t * abx;
                    let qy = ay + t * aby;
                    best2 = best2.min((px - qx) * (px - qx) + (py - qy) * (py - qy));
                }
            }
        }
        best2.sqrt()
    }

    fn scanline_hits_in_u_range(
        &self,
        vk: f64,
        cos_a: f64,
        sin_a: f64,
        u_lo: f64,
        u_hi: f64,
        grazing_tol: f64,
    ) -> Vec<f64> {
        let mut hits = Vec::new();
        if u_hi <= u_lo + 1e-6 || self.segs.is_empty() {
            return hits;
        }
        let x0 = u_lo * cos_a - vk * sin_a;
        let y0 = u_lo * sin_a + vk * cos_a;
        let x1 = u_hi * cos_a - vk * sin_a;
        let y1 = u_hi * sin_a + vk * cos_a;
        let gx0 = x0.min(x1).floor() as i32 - 1;
        let gx1 = x0.max(x1).floor() as i32 + 1;
        let gy0 = y0.min(y1).floor() as i32 - 1;
        let gy1 = y0.max(y1).floor() as i32 + 1;

        let mut seen: Vec<usize> = Vec::new();
        for gx in gx0..=gx1 {
            for gy in gy0..=gy1 {
                let Some(list) = self.cells.get(&(gx, gy)) else {
                    continue;
                };
                seen.extend(list.iter().copied());
            }
        }
        seen.sort_unstable();
        seen.dedup();

        for s_idx in seen {
            let Some(&(ax, ay, bx, by)) = self.segs.get(s_idx) else {
                continue;
            };
            let ua = ax * cos_a + ay * sin_a;
            let va = -ax * sin_a + ay * cos_a;
            let ub = bx * cos_a + by * sin_a;
            let vb = -bx * sin_a + by * cos_a;
            let da = va - vk;
            let db = vb - vk;
            let u_cand = if da * db <= 0.0 {
                let dv = vb - va;
                if dv.abs() <= 1e-9 {
                    0.5 * (ua + ub)
                } else {
                    let t = ((vk - va) / dv).clamp(0.0, 1.0);
                    ua + t * (ub - ua)
                }
            } else if da.abs() <= grazing_tol || db.abs() <= grazing_tol {
                if da.abs() <= db.abs() { ua } else { ub }
            } else {
                continue;
            };
            if u_cand >= u_lo - 1e-4 && u_cand <= u_hi + 1e-4 {
                hits.push(u_cand);
            }
        }
        hits.sort_by(f64::total_cmp);
        hits
    }
}

pub(crate) fn build_scanline_row_hits(
    region: &[ExPolygon],
    cos_a: f64,
    sin_a: f64,
    spacing_mm: f64,
    k_start: i64,
    count: usize,
) -> Vec<Vec<f64>> {
    let mut row_hits: Vec<Vec<f64>> = (0..=count).map(|_| Vec::new()).collect();
    for ex in region {
        scanline_intersect_ring(
            &ex.outer.points,
            cos_a,
            sin_a,
            spacing_mm,
            0.0,
            k_start,
            &mut row_hits,
        );
        for hole in &ex.holes {
            scanline_intersect_ring(
                &hole.points,
                cos_a,
                sin_a,
                spacing_mm,
                0.0,
                k_start,
                &mut row_hits,
            );
        }
    }
    for bucket in &mut row_hits {
        bucket.sort_by(f64::total_cmp);
    }
    row_hits
}

fn containing_chord_in_row(
    hits: &[f64],
    u_mid: f64,
    fallback_lo: f64,
    fallback_hi: f64,
) -> (f64, f64) {
    for &[c_lo, c_hi] in hits.as_chunks::<2>().0 {
        if u_mid >= c_lo - 0.15 && u_mid <= c_hi + 0.15 {
            return (c_lo.min(fallback_lo), c_hi.max(fallback_hi));
        }
    }
    (fallback_lo, fallback_hi)
}

#[allow(clippy::too_many_arguments)]
fn emit_sparse_buckets_paths(
    buckets: &[(Vec<ExPolygon>, EffectiveLayerParams)],
    clip_mask: &[ExPolygon],
    layer_idx: usize,
    z_top_mm: f64,
    height_mm: f64,
    solid_angle: f64,
    solid_spacing: f64,
    solid_w: f64,
    sparse_w: f64,
    solid_speed: f64,
    config: &PrintConfig,
) -> Result<(Vec<ExtrusionPath>, Vec<ExtrusionPath>), SliceError> {
    let is_first = layer_idx == 0;
    let mut solid_out = Vec::new();
    let mut sparse_out = Vec::new();
    for (sub_sparse, b_params) in buckets {
        if sub_sparse.is_empty() || b_params.sparse_infill_density <= 1e-6 {
            continue;
        }
        let mut rem_sparse = if clip_mask.is_empty() {
            sub_sparse.clone()
        } else {
            difference(sub_sparse, clip_mask)?
        };
        if !clip_mask.is_empty() {
            rem_sparse.retain(|ex| ex.area_mm2() >= 1.5);
        }
        if rem_sparse.is_empty() {
            continue;
        }
        let has_custom_infill_speed =
            (b_params.infill_speed_mm_s - config.process.infill_speed_mm_s).abs() >= 1e-9;
        if b_params.sparse_infill_density >= 0.999 {
            let solid_infill_speed = if is_first && !has_custom_infill_speed {
                config.process.effective_first_layer_infill_speed_mm_s()
            } else if has_custom_infill_speed {
                b_params.infill_speed_mm_s
            } else {
                solid_speed
            };
            let hatched = generate_rectilinear_hatch(
                &rem_sparse,
                solid_angle,
                solid_spacing,
                0.0,
                config.process.monotonic_solid_infill,
                ExtrusionRole::InternalSolidInfill,
                solid_w,
                height_mm,
                solid_infill_speed,
                1.0,
            )?;
            solid_out.extend(hatched);
        } else {
            let speed = if is_first && !has_custom_infill_speed {
                config.process.effective_first_layer_infill_speed_mm_s()
            } else {
                b_params.infill_speed_mm_s
            };
            let mut hatched = generate_sparse_infill_for_region(
                &rem_sparse,
                layer_idx,
                z_top_mm,
                height_mm,
                b_params.sparse_infill_density,
                b_params.sparse_infill_pattern,
                sparse_w,
                speed,
            )?;
            if !clip_mask.is_empty() {
                let min_sparse_len = (2.0 * sparse_w).max(0.8);
                hatched.retain(|p| {
                    non_planar::polyline_length_mm(&p.points, p.closed) >= min_sparse_len
                });
            }
            sparse_out.extend(hatched);
        }
    }
    Ok((solid_out, sparse_out))
}

fn smooth_bridge_mask(
    polys: &[ExPolygon],
    infill_here: &[ExPolygon],
) -> Result<Vec<ExPolygon>, SliceError> {
    if polys.is_empty() {
        return Ok(Vec::new());
    }
    let smooth_join = JoinType::Round {
        arc_tolerance_nm: mm_to_nm(0.03)?,
    };
    let closed = match offset(polys, mm_to_nm(0.55)?, smooth_join) {
        Ok(dilated) if !dilated.is_empty() => offset(&dilated, mm_to_nm(-0.50)?, smooth_join)
            .ok()
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| polys.to_vec()),
        _ => polys.to_vec(),
    };
    if infill_here.is_empty() {
        Ok(closed)
    } else {
        Ok(intersection(&closed, infill_here)?)
    }
}

#[allow(clippy::too_many_arguments)]
fn generate_anchored_internal_bridges(
    layer_idx: usize,
    anchored_ib: &[ExPolygon],
    infill_here: &[ExPolygon],
    prev_solid_support: &[ExPolygon],
    prev_sparse_paths: &[ExtrusionPath],
    infill_pattern: InfillPattern,
    sparse_pitch_mm: f64,
    solid_w: f64,
    sparse_w: f64,
    solid_spacing: f64,
    height_mm: f64,
    bridge_speed_mm_s: f64,
    bridge_flow_ratio: f64,
) -> Result<(Vec<ExtrusionPath>, Vec<ExPolygon>), SliceError> {
    if anchored_ib.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let infill_clip = if infill_here.is_empty() {
        Vec::new()
    } else {
        offset(
            infill_here,
            mm_to_nm(-0.20 * solid_w)?,
            JoinType::Miter { limit: 2.0 },
        )
        .unwrap_or_else(|_| infill_here.to_vec())
    };
    let prev_solid_mask = MaskClipIndex::from_regions(prev_solid_support);
    let sparse_grid = SparseSegGrid::from_paths(prev_sparse_paths);
    let snap_tol = 0.50 * solid_w;
    let grazing_tol = if matches!(infill_pattern, InfillPattern::Gyroid | InfillPattern::Cubic) {
        0.32
    } else {
        0.18
    };
    let max_ext = (2.5 * sparse_pitch_mm).clamp(4.0, 14.0);
    let min_seg_mm = (0.2 * solid_w).min(0.08);
    let half_w = 0.5 * solid_w;

    let mut all_paths = Vec::new();
    let mut extension_strips: Vec<ExPolygon> = Vec::new();

    for ib_poly in anchored_ib {
        let ib_angle = if !prev_sparse_paths.is_empty()
            && matches!(infill_pattern, InfillPattern::Gyroid | InfillPattern::Cubic)
        {
            if layer_idx.is_multiple_of(2) {
                FRAC_PI_4
            } else {
                -FRAC_PI_4
            }
        } else if !ib_poly.holes.is_empty() {
            if layer_idx.is_multiple_of(2) {
                0.0
            } else {
                FRAC_PI_2
            }
        } else {
            ib_poly
                .aabb()
                .map(|bb| {
                    let (x0, y0) = bb.min.to_mm();
                    let (x1, y1) = bb.max.to_mm();
                    if (x1 - x0) <= (y1 - y0) {
                        0.0
                    } else {
                        FRAC_PI_2
                    }
                })
                .unwrap_or(0.0)
        };

        let Some(HatchSegmentsGrid {
            cos_a,
            sin_a,
            k_start,
            count,
            segs: raw_segs,
        }) = extract_rectilinear_hatch_segments(
            std::slice::from_ref(ib_poly),
            ib_angle,
            solid_spacing,
            0.0,
            min_seg_mm,
        )?
        else {
            continue;
        };
        if raw_segs.is_empty() {
            continue;
        }

        let infill_row_hits = if infill_clip.is_empty() {
            Vec::new()
        } else {
            build_scanline_row_hits(&infill_clip, cos_a, sin_a, solid_spacing, k_start, count)
        };
        let solid_row_hits = if prev_solid_support.is_empty() {
            Vec::new()
        } else {
            build_scanline_row_hits(
                prev_solid_support,
                cos_a,
                sin_a,
                solid_spacing,
                k_start,
                count,
            )
        };

        let mut per_row: std::collections::BTreeMap<i64, Vec<(f64, f64, f64)>> =
            std::collections::BTreeMap::new();
        let mut poly_extended_strips: Vec<ExPolygon> = Vec::new();

        for seg in raw_segs {
            let row_off = (seg.row - k_start).max(0) as usize;
            let row_infill = infill_row_hits
                .get(row_off)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let row_solid = solid_row_hits
                .get(row_off)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let (c_lo, c_hi) = containing_chord_in_row(row_infill, seg.u_mid, seg.u0, seg.u1);

            let pt_is_anchored = |u_val: f64, pt: Point2| -> bool {
                if row_solid
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .any(|&[s0, s1]| u_val >= s0 - 0.5 * solid_w && u_val <= s1 + 0.5 * solid_w)
                {
                    return true;
                }
                if prev_solid_mask.contains_point(pt) {
                    return true;
                }
                let (px, py) = pt.to_mm();
                sparse_grid.min_dist_to_pt(px, py) <= snap_tol
            };

            let mut new_u0 = seg.u0;
            if !pt_is_anchored(seg.u0, seg.pa) {
                let search_lo = c_lo.max(seg.u0 - max_ext);
                let mut best_u: Option<f64> = None;
                for &[s0, s1] in row_solid.as_chunks::<2>().0 {
                    if s1 <= seg.u0 + 1e-4 && s1 >= search_lo - 0.5 {
                        let anchor_u = (s1 - solid_w).max(s0).max(c_lo);
                        best_u = Some(best_u.map_or(anchor_u, |b| b.max(anchor_u)));
                    }
                }
                let sp_hits = sparse_grid.scanline_hits_in_u_range(
                    seg.v_mid,
                    cos_a,
                    sin_a,
                    search_lo,
                    seg.u0,
                    grazing_tol,
                );
                if let Some(&nearest_sp) = sp_hits.last() {
                    let anchor_u = (nearest_sp - 0.5 * sparse_w).max(c_lo);
                    best_u = Some(best_u.map_or(anchor_u, |b| b.max(anchor_u)));
                }
                if let Some(bu) = best_u {
                    new_u0 = bu.min(seg.u0).max(c_lo);
                } else if seg.u0 - c_lo <= max_ext * 1.25 {
                    new_u0 = c_lo;
                }
            }

            let mut new_u1 = seg.u1;
            if !pt_is_anchored(seg.u1, seg.pb) {
                let search_hi = c_hi.min(seg.u1 + max_ext);
                let mut best_u: Option<f64> = None;
                for &[s0, s1] in row_solid.as_chunks::<2>().0 {
                    if s0 >= seg.u1 - 1e-4 && s0 <= search_hi + 0.5 {
                        let anchor_u = (s0 + solid_w).min(s1).min(c_hi);
                        best_u = Some(best_u.map_or(anchor_u, |b| b.min(anchor_u)));
                    }
                }
                let sp_hits = sparse_grid.scanline_hits_in_u_range(
                    seg.v_mid,
                    cos_a,
                    sin_a,
                    seg.u1,
                    search_hi,
                    grazing_tol,
                );
                if let Some(&nearest_sp) = sp_hits.first() {
                    let anchor_u = (nearest_sp + 0.5 * sparse_w).min(c_hi);
                    best_u = Some(best_u.map_or(anchor_u, |b| b.min(anchor_u)));
                }
                if let Some(bu) = best_u {
                    new_u1 = bu.max(seg.u1).min(c_hi);
                } else if c_hi - seg.u1 <= max_ext * 1.25 {
                    new_u1 = c_hi;
                }
            }

            if new_u1 - new_u0 >= 0.6 * solid_w {
                if new_u0 < seg.u0 - 0.05 || new_u1 > seg.u1 + 0.05 {
                    let v0 = seg.v_mid - half_w;
                    let v1 = seg.v_mid + half_w;
                    let corners = [(new_u0, v0), (new_u1, v0), (new_u1, v1), (new_u0, v1)];
                    let mut pts = Vec::with_capacity(4);
                    for (uu, vv) in corners {
                        pts.push(Point2::from_mm(
                            uu * cos_a - vv * sin_a,
                            uu * sin_a + vv * cos_a,
                        )?);
                    }
                    let mut strip_poly = Polygon::new(pts);
                    strip_poly.ensure_ccw();
                    poly_extended_strips.push(ExPolygon::new(strip_poly, Vec::new()));
                }
                per_row
                    .entry(seg.row)
                    .or_default()
                    .push((seg.v_mid, new_u0, new_u1));
            }
        }

        let mut merged_per_row: std::collections::BTreeMap<i64, Vec<(f64, f64, f64)>> =
            std::collections::BTreeMap::new();
        for (row, mut ivs) in per_row {
            ivs.sort_by(|a, b| a.1.total_cmp(&b.1));
            let mut merged: Vec<(f64, f64, f64)> = Vec::new();
            for (vk, u0, u1) in ivs {
                if let Some(last) = merged.last_mut()
                    && u0 <= last.2 + 0.25 * solid_w
                {
                    last.2 = last.2.max(u1);
                } else {
                    merged.push((vk, u0, u1));
                }
            }
            if !merged.is_empty() {
                merged_per_row.insert(row, merged);
            }
        }

        let row_keys: Vec<i64> = merged_per_row.keys().copied().collect();
        for _pass in 0..2 {
            let prev_snapshot = merged_per_row.clone();
            for &row in &row_keys {
                let row_off = (row - k_start).max(0) as usize;
                let row_infill = infill_row_hits
                    .get(row_off)
                    .map(Vec::as_slice)
                    .unwrap_or(&[]);
                let row_solid = solid_row_hits
                    .get(row_off)
                    .map(Vec::as_slice)
                    .unwrap_or(&[]);
                let Some(row_ivs) = merged_per_row.get_mut(&row) else {
                    continue;
                };
                for (vk, u0_ref, u1_ref) in row_ivs.iter_mut() {
                    let u0 = *u0_ref;
                    let u1 = *u1_ref;
                    let vk_val = *vk;
                    let (c_lo, c_hi) = containing_chord_in_row(row_infill, 0.5 * (u0 + u1), u0, u1);

                    let mut prev_u0_min: Option<f64> = None;
                    let mut prev_u1_max: Option<f64> = None;
                    for d_row in [1_i64, 2] {
                        if let Some(nbs) = prev_snapshot.get(&(row - d_row)) {
                            for &(_, nb_u0, nb_u1) in nbs {
                                if nb_u1 >= u0 - 0.5 && nb_u0 <= u1 + 0.5 {
                                    prev_u0_min = Some(prev_u0_min.map_or(nb_u0, |b| b.min(nb_u0)));
                                    prev_u1_max = Some(prev_u1_max.map_or(nb_u1, |b| b.max(nb_u1)));
                                }
                            }
                        }
                    }

                    let mut next_u0_min: Option<f64> = None;
                    let mut next_u1_max: Option<f64> = None;
                    for d_row in [1_i64, 2] {
                        if let Some(nbs) = prev_snapshot.get(&(row + d_row)) {
                            for &(_, nb_u0, nb_u1) in nbs {
                                if nb_u1 >= u0 - 0.5 && nb_u0 <= u1 + 0.5 {
                                    next_u0_min = Some(next_u0_min.map_or(nb_u0, |b| b.min(nb_u0)));
                                    next_u1_max = Some(next_u1_max.map_or(nb_u1, |b| b.max(nb_u1)));
                                }
                            }
                        }
                    }

                    // High-end notch fill between longer adjacent bridge rows.
                    if let (Some(p_hi), Some(n_hi)) = (prev_u1_max, next_u1_max) {
                        let target_hi = p_hi.min(n_hi).min(c_hi);
                        if target_hi > u1 + 0.6 * solid_w {
                            let min_anchor = (target_hi - 0.35).max(u1);
                            let search_hi = (target_hi + sparse_pitch_mm).min(c_hi);
                            let mut snapped_hi: Option<f64> = None;
                            for &[s0, s1] in row_solid.as_chunks::<2>().0 {
                                if s1 >= min_anchor && s0 <= search_hi {
                                    let cand = if s0 <= min_anchor {
                                        target_hi.min(s1)
                                    } else {
                                        (s0 + solid_w).min(s1)
                                    }
                                    .clamp(u1, c_hi);
                                    if cand >= min_anchor {
                                        snapped_hi = Some(snapped_hi.map_or(cand, |b| b.min(cand)));
                                    }
                                }
                            }
                            let sp_hits = sparse_grid.scanline_hits_in_u_range(
                                vk_val,
                                cos_a,
                                sin_a,
                                min_anchor,
                                search_hi,
                                grazing_tol,
                            );
                            if let Some(&nearest_sp) = sp_hits.first() {
                                let cand = (nearest_sp + 0.5 * sparse_w).min(c_hi);
                                if cand >= min_anchor {
                                    snapped_hi = Some(snapped_hi.map_or(cand, |b| b.min(cand)));
                                }
                            }
                            if snapped_hi.is_none() && c_hi - target_hi <= 0.6 {
                                snapped_hi = Some(c_hi);
                            }
                            if snapped_hi.is_none()
                                && let Ok(t_pt) = Point2::from_mm(
                                    target_hi * cos_a - vk_val * sin_a,
                                    target_hi * sin_a + vk_val * cos_a,
                                )
                            {
                                let (tx, ty) = t_pt.to_mm();
                                if prev_solid_mask.contains_point(t_pt)
                                    || sparse_grid.min_dist_to_pt(tx, ty) <= snap_tol
                                {
                                    snapped_hi = Some(target_hi);
                                }
                            }
                            if let Some(shi) = snapped_hi
                                && shi > *u1_ref + 0.05
                                && shi <= c_hi + 1e-6
                            {
                                let shi_clamped = shi.min(c_hi);
                                let v0 = vk_val - half_w;
                                let v1 = vk_val + half_w;
                                let corners = [
                                    (*u1_ref, v0),
                                    (shi_clamped, v0),
                                    (shi_clamped, v1),
                                    (*u1_ref, v1),
                                ];
                                let mut pts = Vec::with_capacity(4);
                                for (uu, vv) in corners {
                                    pts.push(Point2::from_mm(
                                        uu * cos_a - vv * sin_a,
                                        uu * sin_a + vv * cos_a,
                                    )?);
                                }
                                let mut strip_poly = Polygon::new(pts);
                                strip_poly.ensure_ccw();
                                poly_extended_strips.push(ExPolygon::new(strip_poly, Vec::new()));
                                *u1_ref = shi_clamped;
                            }
                        }
                    }

                    // Low-end notch fill between longer adjacent bridge rows.
                    if let (Some(p_lo), Some(n_lo)) = (prev_u0_min, next_u0_min) {
                        let cur_u0 = *u0_ref;
                        let target_lo = p_lo.max(n_lo).max(c_lo);
                        if target_lo < cur_u0 - 0.6 * solid_w {
                            let max_anchor = (target_lo + 0.35).min(cur_u0);
                            let search_lo = (target_lo - sparse_pitch_mm).max(c_lo);
                            let mut snapped_lo: Option<f64> = None;
                            for &[s0, s1] in row_solid.as_chunks::<2>().0 {
                                if s0 <= max_anchor && s1 >= search_lo {
                                    let cand = if s1 >= max_anchor {
                                        target_lo.max(s0)
                                    } else {
                                        (s1 - solid_w).max(s0)
                                    }
                                    .clamp(c_lo, cur_u0);
                                    if cand <= max_anchor {
                                        snapped_lo = Some(snapped_lo.map_or(cand, |b| b.max(cand)));
                                    }
                                }
                            }
                            let sp_hits = sparse_grid.scanline_hits_in_u_range(
                                vk_val,
                                cos_a,
                                sin_a,
                                search_lo,
                                max_anchor,
                                grazing_tol,
                            );
                            if let Some(&nearest_sp) = sp_hits.last() {
                                let cand = (nearest_sp - 0.5 * sparse_w).max(c_lo);
                                if cand <= max_anchor {
                                    snapped_lo = Some(snapped_lo.map_or(cand, |b| b.max(cand)));
                                }
                            }
                            if snapped_lo.is_none() && target_lo - c_lo <= 0.6 {
                                snapped_lo = Some(c_lo);
                            }
                            if snapped_lo.is_none()
                                && let Ok(t_pt) = Point2::from_mm(
                                    target_lo * cos_a - vk_val * sin_a,
                                    target_lo * sin_a + vk_val * cos_a,
                                )
                            {
                                let (tx, ty) = t_pt.to_mm();
                                if prev_solid_mask.contains_point(t_pt)
                                    || sparse_grid.min_dist_to_pt(tx, ty) <= snap_tol
                                {
                                    snapped_lo = Some(target_lo);
                                }
                            }
                            if let Some(slo) = snapped_lo
                                && slo < cur_u0 - 0.05
                                && slo >= c_lo - 1e-6
                            {
                                let slo_clamped = slo.max(c_lo);
                                let v0 = vk_val - half_w;
                                let v1 = vk_val + half_w;
                                let corners = [
                                    (slo_clamped, v0),
                                    (cur_u0, v0),
                                    (cur_u0, v1),
                                    (slo_clamped, v1),
                                ];
                                let mut pts = Vec::with_capacity(4);
                                for (uu, vv) in corners {
                                    pts.push(Point2::from_mm(
                                        uu * cos_a - vv * sin_a,
                                        uu * sin_a + vv * cos_a,
                                    )?);
                                }
                                let mut strip_poly = Polygon::new(pts);
                                strip_poly.ensure_ccw();
                                poly_extended_strips.push(ExPolygon::new(strip_poly, Vec::new()));
                                *u0_ref = slo_clamped;
                            }
                        }
                    }
                }

                row_ivs.sort_by(|a, b| a.1.total_cmp(&b.1));
                let taken = std::mem::take(row_ivs);
                for (vk, u0, u1) in taken {
                    if let Some(last) = row_ivs.last_mut()
                        && u0 <= last.2 + 0.25 * solid_w
                    {
                        last.2 = last.2.max(u1);
                    } else {
                        row_ivs.push((vk, u0, u1));
                    }
                }
            }
        }

        let mut merged_segs: Vec<HatchSeg> = Vec::new();
        for (row, ivs) in merged_per_row {
            for (vk, u0, u1) in ivs {
                let ax = u0 * cos_a - vk * sin_a;
                let ay = u0 * sin_a + vk * cos_a;
                let bx = u1 * cos_a - vk * sin_a;
                let by = u1 * sin_a + vk * cos_a;
                merged_segs.push(HatchSeg {
                    row,
                    u0,
                    u1,
                    u_mid: 0.5 * (u0 + u1),
                    v_mid: vk,
                    pa: Point2::from_mm(ax, ay)?,
                    pb: Point2::from_mm(bx, by)?,
                });
            }
        }
        if merged_segs.is_empty() {
            continue;
        }
        merged_segs.sort_by(|a, b| a.row.cmp(&b.row).then_with(|| a.u_mid.total_cmp(&b.u_mid)));

        let n_m = merged_segs.len();
        let mut row_runs: Vec<(i64, usize, usize)> = Vec::new();
        let mut seg_run_idx: Vec<usize> = vec![0; n_m];
        let mut s_i = 0usize;
        while let Some(first_seg) = merged_segs.get(s_i) {
            let row = first_seg.row;
            let start = s_i;
            let run_i = row_runs.len();
            while let Some(cur) = merged_segs.get(s_i)
                && cur.row == row
            {
                if let Some(slot) = seg_run_idx.get_mut(s_i) {
                    *slot = run_i;
                }
                s_i += 1;
            }
            row_runs.push((row, start, s_i));
        }

        let mut chain_polys = vec![ib_poly.clone()];
        if !poly_extended_strips.is_empty() {
            let u_strips = union(&poly_extended_strips)?;
            extension_strips.extend(u_strips.iter().cloned());
            chain_polys.extend(u_strips);
        }
        let chain_union = union(&chain_polys)?;
        let chain_smoothed = smooth_bridge_mask(&chain_union, infill_here)?;
        let chain_expanded = offset(
            &chain_smoothed,
            mm_to_nm(0.02)?,
            JoinType::Miter { limit: 2.0 },
        )
        .unwrap_or(chain_smoothed);
        let chain_mask = MaskClipIndex::from_regions(&chain_expanded);
        let max_link_mm = (4.5 * solid_spacing).max(2.0);

        all_paths.extend(chain_hatch_strip(
            &merged_segs,
            &row_runs,
            &seg_run_idx,
            max_link_mm,
            &chain_mask,
            true,
            ExtrusionRole::InternalBridge,
            solid_w,
            height_mm,
            bridge_speed_mm_s,
            bridge_flow_ratio,
        ));
    }

    all_paths.retain(|p| {
        let tot_len = non_planar::polyline_length_mm(&p.points, p.closed);
        if tot_len < 1.0 {
            return false;
        }
        if tot_len < 2.5 {
            let max_seg = p
                .points
                .windows(2)
                .filter_map(|w| Some(w.first()?.distance_mm(*w.get(1)?)))
                .fold(0.0_f64, f64::max);
            if max_seg < 0.85 {
                return false;
            }
        }
        true
    });

    let raw_extended_mask = if extension_strips.is_empty() {
        anchored_ib.to_vec()
    } else {
        let strip_u = union(&extension_strips)?;
        let raw_mask = union(&[anchored_ib, strip_u.as_slice()].concat())?;
        if infill_here.is_empty() {
            raw_mask
        } else {
            let clipped = intersection(&raw_mask, infill_here)?;
            union(&[anchored_ib, clipped.as_slice()].concat())?
        }
    };
    let extended_mask = if raw_extended_mask.is_empty() {
        raw_extended_mask
    } else {
        let crack_join = JoinType::Round {
            arc_tolerance_nm: mm_to_nm(0.03)?,
        };
        let crack_pos_nm = mm_to_nm(0.22)?;
        let crack_neg_nm = mm_to_nm(-0.22)?;
        let closed = offset(&raw_extended_mask, crack_pos_nm, crack_join)
            .ok()
            .filter(|d| !d.is_empty())
            .and_then(|dilated| offset(&dilated, crack_neg_nm, crack_join).ok())
            .filter(|s| !s.is_empty())
            .and_then(|s| {
                if infill_here.is_empty() {
                    Ok(s)
                } else {
                    intersection(&s, infill_here)
                }
                .ok()
            })
            .filter(|s| !s.is_empty());
        closed.unwrap_or(raw_extended_mask)
    };

    Ok((all_paths, extended_mask))
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn generate_rectilinear_hatch(
    region: &[ExPolygon],
    angle_rad: f64,
    spacing_mm: f64,
    phase_offset_mm: f64,
    monotonic: bool,
    role: ExtrusionRole,
    width_mm: f64,
    height_mm: f64,
    speed_mm_s: f64,
    flow_ratio: f64,
) -> Result<Vec<ExtrusionPath>, SliceError> {
    if region.is_empty() || spacing_mm <= 0.0 {
        return Ok(Vec::new());
    }
    if region.len() > 1 {
        let mut combined = Vec::new();
        for ex in region {
            combined.extend(generate_rectilinear_hatch(
                std::slice::from_ref(ex),
                angle_rad,
                spacing_mm,
                phase_offset_mm,
                monotonic,
                role,
                width_mm,
                height_mm,
                speed_mm_s,
                flow_ratio,
            )?);
        }
        return Ok(combined);
    }

    let min_seg_mm = (0.2 * width_mm).min(0.08);
    let Some(HatchSegmentsGrid {
        cos_a,
        sin_a,
        mut segs,
        ..
    }) = extract_rectilinear_hatch_segments(
        region,
        angle_rad,
        spacing_mm,
        phase_offset_mm,
        min_seg_mm,
    )?
    else {
        return Ok(Vec::new());
    };
    if segs.is_empty() {
        return Ok(Vec::new());
    }
    segs.sort_by(|a, b| a.row.cmp(&b.row).then_with(|| a.u_mid.total_cmp(&b.u_mid)));

    let chain_region_owned = match offset(region, mm_to_nm(0.02)?, JoinType::Miter { limit: 2.0 }) {
        Ok(expanded) if !expanded.is_empty() => Some(expanded),
        _ => None,
    };
    let chain_region: &[ExPolygon] = chain_region_owned.as_deref().unwrap_or(region);
    let check_endpoints = chain_region_owned.is_some();
    let chain_mask = MaskClipIndex::from_regions(chain_region);

    let max_link_mm = if spacing_mm <= 2.0 * width_mm {
        (3.0 * spacing_mm).max(2.5 * width_mm)
    } else {
        (2.5 * spacing_mm).max(2.0 * width_mm)
    };

    let n = segs.len();
    let mut row_runs: Vec<(i64, usize, usize)> = Vec::new();
    let mut seg_run_idx: Vec<usize> = vec![0; n];
    let mut idx = 0usize;
    while let Some(first_seg) = segs.get(idx) {
        let row = first_seg.row;
        let start = idx;
        let run_i = row_runs.len();
        while let Some(cur) = segs.get(idx)
            && cur.row == row
        {
            if let Some(slot) = seg_run_idx.get_mut(idx) {
                *slot = run_i;
            }
            idx += 1;
        }
        row_runs.push((row, start, idx));
    }

    let paths = if monotonic {
        chain_hatch_monotonic(
            &segs,
            &row_runs,
            spacing_mm,
            cos_a,
            sin_a,
            max_link_mm,
            &chain_mask,
            check_endpoints,
            role,
            width_mm,
            height_mm,
            speed_mm_s,
            flow_ratio,
        )
    } else {
        chain_hatch_strip(
            &segs,
            &row_runs,
            &seg_run_idx,
            max_link_mm,
            &chain_mask,
            check_endpoints,
            role,
            width_mm,
            height_mm,
            speed_mm_s,
            flow_ratio,
        )
    };

    Ok(paths)
}

#[cfg(test)]
mod tests {
    use super::*;
    use layercraft_geom::{Point3, Triangle};

    fn make_box_mesh(w: f64, d: f64, h: f64) -> TriangleMesh {
        let tris = [
            ((0.0, 0.0, 0.0), (0.0, d, 0.0), (w, d, 0.0)),
            ((0.0, 0.0, 0.0), (w, d, 0.0), (w, 0.0, 0.0)),
            ((0.0, 0.0, h), (w, 0.0, h), (w, d, h)),
            ((0.0, 0.0, h), (w, d, h), (0.0, d, h)),
            ((0.0, 0.0, 0.0), (w, 0.0, 0.0), (w, 0.0, h)),
            ((0.0, 0.0, 0.0), (w, 0.0, h), (0.0, 0.0, h)),
            ((0.0, d, 0.0), (0.0, d, h), (w, d, h)),
            ((0.0, d, 0.0), (w, d, h), (w, d, 0.0)),
            ((0.0, 0.0, 0.0), (0.0, 0.0, h), (0.0, d, h)),
            ((0.0, 0.0, 0.0), (0.0, d, h), (0.0, d, 0.0)),
            ((w, 0.0, 0.0), (w, d, 0.0), (w, d, h)),
            ((w, 0.0, 0.0), (w, d, h), (w, 0.0, h)),
        ]
        .into_iter()
        .map(|(a, b, c)| {
            Triangle::new(
                Point3::new(a.0, a.1, a.2),
                Point3::new(b.0, b.1, b.2),
                Point3::new(c.0, c.1, c.2),
            )
        })
        .collect();
        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn cube_slice_has_bottom_sparse_and_top_layers() {
        let mesh = make_box_mesh(20.0, 20.0, 20.0);
        let cfg = PrintConfig::default();
        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        assert_eq!(plate.layers.len(), 100);

        let l0 = &plate.layers[0];
        assert!(l0.paths.iter().any(|p| p.role == ExtrusionRole::OuterWall));
        assert!(l0.paths.iter().any(|p| p.role == ExtrusionRole::InnerWall));
        assert!(
            l0.paths
                .iter()
                .any(|p| p.role == ExtrusionRole::BottomSurface)
        );

        let mid = &plate.layers[50];
        assert!(
            mid.paths
                .iter()
                .any(|p| p.role == ExtrusionRole::SparseInfill)
        );
        assert!(
            !mid.paths
                .iter()
                .any(|p| p.role == ExtrusionRole::TopSurface)
        );

        let top = &plate.layers[99];
        assert!(
            top.paths
                .iter()
                .any(|p| p.role == ExtrusionRole::TopSurface)
        );
    }

    #[test]
    fn volumetric_flow_cap_clamps_path_speeds() {
        let mesh = make_box_mesh(20.0, 20.0, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.infill_speed_mm_s = 300.0;
        cfg.process.outer_wall_speed_mm_s = 220.0;
        cfg.filament.max_volumetric_speed_mm3_s = 6.0;
        cfg.filament.slow_down_layer_time_s = 0.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        for layer in &plate.layers {
            for p in &layer.paths {
                let flow = bead_area_mm2(p.width_mm, p.height_mm) * p.speed_mm_s;
                assert!(
                    flow <= cfg.filament.max_volumetric_speed_mm3_s + 1e-6,
                    "flow {flow} exceeded cap on layer {}",
                    layer.index
                );
            }
        }
    }

    #[test]
    fn small_tower_triggers_fan_boost_and_cooling_slowdown() {
        let mesh = make_box_mesh(6.0, 6.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.filament.disable_fan_first_layers = 1;
        cfg.filament.full_fan_speed_layer = 3;
        cfg.filament.fan_min_percent = 40;
        cfg.filament.fan_max_percent = 100;
        cfg.filament.slow_down_layer_time_s = 8.0;
        cfg.filament.slow_down_min_speed_mm_s = 12.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        assert_eq!(plate.layers[0].fan_percent, 0);
        assert!(plate.layers[1].fan_percent > 0);
        let top_upper = &plate.layers[plate.layers.len() - 2];
        assert!(top_upper.fan_percent >= 80);
        assert!(
            top_upper
                .paths
                .iter()
                .all(|p| p.speed_mm_s < cfg.process.outer_wall_speed_mm_s)
        );
    }

    #[test]
    fn top_surface_speed_override_applies() {
        let mesh = make_box_mesh(30.0, 30.0, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.top_shell_layers = 2;
        cfg.process.bottom_shell_layers = 1;
        cfg.process.top_surface_speed_mm_s = Some(28.0);
        cfg.filament.slow_down_layer_time_s = 0.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let top_layer = plate.layers.last().unwrap();
        let top_paths: Vec<_> = top_layer
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::TopSurface)
            .collect();
        assert!(!top_paths.is_empty());
        for p in top_paths {
            assert!((p.speed_mm_s - 28.0).abs() < 1e-6);
        }
    }

    fn make_bridge_arch_mesh(
        pillar_w: f64,
        span: f64,
        depth: f64,
        pillar_h: f64,
        deck_h: f64,
    ) -> TriangleMesh {
        let mut tris = Vec::new();
        let right_x = pillar_w + span;
        let total_w = 2.0 * pillar_w + span;
        for (ox, oy, oz, w, d, h) in [
            (0.0, 0.0, 0.0, pillar_w, depth, pillar_h),
            (right_x, 0.0, 0.0, pillar_w, depth, pillar_h),
            (0.0, 0.0, pillar_h, total_w, depth, deck_h),
        ] {
            let mut m = make_box_mesh(w, d, h);
            m.translate(ox, oy, oz).unwrap();
            tris.extend(m.triangles);
        }
        TriangleMesh::new(tris).unwrap()
    }

    fn make_overhang_ramp_mesh(
        base_w: f64,
        depth: f64,
        height: f64,
        overhang_deg: f64,
    ) -> TriangleMesh {
        let dx = height * overhang_deg.to_radians().tan();
        let top_w = base_w + dx;
        let push_q = |tris: &mut Vec<Triangle>, a: Point3, b: Point3, c: Point3, d: Point3| {
            tris.push(Triangle::new(a, b, c));
            tris.push(Triangle::new(a, c, d));
        };
        let p000 = Point3::new(0.0, 0.0, 0.0);
        let p100 = Point3::new(base_w, 0.0, 0.0);
        let p110 = Point3::new(base_w, depth, 0.0);
        let p010 = Point3::new(0.0, depth, 0.0);
        let p001 = Point3::new(0.0, 0.0, height);
        let p101 = Point3::new(top_w, 0.0, height);
        let p111 = Point3::new(top_w, depth, height);
        let p011 = Point3::new(0.0, depth, height);

        let mut tris = Vec::with_capacity(12);
        push_q(&mut tris, p000, p010, p110, p100);
        push_q(&mut tris, p001, p101, p111, p011);
        push_q(&mut tris, p000, p100, p101, p001);
        push_q(&mut tris, p010, p011, p111, p110);
        push_q(&mut tris, p000, p001, p011, p010);
        push_q(&mut tris, p100, p110, p111, p101);
        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn bridge_arch_emits_x_aligned_bridges_and_boosts_fan() {
        let mesh = make_bridge_arch_mesh(6.0, 18.0, 10.0, 4.0, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.filament.fan_min_percent = 30;
        cfg.filament.bridge_fan_percent = 100;
        cfg.filament.slow_down_layer_time_s = 0.0;
        cfg.process.bridge_speed_mm_s = 28.0;
        cfg.process.bridge_flow_ratio = 0.90;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let bridge_layer = &plate.layers[20];
        let bridges: Vec<_> = bridge_layer
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::Bridge)
            .collect();
        assert!(!bridges.is_empty(), "expected Bridge paths on layer 20");
        assert_eq!(bridge_layer.fan_percent, 30);
        assert!(bridges.iter().all(|b| b.fan_percent == Some(100)));
        assert!(
            bridge_layer
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::OuterWall && p.fan_percent.is_none())
        );

        let mut x_span_len = 0.0;
        let mut total_len = 0.0;
        for b in bridges {
            assert!((b.speed_mm_s - 28.0).abs() < 1e-6);
            assert!((b.flow_ratio - 0.90).abs() < 1e-6);
            for w in b.points.windows(2) {
                let (x0, y0) = w[0].to_mm();
                let (x1, y1) = w[1].to_mm();
                let dx = (x1 - x0).abs();
                let dy = (y1 - y0).abs();
                let len = dx.hypot(dy);
                total_len += len;
                if len > 1.0 {
                    assert!(
                        dy < dx * 0.05 + 1e-4,
                        "expected X-aligned bridge span, got ({x0},{y0}) -> ({x1},{y1})"
                    );
                    x_span_len += len;
                }
            }
        }
        assert!(x_span_len > 0.90 * total_len);
    }

    #[test]
    fn bridge_walls_slow_down_both_outer_and_inner_walls_over_air_gap() {
        let mesh = make_bridge_arch_mesh(6.0, 18.0, 10.0, 6.0, 3.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_speed_mm_s = 120.0;
        cfg.process.inner_wall_speed_mm_s = 180.0;
        cfg.process.overhang_speed_mm_s = 30.0;
        cfg.process.bridge_speed_mm_s = 35.0;
        cfg.process.bridge_flow_ratio = 0.95;
        cfg.filament.slow_down_layer_time_s = 0.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let bridge_layer = &plate.layers[30];
        assert!((bridge_layer.z_top_mm - 6.2).abs() < 1e-4);

        let mut bridge_overhang_paths = 0usize;
        let mut has_fast_inner_pillar = false;
        let mut has_fast_outer_pillar = false;
        for p in &bridge_layer.paths {
            match p.role {
                ExtrusionRole::InnerWall | ExtrusionRole::OuterWall => {
                    if p.role == ExtrusionRole::InnerWall
                        && (p.speed_mm_s - 180.0).abs() < 1e-6
                        && (p.flow_ratio - 1.0).abs() < 1e-6
                    {
                        has_fast_inner_pillar = true;
                    }
                    if p.role == ExtrusionRole::OuterWall
                        && (p.speed_mm_s - 120.0).abs() < 1e-6
                        && (p.flow_ratio - 1.0).abs() < 1e-6
                    {
                        has_fast_outer_pillar = true;
                    }
                    for w in p.points.windows(2) {
                        let mx = 0.5 * (w[0].to_mm().0 + w[1].to_mm().0);
                        assert!(
                            !(120.0..=130.0).contains(&mx) || p.speed_mm_s <= 35.0,
                            "fast {:?} crossed air gap at x={mx:.2} speed={}",
                            p.role,
                            p.speed_mm_s
                        );
                    }
                }
                ExtrusionRole::OverhangWall => {
                    let crosses_gap = p.points.windows(2).any(|w| {
                        let mx = 0.5 * (w[0].to_mm().0 + w[1].to_mm().0);
                        (120.0..=130.0).contains(&mx)
                    });
                    if crosses_gap {
                        bridge_overhang_paths += 1;
                        assert!(
                            p.speed_mm_s <= 30.0 + 1e-6,
                            "expected slow bridge wall <=30 mm/s, got {}",
                            p.speed_mm_s
                        );
                        assert!(
                            (p.flow_ratio - 0.95).abs() < 1e-6,
                            "expected bridge_flow_ratio 0.95, got {}",
                            p.flow_ratio
                        );
                    }
                }
                _ => {}
            }
        }
        assert!(
            bridge_overhang_paths >= 4,
            "expected >=4 slowed OverhangWall spans (2 outer + 2 inner), got {bridge_overhang_paths}"
        );
        assert!(
            has_fast_inner_pillar && has_fast_outer_pillar,
            "expected supported inner and outer pillar walls to keep full speed"
        );
    }

    #[test]
    fn overhang_detection_triggers_at_60deg_and_skips_30deg() {
        let mut cfg = PrintConfig::default();
        cfg.process.overhang_threshold_deg = 45.0;
        cfg.process.overhang_speed_mm_s = 22.0;
        cfg.filament.slow_down_layer_time_s = 0.0;

        let steep = make_overhang_ramp_mesh(12.0, 12.0, 4.0, 60.0);
        let steep_plate = slice_single_mesh(&steep, &cfg).unwrap();
        let overhang_paths: Vec<_> = steep_plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| p.role == ExtrusionRole::OverhangWall)
            .collect();
        assert!(
            !overhang_paths.is_empty(),
            "60 deg overhang should produce OverhangWall"
        );
        for p in overhang_paths {
            assert!((p.speed_mm_s - 22.0).abs() < 1e-6);
        }

        let shallow = make_overhang_ramp_mesh(12.0, 12.0, 4.0, 30.0);
        let shallow_plate = slice_single_mesh(&shallow, &cfg).unwrap();
        let shallow_overhangs = shallow_plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| p.role == ExtrusionRole::OverhangWall)
            .count();
        assert_eq!(shallow_overhangs, 0);
    }

    #[test]
    fn gyroid_and_cubic_infill_produce_3d_varying_paths() {
        let mesh = make_box_mesh(24.0, 24.0, 6.0);

        let mut cfg_g = PrintConfig::default();
        cfg_g.process.sparse_infill_pattern = InfillPattern::Gyroid;
        cfg_g.process.sparse_infill_density = 0.25;
        let plate_g = slice_single_mesh(&mesh, &cfg_g).unwrap();
        let l10_g: Vec<_> = plate_g.layers[10]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::SparseInfill)
            .collect();
        let l15_g: Vec<_> = plate_g.layers[15]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::SparseInfill)
            .collect();
        assert!(!l10_g.is_empty() && !l15_g.is_empty());
        assert!(l10_g.iter().any(|p| p.points.len() >= 5));
        assert_ne!(l10_g[0].points, l15_g[0].points);

        let mut cfg_c = PrintConfig::default();
        cfg_c.process.sparse_infill_pattern = InfillPattern::Cubic;
        cfg_c.process.sparse_infill_density = 0.25;
        let plate_c = slice_single_mesh(&mesh, &cfg_c).unwrap();
        let l10_c: Vec<_> = plate_c.layers[10]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::SparseInfill)
            .collect();
        let l15_c: Vec<_> = plate_c.layers[15]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::SparseInfill)
            .collect();
        assert!(!l10_c.is_empty() && !l15_c.is_empty());
        assert_ne!(l10_c[0].points, l15_c[0].points);
    }

    #[test]
    fn monotonic_top_surface_orders_holed_rows_non_decreasingly() {
        let outer = Polygon::new(vec![
            Point2::from_mm(0.0, 0.0).unwrap(),
            Point2::from_mm(20.0, 0.0).unwrap(),
            Point2::from_mm(20.0, 20.0).unwrap(),
            Point2::from_mm(0.0, 20.0).unwrap(),
        ]);
        let mut hole = Polygon::new(vec![
            Point2::from_mm(7.0, 7.0).unwrap(),
            Point2::from_mm(13.0, 7.0).unwrap(),
            Point2::from_mm(13.0, 13.0).unwrap(),
            Point2::from_mm(7.0, 13.0).unwrap(),
        ]);
        hole.ensure_cw();
        let region = vec![ExPolygon::new(outer, vec![hole])];

        let angle = FRAC_PI_4;
        let spacing = stadium_spacing_mm(0.42, 0.2);
        let paths = generate_rectilinear_hatch(
            &region,
            angle,
            spacing,
            0.0,
            true,
            ExtrusionRole::TopSurface,
            0.42,
            0.2,
            60.0,
            1.0,
        )
        .unwrap();
        assert!(
            !paths.is_empty() && paths.len() <= 4,
            "expected holed monotonic region to chain into <=4 paths, got {}",
            paths.len()
        );

        struct EmittedRow {
            order: usize,
            row: i64,
            u0: f64,
            u1: f64,
            v_mid: f64,
        }

        let sin_a = angle.sin();
        let cos_a = angle.cos();
        let mut emitted = Vec::new();
        let mut order_idx = 0usize;
        for p in &paths {
            let mut prev_row_in_path = i64::MIN;
            for seg in p.points.windows(2) {
                let (x0, y0) = seg[0].to_mm();
                let (x1, y1) = seg[1].to_mm();
                let u_diff = ((x1 - x0) * cos_a + (y1 - y0) * sin_a).abs();
                let v_diff = (-(x1 - x0) * sin_a + (y1 - y0) * cos_a).abs();
                if u_diff > v_diff {
                    let v_mid = -0.5 * (x0 + x1) * sin_a + 0.5 * (y0 + y1) * cos_a;
                    let row = (v_mid / spacing).round() as i64;
                    assert!(
                        row >= prev_row_in_path,
                        "within path monotonic order regressed from row {prev_row_in_path} to {row}"
                    );
                    prev_row_in_path = row;
                    let ua = x0 * cos_a + y0 * sin_a;
                    let ub = x1 * cos_a + y1 * sin_a;
                    emitted.push(EmittedRow {
                        order: order_idx,
                        row,
                        u0: ua.min(ub),
                        u1: ua.max(ub),
                        v_mid,
                    });
                    order_idx += 1;
                }
            }
        }
        assert!(order_idx > 10);

        for a in &emitted {
            for b in &emitted {
                if b.row != a.row + 1 {
                    continue;
                }
                let u_lo = a.u0.max(b.u0);
                let u_hi = a.u1.min(b.u1);
                if u_hi < u_lo {
                    continue;
                }
                let v_test = 0.5 * (a.v_mid + b.v_mid);
                let span = u_hi - u_lo;
                let connected = [u_lo + 0.25 * span, 0.5 * (u_lo + u_hi), u_lo + 0.75 * span]
                    .into_iter()
                    .any(|u_t| {
                        let x = u_t * cos_a - v_test * sin_a;
                        let y = u_t * sin_a + v_test * cos_a;
                        point_in_region(&region, Point2::from_mm(x, y).unwrap())
                    });
                if connected {
                    assert!(
                        a.order < b.order,
                        "monotonic dependency violated: row {} (order {}) printed after row {} (order {})",
                        a.row,
                        a.order,
                        b.row,
                        b.order
                    );
                }
            }
        }
    }

    #[test]
    fn alternating_infill_first_reorders_odd_interior_layers_only() {
        let mesh = make_box_mesh(20.0, 20.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 2;
        cfg.process.bottom_shell_layers = 3;
        cfg.process.top_shell_layers = 3;
        cfg.process.sparse_infill_density = 0.20;
        cfg.process.wall_order = WallOrder::InnerOuter;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        assert_eq!(plate.layers[0].paths[0].role, ExtrusionRole::InnerWall);
        // Even interior sparse layer (idx = 6): walls before sparse infill.
        assert!(matches!(
            plate.layers[6].paths[0].role,
            ExtrusionRole::InnerWall | ExtrusionRole::OuterWall
        ));
        // Odd interior sparse layer (idx = 7): sparse infill before walls.
        assert_eq!(plate.layers[7].paths[0].role, ExtrusionRole::SparseInfill);
        let wall_pos = plate.layers[7]
            .paths
            .iter()
            .position(|p| matches!(p.role, ExtrusionRole::InnerWall | ExtrusionRole::OuterWall))
            .unwrap();
        assert!(wall_pos > 0);

        // OuterInner wall order never reorders infill ahead of walls.
        let mut outer_first_cfg = cfg;
        outer_first_cfg.process.wall_order = WallOrder::OuterInner;
        let plate_outer = slice_single_mesh(&mesh, &outer_first_cfg).unwrap();
        assert_eq!(
            plate_outer.layers[7].paths[0].role,
            ExtrusionRole::OuterWall
        );
    }

    fn make_c_bracket_mesh(
        width_mm: f64,
        depth_mm: f64,
        base_h: f64,
        wall_w: f64,
        gap_h: f64,
        top_h: f64,
    ) -> TriangleMesh {
        let mut tris = make_box_mesh(width_mm, depth_mm, base_h).triangles;
        let mut wall = make_box_mesh(wall_w, depth_mm, gap_h);
        wall.translate(0.0, 0.0, base_h).unwrap();
        tris.extend(wall.triangles);
        let mut top = make_box_mesh(width_mm, depth_mm, top_h);
        top.translate(0.0, 0.0, base_h + gap_h).unwrap();
        tris.extend(top.triangles);
        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn grid_support_on_bridge_arch_respects_z_and_xy_clearances() {
        let mesh = make_bridge_arch_mesh(6.0, 18.0, 10.0, 6.0, 3.0);
        let mut cfg = PrintConfig::default();
        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Grid;
        cfg.process.support.top_z_distance_mm = 0.2;
        cfg.process.support.xy_distance_mm = 0.5;
        cfg.process.support.interface_layers = 2;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let has_support = plate
            .layers
            .iter()
            .any(|l| l.paths.iter().any(|p| p.role == ExtrusionRole::Support));
        let has_iface = plate.layers.iter().any(|l| {
            l.paths
                .iter()
                .any(|p| p.role == ExtrusionRole::SupportInterface)
        });
        assert!(has_support);
        assert!(has_iface);

        // Layer 29 (z_top = 6.0 mm, right below the deck at z=6.0..6.2 mm) must have NO support due to 0.2 mm top Z gap.
        let gap_layer = &plate.layers[29];
        assert!(gap_layer.paths.iter().all(|p| !matches!(
            p.role,
            ExtrusionRole::Support | ExtrusionRole::SupportInterface
        )));

        // Every support segment stays clear of pillars [110..116] and [134..140] by xy_distance_mm.
        for layer in &plate.layers[..29] {
            for p in layer.paths.iter().filter(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                )
            }) {
                for pt in &p.points {
                    let (x, _) = pt.to_mm();
                    assert!(
                        x > 116.45 && x < 133.55,
                        "support intruded into pillar XY clearance at x={x}"
                    );
                }
            }
        }
    }

    #[test]
    fn snug_support_on_60deg_ramp_stays_under_overhang() {
        let mesh = make_overhang_ramp_mesh(10.0, 12.0, 8.0, 60.0);
        let mut cfg = PrintConfig::default();
        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Snug;
        cfg.process.support.threshold_angle_deg = 45.0;
        cfg.process.support.interface_layers = 2;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mut max_support_x = f64::NEG_INFINITY;
        let mut max_model_x = f64::NEG_INFINITY;
        let mut saw_support = false;
        let mut saw_iface = false;

        for layer in &plate.layers {
            for r in &layer.slice_regions {
                if let Some(bb) = r.aabb() {
                    max_model_x = max_model_x.max(bb.max.to_mm().0);
                }
            }
            for p in &layer.paths {
                if matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                ) {
                    if p.role == ExtrusionRole::Support {
                        saw_support = true;
                    } else {
                        saw_iface = true;
                    }
                    for pt in &p.points {
                        max_support_x = max_support_x.max(pt.to_mm().0);
                    }
                }
            }
        }
        assert!(saw_support);
        assert!(saw_iface);
        assert!(max_support_x <= max_model_x + 0.05);
    }

    #[test]
    fn support_on_build_plate_only_filters_c_bracket() {
        let mesh = make_c_bracket_mesh(20.0, 10.0, 3.0, 5.0, 6.0, 3.0);

        let mut cfg_plate_only = PrintConfig::default();
        cfg_plate_only.process.support.enabled = true;
        cfg_plate_only.process.support.style = SupportStyle::Snug;
        cfg_plate_only.process.support.on_build_plate_only = true;
        let plate_filtered = slice_single_mesh(&mesh, &cfg_plate_only).unwrap();
        let sup_count: usize = plate_filtered
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                )
            })
            .count();
        assert_eq!(sup_count, 0);

        let mut cfg_all = cfg_plate_only;
        cfg_all.process.support.on_build_plate_only = false;
        let plate_supported = slice_single_mesh(&mesh, &cfg_all).unwrap();
        // Bottom arm occupies layers 0..15 (z <= 3.0), layer 15 (z=3.0..3.2) is bottom_z_distance gap.
        let sup_in_gap = plate_supported.layers[..16].iter().any(|l| {
            l.paths.iter().any(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                )
            })
        });
        assert!(!sup_in_gap, "bottom Z gap above lower arm violated");
        let sup_above_gap = plate_supported.layers[16..44].iter().any(|l| {
            l.paths.iter().any(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                )
            })
        });
        assert!(
            sup_above_gap,
            "expected supports between lower and upper C-arms"
        );
    }

    #[test]
    fn ironing_modes_differentiate_topmost_and_all_top_surfaces() {
        let base = make_box_mesh(20.0, 20.0, 4.0);
        let mut top = make_box_mesh(10.0, 10.0, 4.0);
        top.translate(5.0, 5.0, 4.0).unwrap();
        let mesh = TriangleMesh::merge(&[base, top]).unwrap();
        let has_ironing =
            |l: &SlicedLayer| l.paths.iter().any(|p| p.role == ExtrusionRole::Ironing);

        // TopmostSurface: irons ONLY the last layer (layer 39), NOT step ledge at layer 19.
        let mut cfg_topmost = PrintConfig::default();
        cfg_topmost.process.ironing.mode = IroningType::TopmostSurface;
        let plate_top = slice_single_mesh(&mesh, &cfg_topmost).unwrap();
        let top_ironed_layers: Vec<usize> = plate_top
            .layers
            .iter()
            .filter(|l| has_ironing(l))
            .map(|l| l.index)
            .collect();
        assert_eq!(top_ironed_layers, vec![plate_top.layers.len() - 1]);

        // AllTopSurfaces: irons BOTH step ledge (layer 19) AND topmost layer (layer 39).
        let mut cfg_all = PrintConfig::default();
        cfg_all.process.ironing.mode = IroningType::AllTopSurfaces;
        let plate_all = slice_single_mesh(&mesh, &cfg_all).unwrap();
        let all_ironed_layers: Vec<usize> = plate_all
            .layers
            .iter()
            .filter(|l| has_ironing(l))
            .map(|l| l.index)
            .collect();
        assert_eq!(all_ironed_layers, vec![19, plate_all.layers.len() - 1]);

        // Verify scaled flow ratio stays low-flow on ironing paths.
        let sample_flow = plate_all
            .layers
            .last()
            .unwrap()
            .paths
            .iter()
            .find(|p| p.role == ExtrusionRole::Ironing)
            .unwrap()
            .flow_ratio;
        assert!(sample_flow > 0.005 && sample_flow < 0.10);
    }

    fn make_tapered_wedge_mesh(
        length: f64,
        wide_w: f64,
        narrow_w: f64,
        height: f64,
    ) -> TriangleMesh {
        let hw0 = 0.5 * wide_w;
        let hw1 = 0.5 * narrow_w;
        let p000 = Point3::new(0.0, -hw0, 0.0);
        let p100 = Point3::new(length, -hw1, 0.0);
        let p110 = Point3::new(length, hw1, 0.0);
        let p010 = Point3::new(0.0, hw0, 0.0);
        let p001 = Point3::new(0.0, -hw0, height);
        let p101 = Point3::new(length, -hw1, height);
        let p111 = Point3::new(length, hw1, height);
        let p011 = Point3::new(0.0, hw0, height);

        let mut tris = Vec::with_capacity(12);
        let mut push_q = |a: Point3, b: Point3, c: Point3, d: Point3| {
            tris.push(Triangle::new(a, b, c));
            tris.push(Triangle::new(a, c, d));
        };
        push_q(p000, p010, p110, p100);
        push_q(p001, p101, p111, p011);
        push_q(p000, p100, p101, p001);
        push_q(p010, p011, p111, p110);
        push_q(p000, p001, p011, p010);
        push_q(p100, p110, p111, p101);
        TriangleMesh::new(tris).unwrap()
    }

    fn make_hollow_cyl_mesh(
        outer_r: f64,
        inner_r: f64,
        height: f64,
        segments: usize,
    ) -> TriangleMesh {
        let mut tris = Vec::with_capacity(segments * 8);
        let mut push_q = |a: Point3, b: Point3, c: Point3, d: Point3| {
            tris.push(Triangle::new(a, b, c));
            tris.push(Triangle::new(a, c, d));
        };
        for i in 0..segments {
            let a0 = TAU * (i as f64) / (segments as f64);
            let a1 = TAU * (((i + 1) % segments) as f64) / (segments as f64);
            let ob0 = Point3::new(outer_r * a0.cos(), outer_r * a0.sin(), 0.0);
            let ob1 = Point3::new(outer_r * a1.cos(), outer_r * a1.sin(), 0.0);
            let ot0 = Point3::new(outer_r * a0.cos(), outer_r * a0.sin(), height);
            let ot1 = Point3::new(outer_r * a1.cos(), outer_r * a1.sin(), height);
            let ib0 = Point3::new(inner_r * a0.cos(), inner_r * a0.sin(), 0.0);
            let ib1 = Point3::new(inner_r * a1.cos(), inner_r * a1.sin(), 0.0);
            let it0 = Point3::new(inner_r * a0.cos(), inner_r * a0.sin(), height);
            let it1 = Point3::new(inner_r * a1.cos(), inner_r * a1.sin(), height);
            push_q(ob0, ob1, ot1, ot0);
            push_q(ib1, ib0, it0, it1);
            push_q(ib0, ib1, ob1, ob0);
            push_q(ot0, ot1, it1, it0);
        }
        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn arachne_standard_cube_matches_classic_walls_and_infill() {
        let mesh = make_box_mesh(20.0, 20.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.wall_loops = 2;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mid = &plate.layers[10];
        let outer: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::OuterWall)
            .collect();
        let inner: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::InnerWall)
            .collect();
        let infill: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::SparseInfill)
            .collect();
        assert_eq!(outer.len(), 1);
        assert_eq!(inner.len(), 1);
        assert!(!infill.is_empty());
        assert!(outer[0].closed && inner[0].closed);
        assert!((outer[0].width_mm - cfg.process.outer_wall_width_mm).abs() < 0.01);
        assert!((inner[0].width_mm - cfg.process.inner_wall_width_mm).abs() < 0.01);
        assert!(outer[0].points.len() <= 6 && inner[0].points.len() <= 6);
    }

    #[test]
    fn arachne_thin_rib_prints_single_medial_bead() {
        let mesh = make_box_mesh(20.0, 0.50, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_width_mm = 0.42;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mid = &plate.layers[5];
        let outer: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::OuterWall)
            .collect();
        let inner_count = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::InnerWall)
            .count();
        assert_eq!(
            outer.len(),
            1,
            "expected 1 medial bead path, got {:?}",
            outer
        );
        assert_eq!(inner_count, 0);
        assert!(!outer[0].closed);
        assert!(
            (outer[0].width_mm - 0.50).abs() < 0.03,
            "width = {}",
            outer[0].width_mm
        );
    }

    #[test]
    fn arachne_thin_rib_over_air_falls_back_to_anchored_classic_walls() {
        fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> ExPolygon {
            ExPolygon::new(
                Polygon::new(vec![
                    Point2::from_mm(x0, y0).unwrap(),
                    Point2::from_mm(x1, y0).unwrap(),
                    Point2::from_mm(x1, y1).unwrap(),
                    Point2::from_mm(x0, y1).unwrap(),
                ]),
                Vec::new(),
            )
        }
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_width_mm = 0.42;

        // A 0.50 mm rib spanning 6 mm, resting only on its two 1 mm end pads.
        let rib = vec![rect(10.0, 10.0, 16.0, 10.5)];
        let pads = vec![rect(10.0, 10.0, 11.0, 10.5), rect(15.0, 10.0, 16.0, 10.5)];

        // Fully supported: keeps the single variable-width medial bead.
        let (supported, _) = build_perimeters(&rib, 5, 0.2, &cfg, Some(&rib)).unwrap();
        assert!(
            supported.iter().any(|p| !p.closed),
            "supported rib should keep its open medial bead"
        );

        // Over air: no floating open center bead; walls are closed loops spanning end to end.
        let (bridged, _) = build_perimeters(&rib, 5, 0.2, &cfg, Some(&pads)).unwrap();
        assert!(!bridged.is_empty());
        assert!(
            bridged.iter().all(|p| p.closed),
            "unsupported thin rib must not emit floating open center beads: {bridged:?}"
        );
        let span = bridged
            .iter()
            .flat_map(|p| p.points.iter().map(|q| q.to_mm().0))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
        assert!(
            span.0 < 11.0 && span.1 > 15.0,
            "walls must reach both pads: {span:?}"
        );

        // Ultra-thin 0.30 mm rib (< outer_wall_width_mm = 0.42 mm) where classic walls collapse:
        // must still emit an Arachne medial bead instead of disappearing.
        let ultra_thin_rib = vec![rect(10.0, 10.0, 16.0, 10.30)];
        let ultra_thin_pads = vec![rect(10.0, 10.0, 11.0, 10.30), rect(15.0, 10.0, 16.0, 10.30)];
        let (ultra_thin_paths, _) =
            build_perimeters(&ultra_thin_rib, 5, 0.2, &cfg, Some(&ultra_thin_pads)).unwrap();
        assert!(
            !ultra_thin_paths.is_empty(),
            "ultra-thin bridged rib must not disappear when classic fallback is empty"
        );
    }

    #[test]
    fn arachne_gapfree_intermediate_wall() {
        let mesh = make_box_mesh(20.0, 1.05, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_width_mm = 0.42;
        cfg.process.inner_wall_width_mm = 0.45;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mid = &plate.layers[5];
        let outer: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::OuterWall)
            .collect();
        let inner_count = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::InnerWall)
            .count();
        let infill_count = mid
            .paths
            .iter()
            .filter(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::SparseInfill
                        | ExtrusionRole::BottomSurface
                        | ExtrusionRole::TopSurface
                )
            })
            .count();
        assert_eq!(outer.len(), 1);
        assert!(outer[0].closed);
        assert_eq!(inner_count, 0);
        assert_eq!(infill_count, 0);
        assert!(
            (outer[0].width_mm - 0.546).abs() < 0.03,
            "outer width = {}",
            outer[0].width_mm
        );
    }

    #[test]
    fn arachne_tapered_wedge_modulates_width_and_prints_tip() {
        let mesh = make_tapered_wedge_mesh(24.0, 4.0, 0.25, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.wall_loops = 2;
        cfg.process.sparse_infill_density = 0.20;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mid = &plate.layers[5];
        let walls: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| matches!(p.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall))
            .collect();
        assert!(!walls.is_empty());

        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_w = f64::INFINITY;
        let mut max_w = 0.0f64;
        for w in &walls {
            min_w = min_w.min(w.min_width_mm());
            max_w = max_w.max(w.max_width_mm());
            for pt in &w.points {
                let px = pt.to_mm().0;
                min_x = min_x.min(px);
                max_x = max_x.max(px);
            }
        }
        let x_span = max_x - min_x;
        assert!(
            x_span >= 22.8,
            "x_span = {x_span:.3} (< 22.8 mm tip dropped)"
        );
        assert!(
            max_w / min_w >= 1.35,
            "width ratio {:.3} < 1.35 (min={min_w:.3}, max={max_w:.3})",
            max_w / min_w
        );

        let inner_loop_max_x = walls
            .iter()
            .filter(|w| w.role == ExtrusionRole::InnerWall && w.closed)
            .flat_map(|w| w.points.iter())
            .map(|pt| pt.to_mm().0)
            .fold(f64::NEG_INFINITY, f64::max);
        let inner_medial_min_x = walls
            .iter()
            .filter(|w| w.role == ExtrusionRole::InnerWall && !w.closed)
            .flat_map(|w| w.points.iter())
            .map(|pt| pt.to_mm().0)
            .fold(f64::INFINITY, f64::min);
        assert!(
            inner_loop_max_x.is_finite() && inner_medial_min_x.is_finite(),
            "expected both closed and medial InnerWall paths"
        );
        let inner_gap = (inner_medial_min_x - inner_loop_max_x).abs();
        assert!(
            inner_gap <= 0.25,
            "InnerWall 2->1 gap {inner_gap:.3} mm > 0.25 mm (loop_max={inner_loop_max_x:.3}, medial_min={inner_medial_min_x:.3})"
        );

        let tip = walls
            .iter()
            .copied()
            .find(|w| w.role == ExtrusionRole::OuterWall && !w.closed)
            .expect("expected open OuterWall medial tip path");
        assert!(
            tip.points.len() >= 4,
            "expected subdivided OuterWall tip points, got {}",
            tip.points.len()
        );
        assert!(tip.has_variable_width());
        let tip_ratio = tip.max_width_mm() / tip.min_width_mm();
        assert!(
            tip_ratio >= 1.5,
            "expected progressive tip width ratio >= 1.5, got {tip_ratio:.3} (min={:.3}, max={:.3})",
            tip.min_width_mm(),
            tip.max_width_mm()
        );

        for w in &walls {
            if !w.has_variable_width() || w.points.len() < 2 {
                continue;
            }
            let pn = w.points.len();
            let segs = if w.closed { pn } else { pn - 1 };
            for i in 0..segs {
                let j = (i + 1) % pn;
                let a = w.points[i].to_mm();
                let b = w.points[j].to_mm();
                let len = (b.0 - a.0).hypot(b.1 - a.1);
                if len > 0.30 {
                    let dw = (w.vertex_width_mm(j) - w.vertex_width_mm(i)).abs();
                    assert!(
                        dw <= 0.05,
                        "un-subdivided width jump {dw:.3} mm over {len:.3} mm segment on {:?}",
                        w.role
                    );
                }
            }
        }
    }

    #[test]
    fn arachne_thin_hollow_cylinder_prints_closed_medial_ring() {
        let mesh = make_hollow_cyl_mesh(10.0, 9.4, 2.0, 64);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_width_mm = 0.42;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mid = &plate.layers[5];
        let outer: Vec<_> = mid
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::OuterWall)
            .collect();
        assert_eq!(outer.len(), 1, "expected single closed medial ring");
        assert!(outer[0].closed, "expected closed ring on hollow cylinder");
        assert!(
            (outer[0].width_mm - 0.60).abs() < 0.05,
            "ring width = {}",
            outer[0].width_mm
        );
    }

    #[test]
    fn arachne_hostile_tiny_feature_never_panics() {
        let mesh = make_box_mesh(10.0, 0.05, 1.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Arachne;
        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let wall_cnt: usize = plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| matches!(p.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall))
            .count();
        assert_eq!(wall_cnt, 0);
    }

    #[test]
    fn tree_support_c_bracket_curves_around_lower_arm_to_build_plate() {
        let mesh = make_c_bracket_mesh(20.0, 8.0, 3.0, 5.0, 8.0, 3.0);
        let mut cfg = PrintConfig::default();
        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Tree;
        cfg.process.support.on_build_plate_only = true;
        cfg.process.support.interface_layers = 2;
        cfg.process.support.tree.max_branch_angle_deg = 45.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let has_layer0_sup = plate.layers[0]
            .paths
            .iter()
            .any(|p| p.role == ExtrusionRole::Support);
        assert!(
            has_layer0_sup,
            "expected tree trunk reaching build plate z=0"
        );

        let mut sup_count = 0usize;
        let mut iface_count = 0usize;
        for layer in &plate.layers {
            for p in &layer.paths {
                if p.role == ExtrusionRole::Support {
                    sup_count += 1;
                } else if p.role == ExtrusionRole::SupportInterface {
                    iface_count += 1;
                }
                if matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                ) {
                    for pt in &p.points {
                        for reg in &layer.slice_regions {
                            assert!(
                                !reg.contains_point(*pt),
                                "tree support collided with model at layer {} {:?}",
                                layer.index,
                                pt.to_mm()
                            );
                        }
                    }
                }
            }
        }
        assert!(sup_count > 10, "expected Support paths across gap");
        assert!(iface_count > 0, "expected SupportInterface paths");
    }

    #[test]
    fn tree_support_c_bracket_has_no_inverted_bulge_or_steep_overhang() {
        let mesh = make_c_bracket_mesh(24.0, 12.0, 4.0, 6.0, 6.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Tree;
        cfg.process.support.on_build_plate_only = true;
        cfg.process.support.interface_layers = 2;
        cfg.process.support.tree.max_branch_angle_deg = 45.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        assert!(
            plate.layers[0]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Support),
            "expected layer 0 trunks"
        );
        assert!(
            plate
                .layers
                .iter()
                .flat_map(|l| l.paths.iter())
                .any(|p| p.role == ExtrusionRole::SupportInterface),
            "expected SupportInterface paths under upper arm"
        );

        let max_step = cfg.process.layer_height_mm
            * cfg
                .process
                .support
                .tree
                .max_branch_angle_deg
                .to_radians()
                .tan();
        let max_flare = max_step + 0.15;

        let pt_to_seg_dist = |px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64| -> f64 {
            let dx = bx - ax;
            let dy = by - ay;
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 1e-18 {
                (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (px - (ax + t * dx)).hypot(py - (ay + t * dy))
        };

        let poly_area = |pts: &[Point2]| -> f64 {
            if pts.len() < 3 {
                return 0.0;
            }
            let mut sum = 0.0;
            for i in 0..pts.len() {
                let (x0, y0) = pts[i].to_mm();
                let (x1, y1) = pts[(i + 1) % pts.len()].to_mm();
                sum += x0 * y1 - x1 * y0;
            }
            0.5 * sum.abs()
        };

        for layer in &plate.layers {
            for p in &layer.paths {
                if matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                ) {
                    for pt in &p.points {
                        for reg in &layer.slice_regions {
                            assert!(
                                !reg.contains_point(*pt),
                                "support collided with model at layer {}",
                                layer.index
                            );
                        }
                    }
                }
            }
        }

        let mut trunk_areas = Vec::new();
        let mut mid_areas = Vec::new();
        for i in 1..plate.layers.len() {
            let cur = &plate.layers[i];
            let prev = &plate.layers[i - 1];
            let cur_sup: Vec<&ExtrusionPath> = cur
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::Support && p.closed && p.points.len() >= 3)
                .collect();
            let prev_sup: Vec<&ExtrusionPath> = prev
                .paths
                .iter()
                .filter(|p| {
                    matches!(
                        p.role,
                        ExtrusionRole::Support | ExtrusionRole::SupportInterface
                    ) && p.closed
                        && !p.points.is_empty()
                })
                .collect();

            let prev_outer_polys: Vec<Polygon> = prev_sup
                .iter()
                .map(|q| Polygon::new(q.points.clone()))
                .collect();

            for p in &cur_sup {
                for pt in &p.points {
                    if prev_outer_polys.iter().any(|poly| poly.contains_point(*pt)) {
                        continue;
                    }
                    let (px, py) = pt.to_mm();
                    let min_d = prev_sup
                        .iter()
                        .map(|q| {
                            let qn = q.points.len();
                            (0..qn)
                                .map(|si| {
                                    let a = q.points[si].to_mm();
                                    let b = q.points[(si + 1) % qn].to_mm();
                                    pt_to_seg_dist(px, py, a.0, a.1, b.0, b.1)
                                })
                                .fold(f64::INFINITY, f64::min)
                        })
                        .fold(f64::INFINITY, f64::min);
                    assert!(
                        min_d <= max_flare,
                        "steep support overhang on layer {} (z={:.2} mm): {min_d:.3} mm > {max_flare:.3} mm",
                        cur.index,
                        cur.z_top_mm
                    );
                }
            }

            let outer_polys: Vec<(f64, Polygon)> = cur_sup
                .iter()
                .map(|p| {
                    let poly = Polygon::new(p.points.clone());
                    (poly_area(&p.points), poly)
                })
                .collect();
            let mut layer_outer_areas = Vec::new();
            for (idx, (area, poly)) in outer_polys.iter().enumerate() {
                let sample = poly.points[0];
                let nested = outer_polys
                    .iter()
                    .enumerate()
                    .any(|(j, (other_area, other))| {
                        j != idx && *other_area > *area + 1e-3 && other.contains_point(sample)
                    });
                if !nested {
                    layer_outer_areas.push(*area);
                }
            }
            if !layer_outer_areas.is_empty() {
                if (1.0..=3.6).contains(&cur.z_top_mm) {
                    trunk_areas.extend(layer_outer_areas);
                } else if (4.6..=8.4).contains(&cur.z_top_mm) {
                    mid_areas.extend(layer_outer_areas);
                }
            }
        }

        assert!(!trunk_areas.is_empty() && !mid_areas.is_empty());
        let mean_trunk = trunk_areas.iter().sum::<f64>() / (trunk_areas.len() as f64);
        let mean_mid = mid_areas.iter().sum::<f64>() / (mid_areas.len() as f64);
        assert!(
            mean_trunk >= 0.65 * mean_mid,
            "inverted tree trunk detected: mean trunk area {mean_trunk:.2} mm2 < 0.65 * mid area {mean_mid:.2} mm2"
        );

        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for r in &plate.layers[50].slice_regions {
            if let Some(aabb) = r.aabb() {
                let (x0, y0) = aabb.min.to_mm();
                let (x1, y1) = aabb.max.to_mm();
                min_x = min_x.min(x0);
                min_y = min_y.min(y0);
                max_x = max_x.max(x1);
                max_y = max_y.max(y1);
            }
        }
        assert!(min_x < max_x && min_y < max_y);

        let top_iface: Vec<&ExtrusionPath> = plate.layers[48]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::SupportInterface && !p.points.is_empty())
            .collect();
        assert!(
            !top_iface.is_empty(),
            "expected SupportInterface on layer 48 (z={:.2} mm)",
            plate.layers[48].z_top_mm
        );

        let min_iface_dist = |px: f64, py: f64| -> f64 {
            top_iface
                .iter()
                .map(|q| {
                    let qn = q.points.len();
                    if qn == 1 {
                        let (ax, ay) = q.points[0].to_mm();
                        return (px - ax).hypot(py - ay);
                    }
                    let seg_count = if q.closed { qn } else { qn - 1 };
                    (0..seg_count)
                        .map(|si| {
                            let a = q.points[si].to_mm();
                            let b = q.points[(si + 1) % qn].to_mm();
                            pt_to_seg_dist(px, py, a.0, a.1, b.0, b.1)
                        })
                        .fold(f64::INFINITY, f64::min)
                })
                .fold(f64::INFINITY, f64::min)
        };

        let mid_y = 0.5 * (min_y + max_y);
        for (label, px, py, max_dist) in [
            (
                "outer front-right corner",
                max_x - 0.225,
                min_y + 0.225,
                0.50,
            ),
            (
                "outer back-right corner",
                max_x - 0.225,
                max_y - 0.225,
                0.50,
            ),
            ("right-edge midpoint", max_x - 0.225, mid_y, 0.50),
            ("overhang center", min_x + 15.0, mid_y, 0.60),
        ] {
            let d = min_iface_dist(px, py);
            assert!(
                d <= max_dist,
                "layer 48 SupportInterface missed {label} ({px:.2}, {py:.2}): min dist {d:.3} mm > {max_dist:.3} mm"
            );
        }
    }

    #[test]
    fn tree_support_bridge_arch_merges_branches_and_saves_filament() {
        let mesh = make_bridge_arch_mesh(5.0, 16.0, 10.0, 10.0, 2.0);
        let mut cfg_tree = PrintConfig::default();
        cfg_tree.process.support.enabled = true;
        cfg_tree.process.support.style = SupportStyle::Tree;
        cfg_tree.process.support.interface_layers = 2;

        let plate_tree = slice_single_mesh(&mesh, &cfg_tree).unwrap();
        let mut cfg_grid = cfg_tree.clone();
        cfg_grid.process.support.style = SupportStyle::Grid;
        let plate_grid = slice_single_mesh(&mesh, &cfg_grid).unwrap();

        let sup_len = |plate: &SlicedPlate| -> f64 {
            plate
                .layers
                .iter()
                .flat_map(|l| l.paths.iter())
                .filter(|p| {
                    matches!(
                        p.role,
                        ExtrusionRole::Support | ExtrusionRole::SupportInterface
                    )
                })
                .map(path_length_mm)
                .sum()
        };

        let len_tree = sup_len(&plate_tree);
        let len_grid = sup_len(&plate_grid);
        assert!(len_tree > 0.0);
        assert!(
            len_tree < len_grid,
            "tree length {len_tree:.1} mm not less than grid {len_grid:.1} mm"
        );

        let top_tip_count = plate_tree.layers[46]
            .paths
            .iter()
            .filter(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                )
            })
            .count();
        let base_trunk_count = plate_tree.layers[1]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::Support && p.closed)
            .count();
        assert!(base_trunk_count >= 1);
        assert!(
            base_trunk_count < top_tip_count,
            "expected branches to merge into fewer trunks: base={base_trunk_count} vs top={top_tip_count}"
        );
    }

    #[test]
    fn tree_support_overhang_ramp_supports_60deg_slope() {
        let mesh = make_overhang_ramp_mesh(10.0, 12.0, 10.0, 60.0);
        let mut cfg = PrintConfig::default();
        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Tree;
        cfg.process.support.threshold_angle_deg = 45.0;
        cfg.process.support.interface_layers = 2;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mut saw_sup = false;
        let mut saw_iface = false;
        for layer in &plate.layers {
            for p in &layer.paths {
                if p.role == ExtrusionRole::Support {
                    saw_sup = true;
                } else if p.role == ExtrusionRole::SupportInterface {
                    saw_iface = true;
                }
                if matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                ) {
                    for pt in &p.points {
                        for reg in &layer.slice_regions {
                            assert!(!reg.contains_point(*pt));
                        }
                    }
                }
            }
        }
        assert!(saw_sup, "expected Support paths on 60 deg overhang ramp");
        assert!(saw_iface, "expected SupportInterface paths on ramp");
    }

    #[test]
    fn tree_support_never_emits_floating_midair_circles() {
        let box_at = |x: f64, y: f64, z: f64, w: f64, d: f64, h: f64| -> Vec<Triangle> {
            make_box_mesh(w, d, h)
                .triangles
                .iter()
                .map(|t| {
                    let mv = |q: Point3| Point3::new(q.x + x, q.y + y, q.z + z);
                    Triangle::new(mv(t.a), mv(t.b), mv(t.c))
                })
                .collect()
        };

        let mut tris = Vec::new();
        // Thin vertical spine wall with staggered ribs on BOTH sides (similar to thin walls with ears)
        tris.extend(box_at(0.0, 0.0, 0.0, 3.0, 80.0, 26.0));
        for (k, z) in [6.0, 10.0, 14.0, 18.0].into_iter().enumerate() {
            let y0 = 6.0 + (k as f64) * 14.0;
            tris.extend(box_at(3.0, y0, z, 5.0, 8.0, 1.8));
            tris.extend(box_at(-5.0, y0 + 5.0, z + 1.0, 5.0, 8.0, 1.8));
        }
        // Multi-level stacked shelves + nearby pillar & parallel wall
        for (k, z) in [8.0, 14.0, 20.0].into_iter().enumerate() {
            tris.extend(box_at(
                14.0,
                10.0 + (k as f64) * 5.0,
                z,
                12.0,
                48.0 - (k as f64) * 8.0,
                1.6,
            ));
        }
        tris.extend(box_at(19.0, 28.0, 0.0, 4.0, 4.0, 26.0));
        tris.extend(box_at(29.0, 14.0, 0.0, 4.0, 50.0, 24.0));
        let composite = TriangleMesh::new(tris).unwrap();

        for plate_only in [false, true] {
            let mut cfg = PrintConfig::default();
            cfg.process.support.enabled = true;
            cfg.process.support.style = SupportStyle::Tree;
            cfg.process.support.on_build_plate_only = plate_only;
            cfg.process.support.interface_layers = 2;
            cfg.process.support.tree.max_branch_angle_deg = 45.0;

            let plate = slice_single_mesh(&composite, &cfg).unwrap();
            let mut saw_sup = false;
            let mut saw_iface = false;
            let has_l0_sup = plate.layers[0]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Support);
            assert!(
                has_l0_sup,
                "expected layer 0 trunks for plate_only={plate_only}"
            );

            let max_step = cfg.process.layer_height_mm
                * cfg
                    .process
                    .support
                    .tree
                    .max_branch_angle_deg
                    .to_radians()
                    .tan();
            let reach_tol = max_step + cfg.process.support.line_width_mm + 0.35;

            for i in 1..plate.layers.len() {
                let cur = &plate.layers[i];
                let prev = &plate.layers[i - 1];
                let z_bot = cur.z_top_mm - cur.height_mm;
                let gap_target = (z_bot - cfg.process.support.bottom_z_distance_mm).max(0.0);

                for p in &cur.paths {
                    if !matches!(
                        p.role,
                        ExtrusionRole::Support | ExtrusionRole::SupportInterface
                    ) || (!p.closed && p.role == ExtrusionRole::Support)
                        || p.points.is_empty()
                    {
                        continue;
                    }
                    if p.role == ExtrusionRole::Support {
                        saw_sup = true;
                    } else {
                        saw_iface = true;
                    }
                    let n_pts = p.points.len() as f64;
                    let (mut cx, mut cy) = (0.0, 0.0);
                    for pt in &p.points {
                        let (x, y) = pt.to_mm();
                        cx += x / n_pts;
                        cy += y / n_pts;
                    }
                    let check_pts =
                        std::iter::once((cx, cy)).chain(p.points.iter().map(|pt| pt.to_mm()));

                    let pt_to_seg_dist =
                        |px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64| -> f64 {
                            let dx = bx - ax;
                            let dy = by - ay;
                            let len2 = dx * dx + dy * dy;
                            let t = if len2 > 1e-18 {
                                (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            (px - (ax + t * dx)).hypot(py - (ay + t * dy))
                        };

                    let supported_by_prev_sup = prev.paths.iter().any(|q| {
                        if !matches!(
                            q.role,
                            ExtrusionRole::Support | ExtrusionRole::SupportInterface
                        ) || q.points.is_empty()
                        {
                            return false;
                        }
                        let qn = q.points.len();
                        let seg_count = if q.closed { qn } else { qn.saturating_sub(1) };
                        let min_d = p
                            .points
                            .iter()
                            .copied()
                            .chain(Point2::from_mm(cx, cy).ok())
                            .map(|pt| {
                                let (px, py) = pt.to_mm();
                                (0..seg_count.max(1))
                                    .map(|si| {
                                        let a = q.points[si].to_mm();
                                        let b = if seg_count == 0 {
                                            a
                                        } else {
                                            q.points[(si + 1) % qn].to_mm()
                                        };
                                        pt_to_seg_dist(px, py, a.0, a.1, b.0, b.1)
                                    })
                                    .fold(f64::INFINITY, f64::min)
                            })
                            .fold(f64::INFINITY, f64::min);
                        min_d <= reach_tol
                    });

                    let supported_by_model = !plate_only
                        && z_bot > cfg.process.support.bottom_z_distance_mm
                        && plate.layers[..i].iter().any(|bl| {
                            (bl.z_top_mm - gap_target).abs() <= bl.height_mm * 0.75 + 1e-3
                                && check_pts.clone().any(|(px, py)| {
                                    Point2::from_mm(px, py).is_ok_and(|c| {
                                        bl.slice_regions.iter().any(|r| r.contains_point(c))
                                    })
                                })
                        });

                    assert!(
                        supported_by_prev_sup || supported_by_model,
                        "floating tree support contour on layer {} (z={:.2} mm, plate_only={plate_only}) at ({cx:.2}, {cy:.2})",
                        cur.index,
                        cur.z_top_mm
                    );
                }
            }
            assert!(
                saw_sup,
                "expected Support paths for plate_only={plate_only}"
            );
            assert!(
                saw_iface,
                "expected SupportInterface paths for plate_only={plate_only}"
            );
        }
    }

    #[test]
    fn adaptive_dome_and_top_shell_thickness_propagate_heights() {
        let dome = layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::Dome).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.adaptive_layer_height.enabled = true;
        cfg.process.adaptive_layer_height.min_layer_height_mm = Some(0.08);
        cfg.process.adaptive_layer_height.max_layer_height_mm = Some(0.28);
        cfg.process.adaptive_layer_height.quality = 0.6;
        cfg.process.top_shell_layers = 3;
        cfg.process.top_shell_thickness_mm = Some(0.6);

        let plate = slice_single_mesh(&dome, &cfg).unwrap();
        assert!((plate.layers.last().unwrap().z_top_mm - 18.0).abs() < 1e-6);

        let heights: Vec<f64> = plate.layers.iter().skip(1).map(|l| l.height_mm).collect();
        let min_h = heights.iter().copied().fold(f64::INFINITY, f64::min);
        let max_h = heights.iter().copied().fold(0.0, f64::max);
        assert!(
            min_h <= 0.10,
            "expected fine layers near dome cap, got {min_h}"
        );
        assert!(
            max_h >= 0.24,
            "expected thick layers on vertical base, got {max_h}"
        );

        // Every path in a variable-height layer carries the layer's exact height_mm.
        for layer in &plate.layers {
            for path in &layer.paths {
                assert!((path.height_mm - layer.height_mm).abs() < 1e-9);
            }
        }
        // Verify physical top_shell_thickness_mm propagates across > top_shell_layers thin layers.
        let flat_top = make_box_mesh(16.0, 16.0, 4.0);
        let mut cfg_thick = PrintConfig::default();
        cfg_thick.process.layer_height_mm = 0.08;
        cfg_thick.process.first_layer_height_mm = 0.2;
        cfg_thick.process.top_shell_layers = 2;
        cfg_thick.process.top_shell_thickness_mm = Some(0.6);
        let mut cfg_no_thick = cfg_thick.clone();
        cfg_no_thick.process.top_shell_thickness_mm = None;

        let plate_with_thick = slice_single_mesh(&flat_top, &cfg_thick).unwrap();
        let plate_no_thick = slice_single_mesh(&flat_top, &cfg_no_thick).unwrap();
        let top_region_solid_len = |pl: &SlicedPlate| -> f64 {
            pl.layers
                .iter()
                .filter(|l| l.z_top_mm > 2.0)
                .flat_map(|l| l.paths.iter())
                .filter(|p| {
                    matches!(
                        p.role,
                        ExtrusionRole::TopSurface | ExtrusionRole::InternalSolidInfill
                    )
                })
                .map(path_length_mm)
                .sum()
        };
        let len_with_thick = top_region_solid_len(&plate_with_thick);
        let len_without_thick = top_region_solid_len(&plate_no_thick);
        assert!(
            len_with_thick > len_without_thick * 2.5,
            "expected 0.6 mm top_shell_thickness to propagate across thin 0.08 mm layers ({len_with_thick:.1} vs {len_without_thick:.1})"
        );
    }

    #[test]
    fn height_ranges_override_height_infill_and_walls() {
        let mesh = make_box_mesh(20.0, 20.0, 12.0);
        let mut cfg = PrintConfig::default();
        cfg.process.height_ranges = vec![
            layercraft_config::HeightRangeModifier {
                min_z_mm: 0.0,
                max_z_mm: 4.0,
                layer_height_mm: Some(0.25),
                overrides: Default::default(),
            },
            layercraft_config::HeightRangeModifier {
                min_z_mm: 4.0,
                max_z_mm: 8.0,
                layer_height_mm: Some(0.10),
                overrides: layercraft_config::ModifierOverrides {
                    sparse_infill_density: Some(0.55),
                    sparse_infill_pattern: Some(InfillPattern::Gyroid),
                    ..Default::default()
                },
            },
            layercraft_config::HeightRangeModifier {
                min_z_mm: 8.0,
                max_z_mm: 12.0,
                layer_height_mm: Some(0.20),
                overrides: layercraft_config::ModifierOverrides {
                    wall_loops: Some(4),
                    ..Default::default()
                },
            },
        ];

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        assert!((plate.layers.last().unwrap().z_top_mm - 12.0).abs() < 1e-6);
        let mid_layer = plate
            .layers
            .iter()
            .find(|l| l.z_top_mm > 5.0 && l.z_top_mm < 7.0)
            .unwrap();
        assert!((mid_layer.height_mm - 0.10).abs() < 1e-4);

        let low_inner_walls = plate
            .layers
            .iter()
            .find(|l| l.z_top_mm > 1.5 && l.z_top_mm < 3.0)
            .unwrap()
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::InnerWall)
            .count();
        let top_inner_walls = plate
            .layers
            .iter()
            .find(|l| l.z_top_mm > 9.0 && l.z_top_mm < 11.0)
            .unwrap()
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::InnerWall)
            .count();
        assert_eq!(low_inner_walls, 1);
        assert_eq!(top_inner_walls, 3);
    }

    #[test]
    fn modifier_volumes_override_infill_walls_ironing_and_overlap_disjointly() {
        let mesh = make_box_mesh(30.0, 20.0, 12.0);
        let cfg = PrintConfig::default();

        // Modifier 1: high infill + more walls in center Box
        let box_raw =
            layercraft_mesh::build_modifier_primitive(layercraft_mesh::ModifierPrimitive::Box {
                width_mm: 12.0,
                depth_mm: 12.0,
                height_mm: 12.0,
            })
            .unwrap();
        let box_mod = ModifierVolume {
            id: 1,
            name: "dense_core".to_owned(),
            role: layercraft_config::ModifierRole::Modifier,
            mesh: layercraft_mesh::prepare_modifier_mesh(
                &box_raw,
                layercraft_mesh::ModifierTransform {
                    position_xyz_mm: [125.0, 125.0, 6.0],
                    ..Default::default()
                },
            )
            .unwrap(),
            overrides: layercraft_config::ModifierOverrides {
                sparse_infill_density: Some(0.60),
                sparse_infill_pattern: Some(InfillPattern::Gyroid),
                wall_loops: Some(4),
                ..Default::default()
            },
        };

        // Modifier 2: overlapping Cylinder overriding density even higher (0.80) + topmost ironing
        let cyl_raw = layercraft_mesh::build_modifier_primitive(
            layercraft_mesh::ModifierPrimitive::Cylinder {
                radius_mm: 4.0,
                height_mm: 6.0,
                segments: 24,
            },
        )
        .unwrap();
        let cyl_mod = ModifierVolume {
            id: 2,
            name: "iron_boss".to_owned(),
            role: layercraft_config::ModifierRole::Modifier,
            mesh: layercraft_mesh::prepare_modifier_mesh(
                &cyl_raw,
                layercraft_mesh::ModifierTransform {
                    position_xyz_mm: [125.0, 125.0, 10.0],
                    ..Default::default()
                },
            )
            .unwrap(),
            overrides: layercraft_config::ModifierOverrides {
                sparse_infill_density: Some(0.80),
                ironing_mode: Some(IroningType::TopmostSurface),
                ..Default::default()
            },
        };

        // Out-of-bounds modifier outside the bed/part should cleanly be a no-op without panicking
        let off_mod = ModifierVolume {
            id: 3,
            name: "off_bed".to_owned(),
            role: layercraft_config::ModifierRole::Modifier,
            mesh: layercraft_mesh::prepare_modifier_mesh(
                &box_raw,
                layercraft_mesh::ModifierTransform {
                    position_xyz_mm: [10.0, 10.0, 5.0],
                    ..Default::default()
                },
            )
            .unwrap(),
            overrides: layercraft_config::ModifierOverrides {
                sparse_infill_density: Some(0.90),
                ..Default::default()
            },
        };

        let base_plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let mod_plate =
            slice_single_mesh_with_modifiers(&mesh, &cfg, &[box_mod, cyl_mod, off_mod]).unwrap();

        let infill_len = |plate: &SlicedPlate| -> f64 {
            plate
                .layers
                .iter()
                .flat_map(|l| l.paths.iter())
                .filter(|p| p.role == ExtrusionRole::SparseInfill)
                .map(path_length_mm)
                .sum()
        };
        assert!(infill_len(&mod_plate) > infill_len(&base_plate));

        // Topmost ironing present ONLY on the last layer, and strictly inside cylinder footprint
        let iron_lower = mod_plate.layers[..mod_plate.layers.len() - 1]
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| p.role == ExtrusionRole::Ironing)
            .count();
        assert_eq!(iron_lower, 0);
        let iron_top: Vec<&ExtrusionPath> = mod_plate
            .layers
            .last()
            .unwrap()
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::Ironing)
            .collect();
        assert!(!iron_top.is_empty());
        for p in iron_top {
            for pt in &p.points {
                let (x, y) = pt.to_mm();
                assert!(
                    (x - 125.0).hypot(y - 125.0) <= 4.1,
                    "ironing leaked outside modifier cylinder at ({x:.2}, {y:.2})"
                );
            }
        }
    }

    #[test]
    fn support_blocker_and_enforcer_modifiers_control_supports() {
        // 1) SupportBlocker removes tree support over CBracket overhang
        let cbracket = make_c_bracket_mesh(20.0, 8.0, 3.0, 5.0, 8.0, 3.0);
        let mut cfg_sup = PrintConfig::default();
        cfg_sup.process.support.enabled = true;
        cfg_sup.process.support.style = SupportStyle::Tree;
        cfg_sup.process.support.on_build_plate_only = true;

        let blocker_box =
            layercraft_mesh::build_modifier_primitive(layercraft_mesh::ModifierPrimitive::Box {
                width_mm: 30.0,
                depth_mm: 20.0,
                height_mm: 16.0,
            })
            .unwrap();
        let blocker = ModifierVolume {
            id: 1,
            name: "blocker".to_owned(),
            role: layercraft_config::ModifierRole::SupportBlocker,
            mesh: layercraft_mesh::prepare_modifier_mesh(
                &blocker_box,
                layercraft_mesh::ModifierTransform {
                    position_xyz_mm: [125.0, 125.0, 8.0],
                    ..Default::default()
                },
            )
            .unwrap(),
            overrides: Default::default(),
        };
        let blocked_plate =
            slice_single_mesh_with_modifiers(&cbracket, &cfg_sup, &[blocker]).unwrap();
        let sup_count = blocked_plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .filter(|p| {
                matches!(
                    p.role,
                    ExtrusionRole::Support | ExtrusionRole::SupportInterface
                )
            })
            .count();
        assert_eq!(
            sup_count, 0,
            "support blocker should suppress all support paths"
        );

        // 2) SupportEnforcer forces support under BridgeArch span even when global support.enabled == false
        let bridge = make_bridge_arch_mesh(5.0, 16.0, 10.0, 10.0, 2.0);
        let mut cfg_no_sup = PrintConfig::default();
        cfg_no_sup.process.support.enabled = false;
        cfg_no_sup.process.support.interface_layers = 2;

        let cyl_raw = layercraft_mesh::build_modifier_primitive(
            layercraft_mesh::ModifierPrimitive::Cylinder {
                radius_mm: 4.5,
                height_mm: 12.0,
                segments: 24,
            },
        )
        .unwrap();
        let enforcer = ModifierVolume {
            id: 2,
            name: "enforcer".to_owned(),
            role: layercraft_config::ModifierRole::SupportEnforcer,
            mesh: layercraft_mesh::prepare_modifier_mesh(
                &cyl_raw,
                layercraft_mesh::ModifierTransform {
                    position_xyz_mm: [125.0, 125.0, 6.0],
                    ..Default::default()
                },
            )
            .unwrap(),
            overrides: Default::default(),
        };
        let enforced_plate =
            slice_single_mesh_with_modifiers(&bridge, &cfg_no_sup, &[enforcer]).unwrap();
        let has_sup = enforced_plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .any(|p| p.role == ExtrusionRole::Support);
        let has_iface = enforced_plate
            .layers
            .iter()
            .flat_map(|l| l.paths.iter())
            .any(|p| p.role == ExtrusionRole::SupportInterface);
        assert!(has_sup, "support enforcer should emit Support paths");
        assert!(
            has_iface,
            "support enforcer should emit SupportInterface paths"
        );

        // 3) Hostile modifier overrides fail cleanly via ConfigError
        let bad_mod = ModifierVolume {
            id: 3,
            name: "hostile".to_owned(),
            role: layercraft_config::ModifierRole::Modifier,
            mesh: blocker_box,
            overrides: layercraft_config::ModifierOverrides {
                sparse_infill_density: Some(-0.5),
                ..Default::default()
            },
        };
        assert!(
            slice_single_mesh_with_modifiers(&mesh_for_bad_mod(), &cfg_no_sup, &[bad_mod]).is_err()
        );
    }

    fn mesh_for_bad_mod() -> TriangleMesh {
        make_box_mesh(10.0, 10.0, 4.0)
    }

    #[test]
    fn elephant_foot_and_xy_contour_hole_compensations_shift_dimensions() {
        let tube =
            layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::HollowTube).unwrap();

        let base = slice_single_mesh(&tube, &PrintConfig::default()).unwrap();
        let mut comp_cfg = PrintConfig::default();
        comp_cfg.process.elephant_foot_compensation_mm = 0.25;
        comp_cfg.process.xy_contour_compensation_mm = -0.30;
        comp_cfg.process.xy_hole_compensation_mm = 0.35;
        let comp = slice_single_mesh(&tube, &comp_cfg).unwrap();

        let span_of = |layer_idx: usize, plate: &SlicedPlate| -> (f64, f64) {
            let l = &plate.layers[layer_idx];
            let reg = &l.slice_regions[0];
            let ob = reg.outer.aabb().unwrap();
            let hb = reg.holes[0].aabb().unwrap();
            let outer_w = ob.max.to_mm().0 - ob.min.to_mm().0;
            let hole_w = hb.max.to_mm().0 - hb.min.to_mm().0;
            (outer_w, hole_w)
        };

        let (base_l0_o, base_l0_h) = span_of(0, &base);
        let (comp_l0_o, comp_l0_h) = span_of(0, &comp);
        assert!(
            comp_l0_o < base_l0_o - 0.9,
            "layer 0 outer width should shrink by ~1.10mm: {base_l0_o} -> {comp_l0_o}"
        );
        assert!(
            comp_l0_h > base_l0_h + 1.0,
            "layer 0 hole width should grow by ~1.20mm: {base_l0_h} -> {comp_l0_h}"
        );

        let (base_l5_o, base_l5_h) = span_of(5, &base);
        let (comp_l5_o, comp_l5_h) = span_of(5, &comp);
        assert!(
            (comp_l5_o - (base_l5_o - 0.60)).abs() < 0.05,
            "layer 5 outer width expected {:.2}, got {:.2}",
            base_l5_o - 0.60,
            comp_l5_o
        );
        assert!(
            (comp_l5_h - (base_l5_h + 0.70)).abs() < 0.05,
            "layer 5 hole width expected {:.2}, got {:.2}",
            base_l5_h + 0.70,
            comp_l5_h
        );
    }

    #[test]
    fn wall_order_emits_inner_outer_outer_inner_and_inner_outer_inner() {
        let box_mesh = make_box_mesh(24.0, 24.0, 2.0);
        for wall_gen in [WallGenerator::Classic, WallGenerator::Arachne] {
            for (order, expected) in [
                (
                    WallOrder::InnerOuter,
                    vec![
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::OuterWall,
                    ],
                ),
                (
                    WallOrder::OuterInner,
                    vec![
                        ExtrusionRole::OuterWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                    ],
                ),
                (
                    WallOrder::InnerOuterInner,
                    vec![
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::OuterWall,
                        ExtrusionRole::InnerWall,
                    ],
                ),
            ] {
                let mut cfg = PrintConfig::default();
                cfg.process.wall_generator = wall_gen;
                cfg.process.wall_loops = 3;
                cfg.process.wall_order = order;
                let plate = slice_single_mesh(&box_mesh, &cfg).unwrap();
                let roles: Vec<ExtrusionRole> = plate.layers[1]
                    .paths
                    .iter()
                    .filter(|p| {
                        matches!(p.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall)
                    })
                    .map(|p| p.role)
                    .collect();
                assert_eq!(roles, expected, "wall_gen={wall_gen:?} order={order:?}");
            }
        }
    }

    #[test]
    fn concentric_top_and_bottom_surfaces_emit_closed_nested_rings() {
        let box_mesh = make_box_mesh(20.0, 20.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.process.top_surface_pattern = SurfacePattern::Concentric;
        cfg.process.bottom_surface_pattern = SurfacePattern::Concentric;
        let plate = slice_single_mesh(&box_mesh, &cfg).unwrap();

        let bot_paths: Vec<&ExtrusionPath> = plate.layers[0]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::BottomSurface)
            .collect();
        assert!(bot_paths.len() >= 8);
        assert!(bot_paths.iter().all(|p| p.closed));

        let top_paths: Vec<&ExtrusionPath> = plate
            .layers
            .last()
            .unwrap()
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::TopSurface)
            .collect();
        assert!(top_paths.len() >= 8);
        assert!(top_paths.iter().all(|p| p.closed));
    }

    #[test]
    fn nearest_neighbor_island_ordering_groups_islands_and_reduces_travel() {
        let raw_box = make_box_mesh(16.0, 16.0, 2.0);
        let m1 = layercraft_mesh::prepare_transformed_object(
            &raw_box,
            layercraft_mesh::ObjectTransform {
                position_xy_mm: [40.0, 125.0],
                ..Default::default()
            },
        )
        .unwrap();
        let m2 = layercraft_mesh::prepare_transformed_object(
            &raw_box,
            layercraft_mesh::ObjectTransform {
                position_xy_mm: [200.0, 125.0],
                ..Default::default()
            },
        )
        .unwrap();
        let cfg = PrintConfig::default();
        let plate = slice_meshes(&[m1, m2], &cfg).unwrap();
        let top_layer = plate.layers.last().unwrap();

        // Expect island transitions (left <-> right) <= 1 because each island prints all of
        // its walls + skin before traveling to the other island.
        let mut sides: Vec<bool> = Vec::new();
        for p in &top_layer.paths {
            let x = p.points[0].to_mm().0;
            let right = x > 125.0;
            if sides.last().copied() != Some(right) {
                sides.push(right);
            }
        }
        assert_eq!(
            sides.len(),
            2,
            "expected 2 grouped islands, got {:?}",
            sides
        );
    }

    #[test]
    fn internal_bridge_detected_over_sparse_infill_and_skipped_over_solid() {
        let cube = make_box_mesh(20.0, 20.0, 8.0);
        let mut cfg = PrintConfig::default();
        cfg.process.top_shell_layers = 4;
        cfg.process.bottom_shell_layers = 3;
        cfg.process.sparse_infill_density = 0.15;
        cfg.process.detect_bridges = true;

        let plate = slice_single_mesh(&cube, &cfg).unwrap();
        let ib_layers: Vec<usize> = plate
            .layers
            .iter()
            .filter(|l| {
                l.paths
                    .iter()
                    .any(|p| p.role == ExtrusionRole::InternalBridge)
            })
            .map(|l| l.index)
            .collect();
        assert_eq!(
            ib_layers.len(),
            1,
            "expected 1 internal bridge layer: {ib_layers:?}"
        );

        // Stepped block (30x30x6 base + 16x16x6 top) has two top-shell transitions.
        let mut tris = Vec::new();
        tris.extend(make_box_mesh(30.0, 30.0, 6.0).triangles);
        let top = make_box_mesh(16.0, 16.0, 6.0);
        for t in top.triangles {
            tris.push(layercraft_geom::Triangle::new(
                Point3::new(t.a.x + 7.0, t.a.y + 7.0, t.a.z + 6.0),
                Point3::new(t.b.x + 7.0, t.b.y + 7.0, t.b.z + 6.0),
                Point3::new(t.c.x + 7.0, t.c.y + 7.0, t.c.z + 6.0),
            ));
        }
        let stepped = TriangleMesh::new(tris).unwrap();
        let stepped_plate = slice_single_mesh(&stepped, &cfg).unwrap();
        let stepped_ib_layers: usize = stepped_plate
            .layers
            .iter()
            .filter(|l| {
                l.paths
                    .iter()
                    .any(|p| p.role == ExtrusionRole::InternalBridge)
            })
            .count();
        assert_eq!(stepped_ib_layers, 2);

        // 100% sparse infill density has no sparse voids to bridge over.
        let mut solid_cfg = cfg.clone();
        solid_cfg.process.sparse_infill_density = 1.0;
        let solid_plate = slice_single_mesh(&cube, &solid_cfg).unwrap();
        let solid_ib: usize = solid_plate
            .layers
            .iter()
            .filter(|l| {
                l.paths
                    .iter()
                    .any(|p| p.role == ExtrusionRole::InternalBridge)
            })
            .count();
        assert_eq!(solid_ib, 0);
    }

    #[test]
    fn internal_bridge_anchors_endpoints_onto_sparse_infill_on_sloped_top() {
        let wave = layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::WaveCrestTile)
            .unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.sparse_infill_pattern = InfillPattern::Gyroid;
        cfg.process.sparse_infill_density = 0.20;
        cfg.process.detect_bridges = true;
        cfg.non_planar.enabled = false;

        let plate = slice_single_mesh(&wave, &cfg).unwrap();
        let mut total_ends = 0usize;
        let mut anchored_ends = 0usize;

        let seg_min_dist = |px: f64, py: f64, layer: &SlicedLayer| -> f64 {
            let mut best = f64::INFINITY;
            for p in &layer.paths {
                let n = p.points.len();
                if n < 2 {
                    continue;
                }
                let edges = if p.closed { n } else { n - 1 };
                for i in 0..edges {
                    let (ax, ay) = p.points[i].to_mm();
                    let (bx, by) = p.points[(i + 1) % n].to_mm();
                    let abx = bx - ax;
                    let aby = by - ay;
                    let ab2 = abx * abx + aby * aby;
                    let t = if ab2 > 1e-12 {
                        (((px - ax) * abx + (py - ay) * aby) / ab2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let qx = ax + t * abx;
                    let qy = ay + t * aby;
                    best = best.min((px - qx).hypot(py - qy));
                }
            }
            best
        };

        for idx in 25..plate.layers.len().min(36) {
            let cur = &plate.layers[idx];
            let prev = &plate.layers[idx - 1];
            for p in &cur.paths {
                if p.role != ExtrusionRole::InternalBridge || p.points.len() < 2 {
                    continue;
                }
                for w in p.points.windows(2) {
                    let (ax, ay) = w[0].to_mm();
                    let (bx, by) = w[1].to_mm();
                    if (bx - ax).hypot(by - ay) <= 0.80 {
                        continue;
                    }
                    total_ends += 2;
                    if seg_min_dist(ax, ay, prev) <= 0.60 {
                        anchored_ends += 1;
                    }
                    if seg_min_dist(bx, by, prev) <= 0.60 {
                        anchored_ends += 1;
                    }
                }
            }
        }
        assert!(total_ends >= 20, "expected sloped InternalBridge segments");
        let frac = (anchored_ends as f64) / (total_ends as f64);
        assert!(
            frac >= 0.95,
            "expected >= 95% anchored InternalBridge endpoints on L25..35, got {anchored_ends}/{total_ends} ({:.1}%)",
            frac * 100.0
        );

        let mut max_ib_paths = 0usize;
        let mut detached_micro_crumbs = 0usize;
        for layer in plate
            .layers
            .iter()
            .take(plate.layers.len().min(36))
            .skip(27)
        {
            let ib_paths: Vec<&ExtrusionPath> = layer
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::InternalBridge)
                .collect();
            max_ib_paths = max_ib_paths.max(ib_paths.len());
            for p in ib_paths {
                let tot_len = non_planar::polyline_length_mm(&p.points, p.closed);
                let max_seg = p
                    .points
                    .windows(2)
                    .map(|w| w[0].distance_mm(w[1]))
                    .fold(0.0_f64, f64::max);
                if tot_len < 2.5 && max_seg < 0.85 {
                    detached_micro_crumbs += 1;
                }
            }
        }
        assert!(
            max_ib_paths <= 32,
            "expected bounded InternalBridge fragmentation on L27..35 (<= 32 paths/layer), got {max_ib_paths}"
        );
        assert_eq!(
            detached_micro_crumbs, 0,
            "expected 0 detached InternalBridge micro-crumbs on L27..35, got {detached_micro_crumbs}"
        );
    }

    #[test]
    fn gyroid_waves_chain_cleanly_inside_region_without_crossing_holes() {
        let reg = vec![ExPolygon::new(
            Polygon::new(vec![
                Point2::from_mm(0.0, 0.0).unwrap(),
                Point2::from_mm(20.0, 0.0).unwrap(),
                Point2::from_mm(20.0, 20.0).unwrap(),
                Point2::from_mm(0.0, 20.0).unwrap(),
            ]),
            Vec::new(),
        )];
        let chained = generate_gyroid_infill(&reg, 1.0, 0.15, 0.45, 0.20, 120.0).unwrap();
        assert!(
            !chained.is_empty() && chained.len() <= 3,
            "expected gyroid waves to chain into <=3 paths on solid 20x20, got {}",
            chained.len()
        );

        let hole_center = Point2::from_mm(10.0, 10.0).unwrap();
        let holed = vec![ExPolygon::new(
            Polygon::new(vec![
                Point2::from_mm(0.0, 0.0).unwrap(),
                Point2::from_mm(20.0, 0.0).unwrap(),
                Point2::from_mm(20.0, 20.0).unwrap(),
                Point2::from_mm(0.0, 20.0).unwrap(),
            ]),
            vec![Polygon::new(vec![
                Point2::from_mm(6.0, 6.0).unwrap(),
                Point2::from_mm(6.0, 14.0).unwrap(),
                Point2::from_mm(14.0, 14.0).unwrap(),
                Point2::from_mm(14.0, 6.0).unwrap(),
            ])],
        )];
        let holed_paths = generate_gyroid_infill(&holed, 1.0, 0.25, 0.45, 0.20, 120.0).unwrap();
        assert!(!holed_paths.is_empty());
        for p in &holed_paths {
            for w in p.points.windows(2) {
                let mid = Point2::new((w[0].x + w[1].x) / 2, (w[0].y + w[1].y) / 2);
                assert!(
                    (mid.x - hole_center.x).abs() > 2_000_000
                        || (mid.y - hole_center.y).abs() > 2_000_000,
                    "gyroid segment crossed central hole at {:?}",
                    mid.to_mm()
                );
            }
        }
    }

    #[test]
    fn kinematic_time_estimator_matches_analytical_trapezoid_and_corner_physics() {
        // Triangular move: d = 4 < v^2/a = 100^2 / 1000 = 10 -> 2*sqrt(4/1000)
        let tri_t = estimate_trapezoid_move_time_s(4.0, 100.0, 1000.0);
        assert!((tri_t - 2.0 * (4.0_f64 / 1000.0).sqrt()).abs() < 1e-9);

        // Trapezoidal move: d = 50 >= 10 -> 50/100 + 100/1000 = 0.6s
        let trap_t = estimate_trapezoid_move_time_s(50.0, 100.0, 1000.0);
        assert!((trap_t - 0.6).abs() < 1e-9);

        let straight = estimate_polyline_kinematic_time_s(
            &[(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)],
            &[100.0, 100.0],
            2000.0,
            0.05,
        );
        let corner = estimate_polyline_kinematic_time_s(
            &[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)],
            &[100.0, 100.0],
            2000.0,
            0.05,
        );
        assert!(
            corner > straight,
            "90 deg corner ({corner}) must take longer than straight ({straight})"
        );

        let corner_slow_accel = estimate_polyline_kinematic_time_s(
            &[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)],
            &[100.0, 100.0],
            500.0,
            0.05,
        );
        assert!(corner_slow_accel > corner);
    }

    #[test]
    fn mask_clip_index_matches_hole_queries_and_segment_splits() {
        let outer = Polygon::new(vec![
            Point2::from_mm(0.0, 0.0).unwrap(),
            Point2::from_mm(20.0, 0.0).unwrap(),
            Point2::from_mm(20.0, 20.0).unwrap(),
            Point2::from_mm(0.0, 20.0).unwrap(),
        ]);
        let hole = Polygon::new(vec![
            Point2::from_mm(6.0, 6.0).unwrap(),
            Point2::from_mm(6.0, 14.0).unwrap(),
            Point2::from_mm(14.0, 14.0).unwrap(),
            Point2::from_mm(14.0, 6.0).unwrap(),
        ]);
        let region = vec![ExPolygon::new(outer, vec![hole])];
        let mask = MaskClipIndex::from_regions(&region);
        assert!(mask.contains_point(Point2::from_mm(3.0, 3.0).unwrap()));
        assert!(!mask.contains_point(Point2::from_mm(10.0, 10.0).unwrap()));
        assert!(mask.contains_point(Point2::from_mm(0.0, 10.0).unwrap()));

        let split = mask.split_segment(
            Point2::from_mm(-2.0, 10.0).unwrap(),
            Point2::from_mm(22.0, 10.0).unwrap(),
        );
        // Should split into: [-2..0 out], [0..6 in], [6..14 out (hole)], [14..20 in], [20..22 out].
        assert_eq!(split.len(), 5);
        assert!(!split[0].2);
        assert!(split[1].2);
        assert!(!split[2].2);
        assert!(split[3].2);
        assert!(!split[4].2);
    }

    #[test]
    fn negative_part_modifier_cuts_void_through_sliced_cube() {
        let cube = make_box_mesh(20.0, 20.0, 10.0);
        let cutter = make_box_mesh(6.0, 6.0, 12.0);
        let prepared_cube = prepare_for_plate(&cube, 250.0, 250.0).unwrap();
        let mut prepared_cutter = prepare_for_plate(&cutter, 250.0, 250.0).unwrap();
        prepared_cutter.translate(0.0, 0.0, -1.0).unwrap();

        let mods = vec![ModifierVolume {
            id: 1,
            name: "Center Hole".to_owned(),
            role: layercraft_config::ModifierRole::NegativePart,
            mesh: prepared_cutter,
            overrides: ModifierOverrides::default(),
        }];
        let cfg = PrintConfig::default();
        let plate = slice_prepared_mesh_with_modifiers(&prepared_cube, &cfg, &mods).unwrap();
        assert!(!plate.layers.is_empty());
        let l5 = &plate.layers[5];
        assert!(
            !l5.slice_regions[0].holes.is_empty(),
            "expected hole cut out of cube"
        );
    }

    #[test]
    fn classic_gap_fill_fills_narrow_rib_channel() {
        // With outer_w = 0.42, inner_w = 0.45, wall_loops = 2:
        // Total 1.12 mm rib fits ring 0 (0.84 mm across both sides) cleanly, leaving ~0.28 mm center gap.
        let rib = make_box_mesh(1.12, 20.0, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 2;
        cfg.process.wall_generator = WallGenerator::Classic;
        cfg.process.gap_fill_enabled = true;
        cfg.process.gap_fill_speed_mm_s = Some(48.0);
        cfg.process.gap_fill_min_width_mm = 0.12;
        cfg.filament.slow_down_layer_time_s = 0.0;

        let plate = slice_single_mesh(&rib, &cfg).unwrap();
        let gap_paths: Vec<_> = plate.layers[2]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::GapFill)
            .collect();
        assert!(
            !gap_paths.is_empty(),
            "expected classic GapFill paths in 1.12 mm rib"
        );
        assert!((gap_paths[0].speed_mm_s - 48.0).abs() < 1e-6);
    }

    #[test]
    fn classic_gap_fill_connects_tapered_wedge_tip_to_outer_wall() {
        let wedge = make_tapered_wedge_mesh(36.0, 4.0, 0.25, 8.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Classic;
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_width_mm = 0.45;
        cfg.process.inner_wall_width_mm = 0.45;
        cfg.process.gap_fill_enabled = true;

        let plate = slice_single_mesh(&wedge, &cfg).unwrap();
        assert_eq!(plate.layers.len(), 40);
        for layer in &plate.layers {
            let outer_max_x = layer
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::OuterWall)
                .flat_map(|p| p.points.iter())
                .map(|pt| pt.to_mm().0)
                .fold(f64::NEG_INFINITY, f64::max);
            assert!(
                outer_max_x.is_finite(),
                "missing OuterWall on layer {} (z={:.2})",
                layer.index,
                layer.z_top_mm
            );

            let gap_paths: Vec<_> = layer
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::GapFill)
                .collect();
            let tip_gap = gap_paths
                .iter()
                .copied()
                .find(|p| {
                    p.points
                        .iter()
                        .map(|pt| pt.to_mm().0)
                        .fold(f64::NEG_INFINITY, f64::max)
                        > outer_max_x + 0.5
                })
                .unwrap_or_else(|| {
                    panic!(
                        "expected GapFill tip path extending tapered wedge on layer {} (z={:.2})",
                        layer.index, layer.z_top_mm
                    )
                });
            let tip_min_x = tip_gap
                .points
                .iter()
                .map(|pt| pt.to_mm().0)
                .fold(f64::INFINITY, f64::min);
            let gap = tip_min_x - outer_max_x;
            assert!(
                gap <= 0.20,
                "Classic GapFill tip detached from OuterWall on layer {} (z={:.2}): {gap:.3} mm > 0.20 mm (outer_max_x={outer_max_x:.3}, tip_min_x={tip_min_x:.3})",
                layer.index,
                layer.z_top_mm
            );

            for gp in &gap_paths {
                for pt in &gp.points {
                    assert!(
                        layer.slice_regions.iter().any(|r| r.contains_point(*pt)),
                        "GapFill endpoint {:?} poked outside model slice region on layer {}",
                        pt.to_mm(),
                        layer.index
                    );
                }
            }
        }
    }

    #[test]
    fn classic_gap_fill_does_not_overlap_infill_in_tapered_wedge() {
        let wedge = make_tapered_wedge_mesh(36.0, 4.0, 0.25, 8.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_generator = WallGenerator::Classic;
        cfg.process.wall_loops = 2;
        cfg.process.outer_wall_width_mm = 0.45;
        cfg.process.inner_wall_width_mm = 0.45;
        cfg.process.solid_infill_width_mm = 0.42;
        cfg.process.gap_fill_enabled = true;

        let plate = slice_single_mesh(&wedge, &cfg).unwrap();
        assert_eq!(plate.layers.len(), 40);

        let check_layer = |layer: &SlicedLayer, role: ExtrusionRole| {
            let infill_paths: Vec<_> = layer.paths.iter().filter(|p| p.role == role).collect();
            let gap_paths: Vec<_> = layer
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::GapFill)
                .collect();
            assert!(
                !infill_paths.is_empty(),
                "expected {role:?} paths on layer {}",
                layer.index
            );
            assert!(
                !gap_paths.is_empty(),
                "expected GapFill paths on layer {}",
                layer.index
            );
            let infill_max_x = infill_paths
                .iter()
                .flat_map(|p| p.points.iter())
                .map(|pt| pt.to_mm().0)
                .fold(f64::NEG_INFINITY, f64::max);
            let gap_min_x = gap_paths
                .iter()
                .flat_map(|p| p.points.iter())
                .map(|pt| pt.to_mm().0)
                .fold(f64::INFINITY, f64::min);
            assert!(
                infill_max_x <= gap_min_x + 0.15,
                "layer {} {:?} max_x ({infill_max_x:.3}) overlapped GapFill min_x ({gap_min_x:.3})",
                layer.index,
                role
            );

            for gp in &gap_paths {
                let mut check_pts: Vec<(f64, f64)> = gp.points.iter().map(|p| p.to_mm()).collect();
                for w in gp.points.windows(2) {
                    if let (Some(&a), Some(&b)) = (w.first(), w.get(1)) {
                        let (ax, ay) = a.to_mm();
                        let (bx, by) = b.to_mm();
                        check_pts.push((0.5 * (ax + bx), 0.5 * (ay + by)));
                    }
                }
                for ip in &infill_paths {
                    for w in ip.points.windows(2) {
                        if let (Some(&a), Some(&b)) = (w.first(), w.get(1)) {
                            let (ax, ay) = a.to_mm();
                            let (bx, by) = b.to_mm();
                            let min_x = ax.min(bx) + 0.05;
                            let max_x = ax.max(bx) - 0.05;
                            let min_y = ay.min(by) + 0.05;
                            let max_y = ay.max(by) - 0.05;
                            if max_x <= min_x || max_y <= min_y {
                                continue;
                            }
                            for &(gx, gy) in &check_pts {
                                assert!(
                                    !(gx >= min_x && gx <= max_x && gy >= min_y && gy <= max_y),
                                    "layer {} GapFill point ({gx:.3},{gy:.3}) overlapped {:?} segment bbox [{min_x:.3}..{max_x:.3}]x[{min_y:.3}..{max_y:.3}]",
                                    layer.index,
                                    role
                                );
                            }
                        }
                    }
                }
            }
        };

        check_layer(&plate.layers[0], ExtrusionRole::BottomSurface);
        let sparse_mid = plate.layers[5..35]
            .iter()
            .find(|l| {
                l.paths
                    .iter()
                    .any(|p| p.role == ExtrusionRole::SparseInfill)
            })
            .expect("expected mid SparseInfill layer");
        check_layer(sparse_mid, ExtrusionRole::SparseInfill);
        check_layer(&plate.layers[39], ExtrusionRole::TopSurface);
    }

    #[test]
    fn progressive_overhang_speeds_slow_steeper_bands() {
        // Stepped block widens cleanly by progressive overhang steps:
        // step1 (+0.14 mm flare -> 2/4 = 40 mm/s), step2 (+0.31 mm flare from step1 -> 3/4 = 25 mm/s).
        let base = make_box_mesh(10.0, 10.0, 2.0);
        let step1 = make_box_mesh(10.28, 10.0, 2.0);
        let step2 = make_box_mesh(10.90, 10.0, 2.0);
        let p_base = prepare_for_plate(&base, 250.0, 250.0).unwrap();
        let mut p_step1 = prepare_for_plate(&step1, 250.0, 250.0).unwrap();
        let mut p_step2 = prepare_for_plate(&step2, 250.0, 250.0).unwrap();
        p_step1.translate(0.0, 0.0, 2.0).unwrap();
        p_step2.translate(0.0, 0.0, 4.0).unwrap();
        let mut tris = Vec::new();
        tris.extend(p_base.triangles.iter().copied());
        tris.extend(p_step1.triangles.iter().copied());
        tris.extend(p_step2.triangles.iter().copied());
        let combined = TriangleMesh::new(tris).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.process.outer_wall_speed_mm_s = 100.0;
        cfg.process.overhang_1_4_speed_mm_s = Some(60.0);
        cfg.process.overhang_2_4_speed_mm_s = Some(40.0);
        cfg.process.overhang_speed_mm_s = 25.0;
        cfg.process.overhang_4_4_speed_mm_s = Some(14.0);
        cfg.filament.slow_down_layer_time_s = 0.0;

        let plate = slice_prepared_mesh(&combined, &cfg).unwrap();
        // Layer at z = 2.2 (index 10): 0.14 mm flare (~33% unsupported -> 2/4 = 40 mm/s).
        let l10_speeds: Vec<f64> = plate.layers[10]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::OverhangWall)
            .map(|p| p.speed_mm_s)
            .collect();
        assert!(
            l10_speeds.iter().any(|&s| (s - 40.0).abs() < 1e-6),
            "expected ~40 mm/s 2/4 overhang band: {l10_speeds:?}"
        );
        // Layer at z = 4.2 (index 20): extra 0.31 mm flare (>50%..75% -> 3/4 = 25 mm/s).
        let l20_min = plate.layers[20]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::OverhangWall)
            .map(|p| p.speed_mm_s)
            .fold(f64::INFINITY, f64::min);
        assert!(
            l20_min <= 25.0 + 1e-6,
            "expected <=25 mm/s on deeper flare, got {l20_min}"
        );
    }

    #[test]
    fn slice_plate_objects_preserves_ids_overrides_and_sequential_clearance() {
        let mesh = make_box_mesh(16.0, 16.0, 6.0);
        let mut p1 = prepare_for_plate(&mesh, 250.0, 250.0).unwrap();
        let mut p2 = prepare_for_plate(&mesh, 250.0, 250.0).unwrap();
        p1.translate(-50.0, 0.0, 0.0).unwrap();
        p2.translate(50.0, 0.0, 0.0).unwrap();

        let ov1 = ModifierOverrides {
            wall_loops: Some(1),
            ..ModifierOverrides::default()
        };
        let ov2 = ModifierOverrides {
            wall_loops: Some(4),
            ..ModifierOverrides::default()
        };
        let objs = [
            PlateSliceObject {
                id: 10,
                name: "Left Part",
                prepared_mesh: &p1,
                overrides: &ov1,
            },
            PlateSliceObject {
                id: 20,
                name: "Right Part",
                prepared_mesh: &p2,
                overrides: &ov2,
            },
        ];

        let mut cfg = PrintConfig::default();
        cfg.process.skirt_loops = 1;
        let by_layer = slice_plate_objects(&objs, &cfg, &[]).unwrap();
        assert_eq!(by_layer.objects.len(), 2);
        assert_eq!(by_layer.print_sequence, PrintSequence::ByLayer);
        let obj1_walls = by_layer.layers[1]
            .paths
            .iter()
            .filter(|p| {
                p.object_id == Some(10)
                    && matches!(p.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall)
            })
            .count();
        let obj2_walls = by_layer.layers[1]
            .paths
            .iter()
            .filter(|p| {
                p.object_id == Some(20)
                    && matches!(p.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall)
            })
            .count();
        assert_eq!(obj1_walls, 1);
        assert_eq!(obj2_walls, 4);

        // Sequential ByObject succeeds when spaced >= 35 mm and height <= 25 mm.
        cfg.process.print_sequence = PrintSequence::ByObject;
        let by_obj = slice_plate_objects(&objs, &cfg, &[]).unwrap();
        assert_eq!(by_obj.print_sequence, PrintSequence::ByObject);
        assert_eq!(by_obj.layers.len(), 60);
        assert!(by_obj.layers[..30].iter().all(|l| l.object_id == Some(10)));
        assert!(by_obj.layers[30..].iter().all(|l| l.object_id == Some(20)));

        // Exceeding clearance height on first object fails cleanly.
        cfg.process.extruder_clearance_height_mm = 4.0;
        assert!(matches!(
            slice_plate_objects(&objs, &cfg, &[]),
            Err(SliceError::SequentialHeightViolation { .. })
        ));
        cfg.process.extruder_clearance_height_mm = 25.0;

        // Placing objects too close in XY fails clearance check.
        let mut p2_close = prepare_for_plate(&mesh, 250.0, 250.0).unwrap();
        p2_close.translate(-25.0, 0.0, 0.0).unwrap();
        let objs_close = [
            objs[0],
            PlateSliceObject {
                id: 20,
                name: "Close Part",
                prepared_mesh: &p2_close,
                overrides: &ov2,
            },
        ];
        assert!(matches!(
            slice_plate_objects(&objs_close, &cfg, &[]),
            Err(SliceError::SequentialClearanceViolation { .. })
        ));
    }

    #[test]
    fn slice_progress_reports_layers_and_respects_cancellation() {
        let mesh = make_box_mesh(16.0, 16.0, 4.0);
        let prepared = prepare_for_plate(&mesh, 250.0, 250.0).unwrap();
        let cfg = PrintConfig::default();

        let progress = SliceProgress::new();
        let plate =
            slice_prepared_mesh_with_progress(&prepared, &cfg, &[], Some(&progress)).unwrap();
        let (done, total) = progress.snapshot();
        assert!(done > 0);
        assert_eq!(done, plate.layers.len());
        assert_eq!(total, plate.layers.len());

        let cancelled = SliceProgress::new();
        cancelled.cancel();
        assert!(matches!(
            slice_prepared_mesh_with_progress(&prepared, &cfg, &[], Some(&cancelled)),
            Err(SliceError::Cancelled)
        ));

        let ov = ModifierOverrides::default();
        let obj = PlateSliceObject {
            id: 1,
            name: "Part",
            prepared_mesh: &prepared,
            overrides: &ov,
        };
        assert!(matches!(
            slice_plate_objects_with_progress(&[obj], &cfg, &[], Some(&cancelled)),
            Err(SliceError::Cancelled)
        ));
    }

    #[test]
    fn slice_progress_callback_receives_layer_updates() {
        let mesh = make_box_mesh(12.0, 12.0, 3.0);
        let prepared = prepare_for_plate(&mesh, 250.0, 250.0).unwrap();
        let cfg = PrintConfig::default();

        let recorded = std::sync::Arc::new(std::sync::Mutex::new(Vec::<(usize, usize)>::new()));
        let rec_cb = std::sync::Arc::clone(&recorded);
        let progress = SliceProgress::with_callback(move |done, total| {
            if let Ok(mut guard) = rec_cb.lock() {
                guard.push((done, total));
            }
        });
        let plate =
            slice_prepared_mesh_with_progress(&prepared, &cfg, &[], Some(&progress)).unwrap();
        let log = recorded.lock().unwrap();
        assert!(!log.is_empty());
        assert!(log.iter().any(|&(d, t)| d == 0 && t == plate.layers.len()));
        assert_eq!(
            log.last().copied(),
            Some((plate.layers.len(), plate.layers.len()))
        );
    }

    #[test]
    fn split_overhang_wall_anchors_on_supported_segment_and_merges_wraparound() {
        let mut cfg = PrintConfig::default();
        cfg.process.outer_wall_width_mm = 0.45;
        cfg.process.overhang_threshold_deg = 45.0;
        cfg.process.overhang_speed_mm_s = 25.0;
        cfg.process.overhang_1_4_speed_mm_s = Some(60.0);
        cfg.process.overhang_2_4_speed_mm_s = Some(40.0);
        cfg.process.overhang_4_4_speed_mm_s = Some(18.0);

        // Previous layer ends at X = 10.0 (Y in [0, 10]); an outer wall perimeter centerline
        // sits 0.5 * width (0.225 mm) inside supported edges [0.225..9.775], while the
        // overhanging +X edge extends to X = 11.2 and starts at vertex (11.2, 5.0).
        let below = vec![ExPolygon {
            outer: Polygon::new(vec![
                Point2::from_mm(0.0, 0.0).unwrap(),
                Point2::from_mm(10.0, 0.0).unwrap(),
                Point2::from_mm(10.0, 10.0).unwrap(),
                Point2::from_mm(0.0, 10.0).unwrap(),
            ]),
            holes: Vec::new(),
        }];
        let walls = vec![ExtrusionPath {
            role: ExtrusionRole::OuterWall,
            width_mm: 0.45,
            point_widths_mm: Vec::new(),
            height_mm: 0.20,
            speed_mm_s: 120.0,
            flow_ratio: 1.0,
            points: vec![
                Point2::from_mm(11.2, 5.0).unwrap(),
                Point2::from_mm(11.2, 9.775).unwrap(),
                Point2::from_mm(0.225, 9.775).unwrap(),
                Point2::from_mm(0.225, 0.225).unwrap(),
                Point2::from_mm(11.2, 0.225).unwrap(),
            ],
            closed: true,
            object_id: None,
            fan_percent: None,
            point_z_mm: Vec::new(),
            point_heights_mm: Vec::new(),
            z_top_mm_override: None,
        }];

        let split = split_overhang_wall_paths(&walls, &below, 0.20, &cfg).unwrap();
        assert!(split.len() >= 2, "expected supported + overhang segments");
        assert_eq!(
            split.first().unwrap().role,
            ExtrusionRole::OuterWall,
            "expected split wall chain to start on supported OuterWall, got {:?}",
            split.iter().map(|p| p.role).collect::<Vec<_>>()
        );
        assert!(
            split.iter().any(|p| p.role == ExtrusionRole::OverhangWall),
            "expected OverhangWall segment on overhanging +X edge"
        );
        for pair in split.windows(2) {
            let a_end = pair[0].points.last().unwrap();
            let b_start = pair[1].points.first().unwrap();
            assert!(
                a_end.distance_mm(*b_start) <= 1e-3,
                "expected contiguous head-to-tail chaining between {:?} and {:?}",
                pair[0].role,
                pair[1].role
            );
            assert!(
                !(pair[0].role == pair[1].role
                    && (pair[0].speed_mm_s - pair[1].speed_mm_s).abs() <= 1e-6
                    && (pair[0].flow_ratio - pair[1].flow_ratio).abs() <= 1e-6),
                "unexpected unmerged identical adjacent split segments"
            );
        }
        let first = split.first().unwrap();
        let last = split.last().unwrap();
        assert!(
            !(first.role == last.role
                && (first.speed_mm_s - last.speed_mm_s).abs() <= 1e-6
                && (first.flow_ratio - last.flow_ratio).abs() <= 1e-6),
            "unexpected unmerged wrap-around identical segments across seam"
        );
    }

    #[test]
    fn brim_object_gap_shifts_outer_brim_cleanly() {
        let mesh = make_box_mesh(20.0, 20.0, 2.0);
        let mut cfg0 = PrintConfig::default();
        cfg0.process.brim_type = BrimType::OuterOnly;
        cfg0.process.brim_width_mm = 3.0;
        cfg0.process.brim_object_gap_mm = 0.0;

        let mut cfg_gap = cfg0.clone();
        cfg_gap.process.brim_object_gap_mm = 0.4;

        let p0 = slice_single_mesh(&mesh, &cfg0).unwrap();
        let pg = slice_single_mesh(&mesh, &cfg_gap).unwrap();

        let innermost_left_x = |plate: &SlicedPlate| -> f64 {
            plate.layers[0]
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::Brim)
                .filter_map(|p| p.points.iter().map(|pt| pt.to_mm().0).reduce(f64::min))
                .reduce(f64::max)
                .expect("brim loops")
        };

        let x0 = innermost_left_x(&p0);
        let xg = innermost_left_x(&pg);
        // Cube left edge sits at x = 115.0; increasing brim_object_gap by 0.4 mm pushes
        // innermost brim loop left by 0.4 mm.
        assert!((115.0 - x0 - 0.5 * cfg0.process.outer_wall_width_mm).abs() < 0.03);
        assert!(((x0 - xg) - 0.4).abs() < 0.03, "x0={x0:.3} xg={xg:.3}");
    }

    #[test]
    fn inner_brim_and_outer_and_inner_on_hollow_tube() {
        let tube =
            layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::HollowTube).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.brim_width_mm = 3.0;
        cfg.process.brim_object_gap_mm = 0.1;

        cfg.process.brim_type = BrimType::InnerOnly;
        let inner_plate = slice_single_mesh(&tube, &cfg).unwrap();
        let inner_brims: Vec<_> = inner_plate.layers[0]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::Brim)
            .collect();
        assert!(
            !inner_brims.is_empty(),
            "expected inner brim loops inside hole"
        );
        let cx = 0.5 * cfg.machine.bed_width_mm;
        let cy = 0.5 * cfg.machine.bed_depth_mm;
        for bp in &inner_brims {
            for pt in &bp.points {
                let (x, y) = pt.to_mm();
                let r = (x - cx).hypot(y - cy);
                assert!(r < 8.0, "inner-only brim escaped hole at r={r:.3}");
            }
        }

        cfg.process.brim_type = BrimType::OuterAndInner;
        let both_plate = slice_single_mesh(&tube, &cfg).unwrap();
        let mut saw_inner = false;
        let mut saw_outer = false;
        for bp in both_plate.layers[0]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::Brim)
        {
            for pt in &bp.points {
                let (x, y) = pt.to_mm();
                let r = (x - cx).hypot(y - cy);
                if r < 8.0 {
                    saw_inner = true;
                } else if r > 15.0 {
                    saw_outer = true;
                }
            }
        }
        assert!(
            saw_inner && saw_outer,
            "expected both inner & outer brim loops"
        );

        // Solid cube has no holes -> InnerOnly produces zero brim paths.
        cfg.process.brim_type = BrimType::InnerOnly;
        let solid_plate = slice_single_mesh(&make_box_mesh(20.0, 20.0, 2.0), &cfg).unwrap();
        assert!(
            !solid_plate.layers[0]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Brim)
        );
    }

    #[test]
    fn mouse_ears_anchor_sharp_corners_only_and_respect_gap() {
        let cube = make_box_mesh(20.0, 20.0, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.brim_type = BrimType::MouseEars;
        cfg.process.brim_width_mm = 0.0;
        cfg.process.brim_ear_diameter_mm = 8.0;
        cfg.process.brim_ear_max_angle_deg = 125.0;
        cfg.process.brim_object_gap_mm = 0.2;

        let plate = slice_single_mesh(&cube, &cfg).unwrap();
        let ear_paths: Vec<_> = plate.layers[0]
            .paths
            .iter()
            .filter(|p| p.role == ExtrusionRole::Brim)
            .collect();
        assert!(
            !ear_paths.is_empty(),
            "expected mouse ears on 90° cube corners"
        );

        let corners = [
            (115.0, 115.0),
            (135.0, 115.0),
            (135.0, 135.0),
            (115.0, 135.0),
        ];
        for (kx, ky) in corners {
            let near_corner = ear_paths.iter().any(|p| {
                p.points
                    .iter()
                    .any(|pt| (pt.to_mm().0 - kx).hypot(pt.to_mm().1 - ky) < 1.5)
            });
            assert!(near_corner, "missing mouse ear near corner ({kx}, {ky})");
        }
        for p in &ear_paths {
            for pt in &p.points {
                let (x, y) = pt.to_mm();
                let inside_part_plus_gap = (115.0 - 0.18..=135.0 + 0.18).contains(&x)
                    && (115.0 - 0.18..=135.0 + 0.18).contains(&y);
                assert!(
                    !inside_part_plus_gap,
                    "mouse ear point ({x:.3}, {y:.3}) violated part+gap clearance"
                );
                // Center edge midpoint at (125, 115) should remain free of ears (r=4 leaves [119..131]).
                assert!(
                    (x - 125.0).hypot(y - 115.0) > 4.0,
                    "unexpected mouse ear at edge midpoint ({x:.3}, {y:.3})"
                );
            }
        }

        // Smooth 48-gon cylinder (~172.5° corners) triggers zero sharp-corner mouse ears.
        let cyl =
            layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::Cylinder).unwrap();
        let cyl_plate = slice_single_mesh(&cyl, &cfg).unwrap();
        assert!(
            !cyl_plate.layers[0]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Brim)
        );
    }

    #[test]
    fn multi_layer_skirt_and_draft_shield_modes() {
        // Stepped overhang mesh: bottom [0,20]^2 z=0..2, upper overhang [0,30]x[0,20] z=2..4.
        let mut tris = Vec::new();
        let mut add_box = |ox: f64, oy: f64, oz: f64, w: f64, d: f64, h: f64| {
            let m = make_box_mesh(w, d, h);
            for t in m.triangles {
                tris.push(Triangle::new(
                    Point3::new(t.a.x + ox, t.a.y + oy, t.a.z + oz),
                    Point3::new(t.b.x + ox, t.b.y + oy, t.b.z + oz),
                    Point3::new(t.c.x + ox, t.c.y + oy, t.c.z + oz),
                ));
            }
        };
        add_box(0.0, 0.0, 0.0, 20.0, 20.0, 2.0);
        add_box(0.0, 0.0, 2.0, 30.0, 20.0, 2.0);
        let mesh = TriangleMesh::new(tris).unwrap();

        let mut cfg = PrintConfig::default();
        cfg.process.skirt_loops = 2;
        cfg.process.skirt_distance_mm = 3.0;
        cfg.process.skirt_height_layers = 4;
        cfg.process.draft_shield = DraftShieldMode::Disabled;
        let multi_skirt = slice_single_mesh(&mesh, &cfg).unwrap();
        assert_eq!(multi_skirt.layers.len(), 20);
        for (i, layer) in multi_skirt.layers.iter().enumerate() {
            let skirts: Vec<_> = layer
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::Skirt)
                .collect();
            if i < 4 {
                assert_eq!(skirts.len(), 2, "layer {i} should have 2 skirt loops");
                let expected_spd = if i == 0 {
                    cfg.process.first_layer_speed_mm_s
                } else {
                    cfg.process.outer_wall_speed_mm_s
                };
                for sp in skirts {
                    assert!(sp.speed_mm_s <= expected_spd + 1e-6);
                }
            } else {
                assert!(skirts.is_empty(), "layer {i} should have no skirt");
            }
        }

        cfg.process.skirt_loops = 0;
        cfg.process.skirt_height_layers = 1;
        cfg.process.draft_shield = DraftShieldMode::Limited;
        let limited = slice_single_mesh(&mesh, &cfg).unwrap();
        for (i, layer) in limited.layers.iter().enumerate() {
            let has_skirt = layer.paths.iter().any(|p| p.role == ExtrusionRole::Skirt);
            assert_eq!(
                has_skirt,
                i < 10,
                "Limited draft shield mismatch on layer {i}"
            );
        }

        cfg.process.draft_shield = DraftShieldMode::Enabled;
        let full = slice_single_mesh(&mesh, &cfg).unwrap();
        let ref_skirt = full.layers[0]
            .paths
            .iter()
            .find(|p| p.role == ExtrusionRole::Skirt)
            .expect("draft shield loop on layer 0");
        let overhang_max_x = full
            .layers
            .iter()
            .flat_map(|l| l.slice_regions.iter())
            .filter_map(ExPolygon::aabb)
            .map(|b| b.max.to_mm().0)
            .reduce(f64::max)
            .unwrap();
        let shield_max_x = ref_skirt
            .points
            .iter()
            .map(|p| p.to_mm().0)
            .reduce(f64::max)
            .unwrap();
        assert!(
            shield_max_x >= overhang_max_x + cfg.process.skirt_distance_mm - 0.1,
            "draft shield max_x={shield_max_x:.2} must clear overhanging part max_x={overhang_max_x:.2}"
        );
        for (i, layer) in full.layers.iter().enumerate() {
            let skirts: Vec<_> = layer
                .paths
                .iter()
                .filter(|p| p.role == ExtrusionRole::Skirt)
                .collect();
            assert_eq!(skirts.len(), 1, "layer {i} missing full draft shield");
            assert_eq!(skirts[0].points, ref_skirt.points);
        }
    }

    #[test]
    fn raft_shifts_part_z_preserves_contact_gap_and_passes_dfm() {
        let tower = make_box_mesh(4.0, 4.0, 20.0);
        let mut cfg = PrintConfig::default();
        cfg.process.raft_layers = 2;
        cfg.process.raft_expansion_mm = 3.0;
        cfg.process.raft_contact_z_distance_mm = 0.2;
        cfg.process.raft_first_layer_density = 0.75;
        cfg.filament.disable_fan_first_layers = 1;

        let prepared =
            prepare_for_plate(&tower, cfg.machine.bed_width_mm, cfg.machine.bed_depth_mm).unwrap();
        let plate = slice_prepared_mesh(&prepared, &cfg).unwrap();
        assert_eq!(plate.layers.len(), 102);

        assert!((plate.layers[0].z_top_mm - 0.2).abs() < 1e-6);
        assert!((plate.layers[1].z_top_mm - 0.4).abs() < 1e-6);
        assert!((plate.layers[2].z_top_mm - 0.8).abs() < 1e-6);
        assert!((plate.layers[3].z_top_mm - 1.0).abs() < 1e-6);

        assert!(
            plate.layers[0]
                .paths
                .iter()
                .all(|p| p.role == ExtrusionRole::Raft)
        );
        assert!(
            plate.layers[1]
                .paths
                .iter()
                .all(|p| p.role == ExtrusionRole::Raft)
        );
        assert!(!plate.layers[0].paths.is_empty());
        assert!(!plate.layers[1].paths.is_empty());
        assert!(
            !plate.layers[2]
                .paths
                .iter()
                .any(|p| matches!(p.role, ExtrusionRole::Raft | ExtrusionRole::Brim))
        );
        assert!(
            plate.layers[2].fan_percent > 0,
            "first part layer above raft should enable cooling fan"
        );

        let min_raft_x = plate.layers[0]
            .paths
            .iter()
            .flat_map(|p| p.points.iter())
            .map(|pt| pt.to_mm().0)
            .reduce(f64::min)
            .unwrap();
        // Tower centered on 250mm bed spans [123, 127]; 3 mm expansion reaches ~120.
        assert!(min_raft_x <= 120.8, "min_raft_x={min_raft_x:.2}");

        let report = analyze_printability(&prepared, Some(&plate), &cfg);
        assert!(
            report.floating_islands.is_empty(),
            "raft must support first part layer cleanly: {:?}",
            report.floating_islands
        );
        assert!(report.thin_wall_dropped_layers.is_empty());
        assert!(
            !report
                .issues
                .iter()
                .any(|i| i.category == IssueCategory::BedAdhesion),
            "raft should satisfy bed adhesion DFM check: {:?}",
            report.issues
        );
    }

    #[test]
    fn raft_and_draft_shield_on_multi_object_plate() {
        let mut m1 = make_box_mesh(10.0, 10.0, 10.0);
        m1.translate(80.0, 120.0, 0.0).unwrap();
        let mut m2 = make_box_mesh(10.0, 10.0, 10.0);
        m2.translate(160.0, 120.0, 0.0).unwrap();

        let ov = ModifierOverrides::default();
        let objs = [
            PlateSliceObject {
                id: 1,
                name: "Left",
                prepared_mesh: &m1,
                overrides: &ov,
            },
            PlateSliceObject {
                id: 2,
                name: "Right",
                prepared_mesh: &m2,
                overrides: &ov,
            },
        ];

        let mut cfg = PrintConfig::default();
        cfg.process.raft_layers = 2;
        cfg.process.raft_expansion_mm = 2.0;
        cfg.process.draft_shield = DraftShieldMode::Enabled;

        let plate = slice_plate_objects(&objs, &cfg, &[]).unwrap();
        assert_eq!(plate.layers.len(), 52);
        assert!(
            plate.layers[0]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Raft && p.object_id.is_none())
        );
        assert!(
            plate.layers[0]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Skirt && p.object_id.is_none())
        );
        assert!(
            plate.layers[2]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::Skirt && p.object_id.is_none())
        );
        assert!(
            plate.layers[2]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::OuterWall && p.object_id == Some(1))
        );
        assert!(
            plate.layers[2]
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::OuterWall && p.object_id == Some(2))
        );

        // Sequential height clearance must include raft thickness + air gap.
        let mut seq_a = make_box_mesh(10.0, 10.0, 25.0);
        seq_a.translate(30.0, 120.0, 0.0).unwrap();
        let mut seq_b = make_box_mesh(10.0, 10.0, 25.0);
        seq_b.translate(180.0, 120.0, 0.0).unwrap();
        let seq_objs = [
            PlateSliceObject {
                id: 1,
                name: "Tall",
                prepared_mesh: &seq_a,
                overrides: &ov,
            },
            PlateSliceObject {
                id: 2,
                name: "Short",
                prepared_mesh: &seq_b,
                overrides: &ov,
            },
        ];
        let mut seq_cfg = PrintConfig::default();
        seq_cfg.process.print_sequence = PrintSequence::ByObject;
        seq_cfg.process.extruder_clearance_height_mm = 25.0;
        seq_cfg.process.raft_layers = 0;
        assert!(slice_plate_objects(&seq_objs, &seq_cfg, &[]).is_ok());
        seq_cfg.process.raft_layers = 2;
        assert!(matches!(
            slice_plate_objects(&seq_objs, &seq_cfg, &[]),
            Err(SliceError::SequentialHeightViolation { .. })
        ));
    }

    #[test]
    fn full_density_infill_uses_solid_stadium_spacing_even_with_gyroid() {
        let cube = make_box_mesh(20.0, 20.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 2;
        cfg.process.bottom_shell_layers = 1;
        cfg.process.top_shell_layers = 1;
        cfg.process.sparse_infill_density = 1.0;
        cfg.process.sparse_infill_pattern = InfillPattern::Gyroid;
        cfg.process.monotonic_solid_infill = true;

        let plate = slice_single_mesh(&cube, &cfg).unwrap();
        let mid_layer = &plate.layers[10];
        assert!(
            !mid_layer
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::SparseInfill),
            "100% infill should emit InternalSolidInfill instead of sparse gyroid"
        );
        assert!(
            mid_layer
                .paths
                .iter()
                .any(|p| p.role == ExtrusionRole::InternalSolidInfill)
        );

        let layer_vol: f64 = mid_layer
            .paths
            .iter()
            .map(|p| {
                let n = p.points.len();
                let segs = if p.closed { n } else { n.saturating_sub(1) };
                (0..segs)
                    .map(|i| {
                        let pa = p.points[i];
                        let pb = p.points[(i + 1) % n];
                        bead_area_mm2(p.segment_width_mm(i), p.height_mm) * pa.distance_mm(pb)
                    })
                    .sum::<f64>()
            })
            .sum();
        // Analytic layer volume for 20 x 20 x 0.2 mm solid slice = 80.0 mm^3.
        assert!(
            (layer_vol - 80.0).abs() <= 4.0,
            "expected ~80.0 mm^3 solid layer volume at 100% infill, got {layer_vol:.2}"
        );
    }

    #[test]
    fn sacrificial_one_layer_bridge_over_cavity_below_smaller_hole_stays_continuous() {
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let outer = rect(100.0, 100.0, 120.0, 120.0);
        let lower_cavity = rect(105.0, 105.0, 115.0, 115.0); // 10x10 mm nut trap below
        let upper_hole = rect(108.4, 108.4, 111.6, 111.6); // 3.2x3.2 mm screw hole above

        let mut raw_layers = Vec::new();
        for idx in 0..16 {
            let h = 0.2;
            let z_top = (idx as f64 + 1.0) * h;
            let regions = if idx < 5 {
                vec![ExPolygon::new(outer.clone(), vec![lower_cavity.clone()])]
            } else if idx == 5 {
                // Single 0.2 mm sacrificial bridge closing the cavity before screw hole opens.
                vec![ExPolygon::new(outer.clone(), Vec::new())]
            } else {
                vec![ExPolygon::new(outer.clone(), vec![upper_hole.clone()])]
            };
            raw_layers.push(RawSliceLayer {
                plane: layercraft_mesh::LayerPlane {
                    index: idx,
                    z_top_mm: z_top,
                    z_slice_mm: z_top - 0.5 * h,
                    height_mm: h,
                },
                regions,
            });
        }

        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 2;
        cfg.process.top_shell_layers = 3;
        cfg.process.bottom_shell_layers = 3;
        cfg.process.detect_bridges = true;

        let plate = slice_from_raw_layers(&raw_layers, &cfg).unwrap();
        let bridge_layer = &plate.layers[5];
        assert!(
            !bridge_layer
                .paths
                .iter()
                .any(|pt| pt.role == ExtrusionRole::TopSurface),
            "sacrificial bridge membrane must not punch a TopSurface hole over air"
        );
        let bridge_paths: Vec<&ExtrusionPath> = bridge_layer
            .paths
            .iter()
            .filter(|pt| pt.role == ExtrusionRole::Bridge)
            .collect();
        assert!(!bridge_paths.is_empty());
        // Verify bridge extrusions cross right through the center (110, 110) under the upper hole.
        let covers_center = bridge_paths.iter().any(|bp| {
            bp.points.windows(2).any(|w| {
                let a = w[0].to_mm();
                let b = w[1].to_mm();
                let min_x = a.0.min(b.0);
                let max_x = a.0.max(b.0);
                let min_y = a.1.min(b.1);
                let max_y = a.1.max(b.1);
                min_x <= 109.8 && max_x >= 110.2 && min_y <= 110.3 && max_y >= 109.7
            })
        });
        assert!(
            covers_center,
            "expected continuous Bridge stroke across cavity center (110, 110)"
        );
    }

    #[test]
    fn high_wall_loops_preserve_bridge_spans_over_stepped_pocket() {
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let outer = rect(100.0, 100.0, 120.0, 120.0);
        let cb_hole = rect(105.5, 105.5, 114.5, 114.5); // 9.0x9.0 mm lower counterbore
        let step_slot = rect(108.3, 105.5, 111.7, 114.5); // 3.4x9.0 mm slot -> 2.8 mm unsupported shelves on X sides

        let mut raw_layers = Vec::new();
        for idx in 0..10 {
            let h = 0.2;
            let z_top = (idx as f64 + 1.0) * h;
            let hole = if idx < 5 {
                cb_hole.clone()
            } else {
                step_slot.clone()
            };
            raw_layers.push(RawSliceLayer {
                plane: layercraft_mesh::LayerPlane {
                    index: idx,
                    z_top_mm: z_top,
                    z_slice_mm: z_top - 0.5 * h,
                    height_mm: h,
                },
                regions: vec![ExPolygon::new(outer.clone(), vec![hole])],
            });
        }

        for wall_gen in [WallGenerator::Classic, WallGenerator::Arachne] {
            let mut cfg = PrintConfig::default();
            cfg.process.wall_generator = wall_gen;
            cfg.process.wall_loops = 6;
            cfg.process.detect_bridges = true;

            let plate = slice_from_raw_layers(&raw_layers, &cfg).unwrap();
            let bridge_layer = &plate.layers[5];
            let bridge_paths: Vec<&ExtrusionPath> = bridge_layer
                .paths
                .iter()
                .filter(|pt| pt.role == ExtrusionRole::Bridge)
                .collect();
            assert!(
                !bridge_paths.is_empty(),
                "wall_loops=6 ({wall_gen:?}) wiped out stepped counterbore bridges"
            );
        }
    }

    #[test]
    fn per_contour_wall_ordering_reduces_multi_hole_travel_and_keeps_wall_order() {
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let outer = rect(60.0, 100.0, 190.0, 130.0);
        let hole_l = rect(72.0, 111.0, 80.0, 119.0);
        let hole_r = rect(170.0, 111.0, 178.0, 119.0);
        let layers = vec![RawSliceLayer {
            plane: layercraft_mesh::LayerPlane {
                index: 0,
                z_top_mm: 0.2,
                z_slice_mm: 0.1,
                height_mm: 0.2,
            },
            regions: vec![ExPolygon::new(outer, vec![hole_l, hole_r])],
        }];

        for wall_gen in [WallGenerator::Classic, WallGenerator::Arachne] {
            for order in [
                WallOrder::InnerOuter,
                WallOrder::OuterInner,
                WallOrder::InnerOuterInner,
            ] {
                let mut cfg = PrintConfig::default();
                cfg.process.wall_generator = wall_gen;
                cfg.process.wall_loops = 6;
                cfg.process.wall_order = order;
                cfg.process.gap_fill_enabled = false;

                let plate = slice_from_raw_layers(&layers, &cfg).unwrap();
                let walls: Vec<&ExtrusionPath> = plate.layers[0]
                    .paths
                    .iter()
                    .filter(|pt| {
                        matches!(pt.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall)
                    })
                    .collect();

                // Count long inter-feature wall jumps (> 30 mm between consecutive wall paths).
                let mut long_jumps = 0usize;
                for w in walls.windows(2) {
                    let (_, end_prev) = path_start_end_mm(w[0]).unwrap();
                    let (start_next, _) = path_start_end_mm(w[1]).unwrap();
                    if (start_next.0 - end_prev.0).hypot(start_next.1 - end_prev.1) > 30.0 {
                        long_jumps += 1;
                    }
                }
                assert!(
                    long_jumps <= 4,
                    "expected <=4 long jumps across 2 spaced holes with 6 walls ({wall_gen:?}, {order:?}), got {long_jumps}"
                );

                // Left-hole cluster walls (bbox center X < 90) must be contiguous and match WallOrder.
                let left_roles: Vec<ExtrusionRole> = walls
                    .iter()
                    .filter(|pt| pt.points.iter().all(|q| q.to_mm().0 < 95.0))
                    .map(|pt| pt.role)
                    .collect();
                assert_eq!(left_roles.len(), 6);
                let expected = match order {
                    WallOrder::InnerOuter => vec![
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::OuterWall,
                    ],
                    WallOrder::OuterInner => vec![
                        ExtrusionRole::OuterWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                    ],
                    WallOrder::InnerOuterInner => vec![
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::OuterWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                        ExtrusionRole::InnerWall,
                    ],
                };
                assert_eq!(
                    left_roles, expected,
                    "left hole order mismatch for {wall_gen:?} {order:?}"
                );
            }
        }
    }

    #[test]
    fn small_perimeter_slowdown_slows_holes_without_slowing_outer_box() {
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let outer = rect(60.0, 60.0, 140.0, 140.0);
        // 4mm x 4mm small square hole: perimeter = 16 mm < TAU * 6.5 (~40.84 mm)
        let small_hole = rect(98.0, 98.0, 102.0, 102.0);
        let raw_layers: Vec<RawSliceLayer> = (0..3)
            .map(|idx| RawSliceLayer {
                plane: layercraft_mesh::LayerPlane {
                    index: idx,
                    z_top_mm: (idx as f64 + 1.0) * 0.2,
                    z_slice_mm: (idx as f64 + 0.5) * 0.2,
                    height_mm: 0.2,
                },
                regions: vec![ExPolygon::new(outer.clone(), vec![small_hole.clone()])],
            })
            .collect();

        for wall_gen in [WallGenerator::Classic, WallGenerator::Arachne] {
            let mut cfg = PrintConfig::default();
            cfg.process.wall_generator = wall_gen;
            cfg.process.wall_loops = 2;
            cfg.process.outer_wall_speed_mm_s = 120.0;
            cfg.process.inner_wall_speed_mm_s = 180.0;
            cfg.filament.max_volumetric_speed_mm3_s = 30.0;
            cfg.filament.slow_down_layer_time_s = 0.0;
            cfg.process.small_perimeter_threshold_mm = 6.5;
            cfg.process.small_perimeter_speed_mm_s = Some(35.0);

            let plate = slice_from_raw_layers(&raw_layers, &cfg).unwrap();
            let layer1 = &plate.layers[1];
            let hole_walls: Vec<&ExtrusionPath> = layer1
                .paths
                .iter()
                .filter(|pt| {
                    pt.closed
                        && matches!(pt.role, ExtrusionRole::OuterWall | ExtrusionRole::InnerWall)
                        && pt.points.iter().all(|q| {
                            let (x, y) = q.to_mm();
                            x > 85.0 && x < 115.0 && y > 85.0 && y < 115.0
                        })
                })
                .collect();
            let outer_walls: Vec<&ExtrusionPath> = layer1
                .paths
                .iter()
                .filter(|pt| {
                    pt.closed
                        && pt.role == ExtrusionRole::OuterWall
                        && pt.points.iter().any(|q| q.to_mm().0 < 70.0)
                })
                .collect();

            assert!(!hole_walls.is_empty(), "{wall_gen:?}: missing hole walls");
            assert!(
                !outer_walls.is_empty(),
                "{wall_gen:?}: missing outer box walls"
            );
            for hw in &hole_walls {
                assert!(
                    hw.speed_mm_s <= 35.0 + 1e-6,
                    "{wall_gen:?}: expected hole wall <= 35 mm/s, got {}",
                    hw.speed_mm_s
                );
            }
            for ow in &outer_walls {
                assert!(
                    ow.speed_mm_s >= 119.0,
                    "{wall_gen:?}: expected large outer wall ~120 mm/s, got {}",
                    ow.speed_mm_s
                );
            }
        }
    }

    #[test]
    fn only_one_wall_top_keeps_single_wall_on_top_and_preserves_rising_wall_loops() {
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let wide = ExPolygon::new(rect(60.0, 60.0, 110.0, 110.0), Vec::new());
        let narrow = ExPolygon::new(rect(60.0, 60.0, 80.0, 110.0), Vec::new());
        let mut raw_layers = Vec::new();
        for idx in 0..8 {
            let regions = if idx < 4 {
                vec![wide.clone()]
            } else {
                vec![narrow.clone()]
            };
            raw_layers.push(RawSliceLayer {
                plane: layercraft_mesh::LayerPlane {
                    index: idx,
                    z_top_mm: (idx as f64 + 1.0) * 0.2,
                    z_slice_mm: (idx as f64 + 0.5) * 0.2,
                    height_mm: 0.2,
                },
                regions,
            });
        }

        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 3;
        cfg.process.top_shell_layers = 2;
        cfg.process.only_one_wall_top = true;
        cfg.process.detect_overhangs = false;
        cfg.process.detect_bridges = false;

        let plate = slice_from_raw_layers(&raw_layers, &cfg).unwrap();

        // Topmost layer (layer 7) must have OuterWall only and zero InnerWall paths.
        let top_layer = plate.layers.last().unwrap();
        assert!(
            top_layer
                .paths
                .iter()
                .any(|pt| pt.role == ExtrusionRole::OuterWall)
        );
        assert!(
            !top_layer
                .paths
                .iter()
                .any(|pt| pt.role == ExtrusionRole::InnerWall),
            "expected zero InnerWall on topmost layer with only_one_wall_top"
        );

        // Stepped shelf layer (layer 3) must keep OuterWall across full width, have zero InnerWall
        // over the right-hand exposed top shelf (X > 82), and keep InnerWall under rising block (X < 79).
        let shelf_layer = &plate.layers[3];
        assert!(
            !shelf_layer
                .paths
                .iter()
                .filter(|pt| pt.role == ExtrusionRole::InnerWall)
                .any(|pt| pt.points.iter().any(|q| q.to_mm().0 > 82.0)),
            "expected InnerWall removed on exposed intermediate shelf (X > 82)"
        );
        assert!(
            shelf_layer
                .paths
                .iter()
                .filter(|pt| pt.role == ExtrusionRole::InnerWall)
                .any(|pt| pt.points.iter().all(|q| q.to_mm().0 <= 81.0)),
            "expected InnerWall preserved under rising vertical section"
        );
        // Exposed top surface skin must extend over the right shelf (X > 85) with no missing gap.
        assert!(
            shelf_layer
                .paths
                .iter()
                .filter(|pt| pt.role == ExtrusionRole::TopSurface)
                .any(|pt| pt.points.iter().any(|q| q.to_mm().0 > 105.0)),
            "expected TopSurface skin to reach close to the right OuterWall"
        );
    }

    #[test]
    fn hull_line_smoothing_ramps_outer_wall_speed_and_fan_across_floor_to_wall_transition() {
        // Large floor slab (layers 0..=4) transitioning abruptly to a tiny thin turret (layers 5..=14).
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let large_floor = ExPolygon::new(rect(40.0, 40.0, 160.0, 160.0), Vec::new());
        let thin_tower = ExPolygon::new(rect(95.0, 95.0, 105.0, 105.0), Vec::new());

        let raw_layers: Vec<RawSliceLayer> = (0..15)
            .map(|idx| RawSliceLayer {
                plane: layercraft_mesh::LayerPlane {
                    index: idx,
                    z_top_mm: (idx as f64 + 1.0) * 0.2,
                    z_slice_mm: (idx as f64 + 0.5) * 0.2,
                    height_mm: 0.2,
                },
                regions: vec![if idx < 5 {
                    large_floor.clone()
                } else {
                    thin_tower.clone()
                }],
            })
            .collect();

        let mut base = PrintConfig::default();
        base.process.outer_wall_speed_mm_s = 120.0;
        base.process.inner_wall_speed_mm_s = 150.0;
        base.process.infill_speed_mm_s = 150.0;
        base.process.detect_overhangs = false;
        base.process.detect_bridges = false;
        base.filament.max_volumetric_speed_mm3_s = 30.0;
        base.filament.fan_min_percent = 30;
        base.filament.fan_max_percent = 100;
        base.filament.disable_fan_first_layers = 1;
        base.filament.full_fan_speed_layer = 1;
        base.filament.slow_down_layer_time_s = 8.0;
        base.filament.slow_down_min_speed_mm_s = 20.0;

        let mut unsmooth_cfg = base.clone();
        unsmooth_cfg.process.outer_wall_speed_smoothing = false;
        let unsmooth = slice_from_raw_layers(&raw_layers, &unsmooth_cfg).unwrap();

        let mut smooth_cfg = base;
        smooth_cfg.process.outer_wall_speed_smoothing = true;
        smooth_cfg.process.outer_wall_max_speed_step_mm_s = 15.0;
        let smooth = slice_from_raw_layers(&raw_layers, &smooth_cfg).unwrap();

        let outer_max_speed = |layer: &SlicedLayer| -> f64 {
            layer
                .paths
                .iter()
                .filter(|pt| pt.role == ExtrusionRole::OuterWall)
                .map(|pt| pt.speed_mm_s)
                .fold(0.0_f64, f64::max)
        };

        // Without smoothing, floor layer 4 jumps steeply down to thin tower layer 5.
        let un_l4 = outer_max_speed(&unsmooth.layers[4]);
        let un_l5 = outer_max_speed(&unsmooth.layers[5]);
        assert!(
            un_l4 - un_l5 > 40.0,
            "expected raw speed cliff: {un_l4} -> {un_l5}"
        );

        // With smoothing, every adjacent layer delta (1..n) is <= max_step and fan is <= 10%.
        for pair in smooth.layers[1..].windows(2) {
            let s0 = outer_max_speed(&pair[0]);
            let s1 = outer_max_speed(&pair[1]);
            assert!(
                (s0 - s1).abs() <= 15.0 + 1e-4,
                "outer wall speed step too large between layer {} ({s0}) and {} ({s1})",
                pair[0].index,
                pair[1].index
            );
            let f0 = pair[0].fan_percent as i32;
            let f1 = pair[1].fan_percent as i32;
            assert!(
                (f0 - f1).abs() <= 10,
                "fan step too large between layer {} ({f0}%) and {} ({f1}%)",
                pair[0].index,
                pair[1].index
            );
        }
        // Floor layer immediately below step slows smoothly downward (never speeds up).
        assert!(outer_max_speed(&smooth.layers[4]) < un_l4);
        assert!(smooth.layers[4].fan_percent > unsmooth.layers[4].fan_percent);
    }

    #[test]
    fn cutout_bridge_anchors_wall_landing_and_picks_anchored_bridge_angle() {
        // Vertical wall along Y = 80..84 with a 10mm cutout in X = 95..105 bridged across top layers.
        let p = |x, y| Point2::from_mm(x, y).unwrap();
        let rect = |x0, y0, x1, y1| Polygon::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
        let pillar_l = ExPolygon::new(rect(80.0, 80.0, 95.0, 84.0), Vec::new());
        let pillar_r = ExPolygon::new(rect(105.0, 80.0, 120.0, 84.0), Vec::new());
        let bridged_top = ExPolygon::new(rect(80.0, 80.0, 120.0, 84.0), Vec::new());

        let raw_layers: Vec<RawSliceLayer> = (0..6)
            .map(|idx| RawSliceLayer {
                plane: layercraft_mesh::LayerPlane {
                    index: idx,
                    z_top_mm: (idx as f64 + 1.0) * 0.2,
                    z_slice_mm: (idx as f64 + 0.5) * 0.2,
                    height_mm: 0.2,
                },
                regions: if idx < 4 {
                    vec![pillar_l.clone(), pillar_r.clone()]
                } else {
                    vec![bridged_top.clone()]
                },
            })
            .collect();

        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 2;
        cfg.process.detect_bridges = true;
        cfg.process.detect_overhangs = true;
        cfg.process.outer_wall_speed_mm_s = 120.0;
        cfg.process.bridge_speed_mm_s = 30.0;
        cfg.process.overhang_speed_mm_s = 25.0;

        let plate = slice_from_raw_layers(&raw_layers, &cfg).unwrap();
        let bridge_layer = &plate.layers[4];

        // Slow anchor segments (OverhangWall at nominal flow, <= bridge speed) must cover
        // at least 0.5mm into the supported shoulder around X = 95 and X = 105.
        let anchor_shoulders: Vec<&ExtrusionPath> = bridge_layer
            .paths
            .iter()
            .filter(|pt| {
                pt.role == ExtrusionRole::OverhangWall
                    && (pt.flow_ratio - 1.0).abs() <= 1e-4
                    && pt.speed_mm_s <= cfg.process.bridge_speed_mm_s + 1e-6
                    && pt.points.iter().any(|q| {
                        let x = q.to_mm().0;
                        x <= 94.6 || x >= 105.4
                    })
            })
            .collect();
        assert!(
            !anchor_shoulders.is_empty(),
            "expected slow nominal-flow anchor shoulder segments extending onto pillars"
        );

        // Bridge angle on the cutout patch must span X (around 0 rad mod PI, anchored on both pillars),
        // rather than short-spanning Y (PI/2) from air to air.
        let bridge_region = ExPolygon::new(rect(95.0, 80.5, 105.0, 83.5), Vec::new());
        let angle = compute_bridge_angle(&bridge_region, &[pillar_l, pillar_r]).unwrap();
        let dist_from_x = angle.sin().abs();
        assert!(
            dist_from_x < 0.25,
            "expected X-spanning anchored bridge angle, got {angle} rad (|sin|={dist_from_x})"
        );
    }

    #[test]
    fn tree_support_fractional_top_z_gap_is_exact_and_unwalled() {
        let mesh =
            layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::BridgeArch).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.20;
        cfg.process.first_layer_height_mm = 0.20;
        cfg.process.support.enabled = true;
        cfg.process.support.style = SupportStyle::Tree;
        cfg.process.support.top_z_distance_mm = 0.24;
        cfg.process.support.interface_layers = 2;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let bridge_bot_z = plate
            .layers
            .iter()
            .filter(|l| {
                l.paths
                    .iter()
                    .any(|p| matches!(p.role, ExtrusionRole::Bridge | ExtrusionRole::OverhangWall))
            })
            .map(|l| l.z_top_mm - l.height_mm)
            .fold(f64::INFINITY, f64::min);
        assert!(bridge_bot_z.is_finite(), "expected bridge/overhang layer");

        let mut iface_paths: Vec<(f64, &ExtrusionPath)> = Vec::new();
        for l in &plate.layers {
            for p in &l.paths {
                if p.role == ExtrusionRole::SupportInterface {
                    iface_paths.push((p.effective_z_top_mm(l.z_top_mm), p));
                }
            }
        }
        assert!(
            !iface_paths.is_empty(),
            "expected tree SupportInterface paths"
        );
        for &(_, p) in &iface_paths {
            assert!(!p.closed, "SupportInterface should be unwalled open hatch");
            assert!(
                p.flow_ratio <= 0.95,
                "expected reduced SupportInterface flow_ratio <= 0.95, got {}",
                p.flow_ratio
            );
        }

        let top_iface_z = iface_paths
            .iter()
            .map(|&(z, _)| z)
            .fold(f64::NEG_INFINITY, f64::max);
        let expected_z = bridge_bot_z - 0.24;
        assert!(
            (top_iface_z - expected_z).abs() <= 0.005,
            "expected topmost SupportInterface Z={expected_z:.3} (0.24 mm gap below {bridge_bot_z:.3}), got {top_iface_z:.3}"
        );
        assert!(
            iface_paths
                .iter()
                .any(|&(z, p)| (z - expected_z).abs() <= 0.005 && p.z_top_mm_override.is_some()),
            "expected z_top_mm_override on fractional top interface layer"
        );
    }
}
