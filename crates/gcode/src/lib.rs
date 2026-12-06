//! Volumetric stadium-bead extrusion, G-code emission (Klipper/Marlin),
//! and physical invariant evaluation + 2D raster IoU comparison.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;

use base64::Engine as _;
use combing::CombingLayer;
use heightfield::PrintedHeightfield;
use layercraft_config::{
    GcodeFlavor, PrintConfig, PrintSequence, SeamPosition, ThumbnailFormat, ZEventAction, ZHopType,
};
use layercraft_geom::{ExPolygon, Point2, ToolheadEnvelope};
pub use layercraft_slice::{
    DEFAULT_EXTRUSION_ACCEL_MM_S2, DEFAULT_JUNCTION_DEVIATION_MM, DEFAULT_Z_ACCEL_MM_S2,
    ExtrusionPath, ExtrusionRole, SlicedLayer, SlicedObjectInfo, SlicedPlate, bead_area_mm2,
    effective_role_accel_mm_s2, effective_travel_accel_mm_s2, estimate_polyline_kinematic_time_s,
    estimate_trapezoid_move_time_s,
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use thiserror::Error;
use thumbnail::{
    format_qoi_thumbnail_block, format_thumbnail_block, render_gcode_thumbnail_png,
    render_gcode_thumbnail_qoi,
};

pub mod arc;
pub mod bgcode;
pub mod combing;
mod heightfield;
pub mod template;
pub mod thumbnail;
pub use arc::MotionCmd;
pub use bgcode::{
    BgcodeChecksum, BgcodeCompression, BgcodeDocument, BgcodeError, BgcodeOptions, BgcodeThumbnail,
    BgcodeThumbnailFormat, decode_bgcode, encode_bgcode, is_bgcode,
};
pub use template::{TemplateVars, expand_gcode_template};

/// Errors produced during G-code emission or evaluation.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum GcodeError {
    /// Failed while formatting output text.
    #[error("failed formatting G-code output")]
    FormatError,
    /// Invalid config passed to emitter or evaluator.
    #[error("invalid G-code parameter: {0}")]
    InvalidParameter(&'static str),
}

/// Filament cross-sectional area (`mm^2`) for a round filament of diameter `d`.
#[inline]
pub fn filament_area_mm2(filament_diameter_mm: f64) -> f64 {
    let r = 0.5 * filament_diameter_mm;
    PI * r * r
}

/// Filament linear feed (`mm`) required for an extrusion segment of length `len_mm`.
#[inline]
pub fn extrusion_delta_mm(
    len_mm: f64,
    width_mm: f64,
    height_mm: f64,
    filament_diameter_mm: f64,
) -> f64 {
    len_mm * bead_area_mm2(width_mm, height_mm) / filament_area_mm2(filament_diameter_mm)
}

/// Feature breakdown statistics emitted alongside G-code.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize, JsonSchema)]
pub struct FeatureStats {
    pub volume_mm3: f64,
    pub weight_g: f64,
    pub estimated_time_s: f64,
}

/// Print-level summary produced by G-code emission.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct PrintStatistics {
    pub layer_count: usize,
    pub max_z_mm: f64,
    pub filament_length_mm: f64,
    pub filament_volume_mm3: f64,
    pub filament_weight_g: f64,
    pub travel_distance_mm: f64,
    pub estimated_time_s: f64,
    pub features: BTreeMap<String, FeatureStats>,
    #[serde(default)]
    pub first_layer_time_s: f64,
    #[serde(default)]
    pub startup_overhead_s: f64,
    #[serde(default)]
    pub objects_info_json: Option<String>,
}

/// Complete G-code artifact and associated physical statistics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct GcodeOutput {
    pub gcode: String,
    pub stats: PrintStatistics,
}

#[derive(Debug, Clone, Copy)]
struct PrintBounds {
    first_layer_min: [f64; 2],
    first_layer_max: [f64; 2],
    print_min: [f64; 2],
    print_max: [f64; 2],
}

fn compute_print_bounds(plate: &SlicedPlate, config: &PrintConfig) -> PrintBounds {
    let bw = config.machine.bed_width_mm;
    let bd = config.machine.bed_depth_mm;
    let mut fl_min_x = f64::INFINITY;
    let mut fl_min_y = f64::INFINITY;
    let mut fl_max_x = f64::NEG_INFINITY;
    let mut fl_max_y = f64::NEG_INFINITY;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for layer in &plate.layers {
        for path in &layer.paths {
            for pt in &path.points {
                let (x, y) = pt.to_mm();
                let cx = x.clamp(0.0, bw);
                let cy = y.clamp(0.0, bd);
                min_x = min_x.min(cx);
                min_y = min_y.min(cy);
                max_x = max_x.max(cx);
                max_y = max_y.max(cy);
                if layer.index == 0 {
                    fl_min_x = fl_min_x.min(cx);
                    fl_min_y = fl_min_y.min(cy);
                    fl_max_x = fl_max_x.max(cx);
                    fl_max_y = fl_max_y.max(cy);
                }
            }
        }
    }

    let (p_min, p_max) = if min_x <= max_x && min_y <= max_y {
        ([min_x, min_y], [max_x, max_y])
    } else {
        ([0.5 * bw, 0.5 * bd], [0.5 * bw, 0.5 * bd])
    };
    let (fl_min, fl_max) = if fl_min_x <= fl_max_x && fl_min_y <= fl_max_y {
        ([fl_min_x, fl_min_y], [fl_max_x, fl_max_y])
    } else {
        (p_min, p_max)
    };
    PrintBounds {
        first_layer_min: fl_min,
        first_layer_max: fl_max,
        print_min: p_min,
        print_max: p_max,
    }
}

fn make_template_vars(
    config: &PrintConfig,
    layer_num: usize,
    layer_z: f64,
    layer_height: f64,
    total_layer_count: usize,
    max_z: f64,
    bounds: &PrintBounds,
) -> TemplateVars {
    TemplateVars {
        nozzle_temperature: config.filament.nozzle_temp_c,
        first_layer_temperature: config.filament.effective_first_layer_nozzle_temp_c(),
        bed_temperature: config.filament.bed_temp_c,
        first_layer_bed_temperature: config.filament.effective_first_layer_bed_temp_c(),
        chamber_temperature: config.filament.chamber_temp_c.unwrap_or(0),
        layer_num,
        layer_z,
        layer_height,
        first_layer_height: config.process.first_layer_height_mm,
        total_layer_count,
        max_z,
        bed_width: config.machine.bed_width_mm,
        bed_depth: config.machine.bed_depth_mm,
        bed_height: config.machine.bed_height_mm,
        nozzle_diameter: config.machine.nozzle_diameter_mm,
        nozzle_high_flow: config.machine.nozzle_high_flow,
        filament_diameter: config.filament.diameter_mm,
        filament_type: config.filament.filament_type.clone().unwrap_or_default(),
        printer_model: config.machine.printer_model.clone().unwrap_or_default(),
        first_layer_print_min: bounds.first_layer_min,
        first_layer_print_max: bounds.first_layer_max,
        print_min: bounds.print_min,
        print_max: bounds.print_max,
    }
}

fn push_template_block(out: &mut String, expanded: &str) -> Result<(), GcodeError> {
    out.push_str(expanded);
    if !expanded.is_empty() && !expanded.ends_with('\n') {
        out.push('\n');
    }
    Ok(())
}

/// Emit G-code from a [`SlicedPlate`] and [`PrintConfig`].
pub fn emit_gcode(plate: &SlicedPlate, config: &PrintConfig) -> Result<GcodeOutput, GcodeError> {
    for (val, field) in [
        (config.filament.diameter_mm, "filament.diameter_mm"),
        (
            config.filament.max_volumetric_speed_mm3_s,
            "filament.max_volumetric_speed_mm3_s",
        ),
        (
            config.machine.travel_speed_mm_s,
            "machine.travel_speed_mm_s",
        ),
        (
            config.machine.retraction_speed_mm_s,
            "machine.retraction_speed_mm_s",
        ),
        (config.machine.z_hop_speed_mm_s, "machine.z_hop_speed_mm_s"),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(GcodeError::InvalidParameter(field));
        }
    }

    let mut out = String::with_capacity(64 * 1024);
    let fil_area = filament_area_mm2(config.filament.diameter_mm);
    let bounds = compute_print_bounds(plate, config);
    let startup_overhead_s = if config.machine.startup_overhead_s.is_finite() {
        config.machine.startup_overhead_s.max(0.0)
    } else {
        0.0
    };
    let time_scale = if config.machine.time_estimate_scale.is_finite() {
        config.machine.time_estimate_scale.clamp(0.25, 4.0)
    } else {
        1.0
    };
    let total_est_time_s: f64 = plate
        .layers
        .iter()
        .map(|l| l.estimated_time_s.max(0.0))
        .sum();
    let total_layers = plate.layers.len();
    let max_z = plate
        .layers
        .iter()
        .map(|l| l.z_top_mm)
        .fold(0.0_f64, f64::max);
    let first_nozzle = config.filament.effective_first_layer_nozzle_temp_c();
    let first_bed = config.filament.effective_first_layer_bed_temp_c();
    let first_z = plate
        .layers
        .first()
        .map(|l| l.z_top_mm)
        .unwrap_or(config.process.first_layer_height_mm);
    let first_h = plate
        .layers
        .first()
        .map(|l| l.height_mm)
        .unwrap_or(config.process.first_layer_height_mm);

    writeln!(out, "; generated by LayerCraft 0.1.0").map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; flavor: {}",
        match config.machine.flavor {
            GcodeFlavor::Klipper => "klipper",
            GcodeFlavor::Marlin => "marlin",
            GcodeFlavor::MarlinBuddy => "marlin_buddy",
        }
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; total layer number: {total_layers}").map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; filament_diameter: {:.3}",
        config.filament.diameter_mm
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; filament_density: {:.3}",
        config.filament.density_g_cm3
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; max_z_height: {max_z:.3}").map_err(|_| GcodeError::FormatError)?;
    for thumb in &config.machine.thumbnails {
        let block = match thumb.format {
            ThumbnailFormat::Png => {
                let png_bytes =
                    render_gcode_thumbnail_png(plate, config, thumb.width, thumb.height)?;
                format_thumbnail_block(thumb.width, thumb.height, &png_bytes)?
            }
            ThumbnailFormat::Qoi => {
                let qoi_bytes =
                    render_gcode_thumbnail_qoi(plate, config, thumb.width, thumb.height)?;
                format_qoi_thumbnail_block(thumb.width, thumb.height, &qoi_bytes)?
            }
        };
        out.push_str(&block);
    }

    if config.machine.emit_progress_m73 {
        let initial_motion_s = total_est_time_s.max(0.0) * time_scale;
        let total_min = ((initial_motion_s + startup_overhead_s) / 60.0).ceil() as u64;
        writeln!(out, "M73 P0 R{total_min}").map_err(|_| GcodeError::FormatError)?;
        if config.machine.flavor == GcodeFlavor::MarlinBuddy {
            let silent_min = ((estimate_silent_time_s(initial_motion_s) + startup_overhead_s)
                / 60.0)
                .ceil() as u64;
            writeln!(out, "M73 Q0 S{silent_min}").map_err(|_| GcodeError::FormatError)?;
        }
    }

    writeln!(out, ";TYPE:Custom").map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "G21 ; millimeters").map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "G90 ; absolute XYZ").map_err(|_| GcodeError::FormatError)?;
    emit_e_mode(&mut out, config.machine.relative_extrusion)?;
    writeln!(out, "G92 E0").map_err(|_| GcodeError::FormatError)?;

    let mut current_fan_percent: Option<u8> = None;
    if let Some(tpl) = &config.machine.start_gcode {
        let vars = make_template_vars(config, 0, first_z, first_h, total_layers, max_z, &bounds);
        let expanded = expand_gcode_template(tpl, &vars);
        push_template_block(&mut out, &expanded)?;
        writeln!(out, "G90 ; restore absolute XYZ").map_err(|_| GcodeError::FormatError)?;
        emit_e_mode(&mut out, config.machine.relative_extrusion)?;
        writeln!(out, "G92 E0").map_err(|_| GcodeError::FormatError)?;
    } else {
        if let Some(chamber) = config.filament.chamber_temp_c
            && chamber > 0
        {
            writeln!(out, "M141 S{chamber}").map_err(|_| GcodeError::FormatError)?;
            if config.filament.wait_for_chamber_temp {
                writeln!(out, "M191 S{chamber}").map_err(|_| GcodeError::FormatError)?;
            }
        }
        writeln!(out, "M140 S{first_bed}").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, "M104 S{first_nozzle}").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, "M190 S{first_bed}").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, "M109 S{first_nozzle}").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, "G28 ; home").map_err(|_| GcodeError::FormatError)?;
        if config.filament.disable_fan_first_layers > 0 {
            writeln!(out, "M107").map_err(|_| GcodeError::FormatError)?;
            current_fan_percent = Some(0);
        }
    }

    if let Some(pa) = config.filament.pressure_advance {
        match config.machine.flavor {
            GcodeFlavor::Klipper => {
                writeln!(out, "SET_PRESSURE_ADVANCE ADVANCE={pa:.4}")
                    .map_err(|_| GcodeError::FormatError)?;
            }
            GcodeFlavor::MarlinBuddy => {
                writeln!(out, "M572 S{pa:.4}").map_err(|_| GcodeError::FormatError)?;
            }
            GcodeFlavor::Marlin => {
                writeln!(out, "M900 K{pa:.4}").map_err(|_| GcodeError::FormatError)?;
            }
        }
    }

    let mut object_table: HashMap<u64, (usize, String)> = HashMap::new();
    if config.machine.label_objects && !plate.objects.is_empty() {
        if config.machine.flavor != GcodeFlavor::Klipper {
            writeln!(out, "M486 T{}", plate.objects.len()).map_err(|_| GcodeError::FormatError)?;
        }
        for (idx, obj) in plate.objects.iter().enumerate() {
            object_table.insert(obj.id, (idx, obj.gcode_id.clone()));
            match config.machine.flavor {
                GcodeFlavor::Klipper => {
                    let mut poly_str = String::new();
                    if !obj.polygon_xy_mm.is_empty() {
                        poly_str.push_str(" POLYGON=[");
                        for (pi, [px, py]) in obj.polygon_xy_mm.iter().enumerate() {
                            if pi > 0 {
                                poly_str.push(',');
                            }
                            let _ = write!(poly_str, "[{px:.2},{py:.2}]");
                        }
                        poly_str.push(']');
                    }
                    writeln!(
                        out,
                        "EXCLUDE_OBJECT_DEFINE NAME={} CENTER={:.2},{:.2}{poly_str}",
                        obj.gcode_id, obj.center_xy_mm[0], obj.center_xy_mm[1]
                    )
                    .map_err(|_| GcodeError::FormatError)?;
                }
                GcodeFlavor::Marlin | GcodeFlavor::MarlinBuddy => {
                    writeln!(out, "M486 S{idx}").map_err(|_| GcodeError::FormatError)?;
                    writeln!(out, "M486 A{}", obj.gcode_id).map_err(|_| GcodeError::FormatError)?;
                }
            }
        }
        if config.machine.flavor != GcodeFlavor::Klipper {
            writeln!(out, "M486 S-1").map_err(|_| GcodeError::FormatError)?;
        }
    }

    let travel_f = config.machine.travel_speed_mm_s * 60.0;
    let retract_len = config.machine.retraction_length_mm;
    let retract_f = config.machine.retraction_speed_mm_s * 60.0;
    let zhop_f = config.machine.z_hop_speed_mm_s * 60.0;
    let travel_accel = effective_travel_accel_mm_s2(config);

    let mut cur_x = 0.0;
    let mut cur_y = 0.0;
    let mut cur_z = 0.0;
    let mut cur_e = 0.0;
    let mut retracted = false;
    let mut has_extruded = false;
    let mut total_e_mm = 0.0;
    let mut total_travel_mm = 0.0;
    let mut total_time_s = 0.0;
    let mut first_layer_time_s = 0.0;
    let mut elapsed_est_s = 0.0;
    let mut current_accel_mm_s2: Option<f64> = None;
    let mut feature_stats: BTreeMap<String, FeatureStats> = BTreeMap::new();
    let mut current_role: Option<ExtrusionRole> = None;
    let mut prev_role: Option<ExtrusionRole> = None;
    let mut current_object_id: Option<u64> = None;
    let mut current_seq_object_id: Option<u64> = None;
    let mut max_completed_object_z = 0.0_f64;
    let mut cur_seq_object_max_z = 0.0_f64;
    let mut transitioned_from_first_layer = false;
    let mut prev_layer_seams: Vec<(f64, f64)> = Vec::new();
    let mut last_path_trail: Vec<(f64, f64, f64)> = Vec::new();
    let toolhead_env = config.effective_toolhead_envelope();
    let travel_env = toolhead_env.padded(0.25);
    let mut heightfield = PrintedHeightfield::new(
        config.machine.bed_width_mm,
        config.machine.bed_depth_mm,
        0.75,
    );

    let mut sorted_z_events = config.process.z_events.clone();
    sorted_z_events.sort_by(|a, b| a.z_mm.total_cmp(&b.z_mm));
    let mut z_event_fired = vec![false; sorted_z_events.len()];

    for (layer_seq_idx, layer) in plate.layers.iter().enumerate() {
        last_path_trail.clear();
        let is_non_planar_layer = layer.paths.iter().any(|p| p.has_non_planar_z());
        let mut cur_layer_seams: Vec<(f64, f64)> = Vec::new();
        let combing = config.process.avoid_crossing_perimeters.then(|| {
            CombingLayer::from_regions(&layer.slice_regions, config.process.outer_wall_width_mm)
        });

        let mut seq_object_changed = false;
        if plate.print_sequence == PrintSequence::ByObject {
            if current_seq_object_id.is_some() && layer.object_id != current_seq_object_id {
                if let Some(prev_id) = current_object_id.take()
                    && let Some((_, prev_gid)) = object_table.get(&prev_id)
                {
                    emit_object_end(&mut out, config.machine.flavor, prev_gid)?;
                }
                max_completed_object_z = max_completed_object_z.max(cur_seq_object_max_z);
                cur_seq_object_max_z = 0.0;
                prev_layer_seams.clear();
                current_role = None;
                prev_role = None;
                seq_object_changed = true;

                writeln!(out, ";SEQUENTIAL_OBJECT_CHANGE").map_err(|_| GcodeError::FormatError)?;
                if !retracted && has_extruded && retract_len > 0.0 {
                    emit_e_move(
                        &mut out,
                        config.machine.relative_extrusion,
                        &mut cur_e,
                        -retract_len,
                        retract_f,
                    )?;
                    retracted = true;
                }
                let safe_z = (max_completed_object_z + config.machine.z_hop_mm.max(2.0))
                    .min(config.machine.bed_height_mm);
                if safe_z > cur_z + 1e-4 {
                    writeln!(out, "G0 Z{safe_z:.3} F{zhop_f:.0}")
                        .map_err(|_| GcodeError::FormatError)?;
                    total_time_s += estimate_trapezoid_move_time_s(
                        safe_z - cur_z,
                        config.machine.z_hop_speed_mm_s,
                        DEFAULT_Z_ACCEL_MM_S2,
                    );
                    cur_z = safe_z;
                }
            }
            current_seq_object_id = layer.object_id;
            cur_seq_object_max_z = cur_seq_object_max_z.max(layer.z_top_mm);
        }

        writeln!(out, ";LAYER_CHANGE").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, ";Z:{:.3}", layer.z_top_mm).map_err(|_| GcodeError::FormatError)?;
        writeln!(out, ";HEIGHT:{:.3}", layer.height_mm).map_err(|_| GcodeError::FormatError)?;
        if is_non_planar_layer {
            writeln!(out, ";NONPLANAR_LAYER").map_err(|_| GcodeError::FormatError)?;
        }
        if config.machine.relative_extrusion && layer_seq_idx > 0 {
            writeln!(out, "G92 E0").map_err(|_| GcodeError::FormatError)?;
        }
        if config.machine.emit_progress_m73 {
            let pct = if total_est_time_s > 1e-6 {
                ((elapsed_est_s / total_est_time_s) * 99.0)
                    .floor()
                    .clamp(0.0, 99.0) as u8
            } else {
                ((layer_seq_idx * 99) / total_layers.max(1)).min(99) as u8
            };
            let rem_s = (total_est_time_s - elapsed_est_s).max(0.0) * time_scale;
            let rem_min = (rem_s / 60.0).ceil() as u64;
            writeln!(out, "M73 P{pct} R{rem_min}").map_err(|_| GcodeError::FormatError)?;
            if config.machine.flavor == GcodeFlavor::MarlinBuddy {
                let silent_rem_min = (estimate_silent_time_s(rem_s) / 60.0).ceil() as u64;
                writeln!(out, "M73 Q{pct} S{silent_rem_min}")
                    .map_err(|_| GcodeError::FormatError)?;
            }
        }

        if let Some(tpl) = &config.machine.layer_change_gcode
            && !tpl.trim().is_empty()
        {
            let vars = make_template_vars(
                config,
                layer.index,
                layer.z_top_mm,
                layer.height_mm,
                total_layers,
                max_z,
                &bounds,
            );
            let expanded = expand_gcode_template(tpl, &vars);
            push_template_block(&mut out, &expanded)?;
        }

        if layer.index > 0 && !transitioned_from_first_layer {
            transitioned_from_first_layer = true;
            if config
                .filament
                .first_layer_nozzle_temp_c
                .is_some_and(|t| t != config.filament.nozzle_temp_c)
            {
                writeln!(out, "M104 S{}", config.filament.nozzle_temp_c)
                    .map_err(|_| GcodeError::FormatError)?;
            }
            if config
                .filament
                .first_layer_bed_temp_c
                .is_some_and(|t| t != config.filament.bed_temp_c)
            {
                writeln!(out, "M140 S{}", config.filament.bed_temp_c)
                    .map_err(|_| GcodeError::FormatError)?;
            }
        }

        if current_fan_percent != Some(layer.fan_percent) {
            emit_fan_command(&mut out, layer.fan_percent)?;
            current_fan_percent = Some(layer.fan_percent);
        }

        let layer_entry_z = if is_non_planar_layer {
            layer.z_top_mm
        } else {
            layer
                .paths
                .iter()
                .map(|p| round3(p.effective_z_top_mm(layer.z_top_mm)))
                .fold(layer.z_top_mm, f64::min)
        };
        let mut z_hopped = if seq_object_changed {
            true
        } else if layer_seq_idx == 0 && config.machine.start_gcode.is_some() {
            if retract_len > 0.0 && !retracted {
                emit_e_move(
                    &mut out,
                    config.machine.relative_extrusion,
                    &mut cur_e,
                    -retract_len,
                    retract_f,
                )?;
                retracted = true;
                total_time_s += estimate_trapezoid_move_time_s(
                    retract_len,
                    config.machine.retraction_speed_mm_s,
                    DEFAULT_EXTRUSION_ACCEL_MM_S2,
                );
            }
            let travel_z = layer.z_top_mm + config.machine.z_hop_mm.max(1.8);
            writeln!(out, "G0 Z{travel_z:.3} F{zhop_f:.0}").map_err(|_| GcodeError::FormatError)?;
            total_time_s += estimate_trapezoid_move_time_s(
                (travel_z - cur_z).abs(),
                config.machine.z_hop_speed_mm_s,
                DEFAULT_Z_ACCEL_MM_S2,
            );
            cur_z = travel_z;
            true
        } else if retracted && config.machine.z_hop_mm > 0.0 {
            let hop_z = layer.z_top_mm + config.machine.z_hop_mm;
            if (is_non_planar_layer || heightfield.max_deposited_z() > layer.z_top_mm + 0.02)
                && hop_z <= cur_z + 1e-4
            {
                false
            } else {
                writeln!(out, "G0 Z{hop_z:.3} F{zhop_f:.0}")
                    .map_err(|_| GcodeError::FormatError)?;
                total_time_s += estimate_trapezoid_move_time_s(
                    (hop_z - cur_z).abs(),
                    config.machine.z_hop_speed_mm_s,
                    DEFAULT_Z_ACCEL_MM_S2,
                );
                cur_z = hop_z;
                true
            }
        } else if (is_non_planar_layer || heightfield.max_deposited_z() > layer_entry_z + 0.02)
            && layer_entry_z <= cur_z + 1e-4
        {
            false
        } else {
            writeln!(out, "G0 Z{layer_entry_z:.3} F{zhop_f:.0}")
                .map_err(|_| GcodeError::FormatError)?;
            total_time_s += estimate_trapezoid_move_time_s(
                (layer_entry_z - cur_z).abs(),
                config.machine.z_hop_speed_mm_s,
                DEFAULT_Z_ACCEL_MM_S2,
            );
            cur_z = layer_entry_z;
            false
        };

        for (ev_idx, ev) in sorted_z_events.iter().enumerate() {
            let already = z_event_fired.get(ev_idx).copied().unwrap_or(true);
            if !already && layer.z_top_mm + 1e-4 >= ev.z_mm {
                if let Some(slot) = z_event_fired.get_mut(ev_idx) {
                    *slot = true;
                }
                if !retracted && has_extruded && retract_len > 0.0 {
                    emit_e_move(
                        &mut out,
                        config.machine.relative_extrusion,
                        &mut cur_e,
                        -retract_len,
                        retract_f,
                    )?;
                    retracted = true;
                }
                let action_tag = match ev.action {
                    ZEventAction::Pause => "pause",
                    ZEventAction::FilamentChange => "filament_change",
                    ZEventAction::CustomGcode => "custom_gcode",
                };
                writeln!(out, ";Z_EVENT:{action_tag}").map_err(|_| GcodeError::FormatError)?;
                if let Some(msg) = ev
                    .message
                    .as_deref()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    let clean_msg = msg.replace(['\r', '\n'], " ");
                    writeln!(out, "M117 {clean_msg}").map_err(|_| GcodeError::FormatError)?;
                }
                match ev.action {
                    ZEventAction::Pause => {
                        let cmd = match config.machine.flavor {
                            GcodeFlavor::Klipper => "PAUSE",
                            GcodeFlavor::MarlinBuddy => "M601",
                            GcodeFlavor::Marlin => "M0",
                        };
                        writeln!(out, "{cmd}").map_err(|_| GcodeError::FormatError)?;
                    }
                    ZEventAction::FilamentChange => {
                        writeln!(out, ";COLOR_CHANGE").map_err(|_| GcodeError::FormatError)?;
                        writeln!(out, "M600").map_err(|_| GcodeError::FormatError)?;
                    }
                    ZEventAction::CustomGcode => {
                        if let Some(tpl) = ev
                            .custom_gcode
                            .as_deref()
                            .map(str::trim)
                            .filter(|s| !s.is_empty())
                        {
                            let vars = make_template_vars(
                                config,
                                layer.index,
                                layer.z_top_mm,
                                layer.height_mm,
                                total_layers,
                                max_z,
                                &bounds,
                            );
                            let expanded = expand_gcode_template(tpl, &vars);
                            writeln!(out, ";TYPE:Custom").map_err(|_| GcodeError::FormatError)?;
                            push_template_block(&mut out, &expanded)?;
                            current_role = None;
                        }
                    }
                }
            }
        }

        let mut layer_state = LayerEmitState {
            out: &mut out,
            config,
            layer,
            is_non_planar_layer,
            combing: combing.as_ref(),
            heightfield: &mut heightfield,
            travel_env: &travel_env,
            travel_f,
            retract_len,
            retract_f,
            zhop_f,
            travel_accel,
            cur_x: &mut cur_x,
            cur_y: &mut cur_y,
            cur_z: &mut cur_z,
            cur_e: &mut cur_e,
            retracted: &mut retracted,
            z_hopped: &mut z_hopped,
            has_extruded: &mut has_extruded,
            total_e_mm: &mut total_e_mm,
            total_travel_mm: &mut total_travel_mm,
            total_time_s: &mut total_time_s,
            current_accel_mm_s2: &mut current_accel_mm_s2,
            feature_stats: &mut feature_stats,
            current_role: &mut current_role,
            prev_role: &mut prev_role,
            current_fan_percent: &mut current_fan_percent,
            current_object_id: &mut current_object_id,
            object_table: &object_table,
            cur_layer_seams: &mut cur_layer_seams,
            prev_layer_seams: &prev_layer_seams,
            last_path_trail: &mut last_path_trail,
            fil_area,
        };

        let mut ordered_layer_indices: Vec<usize> = (0..layer.paths.len()).collect();
        if !is_non_planar_layer && layer.paths.iter().any(|p| p.z_top_mm_override.is_some()) {
            ordered_layer_indices.sort_by_key(|&idx| {
                let z_mm = layer.paths.get(idx).map_or(layer.z_top_mm, |p| {
                    round3(p.effective_z_top_mm(layer.z_top_mm))
                });
                (z_mm * 1000.0).round() as i64
            });
        }

        let mut i = 0usize;
        while i < ordered_layer_indices.len() {
            let Some(&first_idx) = ordered_layer_indices.get(i) else {
                break;
            };
            let Some(first_path) = layer.paths.get(first_idx) else {
                break;
            };
            if is_post_seam_reorderable(first_path) {
                let run_role = first_path.role;
                let run_obj = first_path.object_id;
                let run_fan = first_path.fan_percent;
                let run_z_key =
                    (round3(first_path.effective_z_top_mm(layer.z_top_mm)) * 1000.0).round() as i64;
                let mut end = i + 1;
                while let Some(&next_idx) = ordered_layer_indices.get(end)
                    && let Some(next_p) = layer.paths.get(next_idx)
                    && next_p.role == run_role
                    && next_p.object_id == run_obj
                    && next_p.fan_percent == run_fan
                    && (round3(next_p.effective_z_top_mm(layer.z_top_mm)) * 1000.0).round() as i64
                        == run_z_key
                    && is_post_seam_reorderable(next_p)
                {
                    end += 1;
                }
                let mut pending: Vec<usize> =
                    ordered_layer_indices.get(i..end).unwrap_or(&[]).to_vec();
                while !pending.is_empty() {
                    let mut best_pos = 0usize;
                    let mut best_d = f64::INFINITY;
                    let nx = *layer_state.cur_x;
                    let ny = *layer_state.cur_y;
                    for (pos, &p_idx) in pending.iter().enumerate() {
                        if let Some(cand) = layer.paths.get(p_idx)
                            && let (Some(&s), Some(&e)) = (cand.points.first(), cand.points.last())
                        {
                            let (sx, sy) = s.to_mm();
                            let (ex, ey) = e.to_mm();
                            let d = (sx - nx).hypot(sy - ny).min((ex - nx).hypot(ey - ny));
                            if d < best_d {
                                best_d = d;
                                best_pos = pos;
                            }
                        }
                    }
                    let chosen_idx = pending.swap_remove(best_pos);
                    if let Some(chosen_path) = layer.paths.get(chosen_idx) {
                        emit_single_layer_path(&mut layer_state, chosen_path, chosen_idx)?;
                    }
                }
                i = end;
            } else {
                emit_single_layer_path(&mut layer_state, first_path, first_idx)?;
                i += 1;
            }
        }

        if !cur_layer_seams.is_empty() {
            prev_layer_seams = cur_layer_seams;
        }

        if let Some(next_layer) = plate.layers.get(layer_seq_idx + 1)
            && !retracted
            && has_extruded
            && retract_len > 0.0
        {
            let seq_changing = plate.print_sequence == PrintSequence::ByObject
                && next_layer.object_id != current_seq_object_id;
            let has_layer_change_gcode = config
                .machine
                .layer_change_gcode
                .as_deref()
                .is_some_and(|s| !s.trim().is_empty());
            let triggers_z_event = sorted_z_events.iter().enumerate().any(|(ev_idx, ev)| {
                !z_event_fired.get(ev_idx).copied().unwrap_or(true)
                    && next_layer.z_top_mm + 1e-4 >= ev.z_mm
            });
            let needs_retract = if seq_changing || has_layer_change_gcode || triggers_z_event {
                true
            } else if let Some((next_role, next_xy, next_scarf)) =
                estimate_next_layer_first_start(next_layer, cur_x, cur_y, &prev_layer_seams, config)
            {
                let skip_infill = should_skip_infill_retraction(
                    config,
                    prev_role,
                    next_role,
                    &next_layer.slice_regions,
                    (cur_x, cur_y),
                    next_xy,
                );
                !skip_infill
                    && ((next_xy.0 - cur_x).hypot(next_xy.1 - cur_y)
                        > config.machine.min_travel_for_retract_mm
                        || next_scarf)
            } else {
                false
            };
            if needs_retract {
                perform_retract(
                    &mut out,
                    config,
                    &mut cur_x,
                    &mut cur_y,
                    &mut cur_z,
                    &mut cur_e,
                    &last_path_trail,
                    prev_role,
                    &layer.slice_regions,
                    retract_len,
                    retract_f,
                    &mut total_travel_mm,
                    &mut total_time_s,
                )?;
                retracted = true;
            }
        }

        if !config.machine.relative_extrusion && cur_e > 100.0 {
            writeln!(out, "G92 E0").map_err(|_| GcodeError::FormatError)?;
            cur_e = 0.0;
        }
        if layer_seq_idx == 0 {
            first_layer_time_s = total_time_s;
        }
        elapsed_est_s += layer.estimated_time_s.max(0.0);
    }

    if !retracted && has_extruded && retract_len > 0.0 {
        let last_regions = plate
            .layers
            .last()
            .map_or(&[][..], |l| l.slice_regions.as_slice());
        perform_retract(
            &mut out,
            config,
            &mut cur_x,
            &mut cur_y,
            &mut cur_z,
            &mut cur_e,
            &last_path_trail,
            prev_role,
            last_regions,
            retract_len,
            retract_f,
            &mut total_travel_mm,
            &mut total_time_s,
        )?;
    }

    if let Some(prev_id) = current_object_id.take()
        && let Some((_, prev_gid)) = object_table.get(&prev_id)
    {
        emit_object_end(&mut out, config.machine.flavor, prev_gid)?;
    }

    if config.machine.emit_progress_m73 {
        writeln!(out, "M73 P100 R0").map_err(|_| GcodeError::FormatError)?;
        if config.machine.flavor == GcodeFlavor::MarlinBuddy {
            writeln!(out, "M73 Q100 S0").map_err(|_| GcodeError::FormatError)?;
        }
    }

    writeln!(out, ";TYPE:Custom").map_err(|_| GcodeError::FormatError)?;
    if let Some(tpl) = &config.machine.end_gcode {
        let last_h = plate
            .layers
            .last()
            .map(|l| l.height_mm)
            .unwrap_or(config.process.layer_height_mm);
        let vars = make_template_vars(
            config,
            total_layers.saturating_sub(1),
            max_z,
            last_h,
            total_layers,
            max_z,
            &bounds,
        );
        let expanded = expand_gcode_template(tpl, &vars);
        push_template_block(&mut out, &expanded)?;
    } else {
        writeln!(out, "M107").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, "M104 S0").map_err(|_| GcodeError::FormatError)?;
        writeln!(out, "M140 S0").map_err(|_| GcodeError::FormatError)?;
        if config.filament.chamber_temp_c.is_some_and(|c| c > 0) {
            writeln!(out, "M141 S0").map_err(|_| GcodeError::FormatError)?;
        }
        if max_z > 0.0 {
            let park_z = (max_z + 5.0).min(config.machine.bed_height_mm);
            if park_z > cur_z + 1e-4 {
                writeln!(out, "G0 Z{park_z:.3} F{zhop_f:.0}")
                    .map_err(|_| GcodeError::FormatError)?;
            }
        }
        writeln!(out, "M84").map_err(|_| GcodeError::FormatError)?;
    }

    for fs in feature_stats.values_mut() {
        fs.estimated_time_s *= time_scale;
    }
    let total_vol = total_e_mm * fil_area;
    let total_weight = total_vol * 0.001 * config.filament.density_g_cm3;
    let calibrated_motion_time_s = total_time_s * time_scale;
    let calibrated_total_time_s = calibrated_motion_time_s + startup_overhead_s;
    let calibrated_first_layer_time_s = first_layer_time_s * time_scale;
    let silent_time_s = estimate_silent_time_s(calibrated_motion_time_s) + startup_overhead_s;
    let first_layer_silent_time_s = estimate_silent_time_s(calibrated_first_layer_time_s);
    let objects_info_json = format_objects_info_json(&plate.objects);

    if let Some(ref json) = objects_info_json {
        writeln!(out, "; objects_info = {json}").map_err(|_| GcodeError::FormatError)?;
    }
    writeln!(out, "; filament used [mm] = {total_e_mm:.2}").map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; filament used [cm3] = {:.2}", total_vol * 0.001)
        .map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; filament used [g] = {total_weight:.2}")
        .map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; total filament used [g] = {total_weight:.2}")
        .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; estimated printing time (normal mode) = {}",
        format_duration_hms(calibrated_total_time_s)
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; estimated printing time (silent mode) = {}",
        format_duration_hms(silent_time_s)
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; estimated first layer printing time (normal mode) = {}",
        format_duration_hms(calibrated_first_layer_time_s)
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; estimated first layer printing time (silent mode) = {}",
        format_duration_hms(first_layer_silent_time_s)
    )
    .map_err(|_| GcodeError::FormatError)?;
    if let Some(ft) = config
        .filament
        .filament_type
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        writeln!(out, "; filament_type = {ft}").map_err(|_| GcodeError::FormatError)?;
    }
    writeln!(
        out,
        "; nozzle_diameter = {}",
        format_compact_f64(config.machine.nozzle_diameter_mm)
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; nozzle_high_flow = {}",
        u8::from(config.machine.nozzle_high_flow)
    )
    .map_err(|_| GcodeError::FormatError)?;
    if let Some(pm) = config
        .machine
        .printer_model
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        writeln!(out, "; printer_model = {pm}").map_err(|_| GcodeError::FormatError)?;
    }
    writeln!(out, "; max_layer_z = {max_z:.2}").map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; bed_temperature = {}", config.filament.bed_temp_c)
        .map_err(|_| GcodeError::FormatError)?;
    writeln!(out, "; temperature = {}", config.filament.nozzle_temp_c)
        .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; layer_height = {}",
        format_compact_f64(config.process.layer_height_mm)
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; fill_density = {:.0}%",
        config.process.sparse_infill_density * 100.0
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; support_material = {}",
        u8::from(config.process.support.enabled)
    )
    .map_err(|_| GcodeError::FormatError)?;
    writeln!(
        out,
        "; ironing = {}",
        u8::from(config.process.ironing.mode != layercraft_config::IroningType::Off)
    )
    .map_err(|_| GcodeError::FormatError)?;

    Ok(GcodeOutput {
        gcode: out,
        stats: PrintStatistics {
            layer_count: total_layers,
            max_z_mm: max_z,
            filament_length_mm: total_e_mm,
            filament_volume_mm3: total_vol,
            filament_weight_g: total_weight,
            travel_distance_mm: total_travel_mm,
            estimated_time_s: calibrated_total_time_s,
            features: feature_stats,
            first_layer_time_s: calibrated_first_layer_time_s,
            startup_overhead_s,
            objects_info_json,
        },
    })
}

pub(crate) fn format_compact_f64(val: f64) -> String {
    let s = format!("{val:.3}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" || trimmed.is_empty() {
        "0".to_owned()
    } else {
        trimmed.to_owned()
    }
}

pub(crate) fn estimate_silent_time_s(normal_time_s: f64) -> f64 {
    if normal_time_s > 0.0 {
        (normal_time_s * 1.05).max(normal_time_s + 1.0)
    } else {
        0.0
    }
}

fn push_json_escaped(out: &mut String, s: &str) {
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c.is_control() => out.push(' '),
            c => out.push(c),
        }
    }
}

fn format_objects_info_json(objects: &[SlicedObjectInfo]) -> Option<String> {
    if objects.is_empty() {
        return None;
    }
    let mut s = String::from("{\"objects\":[");
    for (oi, obj) in objects.iter().enumerate() {
        if oi > 0 {
            s.push(',');
        }
        s.push_str("{\"name\":\"");
        push_json_escaped(&mut s, &obj.gcode_id);
        s.push_str("\",\"polygon\":[");
        for (pi, [px, py]) in obj.polygon_xy_mm.iter().enumerate() {
            if pi > 0 {
                s.push(',');
            }
            let _ = write!(s, "[{px:.3},{py:.3}]");
        }
        s.push_str("]}");
    }
    s.push_str("]}");
    Some(s)
}

fn format_duration_hms(total_seconds: f64) -> String {
    let secs = total_seconds.max(0.0).round() as u64;
    let h = secs / 3600;
    let m = (secs % 3600) / 60;
    let s = secs % 60;
    if h > 0 {
        format!("{h}h {m}m {s}s")
    } else if m > 0 {
        format!("{m}m {s}s")
    } else {
        format!("{s}s")
    }
}

fn travel_stays_inside_same_island(
    regions: &[ExPolygon],
    from_mm: (f64, f64),
    to_mm: (f64, f64),
) -> bool {
    let len = (to_mm.0 - from_mm.0).hypot(to_mm.1 - from_mm.1);
    if len <= 1e-6 {
        return true;
    }
    let steps = ((len / 0.5).ceil() as usize).clamp(5, 64);
    for ex in regions {
        let Some(aabb) = ex.aabb() else {
            continue;
        };
        let (min_x, min_y) = aabb.min.to_mm();
        let (max_x, max_y) = aabb.max.to_mm();
        let margin = 0.5;
        let in_bb = |p: (f64, f64)| {
            p.0 >= min_x - margin
                && p.0 <= max_x + margin
                && p.1 >= min_y - margin
                && p.1 <= max_y + margin
        };
        if !in_bb(from_mm) || !in_bb(to_mm) {
            continue;
        }
        let mut all_inside = true;
        for i in 1..=steps {
            let t = (i as f64) / ((steps + 1) as f64);
            let mx = from_mm.0 + t * (to_mm.0 - from_mm.0);
            let my = from_mm.1 + t * (to_mm.1 - from_mm.1);
            let Ok(pt) = Point2::from_mm(mx, my) else {
                all_inside = false;
                break;
            };
            if !ex.contains_point(pt) {
                all_inside = false;
                break;
            }
        }
        if all_inside {
            return true;
        }
    }
    false
}

fn emit_e_mode(out: &mut String, relative: bool) -> Result<(), GcodeError> {
    if relative {
        writeln!(out, "M83 ; relative extrusion").map_err(|_| GcodeError::FormatError)
    } else {
        writeln!(out, "M82 ; absolute extrusion").map_err(|_| GcodeError::FormatError)
    }
}

fn emit_fan_command(out: &mut String, pct: u8) -> Result<(), GcodeError> {
    if pct == 0 {
        writeln!(out, "M107").map_err(|_| GcodeError::FormatError)
    } else {
        let pwm = ((pct as f64) * 255.0 / 100.0).round().clamp(0.0, 255.0) as u8;
        writeln!(out, "M106 S{pwm}").map_err(|_| GcodeError::FormatError)
    }
}

fn emit_object_start(
    out: &mut String,
    flavor: GcodeFlavor,
    idx: usize,
    gcode_id: &str,
) -> Result<(), GcodeError> {
    match flavor {
        GcodeFlavor::Klipper => writeln!(out, "EXCLUDE_OBJECT_START NAME={gcode_id}"),
        GcodeFlavor::Marlin | GcodeFlavor::MarlinBuddy => writeln!(out, "M486 S{idx}"),
    }
    .map_err(|_| GcodeError::FormatError)
}

fn emit_object_end(
    out: &mut String,
    flavor: GcodeFlavor,
    gcode_id: &str,
) -> Result<(), GcodeError> {
    match flavor {
        GcodeFlavor::Klipper => writeln!(out, "EXCLUDE_OBJECT_END NAME={gcode_id}"),
        GcodeFlavor::Marlin | GcodeFlavor::MarlinBuddy => writeln!(out, "M486 S-1"),
    }
    .map_err(|_| GcodeError::FormatError)
}

const RETRACT_BEFORE_WIPE_RATIO: f64 = 0.70;
const MAX_WIPE_SPEED_MM_S: f64 = 80.0;
const SCARF_PHASE_C_MIN_FLOW_FRAC: f64 = 0.12;
const SPIRAL_Z_HOP_RADIUS_MM: f64 = 0.5;
const SPIRAL_Z_HOP_SEGMENTS: usize = 8;
const SLOPE_Z_HOP_MAX_LEN_MM: f64 = 4.0;
const SLOPE_Z_HOP_MIN_FIRST_SEG_MM: f64 = 0.1;
const TRAVEL_HEIGHTFIELD_CLEARANCE_MM: f64 = 0.4;

fn is_internal_infill(role: ExtrusionRole) -> bool {
    matches!(
        role,
        ExtrusionRole::SparseInfill
            | ExtrusionRole::InternalSolidInfill
            | ExtrusionRole::InternalBridge
    )
}

fn should_skip_infill_retraction(
    config: &PrintConfig,
    prev_role: Option<ExtrusionRole>,
    next_role: ExtrusionRole,
    slice_regions: &[ExPolygon],
    from: (f64, f64),
    to: (f64, f64),
) -> bool {
    if !config.process.reduce_infill_retraction {
        return false;
    }
    if !prev_role.is_some_and(is_internal_infill) || !is_internal_infill(next_role) {
        return false;
    }
    let dist = (to.0 - from.0).hypot(to.1 - from.1);
    let max_d = config.process.reduce_infill_retraction_max_distance_mm;
    if max_d > 1e-6 && dist > max_d {
        return false;
    }
    travel_stays_inside_same_island(slice_regions, from, to)
}

fn coordinated_travel_feedrate_mm_s(
    xy_dist: f64,
    dz_abs: f64,
    max_xy_speed_mm_s: f64,
    max_z_speed_mm_s: f64,
    travel_accel: f64,
) -> (f64, f64) {
    let d3 = xy_dist.hypot(dz_abs);
    if d3 <= 1e-9 {
        return ((max_z_speed_mm_s * 60.0).floor().max(1.0), 0.0);
    }
    let xy_cap = if xy_dist > 1e-9 {
        max_xy_speed_mm_s * (d3 / xy_dist)
    } else {
        f64::INFINITY
    };
    let z_cap = if dz_abs > 1e-9 {
        max_z_speed_mm_s * (d3 / dz_abs)
    } else {
        f64::INFINITY
    };
    let v3d = xy_cap.min(z_cap).max(1e-3);
    let feed = (v3d * 60.0).floor().max(1.0);
    let actual_v3d = feed / 60.0;
    let vx = actual_v3d * (xy_dist / d3);
    let vz = actual_v3d * (dz_abs / d3);
    let t_xy = if xy_dist > 1e-9 {
        estimate_trapezoid_move_time_s(xy_dist, vx, travel_accel)
    } else {
        0.0
    };
    let t_z = if dz_abs > 1e-9 {
        estimate_trapezoid_move_time_s(dz_abs, vz, DEFAULT_Z_ACCEL_MM_S2)
    } else {
        0.0
    };
    (feed, t_xy.max(t_z))
}

fn emit_z_hop_lift(
    st: &mut LayerEmitState<'_>,
    sx: f64,
    sy: f64,
    combing_waypoints: Option<&[(f64, f64)]>,
) -> Result<(), GcodeError> {
    let config = st.config;
    let z_hop = config.machine.z_hop_mm;
    let hop_z = *st.cur_z + z_hop;
    let min_x = 0.5;
    let max_x = config.machine.bed_width_mm - 0.5;
    let min_y = 0.5;
    let max_y = config.machine.bed_depth_mm - 0.5;

    match config.machine.z_hop_type {
        ZHopType::Spiral if max_x - min_x >= 2.0 && max_y - min_y >= 2.0 && z_hop >= 0.02 => {
            let r = SPIRAL_Z_HOP_RADIUS_MM;
            let x0 = *st.cur_x;
            let y0 = *st.cur_y;
            let z0 = *st.cur_z;
            let dx_c = config.machine.bed_width_mm * 0.5 - x0;
            let dy_c = config.machine.bed_depth_mm * 0.5 - y0;
            let angle_to_center = if dx_c.hypot(dy_c) > 1e-6 {
                dy_c.atan2(dx_c)
            } else {
                0.0
            };
            let cx = (x0 + r * angle_to_center.cos()).clamp(min_x + r, max_x - r);
            let cy = (y0 + r * angle_to_center.sin()).clamp(min_y + r, max_y - r);
            let start_angle = (y0 - cy).atan2(x0 - cx);

            for step in 1..=SPIRAL_Z_HOP_SEGMENTS {
                let frac = step as f64 / SPIRAL_Z_HOP_SEGMENTS as f64;
                let theta = start_angle + TAU * frac;
                let wx = round3((cx + r * theta.cos()).clamp(min_x, max_x));
                let wy = round3((cy + r * theta.sin()).clamp(min_y, max_y));
                let wz = if step == SPIRAL_Z_HOP_SEGMENTS {
                    hop_z
                } else {
                    round3(z0 + z_hop * frac)
                };
                let xy_d = (wx - *st.cur_x).hypot(wy - *st.cur_y);
                let dz = (wz - *st.cur_z).abs();
                let (feed, dt) = coordinated_travel_feedrate_mm_s(
                    xy_d,
                    dz,
                    config.machine.travel_speed_mm_s,
                    config.machine.z_hop_speed_mm_s,
                    st.travel_accel,
                );
                writeln!(st.out, "G0 X{wx:.3} Y{wy:.3} Z{wz:.3} F{feed:.0}")
                    .map_err(|_| GcodeError::FormatError)?;
                *st.total_travel_mm += xy_d;
                *st.total_time_s += dt;
                *st.cur_x = wx;
                *st.cur_y = wy;
                *st.cur_z = wz;
            }
            *st.z_hopped = true;
            return Ok(());
        }
        ZHopType::Slope if max_x > min_x && max_y > min_y => {
            let first_target = combing_waypoints
                .unwrap_or(&[])
                .iter()
                .copied()
                .map(|(wx, wy)| (round3(wx), round3(wy)))
                .find(|&(wx, wy)| (wx - *st.cur_x).hypot(wy - *st.cur_y) > 1e-4)
                .unwrap_or((sx, sy));
            let first_seg_dist = (first_target.0 - *st.cur_x).hypot(first_target.1 - *st.cur_y);
            if first_seg_dist > SLOPE_Z_HOP_MIN_FIRST_SEG_MM {
                let ramp_dist = (z_hop * 5.0)
                    .clamp(1.0, SLOPE_Z_HOP_MAX_LEN_MM)
                    .min(first_seg_dist);
                let frac = (ramp_dist / first_seg_dist).clamp(0.0, 1.0);
                let raw_rx = (*st.cur_x + (first_target.0 - *st.cur_x) * frac).clamp(min_x, max_x);
                let raw_ry = (*st.cur_y + (first_target.1 - *st.cur_y) * frac).clamp(min_y, max_y);
                let reaches_exact_dest = combing_waypoints.is_none()
                    && (frac - 1.0).abs() < 1e-9
                    && (raw_rx - sx).abs() < 1e-6
                    && (raw_ry - sy).abs() < 1e-6;
                let (rx, ry) = if reaches_exact_dest {
                    (sx, sy)
                } else {
                    (round3(raw_rx), round3(raw_ry))
                };
                let xy_d = (rx - *st.cur_x).hypot(ry - *st.cur_y);
                if xy_d > SLOPE_Z_HOP_MIN_FIRST_SEG_MM {
                    let (feed, dt) = coordinated_travel_feedrate_mm_s(
                        xy_d,
                        z_hop,
                        config.machine.travel_speed_mm_s,
                        config.machine.z_hop_speed_mm_s,
                        st.travel_accel,
                    );
                    writeln!(st.out, "G0 X{rx:.3} Y{ry:.3} Z{hop_z:.3} F{feed:.0}")
                        .map_err(|_| GcodeError::FormatError)?;
                    *st.total_travel_mm += xy_d;
                    *st.total_time_s += dt;
                    *st.cur_x = rx;
                    *st.cur_y = ry;
                    *st.cur_z = hop_z;
                    *st.z_hopped = true;
                    return Ok(());
                }
            }
        }
        _ => {}
    }

    writeln!(st.out, "G0 Z{hop_z:.3} F{:.0}", st.zhop_f).map_err(|_| GcodeError::FormatError)?;
    *st.total_time_s += estimate_trapezoid_move_time_s(
        z_hop,
        config.machine.z_hop_speed_mm_s,
        DEFAULT_Z_ACCEL_MM_S2,
    );
    *st.cur_z = hop_z;
    *st.z_hopped = true;
    Ok(())
}

fn is_post_seam_reorderable(path: &ExtrusionPath) -> bool {
    !path.closed
        && matches!(
            path.role,
            ExtrusionRole::SparseInfill
                | ExtrusionRole::InternalSolidInfill
                | ExtrusionRole::Bridge
                | ExtrusionRole::InternalBridge
                | ExtrusionRole::Support
                | ExtrusionRole::SupportInterface
                | ExtrusionRole::Raft
        )
}

struct OrientedPtsMm {
    start_xy: (f64, f64),
    pts_mm: Vec<(f64, f64)>,
}

fn build_oriented_pts_mm(ordered: &[Point2], closed: bool) -> Option<OrientedPtsMm> {
    let &first_pt = ordered.first()?;
    let iter_pts: Vec<Point2> = if closed {
        ordered
            .iter()
            .copied()
            .skip(1)
            .chain(std::iter::once(first_pt))
            .collect()
    } else {
        ordered.iter().copied().skip(1).collect()
    };
    if !has_nonzero_segment(first_pt, &iter_pts) {
        return None;
    }
    let (sx_raw, sy_raw) = first_pt.to_mm();
    let (sx, sy) = (round3(sx_raw), round3(sy_raw));
    let mut pts_mm = Vec::with_capacity(iter_pts.len() + 1);
    pts_mm.push((sx, sy));
    for pt in &iter_pts {
        pts_mm.push(pt.to_mm());
    }
    Some(OrientedPtsMm {
        start_xy: (sx, sy),
        pts_mm,
    })
}

fn compute_scarf_plan(
    layer_idx: usize,
    z_top_mm: f64,
    path: &ExtrusionPath,
    pts_mm: &[(f64, f64)],
    widths: &[f64],
    config: &PrintConfig,
) -> Option<(ScarfSubdivision, f64, f64)> {
    let is_varying_w = widths.len() >= 2 && {
        let min_w = widths.iter().copied().fold(f64::INFINITY, f64::min);
        let max_w = widths.iter().copied().fold(0.0, f64::max);
        max_w - min_w > 1e-4
    };
    let total_loop_len: f64 = pts_mm
        .windows(2)
        .filter_map(|w| Some((w.first()?, w.get(1)?)))
        .map(|(a, b)| (b.0 - a.0).hypot(b.1 - a.1))
        .sum();
    let scarf = &config.process.scarf_seam;
    let use_scarf = scarf.enabled
        && layer_idx > 0
        && path.closed
        && path.role == ExtrusionRole::OuterWall
        && !path.has_non_planar_z()
        && !is_varying_w
        && total_loop_len >= scarf.min_length_mm;
    if !use_scarf {
        return None;
    }
    let target_len = if scarf.entire_loop {
        total_loop_len
    } else {
        scarf.length_mm.min(0.45 * total_loop_len)
    };
    if target_len < 1.0 {
        return None;
    }
    subdivide_loop_for_scarf(pts_mm, target_len, scarf.steps as usize).map(|sub| {
        let z_base = z_top_mm - path.height_mm;
        let z_start = z_base + scarf.start_height_ratio * path.height_mm;
        (sub, target_len, z_start)
    })
}

fn path_start_with_scarf(
    layer: &SlicedLayer,
    path: &ExtrusionPath,
    path_idx: usize,
    cur_x: f64,
    cur_y: f64,
    prev_layer_seams: &[(f64, f64)],
    config: &PrintConfig,
) -> Option<(ExtrusionRole, (f64, f64), bool)> {
    if path.points.len() < 2 {
        return None;
    }
    let (ordered, ordered_widths) = orient_path_for_seam(
        path,
        layer.index,
        path_idx,
        cur_x,
        cur_y,
        prev_layer_seams,
        config,
    );
    let oriented = build_oriented_pts_mm(&ordered, path.closed)?;
    let uses_scarf = compute_scarf_plan(
        layer.index,
        layer.z_top_mm,
        path,
        &oriented.pts_mm,
        &ordered_widths,
        config,
    )
    .is_some();
    Some((path.role, oriented.start_xy, uses_scarf))
}

fn estimate_next_layer_first_start(
    next_layer: &SlicedLayer,
    cur_x: f64,
    cur_y: f64,
    prev_layer_seams: &[(f64, f64)],
    config: &PrintConfig,
) -> Option<(ExtrusionRole, (f64, f64), bool)> {
    let mut i = 0usize;
    while let Some(first_path) = next_layer.paths.get(i) {
        if is_post_seam_reorderable(first_path) {
            let run_role = first_path.role;
            let run_obj = first_path.object_id;
            let run_fan = first_path.fan_percent;
            let mut end = i + 1;
            while let Some(next_p) = next_layer.paths.get(end)
                && next_p.role == run_role
                && next_p.object_id == run_obj
                && next_p.fan_percent == run_fan
                && is_post_seam_reorderable(next_p)
            {
                end += 1;
            }
            let mut best: Option<(usize, &ExtrusionPath, f64)> = None;
            for p_idx in i..end {
                let Some(cand) = next_layer.paths.get(p_idx) else {
                    continue;
                };
                if path_start_with_scarf(
                    next_layer,
                    cand,
                    p_idx,
                    cur_x,
                    cur_y,
                    prev_layer_seams,
                    config,
                )
                .is_none()
                {
                    continue;
                }
                if let (Some(&s), Some(&e)) = (cand.points.first(), cand.points.last()) {
                    let (sx, sy) = s.to_mm();
                    let (ex, ey) = e.to_mm();
                    let d = (sx - cur_x)
                        .hypot(sy - cur_y)
                        .min((ex - cur_x).hypot(ey - cur_y));
                    if best.is_none_or(|(_, _, bd)| d < bd) {
                        best = Some((p_idx, cand, d));
                    }
                }
            }
            if let Some((chosen_idx, chosen_path, _)) = best {
                return path_start_with_scarf(
                    next_layer,
                    chosen_path,
                    chosen_idx,
                    cur_x,
                    cur_y,
                    prev_layer_seams,
                    config,
                );
            }
            i = end;
        } else {
            if let Some(res) = path_start_with_scarf(
                next_layer,
                first_path,
                i,
                cur_x,
                cur_y,
                prev_layer_seams,
                config,
            ) {
                return Some(res);
            }
            i += 1;
        }
    }
    None
}

struct LayerEmitState<'a> {
    out: &'a mut String,
    config: &'a PrintConfig,
    layer: &'a SlicedLayer,
    is_non_planar_layer: bool,
    combing: Option<&'a CombingLayer>,
    heightfield: &'a mut PrintedHeightfield,
    travel_env: &'a ToolheadEnvelope,
    travel_f: f64,
    retract_len: f64,
    retract_f: f64,
    zhop_f: f64,
    travel_accel: f64,
    cur_x: &'a mut f64,
    cur_y: &'a mut f64,
    cur_z: &'a mut f64,
    cur_e: &'a mut f64,
    retracted: &'a mut bool,
    z_hopped: &'a mut bool,
    has_extruded: &'a mut bool,
    total_e_mm: &'a mut f64,
    total_travel_mm: &'a mut f64,
    total_time_s: &'a mut f64,
    current_accel_mm_s2: &'a mut Option<f64>,
    feature_stats: &'a mut BTreeMap<String, FeatureStats>,
    current_role: &'a mut Option<ExtrusionRole>,
    prev_role: &'a mut Option<ExtrusionRole>,
    current_fan_percent: &'a mut Option<u8>,
    current_object_id: &'a mut Option<u64>,
    object_table: &'a HashMap<u64, (usize, String)>,
    cur_layer_seams: &'a mut Vec<(f64, f64)>,
    prev_layer_seams: &'a [(f64, f64)],
    last_path_trail: &'a mut Vec<(f64, f64, f64)>,
    fil_area: f64,
}

fn expand_closed_scalar(vals: &[f64], expected_len: usize, closed: bool) -> Vec<f64> {
    if vals.is_empty() || vals.len() != expected_len {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(vals.len() + usize::from(closed));
    out.extend_from_slice(vals);
    if closed && let Some(&first) = vals.first() {
        out.push(first);
    }
    out
}

fn emit_single_layer_path(
    st: &mut LayerEmitState<'_>,
    path: &ExtrusionPath,
    path_idx: usize,
) -> Result<(), GcodeError> {
    if path.points.len() < 2 {
        return Ok(());
    }
    let config = st.config;
    let layer = st.layer;
    let is_non_planar = path.has_non_planar_z();

    let OrientedPath3d {
        points: ordered,
        widths: ordered_widths,
        zs: ordered_zs,
        heights: ordered_heights,
    } = orient_path_3d_for_seam(
        path,
        layer.index,
        path_idx,
        *st.cur_x,
        *st.cur_y,
        st.prev_layer_seams,
        config,
    );
    if is_non_planar && ordered_zs.iter().any(|z| !z.is_finite()) {
        return Err(GcodeError::InvalidParameter("point_z_mm"));
    }
    let Some(OrientedPtsMm {
        start_xy: (sx, sy),
        pts_mm,
    }) = build_oriented_pts_mm(&ordered, path.closed)
    else {
        return Ok(());
    };

    let widths_mm = expand_closed_scalar(&ordered_widths, ordered.len(), path.closed);
    let zs_mm: Vec<f64> = if is_non_planar {
        expand_closed_scalar(&ordered_zs, ordered.len(), path.closed)
            .into_iter()
            .map(round3)
            .collect()
    } else {
        Vec::new()
    };
    let heights_mm = expand_closed_scalar(&ordered_heights, ordered.len(), path.closed);
    if heights_mm.iter().any(|h| !h.is_finite() || *h <= 0.0) {
        return Err(GcodeError::InvalidParameter("point_heights_mm"));
    }

    if !st.object_table.is_empty() && *st.current_object_id != path.object_id {
        if let Some(prev_id) = *st.current_object_id
            && let Some((_, prev_gid)) = st.object_table.get(&prev_id)
        {
            emit_object_end(st.out, config.machine.flavor, prev_gid)?;
        }
        if let Some(new_id) = path.object_id
            && let Some(&(idx, ref gid)) = st.object_table.get(&new_id)
        {
            emit_object_start(st.out, config.machine.flavor, idx, gid)?;
        }
        *st.current_object_id = path.object_id;
    }

    let desired_fan = path.fan_percent.unwrap_or(layer.fan_percent);
    if *st.current_fan_percent != Some(desired_fan) {
        emit_fan_command(st.out, desired_fan)?;
        *st.current_fan_percent = Some(desired_fan);
    }

    if *st.current_role != Some(path.role) {
        writeln!(st.out, ";TYPE:{}", path.role.label()).map_err(|_| GcodeError::FormatError)?;
        *st.current_role = Some(path.role);
    }

    let desired_accel = if layer.index == 0 {
        config
            .process
            .first_layer_acceleration_mm_s2
            .or(config.process.default_acceleration_mm_s2)
    } else {
        match path.role {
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
    if let Some(accel) = desired_accel
        && st
            .current_accel_mm_s2
            .is_none_or(|prev| (prev - accel).abs() > 0.5)
    {
        match config.machine.flavor {
            GcodeFlavor::Klipper => {
                writeln!(st.out, "SET_VELOCITY_LIMIT ACCEL={accel:.0}")
                    .map_err(|_| GcodeError::FormatError)?;
            }
            GcodeFlavor::Marlin | GcodeFlavor::MarlinBuddy => {
                if let Some(ta) = config.process.travel_acceleration_mm_s2 {
                    writeln!(st.out, "M204 P{accel:.0} T{ta:.0}")
                        .map_err(|_| GcodeError::FormatError)?;
                } else {
                    writeln!(st.out, "M204 P{accel:.0}").map_err(|_| GcodeError::FormatError)?;
                }
            }
        }
        *st.current_accel_mm_s2 = Some(accel);
    }

    if path.closed && path.role == ExtrusionRole::OuterWall {
        st.cur_layer_seams.push((sx, sy));
    }

    let scarf = &config.process.scarf_seam;
    let scarf_plan = compute_scarf_plan(
        layer.index,
        layer.z_top_mm,
        path,
        &pts_mm,
        &widths_mm,
        config,
    );

    let skip_infill_retract = should_skip_infill_retraction(
        config,
        *st.prev_role,
        path.role,
        &layer.slice_regions,
        (*st.cur_x, *st.cur_y),
        (sx, sy),
    );

    let start_z = if is_non_planar {
        zs_mm.first().copied().unwrap_or(layer.z_top_mm)
    } else {
        round3(path.effective_z_top_mm(layer.z_top_mm))
    };
    let landing_z = scarf_plan
        .as_ref()
        .map_or(start_z, |(_, _, z_start)| *z_start);

    let mut travel_dist = (sx - *st.cur_x).hypot(sy - *st.cur_y);
    if !skip_infill_retract
        && *st.has_extruded
        && (travel_dist > config.machine.min_travel_for_retract_mm || scarf_plan.is_some())
        && st.retract_len > 0.0
        && !*st.retracted
    {
        perform_retract(
            st.out,
            config,
            st.cur_x,
            st.cur_y,
            st.cur_z,
            st.cur_e,
            st.last_path_trail,
            *st.prev_role,
            &layer.slice_regions,
            st.retract_len,
            st.retract_f,
            st.total_travel_mm,
            st.total_time_s,
        )?;
        *st.retracted = true;
        travel_dist = (sx - *st.cur_x).hypot(sy - *st.cur_y);
    }

    let direct_glide_z = round3((*st.cur_z).max(landing_z));
    let short_unretracted_clear = !*st.retracted
        && !*st.z_hopped
        && travel_dist > 1e-4
        && travel_dist <= config.machine.min_travel_for_retract_mm
        && !st.heightfield.segment_hits_envelope(
            (*st.cur_x, *st.cur_y, direct_glide_z),
            (sx, sy, direct_glide_z),
            st.travel_env,
            0.05,
            true,
        );

    let combing_waypoints = if travel_dist > 1e-4 && !short_unretracted_clear {
        st.combing.and_then(|c| {
            c.plan_travel(
                (*st.cur_x, *st.cur_y),
                (sx, sy),
                config.process.avoid_crossing_perimeters_max_detour_mm,
            )
        })
    } else {
        None
    };

    let max_dep_z = st.heightfield.max_deposited_z();
    if travel_dist > 1e-4 {
        if short_unretracted_clear {
            if direct_glide_z > *st.cur_z + 1e-4 {
                writeln!(st.out, "G0 Z{direct_glide_z:.3} F{:.0}", st.zhop_f)
                    .map_err(|_| GcodeError::FormatError)?;
                *st.total_time_s += estimate_trapezoid_move_time_s(
                    direct_glide_z - *st.cur_z,
                    config.machine.z_hop_speed_mm_s,
                    DEFAULT_Z_ACCEL_MM_S2,
                );
                *st.cur_z = direct_glide_z;
            }
        } else {
            let mut travel_pts =
                Vec::with_capacity(combing_waypoints.as_ref().map_or(0, Vec::len) + 2);
            travel_pts.push((*st.cur_x, *st.cur_y));
            if let Some(ref wps) = combing_waypoints {
                for &(wx, wy) in wps {
                    travel_pts.push((round3(wx), round3(wy)));
                }
            }
            travel_pts.push((sx, sy));

            let z_min_end = (*st.cur_z).min(landing_z);
            let z_hop = config.machine.z_hop_mm.max(0.0);
            let hop_extra = if *st.retracted && !*st.z_hopped {
                z_hop
            } else {
                0.0
            };
            let req_z_opt = if max_dep_z > z_min_end + 0.02 {
                st.heightfield
                    .required_travel_z_along_polyline(&travel_pts, st.travel_env)
            } else {
                None
            };
            let req_safe_z = req_z_opt
                .map(|rz| rz + TRAVEL_HEIGHTFIELD_CLEARANCE_MM + hop_extra)
                .unwrap_or(0.0);
            let higher_geometry_exists =
                max_dep_z > *st.cur_z + 0.02 || req_safe_z > *st.cur_z + 1e-4;

            if higher_geometry_exists {
                let hop_z = round3(
                    (*st.cur_z + hop_extra)
                        .max(req_safe_z)
                        .min(config.machine.bed_height_mm),
                );
                if hop_z > *st.cur_z + 1e-4 {
                    writeln!(st.out, "G0 Z{hop_z:.3} F{:.0}", st.zhop_f)
                        .map_err(|_| GcodeError::FormatError)?;
                    *st.total_time_s += estimate_trapezoid_move_time_s(
                        hop_z - *st.cur_z,
                        config.machine.z_hop_speed_mm_s,
                        DEFAULT_Z_ACCEL_MM_S2,
                    );
                    *st.cur_z = hop_z;
                    *st.z_hopped = true;
                }
            } else if st.is_non_planar_layer {
                let hop_z = round3(
                    ((*st.cur_z).max(landing_z) + TRAVEL_HEIGHTFIELD_CLEARANCE_MM + hop_extra)
                        .min(config.machine.bed_height_mm),
                );
                if hop_z > *st.cur_z + 1e-4 {
                    writeln!(st.out, "G0 Z{hop_z:.3} F{:.0}", st.zhop_f)
                        .map_err(|_| GcodeError::FormatError)?;
                    *st.total_time_s += estimate_trapezoid_move_time_s(
                        hop_z - *st.cur_z,
                        config.machine.z_hop_speed_mm_s,
                        DEFAULT_Z_ACCEL_MM_S2,
                    );
                    *st.cur_z = hop_z;
                    *st.z_hopped = true;
                }
            } else if *st.retracted && z_hop > 0.0 && !*st.z_hopped {
                emit_z_hop_lift(st, sx, sy, combing_waypoints.as_deref())?;
                travel_dist = (sx - *st.cur_x).hypot(sy - *st.cur_y);
            }
        }
    } else if *st.retracted && config.machine.z_hop_mm > 0.0 && !*st.z_hopped {
        if st.is_non_planar_layer || max_dep_z > *st.cur_z + 0.02 {
            let hop_z = round3(
                (*st.cur_z + config.machine.z_hop_mm.max(0.0)).min(config.machine.bed_height_mm),
            );
            if hop_z > *st.cur_z + 1e-4 {
                writeln!(st.out, "G0 Z{hop_z:.3} F{:.0}", st.zhop_f)
                    .map_err(|_| GcodeError::FormatError)?;
                *st.total_time_s += estimate_trapezoid_move_time_s(
                    hop_z - *st.cur_z,
                    config.machine.z_hop_speed_mm_s,
                    DEFAULT_Z_ACCEL_MM_S2,
                );
                *st.cur_z = hop_z;
                *st.z_hopped = true;
            }
        } else {
            emit_z_hop_lift(st, sx, sy, combing_waypoints.as_deref())?;
            travel_dist = (sx - *st.cur_x).hypot(sy - *st.cur_y);
        }
    }

    if travel_dist > 1e-4 {
        if let Some(waypoints) = combing_waypoints {
            writeln!(st.out, ";COMBING_START").map_err(|_| GcodeError::FormatError)?;
            let mut combed_pts = Vec::with_capacity(waypoints.len() + 2);
            combed_pts.push((*st.cur_x, *st.cur_y));
            for (wx_raw, wy_raw) in waypoints {
                let (wx, wy) = (round3(wx_raw), round3(wy_raw));
                let step_d = (wx - *st.cur_x).hypot(wy - *st.cur_y);
                if step_d > 1e-4 {
                    writeln!(st.out, "G0 X{wx:.3} Y{wy:.3} F{:.0}", st.travel_f)
                        .map_err(|_| GcodeError::FormatError)?;
                    *st.total_travel_mm += step_d;
                    *st.cur_x = wx;
                    *st.cur_y = wy;
                    combed_pts.push((wx, wy));
                }
            }
            let rem_d = (sx - *st.cur_x).hypot(sy - *st.cur_y);
            if rem_d > 1e-4 {
                writeln!(st.out, "G0 X{sx:.3} Y{sy:.3} F{:.0}", st.travel_f)
                    .map_err(|_| GcodeError::FormatError)?;
                *st.total_travel_mm += rem_d;
                *st.cur_x = sx;
                *st.cur_y = sy;
                combed_pts.push((sx, sy));
            }
            let n_segs = combed_pts.len().saturating_sub(1);
            if n_segs > 0 {
                let speeds = vec![config.machine.travel_speed_mm_s; n_segs];
                *st.total_time_s += estimate_polyline_kinematic_time_s(
                    &combed_pts,
                    &speeds,
                    st.travel_accel,
                    DEFAULT_JUNCTION_DEVIATION_MM,
                );
            }
            writeln!(st.out, ";COMBING_END").map_err(|_| GcodeError::FormatError)?;
        } else {
            writeln!(st.out, "G0 X{sx:.3} Y{sy:.3} F{:.0}", st.travel_f)
                .map_err(|_| GcodeError::FormatError)?;
            *st.total_travel_mm += travel_dist;
            *st.total_time_s += estimate_trapezoid_move_time_s(
                travel_dist,
                config.machine.travel_speed_mm_s,
                st.travel_accel,
            );
            *st.cur_x = sx;
            *st.cur_y = sy;
        }
    }

    let mut scarf_started = false;
    if *st.z_hopped || (*st.cur_z - landing_z).abs() > 1e-4 {
        if scarf_plan.is_some() {
            writeln!(st.out, ";SCARF_START").map_err(|_| GcodeError::FormatError)?;
            scarf_started = true;
        }
        writeln!(st.out, "G0 Z{landing_z:.3} F{:.0}", st.zhop_f)
            .map_err(|_| GcodeError::FormatError)?;
        *st.total_time_s += estimate_trapezoid_move_time_s(
            (*st.cur_z - landing_z).abs(),
            config.machine.z_hop_speed_mm_s,
            DEFAULT_Z_ACCEL_MM_S2,
        );
        *st.cur_z = landing_z;
        *st.z_hopped = false;
    }

    if *st.retracted && st.retract_len > 0.0 {
        emit_e_move(
            st.out,
            config.machine.relative_extrusion,
            st.cur_e,
            st.retract_len,
            st.retract_f,
        )?;
        *st.retracted = false;
        *st.total_time_s += estimate_trapezoid_move_time_s(
            st.retract_len,
            config.machine.retraction_speed_mm_s,
            DEFAULT_EXTRUSION_ACCEL_MM_S2,
        );
    }

    let eff_flow = (path.flow_ratio * config.filament.flow_ratio).max(0.001);
    let bead_area = bead_area_mm2(path.width_mm, path.height_mm) * eff_flow;
    let eff_speed = if bead_area > 1e-9 {
        path.speed_mm_s
            .min(config.filament.max_volumetric_speed_mm3_s / bead_area)
    } else {
        path.speed_mm_s
    }
    .max(1e-3);
    let feed = (eff_speed * 60.0).floor().max(1.0);
    let actual_speed = feed / 60.0;

    let f_entry = st
        .feature_stats
        .entry(path.role.label().to_owned())
        .or_default();

    let mut path_trail = Vec::with_capacity(pts_mm.len() + 1);
    path_trail.push((*st.cur_x, *st.cur_y, *st.cur_z));

    let role_accel = effective_role_accel_mm_s2(layer.index, path.role, config);
    let mut emitted_pts = Vec::with_capacity(pts_mm.len() + 4);
    emitted_pts.push((*st.cur_x, *st.cur_y));
    let emitted_speeds = Vec::with_capacity(pts_mm.len() + 4);

    let mut emit_ctx = PathEmitCtx {
        out: st.out,
        cur_x: st.cur_x,
        cur_y: st.cur_y,
        cur_z: st.cur_z,
        cur_e: st.cur_e,
        total_e_mm: st.total_e_mm,
        total_time_s: st.total_time_s,
        has_extruded: st.has_extruded,
        f_entry,
        path_trail: &mut path_trail,
        heightfield: st.heightfield,
        emitted_pts,
        emitted_speeds,
        accel_mm_s2: role_accel,
        relative_e: config.machine.relative_extrusion,
        fil_area: st.fil_area,
        fil_diam: config.filament.diameter_mm,
        density: config.filament.density_g_cm3,
        width_mm: path.width_mm,
        height_mm: path.height_mm,
        base_flow: eff_flow,
        base_speed_mm_s: path.speed_mm_s,
        max_vol_flow: config.filament.max_volumetric_speed_mm3_s,
        feed,
        actual_speed,
    };

    let mut scarf_done = false;
    if let Some((sub, target_len, z_start)) = scarf_plan {
        if !scarf_started {
            writeln!(emit_ctx.out, ";SCARF_START").map_err(|_| GcodeError::FormatError)?;
        }
        if (*emit_ctx.cur_z - z_start).abs() > 1e-4 {
            writeln!(emit_ctx.out, "G0 Z{z_start:.3} F{:.0}", st.zhop_f)
                .map_err(|_| GcodeError::FormatError)?;
            *emit_ctx.total_time_s += estimate_trapezoid_move_time_s(
                (*emit_ctx.cur_z - z_start).abs(),
                config.machine.z_hop_speed_mm_s,
                DEFAULT_Z_ACCEL_MM_S2,
            );
            *emit_ctx.cur_z = z_start;
        }

        // Phase A: ascending Z & flow ramp over [0..L].
        let mut ramp_z = z_start;
        for pair in sub.ramp_pts.windows(2) {
            let (Some(&(x0, y0, s0)), Some(&(x1, y1, s1))) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let seg_len = (x1 - x0).hypot(y1 - y0);
            if seg_len <= 1e-6 {
                continue;
            }
            let t_end = (s1 / target_len).clamp(0.0, 1.0);
            let t_mid = (0.5 * (s0 + s1) / target_len).clamp(0.0, 1.0);
            let z1 = z_start + t_end * (layer.z_top_mm - z_start);
            let frac_a = (scarf.start_height_ratio + t_mid * (1.0 - scarf.start_height_ratio))
                * scarf.flow_ratio;
            emit_ctx.emit_linear((x1, y1), seg_len, Some(z1), frac_a)?;
            ramp_z = z1;
        }
        if (ramp_z - layer.z_top_mm).abs() > 1e-4 {
            writeln!(emit_ctx.out, "G0 Z{:.3} F{:.0}", layer.z_top_mm, st.zhop_f)
                .map_err(|_| GcodeError::FormatError)?;
        }
        *emit_ctx.cur_z = layer.z_top_mm;

        // Phase B: constant-Z body over [L..P].
        if sub.body_pts.len() >= 2 {
            emit_ctx.emit_xy_sequence(&sub.body_pts, config)?;
        }

        // Phase C: complementary flow overlap at constant Z = layer.z_top_mm over [0..L].
        for pair in sub.ramp_pts.windows(2) {
            let (Some(&(x0, y0, s0)), Some(&(x1, y1, s1))) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let seg_len = (x1 - x0).hypot(y1 - y0);
            if seg_len <= 1e-6 {
                continue;
            }
            let t_mid = (0.5 * (s0 + s1) / target_len).clamp(0.0, 1.0);
            let height_frac = scarf.start_height_ratio + t_mid * (1.0 - scarf.start_height_ratio);
            let comp_frac = 1.0 - height_frac;
            if comp_frac < SCARF_PHASE_C_MIN_FLOW_FRAC {
                break;
            }
            let frac_c = (comp_frac * scarf.flow_ratio).max(0.0);
            emit_ctx.emit_linear((x1, y1), seg_len, None, frac_c)?;
        }
        writeln!(emit_ctx.out, ";SCARF_END").map_err(|_| GcodeError::FormatError)?;
        scarf_done = true;
    }

    if !scarf_done {
        if is_non_planar {
            emit_ctx.emit_3d_sequence(&pts_mm, &zs_mm, &widths_mm, &heights_mm)?;
        } else {
            emit_ctx.emit_xy_sequence_variable(&pts_mm, &widths_mm, config)?;
        }
    }
    emit_ctx.finish_kinematic_time();

    *st.last_path_trail = path_trail;
    *st.prev_role = Some(path.role);
    Ok(())
}

struct PathEmitCtx<'a> {
    out: &'a mut String,
    cur_x: &'a mut f64,
    cur_y: &'a mut f64,
    cur_z: &'a mut f64,
    cur_e: &'a mut f64,
    total_e_mm: &'a mut f64,
    total_time_s: &'a mut f64,
    has_extruded: &'a mut bool,
    f_entry: &'a mut FeatureStats,
    path_trail: &'a mut Vec<(f64, f64, f64)>,
    heightfield: &'a mut PrintedHeightfield,
    emitted_pts: Vec<(f64, f64)>,
    emitted_speeds: Vec<f64>,
    accel_mm_s2: f64,
    relative_e: bool,
    fil_area: f64,
    fil_diam: f64,
    density: f64,
    width_mm: f64,
    height_mm: f64,
    base_flow: f64,
    base_speed_mm_s: f64,
    max_vol_flow: f64,
    feed: f64,
    actual_speed: f64,
}

impl PathEmitCtx<'_> {
    fn compute_segment_feed(&self, width_mm: f64) -> (f64, f64) {
        self.compute_segment_feed_with_height(width_mm, self.height_mm)
    }

    fn compute_segment_feed_with_height(&self, width_mm: f64, height_mm: f64) -> (f64, f64) {
        let area = bead_area_mm2(width_mm, height_mm) * self.base_flow;
        let eff_speed =
            if area > 1e-9 && self.max_vol_flow.is_finite() && self.max_vol_flow > 0.0 {
                self.base_speed_mm_s.min(self.max_vol_flow / area)
            } else {
                self.base_speed_mm_s
            }
            .max(1e-3);
        let feed = (eff_speed * 60.0).floor().max(1.0);
        (feed, feed / 60.0)
    }

    fn account_segment(&mut self, len_mm: f64, flow_mult: f64) -> f64 {
        let width_mm = self.width_mm;
        let height_mm = self.height_mm;
        self.account_segment_with_dims(len_mm, width_mm, height_mm, flow_mult)
    }

    fn account_segment_with_dims(
        &mut self,
        len_mm: f64,
        width_mm: f64,
        height_mm: f64,
        flow_mult: f64,
    ) -> f64 {
        let de = extrusion_delta_mm(len_mm, width_mm, height_mm, self.fil_diam)
            * self.base_flow
            * flow_mult;
        let vol = de * self.fil_area;
        *self.total_e_mm += de;
        self.f_entry.volume_mm3 += vol;
        self.f_entry.weight_g += vol * 0.001 * self.density;
        *self.has_extruded = true;
        de
    }

    fn finish_kinematic_time(&mut self) {
        let dt = estimate_polyline_kinematic_time_s(
            &self.emitted_pts,
            &self.emitted_speeds,
            self.accel_mm_s2,
            DEFAULT_JUNCTION_DEVIATION_MM,
        );
        *self.total_time_s += dt;
        self.f_entry.estimated_time_s += dt;
    }

    fn emit_linear(
        &mut self,
        to: (f64, f64),
        _len_mm: f64,
        z_override: Option<f64>,
        flow_mult: f64,
    ) -> Result<(), GcodeError> {
        let width_mm = self.width_mm;
        let feed = self.feed;
        let speed = self.actual_speed;
        self.emit_linear_with_width(to, _len_mm, width_mm, feed, speed, z_override, flow_mult)
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_linear_with_width(
        &mut self,
        to: (f64, f64),
        _len_mm: f64,
        width_mm: f64,
        feed: f64,
        speed_mm_s: f64,
        z_override: Option<f64>,
        flow_mult: f64,
    ) -> Result<(), GcodeError> {
        let qx0 = round3(*self.cur_x);
        let qy0 = round3(*self.cur_y);
        let qz0 = round3(*self.cur_z);
        let qx1 = round3(to.0);
        let qy1 = round3(to.1);
        let actual_len = (qx1 - qx0).hypot(qy1 - qy0);
        if actual_len <= 1e-6 && z_override.is_none() {
            return Ok(());
        }
        let de = self.account_segment_with_dims(actual_len, width_mm, self.height_mm, flow_mult);
        let e_val = next_e_val(self.relative_e, self.cur_e, de);
        let qz1 = if let Some(z) = z_override {
            let rz = round3(z);
            writeln!(
                self.out,
                "G1 X{qx1:.3} Y{qy1:.3} Z{z:.3} E{e_val:.5} F{feed:.0}"
            )
            .map_err(|_| GcodeError::FormatError)?;
            *self.cur_z = rz;
            rz
        } else {
            writeln!(self.out, "G1 X{qx1:.3} Y{qy1:.3} E{e_val:.5} F{feed:.0}")
                .map_err(|_| GcodeError::FormatError)?;
            qz0
        };
        self.heightfield
            .deposit_segment(qx0, qy0, qz0, qx1, qy1, qz1);
        *self.cur_x = qx1;
        *self.cur_y = qy1;
        self.path_trail.push((qx1, qy1, qz1));
        self.emitted_pts.push((qx1, qy1));
        self.emitted_speeds.push(speed_mm_s);
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_linear_3d(
        &mut self,
        to: (f64, f64),
        to_z: f64,
        width_mm: f64,
        height_mm: f64,
        feed: f64,
        speed_mm_s: f64,
        flow_mult: f64,
    ) -> Result<(), GcodeError> {
        let qx0 = round3(*self.cur_x);
        let qy0 = round3(*self.cur_y);
        let qz0 = round3(*self.cur_z);
        let qx1 = round3(to.0);
        let qy1 = round3(to.1);
        let qz1 = round3(to_z);
        let dx = qx1 - qx0;
        let dy = qy1 - qy0;
        let dz = qz1 - qz0;
        let xy_len = dx.hypot(dy);
        if xy_len <= 1e-6 && dz.abs() <= 1e-4 {
            return Ok(());
        }
        let len_3d = (dx * dx + dy * dy + dz * dz).sqrt();
        let de = self.account_segment_with_dims(len_3d, width_mm, height_mm, flow_mult);
        let e_val = next_e_val(self.relative_e, self.cur_e, de);
        if dz.abs() > 1e-4 {
            writeln!(
                self.out,
                "G1 X{qx1:.3} Y{qy1:.3} Z{qz1:.3} E{e_val:.5} F{feed:.0}"
            )
            .map_err(|_| GcodeError::FormatError)?;
            *self.cur_z = qz1;
        } else {
            writeln!(self.out, "G1 X{qx1:.3} Y{qy1:.3} E{e_val:.5} F{feed:.0}")
                .map_err(|_| GcodeError::FormatError)?;
        }
        self.heightfield
            .deposit_segment(qx0, qy0, qz0, qx1, qy1, qz1);
        *self.cur_x = qx1;
        *self.cur_y = qy1;
        self.path_trail.push((qx1, qy1, *self.cur_z));
        self.emitted_pts.push((qx1, qy1));
        self.emitted_speeds.push(speed_mm_s);
        Ok(())
    }

    fn emit_3d_sequence(
        &mut self,
        pts_mm: &[(f64, f64)],
        zs_mm: &[f64],
        widths_mm: &[f64],
        heights_mm: &[f64],
    ) -> Result<(), GcodeError> {
        let has_w = widths_mm.len() == pts_mm.len();
        let has_h = heights_mm.len() == pts_mm.len();
        for i in 0..pts_mm.len().saturating_sub(1) {
            let (Some(&a), Some(&b), Some(&z1)) =
                (pts_mm.get(i), pts_mm.get(i + 1), zs_mm.get(i + 1))
            else {
                continue;
            };
            let z0 = zs_mm.get(i).copied().unwrap_or(z1);
            let seg_len_3d = ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2) + (z1 - z0).powi(2)).sqrt();
            if seg_len_3d <= 1e-6 {
                continue;
            }
            let seg_w = if has_w {
                let (Some(&w0), Some(&w1)) = (widths_mm.get(i), widths_mm.get(i + 1)) else {
                    continue;
                };
                0.5 * (w0 + w1)
            } else {
                self.width_mm
            };
            let seg_h = if has_h {
                let (Some(&h0), Some(&h1)) = (heights_mm.get(i), heights_mm.get(i + 1)) else {
                    continue;
                };
                0.5 * (h0 + h1)
            } else {
                self.height_mm
            };
            let (feed, spd) = self.compute_segment_feed_with_height(seg_w, seg_h);
            self.emit_linear_3d(b, z1, seg_w, seg_h, feed, spd, 1.0)?;
        }
        Ok(())
    }

    fn emit_arc(
        &mut self,
        cw: bool,
        to: (f64, f64),
        center: (f64, f64),
        radius: f64,
        sweep_rad: f64,
        len_mm: f64,
    ) -> Result<(), GcodeError> {
        let from = (round3(*self.cur_x), round3(*self.cur_y));
        let cur_z = round3(*self.cur_z);
        let qx1 = round3(to.0);
        let qy1 = round3(to.1);
        let i_off = center.0 - from.0;
        let j_off = center.1 - from.1;
        let de = self.account_segment(len_mm, 1.0);
        let e_val = next_e_val(self.relative_e, self.cur_e, de);
        let cmd = if cw { "G2" } else { "G3" };
        writeln!(
            self.out,
            "{cmd} X{qx1:.3} Y{qy1:.3} I{i_off:.4} J{j_off:.4} E{e_val:.5} F{:.0}",
            self.feed
        )
        .map_err(|_| GcodeError::FormatError)?;
        let samples = arc::sample_arc_points(from, center, radius, cw, sweep_rad, 0.25);
        let mut prev_s = from;
        for &sp in &samples {
            self.heightfield
                .deposit_segment(prev_s.0, prev_s.1, cur_z, sp.0, sp.1, cur_z);
            self.emitted_pts.push(sp);
            self.emitted_speeds.push(self.actual_speed);
            self.path_trail.push((sp.0, sp.1, cur_z));
            prev_s = sp;
        }
        *self.cur_x = qx1;
        *self.cur_y = qy1;
        Ok(())
    }

    fn emit_xy_sequence_variable(
        &mut self,
        pts_mm: &[(f64, f64)],
        widths_mm: &[f64],
        config: &PrintConfig,
    ) -> Result<(), GcodeError> {
        let is_varying = widths_mm.len() == pts_mm.len() && widths_mm.len() >= 2 && {
            let min_w = widths_mm.iter().copied().fold(f64::INFINITY, f64::min);
            let max_w = widths_mm.iter().copied().fold(0.0, f64::max);
            max_w - min_w > 1e-4
        };
        if !is_varying {
            return self.emit_xy_sequence(pts_mm, config);
        }

        for i in 0..pts_mm.len().saturating_sub(1) {
            let (Some(&a), Some(&b), Some(&w0), Some(&w1)) = (
                pts_mm.get(i),
                pts_mm.get(i + 1),
                widths_mm.get(i),
                widths_mm.get(i + 1),
            ) else {
                continue;
            };
            let seg_len = (b.0 - a.0).hypot(b.1 - a.1);
            if seg_len <= 1e-6 {
                continue;
            }
            let seg_w = 0.5 * (w0 + w1);
            let (feed, spd) = self.compute_segment_feed(seg_w);
            self.emit_linear_with_width(b, seg_len, seg_w, feed, spd, None, 1.0)?;
        }
        Ok(())
    }

    fn emit_xy_sequence(
        &mut self,
        pts_mm: &[(f64, f64)],
        config: &PrintConfig,
    ) -> Result<(), GcodeError> {
        if config.process.arc_fitting {
            let cmds = arc::fit_polyline_arcs(pts_mm, config.process.arc_tolerance_mm);
            for cmd in cmds {
                match cmd {
                    MotionCmd::Line { to, len_mm } => {
                        self.emit_linear(to, len_mm, None, 1.0)?;
                    }
                    MotionCmd::Arc {
                        cw,
                        to,
                        center,
                        radius,
                        sweep_rad,
                        len_mm,
                    } => {
                        self.emit_arc(cw, to, center, radius, sweep_rad, len_mm)?;
                    }
                }
            }
            return Ok(());
        }
        for pair in pts_mm.windows(2) {
            let (Some(&a), Some(&b)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let seg_len = (b.0 - a.0).hypot(b.1 - a.1);
            if seg_len <= 1e-6 {
                continue;
            }
            self.emit_linear(b, seg_len, None, 1.0)?;
        }
        Ok(())
    }
}

fn sample_polyline_at_dist(pts: &[(f64, f64)], cum: &[f64], target_d: f64) -> Option<(f64, f64)> {
    let total = *cum.last()?;
    if target_d <= 0.0 {
        return pts.first().copied();
    }
    if target_d >= total {
        return pts.last().copied();
    }
    for k in 0..cum.len().saturating_sub(1) {
        let (Some(&d0), Some(&d1), Some(&p0), Some(&p1)) =
            (cum.get(k), cum.get(k + 1), pts.get(k), pts.get(k + 1))
        else {
            continue;
        };
        if target_d <= d1 + 1e-9 && d1 > d0 + 1e-9 {
            let t = ((target_d - d0) / (d1 - d0)).clamp(0.0, 1.0);
            return Some((p0.0 + t * (p1.0 - p0.0), p0.1 + t * (p1.1 - p0.1)));
        }
    }
    pts.last().copied()
}

struct ScarfSubdivision {
    ramp_pts: Vec<(f64, f64, f64)>,
    body_pts: Vec<(f64, f64)>,
}

fn subdivide_loop_for_scarf(
    points_mm: &[(f64, f64)],
    scarf_len_mm: f64,
    steps: usize,
) -> Option<ScarfSubdivision> {
    if points_mm.len() < 4 || steps == 0 || scarf_len_mm <= 0.0 {
        return None;
    }
    let mut cum = Vec::with_capacity(points_mm.len());
    cum.push(0.0);
    let mut acc = 0.0;
    for pair in points_mm.windows(2) {
        let (Some(&a), Some(&b)) = (pair.first(), pair.get(1)) else {
            continue;
        };
        acc += (b.0 - a.0).hypot(b.1 - a.1);
        cum.push(acc);
    }
    let total_p = *cum.last()?;
    if total_p <= 1e-4 {
        return None;
    }
    let eff_len = scarf_len_mm.min(total_p);

    let mut dists = Vec::with_capacity(steps + cum.len() + 2);
    dists.push(0.0);
    for s in 1..steps {
        dists.push((s as f64 / steps as f64) * eff_len);
    }
    for &cd in &cum {
        if cd > 1e-4 && cd < eff_len - 1e-4 {
            dists.push(cd);
        }
    }
    dists.push(eff_len);
    dists.sort_by(f64::total_cmp);

    let mut clean_dists: Vec<f64> = Vec::with_capacity(dists.len());
    for d in dists {
        if let Some(&prev) = clean_dists.last()
            && (d - prev).abs() < 1e-4
        {
            continue;
        }
        clean_dists.push(d);
    }
    if let Some(last) = clean_dists.last_mut()
        && (*last - eff_len).abs() >= 1e-6
    {
        if eff_len - *last < 1e-4 {
            *last = eff_len;
        } else {
            clean_dists.push(eff_len);
        }
    }

    let mut ramp_pts = Vec::with_capacity(clean_dists.len());
    for s in clean_dists {
        let pt = sample_polyline_at_dist(points_mm, &cum, s)?;
        ramp_pts.push((pt.0, pt.1, s));
    }

    let mut body_pts = Vec::new();
    if eff_len < total_p - 1e-4 {
        let split_pt = sample_polyline_at_dist(points_mm, &cum, eff_len)?;
        body_pts.push(split_pt);
        for (&pt, &cd) in points_mm.iter().zip(cum.iter()) {
            if cd > eff_len + 1e-4 {
                body_pts.push(pt);
            }
        }
        if let Some(&end_pt) = points_mm.last()
            && body_pts
                .last()
                .is_some_and(|p| (p.0 - end_pt.0).hypot(p.1 - end_pt.1) > 1e-4)
        {
            body_pts.push(end_pt);
        }
    }

    Some(ScarfSubdivision { ramp_pts, body_pts })
}

#[inline]
fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() * 0.001;
    if r == 0.0 { 0.0 } else { r }
}

#[inline]
fn next_e_val(relative: bool, cur_e: &mut f64, delta_e: f64) -> f64 {
    if relative {
        delta_e
    } else {
        *cur_e += delta_e;
        *cur_e
    }
}

fn emit_e_move(
    out: &mut String,
    relative: bool,
    cur_e: &mut f64,
    delta_e: f64,
    feed_mm_min: f64,
) -> Result<(), GcodeError> {
    let e_val = next_e_val(relative, cur_e, delta_e);
    writeln!(out, "G1 E{e_val:.5} F{feed_mm_min:.0}").map_err(|_| GcodeError::FormatError)
}

fn has_nonzero_segment(first_pt: Point2, rest: &[Point2]) -> bool {
    let mut prev = first_pt.to_mm();
    for pt in rest {
        let cur = pt.to_mm();
        if (cur.0 - prev.0).hypot(cur.1 - prev.1) > 1e-6 {
            return true;
        }
        prev = cur;
    }
    false
}

fn collect_wipe_segments(
    trail: &[(f64, f64, f64)],
    max_dist_mm: f64,
) -> (Vec<(f64, f64, f64, f64)>, f64) {
    let mut segs = Vec::new();
    if trail.len() < 2 || max_dist_mm <= 1e-6 {
        return (segs, 0.0);
    }
    let mut remaining = max_dist_mm;
    let mut total_wiped = 0.0;
    let mut i = trail.len() - 1;
    while i > 0 && remaining > 1e-6 {
        let (Some(&cur), Some(&prev)) = (trail.get(i), trail.get(i - 1)) else {
            break;
        };
        let dx = prev.0 - cur.0;
        let dy = prev.1 - cur.1;
        let dz = prev.2 - cur.2;
        let len = dx.hypot(dy);
        if len > 1e-6 {
            if len <= remaining + 1e-6 {
                let take = len.min(remaining);
                segs.push((prev.0, prev.1, prev.2, len));
                remaining -= take;
                total_wiped += len;
            } else {
                let frac = remaining / len;
                let wx = cur.0 + dx * frac;
                let wy = cur.1 + dy * frac;
                let wz = cur.2 + dz * frac;
                segs.push((wx, wy, wz, remaining));
                total_wiped += remaining;
                remaining = 0.0;
            }
        }
        i -= 1;
    }
    (segs, total_wiped)
}

type WipePlan = (Vec<(f64, f64, f64, f64)>, f64);

fn build_inward_outer_wall_wipe(
    start_xyz: (f64, f64, f64),
    trail: &[(f64, f64, f64)],
    wipe_dist: f64,
    outer_wall_width_mm: f64,
    wipe_regions: &[ExPolygon],
) -> Option<WipePlan> {
    let start_xy = (start_xyz.0, start_xyz.1);
    let w = outer_wall_width_mm.max(0.2);
    let tuck_dist = (0.9 * w).clamp(0.25, 0.6);
    let probe_dist = (2.0 * w).clamp(0.6, 1.2);
    let (raw_segs, _) = collect_wipe_segments(trail, wipe_dist.max(0.5));
    let (rx0, ry0) = raw_segs.iter().find_map(|&(x, y, _, _)| {
        ((x - start_xy.0).hypot(y - start_xy.1) > 1e-6).then_some((x, y))
    })?;
    let dx0 = rx0 - start_xy.0;
    let dy0 = ry0 - start_xy.1;
    let len0 = dx0.hypot(dy0);
    if len0 <= 1e-6 {
        return None;
    }
    let (tx0, ty0) = (dx0 / len0, dy0 / len0);

    let normal_is_interior = |nx: f64, ny: f64| -> bool {
        let Ok(p_mid) = Point2::from_mm(
            start_xy.0 + 0.5 * tuck_dist * nx,
            start_xy.1 + 0.5 * tuck_dist * ny,
        ) else {
            return false;
        };
        let Ok(p_tuck) = Point2::from_mm(start_xy.0 + tuck_dist * nx, start_xy.1 + tuck_dist * ny)
        else {
            return false;
        };
        let Ok(p_probe) =
            Point2::from_mm(start_xy.0 + probe_dist * nx, start_xy.1 + probe_dist * ny)
        else {
            return false;
        };
        wipe_regions.iter().any(|ex| {
            ex.contains_point(p_mid) && ex.contains_point(p_tuck) && ex.contains_point(p_probe)
        })
    };

    let n_left0 = (-ty0, tx0);
    let n_right0 = (ty0, -tx0);
    let left_ok = normal_is_interior(n_left0.0, n_left0.1);
    let right_ok = normal_is_interior(n_right0.0, n_right0.1);
    if left_ok == right_ok {
        return None;
    }
    let use_left = left_ok;
    let (nx0, ny0) = if use_left { n_left0 } else { n_right0 };
    let q0 = (start_xy.0 + nx0 * tuck_dist, start_xy.1 + ny0 * tuck_dist);

    let mut out_segs = Vec::with_capacity(raw_segs.len() + 1);
    out_segs.push((q0.0, q0.1, start_xyz.2, tuck_dist));
    let mut total_wiped = tuck_dist;
    let mut rem_budget = (wipe_dist - tuck_dist).max(0.0);
    let mut prev_raw = start_xy;
    let mut prev_q = q0;

    for &(rx, ry, rz, _) in &raw_segs {
        if rem_budget <= 1e-6 {
            break;
        }
        let sdx = rx - prev_raw.0;
        let sdy = ry - prev_raw.1;
        let slen = sdx.hypot(sdy);
        if slen <= 1e-6 {
            prev_raw = (rx, ry);
            continue;
        }
        let (stx, sty) = (sdx / slen, sdy / slen);
        let (snx, sny) = if use_left { (-sty, stx) } else { (sty, -stx) };
        let mut qx = rx + snx * tuck_dist;
        let mut qy = ry + sny * tuck_dist;
        let mut q_len = (qx - prev_q.0).hypot(qy - prev_q.1);
        if q_len <= 1e-6 {
            prev_raw = (rx, ry);
            continue;
        }
        if q_len > rem_budget {
            let frac = rem_budget / q_len;
            qx = prev_q.0 + (qx - prev_q.0) * frac;
            qy = prev_q.1 + (qy - prev_q.1) * frac;
            q_len = rem_budget;
        }
        let Ok(p_mid) = Point2::from_mm(0.5 * (prev_q.0 + qx), 0.5 * (prev_q.1 + qy)) else {
            break;
        };
        let Ok(p_end) = Point2::from_mm(qx, qy) else {
            break;
        };
        if !wipe_regions
            .iter()
            .any(|ex| ex.contains_point(p_mid) && ex.contains_point(p_end))
        {
            break;
        }
        out_segs.push((qx, qy, rz, q_len));
        total_wiped += q_len;
        rem_budget -= q_len;
        prev_q = (qx, qy);
        prev_raw = (rx, ry);
    }

    Some((out_segs, total_wiped))
}

#[allow(clippy::too_many_arguments)]
fn perform_retract(
    out: &mut String,
    config: &PrintConfig,
    cur_x: &mut f64,
    cur_y: &mut f64,
    cur_z: &mut f64,
    cur_e: &mut f64,
    trail: &[(f64, f64, f64)],
    prev_role: Option<ExtrusionRole>,
    wipe_regions: &[ExPolygon],
    retract_len: f64,
    retract_f: f64,
    total_travel_mm: &mut f64,
    total_time_s: &mut f64,
) -> Result<(), GcodeError> {
    if config.machine.wipe_on_retract && config.machine.wipe_distance_mm > 0.0 {
        let wipe_dist = config.machine.wipe_distance_mm;
        let (wipe_segs, total_wiped) = if matches!(
            prev_role,
            Some(ExtrusionRole::OuterWall | ExtrusionRole::OverhangWall)
        ) && !wipe_regions.is_empty()
        {
            build_inward_outer_wall_wipe(
                (*cur_x, *cur_y, *cur_z),
                trail,
                wipe_dist,
                config.process.outer_wall_width_mm,
                wipe_regions,
            )
            .unwrap_or_else(|| collect_wipe_segments(trail, wipe_dist))
        } else {
            collect_wipe_segments(trail, wipe_dist)
        };
        if total_wiped > 1e-4 && !wipe_segs.is_empty() {
            writeln!(out, ";WIPE_START").map_err(|_| GcodeError::FormatError)?;
            let pre_retract_e = retract_len * RETRACT_BEFORE_WIPE_RATIO;
            if pre_retract_e > 1e-6 {
                emit_e_move(
                    out,
                    config.machine.relative_extrusion,
                    cur_e,
                    -pre_retract_e,
                    retract_f,
                )?;
                *total_time_s += estimate_trapezoid_move_time_s(
                    pre_retract_e,
                    config.machine.retraction_speed_mm_s,
                    DEFAULT_EXTRUSION_ACCEL_MM_S2,
                );
            }
            let rem_retract_e = retract_len - pre_retract_e;
            let wipe_e_total = if total_wiped >= wipe_dist - 1e-6 {
                rem_retract_e
            } else {
                rem_retract_e * (total_wiped / wipe_dist)
            };
            let wipe_speed = config
                .machine
                .travel_speed_mm_s
                .min(MAX_WIPE_SPEED_MM_S)
                .min(config.machine.retraction_speed_mm_s * (total_wiped / wipe_e_total.max(1e-6)))
                .max(1e-3);
            let wipe_f = (wipe_speed * 60.0).floor().max(1.0);
            let actual_wipe_speed = wipe_f / 60.0;
            let mut wipe_pts = Vec::with_capacity(wipe_segs.len() + 1);
            wipe_pts.push((*cur_x, *cur_y));
            let mut e_emitted = 0.0;
            for (idx, &(wx_raw, wy_raw, wz_raw, seg_len)) in wipe_segs.iter().enumerate() {
                let wx = round3(wx_raw);
                let wy = round3(wy_raw);
                let wz = round3(wz_raw);
                let step_mag = if idx + 1 == wipe_segs.len() {
                    wipe_e_total - e_emitted
                } else {
                    wipe_e_total * (seg_len / total_wiped)
                };
                e_emitted += step_mag;
                let e_val = next_e_val(config.machine.relative_extrusion, cur_e, -step_mag);
                if (wz - *cur_z).abs() > 1e-4 {
                    writeln!(
                        out,
                        "G1 X{wx:.3} Y{wy:.3} Z{wz:.3} E{e_val:.5} F{wipe_f:.0}"
                    )
                    .map_err(|_| GcodeError::FormatError)?;
                    *cur_z = wz;
                } else {
                    writeln!(out, "G1 X{wx:.3} Y{wy:.3} E{e_val:.5} F{wipe_f:.0}")
                        .map_err(|_| GcodeError::FormatError)?;
                }
                *cur_x = wx;
                *cur_y = wy;
                *total_travel_mm += seg_len;
                wipe_pts.push((wx, wy));
            }
            let wipe_speeds = vec![actual_wipe_speed; wipe_pts.len().saturating_sub(1)];
            *total_time_s += estimate_polyline_kinematic_time_s(
                &wipe_pts,
                &wipe_speeds,
                DEFAULT_EXTRUSION_ACCEL_MM_S2,
                DEFAULT_JUNCTION_DEVIATION_MM,
            );
            let in_place_e = rem_retract_e - wipe_e_total;
            if in_place_e > 1e-6 {
                emit_e_move(
                    out,
                    config.machine.relative_extrusion,
                    cur_e,
                    -in_place_e,
                    retract_f,
                )?;
                *total_time_s += estimate_trapezoid_move_time_s(
                    in_place_e,
                    config.machine.retraction_speed_mm_s,
                    DEFAULT_EXTRUSION_ACCEL_MM_S2,
                );
            }
            writeln!(out, ";WIPE_END").map_err(|_| GcodeError::FormatError)?;
            return Ok(());
        }
    }

    emit_e_move(
        out,
        config.machine.relative_extrusion,
        cur_e,
        -retract_len,
        retract_f,
    )?;
    *total_time_s += estimate_trapezoid_move_time_s(
        retract_len,
        config.machine.retraction_speed_mm_s,
        DEFAULT_EXTRUSION_ACCEL_MM_S2,
    );
    Ok(())
}

fn rotate_closed_slice<T: Copy>(items: &[T], start_idx: usize) -> Vec<T> {
    let n = items.len();
    let mut rotated = Vec::with_capacity(n);
    rotated.extend(items.iter().skip(start_idx).copied());
    rotated.extend(items.iter().take(start_idx).copied());
    rotated
}

struct OrientedPath3d {
    points: Vec<Point2>,
    widths: Vec<f64>,
    zs: Vec<f64>,
    heights: Vec<f64>,
}

fn orient_path_3d_nearest(path: &ExtrusionPath, cur_x: f64, cur_y: f64) -> OrientedPath3d {
    let n = path.points.len();
    let var_w = path.has_variable_width();
    let var_z = path.has_non_planar_z();
    let var_h = !path.point_heights_mm.is_empty() && path.point_heights_mm.len() == n;
    let clone_opt = |flag: bool, v: &[f64]| if flag { v.to_vec() } else { Vec::new() };

    if n <= 1 {
        return OrientedPath3d {
            points: path.points.clone(),
            widths: clone_opt(var_w, &path.point_widths_mm),
            zs: clone_opt(var_z, &path.point_z_mm),
            heights: clone_opt(var_h, &path.point_heights_mm),
        };
    }
    if path.closed {
        let best_idx = closest_vertex_index(&path.points, cur_x, cur_y);
        let rot_opt = |flag: bool, v: &[f64]| {
            if flag {
                rotate_closed_slice(v, best_idx)
            } else {
                Vec::new()
            }
        };
        OrientedPath3d {
            points: rotate_closed_slice(&path.points, best_idx),
            widths: rot_opt(var_w, &path.point_widths_mm),
            zs: rot_opt(var_z, &path.point_z_mm),
            heights: rot_opt(var_h, &path.point_heights_mm),
        }
    } else {
        let (Some(first), Some(last)) = (path.points.first(), path.points.last()) else {
            return OrientedPath3d {
                points: path.points.clone(),
                widths: Vec::new(),
                zs: Vec::new(),
                heights: Vec::new(),
            };
        };
        let (fx, fy) = first.to_mm();
        let (lx, ly) = last.to_mm();
        let df = (fx - cur_x).powi(2) + (fy - cur_y).powi(2);
        let dl = (lx - cur_x).powi(2) + (ly - cur_y).powi(2);
        if dl < df {
            let rev_opt = |flag: bool, v: &[f64]| {
                if flag {
                    v.iter().rev().copied().collect()
                } else {
                    Vec::new()
                }
            };
            OrientedPath3d {
                points: path.points.iter().rev().copied().collect(),
                widths: rev_opt(var_w, &path.point_widths_mm),
                zs: rev_opt(var_z, &path.point_z_mm),
                heights: rev_opt(var_h, &path.point_heights_mm),
            }
        } else {
            OrientedPath3d {
                points: path.points.clone(),
                widths: clone_opt(var_w, &path.point_widths_mm),
                zs: clone_opt(var_z, &path.point_z_mm),
                heights: clone_opt(var_h, &path.point_heights_mm),
            }
        }
    }
}

fn closest_vertex_index(points: &[Point2], tx: f64, ty: f64) -> usize {
    let mut best_idx = 0usize;
    let mut best_d2 = f64::INFINITY;
    for (i, pt) in points.iter().enumerate() {
        let (px, py) = pt.to_mm();
        let d2 = (px - tx).powi(2) + (py - ty).powi(2);
        if d2 < best_d2 {
            best_d2 = d2;
            best_idx = i;
        }
    }
    best_idx
}

fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

fn aligned_seam_index(
    points: &[Point2],
    prev_layer_seams: &[(f64, f64)],
    config: &PrintConfig,
) -> usize {
    let n = points.len();
    if n <= 1 {
        return 0;
    }

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for pt in points {
        let (px, py) = pt.to_mm();
        min_x = min_x.min(px);
        min_y = min_y.min(py);
        max_x = max_x.max(px);
        max_y = max_y.max(py);
    }
    let diag = (max_x - min_x).hypot(max_y - min_y).max(1.0);

    let (ref_pt, has_prev_seam) = if let Some(best_seam) = prev_layer_seams
        .iter()
        .min_by(|&&(ax, ay), &&(bx, by)| {
            let da = points
                .iter()
                .map(|p| {
                    let (px, py) = p.to_mm();
                    (px - ax).hypot(py - ay)
                })
                .fold(f64::INFINITY, f64::min);
            let db = points
                .iter()
                .map(|p| {
                    let (px, py) = p.to_mm();
                    (px - bx).hypot(py - by)
                })
                .fold(f64::INFINITY, f64::min);
            da.total_cmp(&db)
        })
        .copied()
    {
        (best_seam, true)
    } else {
        (
            (
                0.5 * config.machine.bed_width_mm,
                config.machine.bed_depth_mm,
            ),
            false,
        )
    };

    let (align_w, corner_w) = if has_prev_seam {
        (1.5, 0.5)
    } else {
        (1.0, 1.0)
    };

    let min_chord_mm = (diag * 0.05).clamp(0.15, 0.4);
    let mut best_idx = 0usize;
    let mut best_score = f64::INFINITY;

    for i in 0..n {
        let Some(&cur_pt) = points.get(i) else {
            continue;
        };
        let (cx, cy) = cur_pt.to_mm();
        let (px, py) = chord_neighbor(points, i, -1, min_chord_mm);
        let (nx, ny) = chord_neighbor(points, i, 1, min_chord_mm);

        let (ix, iy) = (cx - px, cy - py);
        let (ox, oy) = (nx - cx, ny - cy);
        let ilen = ix.hypot(iy);
        let olen = ox.hypot(oy);

        let corner_term = if ilen > 1e-6 && olen > 1e-6 {
            let (ux, uy) = (ix / ilen, iy / ilen);
            let (vx, vy) = (ox / olen, oy / olen);
            let dot = (ux * vx + uy * vy).clamp(-1.0, 1.0);
            let cross = ux * vy - uy * vx;
            let sharpness = (0.5 * (1.0 - dot)).clamp(0.0, 1.0);
            if cross < -0.15 {
                -0.8 * sharpness
            } else {
                -0.35 * sharpness
            }
        } else {
            0.0
        };

        let dist_norm = (cx - ref_pt.0).hypot(cy - ref_pt.1) / diag;
        let score = align_w * dist_norm + corner_w * corner_term;
        if score < best_score {
            best_score = score;
            best_idx = i;
        }
    }

    best_idx
}

fn chord_neighbor(points: &[Point2], start: usize, step: isize, min_dist_mm: f64) -> (f64, f64) {
    let n = points.len();
    let Some(start_pt) = points.get(start) else {
        return (0.0, 0.0);
    };
    let mut cur = start;
    let mut acc = 0.0;
    let mut last_pos = start_pt.to_mm();
    for _ in 0..n.min(64) {
        let next = if step > 0 {
            (cur + 1) % n
        } else {
            (cur + n - 1) % n
        };
        if next == start {
            break;
        }
        let Some(pt) = points.get(next) else {
            break;
        };
        let p = pt.to_mm();
        acc += (p.0 - last_pos.0).hypot(p.1 - last_pos.1);
        last_pos = p;
        cur = next;
        if acc >= min_dist_mm {
            break;
        }
    }
    last_pos
}

fn random_seam_index(points: &[Point2], layer_idx: usize, path_idx: usize) -> usize {
    let n = points.len();
    if n <= 1 {
        return 0;
    }
    let mut total_perim = 0.0;
    let mut cum_dists = Vec::with_capacity(n);
    cum_dists.push(0.0);
    for i in 0..n {
        let (Some(&a), Some(&b)) = (points.get(i), points.get((i + 1) % n)) else {
            continue;
        };
        total_perim += a.distance_mm(b);
        cum_dists.push(total_perim);
    }
    if total_perim <= 1e-6 {
        return 0;
    }

    let seed = ((layer_idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)) ^ (path_idx as u64);
    let h = splitmix64(seed);
    let u = ((h >> 11) as f64) / ((1u64 << 53) as f64);
    let target = u * total_perim;

    for (i, &d) in cum_dists.iter().take(n).enumerate() {
        if d >= target {
            return i;
        }
    }
    n.saturating_sub(1)
}

fn shift_closed_index_by_fraction(points: &[Point2], start_idx: usize, frac: f64) -> usize {
    let n = points.len();
    if n < 4 {
        return start_idx;
    }
    let mut cum_dists = Vec::with_capacity(n + 1);
    cum_dists.push(0.0);
    let mut total_perim = 0.0;
    for step in 0..n {
        let a_idx = (start_idx + step) % n;
        let b_idx = (start_idx + step + 1) % n;
        let (Some(&a), Some(&b)) = (points.get(a_idx), points.get(b_idx)) else {
            return start_idx;
        };
        total_perim += a.distance_mm(b);
        cum_dists.push(total_perim);
    }
    if total_perim <= 1e-6 {
        return start_idx;
    }
    let target = frac.clamp(0.0, 1.0) * total_perim;
    let mut best_step = 0usize;
    let mut best_diff = f64::INFINITY;
    for (step, &d) in cum_dists.iter().take(n).enumerate() {
        let diff = (d - target).abs();
        if diff < best_diff {
            best_diff = diff;
            best_step = step;
        }
    }
    (start_idx + best_step) % n
}

fn orient_path_3d_for_seam(
    path: &ExtrusionPath,
    layer_idx: usize,
    path_idx: usize,
    cur_x: f64,
    cur_y: f64,
    prev_layer_seams: &[(f64, f64)],
    config: &PrintConfig,
) -> OrientedPath3d {
    let n = path.points.len();
    let var_w = path.has_variable_width();
    let var_z = path.has_non_planar_z();
    let var_h = !path.point_heights_mm.is_empty() && path.point_heights_mm.len() == n;
    let clone_opt = |flag: bool, v: &[f64]| if flag { v.to_vec() } else { Vec::new() };

    if !path.closed
        && matches!(
            path.role,
            ExtrusionRole::OuterWall | ExtrusionRole::InnerWall | ExtrusionRole::OverhangWall
        )
    {
        return OrientedPath3d {
            points: path.points.clone(),
            widths: clone_opt(var_w, &path.point_widths_mm),
            zs: clone_opt(var_z, &path.point_z_mm),
            heights: clone_opt(var_h, &path.point_heights_mm),
        };
    }
    let is_wall = matches!(
        path.role,
        ExtrusionRole::OuterWall | ExtrusionRole::InnerWall
    );
    if !path.closed || !is_wall || n <= 1 {
        return orient_path_3d_nearest(path, cur_x, cur_y);
    }

    let base_idx = match config.process.seam_position {
        SeamPosition::Nearest => closest_vertex_index(&path.points, cur_x, cur_y),
        SeamPosition::Back => closest_vertex_index(
            &path.points,
            0.5 * config.machine.bed_width_mm,
            config.machine.bed_depth_mm + 1000.0,
        ),
        SeamPosition::Aligned => aligned_seam_index(&path.points, prev_layer_seams, config),
        SeamPosition::Random => random_seam_index(&path.points, layer_idx, path_idx),
    };
    let start_idx =
        if config.process.scarf_seam.enabled && path.role == ExtrusionRole::InnerWall && n >= 4 {
            shift_closed_index_by_fraction(&path.points, base_idx, 0.5)
        } else {
            base_idx
        };
    let rot_opt = |flag: bool, v: &[f64]| {
        if flag {
            rotate_closed_slice(v, start_idx)
        } else {
            Vec::new()
        }
    };
    OrientedPath3d {
        points: rotate_closed_slice(&path.points, start_idx),
        widths: rot_opt(var_w, &path.point_widths_mm),
        zs: rot_opt(var_z, &path.point_z_mm),
        heights: rot_opt(var_h, &path.point_heights_mm),
    }
}

/// Rotate a closed wall path so index 0 sits at the configured seam vertex (matching G-code emission).
pub fn orient_path_for_seam(
    path: &ExtrusionPath,
    layer_idx: usize,
    path_idx: usize,
    cur_x: f64,
    cur_y: f64,
    prev_layer_seams: &[(f64, f64)],
    config: &PrintConfig,
) -> (Vec<Point2>, Vec<f64>) {
    let oriented = orient_path_3d_for_seam(
        path,
        layer_idx,
        path_idx,
        cur_x,
        cur_y,
        prev_layer_seams,
        config,
    );
    (oriented.points, oriented.widths)
}

/// An extruded 2D XY segment parsed from G-code.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct GcodeExtrusionSegment {
    pub z_mm: f64,
    pub x0_mm: f64,
    pub y0_mm: f64,
    pub x1_mm: f64,
    pub y1_mm: f64,
    pub volume_mm3: f64,
    pub feature: String,
}

/// Kinematic & geometric safety invariant counters checked on any G-code file.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize, JsonSchema)]
pub struct SafetyReport {
    pub non_finite_values: usize,
    pub out_of_bounds_moves: usize,
    pub z_regressions: usize,
    pub max_retraction_imbalance_mm: f64,
}

impl SafetyReport {
    /// True if zero safety violations occurred and retraction imbalance stays bounded.
    pub fn is_clean(&self) -> bool {
        self.non_finite_values == 0
            && self.out_of_bounds_moves == 0
            && self.z_regressions == 0
            && self.max_retraction_imbalance_mm <= 5.0
    }
}

/// Physical evaluation report parsed from an arbitrary FDM G-code stream.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct GcodeReport {
    pub active_layer_count: usize,
    pub layer_z_mm: Vec<f64>,
    pub max_z_mm: f64,
    pub total_extrusion_length_mm: f64,
    pub total_filament_volume_mm3: f64,
    pub total_travel_mm: f64,
    pub feature_volumes_mm3: BTreeMap<String, f64>,
    /// `[min_x, min_y, max_x, max_y]` of all positive extrusion moves.
    pub extrusion_bbox_xy: Option<[f64; 4]>,
    pub safety: SafetyReport,
    #[serde(default)]
    pub max_speed_mm_s: f64,
    #[serde(default)]
    pub max_volumetric_flow_mm3_s: f64,
    #[serde(default)]
    pub fan_commands_count: usize,
    #[serde(default)]
    pub max_fan_pwm: u8,
    #[serde(default)]
    pub first_layer_max_fan_pwm: u8,
    #[serde(default)]
    pub z_hop_count: usize,
    #[serde(default)]
    pub wipe_moves_count: usize,
    #[serde(default)]
    pub accel_commands_count: usize,
    #[serde(default)]
    pub pressure_advance_commands_count: usize,
    #[serde(default)]
    pub arc_moves_count: usize,
    #[serde(default)]
    pub scarf_ramp_moves_count: usize,
    #[serde(default = "default_wall_variation_ratio")]
    pub wall_width_variation_ratio: f64,
    #[serde(default)]
    pub min_layer_height_mm: f64,
    #[serde(default)]
    pub max_layer_height_mm: f64,
    #[serde(default = "default_layer_height_variation_ratio")]
    pub layer_height_variation_ratio: f64,
    #[serde(default)]
    pub combed_travel_moves_count: usize,
    #[serde(default)]
    pub thumbnail_count: usize,
    #[serde(default)]
    pub object_label_commands_count: usize,
    #[serde(default)]
    pub z_event_commands_count: usize,
    #[serde(default)]
    pub non_planar_extrusion_segments: usize,
    #[serde(default)]
    pub max_non_planar_slope_deg: f64,
    #[serde(default)]
    pub nozzle_cone_collisions: usize,
    #[serde(default)]
    pub travel_toolhead_collisions: usize,
}

fn default_wall_variation_ratio() -> f64 {
    1.0
}

fn default_layer_height_variation_ratio() -> f64 {
    1.0
}

#[derive(Debug, Clone, Copy)]
struct WallAreaTracker {
    min: f64,
    max: f64,
}

impl Default for WallAreaTracker {
    fn default() -> Self {
        Self {
            min: f64::INFINITY,
            max: 0.0,
        }
    }
}

impl WallAreaTracker {
    fn observe(&mut self, area: f64) {
        if area > 1e-9 && area.is_finite() {
            self.min = self.min.min(area);
            self.max = self.max.max(area);
        }
    }

    fn ratio_and_reset(&mut self) -> f64 {
        let r = if self.min.is_finite() && self.min > 1e-9 && self.max > self.min {
            self.max / self.min
        } else {
            1.0
        };
        *self = Self::default();
        r
    }
}

#[derive(Debug, Default)]
struct WallVariationState {
    last_wall_z: Option<f64>,
    outer: WallAreaTracker,
    inner: WallAreaTracker,
    max_ratio: f64,
}

impl WallVariationState {
    fn new() -> Self {
        Self {
            max_ratio: 1.0,
            ..Self::default()
        }
    }

    fn observe_move(
        &mut self,
        feature: &str,
        in_scarf: bool,
        move_len: f64,
        vol: f64,
        record_z: f64,
    ) {
        if in_scarf || move_len < 0.35 || (feature != "Outer wall" && feature != "Inner wall") {
            return;
        }
        if self
            .last_wall_z
            .is_some_and(|lz| (record_z - lz).abs() > 1e-3)
        {
            self.flush_layer();
        }
        self.last_wall_z = Some(record_z);
        let area = vol / move_len;
        if feature == "Outer wall" {
            self.outer.observe(area);
        } else {
            self.inner.observe(area);
        }
    }

    fn flush_layer(&mut self) -> f64 {
        self.max_ratio = self
            .max_ratio
            .max(self.outer.ratio_and_reset())
            .max(self.inner.ratio_and_reset());
        self.max_ratio
    }
}

struct PendingThumbnail {
    width: u32,
    height: u32,
    declared_len: usize,
    is_qoi: bool,
    b64: String,
}

fn parse_thumbnail_header(rest: &str, is_qoi: bool) -> Option<PendingThumbnail> {
    let mut parts = rest.split_whitespace();
    let dims = parts.next()?;
    let len_str = parts.next()?;
    let (w_str, h_str) = dims.split_once(['x', 'X'])?;
    let width: u32 = w_str.parse().ok()?;
    let height: u32 = h_str.parse().ok()?;
    let declared_len: usize = len_str.parse().ok()?;
    Some(PendingThumbnail {
        width,
        height,
        declared_len,
        is_qoi,
        b64: String::with_capacity(declared_len),
    })
}

fn verify_pending_thumbnail(thumb: &PendingThumbnail) -> bool {
    if thumb.b64.len() != thumb.declared_len {
        return false;
    }
    let Ok(bytes) = base64::engine::general_purpose::STANDARD.decode(&thumb.b64) else {
        return false;
    };
    if thumb.is_qoi {
        if bytes.len() < 22 || bytes.get(..4) != Some(b"qoif") {
            return false;
        }
        let Some(w_bytes) = bytes.get(4..8).and_then(|s| <[u8; 4]>::try_from(s).ok()) else {
            return false;
        };
        let Some(h_bytes) = bytes.get(8..12).and_then(|s| <[u8; 4]>::try_from(s).ok()) else {
            return false;
        };
        let end_idx = bytes.len().saturating_sub(8);
        u32::from_be_bytes(w_bytes) == thumb.width
            && u32::from_be_bytes(h_bytes) == thumb.height
            && bytes.get(12) == Some(&3)
            && bytes.get(end_idx..) == Some(&[0u8, 0, 0, 0, 0, 0, 0, 1])
    } else {
        if bytes.get(..8) != Some(b"\x89PNG\r\n\x1a\n") || bytes.get(12..16) != Some(b"IHDR") {
            return false;
        }
        let Some(w_bytes) = bytes.get(16..20).and_then(|s| <[u8; 4]>::try_from(s).ok()) else {
            return false;
        };
        let Some(h_bytes) = bytes.get(20..24).and_then(|s| <[u8; 4]>::try_from(s).ok()) else {
            return false;
        };
        u32::from_be_bytes(w_bytes) == thumb.width && u32::from_be_bytes(h_bytes) == thumb.height
    }
}

const DEFAULT_EVAL_NOZZLE_CLEARANCE_DEG: f64 = 20.0;
const DEFAULT_EVAL_NOZZLE_TIP_CLEARANCE_MM: f64 = 2.5;

/// Evaluate physical invariants from any Marlin/Klipper G-code file (LayerCraft or external oracle)
/// using the default nozzle clearance cone (`20°` slope, `2.5 mm` tip cone height).
pub fn evaluate_gcode(
    gcode: &str,
    filament_diameter_mm: f64,
    bed_width_mm: f64,
    bed_depth_mm: f64,
) -> Result<(GcodeReport, Vec<GcodeExtrusionSegment>), GcodeError> {
    let env = ToolheadEnvelope::from_cone(
        DEFAULT_EVAL_NOZZLE_CLEARANCE_DEG,
        DEFAULT_EVAL_NOZZLE_TIP_CLEARANCE_MM,
    );
    evaluate_gcode_with_envelope(
        gcode,
        filament_diameter_mm,
        bed_width_mm,
        bed_depth_mm,
        &env,
    )
}

/// Evaluate physical invariants from any Marlin/Klipper G-code file using custom nozzle clearance
/// cone parameters (`nozzle_clearance_deg` from horizontal and `nozzle_tip_clearance_mm`).
pub fn evaluate_gcode_with_cone_params(
    gcode: &str,
    filament_diameter_mm: f64,
    bed_width_mm: f64,
    bed_depth_mm: f64,
    nozzle_clearance_deg: f64,
    nozzle_tip_clearance_mm: f64,
) -> Result<(GcodeReport, Vec<GcodeExtrusionSegment>), GcodeError> {
    if !nozzle_clearance_deg.is_finite() || nozzle_clearance_deg <= 0.0 {
        return Err(GcodeError::InvalidParameter("nozzle_clearance_deg"));
    }
    if !nozzle_tip_clearance_mm.is_finite() || nozzle_tip_clearance_mm < 0.0 {
        return Err(GcodeError::InvalidParameter("nozzle_tip_clearance_mm"));
    }
    let env = ToolheadEnvelope::from_cone(nozzle_clearance_deg, nozzle_tip_clearance_mm);
    evaluate_gcode_with_envelope(
        gcode,
        filament_diameter_mm,
        bed_width_mm,
        bed_depth_mm,
        &env,
    )
}

/// Evaluate physical invariants from any Marlin/Klipper G-code file using a 2.5D [`ToolheadEnvelope`]
/// for both non-planar extrusion and travel/Z-hop collision checking.
pub fn evaluate_gcode_with_envelope(
    gcode: &str,
    filament_diameter_mm: f64,
    bed_width_mm: f64,
    bed_depth_mm: f64,
    env: &ToolheadEnvelope,
) -> Result<(GcodeReport, Vec<GcodeExtrusionSegment>), GcodeError> {
    if !filament_diameter_mm.is_finite() || filament_diameter_mm <= 0.0 {
        return Err(GcodeError::InvalidParameter("filament_diameter_mm"));
    }
    let fil_area = filament_area_mm2(filament_diameter_mm);

    let mut abs_xyz = true;
    let mut abs_e = true;
    let mut cur_x = 0.0;
    let mut cur_y = 0.0;
    let mut cur_z = 0.0;
    let mut cur_e = 0.0;
    let mut cur_feed_mm_min = 0.0;
    let mut has_xy = false;

    let mut current_feature = "Unknown".to_owned();
    let mut in_scarf = false;
    let mut in_combing = false;
    let mut in_non_planar_layer = false;
    let mut in_end_gcode = false;
    let mut pending_thumb: Option<PendingThumbnail> = None;
    let mut layer_change_count = 0usize;
    let mut retraction_debt_mm = 0.0;
    let mut max_retraction_imbalance_mm = 0.0f64;

    let mut wall_variation = WallVariationState::new();
    let mut heightfield = PrintedHeightfield::new(bed_width_mm, bed_depth_mm, 0.5);

    let mut total_e_mm = 0.0;
    let mut total_travel_mm = 0.0;
    let mut feature_volumes_mm3: BTreeMap<String, f64> = BTreeMap::new();
    let mut layer_z_mm: Vec<f64> = Vec::new();
    let mut max_active_z = 0.0f64;
    let mut overall_max_z = 0.0f64;
    let mut last_extrusion_z: Option<f64> = None;
    let mut current_declared_layer_z: Option<f64> = None;
    let mut prev_layer_max_z = 0.0f64;

    let mut max_speed_mm_s = 0.0f64;
    let mut max_volumetric_flow_mm3_s = 0.0f64;
    let mut fan_commands_count = 0usize;
    let mut max_fan_pwm = 0u8;
    let mut first_layer_max_fan_pwm = 0u8;
    let mut z_hop_count = 0usize;
    let mut in_z_hop_lift = false;
    let mut wipe_moves_count = 0usize;
    let mut accel_commands_count = 0usize;
    let mut pressure_advance_commands_count = 0usize;
    let mut arc_moves_count = 0usize;
    let mut scarf_ramp_moves_count = 0usize;
    let mut combed_travel_moves_count = 0usize;
    let mut thumbnail_count = 0usize;
    let mut object_label_commands_count = 0usize;
    let mut z_event_commands_count = 0usize;
    let mut pending_z_event_marker = false;
    let mut non_planar_extrusion_segments = 0usize;
    let mut max_non_planar_slope_deg = 0.0f64;
    let mut nozzle_cone_collisions = 0usize;
    let mut travel_toolhead_collisions = 0usize;

    let mut min_ex_x = f64::INFINITY;
    let mut min_ex_y = f64::INFINITY;
    let mut max_ex_x = f64::NEG_INFINITY;
    let mut max_ex_y = f64::NEG_INFINITY;
    let mut has_extrusion = false;

    let mut safety = SafetyReport::default();
    let mut segments = Vec::new();

    for raw_line in gcode.lines() {
        let trimmed = raw_line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("; thumbnail_QOI begin ") {
            pending_thumb = parse_thumbnail_header(rest, true);
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("; thumbnail begin ") {
            pending_thumb = parse_thumbnail_header(rest, false);
            continue;
        }
        if trimmed == "; thumbnail end" || trimmed == "; thumbnail_QOI end" {
            if let Some(thumb) = pending_thumb.take()
                && verify_pending_thumbnail(&thumb)
            {
                thumbnail_count += 1;
            }
            continue;
        }
        if let Some(thumb) = pending_thumb.as_mut() {
            if let Some(chunk) = trimmed.strip_prefix(';') {
                thumb.b64.push_str(chunk.trim());
            }
            continue;
        }
        if trimmed == ";SCARF_START" {
            in_scarf = true;
            continue;
        }
        if trimmed == ";SCARF_END" {
            in_scarf = false;
            continue;
        }
        if trimmed == ";COMBING_START" {
            in_combing = true;
            continue;
        }
        if trimmed == ";COMBING_END" {
            in_combing = false;
            continue;
        }
        if trimmed == ";SEQUENTIAL_OBJECT_CHANGE" {
            overall_max_z = overall_max_z.max(max_active_z);
            prev_layer_max_z = 0.0;
            max_active_z = 0.0;
            last_extrusion_z = None;
            current_declared_layer_z = None;
            in_non_planar_layer = false;
            continue;
        }
        if trimmed.starts_with(";Z_EVENT:") {
            z_event_commands_count += 1;
            pending_z_event_marker = true;
            continue;
        }
        if trimmed == ";LAYER_CHANGE" {
            layer_change_count += 1;
            prev_layer_max_z = prev_layer_max_z.max(max_active_z);
            current_declared_layer_z = None;
            pending_z_event_marker = false;
            in_non_planar_layer = false;
            continue;
        }
        if trimmed == ";NONPLANAR_LAYER" {
            in_non_planar_layer = true;
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix(";Z:") {
            if let Ok(zval) = rest.trim().parse::<f64>()
                && zval.is_finite()
                && zval > 0.0
            {
                current_declared_layer_z = Some(zval);
            }
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix(";TYPE:") {
            let label = rest.trim();
            if !label.is_empty() {
                current_feature = label.to_owned();
            }
            continue;
        }
        if trimmed.starts_with(';') {
            continue;
        }

        let code_part = trimmed.split(';').next().unwrap_or("").trim();
        if code_part.is_empty() {
            continue;
        }

        let mut tokens = code_part.split_whitespace();
        let Some(cmd) = tokens.next() else {
            continue;
        };

        match cmd {
            "G90" => abs_xyz = true,
            "G91" => abs_xyz = false,
            "M82" => abs_e = true,
            "M83" => abs_e = false,
            "M106" => {
                let mut fan_idx: u32 = 0;
                let mut has_r = false;
                let mut pwm_opt: Option<u8> = None;
                for tok in tokens {
                    if let Some(rest) = tok.strip_prefix('P')
                        && let Ok(p) = rest.parse::<u32>()
                    {
                        fan_idx = p;
                    } else if tok == "R" {
                        has_r = true;
                    } else if let Some(rest) = tok.strip_prefix('S')
                        && let Ok(v) = rest.parse::<f64>()
                        && v.is_finite()
                    {
                        pwm_opt = Some(v.round().clamp(0.0, 255.0) as u8);
                    }
                }
                if fan_idx == 0 {
                    fan_commands_count += 1;
                    if !has_r {
                        let pwm = pwm_opt.unwrap_or(255);
                        max_fan_pwm = max_fan_pwm.max(pwm);
                        let in_first_layer = if layer_change_count > 0 {
                            layer_change_count == 1
                        } else {
                            layer_z_mm.len() <= 1
                        };
                        if in_first_layer {
                            first_layer_max_fan_pwm = first_layer_max_fan_pwm.max(pwm);
                        }
                    }
                }
            }
            "M107" => {
                fan_commands_count += 1;
            }
            "M204" => {
                accel_commands_count += 1;
            }
            "SET_VELOCITY_LIMIT" => {
                if tokens.any(|tok| tok.starts_with("ACCEL=")) {
                    accel_commands_count += 1;
                }
            }
            "M572" | "M900" | "SET_PRESSURE_ADVANCE" => {
                pressure_advance_commands_count += 1;
            }
            "EXCLUDE_OBJECT_DEFINE" | "EXCLUDE_OBJECT_START" | "EXCLUDE_OBJECT_END" | "M486" => {
                object_label_commands_count += 1;
            }
            "PAUSE" | "M600" | "M601" | "M0" => {
                if !pending_z_event_marker {
                    z_event_commands_count += 1;
                }
                pending_z_event_marker = false;
            }
            "M84" | "M18" => {
                if has_extrusion {
                    in_end_gcode = true;
                }
            }
            "M104" | "M109" => {
                if has_extrusion
                    && tokens.any(|tok| {
                        tok.strip_prefix('S')
                            .and_then(|s| s.parse::<f64>().ok())
                            .is_some_and(|t| t <= 0.0)
                    })
                {
                    in_end_gcode = true;
                }
            }
            "G92" => {
                for tok in tokens {
                    let Some(first) = tok.chars().next() else {
                        continue;
                    };
                    let Ok(v) = tok.get(first.len_utf8()..).unwrap_or("").parse::<f64>() else {
                        continue;
                    };
                    if !v.is_finite() {
                        safety.non_finite_values += 1;
                        continue;
                    }
                    match first {
                        'E' => cur_e = v,
                        'X' => cur_x = v,
                        'Y' => cur_y = v,
                        'Z' => cur_z = v,
                        _ => {}
                    }
                }
            }
            "G0" | "G1" => {
                let mut next_x = None;
                let mut next_y = None;
                let mut next_z = None;
                let mut next_e = None;

                for tok in tokens {
                    let Some(first) = tok.chars().next() else {
                        continue;
                    };
                    let val_str = tok.get(first.len_utf8()..).unwrap_or("");
                    let Ok(val) = val_str.parse::<f64>() else {
                        continue;
                    };
                    if !val.is_finite() {
                        safety.non_finite_values += 1;
                        continue;
                    }
                    match first {
                        'X' => next_x = Some(if abs_xyz { val } else { cur_x + val }),
                        'Y' => next_y = Some(if abs_xyz { val } else { cur_y + val }),
                        'Z' => next_z = Some(if abs_xyz { val } else { cur_z + val }),
                        'E' => next_e = Some(val),
                        'F' if val > 0.0 => cur_feed_mm_min = val,
                        _ => {}
                    }
                }

                let tx = next_x.unwrap_or(cur_x);
                let ty = next_y.unwrap_or(cur_y);
                let tz = next_z.unwrap_or(cur_z);

                let de_raw = match next_e {
                    Some(e_val) => {
                        if abs_e {
                            let d = e_val - cur_e;
                            cur_e = e_val;
                            d
                        } else {
                            e_val
                        }
                    }
                    None => 0.0,
                };

                let xy_dist = if has_xy {
                    (tx - cur_x).hypot(ty - cur_y)
                } else {
                    0.0
                };
                let is_custom = current_feature.eq_ignore_ascii_case("Custom");

                let rising_hop = !is_custom
                    && de_raw.abs() <= 1e-7
                    && next_z.is_some()
                    && tz > cur_z + 1e-4
                    && current_declared_layer_z.is_none_or(|lz| tz > lz + 1e-4)
                    && retraction_debt_mm > 1e-4;
                if rising_hop {
                    if !in_z_hop_lift {
                        z_hop_count += 1;
                        in_z_hop_lift = true;
                    }
                } else {
                    in_z_hop_lift = false;
                }

                if de_raw < -1e-7 {
                    retraction_debt_mm += -de_raw;
                    max_retraction_imbalance_mm =
                        max_retraction_imbalance_mm.max(retraction_debt_mm);
                    if !is_custom && xy_dist > 1e-5 {
                        wipe_moves_count += 1;
                        total_travel_mm += xy_dist;
                    }
                } else if de_raw > 1e-7 {
                    let net_de = if retraction_debt_mm > 0.0 {
                        let pay = retraction_debt_mm.min(de_raw);
                        retraction_debt_mm -= pay;
                        de_raw - pay
                    } else {
                        de_raw
                    };

                    if net_de > 1e-7 && xy_dist > 1e-5 && !is_custom {
                        let dz_abs = (tz - cur_z).abs();
                        let move_dist_3d = xy_dist.hypot(tz - cur_z);
                        let is_non_planar_seg = !in_scarf
                            && (in_non_planar_layer || (next_z.is_some() && dz_abs > 1e-4));

                        if is_non_planar_seg {
                            non_planar_extrusion_segments += 1;
                            if xy_dist >= 0.02 {
                                let slope_deg = dz_abs.atan2(xy_dist).to_degrees();
                                max_non_planar_slope_deg = max_non_planar_slope_deg.max(slope_deg);
                            }
                            if has_xy
                                && heightfield.segment_hits_envelope(
                                    (cur_x, cur_y, cur_z),
                                    (tx, ty, tz),
                                    env,
                                    0.025,
                                    false,
                                )
                            {
                                nozzle_cone_collisions += 1;
                            }
                        } else if current_declared_layer_z.is_some() {
                            if tz + 1e-4 < prev_layer_max_z {
                                safety.z_regressions += 1;
                            }
                        } else if let Some(prev_z) = last_extrusion_z
                            && tz + 1e-4 < prev_z
                        {
                            safety.z_regressions += 1;
                        }
                        last_extrusion_z = Some(tz);

                        if current_feature == "Outer wall" && dz_abs > 1e-4 {
                            scarf_ramp_moves_count += 1;
                        }

                        let vol = net_de * fil_area;
                        total_e_mm += net_de;
                        *feature_volumes_mm3
                            .entry(current_feature.clone())
                            .or_insert(0.0) += vol;

                        if cur_feed_mm_min > 0.0 {
                            let speed_mm_s = cur_feed_mm_min / 60.0;
                            let dt = move_dist_3d / speed_mm_s;
                            if dt > 1e-9 {
                                max_speed_mm_s = max_speed_mm_s.max(speed_mm_s);
                                max_volumetric_flow_mm3_s = max_volumetric_flow_mm3_s.max(vol / dt);
                            }
                        }

                        let record_z = current_declared_layer_z.unwrap_or(tz);
                        wall_variation.observe_move(
                            &current_feature,
                            in_scarf,
                            xy_dist,
                            vol,
                            record_z,
                        );
                        if record_z > 0.0 {
                            max_active_z = max_active_z.max(tz).max(record_z);
                            let already = layer_z_mm
                                .last()
                                .is_some_and(|&lz| (lz - record_z).abs() < 1e-3);
                            if !already {
                                layer_z_mm.push(record_z);
                            }
                        }

                        if has_xy {
                            heightfield.deposit_segment(cur_x, cur_y, cur_z, tx, ty, tz);
                            min_ex_x = min_ex_x.min(cur_x).min(tx);
                            min_ex_y = min_ex_y.min(cur_y).min(ty);
                            max_ex_x = max_ex_x.max(cur_x).max(tx);
                            max_ex_y = max_ex_y.max(cur_y).max(ty);
                            has_extrusion = true;

                            if tx < -1.0
                                || ty < -1.0
                                || tx > bed_width_mm + 1.0
                                || ty > bed_depth_mm + 1.0
                                || cur_x < -1.0
                                || cur_y < -1.0
                                || cur_x > bed_width_mm + 1.0
                                || cur_y > bed_depth_mm + 1.0
                            {
                                safety.out_of_bounds_moves += 1;
                            }

                            segments.push(GcodeExtrusionSegment {
                                z_mm: record_z,
                                x0_mm: cur_x,
                                y0_mm: cur_y,
                                x1_mm: tx,
                                y1_mm: ty,
                                volume_mm3: vol,
                                feature: current_feature.clone(),
                            });
                        }
                    }
                } else if xy_dist > 1e-5 || (next_z.is_some() && (tz - cur_z).abs() > 1e-4) {
                    if xy_dist > 1e-5 {
                        total_travel_mm += xy_dist;
                        if in_combing && !is_custom {
                            combed_travel_moves_count += 1;
                        }
                    }
                    if !is_custom && !in_end_gcode && has_extrusion && has_xy {
                        let seg_min_z = cur_z.min(tz);
                        let xy_in_bed = cur_x >= -1.0
                            && cur_x <= bed_width_mm + 1.0
                            && cur_y >= -1.0
                            && cur_y <= bed_depth_mm + 1.0
                            && tx >= -1.0
                            && tx <= bed_width_mm + 1.0
                            && ty >= -1.0
                            && ty <= bed_depth_mm + 1.0;
                        if xy_in_bed
                            && heightfield.max_deposited_z() > seg_min_z + 0.25
                            && heightfield.segment_hits_envelope(
                                (cur_x, cur_y, cur_z),
                                (tx, ty, tz),
                                env,
                                0.05,
                                true,
                            )
                        {
                            travel_toolhead_collisions += 1;
                        }
                    }
                }

                if next_x.is_some() || next_y.is_some() {
                    has_xy = true;
                }
                cur_x = tx;
                cur_y = ty;
                cur_z = tz;
            }
            "G2" | "G3" => {
                let cw = cmd == "G2";
                let mut next_x = None;
                let mut next_y = None;
                let mut next_z = None;
                let mut off_i = 0.0;
                let mut off_j = 0.0;
                let mut next_e = None;

                for tok in tokens {
                    let Some(first) = tok.chars().next() else {
                        continue;
                    };
                    let val_str = tok.get(first.len_utf8()..).unwrap_or("");
                    let Ok(val) = val_str.parse::<f64>() else {
                        continue;
                    };
                    if !val.is_finite() {
                        safety.non_finite_values += 1;
                        continue;
                    }
                    match first {
                        'X' => next_x = Some(if abs_xyz { val } else { cur_x + val }),
                        'Y' => next_y = Some(if abs_xyz { val } else { cur_y + val }),
                        'Z' => next_z = Some(if abs_xyz { val } else { cur_z + val }),
                        'I' => off_i = val,
                        'J' => off_j = val,
                        'E' => next_e = Some(val),
                        'F' if val > 0.0 => cur_feed_mm_min = val,
                        _ => {}
                    }
                }

                let tx = next_x.unwrap_or(cur_x);
                let ty = next_y.unwrap_or(cur_y);
                let tz = next_z.unwrap_or(cur_z);
                let cx = cur_x + off_i;
                let cy = cur_y + off_j;
                let r = off_i.hypot(off_j);
                let is_custom = current_feature.eq_ignore_ascii_case("Custom");

                let arc_sweep = if r > 1e-6 {
                    let a0 = (cur_y - cy).atan2(cur_x - cx);
                    let a1 = (ty - cy).atan2(tx - cx);
                    let mut sw = if cw { a0 - a1 } else { a1 - a0 };
                    while sw <= 1e-9 {
                        sw += TAU;
                    }
                    if sw > TAU + 1e-9 {
                        sw %= TAU;
                    }
                    sw
                } else {
                    0.0
                };
                let arc_len = r * arc_sweep;

                let de_raw = match next_e {
                    Some(e_val) => {
                        if abs_e {
                            let d = e_val - cur_e;
                            cur_e = e_val;
                            d
                        } else {
                            e_val
                        }
                    }
                    None => 0.0,
                };

                if !is_custom && arc_len > 1e-5 {
                    arc_moves_count += 1;
                }

                if de_raw > 1e-7 {
                    let net_de = if retraction_debt_mm > 0.0 {
                        let pay = retraction_debt_mm.min(de_raw);
                        retraction_debt_mm -= pay;
                        de_raw - pay
                    } else {
                        de_raw
                    };

                    if net_de > 1e-7 && arc_len > 1e-5 && !is_custom {
                        if current_declared_layer_z.is_some() {
                            if tz + 1e-4 < prev_layer_max_z {
                                safety.z_regressions += 1;
                            }
                        } else if let Some(prev_z) = last_extrusion_z
                            && tz + 1e-4 < prev_z
                        {
                            safety.z_regressions += 1;
                        }
                        last_extrusion_z = Some(tz);

                        let vol = net_de * fil_area;
                        total_e_mm += net_de;
                        *feature_volumes_mm3
                            .entry(current_feature.clone())
                            .or_insert(0.0) += vol;

                        if cur_feed_mm_min > 0.0 {
                            let speed_mm_s = cur_feed_mm_min / 60.0;
                            let dt = arc_len / speed_mm_s;
                            if dt > 1e-9 {
                                max_speed_mm_s = max_speed_mm_s.max(speed_mm_s);
                                max_volumetric_flow_mm3_s = max_volumetric_flow_mm3_s.max(vol / dt);
                            }
                        }

                        let record_z = current_declared_layer_z.unwrap_or(tz);
                        wall_variation.observe_move(
                            &current_feature,
                            in_scarf,
                            arc_len,
                            vol,
                            record_z,
                        );
                        if record_z > 0.0 {
                            max_active_z = max_active_z.max(tz).max(record_z);
                            let already = layer_z_mm
                                .last()
                                .is_some_and(|&lz| (lz - record_z).abs() < 1e-3);
                            if !already {
                                layer_z_mm.push(record_z);
                            }
                        }

                        if has_xy {
                            has_extrusion = true;
                            let n_steps =
                                (arc_sweep / 5.0_f64.to_radians()).ceil().clamp(4.0, 64.0) as usize;
                            let a0 = (cur_y - cy).atan2(cur_x - cx);
                            let dir = if cw { -1.0 } else { 1.0 };
                            let seg_vol = vol / (n_steps as f64);
                            let mut prev_p = (cur_x, cur_y);
                            for step in 1..=n_steps {
                                let p_next = if step == n_steps {
                                    (tx, ty)
                                } else {
                                    let t = (step as f64) / (n_steps as f64);
                                    let ang = a0 + dir * t * arc_sweep;
                                    (cx + r * ang.cos(), cy + r * ang.sin())
                                };
                                min_ex_x = min_ex_x.min(prev_p.0).min(p_next.0);
                                min_ex_y = min_ex_y.min(prev_p.1).min(p_next.1);
                                max_ex_x = max_ex_x.max(prev_p.0).max(p_next.0);
                                max_ex_y = max_ex_y.max(prev_p.1).max(p_next.1);
                                if p_next.0 < -1.0
                                    || p_next.1 < -1.0
                                    || p_next.0 > bed_width_mm + 1.0
                                    || p_next.1 > bed_depth_mm + 1.0
                                {
                                    safety.out_of_bounds_moves += 1;
                                }
                                heightfield.deposit_segment(
                                    prev_p.0, prev_p.1, tz, p_next.0, p_next.1, tz,
                                );
                                segments.push(GcodeExtrusionSegment {
                                    z_mm: record_z,
                                    x0_mm: prev_p.0,
                                    y0_mm: prev_p.1,
                                    x1_mm: p_next.0,
                                    y1_mm: p_next.1,
                                    volume_mm3: seg_vol,
                                    feature: current_feature.clone(),
                                });
                                prev_p = p_next;
                            }
                        }
                    }
                } else if arc_len > 1e-5 {
                    total_travel_mm += arc_len;
                }

                if next_x.is_some() || next_y.is_some() {
                    has_xy = true;
                }
                cur_x = tx;
                cur_y = ty;
                cur_z = tz;
            }
            _ => {}
        }
    }

    safety.max_retraction_imbalance_mm = max_retraction_imbalance_mm;
    let max_wall_variation = wall_variation.flush_layer();

    let (min_layer_height_mm, max_layer_height_mm, layer_height_variation_ratio) =
        if layer_z_mm.len() >= 2 {
            let mut min_h = f64::INFINITY;
            let mut max_h = 0.0_f64;
            for pair in layer_z_mm.windows(2) {
                if let (Some(&z0), Some(&z1)) = (pair.first(), pair.get(1)) {
                    let dz = z1 - z0;
                    if dz > 1e-6 && dz.is_finite() {
                        min_h = min_h.min(dz);
                        max_h = max_h.max(dz);
                    }
                }
            }
            if min_h.is_finite() && min_h > 1e-6 {
                (min_h, max_h, max_h / min_h)
            } else {
                (0.0, 0.0, 1.0)
            }
        } else if let Some(&z0) = layer_z_mm.first() {
            (z0, z0, 1.0)
        } else {
            (0.0, 0.0, 1.0)
        };

    let report = GcodeReport {
        active_layer_count: layer_z_mm.len(),
        layer_z_mm,
        max_z_mm: overall_max_z.max(max_active_z),
        total_extrusion_length_mm: total_e_mm,
        total_filament_volume_mm3: total_e_mm * fil_area,
        total_travel_mm,
        feature_volumes_mm3,
        extrusion_bbox_xy: if has_extrusion {
            Some([min_ex_x, min_ex_y, max_ex_x, max_ex_y])
        } else {
            None
        },
        safety,
        max_speed_mm_s,
        max_volumetric_flow_mm3_s,
        fan_commands_count,
        max_fan_pwm,
        first_layer_max_fan_pwm,
        z_hop_count,
        wipe_moves_count,
        accel_commands_count,
        pressure_advance_commands_count,
        arc_moves_count,
        scarf_ramp_moves_count,
        wall_width_variation_ratio: max_wall_variation,
        min_layer_height_mm,
        max_layer_height_mm,
        layer_height_variation_ratio,
        combed_travel_moves_count,
        thumbnail_count,
        object_label_commands_count,
        z_event_commands_count,
        non_planar_extrusion_segments,
        max_non_planar_slope_deg,
        nozzle_cone_collisions,
        travel_toolhead_collisions,
    };

    Ok((report, segments))
}

fn dist_point_to_seg_2d(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-12 {
        return (p.0 - a.0).hypot(p.1 - a.1);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    (p.0 - (a.0 + t * dx)).hypot(p.1 - (a.1 + t * dy))
}

/// Return the minimum distance (mm) from any active-layer XY travel move (after first extrusion
/// on that layer) to `(cx_mm, cy_mm)`, or `None` if no active travel moves exist.
pub fn min_active_travel_distance_to_point(gcode: &str, cx_mm: f64, cy_mm: f64) -> Option<f64> {
    let mut abs_xyz = true;
    let mut abs_e = true;
    let mut cur_x = 0.0;
    let mut cur_y = 0.0;
    let mut cur_e = 0.0;
    let mut has_xy = false;
    let mut current_feature = "Unknown".to_owned();
    let mut in_layer_has_extruded = false;
    let mut retraction_debt_mm = 0.0;
    let mut min_dist: Option<f64> = None;

    for raw_line in gcode.lines() {
        let trimmed = raw_line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed == ";LAYER_CHANGE" {
            in_layer_has_extruded = false;
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix(";TYPE:") {
            current_feature = rest.trim().to_owned();
            continue;
        }
        if trimmed.starts_with(';') {
            continue;
        }
        let code_part = trimmed.split(';').next().unwrap_or("").trim();
        if code_part.is_empty() {
            continue;
        }
        let mut tokens = code_part.split_whitespace();
        let Some(cmd) = tokens.next() else {
            continue;
        };
        match cmd {
            "G90" => abs_xyz = true,
            "G91" => abs_xyz = false,
            "M82" => abs_e = true,
            "M83" => abs_e = false,
            "G92" => {
                for tok in tokens {
                    if let Some(first) = tok.chars().next()
                        && let Ok(v) = tok.get(first.len_utf8()..).unwrap_or("").parse::<f64>()
                        && v.is_finite()
                    {
                        match first {
                            'E' => cur_e = v,
                            'X' => cur_x = v,
                            'Y' => cur_y = v,
                            _ => {}
                        }
                    }
                }
            }
            "G0" | "G1" | "G2" | "G3" => {
                let mut next_x = None;
                let mut next_y = None;
                let mut next_e = None;
                for tok in tokens {
                    if let Some(first) = tok.chars().next()
                        && let Ok(v) = tok.get(first.len_utf8()..).unwrap_or("").parse::<f64>()
                        && v.is_finite()
                    {
                        match first {
                            'X' => next_x = Some(if abs_xyz { v } else { cur_x + v }),
                            'Y' => next_y = Some(if abs_xyz { v } else { cur_y + v }),
                            'E' => next_e = Some(v),
                            _ => {}
                        }
                    }
                }
                let tx = next_x.unwrap_or(cur_x);
                let ty = next_y.unwrap_or(cur_y);
                let de_raw = match next_e {
                    Some(e_val) => {
                        if abs_e {
                            let d = e_val - cur_e;
                            cur_e = e_val;
                            d
                        } else {
                            e_val
                        }
                    }
                    None => 0.0,
                };
                let xy_dist = if has_xy {
                    (tx - cur_x).hypot(ty - cur_y)
                } else {
                    0.0
                };
                let is_custom = current_feature.eq_ignore_ascii_case("Custom");
                if de_raw < -1e-7 {
                    retraction_debt_mm += -de_raw;
                } else if de_raw > 1e-7 {
                    let net_de = if retraction_debt_mm > 0.0 {
                        let pay = retraction_debt_mm.min(de_raw);
                        retraction_debt_mm -= pay;
                        de_raw - pay
                    } else {
                        de_raw
                    };
                    if net_de > 1e-7 && xy_dist > 1e-5 && !is_custom {
                        in_layer_has_extruded = true;
                    }
                } else if (cmd == "G0" || cmd == "G1")
                    && !is_custom
                    && in_layer_has_extruded
                    && xy_dist > 1e-5
                {
                    let d = dist_point_to_seg_2d((cx_mm, cy_mm), (cur_x, cur_y), (tx, ty));
                    min_dist = Some(min_dist.map_or(d, |prev| prev.min(d)));
                }
                if next_x.is_some() || next_y.is_some() {
                    has_xy = true;
                }
                cur_x = tx;
                cur_y = ty;
            }
            _ => {}
        }
    }

    min_dist
}

/// Return deduplicated consecutive `;TYPE:` wall feature labels emitted on `target_layer_idx`.
pub fn layer_wall_feature_sequence(gcode: &str, target_layer_idx: usize) -> Vec<String> {
    let mut cur_layer: Option<usize> = None;
    let mut seq = Vec::new();
    for raw_line in gcode.lines() {
        let trimmed = raw_line.trim();
        if trimmed == ";LAYER_CHANGE" {
            cur_layer = Some(cur_layer.map_or(0, |n| n + 1));
            continue;
        }
        if cur_layer == Some(target_layer_idx)
            && let Some(rest) = trimmed.strip_prefix(";TYPE:")
        {
            let label = rest.trim();
            if matches!(label, "Inner wall" | "Outer wall" | "Overhang wall")
                && seq.last().map(String::as_str) != Some(label)
            {
                seq.push(label.to_owned());
            }
        }
    }
    seq
}

/// Summary of 2D rasterized extrusion coverage comparison between two G-code traces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct RasterComparison {
    pub compared_layers: usize,
    pub mean_layer_iou: f64,
    pub min_layer_iou: f64,
}

/// Compare two G-code segment lists by rasterizing swept extrusion beads per matched Z layer.
pub fn compare_layer_iou(
    segs_a: &[GcodeExtrusionSegment],
    segs_b: &[GcodeExtrusionSegment],
    pixel_mm: f64,
    bead_radius_mm: f64,
) -> RasterComparison {
    if segs_a.is_empty() || segs_b.is_empty() || pixel_mm <= 0.0 || bead_radius_mm <= 0.0 {
        return RasterComparison {
            compared_layers: 0,
            mean_layer_iou: 0.0,
            min_layer_iou: 0.0,
        };
    }

    let layers_a = group_by_layer_z(segs_a);
    let layers_b = group_by_layer_z(segs_b);

    let mut ious = Vec::new();
    for (za, sa) in &layers_a {
        // Find matching layer in B within 0.05 mm.
        let Some((_, sb)) = layers_b.iter().find(|(zb, _)| (za - zb).abs() <= 0.05) else {
            continue;
        };
        let iou = single_layer_iou(sa, sb, pixel_mm, bead_radius_mm);
        ious.push(iou);
    }

    if ious.is_empty() {
        return RasterComparison {
            compared_layers: 0,
            mean_layer_iou: 0.0,
            min_layer_iou: 0.0,
        };
    }

    let sum: f64 = ious.iter().sum();
    let min = ious.iter().copied().fold(f64::INFINITY, f64::min);
    RasterComparison {
        compared_layers: ious.len(),
        mean_layer_iou: sum / (ious.len() as f64),
        min_layer_iou: min,
    }
}

fn group_by_layer_z(segs: &[GcodeExtrusionSegment]) -> Vec<(f64, Vec<&GcodeExtrusionSegment>)> {
    let mut map: BTreeMap<i64, Vec<&GcodeExtrusionSegment>> = BTreeMap::new();
    for s in segs {
        let key = (s.z_mm * 1000.0).round() as i64;
        map.entry(key).or_default().push(s);
    }
    map.into_iter()
        .map(|(k, v)| ((k as f64) / 1000.0, v))
        .collect()
}

fn single_layer_iou(
    sa: &[&GcodeExtrusionSegment],
    sb: &[&GcodeExtrusionSegment],
    pixel_mm: f64,
    radius_mm: f64,
) -> f64 {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for s in sa.iter().chain(sb.iter()) {
        min_x = min_x.min(s.x0_mm).min(s.x1_mm);
        min_y = min_y.min(s.y0_mm).min(s.y1_mm);
        max_x = max_x.max(s.x0_mm).max(s.x1_mm);
        max_y = max_y.max(s.y0_mm).max(s.y1_mm);
    }
    let pad = radius_mm + pixel_mm;
    min_x -= pad;
    min_y -= pad;
    max_x += pad;
    max_y += pad;

    let nx = (((max_x - min_x) / pixel_mm).ceil() as usize).clamp(1, 2048);
    let ny = (((max_y - min_y) / pixel_mm).ceil() as usize).clamp(1, 2048);
    let total = nx * ny;
    let mut grid_a = vec![false; total];
    let mut grid_b = vec![false; total];

    rasterize_segments(sa, min_x, min_y, pixel_mm, radius_mm, nx, ny, &mut grid_a);
    rasterize_segments(sb, min_x, min_y, pixel_mm, radius_mm, nx, ny, &mut grid_b);

    let mut inter = 0usize;
    let mut uni = 0usize;
    for (a, b) in grid_a.iter().zip(grid_b.iter()) {
        if *a && *b {
            inter += 1;
            uni += 1;
        } else if *a || *b {
            uni += 1;
        }
    }
    if uni == 0 {
        1.0
    } else {
        (inter as f64) / (uni as f64)
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_segments(
    segs: &[&GcodeExtrusionSegment],
    origin_x: f64,
    origin_y: f64,
    pixel_mm: f64,
    radius_mm: f64,
    nx: usize,
    ny: usize,
    grid: &mut [bool],
) {
    let r2 = radius_mm * radius_mm;
    for s in segs {
        let s_min_x = s.x0_mm.min(s.x1_mm) - radius_mm;
        let s_max_x = s.x0_mm.max(s.x1_mm) + radius_mm;
        let s_min_y = s.y0_mm.min(s.y1_mm) - radius_mm;
        let s_max_y = s.y0_mm.max(s.y1_mm) + radius_mm;

        let ix0 =
            (((s_min_x - origin_x) / pixel_mm).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let ix1 =
            (((s_max_x - origin_x) / pixel_mm).ceil() as isize).clamp(0, nx as isize - 1) as usize;
        let iy0 =
            (((s_min_y - origin_y) / pixel_mm).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let iy1 =
            (((s_max_y - origin_y) / pixel_mm).ceil() as isize).clamp(0, ny as isize - 1) as usize;

        let dx = s.x1_mm - s.x0_mm;
        let dy = s.y1_mm - s.y0_mm;
        let len2 = dx * dx + dy * dy;

        for iy in iy0..=iy1 {
            let py = origin_y + ((iy as f64) + 0.5) * pixel_mm;
            for ix in ix0..=ix1 {
                let px = origin_x + ((ix as f64) + 0.5) * pixel_mm;
                let t = if len2 > 1e-12 {
                    (((px - s.x0_mm) * dx + (py - s.y0_mm) * dy) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let cx = s.x0_mm + t * dx;
                let cy = s.y0_mm + t * dy;
                if (px - cx).powi(2) + (py - cy).powi(2) <= r2
                    && let Some(cell) = grid.get_mut(iy * nx + ix)
                {
                    *cell = true;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use layercraft_geom::{Point3, Triangle, TriangleMesh};
    use layercraft_slice::slice_single_mesh;

    fn make_box(w: f64, d: f64, h: f64) -> TriangleMesh {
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

    fn make_cylinder(r: f64, h: f64, n: usize) -> TriangleMesh {
        let mut tris = Vec::with_capacity(n * 4);
        let cb = Point3::new(0.0, 0.0, 0.0);
        let ct = Point3::new(0.0, 0.0, h);
        for i in 0..n {
            let a0 = std::f64::consts::TAU * (i as f64) / (n as f64);
            let a1 = std::f64::consts::TAU * (((i + 1) % n) as f64) / (n as f64);
            let b0 = Point3::new(r * a0.cos(), r * a0.sin(), 0.0);
            let b1 = Point3::new(r * a1.cos(), r * a1.sin(), 0.0);
            let t0 = Point3::new(r * a0.cos(), r * a0.sin(), h);
            let t1 = Point3::new(r * a1.cos(), r * a1.sin(), h);
            tris.push(Triangle::new(cb, b1, b0));
            tris.push(Triangle::new(ct, t0, t1));
            tris.push(Triangle::new(b0, b1, t1));
            tris.push(Triangle::new(b0, t1, t0));
        }
        TriangleMesh::new(tris).unwrap()
    }

    fn outer_wall_seam_starts(segs: &[GcodeExtrusionSegment]) -> Vec<(f64, f64)> {
        let by_layer = group_by_layer_z(segs);
        by_layer
            .into_iter()
            .filter_map(|(_, lsegs)| {
                lsegs
                    .into_iter()
                    .find(|s| s.feature == "Outer wall")
                    .map(|s| (s.x0_mm, s.y0_mm))
            })
            .collect()
    }

    #[test]
    fn emitted_gcode_roundtrips_through_evaluator() {
        let mesh = make_box(20.0, 20.0, 20.0);
        let cfg = PrintConfig::default();
        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (report, segs) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();

        assert!(report.safety.is_clean());
        assert_eq!(report.active_layer_count, 100);
        assert!((report.max_z_mm - 20.0).abs() < 1e-3);
        assert!((report.total_filament_volume_mm3 - out.stats.filament_volume_mm3).abs() < 1.0);
        let iou = compare_layer_iou(&segs, &segs, 0.5, 0.25);
        assert!((iou.mean_layer_iou - 1.0).abs() < 1e-6);
    }

    #[test]
    fn seam_positions_behave_accurately() {
        let cyl = make_cylinder(10.0, 2.0, 48);
        let bx = make_box(20.0, 20.0, 2.0);

        // Aligned: < 0.05 mm drift across layers on cylinder & box.
        for mesh in [&cyl, &bx] {
            let mut cfg = PrintConfig::default();
            cfg.process.seam_position = SeamPosition::Aligned;
            let plate = slice_single_mesh(mesh, &cfg).unwrap();
            let out = emit_gcode(&plate, &cfg).unwrap();
            let (_, segs) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();
            let starts = outer_wall_seam_starts(&segs);
            assert!(starts.len() >= 8);
            let s0 = starts[0];
            for (li, s) in starts.iter().enumerate() {
                assert!(
                    (s.0 - s0.0).hypot(s.1 - s0.1) < 0.05,
                    "layer {li} seam drifted: {s:?} vs layer0 {s0:?} (all: {starts:?})"
                );
            }
        }

        // Back: picks highest Y on cylinder.
        let mut cfg_back = PrintConfig::default();
        cfg_back.process.seam_position = SeamPosition::Back;
        let plate_back = slice_single_mesh(&cyl, &cfg_back).unwrap();
        let out_back = emit_gcode(&plate_back, &cfg_back).unwrap();
        let (_, segs_back) = evaluate_gcode(&out_back.gcode, 1.75, 250.0, 250.0).unwrap();
        for (_, y) in outer_wall_seam_starts(&segs_back) {
            assert!(y > 134.0, "expected rear seam near Y=135, got {y}");
        }

        // Random: varies across layers and is deterministic across repeated runs.
        let mut cfg_rand = PrintConfig::default();
        cfg_rand.process.seam_position = SeamPosition::Random;
        let plate_r1 = slice_single_mesh(&cyl, &cfg_rand).unwrap();
        let out_r1 = emit_gcode(&plate_r1, &cfg_rand).unwrap();
        let out_r2 = emit_gcode(&plate_r1, &cfg_rand).unwrap();
        assert_eq!(out_r1.gcode, out_r2.gcode);
        let (_, segs_r) = evaluate_gcode(&out_r1.gcode, 1.75, 250.0, 250.0).unwrap();
        let starts_r = outer_wall_seam_starts(&segs_r);
        let distinct_positions = starts_r
            .windows(2)
            .filter(|w| (w[0].0 - w[1].0).hypot(w[0].1 - w[1].1) > 0.5)
            .count();
        assert!(distinct_positions >= 4);
    }

    #[test]
    fn wipe_and_zhop_roundtrip_both_extrusion_modes() {
        let cyl = make_cylinder(12.0, 2.0, 48);
        for rel_e in [false, true] {
            let mut cfg = PrintConfig::default();
            cfg.machine.relative_extrusion = rel_e;
            cfg.machine.z_hop_mm = 0.4;
            cfg.machine.wipe_on_retract = true;
            cfg.machine.wipe_distance_mm = 2.0;
            cfg.process.sparse_infill_density = 0.25;

            let plate = slice_single_mesh(&cyl, &cfg).unwrap();
            let out = emit_gcode(&plate, &cfg).unwrap();
            let (rep, _) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();

            assert!(rep.safety.is_clean(), "rel_e={rel_e}: {:?}", rep.safety);
            assert_eq!(rep.safety.z_regressions, 0);
            assert!(rep.z_hop_count > 0, "rel_e={rel_e} missing z_hop_count");
            assert!(
                rep.wipe_moves_count > 0,
                "rel_e={rel_e} missing wipe_moves_count"
            );
            assert!(
                (rep.total_filament_volume_mm3 - out.stats.filament_volume_mm3).abs() < 0.5,
                "volume mismatch"
            );
        }
    }

    #[test]
    fn template_expansion_and_custom_start_purge_work() {
        let vars = TemplateVars {
            nozzle_temperature: 205,
            first_layer_temperature: 215,
            bed_temperature: 60,
            first_layer_bed_temperature: 65,
            layer_num: 3,
            layer_z: 0.600000000001,
            layer_height: 0.2,
            first_layer_height: 0.25,
            total_layer_count: 10,
            max_z: 2.0,
            bed_width: 250.0,
            bed_depth: 250.0,
            bed_height: 250.0,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            ..TemplateVars::default()
        };
        let tpl = "M104 S[first_layer_temperature]\r\n;Z=[layer_z] [unknown_tok] [[nozzle_temperature]]\n;MAX=[max_z]/[total_layer_count] D=[nozzle_diameter]/[filament_diameter] BED=[bed_width]x[bed_depth]x[bed_height] NEXT=[nozzle_temperature]/[bed_temperature]/[first_layer_bed_temperature]/[layer_num]/[layer_height]";
        let expanded = expand_gcode_template(tpl, &vars);
        assert!(!expanded.contains('\r'));
        assert!(expanded.contains("M104 S215"));
        assert!(expanded.contains(";Z=0.6 [unknown_tok] [205]"));
        assert!(expanded.contains(";MAX=2/10 D=0.4/1.75 BED=250x250x250 NEXT=205/60/65/3/0.2"));

        let mesh = make_box(20.0, 20.0, 0.8);
        let mut cfg = PrintConfig::default();
        cfg.filament.nozzle_temp_c = 200;
        cfg.filament.bed_temp_c = 60;
        cfg.filament.first_layer_nozzle_temp_c = Some(215);
        cfg.filament.first_layer_bed_temp_c = Some(65);
        cfg.machine.start_gcode = Some(
            ";CUSTOM_START\nG0 X5 Y5 Z0.3 F6000\nG1 X100 Y5 E10 F1200\nM109 S[first_layer_temperature]".to_owned(),
        );
        cfg.machine.layer_change_gcode = Some(";LC layer=[layer_num] z=[layer_z]".to_owned());
        cfg.machine.end_gcode = Some(";CUSTOM_END max=[max_z]".to_owned());

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        assert!(out.gcode.contains("M109 S215"));
        assert!(out.gcode.contains("M104 S200"));
        assert!(out.gcode.contains("M140 S60"));
        assert!(out.gcode.contains(";LC layer=1 z=0.4"));
        assert!(out.gcode.contains(";CUSTOM_END max=0.8"));

        // Custom start purge line under `;TYPE:Custom` must not alter part evaluation.
        let (rep, _) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(rep.safety.is_clean());
        let bbox = rep.extrusion_bbox_xy.unwrap();
        assert!(bbox[0] > 100.0 && bbox[1] > 100.0);
    }

    #[test]
    fn orca_bambu_template_aliases_and_indexed_placeholders() {
        let vars = TemplateVars {
            nozzle_temperature: 210,
            first_layer_temperature: 220,
            bed_temperature: 60,
            first_layer_bed_temperature: 65,
            layer_num: 2,
            layer_z: 0.45,
            layer_height: 0.2,
            first_layer_height: 0.25,
            total_layer_count: 15,
            max_z: 3.05,
            bed_width: 250.0,
            bed_depth: 250.0,
            bed_height: 250.0,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            ..TemplateVars::default()
        };
        let tpl = "M104 S[nozzle_temperature_initial_layer[0]] \
                   M109 S[first_layer_temperature[initial_extruder]] \
                   M140 S[bed_temperature_initial_layer_single] \
                   M190 S[hot_plate_temp_initial_layer] \
                   M140 S[hot_plate_temp] \
                   ;BED=[bed_temperature_initial_layer] \
                   ;Z=[max_layer_z]/[total_layer_number] H=[initial_layer_print_height] \
                   ;KEEP=[[nozzle_temperature]] [unknown_indexed[0]]";
        let out = expand_gcode_template(tpl, &vars);
        assert!(out.contains("M104 S220"));
        assert!(out.contains("M109 S220"));
        assert!(out.contains("M140 S65"));
        assert!(out.contains("M190 S65"));
        assert!(out.contains("M140 S60"));
        assert!(out.contains(";BED=65"));
        assert!(out.contains(";Z=3.05/15 H=0.25"));
        assert!(out.contains(";KEEP=[210] [unknown_indexed[0]]"));
    }

    #[test]
    fn volumetric_flow_cap_enforced_in_evaluator() {
        let mesh = make_box(20.0, 20.0, 2.0);
        let mut cfg = PrintConfig::default();
        cfg.process.infill_speed_mm_s = 250.0;
        cfg.process.outer_wall_speed_mm_s = 180.0;
        cfg.filament.max_volumetric_speed_mm3_s = 6.0;
        cfg.filament.slow_down_layer_time_s = 0.0;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(rep.safety.is_clean());
        assert!(
            rep.max_volumetric_flow_mm3_s <= 6.05,
            "got {} mm3/s",
            rep.max_volumetric_flow_mm3_s
        );
    }

    #[test]
    fn conditional_braces_and_expressions_evaluate_safely() {
        let vars = TemplateVars {
            nozzle_temperature: 220,
            first_layer_temperature: 225,
            bed_temperature: 70,
            first_layer_bed_temperature: 75,
            chamber_temperature: 50,
            layer_num: 1,
            layer_z: 0.4,
            layer_height: 0.2,
            first_layer_height: 0.2,
            total_layer_count: 20,
            max_z: 4.0,
            bed_width: 250.0,
            bed_depth: 220.0,
            bed_height: 270.0,
            nozzle_diameter: 0.2,
            nozzle_high_flow: true,
            filament_diameter: 1.75,
            filament_type: "ABS".to_owned(),
            printer_model: "COREONE".to_owned(),
            first_layer_print_min: [110.0, 100.0],
            first_layer_print_max: [140.0, 120.0],
            print_min: [110.0, 100.0],
            print_max: [140.0, 120.0],
        };
        let tpl = concat!(
            "F{if nozzle_high_flow}1{else}0{endif}\n",
            "{if filament_type[0] == \"PETG\"}M141 S0",
            "{elsif chamber_temperature >= 45 && filament_type[0] == \"ABS\"}",
            "{if nozzle_diameter < 0.3}M141 S[chamber_temperature] ;FINE_ABS{endif}",
            "{else}M141 S20{endif}\n",
            "M555 W{first_layer_print_max[0] - first_layer_print_min[0]} ",
            "Z{min(max_z + 15, bed_height)} ",
            "N{round(1.6)} I{int(3.9)} X{bed_width - 10}\n",
            ";BAD {1/0} {if broken"
        );
        let expanded = expand_gcode_template(tpl, &vars);
        assert!(expanded.contains("F1\n"));
        assert!(expanded.contains("M141 S50 ;FINE_ABS\n"));
        assert!(!expanded.contains("M141 S0"));
        assert!(!expanded.contains("M141 S20"));
        assert!(expanded.contains("M555 W30 Z19 N2 I3 X240\n"));
        assert!(expanded.contains(";BAD {1/0} {if broken"));
    }

    #[test]
    fn real_printer_pa_accel_chamber_and_m73_roundtrip() {
        let mesh = make_box(16.0, 16.0, 2.0);
        for (flavor, pa_prefix, accel_prefix) in [
            (GcodeFlavor::MarlinBuddy, "M572 S0.0450", "M204 P1500 T5000"),
            (GcodeFlavor::Marlin, "M900 K0.0450", "M204 P1500 T5000"),
            (
                GcodeFlavor::Klipper,
                "SET_PRESSURE_ADVANCE ADVANCE=0.0450",
                "SET_VELOCITY_LIMIT ACCEL=1500",
            ),
        ] {
            let mut cfg = PrintConfig::default();
            cfg.machine.flavor = flavor;
            cfg.machine.emit_progress_m73 = true;
            cfg.filament.pressure_advance = Some(0.045);
            cfg.filament.chamber_temp_c = Some(48);
            cfg.filament.wait_for_chamber_temp = true;
            cfg.process.default_acceleration_mm_s2 = Some(3000.0);
            cfg.process.outer_wall_acceleration_mm_s2 = Some(1500.0);
            cfg.process.travel_acceleration_mm_s2 = Some(5000.0);

            let plate = slice_single_mesh(&mesh, &cfg).unwrap();
            let out = emit_gcode(&plate, &cfg).unwrap();
            assert!(out.gcode.contains(pa_prefix), "missing {pa_prefix}");
            assert!(out.gcode.contains(accel_prefix), "missing {accel_prefix}");
            assert!(out.gcode.contains("M141 S48"));
            assert!(out.gcode.contains("M191 S48"));
            assert!(out.gcode.contains("M141 S0"));
            assert!(out.gcode.contains("M73 P0 R"));
            assert!(out.gcode.contains("M73 P100 R0"));

            let (rep, _) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();
            assert!(rep.safety.is_clean());
            assert_eq!(rep.pressure_advance_commands_count, 1);
            assert!(rep.accel_commands_count >= 1);
        }
    }

    #[test]
    fn arc_fitting_compresses_cylinder_and_preserves_iou() {
        let cyl = make_cylinder(12.0, 2.0, 64);

        let mut cfg_lin = PrintConfig::default();
        cfg_lin.process.arc_fitting = false;
        let plate = slice_single_mesh(&cyl, &cfg_lin).unwrap();
        let out_lin = emit_gcode(&plate, &cfg_lin).unwrap();
        let (rep_lin, segs_lin) = evaluate_gcode(&out_lin.gcode, 1.75, 250.0, 250.0).unwrap();

        let mut cfg_arc = cfg_lin;
        cfg_arc.process.arc_fitting = true;
        cfg_arc.process.arc_tolerance_mm = 0.025;
        let out_arc = emit_gcode(&plate, &cfg_arc).unwrap();
        let (rep_arc, segs_arc) = evaluate_gcode(&out_arc.gcode, 1.75, 250.0, 250.0).unwrap();

        assert!(rep_arc.safety.is_clean(), "{:?}", rep_arc.safety);
        assert!(rep_arc.arc_moves_count > 10);
        assert!(out_arc.gcode.lines().count() < out_lin.gcode.lines().count());

        let rel_vol_diff = (rep_arc.total_filament_volume_mm3 - rep_lin.total_filament_volume_mm3)
            .abs()
            / rep_lin.total_filament_volume_mm3.max(1e-6);
        assert!(
            rel_vol_diff < 0.01,
            "arc volume diff {rel_vol_diff:.4} too large"
        );

        let iou = compare_layer_iou(&segs_lin, &segs_arc, 0.25, 0.21);
        assert!(
            iou.mean_layer_iou > 0.95,
            "arc IoU {:.4} <= 0.95",
            iou.mean_layer_iou
        );
    }

    #[test]
    fn scarf_seam_ramps_z_conserves_volume_and_preserves_layer_count() {
        let cyl = make_cylinder(10.0, 4.0, 48);

        let mut cfg_base = PrintConfig::default();
        cfg_base.process.scarf_seam.enabled = false;
        let plate = slice_single_mesh(&cyl, &cfg_base).unwrap();
        let out_base = emit_gcode(&plate, &cfg_base).unwrap();
        let (rep_base, _) = evaluate_gcode(&out_base.gcode, 1.75, 250.0, 250.0).unwrap();

        let mut cfg_scarf = cfg_base;
        cfg_scarf.process.scarf_seam.enabled = true;
        cfg_scarf.process.scarf_seam.length_mm = 12.0;
        cfg_scarf.process.scarf_seam.steps = 10;
        cfg_scarf.process.scarf_seam.start_height_ratio = 0.10;
        let out_scarf = emit_gcode(&plate, &cfg_scarf).unwrap();
        let (rep_scarf, _) = evaluate_gcode(&out_scarf.gcode, 1.75, 250.0, 250.0).unwrap();

        assert!(rep_scarf.safety.is_clean(), "{:?}", rep_scarf.safety);
        assert_eq!(rep_scarf.safety.z_regressions, 0);
        assert_eq!(rep_scarf.active_layer_count, rep_base.active_layer_count);
        assert!(rep_scarf.scarf_ramp_moves_count > 10);

        let rel_vol_diff =
            (rep_scarf.total_filament_volume_mm3 - rep_base.total_filament_volume_mm3).abs()
                / rep_base.total_filament_volume_mm3.max(1e-6);
        assert!(
            rel_vol_diff < 0.02,
            "scarf volume diff {rel_vol_diff:.4} too large"
        );
    }

    #[test]
    fn scarf_seam_staggers_inner_wall_retracts_and_lands_directly_at_z_start() {
        let cyl = make_cylinder(10.0, 4.0, 48);
        let mut cfg = PrintConfig::default();
        cfg.machine.retraction_length_mm = 0.7;
        cfg.machine.z_hop_mm = 0.4;
        cfg.machine.relative_extrusion = true;
        cfg.process.scarf_seam.enabled = true;
        cfg.process.arc_fitting = true;

        let plate = slice_single_mesh(&cyl, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.safety.z_regressions, 0);
        assert!(rep.scarf_ramp_moves_count > 10);

        let lines: Vec<&str> = out.gcode.lines().collect();
        let l5_start = lines
            .iter()
            .position(|l| l.trim() == ";Z:1.200")
            .expect("layer 5 Z:1.200 marker missing");
        let l5_end = lines[l5_start + 1..]
            .iter()
            .position(|l| l.trim() == ";LAYER_CHANGE")
            .map_or(lines.len(), |off| l5_start + 1 + off);
        let l5 = &lines[l5_start..l5_end];

        let inner_idx = l5
            .iter()
            .position(|l| l.trim() == ";TYPE:Inner wall")
            .expect("Inner wall missing on layer 5");
        let outer_idx = l5
            .iter()
            .position(|l| l.trim() == ";TYPE:Outer wall")
            .expect("Outer wall missing on layer 5");
        let scarf_idx = l5
            .iter()
            .position(|l| l.trim() == ";SCARF_START")
            .expect("SCARF_START missing on layer 5");
        assert!(inner_idx < outer_idx && outer_idx < scarf_idx);

        let parse_xy = |line: &str| -> Option<(f64, f64)> {
            let mut x = None;
            let mut y = None;
            for tok in line.split_whitespace() {
                if let Some(v) = tok.strip_prefix('X') {
                    x = v.parse::<f64>().ok();
                } else if let Some(v) = tok.strip_prefix('Y') {
                    y = v.parse::<f64>().ok();
                }
            }
            Some((x?, y?))
        };

        let inner_travel_xy = l5[inner_idx..outer_idx]
            .iter()
            .filter(|l| l.starts_with("G0 "))
            .find_map(|l| parse_xy(l))
            .expect("Inner wall travel XY missing");
        let outer_travel_xy = l5[outer_idx..scarf_idx]
            .iter()
            .filter(|l| l.starts_with("G0 "))
            .find_map(|l| parse_xy(l))
            .expect("Outer wall travel XY missing");
        let seam_sep =
            (outer_travel_xy.0 - inner_travel_xy.0).hypot(outer_travel_xy.1 - inner_travel_xy.1);
        assert!(
            seam_sep >= 10.0,
            "expected staggered inner/outer seams >= 10 mm apart, got {seam_sep:.3} mm"
        );

        let pre_scarf = &l5[outer_idx..scarf_idx];
        assert!(
            pre_scarf.iter().any(|l| l.contains(" E-")),
            "expected retraction before outer scarf travel: {pre_scarf:?}"
        );
        assert!(
            !pre_scarf.iter().any(|l| l.trim().starts_with("G0 Z1.200")),
            "unexpected intermediate G0 Z1.200 before SCARF_START: {pre_scarf:?}"
        );
        assert!(
            !pre_scarf.iter().any(|l| l.trim() == "G1 E0.70000 F2100"),
            "unexpected unretract before SCARF_START: {pre_scarf:?}"
        );

        let post_scarf = &l5[scarf_idx + 1..];
        assert!(
            post_scarf[0].starts_with("G0 Z1.010 "),
            "expected direct G0 Z1.010 after SCARF_START, got {:?}",
            post_scarf[0]
        );
        assert!(
            post_scarf[1].starts_with("G1 E0.70000 "),
            "expected unretract at z_start after G0 Z1.010, got {:?}",
            post_scarf[1]
        );
        assert!(
            post_scarf[2].contains("Z1."),
            "expected ascending scarf ramp move right after unretract, got {:?}",
            post_scarf[2]
        );
    }

    #[test]
    fn variable_width_emission_caps_volumetric_flow_and_tracks_variation() {
        use layercraft_geom::{ExPolygon, Point2, Polygon};
        use layercraft_slice::SlicedLayer;

        let mut cfg = PrintConfig::default();
        cfg.machine.relative_extrusion = true;
        cfg.filament.max_volumetric_speed_mm3_s = 5.0;

        let pts = vec![
            Point2::from_mm(50.0, 50.0).unwrap(),
            Point2::from_mm(60.0, 50.0).unwrap(),
            Point2::from_mm(70.0, 50.0).unwrap(),
            Point2::from_mm(80.0, 50.0).unwrap(),
        ];
        let widths = vec![0.30, 0.45, 0.65, 0.85];
        let plate = SlicedPlate {
            layers: vec![SlicedLayer {
                index: 0,
                z_top_mm: 0.2,
                height_mm: 0.2,
                slice_regions: vec![ExPolygon::new(
                    Polygon::new(vec![
                        Point2::from_mm(49.0, 49.0).unwrap(),
                        Point2::from_mm(81.0, 49.0).unwrap(),
                        Point2::from_mm(81.0, 51.0).unwrap(),
                        Point2::from_mm(49.0, 51.0).unwrap(),
                    ]),
                    vec![],
                )],
                paths: vec![ExtrusionPath {
                    role: ExtrusionRole::OuterWall,
                    width_mm: 0.56,
                    point_widths_mm: widths,
                    height_mm: 0.2,
                    speed_mm_s: 120.0,
                    flow_ratio: 1.0,
                    points: pts,
                    closed: false,
                    object_id: None,
                    fan_percent: None,
                    point_z_mm: Vec::new(),
                    point_heights_mm: Vec::new(),
                    z_top_mm_override: None,
                }],
                fan_percent: 0,
                estimated_time_s: 1.0,
                object_id: None,
            }],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };

        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, segs) = evaluate_gcode(&out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert!(
            rep.max_volumetric_flow_mm3_s <= cfg.filament.max_volumetric_speed_mm3_s + 0.05,
            "flow {} exceeded cap {}",
            rep.max_volumetric_flow_mm3_s,
            cfg.filament.max_volumetric_speed_mm3_s
        );
        assert!(
            rep.wall_width_variation_ratio > 1.4,
            "variation ratio {} <= 1.4",
            rep.wall_width_variation_ratio
        );
        assert_eq!(segs.len(), 3);
        let area0 = segs[0].volume_mm3 / 10.0;
        let area1 = segs[1].volume_mm3 / 10.0;
        let area2 = segs[2].volume_mm3 / 10.0;
        assert!((area0 - bead_area_mm2(0.375, 0.2)).abs() < 1e-3);
        assert!((area1 - bead_area_mm2(0.55, 0.2)).abs() < 1e-3);
        assert!((area2 - bead_area_mm2(0.75, 0.2)).abs() < 1e-3);

        // Uniform classic box stays < 1.05 even with a thicker first layer height.
        let mut cfg_box = PrintConfig::default();
        cfg_box.process.first_layer_height_mm = 0.28;
        cfg_box.process.layer_height_mm = 0.20;
        let box_plate = slice_single_mesh(&make_box(16.0, 16.0, 1.2), &cfg_box).unwrap();
        let box_out = emit_gcode(&box_plate, &cfg_box).unwrap();
        let (box_rep, _) = evaluate_gcode(&box_out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(
            box_rep.wall_width_variation_ratio < 1.05,
            "uniform box reported false variation {}",
            box_rep.wall_width_variation_ratio
        );
    }

    #[test]
    fn arachne_02mm_hollow_cylinder_and_arcs() {
        use layercraft_config::{ProfileLibrary, WallGenerator};
        use layercraft_geom::{Point3, Triangle, TriangleMesh};

        let n = 64usize;
        let outer_r = 8.0;
        let inner_r = 7.70;
        let height = 3.0;
        let mut tris = Vec::with_capacity(n * 8);
        let mut push_q = |a: Point3, b: Point3, c: Point3, d: Point3| {
            tris.push(Triangle::new(a, b, c));
            tris.push(Triangle::new(a, c, d));
        };
        for i in 0..n {
            let a0 = TAU * (i as f64) / (n as f64);
            let a1 = TAU * (((i + 1) % n) as f64) / (n as f64);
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
        let mesh = TriangleMesh::new(tris).unwrap();

        let lib = ProfileLibrary::with_builtin_presets();
        let res = lib
            .build_print_config(
                &PrintConfig::default(),
                Some("LayerCraft CORE One+ HF 0.2mm"),
                Some("LayerCraft PLA (0.2mm HF Nozzle)"),
                Some("LayerCraft 0.10mm Fine (0.2mm Nozzle)"),
            )
            .unwrap();
        let mut cfg = res.config;
        cfg.process.first_layer_height_mm = 0.10;
        cfg.process.wall_generator = WallGenerator::Arachne;
        cfg.process.arc_fitting = true;
        cfg.process.arc_tolerance_mm = 0.025;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.active_layer_count, 30);
        assert!(rep.arc_moves_count > 10);
        assert!(
            (36.0..=46.0).contains(&rep.total_filament_volume_mm3),
            "unexpected filament volume {}",
            rep.total_filament_volume_mm3
        );
    }

    fn make_dome(radius: f64, base_h: f64, segs: usize, rings: usize) -> TriangleMesh {
        let mut tris = Vec::with_capacity(segs * (rings * 2 + 3));
        let cb = Point3::new(0.0, 0.0, 0.0);
        let mut ring_pts: Vec<Vec<Point3>> = Vec::with_capacity(rings);
        for ri in 0..rings {
            let phi = std::f64::consts::FRAC_PI_2 * (ri as f64) / (rings as f64);
            let rr = radius * phi.cos();
            let zz = base_h + radius * phi.sin();
            let mut pts = Vec::with_capacity(segs);
            for i in 0..segs {
                let a = TAU * (i as f64) / (segs as f64);
                pts.push(Point3::new(rr * a.cos(), rr * a.sin(), zz));
            }
            ring_pts.push(pts);
        }
        let base_top = &ring_pts[0];
        for i in 0..segs {
            let i1 = (i + 1) % segs;
            let a0 = TAU * (i as f64) / (segs as f64);
            let a1 = TAU * (i1 as f64) / (segs as f64);
            let b0 = Point3::new(radius * a0.cos(), radius * a0.sin(), 0.0);
            let b1 = Point3::new(radius * a1.cos(), radius * a1.sin(), 0.0);
            tris.push(Triangle::new(cb, b1, b0));
            tris.push(Triangle::new(b0, b1, base_top[i1]));
            tris.push(Triangle::new(b0, base_top[i1], base_top[i]));
        }
        for ri in 0..rings.saturating_sub(1) {
            let cur = &ring_pts[ri];
            let nxt = &ring_pts[ri + 1];
            for i in 0..segs {
                let i1 = (i + 1) % segs;
                tris.push(Triangle::new(cur[i], cur[i1], nxt[i1]));
                tris.push(Triangle::new(cur[i], nxt[i1], nxt[i]));
            }
        }
        let apex = Point3::new(0.0, 0.0, base_h + radius);
        let last_ring = &ring_pts[rings - 1];
        for i in 0..segs {
            let i1 = (i + 1) % segs;
            tris.push(Triangle::new(last_ring[i], last_ring[i1], apex));
        }
        TriangleMesh::new(tris).unwrap()
    }

    #[test]
    fn evaluate_gcode_reports_variable_and_uniform_layer_height_ratios() {
        let mut cfg_uni = PrintConfig::default();
        cfg_uni.process.first_layer_height_mm = 0.28;
        cfg_uni.process.layer_height_mm = 0.20;
        let cube_plate = slice_single_mesh(&make_box(16.0, 16.0, 4.08), &cfg_uni).unwrap();
        let cube_out = emit_gcode(&cube_plate, &cfg_uni).unwrap();
        let (cube_rep, _) = evaluate_gcode(&cube_out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(cube_rep.safety.is_clean(), "{:?}", cube_rep.safety);
        assert!(
            cube_rep.layer_height_variation_ratio < 1.02,
            "uniform cube reported variation ratio {}",
            cube_rep.layer_height_variation_ratio
        );

        let dome = make_dome(10.0, 8.0, 48, 16);
        let mut cfg_adapt = PrintConfig::default();
        cfg_adapt.process.adaptive_layer_height.enabled = true;
        cfg_adapt.process.adaptive_layer_height.min_layer_height_mm = Some(0.08);
        cfg_adapt.process.adaptive_layer_height.max_layer_height_mm = Some(0.28);
        cfg_adapt.process.adaptive_layer_height.quality = 0.6;
        let dome_plate = slice_single_mesh(&dome, &cfg_adapt).unwrap();
        let dome_out = emit_gcode(&dome_plate, &cfg_adapt).unwrap();
        let (dome_rep, _) = evaluate_gcode(&dome_out.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(dome_rep.safety.is_clean(), "{:?}", dome_rep.safety);
        assert!(
            (dome_rep.max_z_mm - 18.0).abs() < 0.01,
            "unexpected dome max_z {}",
            dome_rep.max_z_mm
        );
        assert!(
            dome_rep.layer_height_variation_ratio > 2.0,
            "ratio={} <= 2.0",
            dome_rep.layer_height_variation_ratio
        );
        assert!(
            dome_rep.min_layer_height_mm <= 0.10,
            "min_h={}",
            dome_rep.min_layer_height_mm
        );
        assert!(
            dome_rep.max_layer_height_mm >= 0.24,
            "max_h={}",
            dome_rep.max_layer_height_mm
        );
    }

    #[test]
    fn core_one_hf_04mm_preset_emits_clean_buddy_gcode() {
        let lib = layercraft_config::ProfileLibrary::with_builtin_presets();
        let res = lib
            .build_print_config(
                &PrintConfig::default(),
                Some("LayerCraft CORE One+ HF 0.4mm"),
                Some("LayerCraft PLA (0.4mm HF Nozzle)"),
                Some("LayerCraft 0.20mm Balanced (0.4mm HF)"),
            )
            .unwrap();
        let cfg = res.config;
        let plate = slice_single_mesh(&make_box(20.0, 20.0, 4.0), &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        assert!(out.gcode.contains(r#"M862.3 P "COREONE""#));
        assert!(out.gcode.contains("M862.1 P0.4 A0 F1"));
        assert!(out.gcode.contains("M862.5 P2"));
        assert!(out.gcode.contains(r#"M862.6 P"Input shaper""#));
        assert!(out.gcode.contains("G29 P9 X208 Y-2.5 W32 H4"));
        assert!(out.gcode.contains("G0 X249 Y-2.5 Z15"));
        assert!(out.gcode.contains("M106 P3 S127"));
        assert!(out.gcode.contains("M106 P3 R"));
        assert!(out.gcode.contains("G1 Z100 F720"));
        assert!(out.gcode.contains("M555 "));
        assert!(out.gcode.contains("M73 P"));
        assert!(out.gcode.contains("M73 Q"));
        assert!(out.gcode.contains("; thumbnail_QOI begin 480x240 "));
        assert!(out.gcode.contains("; thumbnail begin 380x285 "));
        assert!(
            out.gcode
                .contains("; estimated printing time (normal mode) = ")
        );

        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.active_layer_count, 20);
        assert_eq!(rep.thumbnail_count, 4);
        assert_eq!(rep.first_layer_max_fan_pwm, 0);
    }

    #[test]
    fn combing_routes_around_hollow_tube_hole_without_crossing() {
        let tube = layercraft_testkit::make_hollow_cylinder(16.0, 8.0, 4.0, 48).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.25;
        cfg.process.first_layer_height_mm = 0.25;
        cfg.process.sparse_infill_pattern = layercraft_config::InfillPattern::Rectilinear;
        cfg.process.avoid_crossing_perimeters = true;

        let plate = layercraft_slice::slice_single_mesh(&tube, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert!(
            rep.combed_travel_moves_count > 0,
            "expected combed travel moves > 0"
        );
        let min_d = min_active_travel_distance_to_point(&out.gcode, 125.0, 125.0);
        if let Some(d) = min_d {
            assert!(
                d >= 6.5,
                "active travel cut into hollow tube center hole: min_d={d:.2} mm"
            );
        }
    }

    #[test]
    fn embedded_png_thumbnails_parse_and_validate_png_ihdr() {
        let mesh = make_box(20.0, 20.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.machine.thumbnails = vec![
            layercraft_config::ThumbnailSize::png(160, 120),
            layercraft_config::ThumbnailSize::png(220, 124),
        ];
        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        assert!(out.gcode.contains("; thumbnail begin 160x120 "));
        assert!(out.gcode.contains("; thumbnail begin 220x124 "));

        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.thumbnail_count, 2);
    }

    #[test]
    fn wall_order_and_concentric_surfaces_roundtrip_through_evaluator() {
        let mesh = make_box(22.0, 22.0, 3.0);
        let mut cfg = PrintConfig::default();
        cfg.process.wall_loops = 3;
        cfg.process.wall_order = layercraft_config::WallOrder::InnerOuterInner;
        cfg.process.top_surface_pattern = layercraft_config::SurfacePattern::Concentric;
        cfg.process.bottom_surface_pattern = layercraft_config::SurfacePattern::Concentric;
        cfg.process.arc_fitting = true;

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        assert_eq!(
            layer_wall_feature_sequence(&out.gcode, 1),
            vec![
                "Inner wall".to_owned(),
                "Outer wall".to_owned(),
                "Inner wall".to_owned(),
            ]
        );
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
    }

    fn count_retract_events(gcode: &str) -> usize {
        let mut events = 0usize;
        let mut in_wipe = false;
        for raw in gcode.lines() {
            let s = raw.trim();
            if s == ";WIPE_START" {
                in_wipe = true;
                events += 1;
            } else if s == ";WIPE_END" {
                in_wipe = false;
            } else if !in_wipe
                && (s.starts_with("G1 ") || s.starts_with("G0 "))
                && s.contains(" E-")
            {
                events += 1;
            }
        }
        events
    }

    #[test]
    fn reduce_infill_retraction_cuts_gyroid_retractions_while_retracting_across_holes() {
        let mut base = PrintConfig::default();
        base.machine.relative_extrusion = true;
        base.machine.retraction_length_mm = 0.8;
        base.machine.z_hop_mm = 0.2;
        base.machine.wipe_on_retract = true;
        base.machine.wipe_distance_mm = 1.5;
        base.process.sparse_infill_pattern = layercraft_config::InfillPattern::Cubic;
        base.process.sparse_infill_density = 0.20;
        // Exercise unbounded same-island suppression (separate test covers the 8 mm distance cap).
        base.process.reduce_infill_retraction_max_distance_mm = 0.0;

        let cube = make_box(20.0, 20.0, 6.0);
        let mut reduced = base.clone();
        reduced.process.reduce_infill_retraction = true;
        let mut unreduced = base.clone();
        unreduced.process.reduce_infill_retraction = false;

        let out_red = emit_gcode(&slice_single_mesh(&cube, &reduced).unwrap(), &reduced).unwrap();
        let out_unred =
            emit_gcode(&slice_single_mesh(&cube, &unreduced).unwrap(), &unreduced).unwrap();

        let red_ret = count_retract_events(&out_red.gcode);
        let unred_ret = count_retract_events(&out_unred.gcode);
        assert!(
            red_ret * 2 < unred_ret,
            "expected >50% retraction reduction: reduced={red_ret}, unreduced={unred_ret}"
        );

        let (rep_red, _) = evaluate_gcode(&out_red.gcode, 1.75, 250.0, 250.0).unwrap();
        let (rep_unred, _) = evaluate_gcode(&out_unred.gcode, 1.75, 250.0, 250.0).unwrap();
        assert!(rep_red.safety.is_clean(), "{:?}", rep_red.safety);
        assert!(rep_red.z_hop_count > 0);
        assert!(rep_red.wipe_moves_count > 0);
        assert!(
            rep_red.z_hop_count * 2 < rep_unred.z_hop_count,
            "expected >50% Z-hop reduction: reduced={}, unreduced={}",
            rep_red.z_hop_count,
            rep_unred.z_hop_count
        );

        // Hollow tube still retracts across the central air hole.
        let tube = layercraft_testkit::make_hollow_cylinder(16.0, 8.0, 3.0, 48).unwrap();
        let out_tube = emit_gcode(&slice_single_mesh(&tube, &reduced).unwrap(), &reduced).unwrap();
        let tube_retracts = count_retract_events(&out_tube.gcode);
        assert!(
            tube_retracts > 5,
            "tube retractions too low: {tube_retracts}"
        );
    }

    #[test]
    fn filament_flow_ratio_scales_extruded_volume() {
        let mesh = make_box(16.0, 16.0, 3.0);
        let mut cfg_full = PrintConfig::default();
        cfg_full.filament.flow_ratio = 1.0;
        let mut cfg_scaled = PrintConfig::default();
        cfg_scaled.filament.flow_ratio = 0.90;

        let out_full =
            emit_gcode(&slice_single_mesh(&mesh, &cfg_full).unwrap(), &cfg_full).unwrap();
        let out_scaled =
            emit_gcode(&slice_single_mesh(&mesh, &cfg_scaled).unwrap(), &cfg_scaled).unwrap();

        let (rep_full, _) = evaluate_gcode(&out_full.gcode, 1.75, 250.0, 250.0).unwrap();
        let (rep_scaled, _) = evaluate_gcode(&out_scaled.gcode, 1.75, 250.0, 250.0).unwrap();
        let ratio = rep_scaled.total_filament_volume_mm3 / rep_full.total_filament_volume_mm3;
        assert!(
            (ratio - 0.90).abs() < 0.01,
            "expected ~0.90 flow ratio, got {ratio}"
        );
    }

    #[test]
    fn layer_zero_clears_bed_before_first_xy_travel_after_start_gcode() {
        let lib = layercraft_config::ProfileLibrary::with_builtin_presets();
        let cfg = lib
            .build_print_config(
                &PrintConfig::default(),
                Some("LayerCraft CORE One+ HF 0.4mm"),
                Some("LayerCraft PLA (0.4mm HF Nozzle)"),
                Some("LayerCraft 0.20mm Balanced (0.4mm HF)"),
            )
            .unwrap()
            .config;
        let out = emit_gcode(
            &slice_single_mesh(&make_box(20.0, 20.0, 2.0), &cfg).unwrap(),
            &cfg,
        )
        .unwrap();

        assert!((cfg.machine.retraction_length_mm - 0.7).abs() < 1e-6);
        let after_l0 = out.gcode.split(";LAYER_CHANGE").nth(1).unwrap();
        let expected_retract = format!("G1 E-{:.5} ", cfg.machine.retraction_length_mm);
        let expected_deretract = format!("G1 E{:.5} ", cfg.machine.retraction_length_mm);
        let mut seen_retract = false;
        let mut seen_lift_z = false;
        let mut seen_xy_travel_at_lift = false;
        let mut seen_drop_z = false;
        let mut seen_deretract = false;
        let mut seen_first_extrusion = false;
        for line in after_l0.lines() {
            if !seen_retract && line.starts_with(&expected_retract) {
                assert!(!seen_lift_z, "expected purge retract before Z lift");
                seen_retract = true;
            } else if line.starts_with("G0 Z") {
                let z: f64 = line
                    .strip_prefix("G0 Z")
                    .unwrap()
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .parse()
                    .unwrap();
                if !seen_lift_z {
                    assert!(seen_retract, "expected purge retract before Z lift");
                    assert!(z >= 1.9, "expected lifted layer-0 Z clearance, got {z}");
                    seen_lift_z = true;
                } else if seen_xy_travel_at_lift && !seen_drop_z {
                    assert!((z - 0.2).abs() < 1e-3, "expected drop to Z0.200, got {z}");
                    seen_drop_z = true;
                }
            } else if seen_lift_z && !seen_drop_z && line.starts_with("G0 X") {
                seen_xy_travel_at_lift = true;
            } else if seen_drop_z && !seen_deretract && line.starts_with(&expected_deretract) {
                seen_deretract = true;
            } else if line.starts_with("G1 ") && line.contains(" X") && line.contains(" E") {
                assert!(
                    seen_retract
                        && seen_lift_z
                        && seen_xy_travel_at_lift
                        && seen_drop_z
                        && seen_deretract,
                    "started extruding layer 0 out of order"
                );
                seen_first_extrusion = true;
                break;
            }
        }
        assert!(
            seen_retract
                && seen_lift_z
                && seen_xy_travel_at_lift
                && seen_drop_z
                && seen_deretract
                && seen_first_extrusion
        );
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
    }

    #[test]
    fn gyroid_chaining_and_post_seam_ordering_cut_cube_travel() {
        let lib = layercraft_config::ProfileLibrary::with_builtin_presets();
        let cfg = lib
            .build_print_config(
                &PrintConfig::default(),
                Some("LayerCraft CORE One+ HF 0.4mm"),
                Some("LayerCraft PLA (0.4mm HF Nozzle)"),
                Some("LayerCraft 0.20mm Balanced (0.4mm HF)"),
            )
            .unwrap()
            .config;
        let out = emit_gcode(
            &slice_single_mesh(&make_box(20.0, 20.0, 20.0), &cfg).unwrap(),
            &cfg,
        )
        .unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        let cube_retracts = count_retract_events(&out.gcode);
        assert!(
            rep.total_travel_mm < 2000.0 && cube_retracts < 120,
            "expected cube travel < 2000 mm and retracts < 120, got travel={:.1} retracts={cube_retracts}",
            rep.total_travel_mm
        );

        let mut step_tris = make_box(30.0, 30.0, 6.0).triangles;
        let mut top = make_box(16.0, 16.0, 10.0);
        top.translate(7.0, 7.0, 6.0).unwrap();
        step_tris.extend(top.triangles);
        let stepped = layercraft_geom::TriangleMesh::new(step_tris).unwrap();
        let out_step = emit_gcode(&slice_single_mesh(&stepped, &cfg).unwrap(), &cfg).unwrap();
        let (rep_step, _) = evaluate_gcode(
            &out_step.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_step.safety.is_clean(), "{:?}", rep_step.safety);
        let step_retracts = count_retract_events(&out_step.gcode);
        assert!(
            rep_step.total_travel_mm < 2400.0 && step_retracts < 120,
            "expected stepped_block travel < 2400 mm and retracts < 120, got travel={:.1} retracts={step_retracts}",
            rep_step.total_travel_mm
        );
    }

    #[test]
    fn internal_bridge_emits_type_and_kinematic_time_responds_to_accel() {
        let cube = make_box(20.0, 20.0, 8.0);
        let mut cfg_low = PrintConfig::default();
        cfg_low.process.top_shell_layers = 4;
        cfg_low.process.bottom_shell_layers = 3;
        cfg_low.process.sparse_infill_density = 0.15;
        cfg_low.process.detect_bridges = true;
        cfg_low.filament.slow_down_layer_time_s = 0.0;
        cfg_low.process.outer_wall_speed_mm_s = 120.0;
        cfg_low.process.inner_wall_speed_mm_s = 160.0;
        cfg_low.process.infill_speed_mm_s = 200.0;
        cfg_low.process.default_acceleration_mm_s2 = Some(1000.0);

        let mut cfg_high = cfg_low.clone();
        cfg_high.process.default_acceleration_mm_s2 = Some(10000.0);

        let out_low = emit_gcode(&slice_single_mesh(&cube, &cfg_low).unwrap(), &cfg_low).unwrap();
        let out_high =
            emit_gcode(&slice_single_mesh(&cube, &cfg_high).unwrap(), &cfg_high).unwrap();

        assert!(out_low.gcode.contains(";TYPE:Internal Bridge"));
        assert!(
            out_low.stats.estimated_time_s > out_high.stats.estimated_time_s + 5.0,
            "expected kinematic accel to materially change print time: low={} high={}",
            out_low.stats.estimated_time_s,
            out_high.stats.estimated_time_s
        );
    }

    #[test]
    fn cancel_object_emits_klipper_and_marlin_buddy_markers() {
        use layercraft_config::ModifierOverrides;
        use layercraft_slice::{PlateSliceObject, slice_plate_objects};

        let mut p1 = make_box(16.0, 16.0, 2.0);
        let mut p2 = make_box(16.0, 16.0, 2.0);
        p1.translate(50.0, 117.0, 0.0).unwrap();
        p2.translate(180.0, 117.0, 0.0).unwrap();

        let ov = ModifierOverrides::default();
        let objs = [
            PlateSliceObject {
                id: 1,
                name: "Part A",
                prepared_mesh: &p1,
                overrides: &ov,
            },
            PlateSliceObject {
                id: 2,
                name: "Part B",
                prepared_mesh: &p2,
                overrides: &ov,
            },
        ];

        let mut cfg = PrintConfig::default();
        cfg.machine.flavor = GcodeFlavor::Klipper;
        cfg.machine.label_objects = true;
        let plate = slice_plate_objects(&objs, &cfg, &[]).unwrap();

        let out_klipper = emit_gcode(&plate, &cfg).unwrap();
        assert!(out_klipper.gcode.contains("EXCLUDE_OBJECT_DEFINE NAME="));
        assert!(out_klipper.gcode.contains("EXCLUDE_OBJECT_START NAME="));
        assert!(out_klipper.gcode.contains("EXCLUDE_OBJECT_END NAME="));
        let (rep_k, _) = evaluate_gcode(
            &out_klipper.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_k.safety.is_clean(), "{:?}", rep_k.safety);
        assert!(rep_k.object_label_commands_count >= 6);

        cfg.machine.flavor = GcodeFlavor::MarlinBuddy;
        let out_buddy = emit_gcode(&plate, &cfg).unwrap();
        assert!(out_buddy.gcode.contains("M486 T2"));
        assert!(out_buddy.gcode.contains("M486 A"));
        assert!(out_buddy.gcode.contains("M486 S0"));
        assert!(out_buddy.gcode.contains("M486 S1"));
        assert!(out_buddy.gcode.contains("M486 S-1"));
        let before_l0 = out_buddy.gcode.split(";LAYER_CHANGE").next().unwrap();
        assert!(before_l0.contains("M486 T2\nM486 S0\nM486 A"));
        assert!(before_l0.contains("\nM486 S1\nM486 A"));
        assert!(before_l0.trim_end().ends_with("M486 S-1"));
        let (rep_b, _) = evaluate_gcode(
            &out_buddy.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_b.safety.is_clean(), "{:?}", rep_b.safety);
        assert!(rep_b.object_label_commands_count >= 6);

        cfg.machine.label_objects = false;
        let out_off = emit_gcode(&plate, &cfg).unwrap();
        assert!(!out_off.gcode.contains("M486"));
        assert!(!out_off.gcode.contains("EXCLUDE_OBJECT"));
    }

    #[test]
    fn mid_layer_fan_boosts_for_bridge_and_restores_on_next_path() {
        use layercraft_geom::{ExPolygon, Point2, Polygon};
        use layercraft_slice::SlicedLayer;

        let cfg = PrintConfig::default();
        let plate = SlicedPlate {
            layers: vec![SlicedLayer {
                index: 2,
                z_top_mm: 0.6,
                height_mm: 0.2,
                slice_regions: vec![ExPolygon::new(
                    Polygon::new(vec![
                        Point2::from_mm(40.0, 40.0).unwrap(),
                        Point2::from_mm(90.0, 40.0).unwrap(),
                        Point2::from_mm(90.0, 60.0).unwrap(),
                        Point2::from_mm(40.0, 60.0).unwrap(),
                    ]),
                    vec![],
                )],
                paths: vec![
                    ExtrusionPath {
                        role: ExtrusionRole::OuterWall,
                        width_mm: 0.42,
                        point_widths_mm: Vec::new(),
                        height_mm: 0.2,
                        speed_mm_s: 60.0,
                        flow_ratio: 1.0,
                        points: vec![
                            Point2::from_mm(45.0, 45.0).unwrap(),
                            Point2::from_mm(60.0, 45.0).unwrap(),
                        ],
                        closed: false,
                        object_id: None,
                        fan_percent: None,
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    },
                    ExtrusionPath {
                        role: ExtrusionRole::Bridge,
                        width_mm: 0.42,
                        point_widths_mm: Vec::new(),
                        height_mm: 0.2,
                        speed_mm_s: 30.0,
                        flow_ratio: 1.0,
                        points: vec![
                            Point2::from_mm(65.0, 45.0).unwrap(),
                            Point2::from_mm(80.0, 45.0).unwrap(),
                        ],
                        closed: false,
                        object_id: None,
                        fan_percent: Some(100),
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    },
                    ExtrusionPath {
                        role: ExtrusionRole::SparseInfill,
                        width_mm: 0.45,
                        point_widths_mm: Vec::new(),
                        height_mm: 0.2,
                        speed_mm_s: 80.0,
                        flow_ratio: 1.0,
                        points: vec![
                            Point2::from_mm(82.0, 50.0).unwrap(),
                            Point2::from_mm(45.0, 50.0).unwrap(),
                        ],
                        closed: false,
                        object_id: None,
                        fan_percent: None,
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    },
                ],
                fan_percent: 40,
                estimated_time_s: 2.0,
                object_id: None,
            }],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };

        let out = emit_gcode(&plate, &cfg).unwrap();
        let fan_lines: Vec<&str> = out
            .gcode
            .lines()
            .map(str::trim)
            .filter(|l| l.starts_with("M106") || *l == "M107")
            .collect();
        // Expect initial M107 (disable_fan_first_layers), layer start M106 S102 (40%),
        // bridge boost M106 S255 (100%), and restore M106 S102 (40%), plus final M107.
        let base_idx = fan_lines.iter().position(|&l| l == "M106 S102").unwrap();
        let boost_idx = fan_lines
            .iter()
            .skip(base_idx + 1)
            .position(|&l| l == "M106 S255")
            .unwrap()
            + base_idx
            + 1;
        let restore_idx = fan_lines
            .iter()
            .skip(boost_idx + 1)
            .position(|&l| l == "M106 S102")
            .unwrap()
            + boost_idx
            + 1;
        assert!(
            base_idx < boost_idx && boost_idx < restore_idx,
            "fan sequence: {fan_lines:?}"
        );
    }

    #[test]
    fn z_events_emit_pause_filament_change_and_custom_gcode() {
        use layercraft_config::LayerZEvent;

        let mesh = make_box(12.0, 12.0, 4.0);
        let mut cfg = PrintConfig::default();
        cfg.machine.flavor = GcodeFlavor::MarlinBuddy;
        cfg.process.z_events = vec![
            LayerZEvent {
                z_mm: 1.0,
                action: ZEventAction::Pause,
                message: Some("Insert nut".to_owned()),
                custom_gcode: None,
            },
            LayerZEvent {
                z_mm: 2.0,
                action: ZEventAction::FilamentChange,
                message: None,
                custom_gcode: None,
            },
            LayerZEvent {
                z_mm: 3.0,
                action: ZEventAction::CustomGcode,
                message: None,
                custom_gcode: Some("M118 Z={layer_z}".to_owned()),
            },
        ];

        let plate = slice_single_mesh(&mesh, &cfg).unwrap();
        let out_buddy = emit_gcode(&plate, &cfg).unwrap();
        assert!(out_buddy.gcode.contains("M117 Insert nut"));
        assert!(out_buddy.gcode.contains("M601"));
        assert!(out_buddy.gcode.contains("M600"));
        assert!(out_buddy.gcode.contains("M118 Z=3"));
        let (rep, _) = evaluate_gcode(
            &out_buddy.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.z_event_commands_count, 3);

        cfg.machine.flavor = GcodeFlavor::Klipper;
        let out_klipper = emit_gcode(&plate, &cfg).unwrap();
        assert!(out_klipper.gcode.contains("\nPAUSE\n"));
    }

    #[test]
    fn sequential_by_object_gcode_clears_height_and_passes_safety() {
        use layercraft_config::ModifierOverrides;
        use layercraft_slice::{PlateSliceObject, slice_plate_objects};

        let mut p1 = make_box(16.0, 16.0, 4.0);
        let mut p2 = make_box(16.0, 16.0, 6.0);
        p1.translate(50.0, 117.0, 0.0).unwrap();
        p2.translate(180.0, 117.0, 0.0).unwrap();

        let ov = ModifierOverrides::default();
        let objs = [
            PlateSliceObject {
                id: 1,
                name: "Short",
                prepared_mesh: &p1,
                overrides: &ov,
            },
            PlateSliceObject {
                id: 2,
                name: "Tall",
                prepared_mesh: &p2,
                overrides: &ov,
            },
        ];

        let mut cfg = PrintConfig::default();
        cfg.process.print_sequence = PrintSequence::ByObject;
        let plate = slice_plate_objects(&objs, &cfg, &[]).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();

        assert!(out.gcode.contains(";SEQUENTIAL_OBJECT_CHANGE"));
        let seq_pos = out.gcode.find(";SEQUENTIAL_OBJECT_CHANGE").unwrap();
        let after_seq = &out.gcode[seq_pos..];
        let lift_pos = after_seq.find("G0 Z6.000").unwrap();
        let obj2_drop_pos = after_seq.find("G0 Z0.200").unwrap();
        assert!(
            lift_pos < obj2_drop_pos,
            "expected Z clearance lift before dropping to object 2"
        );

        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert_eq!(rep.safety.z_regressions, 0);
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert!(
            rep.max_z_mm >= 5.9,
            "expected tallest object max Z, got {}",
            rep.max_z_mm
        );
    }

    #[test]
    fn final_layer_wipe_retracts_before_custom_end_gcode() {
        let lib = layercraft_config::ProfileLibrary::with_builtin_presets();
        let cfg = lib
            .build_print_config(
                &PrintConfig::default(),
                Some("LayerCraft CORE One+ HF 0.4mm"),
                Some("LayerCraft PETG (0.4mm HF Nozzle)"),
                Some("LayerCraft 0.20mm Balanced (0.4mm HF)"),
            )
            .unwrap()
            .config;
        let out = emit_gcode(
            &slice_single_mesh(&make_box(20.0, 20.0, 2.0), &cfg).unwrap(),
            &cfg,
        )
        .unwrap();

        let last_layer = out.gcode.rsplit(";LAYER_CHANGE").next().unwrap();
        let wipe_start = last_layer.rfind(";WIPE_START").unwrap();
        let wipe_end = last_layer.rfind(";WIPE_END").unwrap();
        let m73_end = last_layer.find("M73 P100 R0").unwrap();
        let z_lift = last_layer.find("G1 Z4 F720").unwrap();
        let park = last_layer.find("G1 X242 Y211 F10200").unwrap();
        assert!(wipe_start < wipe_end);
        assert!(
            last_layer[wipe_start..wipe_end].contains("E-"),
            "expected negative E wipe move before end_gcode: {}",
            &last_layer[wipe_start..wipe_end]
        );
        assert!(wipe_end < m73_end && m73_end < z_lift && z_lift < park);

        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
    }

    #[test]
    fn layer_change_wipes_and_retracts_before_z_lift_with_inward_outer_wall_tuck() {
        let lib = layercraft_config::ProfileLibrary::with_builtin_presets();
        let mut cfg = lib
            .build_print_config(
                &PrintConfig::default(),
                Some("LayerCraft CORE One+ HF 0.4mm"),
                Some("LayerCraft PETG (0.4mm HF Nozzle)"),
                Some("LayerCraft 0.20mm Balanced (0.4mm HF)"),
            )
            .unwrap()
            .config;
        cfg.process.scarf_seam.enabled = true;
        cfg.process.ironing.mode = layercraft_config::IroningType::TopmostSurface;
        cfg.process.arc_fitting = true;

        let cyl = make_cylinder(10.0, 4.0, 48);
        let plate = slice_single_mesh(&cyl, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.safety.z_regressions, 0);
        assert!(rep.wipe_moves_count > 0);
        assert!(rep.z_hop_count > 0);
        assert!(
            (rep.total_filament_volume_mm3 - out.stats.filament_volume_mm3).abs() < 1.0,
            "volume mismatch"
        );

        let cx = 0.5 * cfg.machine.bed_width_mm;
        let cy = 0.5 * cfg.machine.bed_depth_mm;
        let lines: Vec<&str> = out.gcode.lines().collect();

        let parse_val = |line: &str, key: char| -> Option<f64> {
            line.split_whitespace()
                .find_map(|tok| tok.strip_prefix(key).and_then(|s| s.parse::<f64>().ok()))
        };

        let mut cur_x = 0.0;
        let mut cur_y = 0.0;
        let mut cur_z = 0.0;
        let mut retracted = false;
        let mut awaiting_scarf_retract = false;
        let mut last_extrude_e_per_mm: Option<f64> = None;
        let mut layer_change_scarf_transitions = 0usize;

        let mut idx = 0usize;
        while idx < lines.len() {
            let l = lines[idx].trim();
            if l == ";SCARF_END" {
                awaiting_scarf_retract = true;
                let scarf_end_r = (cur_x - cx).hypot(cur_y - cy);
                let tail_rate =
                    last_extrude_e_per_mm.expect("expected Phase C extrusion before SCARF_END");
                assert!(
                    tail_rate >= 0.002,
                    "ultra-starved Phase C tail right before SCARF_END at line {idx}: E/mm={tail_rate:.5}"
                );
                // Inspect whether this scarf end leads directly into a ;LAYER_CHANGE.
                let mut look = idx + 1;
                let mut saw_wipe_start = false;
                let mut saw_wipe_end = false;
                let mut saw_pre_retract = false;
                let mut saw_type_before_layer = false;
                let mut wipe_xy_radii = Vec::new();
                let mut wx_track = cur_x;
                let mut wy_track = cur_y;
                while look < lines.len() {
                    let nl = lines[look].trim();
                    if nl == ";LAYER_CHANGE" {
                        break;
                    }
                    if nl.starts_with(";TYPE:") {
                        saw_type_before_layer = true;
                        break;
                    }
                    if nl == ";WIPE_START" {
                        saw_wipe_start = true;
                    } else if nl == ";WIPE_END" {
                        saw_wipe_end = true;
                    } else if saw_wipe_start && !saw_wipe_end && nl.starts_with("G1 ") {
                        let nx = parse_val(nl, 'X');
                        let ny = parse_val(nl, 'Y');
                        let ne = parse_val(nl, 'E');
                        if nx.is_none() && ny.is_none() && ne.is_some_and(|e| e < 0.0) {
                            saw_pre_retract = true;
                        }
                        if nx.is_some() || ny.is_some() {
                            if let Some(x) = nx {
                                wx_track = x;
                            }
                            if let Some(y) = ny {
                                wy_track = y;
                            }
                            wipe_xy_radii.push((wx_track - cx).hypot(wy_track - cy));
                        }
                    }
                    look += 1;
                }
                if !saw_type_before_layer
                    && look < lines.len()
                    && lines[look].trim() == ";LAYER_CHANGE"
                {
                    assert!(
                        saw_wipe_start && saw_wipe_end,
                        "missing wipe before LAYER_CHANGE at line {idx}"
                    );
                    assert!(
                        saw_pre_retract,
                        "expected in-place pre-retract inside wipe block at line {idx}"
                    );
                    assert!(
                        !wipe_xy_radii.is_empty(),
                        "expected XY wipe moves inside wipe block at line {idx}"
                    );
                    for (step_i, &wr) in wipe_xy_radii.iter().enumerate() {
                        assert!(
                            wr < scarf_end_r - 0.25,
                            "expected every wipe XY move (step {step_i}) strictly inward < {scarf_end_r:.3} - 0.25, got {wr:.3} (all: {wipe_xy_radii:?})"
                        );
                    }

                    // Verify next layer performs one single combined Z-lift to layer_z + z_hop_mm.
                    let mut next_z_decl = None;
                    let mut z_lifts_before_travel = Vec::new();
                    let mut k = look + 1;
                    while k < lines.len() {
                        let ml = lines[k].trim();
                        if let Some(rest) = ml.strip_prefix(";Z:") {
                            next_z_decl = rest.trim().parse::<f64>().ok();
                        } else if ml.starts_with("G0 ") && (ml.contains(" X") || ml.contains(" Y"))
                        {
                            break;
                        } else if ml.starts_with("G0 ")
                            && ml.contains(" Z")
                            && let Some(z) = parse_val(ml, 'Z')
                        {
                            z_lifts_before_travel.push(z);
                        }
                        k += 1;
                    }
                    let expected_hop_z = next_z_decl.expect("next ;Z:") + cfg.machine.z_hop_mm;
                    assert_eq!(
                        z_lifts_before_travel.len(),
                        1,
                        "expected single combined Z-lift before travel, got {z_lifts_before_travel:?}"
                    );
                    assert!(
                        (z_lifts_before_travel[0] - expected_hop_z).abs() < 1e-3,
                        "expected combined lift to {expected_hop_z:.3}, got {:?}",
                        z_lifts_before_travel[0]
                    );
                    layer_change_scarf_transitions += 1;
                }
            }
            if !l.starts_with(';') && (l.starts_with("G0 ") || l.starts_with("G1 ")) {
                let nx = parse_val(l, 'X');
                let ny = parse_val(l, 'Y');
                let nz = parse_val(l, 'Z');
                let ne = parse_val(l, 'E');
                if l.starts_with("G0 ")
                    && let Some(z) = nz
                    && z > cur_z + 1e-4
                    && awaiting_scarf_retract
                {
                    assert!(
                        retracted,
                        "unretracted Z-lift after SCARF_END at line {idx}: {l}"
                    );
                    awaiting_scarf_retract = false;
                }
                if let Some(e) = ne {
                    if e < -1e-6 {
                        retracted = true;
                        awaiting_scarf_retract = false;
                    } else if e > 1e-6 && nx.is_none() && ny.is_none() {
                        retracted = false;
                    } else if e > 1e-6 && (nx.is_some() || ny.is_some()) {
                        awaiting_scarf_retract = false;
                        let tx = nx.unwrap_or(cur_x);
                        let ty = ny.unwrap_or(cur_y);
                        let seg_len = (tx - cur_x).hypot(ty - cur_y);
                        if seg_len > 1e-6 {
                            last_extrude_e_per_mm = Some(e / seg_len);
                        }
                    }
                }
                if let Some(x) = nx {
                    cur_x = x;
                }
                if let Some(y) = ny {
                    cur_y = y;
                }
                if let Some(z) = nz {
                    cur_z = z;
                }
            }
            idx += 1;
        }
        assert!(
            layer_change_scarf_transitions >= 5,
            "expected several SCARF_END -> LAYER_CHANGE transitions, got {layer_change_scarf_transitions}"
        );
    }

    #[test]
    fn inward_wipe_tuck_skips_thin_rib_and_stays_inside_slice() {
        let mut cfg = PrintConfig::default();
        cfg.machine.relative_extrusion = true;
        cfg.machine.retraction_length_mm = 0.8;
        cfg.machine.wipe_on_retract = true;
        cfg.machine.wipe_distance_mm = 2.0;
        cfg.machine.z_hop_mm = 0.4;
        cfg.process.outer_wall_width_mm = 0.45;

        let rib = make_box(20.0, 0.5, 2.0);
        let plate = slice_single_mesh(&rib, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert!(rep.wipe_moves_count > 0);

        let cx = 0.5 * cfg.machine.bed_width_mm;
        let cy = 0.5 * cfg.machine.bed_depth_mm;
        let mut in_wipe = false;
        for raw in out.gcode.lines() {
            let l = raw.trim();
            if l == ";WIPE_START" {
                in_wipe = true;
            } else if l == ";WIPE_END" {
                in_wipe = false;
            } else if in_wipe && l.starts_with("G1 ") {
                for tok in l.split_whitespace() {
                    if let Some(x_str) = tok.strip_prefix('X')
                        && let Ok(x) = x_str.parse::<f64>()
                    {
                        assert!(
                            (x - cx).abs() <= 10.05,
                            "wipe X {x} exited thin rib bounds around cx={cx}"
                        );
                    }
                    if let Some(y_str) = tok.strip_prefix('Y')
                        && let Ok(y) = y_str.parse::<f64>()
                    {
                        assert!(
                            (y - cy).abs() <= 0.30,
                            "wipe Y {y} exited thin rib Y-bounds around cy={cy}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn raft_brim_and_draft_shield_emit_clean_gcode() {
        let mut cfg = PrintConfig::default();
        cfg.process.raft_layers = 2;
        cfg.process.raft_expansion_mm = 3.0;
        cfg.process.raft_contact_z_distance_mm = 0.2;
        cfg.process.draft_shield = layercraft_config::DraftShieldMode::Enabled;

        let cube = make_box(15.0, 15.0, 4.0);
        let plate = slice_single_mesh(&cube, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        assert!(out.gcode.contains(";TYPE:Raft"));
        assert!(out.gcode.contains(";TYPE:Skirt"));

        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert!(
            rep.feature_volumes_mm3.get("Raft").copied().unwrap_or(0.0) > 0.0,
            "expected positive Raft extrusion volume"
        );
        assert!(
            rep.feature_volumes_mm3.get("Skirt").copied().unwrap_or(0.0) > 0.0,
            "expected positive Skirt/DraftShield extrusion volume"
        );

        let bg = bgcode::encode_bgcode(&out, &cfg, &bgcode::BgcodeOptions::default())
            .expect("bgcode encode with raft");
        let parsed = bgcode::decode_bgcode(&bg).unwrap();
        assert_eq!(
            parsed
                .slicer_metadata
                .get("raft_layers")
                .map(String::as_str),
            Some("2")
        );

        let mut brim_cfg = PrintConfig::default();
        brim_cfg.process.brim_type = layercraft_config::BrimType::OuterAndInner;
        brim_cfg.process.brim_width_mm = 3.0;
        brim_cfg.process.brim_object_gap_mm = 0.15;
        let w_bot = make_box(20.0, 5.5, 4.0);
        let mut w_top = make_box(20.0, 5.5, 4.0);
        w_top.translate(0.0, 14.5, 0.0).unwrap();
        let mut w_left = make_box(5.5, 10.0, 4.0);
        w_left.translate(0.0, 5.0, 0.0).unwrap();
        let mut w_right = make_box(5.5, 10.0, 4.0);
        w_right.translate(14.5, 5.0, 0.0).unwrap();
        let frame = TriangleMesh::merge(&[w_bot, w_top, w_left, w_right]).unwrap();
        let tube_plate = slice_single_mesh(&frame, &brim_cfg).unwrap();
        let tube_gcode = emit_gcode(&tube_plate, &brim_cfg).unwrap();
        assert!(tube_gcode.gcode.contains(";TYPE:Brim"));
        let (tube_rep, _) = evaluate_gcode(
            &tube_gcode.gcode,
            brim_cfg.filament.diameter_mm,
            brim_cfg.machine.bed_width_mm,
            brim_cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(tube_rep.safety.is_clean(), "{:?}", tube_rep.safety);
    }

    #[test]
    fn slope_and_spiral_z_hop_emit_clean_multi_axis_lifts() {
        let b1 = make_box(10.0, 10.0, 2.0);
        let mut b2 = make_box(10.0, 10.0, 2.0);
        b2.translate(30.0, 0.0, 0.0).unwrap();
        let mesh = TriangleMesh::merge(&[b1, b2]).unwrap();

        let mut base = PrintConfig::default();
        base.machine.retraction_length_mm = 0.8;
        base.machine.z_hop_mm = 0.4;
        let plate = slice_single_mesh(&mesh, &base).unwrap();

        let mut cfg_slope = base.clone();
        cfg_slope.machine.z_hop_type = ZHopType::Slope;
        let out_slope = emit_gcode(&plate, &cfg_slope).unwrap();
        let (rep_slope, _) = evaluate_gcode(
            &out_slope.gcode,
            cfg_slope.filament.diameter_mm,
            cfg_slope.machine.bed_width_mm,
            cfg_slope.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_slope.safety.is_clean(), "{:?}", rep_slope.safety);
        assert!(rep_slope.z_hop_count > 0);
        assert!(
            out_slope
                .gcode
                .lines()
                .any(|l| l.starts_with("G0 X") && l.contains(" Y") && l.contains(" Z"))
        );

        let mut cfg_spiral = base.clone();
        cfg_spiral.machine.z_hop_type = ZHopType::Spiral;
        let out_spiral = emit_gcode(&plate, &cfg_spiral).unwrap();
        let (rep_spiral, _) = evaluate_gcode(
            &out_spiral.gcode,
            cfg_spiral.filament.diameter_mm,
            cfg_spiral.machine.bed_width_mm,
            cfg_spiral.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_spiral.safety.is_clean(), "{:?}", rep_spiral.safety);
        assert_eq!(rep_spiral.z_hop_count, rep_slope.z_hop_count);
        let spiral_z_moves = out_spiral
            .gcode
            .lines()
            .filter(|l| l.starts_with("G0 X") && l.contains(" Y") && l.contains(" Z"))
            .count();
        assert!(spiral_z_moves >= SPIRAL_Z_HOP_SEGMENTS);

        // Tiny bed safely falls back to normal vertical Z-hop without clamping failure.
        let mut cfg_tiny = base;
        cfg_tiny.machine.bed_width_mm = 1.5;
        cfg_tiny.machine.bed_depth_mm = 1.5;
        cfg_tiny.machine.z_hop_type = ZHopType::Spiral;
        let tiny_box = make_box(1.0, 1.0, 0.8);
        let tiny_plate = slice_single_mesh(&tiny_box, &cfg_tiny).unwrap();
        let out_tiny = emit_gcode(&tiny_plate, &cfg_tiny).unwrap();
        let (rep_tiny, _) = evaluate_gcode(
            &out_tiny.gcode,
            cfg_tiny.filament.diameter_mm,
            cfg_tiny.machine.bed_width_mm,
            cfg_tiny.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_tiny.safety.is_clean(), "{:?}", rep_tiny.safety);
    }

    #[test]
    fn reduce_infill_retraction_max_distance_caps_unretracted_jumps() {
        let box_mesh = make_box(40.0, 40.0, 6.0);
        let mut cfg_unbounded = PrintConfig::default();
        cfg_unbounded.machine.relative_extrusion = true;
        cfg_unbounded.machine.retraction_length_mm = 0.8;
        cfg_unbounded.process.reduce_infill_retraction = true;
        cfg_unbounded
            .process
            .reduce_infill_retraction_max_distance_mm = 0.0;
        cfg_unbounded.process.sparse_infill_pattern = layercraft_config::InfillPattern::Cubic;
        cfg_unbounded.process.sparse_infill_density = 0.20;
        let plate = slice_single_mesh(&box_mesh, &cfg_unbounded).unwrap();

        let out_unbounded = emit_gcode(&plate, &cfg_unbounded).unwrap();

        let mut cfg_default_cap = cfg_unbounded.clone();
        cfg_default_cap
            .process
            .reduce_infill_retraction_max_distance_mm = 8.0;
        let out_default_cap = emit_gcode(&plate, &cfg_default_cap).unwrap();

        let unbounded_ret = count_retract_events(&out_unbounded.gcode);
        let default_cap_ret = count_retract_events(&out_default_cap.gcode);
        assert!(
            default_cap_ret > unbounded_ret,
            "expected default 8mm cap to add retractions for long infill jumps: default_cap={default_cap_ret}, unbounded={unbounded_ret}"
        );
    }

    #[test]
    fn print_quality_v3_enclosure_cutout_and_holes_emit_clean_gcode() {
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.2;
        cfg.process.first_layer_height_mm = 0.2;
        cfg.process.wall_loops = 2;
        cfg.process.top_shell_layers = 2;
        cfg.process.bottom_shell_layers = 2;
        cfg.process.outer_wall_speed_mm_s = 120.0;
        cfg.process.inner_wall_speed_mm_s = 160.0;
        cfg.process.infill_speed_mm_s = 160.0;
        cfg.process.bridge_speed_mm_s = 30.0;
        cfg.process.overhang_speed_mm_s = 25.0;
        cfg.process.small_perimeter_threshold_mm = 6.5;
        cfg.process.small_perimeter_speed_mm_s = Some(35.0);
        cfg.process.only_one_wall_top = true;
        cfg.process.outer_wall_speed_smoothing = true;
        cfg.process.outer_wall_max_speed_step_mm_s = 15.0;
        cfg.filament.max_volumetric_speed_mm3_s = 24.0;
        cfg.filament.fan_min_percent = 30;
        cfg.filament.fan_max_percent = 100;
        cfg.filament.bridge_fan_percent = 100;
        cfg.filament.slow_down_layer_time_s = 6.0;
        cfg.filament.slow_down_min_speed_mm_s = 20.0;

        // Build a stepped base slab + bridged cutout arch + small 4x4mm tower.
        let mut slab = make_box(40.0, 40.0, 0.8);
        slab.translate(60.0, 60.0, 0.0).unwrap();
        let mut pillar_l = make_box(6.0, 5.0, 1.0);
        pillar_l.translate(60.0, 60.0, 0.8).unwrap();
        let mut pillar_r = make_box(6.0, 5.0, 1.0);
        pillar_r.translate(76.0, 60.0, 0.8).unwrap();
        let mut cap = make_box(22.0, 5.0, 0.6);
        cap.translate(60.0, 60.0, 1.8).unwrap();
        let mut small_tower = make_box(4.0, 4.0, 2.2);
        small_tower.translate(120.0, 80.0, 0.0).unwrap();
        let mesh = TriangleMesh::merge(&[slab, pillar_l, pillar_r, cap, small_tower]).unwrap();

        let plate = layercraft_slice::slice_prepared_mesh(&mesh, &cfg).unwrap();
        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);

        // Verify small-perimeter wall extrusion moves on the 4x4 tower (120..124, 80..84) at Z >= 0.4
        // stay <= 35 mm/s (F2100).
        let mut cur_z = 0.0_f64;
        let mut is_wall = false;
        let tower_feeds: Vec<f64> = out
            .gcode
            .lines()
            .filter_map(|line| {
                if let Some(ty) = line.strip_prefix(";TYPE:") {
                    let ty = ty.trim();
                    is_wall = ty == "Outer wall" || ty == "Inner wall";
                    return None;
                }
                let mut x = None;
                let mut y = None;
                let mut f = None;
                for tok in line.split_whitespace() {
                    if let Some(v) = tok.strip_prefix('Z')
                        && let Ok(zv) = v.parse::<f64>()
                    {
                        cur_z = zv;
                    } else if let Some(v) = tok.strip_prefix('X') {
                        x = v.parse::<f64>().ok();
                    } else if let Some(v) = tok.strip_prefix('Y') {
                        y = v.parse::<f64>().ok();
                    } else if let Some(v) = tok.strip_prefix('F') {
                        f = v.parse::<f64>().ok();
                    }
                }
                if !is_wall || !line.starts_with("G1 ") || !line.contains(" E") || cur_z < 0.35 {
                    return None;
                }
                if let (Some(xv), Some(yv), Some(fv)) = (x, y, f)
                    && (119.5..=124.5).contains(&xv)
                    && (79.5..=84.5).contains(&yv)
                {
                    return Some(fv);
                }
                None
            })
            .collect();
        assert!(!tower_feeds.is_empty());
        assert!(
            tower_feeds.iter().all(|&f| f <= 35.0 * 60.0 + 5.0),
            "expected small-tower wall feedrates <= 2100 mm/min, got {:?}",
            tower_feeds
        );

        // Verify Bridge/OverhangWall emit boosted fan M106 S255 around cutout bridge.
        assert!(out.gcode.contains("M106 S255"));
    }

    #[test]
    fn wave_crest_tile_planar_vs_conformal_gcode_and_bgcode_roundtrip() {
        use layercraft_mesh::{SampleShape, build_sample_shape};

        let raw_tile = build_sample_shape(SampleShape::WaveCrestTile).unwrap();

        // 1. Planar baseline must emit zero non-planar segments and zero collisions.
        let mut cfg_planar = PrintConfig::default();
        cfg_planar.non_planar.enabled = false;
        cfg_planar.process.arc_fitting = true;
        let plate_planar = slice_single_mesh(&raw_tile, &cfg_planar).unwrap();
        let out_planar = emit_gcode(&plate_planar, &cfg_planar).unwrap();
        let (rep_planar, _) = evaluate_gcode(
            &out_planar.gcode,
            cfg_planar.filament.diameter_mm,
            cfg_planar.machine.bed_width_mm,
            cfg_planar.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep_planar.safety.is_clean(), "{:?}", rep_planar.safety);
        assert_eq!(rep_planar.non_planar_extrusion_segments, 0);
        assert_eq!(rep_planar.max_non_planar_slope_deg, 0.0);
        assert_eq!(rep_planar.nozzle_cone_collisions, 0);
        assert!(!out_planar.gcode.contains(";NONPLANAR_LAYER"));

        // 2. Conformal Top across Klipper, Marlin, and MarlinBuddy + .bgcode v1 roundtrip.
        for flavor in [
            GcodeFlavor::Klipper,
            GcodeFlavor::Marlin,
            GcodeFlavor::MarlinBuddy,
        ] {
            let mut cfg = PrintConfig::default();
            cfg.machine.flavor = flavor;
            cfg.machine.thumbnails = vec![layercraft_config::ThumbnailSize {
                width: 64,
                height: 64,
                format: ThumbnailFormat::Png,
            }];
            cfg.process.arc_fitting = true;
            cfg.filament.max_volumetric_speed_mm3_s = 12.0;
            cfg.non_planar.enabled = true;

            let plate = slice_single_mesh(&raw_tile, &cfg).unwrap();
            let out = emit_gcode(&plate, &cfg).unwrap();
            assert!(out.gcode.contains(";NONPLANAR_LAYER"), "flavor={flavor:?}");

            // Arc fitting must be bypassed on non-planar layers (no G2/G3 after first ;NONPLANAR_LAYER).
            let np_section = out.gcode.split(";NONPLANAR_LAYER").nth(1).unwrap();
            assert!(
                !np_section
                    .lines()
                    .any(|l| l.starts_with("G2 ") || l.starts_with("G3 ")),
                "unexpected G2/G3 arc on non-planar layer for flavor={flavor:?}"
            );

            let (rep, _) = evaluate_gcode(
                &out.gcode,
                cfg.filament.diameter_mm,
                cfg.machine.bed_width_mm,
                cfg.machine.bed_depth_mm,
            )
            .unwrap();
            assert!(
                rep.safety.is_clean(),
                "flavor={flavor:?} safety={:?}",
                rep.safety
            );
            assert!(
                rep.non_planar_extrusion_segments > 0,
                "flavor={flavor:?} expected non_planar_extrusion_segments > 0"
            );
            assert!(
                rep.max_non_planar_slope_deg > 2.0 && rep.max_non_planar_slope_deg <= 15.5,
                "flavor={flavor:?} unexpected max_non_planar_slope_deg={}",
                rep.max_non_planar_slope_deg
            );
            assert_eq!(
                rep.nozzle_cone_collisions,
                0,
                "flavor={flavor:?} reported {} collisions (np_segs={}, max_slope={:.2}deg, safety={:?}, max_flow={:.2})",
                rep.nozzle_cone_collisions,
                rep.non_planar_extrusion_segments,
                rep.max_non_planar_slope_deg,
                rep.safety,
                rep.max_volumetric_flow_mm3_s,
            );
            assert!(
                rep.max_volumetric_flow_mm3_s <= cfg.filament.max_volumetric_speed_mm3_s + 0.05,
                "flavor={flavor:?} volumetric flow {} exceeded cap {}",
                rep.max_volumetric_flow_mm3_s,
                cfg.filament.max_volumetric_speed_mm3_s
            );
            assert!(
                (rep.total_filament_volume_mm3 - out.stats.filament_volume_mm3).abs() < 1.0,
                "flavor={flavor:?} volume mismatch: eval={} vs emit={}",
                rep.total_filament_volume_mm3,
                out.stats.filament_volume_mm3
            );

            // .bgcode v1 encode/decode roundtrip + re-eval.
            let bg = encode_bgcode(&out, &cfg, &BgcodeOptions::default()).unwrap();
            assert!(is_bgcode(&bg));
            let dec = decode_bgcode(&bg).unwrap();
            assert_eq!(dec.thumbnails.len(), 1);
            let (rep_bg, _) = evaluate_gcode(
                &dec.gcode,
                cfg.filament.diameter_mm,
                cfg.machine.bed_width_mm,
                cfg.machine.bed_depth_mm,
            )
            .unwrap();
            assert!(rep_bg.safety.is_clean());
            assert_eq!(
                rep_bg.non_planar_extrusion_segments,
                rep.non_planar_extrusion_segments
            );
            assert_eq!(rep_bg.nozzle_cone_collisions, 0);
            println!(
                "WaveCrestTile[{flavor:?}]: layers={}, np_segs={}, max_slope={:.2}deg, collisions={}, max_flow={:.2}mm3/s, vol={:.2}mm3, travel={:.2}mm",
                rep.active_layer_count,
                rep.non_planar_extrusion_segments,
                rep.max_non_planar_slope_deg,
                rep.nozzle_cone_collisions,
                rep.max_volumetric_flow_mm3_s,
                rep.total_filament_volume_mm3,
                rep.total_travel_mm
            );
        }
    }

    #[test]
    fn non_planar_3d_extrusion_computes_3d_e_height_and_caps_flow() {
        let mut cfg = PrintConfig::default();
        cfg.machine.relative_extrusion = true;
        cfg.machine.start_gcode = None;
        cfg.machine.end_gcode = None;
        cfg.process.arc_fitting = true;
        cfg.filament.max_volumetric_speed_mm3_s = 6.0;

        // 20 mm XY move climbing 5.0 mm in Z (~14.0 deg) with varying point heights [0.20, 0.16],
        // followed by a flat 10 mm move where Z stays constant (must omit redundant Z).
        let plate = SlicedPlate {
            layers: vec![SlicedLayer {
                index: 0,
                z_top_mm: 5.2,
                height_mm: 0.20,
                slice_regions: Vec::new(),
                paths: vec![ExtrusionPath {
                    role: ExtrusionRole::TopSurface,
                    width_mm: 0.45,
                    point_widths_mm: Vec::new(),
                    height_mm: 0.20,
                    speed_mm_s: 200.0,
                    flow_ratio: 1.0,
                    points: vec![
                        Point2::from_mm(50.0, 50.0).unwrap(),
                        Point2::from_mm(70.0, 50.0).unwrap(),
                        Point2::from_mm(80.0, 50.0).unwrap(),
                    ],
                    closed: false,
                    object_id: None,
                    fan_percent: None,
                    point_z_mm: vec![0.20, 5.20, 5.20],
                    point_heights_mm: vec![0.20, 0.16, 0.16],
                    z_top_mm_override: None,
                }],
                fan_percent: 0,
                estimated_time_s: 1.0,
                object_id: None,
            }],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };

        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "{:?}", rep.safety);
        assert_eq!(rep.non_planar_extrusion_segments, 2);
        assert_eq!(rep.nozzle_cone_collisions, 0);
        assert!(
            rep.max_volumetric_flow_mm3_s <= cfg.filament.max_volumetric_speed_mm3_s + 0.05,
            "flow {} exceeded cap 6.0",
            rep.max_volumetric_flow_mm3_s
        );

        let expected_e1 = extrusion_delta_mm(
            20.0_f64.hypot(5.0),
            0.45,
            0.5 * (0.20 + 0.16),
            cfg.filament.diameter_mm,
        );
        let expected_e2 = extrusion_delta_mm(10.0, 0.45, 0.16, cfg.filament.diameter_mm);
        let expected_total_e = expected_e1 + expected_e2;
        assert!(
            (out.stats.filament_length_mm - expected_total_e).abs() < 0.01,
            "expected 3D E {expected_total_e:.4}, got {:.4}",
            out.stats.filament_length_mm
        );

        let g1_moves: Vec<&str> = out
            .gcode
            .lines()
            .filter(|l| l.starts_with("G1 X") && l.contains(" E"))
            .collect();
        assert_eq!(g1_moves.len(), 2);
        assert!(
            g1_moves[0].contains("Z5.200"),
            "expected Z5.200 on sloped move, got {}",
            g1_moves[0]
        );
        assert!(
            !g1_moves[1].contains(" Z"),
            "expected no redundant Z on flat segment, got {}",
            g1_moves[1]
        );
    }

    #[test]
    fn heightfield_lifts_travel_cleanly_over_deposited_ridge_and_descends() {
        let mut cfg = PrintConfig::default();
        cfg.machine.start_gcode = None;
        cfg.machine.end_gcode = None;
        cfg.machine.retraction_length_mm = 0.8;
        cfg.machine.z_hop_mm = 0.2;
        cfg.machine.wipe_on_retract = false;

        // First deposit a 6.0 mm ridge at X=60..70, Y=50, then print a low non-planar bead
        // on the left (X=40..45, Y=50, Z=3.0) and travel across X=65 to the right (X=80..85, Y=50, Z=3.0).
        let plate = SlicedPlate {
            layers: vec![
                SlicedLayer {
                    index: 0,
                    z_top_mm: 6.0,
                    height_mm: 0.2,
                    slice_regions: Vec::new(),
                    paths: vec![ExtrusionPath {
                        role: ExtrusionRole::OuterWall,
                        width_mm: 0.45,
                        point_widths_mm: Vec::new(),
                        height_mm: 0.2,
                        speed_mm_s: 40.0,
                        flow_ratio: 1.0,
                        points: vec![
                            Point2::from_mm(60.0, 50.0).unwrap(),
                            Point2::from_mm(70.0, 50.0).unwrap(),
                        ],
                        closed: false,
                        object_id: None,
                        fan_percent: None,
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    }],
                    fan_percent: 0,
                    estimated_time_s: 1.0,
                    object_id: None,
                },
                SlicedLayer {
                    index: 1,
                    z_top_mm: 3.5,
                    height_mm: 0.2,
                    slice_regions: Vec::new(),
                    paths: vec![
                        ExtrusionPath {
                            role: ExtrusionRole::TopSurface,
                            width_mm: 0.45,
                            point_widths_mm: Vec::new(),
                            height_mm: 0.2,
                            speed_mm_s: 40.0,
                            flow_ratio: 1.0,
                            points: vec![
                                Point2::from_mm(40.0, 50.0).unwrap(),
                                Point2::from_mm(45.0, 50.0).unwrap(),
                            ],
                            closed: false,
                            object_id: None,
                            fan_percent: None,
                            point_z_mm: vec![3.0, 3.2],
                            point_heights_mm: vec![0.2, 0.2],
                            z_top_mm_override: None,
                        },
                        ExtrusionPath {
                            role: ExtrusionRole::TopSurface,
                            width_mm: 0.45,
                            point_widths_mm: Vec::new(),
                            height_mm: 0.2,
                            speed_mm_s: 40.0,
                            flow_ratio: 1.0,
                            points: vec![
                                Point2::from_mm(80.0, 50.0).unwrap(),
                                Point2::from_mm(85.0, 50.0).unwrap(),
                            ],
                            closed: false,
                            object_id: None,
                            fan_percent: None,
                            point_z_mm: vec![3.0, 3.2],
                            point_heights_mm: vec![0.2, 0.2],
                            z_top_mm_override: None,
                        },
                    ],
                    fan_percent: 0,
                    estimated_time_s: 1.0,
                    object_id: None,
                },
            ],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };

        let out = emit_gcode(&plate, &cfg).unwrap();
        let np_part = out.gcode.split(";NONPLANAR_LAYER").nth(1).unwrap();
        let lines: Vec<&str> = np_part.lines().collect();

        // Find the XY travel to X80.000 and verify the preceding G0 Z lifted > 6.4 mm and
        // the following G0 Z descended cleanly to 3.000 before extruding.
        let travel_idx = lines
            .iter()
            .position(|l| l.starts_with("G0 X80.000 Y50.000"))
            .expect("missing travel to X80");
        let lift_z: f64 = lines[..travel_idx]
            .iter()
            .rev()
            .find_map(|l| {
                l.strip_prefix("G0 Z")
                    .and_then(|r| r.split_whitespace().next())
                    .and_then(|v| v.parse::<f64>().ok())
            })
            .expect("missing Z lift before travel");
        assert!(
            lift_z >= 6.0 + TRAVEL_HEIGHTFIELD_CLEARANCE_MM + cfg.machine.z_hop_mm - 1e-3,
            "expected lift >= 6.6 mm over 6.0 ridge, got {lift_z}"
        );
        let descend_line = lines[travel_idx + 1..]
            .iter()
            .find(|l| l.starts_with("G0 Z"))
            .expect("missing Z descent after travel");
        assert!(
            descend_line.starts_with("G0 Z3.000 "),
            "expected descent to Z3.000, got {descend_line}"
        );
    }

    #[test]
    fn evaluate_gcode_detects_nozzle_cone_collision_and_handles_hostile_inputs() {
        // Deposit a 6.0 mm tall wall at X=50, Y=40..60, then extrude a non-planar bead 1.0 mm away
        // at X=51, Y=40..60 climbing from Z=4.0 to Z=4.5. With 20° clearance cone, dz=2.0 gives r=5.49mm > 1.0mm.
        let colliding_gcode = "\
;LAYER_CHANGE
;Z:6.000
;HEIGHT:0.200
;TYPE:Outer wall
G0 X50.000 Y40.000 Z6.000 F9000
G1 X50.000 Y60.000 E1.00000 F1800
;LAYER_CHANGE
;Z:4.500
;HEIGHT:0.200
;NONPLANAR_LAYER
;TYPE:Top surface
G0 Z6.600 F720
G0 X51.000 Y40.000 F9000
G0 Z4.000 F720
G1 X51.000 Y60.000 Z4.500 E2.00000 F1800
";
        let (rep_default, _) = evaluate_gcode(colliding_gcode, 1.75, 250.0, 250.0).unwrap();
        assert_eq!(rep_default.non_planar_extrusion_segments, 1);
        assert!(
            rep_default.nozzle_cone_collisions > 0,
            "expected cone collision with 20° cone"
        );

        // With an ultra-steep 80° needle cone (r(2.0) = 0.35 mm < 1.0 mm), it clears.
        let (rep_steep, _) =
            evaluate_gcode_with_cone_params(colliding_gcode, 1.75, 250.0, 250.0, 80.0, 2.5)
                .unwrap();
        assert_eq!(rep_steep.nozzle_cone_collisions, 0);

        // Hostile inputs never panic.
        assert!(evaluate_gcode_with_cone_params("", 1.75, 250.0, 250.0, f64::NAN, 2.5).is_err());
        assert!(evaluate_gcode_with_cone_params("", 1.75, 250.0, 250.0, 20.0, -0.5).is_err());

        let hostile_plate = SlicedPlate {
            layers: vec![SlicedLayer {
                index: 0,
                z_top_mm: 1.0,
                height_mm: 0.2,
                slice_regions: Vec::new(),
                paths: vec![ExtrusionPath {
                    role: ExtrusionRole::TopSurface,
                    width_mm: 0.45,
                    point_widths_mm: Vec::new(),
                    height_mm: 0.2,
                    speed_mm_s: 40.0,
                    flow_ratio: 1.0,
                    points: vec![
                        Point2::from_mm(10.0, 10.0).unwrap(),
                        Point2::from_mm(20.0, 10.0).unwrap(),
                    ],
                    closed: false,
                    object_id: None,
                    fan_percent: None,
                    point_z_mm: vec![1.0, f64::NAN],
                    point_heights_mm: Vec::new(),
                    z_top_mm_override: None,
                }],
                fan_percent: 0,
                estimated_time_s: 1.0,
                object_id: None,
            }],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };
        assert_eq!(
            emit_gcode(&hostile_plate, &PrintConfig::default()),
            Err(GcodeError::InvalidParameter("point_z_mm"))
        );
    }

    #[test]
    fn tall_terrain_z_banded_conformal_gcode_is_collision_free_and_fast() {
        use layercraft_geom::{Point3, Triangle, TriangleMesh};
        use layercraft_mesh::prepare_for_plate;
        use layercraft_slice::slice_single_mesh;

        let nx = 64usize;
        let ny = 64usize;
        let w = 80.0_f64;
        let d = 80.0_f64;
        let height_at = |x: f64, y: f64| -> f64 {
            let z_roll = 8.8
                + 1.9 * (TAU * x / 72.0).sin()
                + 1.5 * (TAU * y / 72.0).cos()
                + 0.5 * (TAU * (x - y) / 96.0).sin();
            let r_peak = (x - 20.0).hypot(y - 60.0);
            let peak_r = 19.5_f64;
            let bump = if r_peak < peak_r {
                let c = (0.5 * PI * r_peak / peak_r).cos();
                8.829 * c * c
            } else {
                0.0
            };
            z_roll + bump
        };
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
        let mut tris = Vec::with_capacity(nx * ny * 2 + 2 * (nx + ny) * 4);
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
        for ix in 0..nx {
            tris.push(Triangle::new(
                bot_pt(ix, 0),
                bot_pt(ix + 1, 0),
                grid_pt(ix + 1, 0),
            ));
            tris.push(Triangle::new(
                bot_pt(ix, 0),
                grid_pt(ix + 1, 0),
                grid_pt(ix, 0),
            ));
            tris.push(Triangle::new(
                bot_pt(ix + 1, ny),
                bot_pt(ix, ny),
                grid_pt(ix, ny),
            ));
            tris.push(Triangle::new(
                bot_pt(ix + 1, ny),
                grid_pt(ix, ny),
                grid_pt(ix + 1, ny),
            ));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(
                bot_pt(nx, iy),
                bot_pt(nx, iy + 1),
                grid_pt(nx, iy + 1),
            ));
            tris.push(Triangle::new(
                bot_pt(nx, iy),
                grid_pt(nx, iy + 1),
                grid_pt(nx, iy),
            ));
            tris.push(Triangle::new(
                bot_pt(0, iy + 1),
                bot_pt(0, iy),
                grid_pt(0, iy),
            ));
            tris.push(Triangle::new(
                bot_pt(0, iy + 1),
                grid_pt(0, iy),
                grid_pt(0, iy + 1),
            ));
        }
        let bc = Point3::new(0.5 * w, 0.5 * d, 0.0);
        for ix in 0..nx {
            tris.push(Triangle::new(bc, bot_pt(ix + 1, 0), bot_pt(ix, 0)));
            tris.push(Triangle::new(bc, bot_pt(ix, ny), bot_pt(ix + 1, ny)));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(bc, bot_pt(nx, iy + 1), bot_pt(nx, iy)));
            tris.push(Triangle::new(bc, bot_pt(0, iy), bot_pt(0, iy + 1)));
        }
        let raw_terrain = TriangleMesh::new(tris).unwrap();
        assert!(raw_terrain.triangles.len() >= 8000);

        let mut cfg = PrintConfig::default();
        cfg.machine.flavor = GcodeFlavor::MarlinBuddy;
        cfg.process.arc_fitting = true;
        cfg.filament.max_volumetric_speed_mm3_s = 12.0;
        cfg.non_planar.enabled = true;
        cfg.non_planar.mode = layercraft_config::NonPlanarMode::ConformalTop;
        cfg.non_planar.conformal_layers = 2;
        cfg.non_planar.max_slope_deg = 15.0;
        cfg.non_planar.nozzle_clearance_deg = 20.0;
        cfg.non_planar.nozzle_tip_clearance_mm = 2.5;
        cfg.non_planar.chord_length_mm = 0.6;

        let prepared = prepare_for_plate(
            &raw_terrain,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();

        let t0 = std::time::Instant::now();
        let plate = slice_single_mesh(&prepared, &cfg).unwrap();
        let slice_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _) = evaluate_gcode_with_cone_params(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
            cfg.non_planar.nozzle_clearance_deg,
            cfg.non_planar.nozzle_tip_clearance_mm,
        )
        .unwrap();

        let mut interleaved_bands = 0usize;
        let mut non_planar_layers = 0usize;
        let mut prev_layer_np = false;
        let mut cur_layer_np = false;
        let mut saw_layer = false;
        for line in out.gcode.lines() {
            if line == ";LAYER_CHANGE" {
                if saw_layer {
                    if cur_layer_np {
                        non_planar_layers += 1;
                        if !prev_layer_np {
                            interleaved_bands += 1;
                        }
                    }
                    prev_layer_np = cur_layer_np;
                }
                saw_layer = true;
                cur_layer_np = false;
            } else if line == ";NONPLANAR_LAYER" {
                cur_layer_np = true;
            }
        }
        if saw_layer && cur_layer_np {
            non_planar_layers += 1;
            if !prev_layer_np {
                interleaved_bands += 1;
            }
        }

        assert!(
            interleaved_bands >= 3,
            "expected >= 3 interleaved conformal bands, got {interleaved_bands}"
        );
        assert!(rep.safety.is_clean(), "safety={:?}", rep.safety);
        assert_eq!(rep.safety.z_regressions, 0);
        assert_eq!(rep.nozzle_cone_collisions, 0);
        assert!(
            rep.non_planar_extrusion_segments > 5000,
            "expected > 5000 non_planar_extrusion_segments, got {}",
            rep.non_planar_extrusion_segments
        );
        assert!(
            rep.max_non_planar_slope_deg <= 16.0,
            "max_non_planar_slope_deg={} > 16.0",
            rep.max_non_planar_slope_deg
        );
        assert!(
            rep.max_volumetric_flow_mm3_s <= cfg.filament.max_volumetric_speed_mm3_s + 0.05,
            "volumetric flow exceeded cap: {}",
            rep.max_volumetric_flow_mm3_s
        );
        assert!(
            (rep.total_filament_volume_mm3 - out.stats.filament_volume_mm3).abs() < 2.0,
            "volume mismatch: eval={} vs emit={}",
            rep.total_filament_volume_mm3,
            out.stats.filament_volume_mm3
        );
        println!(
            "TallTerrain(gcode): tris={}, bands={}, np_layers={}, total_layers={}, np_segs={}, max_slope={:.2}deg, z_reg={}, collisions={}, slice_time={slice_ms:.1}ms",
            raw_terrain.triangles.len(),
            interleaved_bands,
            non_planar_layers,
            rep.active_layer_count,
            rep.non_planar_extrusion_segments,
            rep.max_non_planar_slope_deg,
            rep.safety.z_regressions,
            rep.nozzle_cone_collisions,
        );
    }

    #[test]
    fn fractional_top_z_support_interface_emits_monotonic_lowered_z_without_regressions() {
        let mesh =
            layercraft_mesh::build_sample_shape(layercraft_mesh::SampleShape::BridgeArch).unwrap();
        let mut cfg = PrintConfig::default();
        cfg.process.layer_height_mm = 0.20;
        cfg.process.first_layer_height_mm = 0.20;
        cfg.process.support.enabled = true;
        cfg.process.support.style = layercraft_config::SupportStyle::Tree;
        cfg.process.support.top_z_distance_mm = 0.24;
        cfg.process.support.interface_layers = 2;

        let plate = layercraft_slice::slice_single_mesh(&mesh, &cfg).unwrap();
        let override_info = plate
            .layers
            .iter()
            .find_map(|l| {
                l.paths
                    .iter()
                    .find_map(|p| p.z_top_mm_override.map(|z_ov| (l.z_top_mm, z_ov)))
            })
            .expect("expected z_top_mm_override on BridgeArch fractional tree support");

        let (layer_z, z_ov) = override_info;
        assert!(z_ov < layer_z - 1e-3);

        let out = emit_gcode(&plate, &cfg).unwrap();
        let (rep, _segs) = evaluate_gcode(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
        )
        .unwrap();
        assert_eq!(rep.safety.non_finite_values, 0);
        assert_eq!(rep.safety.z_regressions, 0);
        assert_eq!(rep.non_planar_extrusion_segments, 0);

        let expected_cmd = format!("G0 Z{z_ov:.3}");
        let expected_layer_comment = format!(";Z:{layer_z:.3}");
        let comment_pos = out
            .gcode
            .find(&expected_layer_comment)
            .expect("layer comment");
        let after_comment = &out.gcode[comment_pos..];
        let z_ov_pos = after_comment
            .find(&expected_cmd)
            .expect("lowered Z move before part paths on override layer");
        let layer_z_cmd = format!("G0 Z{layer_z:.3}");
        if let Some(part_z_pos) = after_comment.find(&layer_z_cmd) {
            assert!(
                z_ov_pos < part_z_pos,
                "expected lowered {expected_cmd} before normal {layer_z_cmd} on layer"
            );
        }
    }

    #[test]
    fn evaluate_gcode_with_envelope_catches_core_one_fan_horn_and_sock_travel_collisions() {
        // Deposit a 6.0 mm tall ridge at X=65, Y=40..60.
        // Then travel at Z=3.0 along X=50, Y=40..60 (15.0 mm to the -X side of the ridge, placing
        // the ridge directly under the CORE One+ +X fan horn [12.0, 22.0] x [-8.0, 6.0] at dz=1.5).
        // With legacy 20 deg cone (min_dz(15,0) ~= 3.93 > 3.0) it passes, but CORE One+ catches it.
        let horn_colliding_gcode = "\
;LAYER_CHANGE
;Z:6.000
;HEIGHT:0.200
;TYPE:Outer wall
G0 X65.000 Y40.000 Z6.000 F9000
G1 X65.000 Y60.000 E1.00000 F1800
;LAYER_CHANGE
;Z:3.000
;HEIGHT:0.200
;TYPE:Top surface
G0 X50.000 Y30.000 Z3.000 F9000
G1 X50.000 Y35.000 E1.50000 F1800
G0 X50.000 Y65.000 F9000
G1 X50.000 Y70.000 E2.00000 F1800
M104 S0
G0 X65.000 Y50.000 Z3.000 F9000
M84
";
        let core_one = ToolheadEnvelope::prusa_core_one_nextruder();
        let (rep_core, _) =
            evaluate_gcode_with_envelope(horn_colliding_gcode, 1.75, 250.0, 250.0, &core_one)
                .unwrap();
        assert!(
            rep_core.travel_toolhead_collisions > 0,
            "expected CORE One+ +X fan horn travel collision, got 0"
        );

        let (rep_cone, _) = evaluate_gcode(horn_colliding_gcode, 1.75, 250.0, 250.0).unwrap();
        assert_eq!(
            rep_cone.travel_toolhead_collisions, 0,
            "isotropic 20deg cone misses 15mm side horn collision"
        );

        // Silicone heater sock collision: ridge at (50, 56, Z=5.0) while traveling at (50, 64, Z=2.0)
        // places ridge at dy = -8.0 (inside -Y sock [-10.3, 5.4] at dz=2.0 -> 2.0 + 2.0 = 4.0 < 5.0).
        let sock_colliding_gcode = "\
;LAYER_CHANGE
;Z:5.000
;HEIGHT:0.200
;TYPE:Outer wall
G0 X50.000 Y56.000 Z5.000 F9000
G1 X55.000 Y56.000 E1.00000 F1800
;LAYER_CHANGE
;Z:2.000
;HEIGHT:0.200
;TYPE:Top surface
G0 X40.000 Y64.000 Z2.000 F9000
G1 X42.000 Y64.000 E1.20000 F1800
G0 X60.000 Y64.000 F9000
G1 X62.000 Y64.000 E1.40000 F1800
";
        let (rep_sock, _) =
            evaluate_gcode_with_envelope(sock_colliding_gcode, 1.75, 250.0, 250.0, &core_one)
                .unwrap();
        assert!(
            rep_sock.travel_toolhead_collisions > 0,
            "expected CORE One+ silicone sock travel collision, got 0"
        );

        // End-park move after M104 S0 / M84 must not trigger a false positive.
        let end_park_only = "\
;LAYER_CHANGE
;Z:6.000
;HEIGHT:0.200
;TYPE:Outer wall
G0 X65.000 Y40.000 Z6.000 F9000
G1 X65.000 Y60.000 E1.00000 F1800
M104 S0
G0 X65.000 Y50.000 Z1.000 F9000
M84
";
        let (rep_end, _) =
            evaluate_gcode_with_envelope(end_park_only, 1.75, 250.0, 250.0, &core_one).unwrap();
        assert_eq!(rep_end.travel_toolhead_collisions, 0);
    }

    #[test]
    fn emit_gcode_with_slope_zhop_and_core_one_lifts_vertically_with_zero_travel_collisions() {
        let mut cfg = PrintConfig::default();
        cfg.machine.printer_model = Some("COREONE".to_owned());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.machine.start_gcode = None;
        cfg.machine.end_gcode = None;
        cfg.machine.retraction_length_mm = 0.8;
        cfg.machine.z_hop_mm = 0.4;
        cfg.machine.z_hop_type = ZHopType::Slope;
        cfg.machine.wipe_on_retract = false;

        // Layer 0 deposits a 6.0 mm wall at X=65, Y=40..60.
        // Layer 1 has two non-planar beads at Z=3.0..3.2 on either side in Y along X=50,
        // so the travel passes 15 mm left of the 6.0 mm wall (under the +X fan horn at dz=1.5).
        let plate = SlicedPlate {
            layers: vec![
                SlicedLayer {
                    index: 0,
                    z_top_mm: 6.0,
                    height_mm: 0.2,
                    slice_regions: Vec::new(),
                    paths: vec![ExtrusionPath {
                        role: ExtrusionRole::OuterWall,
                        width_mm: 0.45,
                        point_widths_mm: Vec::new(),
                        height_mm: 0.2,
                        speed_mm_s: 40.0,
                        flow_ratio: 1.0,
                        points: vec![
                            Point2::from_mm(65.0, 40.0).unwrap(),
                            Point2::from_mm(65.0, 60.0).unwrap(),
                        ],
                        closed: false,
                        object_id: None,
                        fan_percent: None,
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    }],
                    fan_percent: 0,
                    estimated_time_s: 1.0,
                    object_id: None,
                },
                SlicedLayer {
                    index: 1,
                    z_top_mm: 3.5,
                    height_mm: 0.2,
                    slice_regions: Vec::new(),
                    paths: vec![
                        ExtrusionPath {
                            role: ExtrusionRole::TopSurface,
                            width_mm: 0.45,
                            point_widths_mm: Vec::new(),
                            height_mm: 0.2,
                            speed_mm_s: 40.0,
                            flow_ratio: 1.0,
                            points: vec![
                                Point2::from_mm(50.0, 28.0).unwrap(),
                                Point2::from_mm(50.0, 32.0).unwrap(),
                            ],
                            closed: false,
                            object_id: None,
                            fan_percent: None,
                            point_z_mm: vec![3.0, 3.2],
                            point_heights_mm: vec![0.2, 0.2],
                            z_top_mm_override: None,
                        },
                        ExtrusionPath {
                            role: ExtrusionRole::TopSurface,
                            width_mm: 0.45,
                            point_widths_mm: Vec::new(),
                            height_mm: 0.2,
                            speed_mm_s: 40.0,
                            flow_ratio: 1.0,
                            points: vec![
                                Point2::from_mm(50.0, 70.0).unwrap(),
                                Point2::from_mm(50.0, 74.0).unwrap(),
                            ],
                            closed: false,
                            object_id: None,
                            fan_percent: None,
                            point_z_mm: vec![3.0, 3.2],
                            point_heights_mm: vec![0.2, 0.2],
                            z_top_mm_override: None,
                        },
                    ],
                    fan_percent: 0,
                    estimated_time_s: 1.0,
                    object_id: None,
                },
            ],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };

        let out = emit_gcode(&plate, &cfg).unwrap();
        let np_part = out.gcode.split(";NONPLANAR_LAYER").nth(1).unwrap();
        // Verify ZHopType::Slope did NOT emit a diagonal G0 X.. Y.. Z.. ramp over the obstacle.
        assert!(
            !np_part
                .lines()
                .any(|l| l.starts_with("G0 X") && l.contains(" Y") && l.contains(" Z")),
            "expected purely vertical Z-hop before XY travel when higher geometry exists:\n{np_part}"
        );

        let env = cfg.effective_toolhead_envelope();
        let (rep, _) = evaluate_gcode_with_envelope(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
            &env,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "safety={:?}", rep.safety);
        assert_eq!(rep.nozzle_cone_collisions, 0);
        assert_eq!(rep.travel_toolhead_collisions, 0);
    }

    #[test]
    fn steep_corner_interleaved_z_stripes_zero_collisions_core_one_and_cone() {
        use layercraft_geom::{Point3, Triangle, TriangleMesh};
        use layercraft_slice::slice_single_mesh;

        // 50 x 25 mm ramp corner (Z = 0.60 -> 3.04 mm, ~27.2 deg near corner (50, 0)).
        let nx = 50usize;
        let ny = 25usize;
        let height_at = |x: f64, y: f64| -> f64 {
            let r = (50.0 - x).hypot(y);
            let t = (r / 9.5).clamp(0.0, 1.0);
            let smooth = 1.0 - (1.0 - t).powi(2);
            0.60 + 2.44 * smooth
        };
        let mut tris = Vec::with_capacity(nx * ny * 2 + 2 * (nx + ny) * 2 + (nx + ny) * 2);
        let top_pt = |ix: usize, iy: usize| -> Point3 {
            let x = 50.0 * (ix as f64) / (nx as f64);
            let y = 25.0 * (iy as f64) / (ny as f64);
            Point3::new(x, y, height_at(x, y))
        };
        let bot_pt = |ix: usize, iy: usize| -> Point3 {
            let x = 50.0 * (ix as f64) / (nx as f64);
            let y = 25.0 * (iy as f64) / (ny as f64);
            Point3::new(x, y, 0.0)
        };
        for iy in 0..ny {
            for ix in 0..nx {
                tris.push(Triangle::new(
                    top_pt(ix, iy),
                    top_pt(ix + 1, iy),
                    top_pt(ix + 1, iy + 1),
                ));
                tris.push(Triangle::new(
                    top_pt(ix, iy),
                    top_pt(ix + 1, iy + 1),
                    top_pt(ix, iy + 1),
                ));
            }
        }
        for ix in 0..nx {
            tris.push(Triangle::new(
                bot_pt(ix, 0),
                bot_pt(ix + 1, 0),
                top_pt(ix + 1, 0),
            ));
            tris.push(Triangle::new(
                bot_pt(ix, 0),
                top_pt(ix + 1, 0),
                top_pt(ix, 0),
            ));
            tris.push(Triangle::new(
                bot_pt(ix + 1, ny),
                bot_pt(ix, ny),
                top_pt(ix, ny),
            ));
            tris.push(Triangle::new(
                bot_pt(ix + 1, ny),
                top_pt(ix, ny),
                top_pt(ix + 1, ny),
            ));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(
                bot_pt(nx, iy),
                bot_pt(nx, iy + 1),
                top_pt(nx, iy + 1),
            ));
            tris.push(Triangle::new(
                bot_pt(nx, iy),
                top_pt(nx, iy + 1),
                top_pt(nx, iy),
            ));
            tris.push(Triangle::new(
                bot_pt(0, iy + 1),
                bot_pt(0, iy),
                top_pt(0, iy),
            ));
            tris.push(Triangle::new(
                bot_pt(0, iy + 1),
                top_pt(0, iy),
                top_pt(0, iy + 1),
            ));
        }
        let bc = Point3::new(25.0, 12.5, 0.0);
        for ix in 0..nx {
            tris.push(Triangle::new(bc, bot_pt(ix + 1, 0), bot_pt(ix, 0)));
            tris.push(Triangle::new(bc, bot_pt(ix, ny), bot_pt(ix + 1, ny)));
        }
        for iy in 0..ny {
            tris.push(Triangle::new(bc, bot_pt(nx, iy + 1), bot_pt(nx, iy)));
            tris.push(Triangle::new(bc, bot_pt(0, iy), bot_pt(0, iy + 1)));
        }
        let mesh = TriangleMesh::new(tris).unwrap();

        for printer_model in [Some("COREONE".to_string()), None] {
            let mut cfg = PrintConfig::default();
            cfg.machine.printer_model = printer_model.clone();
            if printer_model.as_deref() == Some("COREONE") {
                cfg.machine.toolhead_clearance =
                    Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
            }
            cfg.non_planar.enabled = true;
            cfg.non_planar.mode = layercraft_config::NonPlanarMode::ConformalTop;
            cfg.non_planar.conformal_layers = 2;

            let plate = slice_single_mesh(&mesh, &cfg).unwrap();
            let out = emit_gcode(&plate, &cfg).unwrap();
            let env = cfg.effective_toolhead_envelope();
            let (rep, _) = evaluate_gcode_with_envelope(
                &out.gcode,
                cfg.filament.diameter_mm,
                cfg.machine.bed_width_mm,
                cfg.machine.bed_depth_mm,
                &env,
            )
            .unwrap();
            assert!(
                rep.safety.is_clean(),
                "model={printer_model:?} safety={:?}",
                rep.safety
            );
            assert_eq!(rep.safety.z_regressions, 0, "model={printer_model:?}");
            assert_eq!(rep.nozzle_cone_collisions, 0, "model={printer_model:?}");
            assert_eq!(rep.travel_toolhead_collisions, 0, "model={printer_model:?}");
            assert!(
                rep.non_planar_extrusion_segments > 0,
                "model={printer_model:?} expected conformal segments"
            );
        }
    }

    #[test]
    fn short_unretracted_conformal_step_skips_zhop_and_combing_with_zero_collisions() {
        let mut cfg = PrintConfig::default();
        cfg.machine.printer_model = Some("COREONE".to_owned());
        cfg.machine.toolhead_clearance =
            Some(layercraft_config::ToolheadClearanceConfig::prusa_core_one_nextruder());
        cfg.machine.start_gcode = None;
        cfg.machine.end_gcode = None;
        cfg.machine.retraction_length_mm = 0.8;
        cfg.machine.min_travel_for_retract_mm = 1.0;
        cfg.machine.z_hop_mm = 0.4;
        cfg.machine.wipe_on_retract = false;
        cfg.process.avoid_crossing_perimeters = true;

        let region = layercraft_geom::ExPolygon::new(
            layercraft_geom::Polygon::new(vec![
                Point2::from_mm(45.0, 35.0).unwrap(),
                Point2::from_mm(60.0, 35.0).unwrap(),
                Point2::from_mm(60.0, 50.0).unwrap(),
                Point2::from_mm(45.0, 50.0).unwrap(),
            ]),
            Vec::new(),
        );
        let plate = SlicedPlate {
            layers: vec![
                SlicedLayer {
                    index: 0,
                    z_top_mm: 6.0,
                    height_mm: 0.2,
                    slice_regions: Vec::new(),
                    paths: vec![ExtrusionPath {
                        role: ExtrusionRole::OuterWall,
                        width_mm: 0.45,
                        point_widths_mm: Vec::new(),
                        height_mm: 0.2,
                        speed_mm_s: 40.0,
                        flow_ratio: 1.0,
                        points: vec![
                            Point2::from_mm(90.0, 35.0).unwrap(),
                            Point2::from_mm(90.0, 55.0).unwrap(),
                        ],
                        closed: false,
                        object_id: None,
                        fan_percent: None,
                        point_z_mm: Vec::new(),
                        point_heights_mm: Vec::new(),
                        z_top_mm_override: None,
                    }],
                    fan_percent: 0,
                    estimated_time_s: 1.0,
                    object_id: None,
                },
                SlicedLayer {
                    index: 1,
                    z_top_mm: 3.12,
                    height_mm: 0.2,
                    slice_regions: vec![region],
                    paths: vec![
                        ExtrusionPath {
                            role: ExtrusionRole::TopSurface,
                            width_mm: 0.42,
                            point_widths_mm: Vec::new(),
                            height_mm: 0.2,
                            speed_mm_s: 45.0,
                            flow_ratio: 1.0,
                            points: vec![
                                Point2::from_mm(50.0, 40.0).unwrap(),
                                Point2::from_mm(55.0, 45.0).unwrap(),
                            ],
                            closed: false,
                            object_id: None,
                            fan_percent: None,
                            point_z_mm: vec![3.0, 3.1],
                            point_heights_mm: vec![0.2, 0.2],
                            z_top_mm_override: None,
                        },
                        ExtrusionPath {
                            role: ExtrusionRole::TopSurface,
                            width_mm: 0.42,
                            point_widths_mm: Vec::new(),
                            height_mm: 0.2,
                            speed_mm_s: 45.0,
                            flow_ratio: 1.0,
                            points: vec![
                                Point2::from_mm(55.41, 44.59).unwrap(),
                                Point2::from_mm(50.41, 39.59).unwrap(),
                            ],
                            closed: false,
                            object_id: None,
                            fan_percent: None,
                            point_z_mm: vec![3.12, 3.02],
                            point_heights_mm: vec![0.2, 0.2],
                            z_top_mm_override: None,
                        },
                    ],
                    fan_percent: 0,
                    estimated_time_s: 1.0,
                    object_id: None,
                },
            ],
            objects: Vec::new(),
            print_sequence: PrintSequence::ByLayer,
        };

        let out = emit_gcode(&plate, &cfg).unwrap();
        let np_part = out.gcode.split(";NONPLANAR_LAYER").nth(1).unwrap();
        let step_between = np_part
            .split("X55.410 Y44.590")
            .next()
            .unwrap()
            .rsplit("X55.000 Y45.000")
            .next()
            .unwrap();
        assert!(
            !step_between.contains(";COMBING_START"),
            "short 0.58 mm unretracted conformal step must skip combing:\n{step_between}"
        );
        for line in step_between.lines() {
            let t = line.trim();
            if t.starts_with("G0 ") && t.contains(" Z") {
                for tok in t.split_whitespace() {
                    if let Some(z_str) = tok.strip_prefix('Z') {
                        let z_val: f64 = z_str.parse().unwrap();
                        assert!(
                            z_val <= 3.15,
                            "short unretracted step must not Z-hop above landing_z (got Z{z_val}):\n{step_between}"
                        );
                    }
                }
            }
        }

        let env = cfg.effective_toolhead_envelope();
        let (rep, _) = evaluate_gcode_with_envelope(
            &out.gcode,
            cfg.filament.diameter_mm,
            cfg.machine.bed_width_mm,
            cfg.machine.bed_depth_mm,
            &env,
        )
        .unwrap();
        assert!(rep.safety.is_clean(), "safety={:?}", rep.safety);
        assert_eq!(rep.nozzle_cone_collisions, 0);
        assert_eq!(rep.travel_toolhead_collisions, 0);
    }

    #[test]
    fn startup_overhead_and_time_scale_calibrate_stats_and_m73() {
        let cube = make_box(20.0, 20.0, 4.0);
        let mut base_cfg = PrintConfig::default();
        base_cfg.machine.flavor = GcodeFlavor::MarlinBuddy;
        base_cfg.machine.emit_progress_m73 = true;
        let plate = slice_single_mesh(&cube, &base_cfg).unwrap();

        let base_out = emit_gcode(&plate, &base_cfg).unwrap();
        assert_eq!(base_out.stats.startup_overhead_s, 0.0);

        let mut oh_cfg = base_cfg.clone();
        oh_cfg.machine.startup_overhead_s = 500.0;
        let oh_out = emit_gcode(&plate, &oh_cfg).unwrap();
        assert!((oh_out.stats.startup_overhead_s - 500.0).abs() < 1e-9);
        assert!(
            ((oh_out.stats.estimated_time_s - base_out.stats.estimated_time_s) - 500.0).abs()
                < 1e-6,
            "overhead should add exact 500s: base={} oh={}",
            base_out.stats.estimated_time_s,
            oh_out.stats.estimated_time_s
        );
        assert!(
            (oh_out.stats.first_layer_time_s - base_out.stats.first_layer_time_s).abs() < 1e-6,
            "first_layer_time_s must exclude startup overhead"
        );
        let parse_m73_r = |gcode: &str| -> Vec<u64> {
            gcode
                .lines()
                .filter_map(|l| {
                    let t = l.trim();
                    if t.starts_with("M73 P") {
                        t.split_whitespace()
                            .find_map(|tok| tok.strip_prefix('R'))
                            .and_then(|v| v.parse::<u64>().ok())
                    } else {
                        None
                    }
                })
                .collect()
        };
        let base_m73 = parse_m73_r(&base_out.gcode);
        let oh_m73 = parse_m73_r(&oh_out.gcode);
        assert!(
            oh_m73[0] >= base_m73[0] + 8,
            "base={base_m73:?} oh={oh_m73:?}"
        );
        // Layer 0+ M73 remaining minutes only track motion time, not startup overhead.
        assert_eq!(&oh_m73[1..], &base_m73[1..]);

        // Silent-mode footer should include unscaled 500s overhead too.
        let silent_base_s = estimate_silent_time_s(base_out.stats.estimated_time_s);
        let expected_silent_oh = format_duration_hms(silent_base_s + 500.0);
        assert!(
            oh_out.gcode.contains(&format!(
                "; estimated printing time (silent mode) = {expected_silent_oh}"
            )),
            "expected silent footer {expected_silent_oh}"
        );

        // Scaling factor 1.25 multiplies motion, first-layer, and feature times without scaling overhead.
        let mut sc_cfg = oh_cfg.clone();
        sc_cfg.machine.time_estimate_scale = 1.25;
        let sc_out = emit_gcode(&plate, &sc_cfg).unwrap();
        let expected_total = base_out.stats.estimated_time_s * 1.25 + 500.0;
        assert!(
            (sc_out.stats.estimated_time_s - expected_total).abs() < 1e-4,
            "got {} expected {expected_total}",
            sc_out.stats.estimated_time_s
        );
        assert!(
            (sc_out.stats.first_layer_time_s - base_out.stats.first_layer_time_s * 1.25).abs()
                < 1e-4
        );
        for (name, base_feat) in &base_out.stats.features {
            let sc_feat = sc_out.stats.features.get(name).unwrap();
            assert!((sc_feat.estimated_time_s - base_feat.estimated_time_s * 1.25).abs() < 1e-4);
        }
    }
}
