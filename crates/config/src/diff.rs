//! Configuration comparison and per-field preset diff/revert utilities.

use std::collections::BTreeSet;

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::{ConfigError, PrintConfig};

/// Top-level configuration group matching LayerCraft's three profile kinds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ConfigSection {
    Machine,
    Filament,
    Process,
}

impl ConfigSection {
    /// Human-readable display label for UI badges and command reports.
    pub fn label(self) -> &'static str {
        match self {
            Self::Machine => "Printer",
            Self::Filament => "Filament",
            Self::Process => "Process",
        }
    }

    fn key(self) -> &'static str {
        match self {
            Self::Machine => "machine",
            Self::Filament => "filament",
            Self::Process => "process",
        }
    }
}

/// A single setting whose current value differs from its resolved preset baseline.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub struct ConfigDiffEntry {
    pub section: ConfigSection,
    pub path: String,
    pub label: String,
    pub preset_value: String,
    pub current_value: String,
}

/// Summary of all settings differing between a [`PrintConfig`] and its active preset baseline.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
pub struct ConfigDiffReport {
    pub machine_changed: usize,
    pub filament_changed: usize,
    pub process_changed: usize,
    pub entries: Vec<ConfigDiffEntry>,
}

impl ConfigDiffReport {
    /// Total number of modified settings across Printer, Filament, and Process.
    pub fn total_changed(&self) -> usize {
        self.entries.len()
    }

    /// True when the active configuration matches its resolved preset baseline.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Number of modified settings for a single preset section.
    pub fn count_for(&self, section: ConfigSection) -> usize {
        match section {
            ConfigSection::Machine => self.machine_changed,
            ConfigSection::Filament => self.filament_changed,
            ConfigSection::Process => self.process_changed,
        }
    }
}

fn json_numbers_equal(a: &serde_json::Number, b: &serde_json::Number) -> bool {
    if a == b {
        return true;
    }
    match (a.as_f64(), b.as_f64()) {
        (Some(fa), Some(fb)) => (fa - fb).abs() <= 1e-6,
        _ => false,
    }
}

fn json_values_equal(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Null, Value::Null) => true,
        (Value::Bool(ba), Value::Bool(bb)) => ba == bb,
        (Value::Number(na), Value::Number(nb)) => json_numbers_equal(na, nb),
        (Value::String(sa), Value::String(sb)) => sa == sb,
        (Value::Array(aa), Value::Array(ab)) => {
            aa.len() == ab.len()
                && aa
                    .iter()
                    .zip(ab.iter())
                    .all(|(va, vb)| json_values_equal(va, vb))
        }
        (Value::Object(oa), Value::Object(ob)) => {
            oa.len() == ob.len()
                && oa
                    .iter()
                    .all(|(k, va)| ob.get(k).is_some_and(|vb| json_values_equal(va, vb)))
        }
        _ => false,
    }
}

fn is_opaque_leaf_key(key: &str) -> bool {
    matches!(key, "thumbnails" | "height_ranges" | "z_events" | "zones")
}

fn format_float_concise(v: f64) -> String {
    if !v.is_finite() {
        return v.to_string();
    }
    if v.fract().abs() <= 1e-6 {
        let rounded = v.round();
        let clean = if rounded.abs() < 0.5 { 0.0 } else { rounded };
        return format!("{clean:.0}");
    }
    let mut s = format!("{v:.3}");
    while s.ends_with('0') {
        s.pop();
    }
    if s.ends_with('.') {
        s.pop();
    }
    if s == "-0" { "0".to_owned() } else { s }
}

fn format_diff_value(path: &str, val: &Value) -> String {
    match val {
        Value::Null => {
            if path.ends_with("_gcode") {
                "Default".to_owned()
            } else {
                "Auto".to_owned()
            }
        }
        Value::Bool(b) => {
            if *b {
                "On".to_owned()
            } else {
                "Off".to_owned()
            }
        }
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                i.to_string()
            } else if let Some(u) = n.as_u64() {
                u.to_string()
            } else if let Some(f) = n.as_f64() {
                format_float_concise(f)
            } else {
                n.to_string()
            }
        }
        Value::String(s) => {
            if path.ends_with("_gcode") {
                if s.trim().is_empty() {
                    "Empty".to_owned()
                } else {
                    let lines = s.lines().count().max(1);
                    format!("Custom ({lines} lines)")
                }
            } else if s.is_empty() {
                "Empty".to_owned()
            } else {
                s.replace('_', " ")
            }
        }
        Value::Array(arr) => {
            if arr.is_empty() {
                "none".to_owned()
            } else {
                format!("{} item(s)", arr.len())
            }
        }
        Value::Object(map) => format!("{} field(s)", map.len()),
    }
}

fn human_label_for_path(path: &str) -> String {
    match path {
        "machine.flavor" => return "Firmware flavor".to_owned(),
        "machine.nozzle_diameter_mm" => return "Nozzle diameter".to_owned(),
        "machine.nozzle_high_flow" => return "High-flow nozzle".to_owned(),
        "machine.bed_width_mm" => return "Bed width".to_owned(),
        "machine.bed_depth_mm" => return "Bed depth".to_owned(),
        "machine.bed_height_mm" => return "Max Z height".to_owned(),
        "machine.relative_extrusion" => return "Relative E".to_owned(),
        "machine.emit_progress_m73" => return "Emit M73 progress".to_owned(),
        "machine.binary_gcode" => return "Binary G-code".to_owned(),
        "machine.label_objects" => return "Label objects".to_owned(),
        "machine.thumbnails" => return "Embed thumbnails".to_owned(),
        "machine.retraction_length_mm" => return "Retract length".to_owned(),
        "machine.retraction_speed_mm_s" => return "Retract speed".to_owned(),
        "machine.travel_speed_mm_s" => return "Travel speed".to_owned(),
        "machine.z_hop_mm" => return "Z-hop".to_owned(),
        "machine.z_hop_type" => return "Z-hop type".to_owned(),
        "machine.z_hop_speed_mm_s" => return "Z-hop speed".to_owned(),
        "machine.wipe_on_retract" => return "Wipe on retract".to_owned(),
        "machine.wipe_distance_mm" => return "Wipe distance".to_owned(),
        "machine.min_travel_for_retract_mm" => return "Min travel retract".to_owned(),
        "machine.start_gcode" => return "Start G-code".to_owned(),
        "machine.end_gcode" => return "End G-code".to_owned(),
        "machine.layer_change_gcode" => return "Layer change G-code".to_owned(),
        "machine.startup_overhead_s" => return "Startup overhead".to_owned(),
        "machine.time_estimate_scale" => return "Time estimate scale".to_owned(),
        "machine.toolhead_clearance" => return "Toolhead clearance".to_owned(),
        "machine.toolhead_clearance.tip_radius_mm" => return "Nozzle tip radius".to_owned(),
        "machine.toolhead_clearance.cone_deg" => return "Nozzle cone angle".to_owned(),
        "machine.toolhead_clearance.tip_clearance_mm" => return "Nozzle tip clearance".to_owned(),
        "machine.toolhead_clearance.gantry_z_mm" => return "Gantry clearance height".to_owned(),
        "machine.toolhead_clearance.zones" => return "Toolhead clearance zones".to_owned(),
        "filament.nozzle_temp_c" => return "Nozzle temp".to_owned(),
        "filament.first_layer_nozzle_temp_c" => return "First layer nozzle temp".to_owned(),
        "filament.bed_temp_c" => return "Bed temp".to_owned(),
        "filament.first_layer_bed_temp_c" => return "First layer bed temp".to_owned(),
        "filament.chamber_temp_c" => return "Chamber temp".to_owned(),
        "filament.flow_ratio" => return "Flow ratio".to_owned(),
        "filament.pressure_advance" => return "Pressure advance".to_owned(),
        "filament.retraction_length_mm" => return "Retraction override".to_owned(),
        "filament.wipe_distance_mm" => return "Wipe override".to_owned(),
        "filament.z_hop_mm" => return "Z-hop override".to_owned(),
        "filament.z_hop_type" => return "Z-hop type override".to_owned(),
        "process.reduce_infill_retraction" => return "Reduce infill retractions".to_owned(),
        "process.reduce_infill_retraction_max_distance_mm" => {
            return "Max infill jump".to_owned();
        }
        "process.avoid_crossing_perimeters" => return "Avoid crossing walls".to_owned(),
        "process.avoid_crossing_perimeters_max_detour_mm" => return "Max detour".to_owned(),
        "process.overhang_1_4_speed_mm_s" => return "Overhang 10-25% speed".to_owned(),
        "process.overhang_2_4_speed_mm_s" => return "Overhang 25-50% speed".to_owned(),
        "process.overhang_4_4_speed_mm_s" => return "Overhang 75-100% speed".to_owned(),
        "process.small_perimeter_threshold_mm" => return "Small perimeter radius".to_owned(),
        "process.small_perimeter_speed_mm_s" => return "Small perimeter speed".to_owned(),
        "process.only_one_wall_top" => return "One wall on top".to_owned(),
        "process.outer_wall_speed_smoothing" => return "Smooth wall transitions".to_owned(),
        "process.outer_wall_max_speed_step_mm_s" => return "Max wall speed step".to_owned(),
        "non_planar.enabled" => return "Non-planar conformal top".to_owned(),
        "non_planar.mode" => return "Non-planar mode".to_owned(),
        "non_planar.max_slope_deg" => return "Max non-planar slope".to_owned(),
        "non_planar.nozzle_clearance_deg" => return "Nozzle clearance angle".to_owned(),
        "non_planar.nozzle_tip_clearance_mm" => return "Nozzle tip clearance".to_owned(),
        "non_planar.conformal_layers" => return "Conformal top layers".to_owned(),
        "non_planar.chord_length_mm" => return "Non-planar chord length".to_owned(),
        "non_planar.speed_mm_s" => return "Conformal top speed".to_owned(),
        "non_planar.min_region_area_mm2" => return "Min non-planar area".to_owned(),
        _ => {}
    }

    let raw = path.rsplit('.').next().unwrap_or(path);
    let mut trimmed = raw;
    for suffix in ["_mm_s2", "_mm3_s", "_mm_s", "_g_cm3", "_mm", "_deg", "_c"] {
        if let Some(stripped) = trimmed.strip_suffix(suffix) {
            trimmed = stripped;
            break;
        }
    }
    let mut out = String::new();
    for (idx, word) in trimmed.split('_').filter(|w| !w.is_empty()).enumerate() {
        if idx > 0 {
            out.push(' ');
        }
        let mut chars = word.chars();
        if let Some(first) = chars.next() {
            if idx == 0 {
                for up in first.to_uppercase() {
                    out.push(up);
                }
            } else {
                out.push(first);
            }
            out.push_str(chars.as_str());
        }
    }
    if out.is_empty() { path.to_owned() } else { out }
}

fn collect_object_diffs(
    section: ConfigSection,
    prefix: &str,
    base: &Value,
    cur: &Value,
    entries: &mut Vec<ConfigDiffEntry>,
) {
    let (Some(base_map), Some(cur_map)) = (base.as_object(), cur.as_object()) else {
        if !json_values_equal(base, cur) {
            entries.push(ConfigDiffEntry {
                section,
                path: prefix.to_owned(),
                label: human_label_for_path(prefix),
                preset_value: format_diff_value(prefix, base),
                current_value: format_diff_value(prefix, cur),
            });
        }
        return;
    };

    let mut keys = BTreeSet::new();
    for k in base_map.keys() {
        keys.insert(k.as_str());
    }
    for k in cur_map.keys() {
        keys.insert(k.as_str());
    }

    for k in keys {
        let base_child = base_map.get(k).unwrap_or(&Value::Null);
        let cur_child = cur_map.get(k).unwrap_or(&Value::Null);
        let child_path = format!("{prefix}.{k}");
        if !is_opaque_leaf_key(k) && base_child.is_object() && cur_child.is_object() {
            collect_object_diffs(section, &child_path, base_child, cur_child, entries);
        } else if !json_values_equal(base_child, cur_child) {
            entries.push(ConfigDiffEntry {
                section,
                path: child_path.clone(),
                label: human_label_for_path(&child_path),
                preset_value: format_diff_value(&child_path, base_child),
                current_value: format_diff_value(&child_path, cur_child),
            });
        }
    }
}

/// Compare `current` against a resolved `baseline` preset config across Machine, Filament, and Process.
pub fn diff_print_configs(baseline: &PrintConfig, current: &PrintConfig) -> ConfigDiffReport {
    let (Ok(base_val), Ok(cur_val)) = (
        serde_json::to_value(baseline),
        serde_json::to_value(current),
    ) else {
        return ConfigDiffReport::default();
    };

    let mut report = ConfigDiffReport::default();
    for section in [
        ConfigSection::Machine,
        ConfigSection::Filament,
        ConfigSection::Process,
    ] {
        let key = section.key();
        let Some(base_sec) = base_val.get(key) else {
            continue;
        };
        let Some(cur_sec) = cur_val.get(key) else {
            continue;
        };
        let before = report.entries.len();
        collect_object_diffs(section, key, base_sec, cur_sec, &mut report.entries);
        let added = report.entries.len().saturating_sub(before);
        match section {
            ConfigSection::Machine => report.machine_changed = added,
            ConfigSection::Filament => report.filament_changed = added,
            ConfigSection::Process => report.process_changed = added,
        }
    }
    if let (Some(base_np), Some(cur_np)) = (base_val.get("non_planar"), cur_val.get("non_planar")) {
        let before = report.entries.len();
        collect_object_diffs(
            ConfigSection::Process,
            "non_planar",
            base_np,
            cur_np,
            &mut report.entries,
        );
        report.process_changed += report.entries.len().saturating_sub(before);
    }
    report
}

fn get_json_path<'a>(root: &'a Value, path: &str) -> Option<&'a Value> {
    let mut cur = root;
    for seg in path.split('.') {
        cur = cur.as_object()?.get(seg)?;
    }
    Some(cur)
}

fn set_json_path(root: &mut Value, path: &str, new_val: Value) -> bool {
    let mut parts = path.split('.').peekable();
    let mut cur = root;
    while let Some(seg) = parts.next() {
        let Some(map) = cur.as_object_mut() else {
            return false;
        };
        if parts.peek().is_none() {
            map.insert(seg.to_owned(), new_val);
            return true;
        }
        cur = match map.get_mut(seg) {
            Some(next) => next,
            None => return false,
        };
    }
    false
}

/// Revert a single setting identified by dot-path (e.g. `"process.layer_height_mm"`) back to `baseline`.
pub fn revert_config_field(
    current: &mut PrintConfig,
    baseline: &PrintConfig,
    path: &str,
) -> Result<bool, ConfigError> {
    let Ok(base_val) = serde_json::to_value(baseline) else {
        return Err(ConfigError::Invalid {
            field: "config",
            reason: "failed serializing baseline config",
        });
    };
    let Ok(mut cur_val) = serde_json::to_value(&*current) else {
        return Err(ConfigError::Invalid {
            field: "config",
            reason: "failed serializing current config",
        });
    };

    let target_val = match get_json_path(&base_val, path) {
        Some(v) => v.clone(),
        None if path == "machine.toolhead_clearance" && get_json_path(&cur_val, path).is_some() => {
            Value::Null
        }
        None => {
            return Err(ConfigError::Invalid {
                field: "path",
                reason: "unknown configuration field path",
            });
        }
    };
    if let Some(existing) = get_json_path(&cur_val, path)
        && json_values_equal(existing, &target_val)
    {
        return Ok(false);
    }

    if !set_json_path(&mut cur_val, path, target_val) {
        return Err(ConfigError::Invalid {
            field: "path",
            reason: "failed updating configuration field path",
        });
    }
    let next: PrintConfig = serde_json::from_value(cur_val).map_err(|_| ConfigError::Invalid {
        field: "config",
        reason: "failed deserializing reverted config",
    })?;
    next.validate()?;
    *current = next;
    Ok(true)
}

/// Revert an entire section (`machine`, `filament`, or `process`) back to `baseline`.
pub fn revert_config_section(
    current: &mut PrintConfig,
    baseline: &PrintConfig,
    section: ConfigSection,
) {
    match section {
        ConfigSection::Machine => current.machine = baseline.machine.clone(),
        ConfigSection::Filament => current.filament = baseline.filament.clone(),
        ConfigSection::Process => {
            current.process = baseline.process.clone();
            current.non_planar = baseline.non_planar.clone();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ZHopType;

    #[test]
    fn identical_configs_and_sub_tolerance_float_noise_produce_zero_diffs() {
        let base = PrintConfig::default();
        let mut cur = base.clone();
        assert!(diff_print_configs(&base, &cur).is_empty());

        cur.process.layer_height_mm += 1e-8;
        cur.filament.flow_ratio -= 5e-7;
        assert!(diff_print_configs(&base, &cur).is_empty());
    }

    #[test]
    fn diff_detects_nested_and_top_level_changes_and_reverts_cleanly() {
        let base = PrintConfig::default();
        let mut cur = base.clone();
        cur.machine.z_hop_type = ZHopType::Spiral;
        cur.filament.nozzle_temp_c = 245;
        cur.process.wall_loops = 5;
        cur.process.support.enabled = true;
        cur.process.scarf_seam.enabled = true;

        let rep = diff_print_configs(&base, &cur);
        assert_eq!(rep.machine_changed, 1);
        assert_eq!(rep.filament_changed, 1);
        assert_eq!(rep.process_changed, 3);
        assert_eq!(rep.total_changed(), 5);
        assert!(rep.entries.iter().any(|e| {
            e.section == ConfigSection::Process
                && e.path == "process.support.enabled"
                && e.preset_value == "Off"
                && e.current_value == "On"
        }));

        // Revert one nested field.
        assert!(revert_config_field(&mut cur, &base, "process.support.enabled").unwrap());
        assert!(!revert_config_field(&mut cur, &base, "process.support.enabled").unwrap());
        let rep_after_one = diff_print_configs(&base, &cur);
        assert_eq!(rep_after_one.process_changed, 2);

        // Revert entire Machine section.
        revert_config_section(&mut cur, &base, ConfigSection::Machine);
        assert_eq!(diff_print_configs(&base, &cur).machine_changed, 0);
    }

    #[test]
    fn diff_and_revert_non_planar_config_cleanly() {
        let base = PrintConfig::default();
        let mut cur = base.clone();
        cur.non_planar.enabled = true;
        cur.non_planar.max_slope_deg = 12.5;
        cur.non_planar.conformal_layers = 3;

        let rep = diff_print_configs(&base, &cur);
        assert_eq!(rep.process_changed, 3);
        assert!(rep.entries.iter().any(|e| {
            e.section == ConfigSection::Process
                && e.path == "non_planar.enabled"
                && e.preset_value == "Off"
                && e.current_value == "On"
        }));

        assert!(revert_config_field(&mut cur, &base, "non_planar.max_slope_deg").unwrap());
        assert!((cur.non_planar.max_slope_deg - base.non_planar.max_slope_deg).abs() < 1e-9);
        assert_eq!(diff_print_configs(&base, &cur).process_changed, 2);

        revert_config_section(&mut cur, &base, ConfigSection::Process);
        assert!(diff_print_configs(&base, &cur).is_empty());
        assert_eq!(cur.non_planar, base.non_planar);
    }

    #[test]
    fn diff_and_revert_machine_toolhead_clearance_in_both_directions() {
        let base = PrintConfig::default();
        let mut cur = base.clone();
        cur.machine.toolhead_clearance =
            Some(crate::ToolheadClearanceConfig::prusa_core_one_nextruder());

        let rep = diff_print_configs(&base, &cur);
        assert_eq!(rep.machine_changed, 1);
        assert!(rep.entries.iter().any(|e| {
            e.section == ConfigSection::Machine && e.path == "machine.toolhead_clearance"
        }));

        assert!(revert_config_field(&mut cur, &base, "machine.toolhead_clearance").unwrap());
        assert!(cur.machine.toolhead_clearance.is_none());
        assert!(diff_print_configs(&base, &cur).is_empty());

        let base_core = cur.clone();
        let mut base_with_tc = base_core;
        base_with_tc.machine.toolhead_clearance =
            Some(crate::ToolheadClearanceConfig::prusa_core_one_nextruder());
        let mut cur_with_tc = base_with_tc.clone();
        if let Some(tc) = &mut cur_with_tc.machine.toolhead_clearance {
            tc.gantry_z_mm = 20.0;
        }
        let rep2 = diff_print_configs(&base_with_tc, &cur_with_tc);
        assert_eq!(rep2.machine_changed, 1);
        assert!(rep2.entries.iter().any(|e| {
            e.section == ConfigSection::Machine
                && e.path == "machine.toolhead_clearance.gantry_z_mm"
        }));
        assert!(
            revert_config_field(
                &mut cur_with_tc,
                &base_with_tc,
                "machine.toolhead_clearance.gantry_z_mm"
            )
            .unwrap()
        );
        assert!(diff_print_configs(&base_with_tc, &cur_with_tc).is_empty());
    }
}
