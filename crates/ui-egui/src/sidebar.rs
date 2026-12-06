//! Right-docked Studio Inspector: Presets card, 3-way Objects/Settings/Printer switcher, and searchable settings.

use egui::{Align, CornerRadius, Margin, Popup, RichText, Stroke, StrokeKind, pos2, vec2};
use layercraft_config::{
    BrimType, ConfigDiffReport, ConfigSection, DraftShieldMode, GcodeFlavor, HeightRangeModifier,
    InfillPattern, IroningType, LayerZEvent, ModifierOverrides, ModifierRole, PrintConfig,
    PrintSequence, ProfileKind, SeamPosition, SupportStyle, SurfacePattern, ThumbnailSize,
    ToolheadClearanceConfig, ToolheadZoneConfig, WallGenerator, WallOrder, ZEventAction, ZHopType,
};
use layercraft_engine::{PrinterAuth, PrinterProtocol};
use layercraft_mesh::{ModifierPrimitive, ModifierTransform};
use layercraft_slice::{IssueCategory, IssueSeverity, PrintabilityRisk};

use crate::LayerCraftApp;
use crate::SettingsScope;
use crate::icons::{Icon, paint_icon};
use crate::theme::ThemePalette;
use crate::ui_kit::{
    DiffRowAction, badge, card, icon_button, inspector_section, secondary_button,
    segmented_control, setting_row, setting_row_diff_scoped, setting_row_diff_with_shadow,
    small_icon_button, toggle_switch, unit_drag, xy_row, xyz_row,
};

/// Settings and Plate Outliner inspector tabs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SidebarTab {
    #[default]
    Plate,
    Quality,
    Strength,
    Speed,
    Support,
    Finish,
    Machine,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InspectorGroup {
    Objects,
    Settings,
    Printer,
}

impl SidebarTab {
    const SETTINGS_TABS: [(Self, &str); 5] = [
        (Self::Quality, "Quality"),
        (Self::Strength, "Strength"),
        (Self::Speed, "Speed"),
        (Self::Support, "Support"),
        (Self::Finish, "Finish"),
    ];

    fn group(self) -> InspectorGroup {
        match self {
            Self::Plate => InspectorGroup::Objects,
            Self::Quality | Self::Strength | Self::Speed | Self::Support | Self::Finish => {
                InspectorGroup::Settings
            }
            Self::Machine => InspectorGroup::Printer,
        }
    }

    pub fn is_settings_tab(self) -> bool {
        self.group() == InspectorGroup::Settings
    }
}

pub(crate) fn tab_has_preset_diff(tab: SidebarTab, diff: &ConfigDiffReport) -> bool {
    if diff.is_empty() {
        return false;
    }
    match tab {
        SidebarTab::Plate => false,
        SidebarTab::Machine => {
            diff.machine_changed > 0
                || diff.filament_changed > 0
                || diff.entries.iter().any(|e| {
                    matches!(
                        e.path.as_str(),
                        "process.reduce_infill_retraction"
                            | "process.reduce_infill_retraction_max_distance_mm"
                            | "process.avoid_crossing_perimeters"
                            | "process.avoid_crossing_perimeters_max_detour_mm"
                    )
                })
        }
        SidebarTab::Quality => diff.entries.iter().any(|e| {
            e.path.starts_with("process.adaptive_layer_height.")
                || e.path.starts_with("process.arachne.")
                || e.path == "process.height_ranges"
                || matches!(
                    e.path.as_str(),
                    "process.layer_height_mm"
                        | "process.first_layer_height_mm"
                        | "process.top_shell_thickness_mm"
                        | "process.bottom_shell_thickness_mm"
                        | "process.elephant_foot_compensation_mm"
                        | "process.xy_contour_compensation_mm"
                        | "process.xy_hole_compensation_mm"
                        | "process.wall_order"
                        | "process.wall_generator"
                        | "process.seam_position"
                        | "process.outer_wall_width_mm"
                        | "process.inner_wall_width_mm"
                )
        }),
        SidebarTab::Strength => diff.entries.iter().any(|e| {
            matches!(
                e.path.as_str(),
                "process.wall_loops"
                    | "process.top_shell_layers"
                    | "process.bottom_shell_layers"
                    | "process.only_one_wall_top"
                    | "process.gap_fill_enabled"
                    | "process.gap_fill_speed_mm_s"
                    | "process.gap_fill_min_width_mm"
                    | "process.monotonic_solid_infill"
                    | "process.top_surface_pattern"
                    | "process.bottom_surface_pattern"
                    | "process.sparse_infill_density"
                    | "process.sparse_infill_pattern"
                    | "process.solid_infill_width_mm"
                    | "process.sparse_infill_width_mm"
                    | "process.infill_wall_overlap_ratio"
                    | "process.brim_type"
                    | "process.brim_width_mm"
                    | "process.brim_object_gap_mm"
                    | "process.brim_ear_diameter_mm"
                    | "process.brim_ear_max_angle_deg"
                    | "process.draft_shield"
                    | "process.skirt_loops"
                    | "process.skirt_distance_mm"
                    | "process.skirt_height_layers"
                    | "process.raft_layers"
                    | "process.raft_expansion_mm"
                    | "process.raft_contact_z_distance_mm"
                    | "process.raft_first_layer_density"
            )
        }),
        SidebarTab::Speed => diff.entries.iter().any(|e| {
            matches!(
                e.path.as_str(),
                "process.outer_wall_speed_mm_s"
                    | "process.inner_wall_speed_mm_s"
                    | "process.infill_speed_mm_s"
                    | "process.first_layer_speed_mm_s"
                    | "process.first_layer_infill_speed_mm_s"
                    | "process.top_surface_speed_mm_s"
                    | "process.solid_infill_speed_mm_s"
                    | "process.detect_bridges"
                    | "process.bridge_speed_mm_s"
                    | "process.bridge_flow_ratio"
                    | "filament.bridge_fan_percent"
                    | "process.detect_overhangs"
                    | "process.overhang_threshold_deg"
                    | "process.overhang_speed_mm_s"
                    | "process.overhang_1_4_speed_mm_s"
                    | "process.overhang_2_4_speed_mm_s"
                    | "process.overhang_4_4_speed_mm_s"
                    | "process.default_acceleration_mm_s2"
                    | "process.outer_wall_acceleration_mm_s2"
                    | "process.inner_wall_acceleration_mm_s2"
                    | "process.first_layer_acceleration_mm_s2"
                    | "process.travel_acceleration_mm_s2"
                    | "filament.max_volumetric_speed_mm3_s"
                    | "filament.fan_min_percent"
                    | "filament.fan_max_percent"
                    | "filament.disable_fan_first_layers"
                    | "filament.slow_down_layer_time_s"
                    | "filament.slow_down_min_speed_mm_s"
                    | "process.small_perimeter_threshold_mm"
                    | "process.small_perimeter_speed_mm_s"
                    | "process.outer_wall_speed_smoothing"
                    | "process.outer_wall_max_speed_step_mm_s"
            )
        }),
        SidebarTab::Support => diff
            .entries
            .iter()
            .any(|e| e.path.starts_with("process.support.")),
        SidebarTab::Finish => diff.entries.iter().any(|e| {
            e.path.starts_with("process.ironing.")
                || e.path.starts_with("process.scarf_seam.")
                || e.path.starts_with("non_planar.")
                || matches!(
                    e.path.as_str(),
                    "process.arc_fitting" | "process.arc_tolerance_mm"
                )
        }),
    }
}

fn draw_inspector_body(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    app.refresh_preset_diff_if_needed();

    let plates_snap = app.session.list_plates();
    let active_plate_summary = plates_snap.iter().find(|pl| pl.active);
    let active_plate_name = active_plate_summary
        .map(|pl| pl.name.clone())
        .unwrap_or_else(|| app.session.active_plate_name().to_owned());
    let plate_ov_count = active_plate_summary
        .map(|pl| pl.override_count)
        .unwrap_or(0);
    let short_plate = crate::truncate_label(&active_plate_name, 13);
    let plate_scope_label = if plate_ov_count > 0 {
        format!("Plate: {short_plate} ({plate_ov_count})")
    } else {
        format!("Plate: {short_plate}")
    };
    let mut scope = app.settings_scope;
    if segmented_control(
        ui,
        p,
        "settings_scope_switch",
        &mut scope,
        &[
            (SettingsScope::Project, "Project (All Plates)"),
            (SettingsScope::ActivePlate, plate_scope_label.as_str()),
        ],
    ) {
        app.set_settings_scope(scope);
    }

    if app.settings_scope == SettingsScope::ActivePlate {
        let mut reset_plate_clicked = false;
        ui.add_space(4.0);
        egui::Frame::NONE
            .fill(p.accent_muted)
            .stroke(Stroke::new(1.0, p.accent))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    let msg = if plate_ov_count > 0 {
                        format!("Plate `{active_plate_name}` · {plate_ov_count} override(s)")
                    } else {
                        format!("Plate `{active_plate_name}` · inheriting project")
                    };
                    ui.label(RichText::new(msg).size(11.0).strong().color(p.accent));
                    if plate_ov_count > 0 {
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if ui
                                .add(
                                    egui::Button::new(
                                        RichText::new("Reset Plate Overrides")
                                            .size(10.5)
                                            .color(p.text_primary),
                                    )
                                    .fill(p.bg_card)
                                    .stroke(Stroke::new(1.0, p.border_subtle))
                                    .corner_radius(CornerRadius::same(5))
                                    .min_size(vec2(0.0, 18.0)),
                                )
                                .on_hover_text(
                                    "Clear all preset and setting overrides on this build plate",
                                )
                                .clicked()
                            {
                                reset_plate_clicked = true;
                            }
                        });
                    }
                });
            });
        if reset_plate_clicked {
            app.clear_active_plate_overrides();
        }
    } else if plate_ov_count > 0 {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(format!("Active plate has {plate_ov_count} override(s)."))
                    .size(10.5)
                    .color(p.accent),
            );
            ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                if ui
                    .small_button("Edit Plate")
                    .on_hover_text(
                        "Switch to Active Plate scope to inspect or edit plate overrides",
                    )
                    .clicked()
                {
                    app.set_settings_scope(SettingsScope::ActivePlate);
                }
            });
        });
    }

    ui.add_space(6.0);
    draw_preset_card(app, ui, p);
    ui.add_space(8.0);

    let mut group = app.sidebar_tab.group();
    if segmented_control(
        ui,
        p,
        "inspector_group_switch",
        &mut group,
        &[
            (InspectorGroup::Objects, "Objects"),
            (InspectorGroup::Settings, "Settings"),
            (InspectorGroup::Printer, "Printer"),
        ],
    ) {
        app.sidebar_tab = match group {
            InspectorGroup::Objects => SidebarTab::Plate,
            InspectorGroup::Settings => {
                if app.last_settings_tab.is_settings_tab() {
                    app.last_settings_tab
                } else {
                    SidebarTab::Quality
                }
            }
            InspectorGroup::Printer => SidebarTab::Machine,
        };
    }
    ui.add_space(8.0);

    egui::ScrollArea::vertical()
        .id_salt("layercraft_inspector_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            match app.sidebar_tab {
                SidebarTab::Plate => draw_plate_tab(app, ui, p),
                SidebarTab::Quality
                | SidebarTab::Strength
                | SidebarTab::Speed
                | SidebarTab::Support
                | SidebarTab::Finish => draw_settings_area(app, ui, p),
                SidebarTab::Machine => draw_machine_tab(app, ui, p),
            }
            ui.add_space(10.0);
        });
}

/// Draw the collapsible right inspector dock containing presets, group switcher, and active view.
pub fn draw_sidebar(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    if !app.sidebar_open {
        return;
    }

    if app.sidebar_tab.is_settings_tab() {
        app.last_settings_tab = app.sidebar_tab;
    }

    let resp = egui::Panel::right("layercraft_inspector")
        .default_size(332.0)
        .size_range(296.0..=440.0)
        .frame(
            egui::Frame::NONE
                .fill(p.bg_panel)
                .inner_margin(Margin::symmetric(12, 10)),
        )
        .show(ui, |ui| {
            draw_inspector_body(app, ui, p);
        })
        .response;

    let r = resp.rect;
    ui.painter().line_segment(
        [pos2(r.left(), r.top()), pos2(r.left(), r.bottom())],
        Stroke::new(1.0, p.border_subtle),
    );
}

/// Draw the inspector as a right-aligned modal overlay drawer on narrow viewports.
pub fn draw_sidebar_overlay(
    app: &mut LayerCraftApp,
    ctx: &egui::Context,
    bounds_rect: egui::Rect,
    p: &ThemePalette,
) {
    if !app.sidebar_open {
        return;
    }

    if app.sidebar_tab.is_settings_tab() {
        app.last_settings_tab = app.sidebar_tab;
    }

    let mut close_drawer = ctx.input(|i| i.key_pressed(egui::Key::Escape));

    let drawer_w = (bounds_rect.width() - 36.0)
        .clamp(240.0, 352.0)
        .min(bounds_rect.width().max(240.0));
    let drawer_h = bounds_rect.height().max(200.0);
    let drawer_left = bounds_rect.right() - drawer_w;
    let scrim_w = (drawer_left - bounds_rect.left()).max(0.0);

    if scrim_w > 1.0 {
        egui::Area::new(egui::Id::unique("layercraft_inspector_scrim"))
            .order(egui::Order::Foreground)
            .fixed_pos(bounds_rect.min)
            .show(ctx, |ui| {
                let (scrim_rect, scrim_resp) =
                    ui.allocate_exact_size(vec2(scrim_w, drawer_h), egui::Sense::click());
                let scrim_col = if p.dark {
                    egui::Color32::from_black_alpha(135)
                } else {
                    egui::Color32::from_black_alpha(85)
                };
                ui.painter().rect_filled(scrim_rect, 0.0, scrim_col);
                if scrim_resp.clicked() {
                    close_drawer = true;
                }
            });
    }

    let drawer_resp = egui::Area::new(egui::Id::unique("layercraft_inspector_drawer"))
        .order(egui::Order::Foreground)
        .fixed_pos(pos2(drawer_left, bounds_rect.top()))
        .show(ctx, |ui| {
            ui.set_min_size(vec2(drawer_w, drawer_h));
            ui.set_max_size(vec2(drawer_w, drawer_h));
            egui::Frame::NONE
                .fill(p.bg_panel)
                .inner_margin(Margin::symmetric(12, 10))
                .show(ui, |ui| {
                    ui.set_width((drawer_w - 24.0).max(200.0));
                    ui.set_height((drawer_h - 20.0).max(160.0));

                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Inspector")
                                .size(13.0)
                                .strong()
                                .color(p.text_primary),
                        );
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if icon_button(ui, p, Icon::Close, "Close inspector", false).clicked() {
                                close_drawer = true;
                            }
                        });
                    });
                    ui.add_space(6.0);

                    draw_inspector_body(app, ui, p);
                });
        })
        .response;

    let r = drawer_resp.rect;
    let painter = ctx.layer_painter(egui::LayerId::new(
        egui::Order::Foreground,
        egui::Id::unique("layercraft_inspector_drawer_edge"),
    ));
    painter.line_segment(
        [pos2(r.left(), r.top()), pos2(r.left(), r.bottom())],
        Stroke::new(1.0, p.border_subtle),
    );

    if close_drawer {
        app.sidebar_open = false;
    }
}

fn preset_section_tooltip(
    diff: &ConfigDiffReport,
    section: ConfigSection,
    is_plate_scope: bool,
) -> String {
    let mut lines = vec![if is_plate_scope {
        format!("Overridden {} settings on active plate:", section.label())
    } else {
        format!("Modified {} settings vs active preset:", section.label())
    }];
    for e in diff.entries.iter().filter(|e| e.section == section) {
        lines.push(format!(
            "• {}: {} → {}",
            e.label, e.preset_value, e.current_value
        ));
    }
    lines.join("\n")
}

fn draw_preset_row_diff_controls(
    diff: &ConfigDiffReport,
    section: ConfigSection,
    is_plate_scope: bool,
    ui: &mut egui::Ui,
    p: &ThemePalette,
    toggle_list: &mut bool,
    revert_section: &mut Option<ConfigSection>,
) {
    let count = diff.count_for(section);
    if count == 0 {
        return;
    }
    let highlight = if is_plate_scope { p.accent } else { p.warning };
    let reset_tip = if is_plate_scope {
        format!("Reset {} field overrides on active plate", section.label())
    } else {
        format!("Reset {} settings to active preset", section.label())
    };
    let reset_resp = ui
        .add(
            egui::Button::new(RichText::new("↺").size(11.0).color(highlight))
                .frame(false)
                .min_size(vec2(16.0, 18.0)),
        )
        .on_hover_text(reset_tip);
    if reset_resp.clicked() {
        *revert_section = Some(section);
    }
    let count_text = format!("+{count}");
    let pill = ui
        .add(
            egui::Button::new(RichText::new(count_text).size(10.5).color(highlight))
                .fill(p.accent_muted)
                .stroke(Stroke::new(1.0, highlight))
                .corner_radius(CornerRadius::same(8))
                .min_size(vec2(22.0, 18.0)),
        )
        .on_hover_text(preset_section_tooltip(diff, section, is_plate_scope));
    if pill.clicked() {
        *toggle_list = true;
    }
}

fn draw_preset_card(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    let is_plate_scope = app.settings_scope == SettingsScope::ActivePlate;
    let highlight = if is_plate_scope { p.accent } else { p.warning };
    let mut apply_requested = false;
    let mut plate_filament_action: Option<Option<String>> = None;
    let mut plate_process_action: Option<Option<String>> = None;
    let mut toggle_diff_list = false;
    let mut revert_section: Option<ConfigSection> = None;
    let mut revert_field: Option<String> = None;
    let mut revert_all = false;
    let total_changed = app.preset_diff.total_changed();
    let machines = app.session.profiles.list(Some(ProfileKind::Machine), false);
    let filaments = app
        .session
        .profiles
        .list(Some(ProfileKind::Filament), false);
    let processes = app.session.profiles.list(Some(ProfileKind::Process), false);

    let deletables = [
        (
            ProfileKind::Machine,
            "Printer",
            app.selected_machine_profile.clone(),
        ),
        (
            ProfileKind::Filament,
            "Filament",
            app.selected_filament_profile.clone(),
        ),
        (
            ProfileKind::Process,
            "Process",
            app.selected_process_profile.clone(),
        ),
    ];
    let custom_selected: Vec<(ProfileKind, &str, String)> = deletables
        .into_iter()
        .filter_map(|(kind, kind_lbl, opt)| {
            let name = opt?;
            if app.session.profiles.get(kind, &name).is_some()
                && !app.session.profiles.is_builtin(kind, &name)
            {
                Some((kind, kind_lbl, name))
            } else {
                None
            }
        })
        .collect();

    card(ui, p, None, |ui| {
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(if is_plate_scope {
                    "PLATE PRESETS"
                } else {
                    "PRESETS"
                })
                .size(10.5)
                .strong()
                .color(p.text_muted),
            );
            ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let more_resp = icon_button(
                    ui,
                    p,
                    Icon::MoreDots,
                    "Save, delete, or import presets",
                    false,
                );
                Popup::menu(&more_resp).show(|ui| {
                    ui.set_min_width(210.0);
                    ui.label(
                        RichText::new("Save Custom Preset")
                            .size(10.5)
                            .strong()
                            .color(p.text_muted),
                    );
                    if ui.button("Save Printer Preset...").clicked() {
                        app.open_save_preset_dialog(ProfileKind::Machine);
                        ui.close();
                    }
                    if ui.button("Save Filament Preset...").clicked() {
                        app.open_save_preset_dialog(ProfileKind::Filament);
                        ui.close();
                    }
                    if ui.button("Save Process Preset...").clicked() {
                        app.open_save_preset_dialog(ProfileKind::Process);
                        ui.close();
                    }
                    if !custom_selected.is_empty() {
                        ui.separator();
                        ui.label(
                            RichText::new("Delete Custom Preset")
                                .size(10.5)
                                .strong()
                                .color(p.text_muted),
                        );
                        for (kind, kind_lbl, name) in custom_selected {
                            if ui.button(format!("Delete {kind_lbl}: {name}")).clicked() {
                                app.delete_user_preset_action(kind, &name);
                                ui.close();
                            }
                        }
                    }
                    ui.separator();
                    if ui.button("Import Profile JSON...").clicked() {
                        app.import_profile_file_dialog();
                        ui.close();
                    }
                    #[cfg(not(target_arch = "wasm32"))]
                    if ui.button("Load Profile Folder...").clicked() {
                        app.import_profile_dir_dialog();
                        ui.close();
                    }
                });

                if total_changed > 0 {
                    let mod_lbl = if is_plate_scope {
                        format!("{total_changed} field(s)")
                    } else {
                        format!("{total_changed} modified")
                    };
                    let mod_tip = if is_plate_scope {
                        "Click to show/hide per-plate field overrides"
                    } else {
                        "Click to show/hide settings modified relative to active presets"
                    };
                    let mod_resp = ui
                        .add(
                            egui::Button::new(RichText::new(mod_lbl).size(10.5).color(highlight))
                                .fill(p.accent_muted)
                                .stroke(Stroke::new(1.0, highlight))
                                .corner_radius(CornerRadius::same(9))
                                .min_size(vec2(0.0, 18.0)),
                        )
                        .on_hover_text(mod_tip);
                    if mod_resp.clicked() {
                        toggle_diff_list = true;
                    }
                }

                if app.profile_warning_count > 0 {
                    badge(
                        ui,
                        p.accent_muted,
                        p.warning,
                        &format!("{} warn", app.profile_warning_count),
                    );
                }
            });
        });
        ui.add_space(4.0);

        let base_combo_w = (ui.available_width() - 80.0).clamp(110.0, 210.0);

        if is_plate_scope {
            setting_row(ui, p, "Printer", |ui| {
                let m_text = app
                    .selected_machine_profile
                    .as_deref()
                    .unwrap_or("(Default)");
                ui.add_enabled_ui(false, |ui| {
                    egui::ComboBox::from_id_salt("plate_prof_machine")
                        .width((base_combo_w - 64.0).clamp(76.0, 150.0))
                        .truncate()
                        .selected_text(m_text)
                        .show_ui(ui, |_| {});
                })
                .response
                .on_hover_text("Printer configuration is project-wide");
                ui.label(RichText::new("Project-wide").size(10.0).color(p.text_muted))
                    .on_hover_text("Switch to Project scope to change the printer preset");
            });

            let plate_fil = app.plate_overrides_state.filament_profile.clone();
            setting_row(ui, p, "Filament", |ui| {
                let f_count = app.preset_diff.count_for(ConfigSection::Filament);
                let has_preset_ov = plate_fil.is_some();
                let reserved =
                    if f_count > 0 { 50.0 } else { 0.0 } + if has_preset_ov { 20.0 } else { 0.0 };
                let w = (base_combo_w - reserved).clamp(74.0, 180.0);
                if has_preset_ov
                    && ui
                        .add(
                            egui::Button::new(RichText::new("↺").size(11.0).color(p.accent))
                                .frame(false)
                                .min_size(vec2(16.0, 18.0)),
                        )
                        .on_hover_text(
                            "Clear plate filament preset override (inherit from project)",
                        )
                        .clicked()
                {
                    plate_filament_action = Some(None);
                }
                draw_preset_row_diff_controls(
                    &app.preset_diff,
                    ConfigSection::Filament,
                    true,
                    ui,
                    p,
                    &mut toggle_diff_list,
                    &mut revert_section,
                );
                let f_text = plate_fil.as_deref().unwrap_or("(Inherit from Project)");
                egui::ComboBox::from_id_salt("plate_prof_filament")
                    .width(w)
                    .truncate()
                    .selected_text(f_text)
                    .show_ui(ui, |ui| {
                        let inherit_lbl = match &app.selected_filament_profile {
                            Some(proj) => format!("(Inherit from Project: {proj})"),
                            None => "(Inherit from Project)".to_owned(),
                        };
                        if ui
                            .selectable_label(plate_fil.is_none(), inherit_lbl)
                            .clicked()
                        {
                            plate_filament_action = Some(None);
                        }
                        for item in &filaments {
                            let sel = plate_fil.as_deref() == Some(item.name.as_str());
                            let label = if app
                                .session
                                .profiles
                                .is_builtin(ProfileKind::Filament, &item.name)
                            {
                                item.name.clone()
                            } else {
                                format!("{} [user]", item.name)
                            };
                            if ui.selectable_label(sel, label).clicked() {
                                plate_filament_action = Some(Some(item.name.clone()));
                            }
                        }
                    });
            });

            let plate_proc = app.plate_overrides_state.process_profile.clone();
            setting_row(ui, p, "Process", |ui| {
                let p_count = app.preset_diff.count_for(ConfigSection::Process);
                let has_preset_ov = plate_proc.is_some();
                let reserved =
                    if p_count > 0 { 50.0 } else { 0.0 } + if has_preset_ov { 20.0 } else { 0.0 };
                let w = (base_combo_w - reserved).clamp(74.0, 180.0);
                if has_preset_ov
                    && ui
                        .add(
                            egui::Button::new(RichText::new("↺").size(11.0).color(p.accent))
                                .frame(false)
                                .min_size(vec2(16.0, 18.0)),
                        )
                        .on_hover_text("Clear plate process preset override (inherit from project)")
                        .clicked()
                {
                    plate_process_action = Some(None);
                }
                draw_preset_row_diff_controls(
                    &app.preset_diff,
                    ConfigSection::Process,
                    true,
                    ui,
                    p,
                    &mut toggle_diff_list,
                    &mut revert_section,
                );
                let p_text = plate_proc.as_deref().unwrap_or("(Inherit from Project)");
                egui::ComboBox::from_id_salt("plate_prof_process")
                    .width(w)
                    .truncate()
                    .selected_text(p_text)
                    .show_ui(ui, |ui| {
                        let inherit_lbl = match &app.selected_process_profile {
                            Some(proj) => format!("(Inherit from Project: {proj})"),
                            None => "(Inherit from Project)".to_owned(),
                        };
                        if ui
                            .selectable_label(plate_proc.is_none(), inherit_lbl)
                            .clicked()
                        {
                            plate_process_action = Some(None);
                        }
                        for item in &processes {
                            let sel = plate_proc.as_deref() == Some(item.name.as_str());
                            let label = if app
                                .session
                                .profiles
                                .is_builtin(ProfileKind::Process, &item.name)
                            {
                                item.name.clone()
                            } else {
                                format!("{} [user]", item.name)
                            };
                            if ui.selectable_label(sel, label).clicked() {
                                plate_process_action = Some(Some(item.name.clone()));
                            }
                        }
                    });
            });
        } else {
            setting_row(ui, p, "Printer", |ui| {
                let m_count = app.preset_diff.count_for(ConfigSection::Machine);
                let w = if m_count > 0 {
                    (base_combo_w - 50.0).clamp(80.0, 170.0)
                } else {
                    base_combo_w
                };
                draw_preset_row_diff_controls(
                    &app.preset_diff,
                    ConfigSection::Machine,
                    false,
                    ui,
                    p,
                    &mut toggle_diff_list,
                    &mut revert_section,
                );
                let m_text = app
                    .selected_machine_profile
                    .as_deref()
                    .unwrap_or("(Default)");
                egui::ComboBox::from_id_salt("prof_machine")
                    .width(w)
                    .truncate()
                    .selected_text(m_text)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(app.selected_machine_profile.is_none(), "(Default)")
                            .clicked()
                        {
                            app.selected_machine_profile = None;
                            apply_requested = true;
                        }
                        for item in &machines {
                            let sel =
                                app.selected_machine_profile.as_deref() == Some(item.name.as_str());
                            let label = if app
                                .session
                                .profiles
                                .is_builtin(ProfileKind::Machine, &item.name)
                            {
                                item.name.clone()
                            } else {
                                format!("{} [user]", item.name)
                            };
                            if ui.selectable_label(sel, label).clicked() {
                                app.selected_machine_profile = Some(item.name.clone());
                                apply_requested = true;
                            }
                        }
                    });
            });

            setting_row(ui, p, "Filament", |ui| {
                let f_count = app.preset_diff.count_for(ConfigSection::Filament);
                let w = if f_count > 0 {
                    (base_combo_w - 50.0).clamp(80.0, 170.0)
                } else {
                    base_combo_w
                };
                draw_preset_row_diff_controls(
                    &app.preset_diff,
                    ConfigSection::Filament,
                    false,
                    ui,
                    p,
                    &mut toggle_diff_list,
                    &mut revert_section,
                );
                let f_text = app
                    .selected_filament_profile
                    .as_deref()
                    .unwrap_or("(Default)");
                egui::ComboBox::from_id_salt("prof_filament")
                    .width(w)
                    .truncate()
                    .selected_text(f_text)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(app.selected_filament_profile.is_none(), "(Default)")
                            .clicked()
                        {
                            app.selected_filament_profile = None;
                            apply_requested = true;
                        }
                        for item in &filaments {
                            let sel = app.selected_filament_profile.as_deref()
                                == Some(item.name.as_str());
                            let label = if app
                                .session
                                .profiles
                                .is_builtin(ProfileKind::Filament, &item.name)
                            {
                                item.name.clone()
                            } else {
                                format!("{} [user]", item.name)
                            };
                            if ui.selectable_label(sel, label).clicked() {
                                app.selected_filament_profile = Some(item.name.clone());
                                apply_requested = true;
                            }
                        }
                    });
            });

            setting_row(ui, p, "Process", |ui| {
                let p_count = app.preset_diff.count_for(ConfigSection::Process);
                let w = if p_count > 0 {
                    (base_combo_w - 50.0).clamp(80.0, 170.0)
                } else {
                    base_combo_w
                };
                draw_preset_row_diff_controls(
                    &app.preset_diff,
                    ConfigSection::Process,
                    false,
                    ui,
                    p,
                    &mut toggle_diff_list,
                    &mut revert_section,
                );
                let p_text = app
                    .selected_process_profile
                    .as_deref()
                    .unwrap_or("(Default)");
                egui::ComboBox::from_id_salt("prof_process")
                    .width(w)
                    .truncate()
                    .selected_text(p_text)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(app.selected_process_profile.is_none(), "(Default)")
                            .clicked()
                        {
                            app.selected_process_profile = None;
                            apply_requested = true;
                        }
                        for item in &processes {
                            let sel =
                                app.selected_process_profile.as_deref() == Some(item.name.as_str());
                            let label = if app
                                .session
                                .profiles
                                .is_builtin(ProfileKind::Process, &item.name)
                            {
                                item.name.clone()
                            } else {
                                format!("{} [user]", item.name)
                            };
                            if ui.selectable_label(sel, label).clicked() {
                                app.selected_process_profile = Some(item.name.clone());
                                apply_requested = true;
                            }
                        }
                    });
            });
        }

        if app.show_preset_diff_list && total_changed > 0 {
            ui.add_space(4.0);
            ui.separator();
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(if is_plate_scope {
                        "OVERRIDDEN ON PLATE"
                    } else {
                        "MODIFIED FROM PRESETS"
                    })
                    .size(10.0)
                    .strong()
                    .color(highlight),
                );
                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                    let reset_lbl = if is_plate_scope {
                        "Reset Fields"
                    } else {
                        "Reset All"
                    };
                    if secondary_button(ui, p, None, reset_lbl).clicked() {
                        revert_all = true;
                    }
                });
            });
            ui.add_space(2.0);
            egui::ScrollArea::vertical()
                .id_salt("preset_diff_scroll")
                .max_height(150.0)
                .show(ui, |ui| {
                    for sec in [
                        ConfigSection::Machine,
                        ConfigSection::Filament,
                        ConfigSection::Process,
                    ] {
                        let count = app.preset_diff.count_for(sec);
                        if count == 0 {
                            continue;
                        }
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("{} ({count})", sec.label()))
                                    .size(10.5)
                                    .strong()
                                    .color(p.text_primary),
                            );
                            ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                                if ui
                                    .add(
                                        egui::Button::new(
                                            RichText::new("↺").size(10.5).color(highlight),
                                        )
                                        .frame(false)
                                        .min_size(vec2(16.0, 16.0)),
                                    )
                                    .on_hover_text(format!("Reset all {} overrides", sec.label()))
                                    .clicked()
                                {
                                    revert_section = Some(sec);
                                }
                            });
                        });
                        for entry in app.preset_diff.entries.iter().filter(|e| e.section == sec) {
                            ui.horizontal(|ui| {
                                ui.add_space(6.0);
                                ui.label(RichText::new(&entry.label).size(10.5).color(highlight));
                                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                                    if ui
                                        .add(
                                            egui::Button::new(
                                                RichText::new("↺").size(10.5).color(highlight),
                                            )
                                            .frame(false)
                                            .min_size(vec2(16.0, 16.0)),
                                        )
                                        .on_hover_text(format!(
                                            "Reset {} to `{}`",
                                            entry.label, entry.preset_value
                                        ))
                                        .clicked()
                                    {
                                        revert_field = Some(entry.path.clone());
                                    }
                                    ui.label(
                                        RichText::new(format!(
                                            "{} → {}",
                                            entry.preset_value, entry.current_value
                                        ))
                                        .size(10.0)
                                        .color(p.text_muted),
                                    );
                                });
                            });
                        }
                    }
                });
        }
    });

    if toggle_diff_list {
        app.show_preset_diff_list = !app.show_preset_diff_list;
    }
    if let Some(fil_opt) = plate_filament_action {
        app.set_plate_filament_profile(fil_opt.as_deref());
    } else if let Some(proc_opt) = plate_process_action {
        app.set_plate_process_profile(proc_opt.as_deref());
    } else if apply_requested {
        app.apply_selected_profiles();
    } else if revert_all {
        app.revert_all();
    } else if let Some(sec) = revert_section {
        app.revert_section(sec);
    } else if let Some(path) = revert_field {
        app.revert_setting(&path);
    }
}

fn draw_settings_area(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    // Live filter search input
    egui::Frame::NONE
        .fill(p.bg_input)
        .stroke(Stroke::new(1.0, p.border_subtle))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let (s_rect, _) = ui.allocate_exact_size(vec2(13.0, 13.0), egui::Sense::hover());
                paint_icon(ui.painter(), s_rect, Icon::Search, p.text_muted);

                let text_w = (ui.available_width() - 26.0).max(80.0);
                ui.add(
                    egui::TextEdit::singleline(&mut app.settings_search)
                        .desired_width(text_w)
                        .frame(egui::Frame::NONE)
                        .hint_text("Filter settings (layer, infill, support, speed...)"),
                );
                if !app.settings_search.is_empty() && ui.small_button("×").clicked() {
                    app.settings_search.clear();
                }
            });
        });

    ui.add_space(7.0);

    let needle = app.settings_search.trim().to_ascii_lowercase();
    if needle.is_empty() {
        // Full-word pill navigation (no cryptic abbreviations)
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(5.0, 5.0);
            for (tab, label) in SidebarTab::SETTINGS_TABS {
                let active = app.sidebar_tab == tab;
                let has_diff = tab_has_preset_diff(tab, &app.preset_diff);
                let fill = if active { p.accent_muted } else { p.bg_card };
                let stroke = Stroke::new(1.0, if active { p.accent } else { p.border_subtle });
                let fg = if active { p.accent } else { p.text_secondary };
                let galley = ui.painter().layout_no_wrap(
                    label.to_owned(),
                    egui::FontId::new(11.5, egui::FontFamily::Proportional),
                    fg,
                );
                let extra_w = if has_diff { 24.0 } else { 16.0 };
                let (pill_rect, pill_resp) = ui.allocate_exact_size(
                    vec2(galley.size().x + extra_w, 23.0),
                    egui::Sense::click(),
                );
                if ui.is_rect_visible(pill_rect) {
                    ui.painter().rect(
                        pill_rect,
                        CornerRadius::same(11),
                        if !active && pill_resp.hovered() {
                            p.bg_hover
                        } else {
                            fill
                        },
                        stroke,
                        StrokeKind::Inside,
                    );
                    let text_x = if has_diff {
                        pill_rect.left() + 8.0
                    } else {
                        pill_rect.center().x - galley.size().x * 0.5
                    };
                    ui.painter().galley(
                        pos2(text_x, pill_rect.center().y - galley.size().y * 0.5),
                        galley,
                        fg,
                    );
                    if has_diff {
                        let dot_col = if app.settings_scope == SettingsScope::ActivePlate {
                            p.accent
                        } else {
                            p.warning
                        };
                        ui.painter().circle_filled(
                            pos2(pill_rect.right() - 8.0, pill_rect.center().y),
                            2.5,
                            dot_col,
                        );
                    }
                }
                if pill_resp.clicked() {
                    app.sidebar_tab = tab;
                    app.last_settings_tab = tab;
                }
            }
        });

        ui.add_space(7.0);
        let active_tab = app.sidebar_tab;
        render_settings_cards_for(app, ui, p, |meta| meta.tab == active_tab);
    } else {
        ui.label(
            RichText::new(format!("Matching sections for \"{needle}\""))
                .size(11.0)
                .color(p.text_muted),
        );
        ui.add_space(4.0);
        let support_style = app.active_scope_config().process.support.style;
        let matched =
            render_settings_cards_for(app, ui, p, |meta| meta.matches(&needle, support_style));
        if matched == 0 {
            card(ui, p, None, |ui| {
                ui.vertical_centered(|ui| {
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new("No matching settings found")
                            .size(12.5)
                            .strong()
                            .color(p.text_primary),
                    );
                    ui.label(
                        RichText::new(
                            "Try terms like layer, wall, infill, support, speed, ironing, or brim.",
                        )
                        .size(11.5)
                        .color(p.text_muted),
                    );
                    ui.add_space(4.0);
                    if secondary_button(ui, p, None, "Clear Filter").clicked() {
                        app.settings_search.clear();
                    }
                });
            });
        }
    }
}

fn draw_plate_tab(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    // 0. Build Plates Card
    let plates = app.session.list_plates();
    let active_plate_idx = app.session.active_plate_index();
    let active_plate_id = app.session.active_plate_id();
    let active_plate_name = app.session.active_plate_name().to_owned();
    if app.plate_rename_buf.0 != active_plate_id {
        app.plate_rename_buf = (active_plate_id, active_plate_name.clone());
    }

    let mut select_plate_idx: Option<usize> = None;
    let mut remove_plate_idx: Option<usize> = None;
    let mut add_plate_clicked = false;
    let mut commit_rename: Option<String> = None;

    let plate_count_badge = format!("{}", plates.len());
    inspector_section(
        ui,
        p,
        "sec_build_plates",
        "Build Plates",
        Some(plate_count_badge.as_str()),
        plates.len() > 1,
        |ui| {
            for plate in &plates {
                ui.horizontal(|ui| {
                    let row_bg = if plate.active {
                        p.accent_muted
                    } else {
                        egui::Color32::TRANSPARENT
                    };
                    let row_stroke = if plate.active {
                        Stroke::new(1.0, p.accent)
                    } else {
                        Stroke::new(1.0, p.border_subtle)
                    };
                    let row_resp = egui::Frame::new()
                        .fill(row_bg)
                        .stroke(row_stroke)
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(8, 4))
                        .show(ui, |ui| {
                            ui.set_width((ui.available_width() - 28.0).max(80.0));
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(format!("{}. {}", plate.index + 1, plate.name))
                                        .size(12.0)
                                        .color(if plate.active {
                                            p.text_primary
                                        } else {
                                            p.text_secondary
                                        }),
                                );
                                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                                    badge(
                                        ui,
                                        p.bg_input,
                                        p.text_muted,
                                        &format!("{} obj", plate.object_count),
                                    );
                                    if plate.sliced {
                                        badge(ui, p.accent_muted, p.success, "sliced");
                                    }
                                    if plate.has_overrides {
                                        let ov_tip = crate::plate_override_tooltip(plate);
                                        let ov_bg = if plate.active {
                                            p.bg_panel
                                        } else {
                                            p.accent_muted
                                        };
                                        let ov_lbl = format!("{} ov", plate.override_count);
                                        let ov_resp = ui
                                            .add(
                                                egui::Button::new(
                                                    RichText::new(ov_lbl)
                                                        .size(10.0)
                                                        .color(p.warning),
                                                )
                                                .fill(ov_bg)
                                                .stroke(Stroke::new(1.0, p.warning))
                                                .corner_radius(CornerRadius::same(8))
                                                .min_size(vec2(0.0, 16.0)),
                                            )
                                            .on_hover_text(ov_tip);
                                        if ov_resp.clicked() && !plate.active {
                                            select_plate_idx = Some(plate.index);
                                        }
                                    }
                                });
                            });
                        })
                        .response
                        .interact(egui::Sense::click());
                    let row_resp = if plate.has_overrides {
                        row_resp.on_hover_text(crate::plate_override_tooltip(plate))
                    } else {
                        row_resp
                    };
                    if row_resp.clicked() && !plate.active {
                        select_plate_idx = Some(plate.index);
                    }

                    ui.add_enabled_ui(plates.len() > 1, |ui| {
                        if small_icon_button(ui, p, Icon::Trash, "Remove build plate").clicked() {
                            remove_plate_idx = Some(plate.index);
                        }
                    });
                });
            }

            ui.add_space(3.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Name:").size(11.5).color(p.text_secondary));
                let edit_resp = ui.add(
                    egui::TextEdit::singleline(&mut app.plate_rename_buf.1)
                        .desired_width((ui.available_width() - 102.0).max(60.0)),
                );
                if !edit_resp.has_focus()
                    && app.plate_rename_buf.0 == active_plate_id
                    && app.plate_rename_buf.1 != active_plate_name
                    && !edit_resp.lost_focus()
                {
                    app.plate_rename_buf.1 = active_plate_name.clone();
                }
                let enter = edit_resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                if enter || (edit_resp.lost_focus() && app.plate_rename_buf.1 != active_plate_name)
                {
                    commit_rename = Some(app.plate_rename_buf.1.clone());
                }
                if secondary_button(ui, p, Some(Icon::AddPlus), "Plate")
                    .on_hover_text("Add a new empty build plate")
                    .clicked()
                {
                    add_plate_clicked = true;
                }
            });
        },
    );

    if let Some(new_name) = commit_rename {
        let trimmed = new_name.trim();
        if !trimmed.is_empty() && trimmed != active_plate_name {
            app.rename_plate(active_plate_idx, trimmed);
        }
        app.plate_rename_buf = (
            app.session.active_plate_id(),
            app.session.active_plate_name().to_owned(),
        );
    }
    if add_plate_clicked {
        app.add_plate(None);
    } else if let Some(idx) = remove_plate_idx {
        app.remove_plate(idx);
    } else if let Some(idx) = select_plate_idx {
        app.select_plate(idx);
    }

    struct ObjectOutlinerItem {
        id: u64,
        name: String,
        transform: layercraft_mesh::ObjectTransform,
        overrides: ModifierOverrides,
    }
    let entries: Vec<ObjectOutlinerItem> = app
        .session
        .objects
        .iter()
        .map(|o| ObjectOutlinerItem {
            id: o.id,
            name: o.name.clone(),
            transform: o.transform,
            overrides: o.overrides.clone(),
        })
        .collect();
    let mods_snapshot: Vec<(
        u64,
        String,
        ModifierRole,
        ModifierTransform,
        ModifierOverrides,
    )> = app
        .session
        .modifiers
        .iter()
        .map(|m| {
            (
                m.id,
                m.name.clone(),
                m.role,
                m.transform,
                m.overrides.clone(),
            )
        })
        .collect();

    enum PlateAction {
        RemoveObject(u64),
        TransformObject {
            id: u64,
            pos: [f64; 2],
            rot: [f64; 3],
            scale: [f64; 3],
        },
        SetObjectOverrides {
            id: u64,
            overrides: ModifierOverrides,
        },
        AddModifier(ModifierPrimitive, ModifierRole),
        RemoveModifier(u64),
        UpdateModifier {
            id: u64,
            role: ModifierRole,
            pos: [f64; 3],
            rot: [f64; 3],
            scale: [f64; 3],
            overrides: ModifierOverrides,
        },
    }
    let mut action: Option<PlateAction> = None;

    // 1. Outliner Section
    ui.add_space(6.0);
    let outliner_badge = format!("{}", entries.len() + mods_snapshot.len());
    inspector_section(
        ui,
        p,
        "sec_plate_outliner",
        "Build Plate Outliner",
        Some(outliner_badge.as_str()),
        true,
        |ui| {
            ui.label(
                RichText::new(format!("Objects ({})", entries.len()))
                    .size(11.0)
                    .strong()
                    .color(p.text_secondary),
            );
            if entries.is_empty() {
                ui.label(
                    RichText::new("No objects on plate — open or drop an STL/3MF.")
                        .size(11.5)
                        .color(p.text_muted),
                );
            } else {
                for item in &entries {
                    let id = item.id;
                    let selected = app.selected_object_id == Some(id);
                    let is_oob = app
                        .session
                        .plate_layout
                        .out_of_bounds_object_ids
                        .contains(&id);
                    let is_overlap = app.session.plate_layout.colliding_object_ids.contains(&id);
                    ui.horizontal(|ui| {
                        let dot_r = ui
                            .allocate_exact_size(vec2(10.0, 16.0), egui::Sense::hover())
                            .0;
                        let dot_col = if is_oob {
                            p.danger
                        } else if is_overlap {
                            p.warning
                        } else if selected {
                            p.accent
                        } else {
                            p.axis_z
                        };
                        ui.painter().circle_filled(dot_r.center(), 3.5, dot_col);
                        if ui
                            .selectable_label(selected, format!("#{id} {}", item.name))
                            .clicked()
                        {
                            app.selected_object_id = Some(id);
                            app.selected_modifier_id = None;
                            app.rebuild_scene();
                        }
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if small_icon_button(ui, p, Icon::Trash, "Remove object").clicked() {
                                action = Some(PlateAction::RemoveObject(id));
                            }
                            if is_overlap {
                                badge(ui, p.bg_panel, p.warning, "Overlap");
                            }
                            if is_oob {
                                badge(ui, p.bg_panel, p.danger, "OOB");
                            }
                            if !item.overrides.is_empty() {
                                badge(ui, p.bg_panel, p.accent, "Custom");
                            }
                        });
                    });
                }
                if app.session.plate_layout.has_issues {
                    let oob_n = app.session.plate_layout.out_of_bounds_object_ids.len();
                    let ov_n = app.session.plate_layout.colliding_pairs.len();
                    let mut parts = Vec::new();
                    if oob_n > 0 {
                        parts.push(format!("{oob_n} out of bounds"));
                    }
                    if ov_n > 0 {
                        parts.push(format!("{ov_n} overlap(s)"));
                    }
                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        badge(ui, p.bg_panel, p.danger, "Plate Check");
                        ui.label(
                            RichText::new(parts.join(", "))
                                .size(11.0)
                                .color(if oob_n > 0 { p.danger } else { p.warning }),
                        );
                        if secondary_button(ui, p, Some(Icon::ArrangeGrid), "Auto-Arrange")
                            .on_hover_text("Pack all objects cleanly inside bed bounds")
                            .clicked()
                        {
                            app.auto_arrange_plate();
                        }
                    });
                }
            }

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("Modifiers ({})", mods_snapshot.len()))
                        .size(11.0)
                        .strong()
                        .color(p.text_secondary),
                );
                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                    if ui.small_button("+ Cutout").clicked() {
                        action = Some(PlateAction::AddModifier(
                            ModifierPrimitive::Box {
                                width_mm: 12.0,
                                depth_mm: 12.0,
                                height_mm: 10.0,
                            },
                            ModifierRole::NegativePart,
                        ));
                    }
                    if ui.small_button("+ Cyl").clicked() {
                        action = Some(PlateAction::AddModifier(
                            ModifierPrimitive::Cylinder {
                                radius_mm: 6.0,
                                height_mm: 10.0,
                                segments: 32,
                            },
                            ModifierRole::Modifier,
                        ));
                    }
                    if ui.small_button("+ Box").clicked() {
                        action = Some(PlateAction::AddModifier(
                            ModifierPrimitive::Box {
                                width_mm: 12.0,
                                depth_mm: 12.0,
                                height_mm: 10.0,
                            },
                            ModifierRole::Modifier,
                        ));
                    }
                });
            });

            if mods_snapshot.is_empty() {
                ui.label(
                    RichText::new("No 3D modifier volumes.")
                        .size(11.5)
                        .color(p.text_muted),
                );
            } else {
                for (id, name, role, _, _) in &mods_snapshot {
                    let selected = app.selected_modifier_id == Some(*id);
                    let role_col = match role {
                        ModifierRole::Modifier => p.warning,
                        ModifierRole::SupportBlocker => p.danger,
                        ModifierRole::SupportEnforcer => p.success,
                        ModifierRole::NegativePart => egui::Color32::from_rgb(217, 56, 184),
                    };
                    ui.horizontal(|ui| {
                        let dot_r = ui
                            .allocate_exact_size(vec2(10.0, 16.0), egui::Sense::hover())
                            .0;
                        ui.painter().circle_filled(dot_r.center(), 3.5, role_col);
                        if ui
                            .selectable_label(selected, format!("#{id} {name} ({})", role.label()))
                            .clicked()
                        {
                            app.selected_modifier_id = Some(*id);
                            app.selected_object_id = None;
                            app.rebuild_scene();
                        }
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if small_icon_button(ui, p, Icon::Trash, "Remove modifier").clicked() {
                                action = Some(PlateAction::RemoveModifier(*id));
                            }
                        });
                    });
                }
            }
        },
    );

    // 2. Selected Object Transform & Overrides Inspector
    if let Some(sel_id) = app.selected_object_id
        && let Some(item) = entries.iter().find(|item| item.id == sel_id)
    {
        ui.add_space(6.0);
        let title = format!("Transform — #{sel_id} {}", item.name);
        inspector_section(ui, p, "sec_selected_transform", &title, None, true, |ui| {
            let mut pos = item.transform.position_xy_mm;
            let mut rot = item.transform.rotation_deg;
            let [mut uni_scale, _, _] = item.transform.scale;
            let mut xf_changed = false;
            let bw = app.active_scope_config().machine.bed_width_mm;
            let bd = app.active_scope_config().machine.bed_depth_mm;

            xf_changed |= xy_row(
                ui,
                p,
                "Position (mm)",
                &mut pos,
                [1.0..=bw, 1.0..=bd],
                0.5,
                "",
            );
            ui.add_space(4.0);
            xf_changed |= xyz_row(ui, p, "Rotation (°)", &mut rot, -180.0..=180.0, 1.0, "°");
            ui.add_space(4.0);
            setting_row(ui, p, "Uniform scale", |ui| {
                xf_changed |= unit_drag(ui, &mut uni_scale, 0.1..=5.0, 0.02, "×").changed();
            });

            if xf_changed && action.is_none() {
                action = Some(PlateAction::TransformObject {
                    id: sel_id,
                    pos,
                    rot,
                    scale: [uni_scale, uni_scale, uni_scale],
                });
            }

            ui.add_space(6.0);
            ui.separator();
            ui.add_space(4.0);
            ui.label(
                RichText::new("PER-OBJECT OVERRIDES")
                    .size(10.0)
                    .strong()
                    .color(p.text_muted),
            );
            let mut ov = item.overrides.clone();
            let mut ov_changed = false;
            draw_overrides_editor(ui, p, &mut ov, "obj", &mut ov_changed);
            if ov_changed && action.is_none() {
                action = Some(PlateAction::SetObjectOverrides {
                    id: sel_id,
                    overrides: ov,
                });
            }
        });
    }

    // 3. Selected Modifier Inspector
    if let Some(sel_id) = app.selected_modifier_id
        && let Some((_, name, role_cur, xf, ov_cur)) =
            mods_snapshot.iter().find(|(id, _, _, _, _)| *id == sel_id)
    {
        ui.add_space(6.0);
        let title = format!("Modifier — #{sel_id} {name}");
        inspector_section(ui, p, "sec_selected_modifier", &title, None, true, |ui| {
            let mut role = *role_cur;
            let mut pos = xf.position_xyz_mm;
            let mut rot = xf.rotation_deg;
            let mut scale = xf.scale;
            let mut ov = ov_cur.clone();
            let mut changed = false;
            let max_dim = app
                .active_scope_config()
                .machine
                .bed_width_mm
                .max(app.active_scope_config().machine.bed_depth_mm)
                .max(app.active_scope_config().machine.bed_height_mm);

            setting_row(ui, p, "Role", |ui| {
                egui::ComboBox::from_id_salt("mod_role_combo")
                    .selected_text(role.label())
                    .show_ui(ui, |ui| {
                        for r in ModifierRole::ALL {
                            changed |= ui.selectable_value(&mut role, r, r.label()).changed();
                        }
                    });
            });
            ui.add_space(4.0);
            changed |= xyz_row(ui, p, "Position (mm)", &mut pos, 0.0..=max_dim, 0.5, "");
            ui.add_space(4.0);
            let [_, _, mut rot_z] = rot;
            setting_row(ui, p, "Rotation Z", |ui| {
                if unit_drag(ui, &mut rot_z, -180.0..=180.0, 1.0, "°").changed() {
                    rot = [0.0, 0.0, rot_z];
                    changed = true;
                }
            });
            ui.add_space(4.0);
            changed |= xyz_row(ui, p, "Scale", &mut scale, 0.1..=10.0, 0.05, "×");

            if role == ModifierRole::Modifier {
                ui.add_space(6.0);
                ui.separator();
                ui.add_space(4.0);
                ui.label(
                    RichText::new("LOCAL OVERRIDES")
                        .size(10.0)
                        .strong()
                        .color(p.text_muted),
                );
                draw_overrides_editor(ui, p, &mut ov, "mod", &mut changed);
            }

            if changed && action.is_none() {
                action = Some(PlateAction::UpdateModifier {
                    id: sel_id,
                    role,
                    pos,
                    rot,
                    scale,
                    overrides: ov,
                });
            }
        });
    }

    match action {
        Some(PlateAction::RemoveObject(id)) => app.remove_object(id),
        Some(PlateAction::TransformObject {
            id,
            pos,
            rot,
            scale,
        }) => app.transform_object(id, pos, rot, scale),
        Some(PlateAction::SetObjectOverrides { id, overrides }) => {
            app.set_object_overrides(id, overrides);
        }
        Some(PlateAction::AddModifier(prim, role)) => app.add_modifier_primitive(prim, role),
        Some(PlateAction::RemoveModifier(id)) => app.remove_modifier(id),
        Some(PlateAction::UpdateModifier {
            id,
            role,
            pos,
            rot,
            scale,
            overrides,
        }) => app.update_modifier(id, role, pos, rot, scale, overrides),
        None => {}
    }

    // 4. Print Sequence Section
    ui.add_space(6.0);
    let seq_is_by_obj = app.active_scope_config().process.print_sequence == PrintSequence::ByObject;
    inspector_section(
        ui,
        p,
        "sec_print_sequence",
        "Print Sequence",
        None,
        seq_is_by_obj,
        |ui| {
            diff_row(
                app,
                ui,
                p,
                "Print sequence",
                "process.print_sequence",
                |ui, cfg| {
                    egui::ComboBox::from_id_salt("print_sequence_combo")
                        .selected_text(cfg.process.print_sequence.label())
                        .show_ui(ui, |ui| {
                            for seq in PrintSequence::ALL {
                                ui.selectable_value(
                                    &mut cfg.process.print_sequence,
                                    seq,
                                    seq.label(),
                                );
                            }
                        });
                },
            );
            if app.active_scope_config().process.print_sequence == PrintSequence::ByObject {
                diff_row(
                    app,
                    ui,
                    p,
                    "Clearance radius",
                    "process.extruder_clearance_radius_mm",
                    |ui, cfg| {
                        unit_drag(
                            ui,
                            &mut cfg.process.extruder_clearance_radius_mm,
                            5.0..=150.0,
                            0.5,
                            "mm",
                        );
                    },
                );
                diff_row(
                    app,
                    ui,
                    p,
                    "Clearance height",
                    "process.extruder_clearance_height_mm",
                    |ui, cfg| {
                        unit_drag(
                            ui,
                            &mut cfg.process.extruder_clearance_height_mm,
                            1.0..=250.0,
                            0.5,
                            "mm",
                        );
                    },
                );
            }
        },
    );

    // 5. Height Ranges Section
    ui.add_space(6.0);
    let hr_count = app.active_scope_config().process.height_ranges.len();
    let hr_badge = (hr_count > 0).then(|| hr_count.to_string());
    let mut revert_height_ranges = false;
    let mut hr_working = app.active_scope_config().clone();
    let hr_before = hr_working.clone();
    let hr_hint = app
        .diff_hint_for("process.height_ranges")
        .map(str::to_owned);
    let hr_highlight = if app.settings_scope == SettingsScope::ActivePlate {
        p.accent
    } else {
        p.warning
    };
    inspector_section(
        ui,
        p,
        "sec_height_ranges",
        "Height Range Bands",
        hr_badge.as_deref(),
        hr_count > 0,
        |ui| {
            let max_nozzle_h = (hr_working.machine.nozzle_diameter_mm * 1.25).max(0.04);
            let proc_cfg = &mut hr_working.process;
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Override layer height by Z range")
                        .size(11.5)
                        .color(p.text_muted),
                );
                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                    if ui.small_button("+ Add Z Band").clicked() {
                        let z0 = proc_cfg
                            .height_ranges
                            .last()
                            .map(|r| r.max_z_mm)
                            .unwrap_or(0.0);
                        proc_cfg.height_ranges.push(HeightRangeModifier {
                            min_z_mm: z0,
                            max_z_mm: z0 + 5.0,
                            layer_height_mm: Some(proc_cfg.layer_height_mm),
                            overrides: ModifierOverrides::default(),
                        });
                    }
                    if let Some(hint) = &hr_hint
                        && ui
                            .add(
                                egui::Button::new(
                                    RichText::new("↺").size(11.0).color(hr_highlight),
                                )
                                .frame(false)
                                .min_size(vec2(16.0, 18.0)),
                            )
                            .on_hover_text(format!("Revert Z bands (baseline: {hint})"))
                            .clicked()
                    {
                        revert_height_ranges = true;
                    }
                });
            });

            let mut rm_hr_idx: Option<usize> = None;
            for (ri, hr) in proc_cfg.height_ranges.iter_mut().enumerate() {
                ui.push_id(ri, |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Z:");
                        if ui
                            .add(
                                egui::DragValue::new(&mut hr.min_z_mm)
                                    .speed(0.2)
                                    .range(0.0..=500.0),
                            )
                            .changed()
                            && hr.max_z_mm <= hr.min_z_mm
                        {
                            hr.max_z_mm = hr.min_z_mm + 0.5;
                        }
                        ui.label("–");
                        let min_hi = hr.min_z_mm + 0.1;
                        ui.add(
                            egui::DragValue::new(&mut hr.max_z_mm)
                                .speed(0.2)
                                .range(min_hi..=500.0),
                        );
                        let mut h_val = hr.layer_height_mm.unwrap_or(0.0);
                        if ui
                            .add(
                                egui::DragValue::new(&mut h_val)
                                    .speed(0.01)
                                    .prefix("h:")
                                    .range(0.0..=max_nozzle_h),
                            )
                            .changed()
                        {
                            hr.layer_height_mm = if h_val <= 1e-4 {
                                None
                            } else {
                                Some(h_val.clamp(0.02, max_nozzle_h))
                            };
                        }
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if small_icon_button(ui, p, Icon::Trash, "Remove Z band").clicked() {
                                rm_hr_idx = Some(ri);
                            }
                        });
                    });
                });
            }
            if let Some(ri) = rm_hr_idx
                && ri < proc_cfg.height_ranges.len()
            {
                proc_cfg.height_ranges.remove(ri);
            }
        },
    );
    if revert_height_ranges {
        app.revert_setting("process.height_ranges");
    } else if hr_working != hr_before {
        app.apply_scope_config_edit(&hr_before, &hr_working);
    }

    // 6. Pause / Color Change / Custom Z Events Section
    ui.add_space(6.0);
    let ze_count = app.active_scope_config().process.z_events.len();
    let ze_badge = (ze_count > 0).then(|| ze_count.to_string());
    let mut revert_z_events = false;
    let mut ze_working = app.active_scope_config().clone();
    let ze_before = ze_working.clone();
    let ze_hint = app.diff_hint_for("process.z_events").map(str::to_owned);
    let ze_highlight = if app.settings_scope == SettingsScope::ActivePlate {
        p.accent
    } else {
        p.warning
    };
    inspector_section(
        ui,
        p,
        "sec_z_events",
        "Pause / Color Change (Z Events)",
        ze_badge.as_deref(),
        ze_count > 0,
        |ui| {
            let max_bed_z = ze_working.machine.bed_height_mm;
            let proc_cfg = &mut ze_working.process;
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Insert M601/PAUSE, M600, or custom G-code at Z")
                        .size(11.0)
                        .color(p.text_muted),
                );
                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                    if ui.small_button("+ Add Z Event").clicked() {
                        let next_z = proc_cfg
                            .z_events
                            .last()
                            .map(|e| e.z_mm + 5.0)
                            .unwrap_or(5.0)
                            .min(max_bed_z);
                        proc_cfg.z_events.push(LayerZEvent {
                            z_mm: next_z,
                            action: ZEventAction::Pause,
                            message: None,
                            custom_gcode: None,
                        });
                    }
                    if let Some(hint) = &ze_hint
                        && ui
                            .add(
                                egui::Button::new(
                                    RichText::new("↺").size(11.0).color(ze_highlight),
                                )
                                .frame(false)
                                .min_size(vec2(16.0, 18.0)),
                            )
                            .on_hover_text(format!("Revert Z events (baseline: {hint})"))
                            .clicked()
                    {
                        revert_z_events = true;
                    }
                });
            });

            let mut rm_ev_idx: Option<usize> = None;
            for (ei, ev) in proc_cfg.z_events.iter_mut().enumerate() {
                ui.push_id(("z_ev", ei), |ui| {
                    ui.add_space(3.0);
                    ui.horizontal(|ui| {
                        ui.label("Z:");
                        ui.add(
                            egui::DragValue::new(&mut ev.z_mm)
                                .speed(0.2)
                                .range(0.05..=max_bed_z)
                                .suffix(" mm"),
                        );
                        egui::ComboBox::from_id_salt(("z_ev_action", ei))
                            .width(120.0)
                            .selected_text(ev.action.label())
                            .show_ui(ui, |ui| {
                                for act in ZEventAction::ALL {
                                    ui.selectable_value(&mut ev.action, act, act.label());
                                }
                            });
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if small_icon_button(ui, p, Icon::Trash, "Remove Z event").clicked() {
                                rm_ev_idx = Some(ei);
                            }
                        });
                    });
                    if ev.action == ZEventAction::CustomGcode {
                        let mut buf = ev.custom_gcode.clone().unwrap_or_default();
                        let resp = ui.add(
                            egui::TextEdit::singleline(&mut buf)
                                .hint_text("e.g. M118 Z={layer_z}")
                                .desired_width(f32::INFINITY),
                        );
                        if resp.changed() {
                            ev.custom_gcode = if buf.trim().is_empty() {
                                None
                            } else {
                                Some(buf)
                            };
                        }
                    } else {
                        let mut msg_buf = ev.message.clone().unwrap_or_default();
                        let resp = ui.add(
                            egui::TextEdit::singleline(&mut msg_buf)
                                .hint_text("Optional M117 display message")
                                .desired_width(f32::INFINITY),
                        );
                        if resp.changed() {
                            ev.message = if msg_buf.trim().is_empty() {
                                None
                            } else {
                                Some(msg_buf)
                            };
                        }
                    }
                });
            }
            if let Some(ei) = rm_ev_idx
                && ei < proc_cfg.z_events.len()
            {
                proc_cfg.z_events.remove(ei);
            }
        },
    );
    if revert_z_events {
        app.revert_setting("process.z_events");
    } else if ze_working != ze_before {
        app.apply_scope_config_edit(&ze_before, &ze_working);
    }

    // 5. Mesh Summary Card
    if let Some(insp) = app.session.plate_inspection.clone() {
        ui.add_space(6.0);
        let mut repair_clicked = false;
        inspector_section(
            ui,
            p,
            "sec_mesh_summary",
            "Mesh Summary",
            if insp.needs_repair {
                Some("Repair")
            } else {
                None
            },
            insp.needs_repair,
            |ui| {
                setting_row(ui, p, "Triangles", |ui| {
                    ui.label(format!("{}", insp.triangle_count));
                });
                setting_row(ui, p, "Volume", |ui| {
                    ui.label(format!("{:.1} mm³", insp.volume_mm3));
                });
                if let Some(bb) = insp.aabb {
                    let s = bb.size();
                    setting_row(ui, p, "Dimensions", |ui| {
                        ui.label(format!("{:.1} × {:.1} × {:.1} mm", s.x, s.y, s.z));
                    });
                }
                setting_row(ui, p, "Topology", |ui| {
                    if !insp.needs_repair {
                        badge(ui, p.bg_panel, p.success, "Watertight");
                    } else if insp.inverted_shells > 0 {
                        badge(
                            ui,
                            p.bg_panel,
                            p.warning,
                            &format!("{} inverted shell(s)", insp.inverted_shells),
                        );
                    } else if insp.inconsistent_winding_edges > 0 {
                        badge(
                            ui,
                            p.bg_panel,
                            p.warning,
                            &format!("{} flipped edge(s)", insp.inconsistent_winding_edges),
                        );
                    } else if insp.boundary_edges > 0 {
                        badge(
                            ui,
                            p.bg_panel,
                            p.warning,
                            &format!("{} open edge(s)", insp.boundary_edges),
                        );
                    } else {
                        badge(
                            ui,
                            p.bg_panel,
                            p.warning,
                            &format!("{} non-manifold", insp.non_manifold_edges),
                        );
                    }
                });
                if insp.needs_repair {
                    let mut details = Vec::new();
                    if insp.boundary_edges > 0 {
                        details.push(format!("{} open", insp.boundary_edges));
                    }
                    if insp.inconsistent_winding_edges > 0 {
                        details.push(format!("{} flipped", insp.inconsistent_winding_edges));
                    }
                    if insp.inverted_shells > 0 {
                        details.push(format!("{} inverted", insp.inverted_shells));
                    }
                    if insp.duplicate_triangles > 0 {
                        details.push(format!("{} dup", insp.duplicate_triangles));
                    }
                    if insp.degenerate_triangles > 0 {
                        details.push(format!("{} deg", insp.degenerate_triangles));
                    }
                    if insp.non_manifold_edges > insp.boundary_edges {
                        details.push(format!(
                            "{} over-shared",
                            insp.non_manifold_edges - insp.boundary_edges
                        ));
                    }
                    if !details.is_empty() {
                        ui.add_space(2.0);
                        ui.label(
                            RichText::new(format!("Defects: {}", details.join(", ")))
                                .size(11.0)
                                .color(p.text_muted),
                        );
                    }
                    ui.add_space(3.0);
                    if secondary_button(ui, p, None, "Repair Mesh")
                    .on_hover_text(
                        "Weld close vertices, remove duplicates, orient shells outward, and fill holes",
                    )
                    .clicked()
                {
                    repair_clicked = true;
                }
                }
            },
        );
        if repair_clicked {
            app.repair_plate_mesh(None);
        }

        ui.add_space(6.0);
        let mut analyze_clicked = false;
        let mut fix_tree_supports = false;
        let mut fix_brim = false;
        let mut fix_repair = false;
        let mut fix_arrange = false;
        let mesh_needs_repair = insp.needs_repair;
        let layout_has_issues = app.session.plate_layout.has_issues;
        let can_arrange = app.session.objects.len() > 1;
        let eff_cfg = &app.plate_effective_config;
        let support_enabled = eff_cfg.process.support.enabled;
        let has_outer_adhesion = eff_cfg.process.raft_layers > 0
            || matches!(eff_cfg.process.effective_brim_type(), BrimType::MouseEars)
            || (matches!(
                eff_cfg.process.effective_brim_type(),
                BrimType::OuterOnly | BrimType::OuterAndInner
            ) && eff_cfg.process.brim_width_mm >= 5.0);

        let show_dfm_open = app.printability_report.is_some();
        inspector_section(
            ui,
            p,
            "sec_printability_dfm",
            "Printability / DFM",
            None,
            show_dfm_open,
            |ui| {
                if let Some(report) = &app.printability_report {
                    let (risk_col, risk_lbl) = match report.overall_risk {
                        PrintabilityRisk::Low => (p.success, "Low Risk"),
                        PrintabilityRisk::Medium => (p.warning, "Moderate Risk"),
                        PrintabilityRisk::High => (p.danger, "High Risk"),
                    };
                    ui.horizontal(|ui| {
                        badge(ui, p.bg_panel, risk_col, risk_lbl);
                        let scope = if report.sliced {
                            format!("{} layers", report.layer_count)
                        } else {
                            "pre-slice".to_owned()
                        };
                        ui.label(
                            RichText::new(format!("{} issue(s) ({scope})", report.issues.len()))
                                .size(11.0)
                                .color(p.text_muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                            if ui.small_button("Re-analyze").clicked() {
                                analyze_clicked = true;
                            }
                        });
                    });

                    if report.issues.is_empty() {
                        ui.add_space(2.0);
                        ui.label(
                            RichText::new("No printability warnings detected.")
                                .size(11.0)
                                .color(p.text_muted),
                        );
                    } else {
                        ui.add_space(3.0);
                        for issue in report.issues.iter().take(4) {
                            let (sev_col, sev_lbl) = match issue.severity {
                                IssueSeverity::Critical => (p.danger, "Crit"),
                                IssueSeverity::Warning => (p.warning, "Warn"),
                                IssueSeverity::Info => (p.accent, "Info"),
                            };
                            ui.horizontal_wrapped(|ui| {
                                badge(ui, p.bg_panel, sev_col, sev_lbl);
                                ui.label(
                                    RichText::new(&issue.summary)
                                        .size(11.0)
                                        .color(p.text_secondary),
                                )
                                .on_hover_text(&issue.suggestion);
                            });
                        }
                        if report.issues.len() > 4 {
                            ui.label(
                                RichText::new(format!(
                                    "+{} more issue(s)",
                                    report.issues.len() - 4
                                ))
                                .size(10.5)
                                .color(p.text_muted),
                            );
                        }
                    }

                    let needs_supports_fix = !support_enabled
                        && report.issues.iter().any(|i| {
                            matches!(
                                i.category,
                                IssueCategory::FloatingIsland | IssueCategory::Overhang
                            )
                        });
                    let needs_brim_fix = !has_outer_adhesion
                        && report
                            .issues
                            .iter()
                            .any(|i| i.category == IssueCategory::BedAdhesion);

                    if needs_supports_fix
                        || needs_brim_fix
                        || mesh_needs_repair
                        || (layout_has_issues && can_arrange)
                    {
                        ui.add_space(4.0);
                        ui.horizontal_wrapped(|ui| {
                            if needs_supports_fix
                                && secondary_button(ui, p, None, "Enable Tree Supports")
                                    .on_hover_text("Turn on organic/tree supports (undoable)")
                                    .clicked()
                            {
                                fix_tree_supports = true;
                            }
                            if needs_brim_fix
                                && secondary_button(ui, p, None, "Add 5mm Brim")
                                    .on_hover_text("Set brim width to 5 mm for bed adhesion")
                                    .clicked()
                            {
                                fix_brim = true;
                            }
                            if mesh_needs_repair
                                && secondary_button(ui, p, None, "Repair Mesh").clicked()
                            {
                                fix_repair = true;
                            }
                            if layout_has_issues
                                && can_arrange
                                && secondary_button(ui, p, Some(Icon::ArrangeGrid), "Auto-Arrange")
                                    .clicked()
                            {
                                fix_arrange = true;
                            }
                        });
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "Inspect overhangs, floating islands, thin walls, and bed adhesion.",
                        )
                        .size(11.0)
                        .color(p.text_muted),
                    );
                    ui.add_space(3.0);
                    if secondary_button(ui, p, None, "Analyze Printability").clicked() {
                        analyze_clicked = true;
                    }
                }
            },
        );

        if analyze_clicked {
            app.analyze_printability_action();
        } else if fix_tree_supports {
            app.apply_quick_fix_tree_supports();
        } else if fix_brim {
            app.apply_quick_fix_brim();
        } else if fix_repair {
            app.repair_plate_mesh(None);
        } else if fix_arrange {
            app.auto_arrange_plate();
        }
    }
}

struct SettingsCardMeta {
    tab: SidebarTab,
    id: &'static str,
    title: &'static str,
    keywords: &'static str,
    requires_tree_support: bool,
    body: fn(&mut LayerCraftApp, &mut egui::Ui, &ThemePalette),
}

impl SettingsCardMeta {
    fn matches(&self, needle: &str, support_style: SupportStyle) -> bool {
        if self.requires_tree_support && support_style != SupportStyle::Tree {
            return false;
        }
        self.title.to_ascii_lowercase().contains(needle) || self.keywords.contains(needle)
    }
}

const SETTINGS_CARDS: &[SettingsCardMeta] = &[
    SettingsCardMeta {
        tab: SidebarTab::Quality,
        id: "q_layers_shells",
        title: "Layer Heights & Shells",
        keywords: "layer height first top bottom min thick shell quality",
        requires_tree_support: false,
        body: sec_quality_layer_shells,
    },
    SettingsCardMeta {
        tab: SidebarTab::Quality,
        id: "q_adaptive",
        title: "Adaptive Layer Height",
        keywords: "adaptive variable layer height min max quality bias smooth radius step ratio",
        requires_tree_support: false,
        body: sec_quality_adaptive,
    },
    SettingsCardMeta {
        tab: SidebarTab::Quality,
        id: "q_accuracy",
        title: "Dimensional Accuracy",
        keywords: "elephant foot xy contour hole compensation dimensional accuracy tolerance",
        requires_tree_support: false,
        body: sec_quality_accuracy,
    },
    SettingsCardMeta {
        tab: SidebarTab::Quality,
        id: "q_walls_seam",
        title: "Perimeter Walls & Seam",
        keywords: "wall order generator classic arachne bead width feature seam position aligned nearest random outer inner perimeter",
        requires_tree_support: false,
        body: sec_quality_walls_seam,
    },
    SettingsCardMeta {
        tab: SidebarTab::Strength,
        id: "s_walls_solid",
        title: "Walls & Solid Shells",
        keywords: "wall loops top bottom shell layers gap fill monotonic top bottom surface pattern strength",
        requires_tree_support: false,
        body: sec_strength_walls_solid,
    },
    SettingsCardMeta {
        tab: SidebarTab::Strength,
        id: "s_sparse_infill",
        title: "Sparse Infill",
        keywords: "sparse infill density pattern gyroid grid honeycomb cubic overlap strength",
        requires_tree_support: false,
        body: sec_strength_sparse_infill,
    },
    SettingsCardMeta {
        tab: SidebarTab::Strength,
        id: "s_bed_adhesion",
        title: "Bed Adhesion",
        keywords: "bed adhesion skirt loops distance height draft shield brim type width gap inner outer mouse ears corner angle raft layers expansion contact density",
        requires_tree_support: false,
        body: sec_strength_bed_adhesion,
    },
    SettingsCardMeta {
        tab: SidebarTab::Speed,
        id: "sp_print",
        title: "Print Speeds",
        keywords: "print speed outer inner wall sparse infill first layer",
        requires_tree_support: false,
        body: sec_speed_print,
    },
    SettingsCardMeta {
        tab: SidebarTab::Speed,
        id: "sp_bridges_overhangs",
        title: "Bridges & Overhangs",
        keywords: "detect bridge flow ratio fan overhang angle threshold speed",
        requires_tree_support: false,
        body: sec_speed_bridges_overhangs,
    },
    SettingsCardMeta {
        tab: SidebarTab::Speed,
        id: "sp_cooling_flow",
        title: "Cooling & Volumetric Flow",
        keywords: "cooling max volumetric flow fan min max disable first layers slowdown layer time speed",
        requires_tree_support: false,
        body: sec_speed_cooling_flow,
    },
    SettingsCardMeta {
        tab: SidebarTab::Speed,
        id: "sp_acceleration",
        title: "Acceleration (0 = Firmware)",
        keywords: "acceleration default outer wall first layer travel firmware",
        requires_tree_support: false,
        body: sec_speed_acceleration,
    },
    SettingsCardMeta {
        tab: SidebarTab::Support,
        id: "sup_auto",
        title: "Automatic Supports",
        keywords: "support enable style grid snug tree build plate threshold angle top z gap xy clearance spacing interface layers",
        requires_tree_support: false,
        body: sec_support_auto,
    },
    SettingsCardMeta {
        tab: SidebarTab::Support,
        id: "sup_tree",
        title: "Tree Branching",
        keywords: "tree support branch angle tip trunk diameter distance wall loops flare organic",
        requires_tree_support: true,
        body: sec_support_tree,
    },
    SettingsCardMeta {
        tab: SidebarTab::Finish,
        id: "fin_ironing",
        title: "Top-Surface Ironing",
        keywords: "ironing mode flow line spacing perimeter inset speed finish",
        requires_tree_support: false,
        body: sec_finish_ironing,
    },
    SettingsCardMeta {
        tab: SidebarTab::Finish,
        id: "fin_scarf",
        title: "Scarf Seams",
        keywords: "scarf seam enable length steps start height flow finish",
        requires_tree_support: false,
        body: sec_finish_scarf,
    },
    SettingsCardMeta {
        tab: SidebarTab::Finish,
        id: "fin_arc",
        title: "Arc Fitting (G2 / G3)",
        keywords: "arc fitting g2 g3 tolerance gcode finish",
        requires_tree_support: false,
        body: sec_finish_arc,
    },
    SettingsCardMeta {
        tab: SidebarTab::Finish,
        id: "fin_non_planar",
        title: "Non-Planar Top Surface (Experimental)",
        keywords: "non-planar nonplanar conformal top surface slope clearance chord layers finish",
        requires_tree_support: false,
        body: sec_finish_non_planar,
    },
];

fn render_settings_cards_for(
    app: &mut LayerCraftApp,
    ui: &mut egui::Ui,
    p: &ThemePalette,
    predicate: impl Fn(&SettingsCardMeta) -> bool,
) -> usize {
    let mut rendered = 0usize;
    for meta in SETTINGS_CARDS {
        if meta.requires_tree_support
            && app.active_scope_config().process.support.style != SupportStyle::Tree
        {
            continue;
        }
        if !predicate(meta) {
            continue;
        }
        if rendered > 0 {
            ui.add_space(6.0);
        }
        ui.push_id(meta.id, |ui| {
            card(ui, p, Some(meta.title), |ui| (meta.body)(app, ui, p));
        });
        rendered += 1;
    }
    rendered
}

pub(crate) fn setting_disabled_reason(
    cfg: &PrintConfig,
    path: &str,
    has_support_enforcer: bool,
) -> Option<&'static str> {
    match path {
        "process.adaptive_layer_height.min_layer_height_mm"
        | "process.adaptive_layer_height.max_layer_height_mm"
        | "process.adaptive_layer_height.quality"
        | "process.adaptive_layer_height.smooth_radius_mm"
        | "process.adaptive_layer_height.max_step_ratio"
            if !cfg.process.adaptive_layer_height.enabled =>
        {
            Some(
                "Disabled because Adaptive layer height is off. Enable Adaptive layer height above to configure.",
            )
        }
        "process.only_one_wall_top" if cfg.process.wall_loops <= 1 => {
            Some("Unused when Wall loops is 0 or 1 (top surface already has at most one wall).")
        }
        "process.gap_fill_enabled"
        | "process.gap_fill_speed_mm_s"
        | "process.gap_fill_min_width_mm"
            if cfg.process.wall_generator == WallGenerator::Arachne =>
        {
            Some(
                "Unused under Arachne wall generator (Arachne fills narrow gaps automatically with variable-width walls). Switch Wall generator to Classic to use Gap fill.",
            )
        }
        "process.gap_fill_speed_mm_s" | "process.gap_fill_min_width_mm"
            if !cfg.process.gap_fill_enabled =>
        {
            Some("Disabled because Gap fill is off. Enable Gap fill above to configure.")
        }
        "process.sparse_infill_pattern" if cfg.process.sparse_infill_density <= 0.0 => {
            Some("Unused when Infill density is 0%.")
        }
        "process.sparse_infill_pattern" if cfg.process.sparse_infill_density >= 0.999 => {
            Some("Unused at 100% Infill density (printed as solid infill).")
        }
        "process.infill_wall_overlap_ratio" if cfg.process.wall_loops == 0 => {
            Some("Unused when Wall loops is 0 (no perimeter walls to overlap).")
        }
        "process.brim_type"
        | "process.brim_width_mm"
        | "process.brim_ear_diameter_mm"
        | "process.brim_ear_max_angle_deg"
        | "process.brim_object_gap_mm"
            if cfg.process.raft_layers > 0 =>
        {
            Some("Bypassed while Raft layers > 0. Set Raft layers to 0 to use a Brim.")
        }
        "process.skirt_height_layers" if cfg.process.draft_shield == DraftShieldMode::Enabled => {
            Some(
                "Overridden by Full-height Draft shield (skirt extends to the full height of the part).",
            )
        }
        "process.small_perimeter_speed_mm_s" if cfg.process.small_perimeter_threshold_mm <= 0.0 => {
            Some("Disabled because Small perimeter radius is 0 mm.")
        }
        "process.bridge_speed_mm_s"
        | "process.bridge_flow_ratio"
        | "filament.bridge_fan_percent"
            if !cfg.process.detect_bridges =>
        {
            Some(
                "Disabled because Detect bridges is off. Enable Detect bridges above to configure.",
            )
        }
        "process.overhang_threshold_deg"
        | "process.overhang_speed_mm_s"
        | "process.overhang_1_4_speed_mm_s"
        | "process.overhang_2_4_speed_mm_s"
        | "process.overhang_4_4_speed_mm_s"
            if !cfg.process.detect_overhangs =>
        {
            Some(
                "Disabled because Detect overhangs is off. Enable Detect overhangs above to configure.",
            )
        }
        "filament.disable_fan_first_layers" if cfg.filament.fan_max_percent == 0 => {
            Some("Unused when Fan max is 0% (part cooling fan is always off).")
        }
        "filament.slow_down_min_speed_mm_s" if cfg.filament.slow_down_layer_time_s <= 0.0 => Some(
            "Unused when Slowdown layer time is 0 s. Increase Slowdown layer time above to enable cooling slowdown.",
        ),
        "process.outer_wall_max_speed_step_mm_s" if !cfg.process.outer_wall_speed_smoothing => {
            Some(
                "Disabled because Smooth wall transitions is off. Enable Smooth wall transitions above to configure.",
            )
        }
        "process.support.style"
        | "process.support.on_build_plate_only"
        | "process.support.threshold_angle_deg"
        | "process.support.top_z_distance_mm"
        | "process.support.xy_distance_mm"
        | "process.support.base_pattern_spacing_mm"
        | "process.support.interface_layers"
        | "process.support.tree.max_branch_angle_deg"
        | "process.support.tree.tip_diameter_mm"
        | "process.support.tree.branch_diameter_mm"
        | "process.support.tree.max_trunk_diameter_mm"
        | "process.support.tree.branch_distance_mm"
        | "process.support.tree.branch_wall_loops"
        | "process.support.tree.trunk_base_flare_mm"
            if !cfg.process.support.enabled && !has_support_enforcer =>
        {
            Some(
                "Disabled because Supports are off (and no Support Enforcer modifier is on this plate). Enable Supports above to configure.",
            )
        }
        "process.support.base_pattern_spacing_mm"
            if cfg.process.support.style == SupportStyle::Tree =>
        {
            Some(
                "Unused under Tree (Organic) supports — configure Branch distance in the Tree Supports card below.",
            )
        }
        "process.ironing.flow_ratio"
        | "process.ironing.line_spacing_mm"
        | "process.ironing.inset_mm"
        | "process.ironing.speed_mm_s"
            if cfg.process.ironing.mode == IroningType::Off =>
        {
            Some(
                "Disabled because Ironing mode is Off. Select Topmost surface or All top surfaces above to configure.",
            )
        }
        "process.scarf_seam.length_mm"
        | "process.scarf_seam.steps"
        | "process.scarf_seam.start_height_ratio"
        | "process.scarf_seam.flow_ratio"
            if !cfg.process.scarf_seam.enabled =>
        {
            Some("Disabled because Scarf seams are off. Enable Scarf seams above to configure.")
        }
        "process.arc_tolerance_mm" if !cfg.process.arc_fitting => {
            Some("Disabled because G2/G3 arc fitting is off. Enable G2/G3 arcs above to configure.")
        }
        "non_planar.nozzle_clearance_deg" | "non_planar.nozzle_tip_clearance_mm"
            if cfg.machine.toolhead_clearance.is_some() =>
        {
            Some(
                "Overridden by active Printer's 2.5D Toolhead Clearance profile. Disable custom 2.5D clearance under Printer → Toolhead Clearance to use this fallback cone.",
            )
        }
        "non_planar.max_slope_deg"
        | "non_planar.nozzle_clearance_deg"
        | "non_planar.nozzle_tip_clearance_mm"
        | "non_planar.conformal_layers"
        | "non_planar.chord_length_mm"
        | "non_planar.speed_mm_s"
            if !cfg.non_planar.enabled =>
        {
            Some(
                "Disabled because Non-planar conformal top is off. Enable conformal top above to configure.",
            )
        }
        "machine.retraction_length_mm" if cfg.filament.retraction_length_mm.is_some() => Some(
            "Overridden by active Filament → Retraction override. Disable or edit the filament override above.",
        ),
        "machine.wipe_distance_mm" if cfg.filament.wipe_distance_mm.is_some() => Some(
            "Overridden by active Filament → Wipe override. Disable or edit the filament override above.",
        ),
        "machine.wipe_on_retract"
        | "machine.wipe_distance_mm"
        | "process.reduce_infill_retraction"
        | "process.reduce_infill_retraction_max_distance_mm"
            if cfg.machine.retraction_length_mm <= 0.0 =>
        {
            Some("Unused when Retract length is 0 mm.")
        }
        "machine.wipe_distance_mm" if !cfg.machine.wipe_on_retract => Some(
            "Disabled because Wipe on retract is off. Enable Wipe on retract above to configure.",
        ),
        "machine.z_hop_mm" if cfg.filament.z_hop_mm.is_some() => Some(
            "Overridden by active Filament → Z-hop override. Disable or edit the filament override above.",
        ),
        "machine.z_hop_type" if cfg.filament.z_hop_type.is_some() => Some(
            "Overridden by active Filament → Z-hop type override. Disable or edit the filament override above.",
        ),
        "machine.z_hop_type" if cfg.machine.z_hop_mm <= 0.0 => {
            Some("Unused when Z-hop is 0 mm. Increase Z-hop above to choose a lift profile.")
        }
        "process.reduce_infill_retraction_max_distance_mm"
            if !cfg.process.reduce_infill_retraction =>
        {
            Some(
                "Disabled because Reduce infill retractions is off. Enable Reduce infill retractions above to configure.",
            )
        }
        "process.avoid_crossing_perimeters_max_detour_mm"
            if !cfg.process.avoid_crossing_perimeters =>
        {
            Some(
                "Disabled because Avoid crossing walls is off. Enable Avoid crossing walls above to configure.",
            )
        }
        _ => None,
    }
}

fn diff_row(
    app: &mut LayerCraftApp,
    ui: &mut egui::Ui,
    p: &ThemePalette,
    label: &str,
    path: &str,
    control: impl FnOnce(&mut egui::Ui, &mut PrintConfig),
) {
    let is_plate_scope = app.settings_scope == SettingsScope::ActivePlate;
    let is_machine_path = path.starts_with("machine.");
    let has_support_enforcer = app
        .session
        .modifiers
        .iter()
        .any(|m| m.role == ModifierRole::SupportEnforcer);
    let hint = app.diff_hint_for(path).map(str::to_owned);
    if is_plate_scope {
        let disabled_reason = if is_machine_path {
            Some("Project-wide machine setting (switch to Project scope to edit)")
        } else {
            setting_disabled_reason(app.active_scope_config(), path, has_support_enforcer)
        };
        let mut working_cfg = app.active_scope_config().clone();
        let before_cfg = working_cfg.clone();
        let row_hint = if is_machine_path {
            None
        } else {
            hint.as_deref()
        };
        if setting_row_diff_scoped(ui, p, label, row_hint, true, disabled_reason, |ui| {
            control(ui, &mut working_cfg)
        }) {
            app.revert_setting(path);
        } else if !is_machine_path && working_cfg != before_cfg {
            app.apply_plate_config_diff(&before_cfg, &working_cfg);
        }
    } else {
        let disabled_reason =
            setting_disabled_reason(app.active_scope_config(), path, has_support_enforcer);
        let plate_shadow = app.plate_override_value_for(path);
        let before_cfg = plate_shadow.as_ref().map(|_| app.session.config.clone());
        match setting_row_diff_with_shadow(
            ui,
            p,
            label,
            hint.as_deref(),
            false,
            plate_shadow.as_deref(),
            disabled_reason,
            |ui| {
                control(ui, &mut app.session.config);
            },
        ) {
            DiffRowAction::Reset => app.revert_setting_to_preset(path),
            DiffRowAction::SwitchToPlate => app.set_settings_scope(SettingsScope::ActivePlate),
            DiffRowAction::None => {
                if let Some(plate_val) = plate_shadow
                    && before_cfg
                        .as_ref()
                        .is_some_and(|b| b != &app.session.config)
                {
                    app.status_message = format!(
                        "Updated project `{label}`, but plate `{}` overrides it ({plate_val}). Click `Plate` to edit this plate.",
                        app.session.active_plate_name()
                    );
                }
            }
        }
    }
}

fn sec_quality_layer_shells(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Layer height",
        "process.layer_height_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.layer_height_mm,
                0.04..=0.80,
                0.01,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "First layer height",
        "process.first_layer_height_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.first_layer_height_mm,
                0.05..=0.80,
                0.01,
                "mm",
            );
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Top min thick (0=off)",
        "process.top_shell_thickness_mm",
        |ui, cfg| {
            let mut top_thick = cfg.process.top_shell_thickness_mm.unwrap_or(0.0);
            if unit_drag(ui, &mut top_thick, 0.0..=10.0, 0.05, "mm").changed() {
                cfg.process.top_shell_thickness_mm = if top_thick <= 1e-4 {
                    None
                } else {
                    Some(top_thick)
                };
            }
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Bottom min thick (0=off)",
        "process.bottom_shell_thickness_mm",
        |ui, cfg| {
            let mut bot_thick = cfg.process.bottom_shell_thickness_mm.unwrap_or(0.0);
            if unit_drag(ui, &mut bot_thick, 0.0..=10.0, 0.05, "mm").changed() {
                cfg.process.bottom_shell_thickness_mm = if bot_thick <= 1e-4 {
                    None
                } else {
                    Some(bot_thick)
                };
            }
        },
    );
}

fn sec_quality_adaptive(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    let max_nozzle_h = (app.active_scope_config().machine.nozzle_diameter_mm * 1.25).max(0.04);
    diff_row(
        app,
        ui,
        p,
        "Enable adaptive",
        "process.adaptive_layer_height.enabled",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.adaptive_layer_height.enabled);
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Min height (0=auto)",
        "process.adaptive_layer_height.min_layer_height_mm",
        |ui, cfg| {
            let mut min_v = cfg
                .process
                .adaptive_layer_height
                .min_layer_height_mm
                .unwrap_or(0.0);
            if unit_drag(ui, &mut min_v, 0.0..=max_nozzle_h, 0.01, "mm").changed() {
                cfg.process.adaptive_layer_height.min_layer_height_mm = if min_v <= 1e-4 {
                    None
                } else {
                    Some(min_v.clamp(0.02, max_nozzle_h))
                };
            }
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Max height (0=auto)",
        "process.adaptive_layer_height.max_layer_height_mm",
        |ui, cfg| {
            let mut max_v = cfg
                .process
                .adaptive_layer_height
                .max_layer_height_mm
                .unwrap_or(0.0);
            if unit_drag(ui, &mut max_v, 0.0..=max_nozzle_h, 0.01, "mm").changed() {
                cfg.process.adaptive_layer_height.max_layer_height_mm = if max_v <= 1e-4 {
                    None
                } else {
                    Some(max_v.clamp(0.02, max_nozzle_h))
                };
            }
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Quality bias",
        "process.adaptive_layer_height.quality",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.adaptive_layer_height.quality,
                0.0..=1.0,
                0.02,
                "",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Smooth radius",
        "process.adaptive_layer_height.smooth_radius_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.adaptive_layer_height.smooth_radius_mm,
                0.0..=20.0,
                0.1,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Max step ratio",
        "process.adaptive_layer_height.max_step_ratio",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.adaptive_layer_height.max_step_ratio,
                1.05..=3.0,
                0.05,
                "×",
            );
        },
    );
}

fn sec_quality_accuracy(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Elephant foot comp",
        "process.elephant_foot_compensation_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.elephant_foot_compensation_mm,
                0.0..=2.0,
                0.02,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "XY contour comp",
        "process.xy_contour_compensation_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.xy_contour_compensation_mm,
                -2.0..=2.0,
                0.02,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "XY hole comp",
        "process.xy_hole_compensation_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.xy_hole_compensation_mm,
                -2.0..=2.0,
                0.02,
                "mm",
            );
        },
    );
}

fn sec_quality_walls_seam(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(app, ui, p, "Wall order", "process.wall_order", |ui, cfg| {
        egui::ComboBox::from_id_salt("wall_order")
            .selected_text(cfg.process.wall_order.label())
            .show_ui(ui, |ui| {
                for wo in WallOrder::ALL {
                    ui.selectable_value(&mut cfg.process.wall_order, wo, wo.label());
                }
            });
    });
    diff_row(
        app,
        ui,
        p,
        "Wall generator",
        "process.wall_generator",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("wall_gen")
                .selected_text(cfg.process.wall_generator.label())
                .show_ui(ui, |ui| {
                    for wg in WallGenerator::ALL {
                        ui.selectable_value(&mut cfg.process.wall_generator, wg, wg.label());
                    }
                });
        },
    );

    if app.active_scope_config().process.wall_generator == WallGenerator::Arachne {
        diff_row(
            app,
            ui,
            p,
            "Min bead width",
            "process.arachne.min_bead_width_ratio",
            |ui, cfg| {
                let mut min_pct = cfg.process.arachne.min_bead_width_ratio * 100.0;
                if unit_drag(ui, &mut min_pct, 20.0..=100.0, 1.0, "%").changed() {
                    cfg.process.arachne.min_bead_width_ratio = (min_pct / 100.0).clamp(0.20, 1.00);
                }
            },
        );

        diff_row(
            app,
            ui,
            p,
            "Max bead width",
            "process.arachne.max_bead_width_ratio",
            |ui, cfg| {
                let mut max_pct = cfg.process.arachne.max_bead_width_ratio * 100.0;
                if unit_drag(ui, &mut max_pct, 100.0..=300.0, 1.0, "%").changed() {
                    cfg.process.arachne.max_bead_width_ratio = (max_pct / 100.0).clamp(1.00, 3.00);
                }
            },
        );

        diff_row(
            app,
            ui,
            p,
            "Min feature size",
            "process.arachne.min_feature_size_ratio",
            |ui, cfg| {
                let mut feat_pct = cfg.process.arachne.min_feature_size_ratio * 100.0;
                if unit_drag(ui, &mut feat_pct, 5.0..=100.0, 1.0, "%").changed() {
                    cfg.process.arachne.min_feature_size_ratio =
                        (feat_pct / 100.0).clamp(0.05, 1.00);
                }
            },
        );

        diff_row(
            app,
            ui,
            p,
            "Wall dist count",
            "process.arachne.wall_distribution_count",
            |ui, cfg| {
                unit_drag(
                    ui,
                    &mut cfg.process.arachne.wall_distribution_count,
                    1..=8,
                    0.25,
                    "",
                );
            },
        );
    }

    diff_row(
        app,
        ui,
        p,
        "Seam position",
        "process.seam_position",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("seam_pos")
                .selected_text(cfg.process.seam_position.label())
                .show_ui(ui, |ui| {
                    for pos in SeamPosition::ALL {
                        ui.selectable_value(&mut cfg.process.seam_position, pos, pos.label());
                    }
                });
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Outer wall width",
        "process.outer_wall_width_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.outer_wall_width_mm,
                0.10..=1.20,
                0.01,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Inner wall width",
        "process.inner_wall_width_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.inner_wall_width_mm,
                0.10..=1.20,
                0.01,
                "mm",
            );
        },
    );
}

fn draw_overrides_editor(
    ui: &mut egui::Ui,
    p: &ThemePalette,
    ov: &mut ModifierOverrides,
    id_prefix: &str,
    changed: &mut bool,
) {
    let mut has_dens = ov.sparse_infill_density.is_some();
    setting_row(ui, p, "Override infill %", |ui| {
        if let Some(d) = &mut ov.sparse_infill_density {
            let mut pct = *d * 100.0;
            if unit_drag(ui, &mut pct, 0.0..=100.0, 1.0, "%").changed() {
                *d = (pct / 100.0).clamp(0.0, 1.0);
                *changed = true;
            }
        }
        if toggle_switch(ui, p, &mut has_dens).changed() {
            ov.sparse_infill_density = if has_dens { Some(0.50) } else { None };
            *changed = true;
        }
    });

    let mut has_pat = ov.sparse_infill_pattern.is_some();
    setting_row(ui, p, "Override pattern", |ui| {
        if let Some(pat) = &mut ov.sparse_infill_pattern {
            egui::ComboBox::from_id_salt((id_prefix, "pat_combo"))
                .width(100.0)
                .selected_text(pat.label())
                .show_ui(ui, |ui| {
                    for candidate in InfillPattern::ALL {
                        *changed |= ui
                            .selectable_value(pat, candidate, candidate.label())
                            .changed();
                    }
                });
        }
        if toggle_switch(ui, p, &mut has_pat).changed() {
            ov.sparse_infill_pattern = if has_pat {
                Some(InfillPattern::Gyroid)
            } else {
                None
            };
            *changed = true;
        }
    });

    let mut has_walls = ov.wall_loops.is_some();
    setting_row(ui, p, "Override walls", |ui| {
        if let Some(w) = &mut ov.wall_loops {
            *changed |= unit_drag(ui, w, 0..=20, 0.25, "").changed();
        }
        if toggle_switch(ui, p, &mut has_walls).changed() {
            ov.wall_loops = if has_walls { Some(4) } else { None };
            *changed = true;
        }
    });

    let mut has_top = ov.top_shell_layers.is_some();
    setting_row(ui, p, "Override top shells", |ui| {
        if let Some(t) = &mut ov.top_shell_layers {
            *changed |= unit_drag(ui, t, 0..=20, 0.25, "").changed();
        }
        if toggle_switch(ui, p, &mut has_top).changed() {
            ov.top_shell_layers = if has_top { Some(5) } else { None };
            *changed = true;
        }
    });

    let mut has_bot = ov.bottom_shell_layers.is_some();
    setting_row(ui, p, "Override bottom shells", |ui| {
        if let Some(b) = &mut ov.bottom_shell_layers {
            *changed |= unit_drag(ui, b, 0..=20, 0.25, "").changed();
        }
        if toggle_switch(ui, p, &mut has_bot).changed() {
            ov.bottom_shell_layers = if has_bot { Some(4) } else { None };
            *changed = true;
        }
    });

    let mut has_iron = ov.ironing_mode.is_some();
    setting_row(ui, p, "Override ironing", |ui| {
        if let Some(im) = &mut ov.ironing_mode {
            egui::ComboBox::from_id_salt((id_prefix, "iron_combo"))
                .width(110.0)
                .selected_text(im.label())
                .show_ui(ui, |ui| {
                    for mode in IroningType::ALL {
                        *changed |= ui.selectable_value(im, mode, mode.label()).changed();
                    }
                });
        }
        if toggle_switch(ui, p, &mut has_iron).changed() {
            ov.ironing_mode = if has_iron {
                Some(IroningType::TopmostSurface)
            } else {
                None
            };
            *changed = true;
        }
    });
}

fn sec_strength_walls_solid(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(app, ui, p, "Wall loops", "process.wall_loops", |ui, cfg| {
        unit_drag(ui, &mut cfg.process.wall_loops, 0..=12, 0.25, "");
    });
    diff_row(
        app,
        ui,
        p,
        "Top shell layers",
        "process.top_shell_layers",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.top_shell_layers, 0..=20, 0.25, "");
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Bottom shell layers",
        "process.bottom_shell_layers",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.bottom_shell_layers, 0..=20, 0.25, "");
        },
    );
    diff_row(
        app,
        ui,
        p,
        "One wall on top",
        "process.only_one_wall_top",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.only_one_wall_top);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Gap fill (Classic)",
        "process.gap_fill_enabled",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.gap_fill_enabled);
        },
    );
    if app.active_scope_config().process.gap_fill_enabled {
        diff_row(
            app,
            ui,
            p,
            "Gap fill speed (0=auto)",
            "process.gap_fill_speed_mm_s",
            |ui, cfg| {
                let mut gf_speed = cfg.process.gap_fill_speed_mm_s.unwrap_or(0.0);
                if unit_drag(ui, &mut gf_speed, 0.0..=300.0, 2.0, "mm/s").changed() {
                    cfg.process.gap_fill_speed_mm_s = if gf_speed <= 0.0 {
                        None
                    } else {
                        Some(gf_speed.max(5.0))
                    };
                }
            },
        );
        diff_row(
            app,
            ui,
            p,
            "Min gap width",
            "process.gap_fill_min_width_mm",
            |ui, cfg| {
                unit_drag(
                    ui,
                    &mut cfg.process.gap_fill_min_width_mm,
                    0.05..=0.80,
                    0.01,
                    "mm",
                );
            },
        );
    }
    diff_row(
        app,
        ui,
        p,
        "Monotonic top/bottom",
        "process.monotonic_solid_infill",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.monotonic_solid_infill);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Top surface pattern",
        "process.top_surface_pattern",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("top_surface_pat")
                .selected_text(cfg.process.top_surface_pattern.label())
                .show_ui(ui, |ui| {
                    for pat in SurfacePattern::ALL {
                        if ui
                            .selectable_value(
                                &mut cfg.process.top_surface_pattern,
                                pat,
                                pat.label(),
                            )
                            .changed()
                        {
                            cfg.process.monotonic_solid_infill = cfg.process.top_surface_pattern
                                == SurfacePattern::Monotonic
                                || cfg.process.bottom_surface_pattern == SurfacePattern::Monotonic;
                        }
                    }
                });
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Bottom surface pattern",
        "process.bottom_surface_pattern",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("bot_surface_pat")
                .selected_text(cfg.process.bottom_surface_pattern.label())
                .show_ui(ui, |ui| {
                    for pat in SurfacePattern::ALL {
                        if ui
                            .selectable_value(
                                &mut cfg.process.bottom_surface_pattern,
                                pat,
                                pat.label(),
                            )
                            .changed()
                        {
                            cfg.process.monotonic_solid_infill = cfg.process.top_surface_pattern
                                == SurfacePattern::Monotonic
                                || cfg.process.bottom_surface_pattern == SurfacePattern::Monotonic;
                        }
                    }
                });
        },
    );
}

fn sec_strength_sparse_infill(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Infill density",
        "process.sparse_infill_density",
        |ui, cfg| {
            let mut pct = cfg.process.sparse_infill_density * 100.0;
            if unit_drag(ui, &mut pct, 0.0..=100.0, 1.0, "%").changed() {
                cfg.process.sparse_infill_density = (pct / 100.0).clamp(0.0, 1.0);
            }
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Infill pattern",
        "process.sparse_infill_pattern",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("infill_pat")
                .selected_text(cfg.process.sparse_infill_pattern.label())
                .show_ui(ui, |ui| {
                    for pat in InfillPattern::ALL {
                        ui.selectable_value(
                            &mut cfg.process.sparse_infill_pattern,
                            pat,
                            pat.label(),
                        );
                    }
                });
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Infill–wall overlap",
        "process.infill_wall_overlap_ratio",
        |ui, cfg| {
            let mut overlap_pct = cfg.process.infill_wall_overlap_ratio * 100.0;
            if unit_drag(ui, &mut overlap_pct, 0.0..=50.0, 1.0, "%").changed() {
                cfg.process.infill_wall_overlap_ratio = (overlap_pct / 100.0).clamp(0.0, 0.5);
            }
        },
    );
}

fn sec_strength_bed_adhesion(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    let eff_brim = app.active_scope_config().process.effective_brim_type();

    diff_row(app, ui, p, "Brim type", "process.brim_type", |ui, cfg| {
        egui::ComboBox::from_id_salt("adhesion_brim_type")
            .selected_text(eff_brim.label())
            .show_ui(ui, |ui| {
                for bt in BrimType::ALL {
                    if ui
                        .selectable_value(&mut cfg.process.brim_type, bt, bt.label())
                        .clicked()
                    {
                        match bt {
                            BrimType::NoBrim => {
                                cfg.process.brim_width_mm = 0.0;
                            }
                            BrimType::OuterOnly | BrimType::InnerOnly | BrimType::OuterAndInner => {
                                if cfg.process.brim_width_mm <= 0.0 {
                                    cfg.process.brim_width_mm = 5.0;
                                }
                            }
                            BrimType::MouseEars => {}
                        }
                    }
                }
            });
    });

    match app.active_scope_config().process.effective_brim_type() {
        BrimType::NoBrim => {}
        BrimType::OuterOnly | BrimType::InnerOnly | BrimType::OuterAndInner => {
            diff_row(
                app,
                ui,
                p,
                "Brim width",
                "process.brim_width_mm",
                |ui, cfg| {
                    unit_drag(ui, &mut cfg.process.brim_width_mm, 0.0..=50.0, 0.2, "mm");
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Brim-object gap",
                "process.brim_object_gap_mm",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.process.brim_object_gap_mm,
                        0.0..=5.0,
                        0.02,
                        "mm",
                    );
                },
            );
        }
        BrimType::MouseEars => {
            diff_row(
                app,
                ui,
                p,
                "Ear diameter",
                "process.brim_ear_diameter_mm",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.process.brim_ear_diameter_mm,
                        2.0..=50.0,
                        0.5,
                        "mm",
                    );
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Max corner angle",
                "process.brim_ear_max_angle_deg",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.process.brim_ear_max_angle_deg,
                        10.0..=175.0,
                        1.0,
                        "°",
                    );
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Brim-object gap",
                "process.brim_object_gap_mm",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.process.brim_object_gap_mm,
                        0.0..=5.0,
                        0.02,
                        "mm",
                    );
                },
            );
        }
    }

    if app.active_scope_config().process.raft_layers > 0
        && app.active_scope_config().process.effective_brim_type() != BrimType::NoBrim
    {
        ui.label(
            RichText::new("Brim is bypassed while Raft is active.")
                .size(10.5)
                .color(p.text_muted),
        );
    }

    diff_row(
        app,
        ui,
        p,
        "Draft shield",
        "process.draft_shield",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("adhesion_draft_shield")
                .selected_text(cfg.process.draft_shield.label())
                .show_ui(ui, |ui| {
                    for ds in DraftShieldMode::ALL {
                        if ui
                            .selectable_value(&mut cfg.process.draft_shield, ds, ds.label())
                            .clicked()
                        {
                            match ds {
                                DraftShieldMode::Disabled => {}
                                DraftShieldMode::Limited => {
                                    if cfg.process.skirt_height_layers <= 1 {
                                        cfg.process.skirt_height_layers = 10;
                                    }
                                    if cfg.process.skirt_loops == 0 {
                                        cfg.process.skirt_loops = 1;
                                    }
                                }
                                DraftShieldMode::Enabled => {
                                    if cfg.process.skirt_loops == 0 {
                                        cfg.process.skirt_loops = 1;
                                    }
                                }
                            }
                        }
                    }
                });
        },
    );

    diff_row(
        app,
        ui,
        p,
        "Skirt loops",
        "process.skirt_loops",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.skirt_loops, 0..=20, 0.25, "");
        },
    );
    if app.active_scope_config().process.effective_skirt_loops() > 0 {
        diff_row(
            app,
            ui,
            p,
            "Skirt distance",
            "process.skirt_distance_mm",
            |ui, cfg| {
                unit_drag(
                    ui,
                    &mut cfg.process.skirt_distance_mm,
                    0.0..=50.0,
                    0.2,
                    "mm",
                );
            },
        );
        diff_row(
            app,
            ui,
            p,
            "Skirt height",
            "process.skirt_height_layers",
            |ui, cfg| {
                unit_drag(ui, &mut cfg.process.skirt_height_layers, 1..=500, 0.25, "L");
            },
        );
    }

    diff_row(
        app,
        ui,
        p,
        "Raft layers",
        "process.raft_layers",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.raft_layers, 0..=10, 0.25, "");
        },
    );
    if app.active_scope_config().process.raft_layers > 0 {
        diff_row(
            app,
            ui,
            p,
            "Raft expansion",
            "process.raft_expansion_mm",
            |ui, cfg| {
                unit_drag(
                    ui,
                    &mut cfg.process.raft_expansion_mm,
                    0.0..=30.0,
                    0.2,
                    "mm",
                );
            },
        );
        diff_row(
            app,
            ui,
            p,
            "Raft Z gap",
            "process.raft_contact_z_distance_mm",
            |ui, cfg| {
                unit_drag(
                    ui,
                    &mut cfg.process.raft_contact_z_distance_mm,
                    0.0..=1.0,
                    0.02,
                    "mm",
                );
            },
        );
        diff_row(
            app,
            ui,
            p,
            "Raft density",
            "process.raft_first_layer_density",
            |ui, cfg| {
                let mut density_pct = cfg.process.raft_first_layer_density * 100.0;
                if unit_drag(ui, &mut density_pct, 20.0..=100.0, 1.0, "%").changed() {
                    cfg.process.raft_first_layer_density = (density_pct / 100.0).clamp(0.20, 1.0);
                }
            },
        );
    }
}

fn sec_speed_print(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Outer wall",
        "process.outer_wall_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.outer_wall_speed_mm_s,
                5.0..=500.0,
                2.0,
                "mm/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Inner wall",
        "process.inner_wall_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.inner_wall_speed_mm_s,
                5.0..=500.0,
                2.0,
                "mm/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Sparse infill",
        "process.infill_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.infill_speed_mm_s,
                5.0..=600.0,
                2.0,
                "mm/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "First layer",
        "process.first_layer_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.first_layer_speed_mm_s,
                5.0..=200.0,
                1.0,
                "mm/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Small perimeter radius (0=off)",
        "process.small_perimeter_threshold_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.small_perimeter_threshold_mm,
                0.0..=50.0,
                0.5,
                "mm",
            );
        },
    );
    if app
        .active_scope_config()
        .process
        .small_perimeter_threshold_mm
        > 0.0
    {
        diff_row(
            app,
            ui,
            p,
            "Small perimeter speed",
            "process.small_perimeter_speed_mm_s",
            |ui, cfg| {
                let mut sp_speed = cfg.process.small_perimeter_speed_mm_s.unwrap_or(0.0);
                if unit_drag(ui, &mut sp_speed, 0.0..=200.0, 1.0, "mm/s").changed() {
                    cfg.process.small_perimeter_speed_mm_s = if sp_speed <= 0.0 {
                        None
                    } else {
                        Some(sp_speed.max(5.0))
                    };
                }
            },
        );
    }
}

fn sec_speed_bridges_overhangs(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Detect bridges",
        "process.detect_bridges",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.detect_bridges);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Bridge speed",
        "process.bridge_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.bridge_speed_mm_s,
                5.0..=150.0,
                1.0,
                "mm/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Bridge flow ratio",
        "process.bridge_flow_ratio",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.bridge_flow_ratio, 0.5..=1.5, 0.02, "×");
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Bridge fan",
        "filament.bridge_fan_percent",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.filament.bridge_fan_percent, 0..=100, 1.0, "%");
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Detect overhangs",
        "process.detect_overhangs",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.detect_overhangs);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Overhang angle",
        "process.overhang_threshold_deg",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.overhang_threshold_deg,
                10.0..=85.0,
                1.0,
                "°",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Overhang speed",
        "process.overhang_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.overhang_speed_mm_s,
                5.0..=150.0,
                1.0,
                "mm/s",
            );
        },
    );
    for (label, path, slot_fn) in [
        (
            "Overhang 10–25% (0=off)",
            "process.overhang_1_4_speed_mm_s",
            (|c: &mut PrintConfig| &mut c.process.overhang_1_4_speed_mm_s)
                as fn(&mut PrintConfig) -> &mut Option<f64>,
        ),
        (
            "Overhang 25–50% (0=off)",
            "process.overhang_2_4_speed_mm_s",
            |c: &mut PrintConfig| &mut c.process.overhang_2_4_speed_mm_s,
        ),
        (
            "Overhang 75–100% (0=off)",
            "process.overhang_4_4_speed_mm_s",
            |c: &mut PrintConfig| &mut c.process.overhang_4_4_speed_mm_s,
        ),
    ] {
        diff_row(app, ui, p, label, path, |ui, cfg| {
            let slot = slot_fn(cfg);
            let mut spd = slot.unwrap_or(0.0);
            if unit_drag(ui, &mut spd, 0.0..=300.0, 2.0, "mm/s").changed() {
                *slot = if spd <= 0.0 { None } else { Some(spd.max(5.0)) };
            }
        });
    }
}

fn sec_speed_cooling_flow(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Max volumetric flow",
        "filament.max_volumetric_speed_mm3_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.filament.max_volumetric_speed_mm3_s,
                0.5..=60.0,
                0.2,
                "mm³/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Fan min",
        "filament.fan_min_percent",
        |ui, cfg| {
            if unit_drag(ui, &mut cfg.filament.fan_min_percent, 0..=100, 1.0, "%").changed()
                && cfg.filament.fan_min_percent > cfg.filament.fan_max_percent
            {
                cfg.filament.fan_max_percent = cfg.filament.fan_min_percent;
            }
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Fan max",
        "filament.fan_max_percent",
        |ui, cfg| {
            if unit_drag(ui, &mut cfg.filament.fan_max_percent, 0..=100, 1.0, "%").changed()
                && cfg.filament.fan_max_percent < cfg.filament.fan_min_percent
            {
                cfg.filament.fan_min_percent = cfg.filament.fan_max_percent;
            }
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Disable fan first layers",
        "filament.disable_fan_first_layers",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.filament.disable_fan_first_layers,
                0..=20,
                0.25,
                "",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Slowdown layer time",
        "filament.slow_down_layer_time_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.filament.slow_down_layer_time_s,
                0.0..=60.0,
                0.2,
                "s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Min slowdown speed",
        "filament.slow_down_min_speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.filament.slow_down_min_speed_mm_s,
                1.0..=100.0,
                0.5,
                "mm/s",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Smooth wall transitions",
        "process.outer_wall_speed_smoothing",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.outer_wall_speed_smoothing);
        },
    );
    if app.active_scope_config().process.outer_wall_speed_smoothing {
        diff_row(
            app,
            ui,
            p,
            "Max wall speed step",
            "process.outer_wall_max_speed_step_mm_s",
            |ui, cfg| {
                unit_drag(
                    ui,
                    &mut cfg.process.outer_wall_max_speed_step_mm_s,
                    1.0..=100.0,
                    1.0,
                    "mm/s",
                );
            },
        );
    }
}

fn sec_speed_acceleration(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    for (label, path, slot_fn) in [
        (
            "Default",
            "process.default_acceleration_mm_s2",
            (|c: &mut PrintConfig| &mut c.process.default_acceleration_mm_s2)
                as fn(&mut PrintConfig) -> &mut Option<f64>,
        ),
        (
            "Outer wall",
            "process.outer_wall_acceleration_mm_s2",
            |c: &mut PrintConfig| &mut c.process.outer_wall_acceleration_mm_s2,
        ),
        (
            "First layer",
            "process.first_layer_acceleration_mm_s2",
            |c: &mut PrintConfig| &mut c.process.first_layer_acceleration_mm_s2,
        ),
        (
            "Travel",
            "process.travel_acceleration_mm_s2",
            |c: &mut PrintConfig| &mut c.process.travel_acceleration_mm_s2,
        ),
    ] {
        diff_row(app, ui, p, label, path, |ui, cfg| {
            let opt_val = slot_fn(cfg);
            let mut v = opt_val.unwrap_or(0.0);
            if unit_drag(ui, &mut v, 0.0..=50_000.0, 50.0, "mm/s²").changed() {
                *opt_val = if v <= 0.0 { None } else { Some(v.max(10.0)) };
            }
        });
    }
}

fn sec_support_auto(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Enable supports",
        "process.support.enabled",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.support.enabled);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Support style",
        "process.support.style",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("support_style")
                .selected_text(cfg.process.support.style.label())
                .show_ui(ui, |ui| {
                    for st in SupportStyle::ALL {
                        ui.selectable_value(&mut cfg.process.support.style, st, st.label());
                    }
                });
        },
    );
    diff_row(
        app,
        ui,
        p,
        "On build plate only",
        "process.support.on_build_plate_only",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.support.on_build_plate_only);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Threshold angle",
        "process.support.threshold_angle_deg",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.threshold_angle_deg,
                10.0..=85.0,
                1.0,
                "°",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Top Z gap",
        "process.support.top_z_distance_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.top_z_distance_mm,
                0.0..=2.0,
                0.05,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "XY clearance",
        "process.support.xy_distance_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.xy_distance_mm,
                0.0..=5.0,
                0.05,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Pattern spacing",
        "process.support.base_pattern_spacing_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.base_pattern_spacing_mm,
                0.5..=20.0,
                0.1,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Interface layers",
        "process.support.interface_layers",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.interface_layers,
                0..=8,
                0.25,
                "",
            );
        },
    );
}

fn sec_support_tree(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Max branch angle",
        "process.support.tree.max_branch_angle_deg",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.tree.max_branch_angle_deg,
                10.0..=70.0,
                1.0,
                "°",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Tip diameter",
        "process.support.tree.tip_diameter_mm",
        |ui, cfg| {
            let max_d = cfg.process.support.tree.max_trunk_diameter_mm.min(10.0);
            unit_drag(
                ui,
                &mut cfg.process.support.tree.tip_diameter_mm,
                0.4..=max_d,
                0.1,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Branch diameter",
        "process.support.tree.branch_diameter_mm",
        |ui, cfg| {
            let max_d = cfg.process.support.tree.max_trunk_diameter_mm.min(20.0);
            unit_drag(
                ui,
                &mut cfg.process.support.tree.branch_diameter_mm,
                0.6..=max_d,
                0.1,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Max trunk diameter",
        "process.support.tree.max_trunk_diameter_mm",
        |ui, cfg| {
            let tr = &mut cfg.process.support.tree;
            if unit_drag(ui, &mut tr.max_trunk_diameter_mm, 1.0..=50.0, 0.2, "mm").changed() {
                tr.tip_diameter_mm = tr.tip_diameter_mm.min(tr.max_trunk_diameter_mm);
                tr.branch_diameter_mm = tr.branch_diameter_mm.min(tr.max_trunk_diameter_mm);
            }
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Branch distance",
        "process.support.tree.branch_distance_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.tree.branch_distance_mm,
                0.8..=25.0,
                0.2,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Branch wall loops",
        "process.support.tree.branch_wall_loops",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.tree.branch_wall_loops,
                1..=6,
                0.25,
                "",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Trunk base flare",
        "process.support.tree.trunk_base_flare_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.support.tree.trunk_base_flare_mm,
                0.0..=10.0,
                0.1,
                "mm",
            );
        },
    );
}

fn sec_finish_ironing(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Ironing mode",
        "process.ironing.mode",
        |ui, cfg| {
            egui::ComboBox::from_id_salt("ironing_mode")
                .selected_text(cfg.process.ironing.mode.label())
                .show_ui(ui, |ui| {
                    for mode in IroningType::ALL {
                        ui.selectable_value(&mut cfg.process.ironing.mode, mode, mode.label());
                    }
                });
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Ironing flow",
        "process.ironing.flow_ratio",
        |ui, cfg| {
            let mut iron_flow_pct = cfg.process.ironing.flow_ratio * 100.0;
            if unit_drag(ui, &mut iron_flow_pct, 1.0..=50.0, 0.5, "%").changed() {
                cfg.process.ironing.flow_ratio = (iron_flow_pct / 100.0).clamp(0.01, 0.5);
            }
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Line spacing",
        "process.ironing.line_spacing_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.ironing.line_spacing_mm,
                0.04..=1.0,
                0.01,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Perimeter inset",
        "process.ironing.inset_mm",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.ironing.inset_mm, 0.0..=5.0, 0.02, "mm");
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Ironing speed",
        "process.ironing.speed_mm_s",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.ironing.speed_mm_s,
                5.0..=200.0,
                1.0,
                "mm/s",
            );
        },
    );
}

fn sec_finish_scarf(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Enable scarf seams",
        "process.scarf_seam.enabled",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.scarf_seam.enabled);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Scarf length",
        "process.scarf_seam.length_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.scarf_seam.length_mm,
                1.0..=200.0,
                0.5,
                "mm",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Scarf steps",
        "process.scarf_seam.steps",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.process.scarf_seam.steps, 2..=64, 0.5, "");
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Start height",
        "process.scarf_seam.start_height_ratio",
        |ui, cfg| {
            let mut start_pct = cfg.process.scarf_seam.start_height_ratio * 100.0;
            if unit_drag(ui, &mut start_pct, 2.0..=50.0, 1.0, "%").changed() {
                cfg.process.scarf_seam.start_height_ratio = (start_pct / 100.0).clamp(0.02, 0.50);
            }
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Scarf flow",
        "process.scarf_seam.flow_ratio",
        |ui, cfg| {
            let mut flow_pct = cfg.process.scarf_seam.flow_ratio * 100.0;
            if unit_drag(ui, &mut flow_pct, 50.0..=150.0, 1.0, "%").changed() {
                cfg.process.scarf_seam.flow_ratio = (flow_pct / 100.0).clamp(0.5, 1.5);
            }
        },
    );
}

fn sec_finish_arc(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    diff_row(
        app,
        ui,
        p,
        "Enable G2/G3 arcs",
        "process.arc_fitting",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.process.arc_fitting);
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Arc tolerance",
        "process.arc_tolerance_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.process.arc_tolerance_mm,
                0.002..=0.5,
                0.005,
                "mm",
            );
        },
    );
}

fn sec_finish_non_planar(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    let active_tc = app.active_scope_config().machine.toolhead_clearance.clone();

    diff_row(
        app,
        ui,
        p,
        "Enable conformal top",
        "non_planar.enabled",
        |ui, cfg| {
            toggle_switch(ui, p, &mut cfg.non_planar.enabled).on_hover_text(
                "Print smooth curved top surfaces as continuous 3D sloped passes instead of planar staircase layers.",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Max slope",
        "non_planar.max_slope_deg",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.non_planar.max_slope_deg, 1.0..=60.0, 0.5, "°").on_hover_text(
                "Steepest surface angle (from horizontal) printed non-planar; clamped to toolhead cone angle - 0.25°.",
            );
        },
    );

    if let Some(tc) = &active_tc {
        let min_zone_z = tc
            .zones
            .iter()
            .map(|z| z.z_min_mm)
            .filter(|z| z.is_finite())
            .reduce(f64::min);
        let (low_label, low_mm) = match min_zone_z {
            Some(z) => ("lowest zone", z),
            None => ("tip", tc.tip_clearance_mm),
        };
        egui::Frame::NONE
            .fill(p.bg_card)
            .stroke(Stroke::new(1.0, p.border_subtle))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.label(
                    RichText::new(format!(
                        "Using Printer 2.5D toolhead clearance ({:.0}° cone, {:.1} mm {low_label}, {:.1} mm gantry). Edit in Printer → Toolhead Clearance.",
                        tc.cone_deg, low_mm, tc.gantry_z_mm
                    ))
                    .size(11.0)
                    .color(p.text_muted),
                );
            });
    }

    diff_row(
        app,
        ui,
        p,
        "Nozzle clearance",
        "non_planar.nozzle_clearance_deg",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.non_planar.nozzle_clearance_deg,
                1.0..=85.0,
                0.5,
                "°",
            )
            .on_hover_text(
                "Fallback nozzle cone angle (from horizontal) used to avoid collisions with nearby peaks when the Printer profile has no 2.5D toolhead envelope.",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Tip clearance",
        "non_planar.nozzle_tip_clearance_mm",
        |ui, cfg| {
            unit_drag(
                ui,
                &mut cfg.non_planar.nozzle_tip_clearance_mm,
                0.1..=50.0,
                0.1,
                "mm",
            )
            .on_hover_text(
                "Height of the fallback primary tip cone above the orifice before transitioning to the shallower shroud slope. Larger values allow taller Z-bands (fewer linked stripes) on gentle slopes.",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Conformal layers",
        "non_planar.conformal_layers",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.non_planar.conformal_layers, 1..=20, 0.25, "").on_hover_text(
                "Number of stacked 3D conformal top passes (alternating -45°/+45°); also sets how deep planar bulk is trimmed underneath.",
            );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Chord length",
        "non_planar.chord_length_mm",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.non_planar.chord_length_mm, 0.05..=10.0, 0.05, "mm")
                .on_hover_text(
                    "Maximum XY spacing between 3D Z-samples along conformal paths (smaller = smoother curves, more G-code segments).",
                );
        },
    );
    diff_row(
        app,
        ui,
        p,
        "Conformal speed",
        "non_planar.speed_mm_s",
        |ui, cfg| {
            unit_drag(ui, &mut cfg.non_planar.speed_mm_s, 5.0..=200.0, 1.0, "mm/s")
                .on_hover_text(
                    "Maximum speed for non-planar 3D top passes (clamped to Top surface speed). Lower foundation passes run at 80% for clean bridging over planar steps.",
                );
        },
    );
}

fn filament_opt_drag_row(
    app: &mut LayerCraftApp,
    ui: &mut egui::Ui,
    p: &ThemePalette,
    label: &str,
    path: &str,
    get_mut: fn(&mut PrintConfig) -> (&mut Option<f64>, &mut f64),
    (min_v, max_v, step): (f64, f64, f64),
) {
    diff_row(app, ui, p, label, path, |ui, cfg| {
        let (fil_opt, machine_val) = get_mut(cfg);
        let mut enabled = fil_opt.is_some();
        if let Some(val) = fil_opt
            && unit_drag(ui, val, min_v..=max_v, step, "mm").changed()
        {
            *machine_val = *val;
        }
        if toggle_switch(ui, p, &mut enabled).changed() {
            *fil_opt = if enabled { Some(*machine_val) } else { None };
        }
    });
}

fn draw_machine_tab(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    let mut bed_changed = false;
    let is_plate_scope = app.settings_scope == SettingsScope::ActivePlate;
    if is_plate_scope {
        egui::Frame::NONE
            .fill(p.bg_card)
            .stroke(Stroke::new(1.0, p.border_subtle))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.label(
                    RichText::new(
                        "Printer hardware & machine retraction are project-wide. Filament & Travel process settings below override the active plate.",
                    )
                    .size(11.0)
                    .color(p.text_muted),
                );
            });
        ui.add_space(6.0);
    }

    inspector_section(
        ui,
        p,
        "sec_printer_hw",
        "Printer Hardware",
        None,
        true,
        |ui| {
            diff_row(
                app,
                ui,
                p,
                "Firmware flavor",
                "machine.flavor",
                |ui, cfg| {
                    egui::ComboBox::from_id_salt("flavor_sel")
                        .selected_text(cfg.machine.flavor.label())
                        .show_ui(ui, |ui| {
                            for fl in GcodeFlavor::ALL {
                                ui.selectable_value(&mut cfg.machine.flavor, fl, fl.label());
                            }
                        });
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Nozzle diameter",
                "machine.nozzle_diameter_mm",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.machine.nozzle_diameter_mm,
                        0.15..=1.20,
                        0.05,
                        "mm",
                    );
                },
            );
            diff_row(
                app,
                ui,
                p,
                "High-flow nozzle",
                "machine.nozzle_high_flow",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.machine.nozzle_high_flow);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Bed width (X)",
                "machine.bed_width_mm",
                |ui, cfg| {
                    bed_changed |=
                        unit_drag(ui, &mut cfg.machine.bed_width_mm, 50.0..=600.0, 1.0, "mm")
                            .changed();
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Bed depth (Y)",
                "machine.bed_depth_mm",
                |ui, cfg| {
                    bed_changed |=
                        unit_drag(ui, &mut cfg.machine.bed_depth_mm, 50.0..=600.0, 1.0, "mm")
                            .changed();
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Bed height (Z)",
                "machine.bed_height_mm",
                |ui, cfg| {
                    unit_drag(ui, &mut cfg.machine.bed_height_mm, 50.0..=600.0, 1.0, "mm");
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Relative extrusion",
                "machine.relative_extrusion",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.machine.relative_extrusion);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Emit M73 progress",
                "machine.emit_progress_m73",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.machine.emit_progress_m73);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Binary G-code (.bgcode)",
                "machine.binary_gcode",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.machine.binary_gcode);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Label objects (Cancel-Object)",
                "machine.label_objects",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.machine.label_objects);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Embed G-code thumbnails",
                "machine.thumbnails",
                |ui, cfg| {
                    let mut thumb_enabled = !cfg.machine.thumbnails.is_empty();
                    if toggle_switch(ui, p, &mut thumb_enabled).changed() {
                        if thumb_enabled {
                            if cfg.machine.flavor == GcodeFlavor::MarlinBuddy {
                                cfg.machine.thumbnails = vec![
                                    ThumbnailSize::qoi(16, 16),
                                    ThumbnailSize::qoi(313, 173),
                                    ThumbnailSize::qoi(440, 240),
                                    ThumbnailSize::png(160, 120),
                                ];
                            } else {
                                cfg.machine.thumbnails = vec![ThumbnailSize::png(160, 120)];
                            }
                        } else {
                            cfg.machine.thumbnails.clear();
                        }
                    }
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Startup overhead",
                "machine.startup_overhead_s",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.machine.startup_overhead_s,
                        0.0..=3600.0,
                        5.0,
                        "s",
                    )
                    .on_hover_text(
                        "Fixed startup & teardown overhead (heating, homing, soak, mesh bed leveling, purge) added to estimated total time and pre-print M73.",
                    );
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Time estimate scale",
                "machine.time_estimate_scale",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.machine.time_estimate_scale,
                        0.25..=4.0,
                        0.01,
                        "×",
                    )
                    .on_hover_text(
                        "Calibration multiplier applied to motion/extrusion time (1.0 = unscaled kinematics).",
                    );
                },
            );
        },
    );

    if bed_changed {
        app.rebuild_scene();
    }

    ui.add_space(6.0);
    inspector_section(
        ui,
        p,
        "sec_printer_toolhead",
        "Toolhead Clearance (Non-Planar)",
        None,
        false,
        |ui| {
            diff_row(
                app,
                ui,
                p,
                "2.5D toolhead envelope",
                "machine.toolhead_clearance",
                |ui, cfg| {
                    let mut enabled = cfg.machine.toolhead_clearance.is_some();
                    if toggle_switch(ui, p, &mut enabled)
                        .on_hover_text(
                            "Enable a printer-specific 2.5D toolhead geometry envelope (saved in Printer presets). When disabled, non-planar mode uses Finish → Nozzle clearance & Tip clearance.",
                        )
                        .changed()
                    {
                        cfg.machine.toolhead_clearance = if enabled {
                            Some(ToolheadClearanceConfig {
                                cone_deg: cfg.non_planar.nozzle_clearance_deg,
                                tip_clearance_mm: cfg.non_planar.nozzle_tip_clearance_mm,
                                ..ToolheadClearanceConfig::default()
                            })
                        } else {
                            None
                        };
                    }
                },
            );

            if app
                .active_scope_config()
                .machine
                .toolhead_clearance
                .is_some()
            {
                diff_row(
                    app,
                    ui,
                    p,
                    "Nozzle tip radius",
                    "machine.toolhead_clearance.tip_radius_mm",
                    |ui, cfg| {
                        if let Some(tc) = cfg.machine.toolhead_clearance.as_mut() {
                            unit_drag(ui, &mut tc.tip_radius_mm, 0.0..=5.0, 0.05, "mm")
                                .on_hover_text(
                                    "Flat orifice land radius around nozzle tip (mm) where min clearance is 0 mm.",
                                );
                        }
                    },
                );
                diff_row(
                    app,
                    ui,
                    p,
                    "Nozzle cone angle",
                    "machine.toolhead_clearance.cone_deg",
                    |ui, cfg| {
                        if let Some(tc) = cfg.machine.toolhead_clearance.as_mut() {
                            unit_drag(ui, &mut tc.cone_deg, 5.0..=85.0, 0.5, "°").on_hover_text(
                                "Primary nozzle tip cone angle from horizontal (degrees).",
                            );
                        }
                    },
                );
                diff_row(
                    app,
                    ui,
                    p,
                    "Tip clearance",
                    "machine.toolhead_clearance.tip_clearance_mm",
                    |ui, cfg| {
                        if let Some(tc) = cfg.machine.toolhead_clearance.as_mut() {
                            unit_drag(ui, &mut tc.tip_clearance_mm, 0.2..=50.0, 0.1, "mm")
                                .on_hover_text(
                                    "Vertical tip cone clearance above nozzle orifice (mm).",
                                );
                        }
                    },
                );
                diff_row(
                    app,
                    ui,
                    p,
                    "Gantry ceiling",
                    "machine.toolhead_clearance.gantry_z_mm",
                    |ui, cfg| {
                        if let Some(tc) = cfg.machine.toolhead_clearance.as_mut() {
                            unit_drag(ui, &mut tc.gantry_z_mm, 1.0..=200.0, 0.5, "mm")
                                .on_hover_text(
                                    "Global gantry/X-carriage Z clearance ceiling above nozzle tip (mm).",
                                );
                        }
                    },
                );

                ui.add_space(4.0);
                let zone_count = app
                    .active_scope_config()
                    .machine
                    .toolhead_clearance
                    .as_ref()
                    .map_or(0, |tc| tc.zones.len());
                let mut add_zone = false;
                let mut remove_idx: Option<usize> = None;
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("Obstruction zones ({zone_count})"))
                            .size(11.5)
                            .color(p.text_secondary),
                    )
                    .on_hover_text(
                        "Rectangular toolhead keepout zones (fan ducts, heater sock, probes) relative to nozzle tip (0, 0, 0).",
                    );
                    ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                        ui.add_enabled_ui(!is_plate_scope, |ui| {
                            if ui
                                .button(RichText::new("+ Add zone").size(11.0))
                                .on_hover_text("Add a 2.5D toolhead exclusion box")
                                .clicked()
                            {
                                add_zone = true;
                            }
                        });
                    });
                });

                ui.add_enabled_ui(!is_plate_scope, |ui| {
                    if let Some(tc) = app.session.config.machine.toolhead_clearance.as_mut() {
                        for (idx, zone) in tc.zones.iter_mut().enumerate() {
                            egui::Frame::NONE
                                .fill(p.bg_card)
                                .stroke(Stroke::new(1.0, p.border_subtle))
                                .corner_radius(CornerRadius::same(5))
                                .inner_margin(Margin::symmetric(6, 4))
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        ui.label(
                                            RichText::new(format!("#{}", idx + 1))
                                                .size(11.0)
                                                .color(p.text_muted),
                                        );
                                        ui.label(RichText::new("Z").size(11.0).color(p.text_muted));
                                        ui.add(
                                            egui::DragValue::new(&mut zone.z_min_mm)
                                                .speed(0.1)
                                                .range(0.0..=150.0)
                                                .suffix(" mm"),
                                        )
                                        .on_hover_text("Minimum clearance Z above nozzle tip");
                                        ui.label(
                                            RichText::new("Ch").size(11.0).color(p.text_muted),
                                        );
                                        ui.add(
                                            egui::DragValue::new(&mut zone.chamfer_mm)
                                                .speed(0.1)
                                                .range(0.0..=20.0)
                                                .suffix(" mm"),
                                        )
                                        .on_hover_text("45° outer chamfer height on box rim");
                                        ui.with_layout(
                                            egui::Layout::right_to_left(Align::Center),
                                            |ui| {
                                                if small_icon_button(
                                                    ui,
                                                    p,
                                                    Icon::Trash,
                                                    "Remove zone",
                                                )
                                                .clicked()
                                                {
                                                    remove_idx = Some(idx);
                                                }
                                            },
                                        );
                                    });
                                    ui.horizontal(|ui| {
                                        ui.label(RichText::new("X").size(11.0).color(p.text_muted));
                                        ui.add(
                                            egui::DragValue::new(&mut zone.min_dx_mm)
                                                .speed(0.2)
                                                .range(-100.0..=100.0),
                                        );
                                        ui.label(
                                            RichText::new("..").size(11.0).color(p.text_muted),
                                        );
                                        ui.add(
                                            egui::DragValue::new(&mut zone.max_dx_mm)
                                                .speed(0.2)
                                                .range(-100.0..=100.0),
                                        );
                                        ui.label(RichText::new("Y").size(11.0).color(p.text_muted));
                                        ui.add(
                                            egui::DragValue::new(&mut zone.min_dy_mm)
                                                .speed(0.2)
                                                .range(-100.0..=100.0),
                                        );
                                        ui.label(
                                            RichText::new("..").size(11.0).color(p.text_muted),
                                        );
                                        ui.add(
                                            egui::DragValue::new(&mut zone.max_dy_mm)
                                                .speed(0.2)
                                                .range(-100.0..=100.0),
                                        );
                                    });
                                    if zone.max_dx_mm < zone.min_dx_mm {
                                        zone.max_dx_mm = zone.min_dx_mm;
                                    }
                                    if zone.max_dy_mm < zone.min_dy_mm {
                                        zone.max_dy_mm = zone.min_dy_mm;
                                    }
                                });
                        }
                        if let Some(idx) = remove_idx
                            && idx < tc.zones.len()
                        {
                            tc.zones.remove(idx);
                        }
                        if add_zone {
                            tc.zones.push(ToolheadZoneConfig::default());
                        }
                    }
                });
            }
        },
    );

    ui.add_space(6.0);
    inspector_section(
        ui,
        p,
        "sec_filament_temps",
        "Filament & Temperatures",
        None,
        true,
        |ui| {
            diff_row(
                app,
                ui,
                p,
                "Nozzle temp",
                "filament.nozzle_temp_c",
                |ui, cfg| {
                    unit_drag(ui, &mut cfg.filament.nozzle_temp_c, 150..=340, 1.0, "°C");
                },
            );
            diff_row(app, ui, p, "Bed temp", "filament.bed_temp_c", |ui, cfg| {
                unit_drag(ui, &mut cfg.filament.bed_temp_c, 0..=130, 1.0, "°C");
            });
            diff_row(
                app,
                ui,
                p,
                "Flow ratio",
                "filament.flow_ratio",
                |ui, cfg| {
                    unit_drag(ui, &mut cfg.filament.flow_ratio, 0.5..=1.5, 0.01, "×");
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Chamber (0=off)",
                "filament.chamber_temp_c",
                |ui, cfg| {
                    let mut ch_val = cfg.filament.chamber_temp_c.unwrap_or(0);
                    if unit_drag(ui, &mut ch_val, 0..=100, 1.0, "°C").changed() {
                        cfg.filament.chamber_temp_c = if ch_val == 0 { None } else { Some(ch_val) };
                    }
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Pressure advance",
                "filament.pressure_advance",
                |ui, cfg| {
                    let mut pa_val = cfg.filament.pressure_advance.unwrap_or(0.0);
                    if unit_drag(ui, &mut pa_val, 0.0..=1.0, 0.002, "").changed() {
                        cfg.filament.pressure_advance =
                            if pa_val <= 0.0 { None } else { Some(pa_val) };
                    }
                },
            );
            filament_opt_drag_row(
                app,
                ui,
                p,
                "Retraction override",
                "filament.retraction_length_mm",
                |c| {
                    (
                        &mut c.filament.retraction_length_mm,
                        &mut c.machine.retraction_length_mm,
                    )
                },
                (0.0, 15.0, 0.05),
            );
            filament_opt_drag_row(
                app,
                ui,
                p,
                "Wipe override",
                "filament.wipe_distance_mm",
                |c| {
                    (
                        &mut c.filament.wipe_distance_mm,
                        &mut c.machine.wipe_distance_mm,
                    )
                },
                (0.0, 10.0, 0.1),
            );
            filament_opt_drag_row(
                app,
                ui,
                p,
                "Z-hop override",
                "filament.z_hop_mm",
                |c| (&mut c.filament.z_hop_mm, &mut c.machine.z_hop_mm),
                (0.0, 5.0, 0.05),
            );
            diff_row(
                app,
                ui,
                p,
                "Z-hop type override",
                "filament.z_hop_type",
                |ui, cfg| {
                    let mut has_zt = cfg.filament.z_hop_type.is_some();
                    if let Some(zt) = &mut cfg.filament.z_hop_type {
                        let mut selected = *zt;
                        egui::ComboBox::from_id_salt("filament_z_hop_type")
                            .selected_text(selected.label())
                            .show_ui(ui, |ui| {
                                for opt in ZHopType::ALL {
                                    ui.selectable_value(&mut selected, opt, opt.label());
                                }
                            });
                        if selected != *zt {
                            *zt = selected;
                            cfg.machine.z_hop_type = selected;
                        }
                    }
                    if toggle_switch(ui, p, &mut has_zt).changed() {
                        cfg.filament.z_hop_type = if has_zt {
                            Some(cfg.machine.z_hop_type)
                        } else {
                            None
                        };
                    }
                },
            );
        },
    );

    ui.add_space(6.0);
    inspector_section(
        ui,
        p,
        "sec_retraction_travel",
        "Travel, Retraction & Combing",
        None,
        false,
        |ui| {
            diff_row(
                app,
                ui,
                p,
                "Retract length",
                "machine.retraction_length_mm",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.machine.retraction_length_mm,
                        0.0..=15.0,
                        0.05,
                        "mm",
                    );
                },
            );
            diff_row(app, ui, p, "Z-hop", "machine.z_hop_mm", |ui, cfg| {
                unit_drag(ui, &mut cfg.machine.z_hop_mm, 0.0..=5.0, 0.05, "mm");
            });
            diff_row(app, ui, p, "Z-hop type", "machine.z_hop_type", |ui, cfg| {
                egui::ComboBox::from_id_salt("machine_z_hop_type")
                    .selected_text(cfg.machine.z_hop_type.label())
                    .show_ui(ui, |ui| {
                        for opt in ZHopType::ALL {
                            ui.selectable_value(&mut cfg.machine.z_hop_type, opt, opt.label());
                        }
                    });
            });
            diff_row(
                app,
                ui,
                p,
                "Wipe on retract",
                "machine.wipe_on_retract",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.machine.wipe_on_retract);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Wipe distance",
                "machine.wipe_distance_mm",
                |ui, cfg| {
                    unit_drag(ui, &mut cfg.machine.wipe_distance_mm, 0.0..=10.0, 0.1, "mm");
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Reduce infill retractions",
                "process.reduce_infill_retraction",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.process.reduce_infill_retraction);
                },
            );
            if app.active_scope_config().process.reduce_infill_retraction {
                diff_row(
                    app,
                    ui,
                    p,
                    "Max infill jump (0=∞)",
                    "process.reduce_infill_retraction_max_distance_mm",
                    |ui, cfg| {
                        unit_drag(
                            ui,
                            &mut cfg.process.reduce_infill_retraction_max_distance_mm,
                            0.0..=100.0,
                            0.5,
                            "mm",
                        );
                    },
                );
            }
            diff_row(
                app,
                ui,
                p,
                "Avoid crossing walls",
                "process.avoid_crossing_perimeters",
                |ui, cfg| {
                    toggle_switch(ui, p, &mut cfg.process.avoid_crossing_perimeters);
                },
            );
            diff_row(
                app,
                ui,
                p,
                "Max detour (0=∞)",
                "process.avoid_crossing_perimeters_max_detour_mm",
                |ui, cfg| {
                    unit_drag(
                        ui,
                        &mut cfg.process.avoid_crossing_perimeters_max_detour_mm,
                        0.0..=500.0,
                        1.0,
                        "mm",
                    );
                },
            );
        },
    );

    ui.add_space(6.0);
    let has_custom_macros = app.session.config.machine.start_gcode.is_some()
        || app.session.config.machine.end_gcode.is_some();
    inspector_section(
        ui,
        p,
        "sec_custom_gcode",
        "Custom Start / End G-code",
        if has_custom_macros {
            Some("Custom")
        } else {
            None
        },
        has_custom_macros,
        |ui| {
            diff_row(
                app,
                ui,
                p,
                "Start G-code (empty = built-in)",
                "machine.start_gcode",
                |_, _| {},
            );
            let m = &mut app.session.config.machine;
            let mut start_buf = m.start_gcode.clone().unwrap_or_default();
            ui.add_enabled_ui(!is_plate_scope, |ui| {
                if ui
                    .add(
                        egui::TextEdit::multiline(&mut start_buf)
                            .desired_rows(4)
                            .desired_width(f32::INFINITY)
                            .code_editor(),
                    )
                    .changed()
                {
                    m.start_gcode = if start_buf.trim().is_empty() {
                        None
                    } else {
                        Some(start_buf)
                    };
                }
            });

            ui.add_space(6.0);
            diff_row(
                app,
                ui,
                p,
                "End G-code (empty = built-in)",
                "machine.end_gcode",
                |_, _| {},
            );
            let m = &mut app.session.config.machine;
            let mut end_buf = m.end_gcode.clone().unwrap_or_default();
            ui.add_enabled_ui(!is_plate_scope, |ui| {
                if ui
                    .add(
                        egui::TextEdit::multiline(&mut end_buf)
                            .desired_rows(4)
                            .desired_width(f32::INFINITY)
                            .code_editor(),
                    )
                    .changed()
                {
                    m.end_gcode = if end_buf.trim().is_empty() {
                        None
                    } else {
                        Some(end_buf)
                    };
                }
            });
        },
    );

    ui.add_space(6.0);
    draw_direct_printer_card(app, ui, p);
}

fn draw_direct_printer_card(app: &mut LayerCraftApp, ui: &mut egui::Ui, p: &ThemePalette) {
    let mut picked_saved: Option<String> = None;
    let mut new_clicked = false;
    let mut save_clicked = false;
    let mut delete_clicked = false;
    #[cfg(not(target_arch = "wasm32"))]
    let mut test_clicked = false;

    card(ui, p, Some("Direct Printer Upload"), |ui| {
        ui.horizontal(|ui| {
            let sel_label = app
                .session
                .printers
                .iter()
                .find(|pr| pr.id == app.printer_draft.id)
                .map(|pr| pr.name.as_str())
                .unwrap_or("(Unsaved printer)");
            egui::ComboBox::from_id_salt("saved_printer_sel")
                .width(136.0)
                .selected_text(sel_label)
                .show_ui(ui, |ui| {
                    for pr in &app.session.printers {
                        if ui
                            .selectable_label(pr.id == app.printer_draft.id, &pr.name)
                            .clicked()
                        {
                            picked_saved = Some(pr.id.clone());
                        }
                    }
                });
            if secondary_button(ui, p, Some(Icon::AddPlus), "New").clicked() {
                new_clicked = true;
            }
            let can_delete = app
                .session
                .printers
                .iter()
                .any(|pr| pr.id == app.printer_draft.id);
            ui.add_enabled_ui(can_delete, |ui| {
                if small_icon_button(ui, p, Icon::Trash, "Delete saved printer").clicked() {
                    delete_clicked = true;
                }
            });
        });

        setting_row(ui, p, "Name", |ui| {
            ui.add(egui::TextEdit::singleline(&mut app.printer_draft.name).desired_width(140.0));
        });

        setting_row(ui, p, "Protocol", |ui| {
            egui::ComboBox::from_id_salt("printer_proto_sel")
                .width(140.0)
                .selected_text(app.printer_draft.protocol.label())
                .show_ui(ui, |ui| {
                    for proto in PrinterProtocol::ALL {
                        ui.selectable_value(&mut app.printer_draft.protocol, proto, proto.label());
                    }
                });
        });

        setting_row(ui, p, "Host URL", |ui| {
            ui.add(
                egui::TextEdit::singleline(&mut app.printer_draft.base_url)
                    .hint_text("http://192.168.1.50")
                    .desired_width(140.0),
            );
        });

        #[derive(Clone, Copy, PartialEq, Eq)]
        enum AuthKindChoice {
            Digest,
            ApiKey,
            Bearer,
            None,
        }
        let mut choice = match &app.printer_draft.auth {
            PrinterAuth::Digest { .. } => AuthKindChoice::Digest,
            PrinterAuth::ApiKey { .. } => AuthKindChoice::ApiKey,
            PrinterAuth::Bearer { .. } => AuthKindChoice::Bearer,
            PrinterAuth::None => AuthKindChoice::None,
        };
        let choice_label = match choice {
            AuthKindChoice::Digest => "HTTP Digest",
            AuthKindChoice::ApiKey => "API Key",
            AuthKindChoice::Bearer => "Bearer Token",
            AuthKindChoice::None => "None",
        };
        let prev_choice = choice;
        setting_row(ui, p, "Auth", |ui| {
            egui::ComboBox::from_id_salt("printer_auth_sel")
                .width(140.0)
                .selected_text(choice_label)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut choice, AuthKindChoice::Digest, "HTTP Digest");
                    ui.selectable_value(&mut choice, AuthKindChoice::ApiKey, "API Key");
                    ui.selectable_value(&mut choice, AuthKindChoice::Bearer, "Bearer Token");
                    ui.selectable_value(&mut choice, AuthKindChoice::None, "None");
                });
        });
        if choice != prev_choice {
            app.printer_draft.auth = match choice {
                AuthKindChoice::Digest => PrinterAuth::Digest {
                    username: "maker".to_owned(),
                    password: String::new(),
                },
                AuthKindChoice::ApiKey => PrinterAuth::ApiKey {
                    api_key: String::new(),
                },
                AuthKindChoice::Bearer => PrinterAuth::Bearer {
                    token: String::new(),
                },
                AuthKindChoice::None => PrinterAuth::None,
            };
        }

        match &mut app.printer_draft.auth {
            PrinterAuth::Digest { username, password } => {
                setting_row(ui, p, "Username", |ui| {
                    ui.add(egui::TextEdit::singleline(username).desired_width(140.0));
                });
                setting_row(ui, p, "Password", |ui| {
                    ui.add(
                        egui::TextEdit::singleline(password)
                            .password(true)
                            .desired_width(140.0),
                    );
                });
            }
            PrinterAuth::ApiKey { api_key } => {
                setting_row(ui, p, "API key", |ui| {
                    ui.add(
                        egui::TextEdit::singleline(api_key)
                            .password(true)
                            .desired_width(140.0),
                    );
                });
            }
            PrinterAuth::Bearer { token } => {
                setting_row(ui, p, "Bearer token", |ui| {
                    ui.add(
                        egui::TextEdit::singleline(token)
                            .password(true)
                            .desired_width(140.0),
                    );
                });
            }
            PrinterAuth::None => {}
        }

        let mut storage_buf = app.printer_draft.storage.clone().unwrap_or_default();
        let default_storage = app.printer_draft.protocol.default_storage();
        setting_row(ui, p, "Storage", |ui| {
            if ui
                .add(
                    egui::TextEdit::singleline(&mut storage_buf)
                        .hint_text(default_storage)
                        .desired_width(140.0),
                )
                .changed()
            {
                let trimmed = storage_buf.trim();
                app.printer_draft.storage = if trimmed.is_empty() {
                    None
                } else {
                    Some(trimmed.to_owned())
                };
            }
        });

        if app.printer_draft.protocol == PrinterProtocol::PrusaConnectLocal {
            let mut dev_buf = app.printer_draft.device_id.clone().unwrap_or_default();
            setting_row(ui, p, "Device ID", |ui| {
                if ui
                    .add(
                        egui::TextEdit::singleline(&mut dev_buf)
                            .hint_text("required for auto-print")
                            .desired_width(140.0),
                    )
                    .changed()
                {
                    let trimmed = dev_buf.trim();
                    app.printer_draft.device_id = if trimmed.is_empty() {
                        None
                    } else {
                        Some(trimmed.to_owned())
                    };
                }
            });
        }

        setting_row(ui, p, "Prefer .bgcode", |ui| {
            toggle_switch(ui, p, &mut app.printer_draft.prefer_bgcode);
        });
        setting_row(ui, p, "Allow self-signed", |ui| {
            toggle_switch(ui, p, &mut app.printer_draft.accept_invalid_certs);
        });

        ui.horizontal(|ui| {
            if secondary_button(ui, p, Some(Icon::SaveProject), "Save Printer").clicked() {
                save_clicked = true;
            }
            #[cfg(not(target_arch = "wasm32"))]
            {
                let busy = app.is_printer_busy();
                let ready = !busy && !app.printer_draft.base_url.trim().is_empty();
                ui.add_enabled_ui(ready, |ui| {
                    let lbl = if busy {
                        "Testing..."
                    } else {
                        "Test Connection"
                    };
                    if secondary_button(ui, p, Some(Icon::SendPrinter), lbl).clicked() {
                        test_clicked = true;
                    }
                });
            }
        });

        #[cfg(target_arch = "wasm32")]
        ui.label(
            RichText::new(
                "Direct LAN HTTP upload requires desktop Studio due to browser CORS; `.bgcode` download works in-browser.",
            )
            .size(10.5)
            .color(p.text_muted),
        );

        #[cfg(not(target_arch = "wasm32"))]
        ui.label(
            RichText::new(format!(
                "Credentials: {}",
                layercraft_engine::printer_credential_storage_mode()
            ))
            .size(10.0)
            .color(p.text_muted),
        );

        #[cfg(not(target_arch = "wasm32"))]
        if let Some(rep) = &app.printer_status_report {
            ui.separator();
            let state = rep.state.as_deref().unwrap_or("Reachable");
            let fw = rep.firmware.as_deref().unwrap_or("-");
            let model = rep.model.as_deref().unwrap_or("-");
            ui.label(
                RichText::new(format!("State: {state} · Model: {model} · FW: {fw}"))
                    .size(11.0)
                    .color(p.success),
            );
            if rep.nozzle_temp_c.is_some() || rep.bed_temp_c.is_some() {
                let noz = rep
                    .nozzle_temp_c
                    .map(|t| format!("{t:.1}°C"))
                    .unwrap_or_else(|| "-".to_owned());
                let bed = rep
                    .bed_temp_c
                    .map(|t| format!("{t:.1}°C"))
                    .unwrap_or_else(|| "-".to_owned());
                ui.label(
                    RichText::new(format!("Temps: Nozzle {noz} · Bed {bed}"))
                        .size(11.0)
                        .color(p.text_secondary),
                );
            }
        }
    });

    if let Some(id) = picked_saved {
        app.select_saved_printer(&id);
    } else if new_clicked {
        app.start_new_printer_draft();
    } else if save_clicked {
        app.save_printer_draft();
    } else if delete_clicked {
        app.delete_selected_printer();
    }
    #[cfg(not(target_arch = "wasm32"))]
    if test_clicked {
        app.start_printer_probe_action(ui.ctx());
    }
}
