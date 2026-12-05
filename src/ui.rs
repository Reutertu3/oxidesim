//! The panels above the 3D scene: the top bar, the vehicle list, the inspector, the messages and Settings. The
//! layout follows DESIGN.md of OxideGroundControl.

use std::path::{Path, PathBuf};

use bevy::prelude::*;
use bevy_egui::egui::{self, Align2, RichText};
use bevy_egui::{EguiContexts, egui::Color32};
use mavlink::dialects::ardupilotmega::MavSeverity;
use serde::{Deserialize, Serialize};

use crate::map::MapSource;
use crate::params;
use crate::scenario::{Backend, Firmware, Ntrip, Scenario, Vehicle};
use crate::theme::{self, EDGE, SPACE_2, SPACE_4};
use crate::view::{Doc, OrbitCam, Selected, Shown, Sim, focus_on, row_centre};

const SIDE_WIDTH: f32 = 320.0;
const MESSAGES_WIDTH: f32 = 460.0;
const MESSAGES_HEIGHT: f32 = 180.0;
const SETTINGS_WIDTH: f32 = 560.0;
const FEET_PER_METRE: f32 = 3.280_84;

/// The settings of the user, in `settings.toml` of the configuration directory.
#[derive(Resource, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub bright: bool,
    pub paths: bool,
    pub grid: bool,
    pub labels: bool,
    pub missions: bool,
    pub shadows: bool,
    pub antialias: bool,
    pub feet: bool,
    pub map: MapSource,
    /// The ArduCopter SITL binary. `None` finds it as README.md tells.
    pub arducopter: Option<PathBuf>,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            bright: false,
            paths: true,
            grid: true,
            labels: true,
            missions: true,
            shadows: true,
            antialias: true,
            feet: false,
            map: MapSource::Off,
            arducopter: None,
        }
    }
}

impl Settings {
    fn file() -> Option<PathBuf> {
        let dir = std::env::var_os("XDG_CONFIG_HOME")
            .or_else(|| std::env::var_os("APPDATA"))
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| Path::new(&h).join(".config")))?;
        Some(dir.join("oxidesim").join("settings.toml"))
    }

    /// The saved settings, or the defaults when there is no valid file.
    pub fn load() -> Self {
        Self::file()
            .and_then(|f| std::fs::read_to_string(f).ok())
            .and_then(|text| toml::from_str(&text).ok())
            .unwrap_or_default()
    }

    fn save(&self) -> Result<(), String> {
        let file = Self::file().ok_or("no configuration directory")?;
        let text = toml::to_string(self).map_err(|e| e.to_string())?;
        std::fs::create_dir_all(file.parent().unwrap_or(Path::new("."))).map_err(|e| e.to_string())?;
        std::fs::write(&file, text).map_err(|e| format!("{}: {e}", file.display()))
    }
}

/// An action that waits for an answer about the unsaved changes.
#[derive(Clone, Copy, PartialEq)]
pub enum Confirm {
    Close,
    Open,
}

#[derive(Resource, Default)]
pub struct UiState {
    pub settings: bool,
    pub confirm: Option<Confirm>,
    pub follow: bool,
    fonts: bool,
    installed: bool,
    saved: Option<Settings>,
}

pub fn remove_selected(doc: &mut Doc, selected: &mut Selected) {
    if let Some(i) = selected.0.and_then(|id| doc.index(id)) {
        doc.scenario.freeze_offsets();
        doc.scenario.vehicles.remove(i);
        doc.dirty = true;
        selected.0 = None;
    }
}

#[allow(clippy::too_many_arguments)]
pub fn panels(
    mut contexts: EguiContexts,
    mut doc: ResMut<Doc>,
    mut sim: ResMut<Sim>,
    mut selected: ResMut<Selected>,
    mut settings: ResMut<Settings>,
    mut state: ResMut<UiState>,
    shown: Res<Shown>,
    camera: Single<(&Camera, &GlobalTransform, &mut OrbitCam)>,
    mut exit: MessageWriter<AppExit>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    // egui uses new fonts from the next frame. Thus, the fonts come in the first frame, the styles that use them in
    // the second, and the panels from the second frame.
    if !state.fonts {
        theme::install_fonts(ctx);
        state.fonts = true;
        return Ok(());
    }
    if !state.installed {
        theme::install(ctx);
        state.installed = true;
    }
    if state.saved.as_ref() != Some(&settings) {
        theme::set_light(ctx, settings.bright);
        if state.saved.is_some()
            && let Err(e) = settings.save()
        {
            sim.log(MavSeverity::MAV_SEVERITY_ERROR, format!("Settings not saved: {e}"));
        }
        state.saved = Some(settings.clone());
    }
    let (camera, transform, mut cam) = camera.into_inner();

    top_bar(ctx, &mut doc, &mut sim, &mut selected, &mut state, &shown, &mut cam);
    let top = theme::content_top(ctx);
    if settings.labels {
        labels(ctx, &shown, &mut selected, camera, transform);
    }
    theme::card(ctx, "vehicles", Align2::LEFT_TOP, [EDGE, top], |ui| {
        vehicle_list(ui, &mut doc, &sim, &mut selected, &settings, cam.focus);
    });
    theme::card(ctx, "inspector", Align2::RIGHT_TOP, [-EDGE, top], |ui| {
        ui.set_width(SIDE_WIDTH);
        match selected.0.and_then(|id| doc.index(id)) {
            Some(i) => inspector(ui, &mut doc, &sim, &mut selected, &settings, i),
            None => world(ui, &mut doc),
        }
    });
    theme::card(ctx, "messages", Align2::LEFT_BOTTOM, [EDGE, -EDGE], |ui| {
        messages(ui, &sim)
    });
    if settings.map != MapSource::Off {
        egui::Area::new(egui::Id::new("attribution"))
            .anchor(Align2::RIGHT_BOTTOM, [-EDGE, -EDGE])
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(theme::surface())
                    .corner_radius(theme::RADIUS_CONTROL)
                    .inner_margin(egui::Margin::symmetric(SPACE_2 as i8, 2))
                    .show(ui, |ui| ui.label(theme::caption(settings.map.attribution())));
            });
    }
    if state.settings {
        settings_panel(ctx, &mut settings, &mut state, &sim);
    }
    if let Some(action) = state.confirm
        && unsaved_dialog(ctx, &mut doc, &sim, &mut state)
    {
        state.confirm = None;
        match action {
            Confirm::Close => {
                exit.write(AppExit::Success);
            }
            Confirm::Open => open(&mut doc, &mut sim, &mut selected),
        }
    }
    Ok(())
}

pub fn file_name(doc: &Doc) -> String {
    doc.path
        .as_deref()
        .and_then(Path::file_name)
        .map_or("Default scenario".into(), |n| n.to_string_lossy().into_owned())
}

#[allow(clippy::too_many_arguments)]
fn top_bar(
    ctx: &egui::Context,
    doc: &mut Doc,
    sim: &mut Sim,
    selected: &mut Selected,
    state: &mut UiState,
    shown: &Shown,
    cam: &mut OrbitCam,
) {
    theme::top_bar(ctx, |ui| {
        theme::bar_row(ui, true, |ui| {
            theme::title(ui, "OxideSim");
            ui.add_space(SPACE_2);
            let mut name = file_name(doc);
            if doc.dirty {
                name.push_str(" (changed)");
            }
            ui.label(theme::caption(name));
            let shortcut = |key| egui::KeyboardShortcut::new(egui::Modifiers::COMMAND, key);
            let (open_key, save_key) = (shortcut(egui::Key::O), shortcut(egui::Key::S));
            let save_as_key =
                egui::KeyboardShortcut::new(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::S);
            let hint = |key: &egui::KeyboardShortcut| ctx.format_shortcut(key);
            // Ctrl+Shift+S before Ctrl+S: the shorter shortcut also matches the longer one.
            let save_as_pressed = ctx.input_mut(|i| i.consume_shortcut(&save_as_key));
            let save_pressed = ctx.input_mut(|i| i.consume_shortcut(&save_key));
            let open_pressed = ctx.input_mut(|i| i.consume_shortcut(&open_key));
            if ui.button("Open").on_hover_text(hint(&open_key)).clicked() || open_pressed {
                if doc.dirty {
                    state.confirm = Some(Confirm::Open);
                } else {
                    open(doc, sim, selected);
                }
            }
            if ui.button("Save").on_hover_text(hint(&save_key)).clicked() || save_pressed {
                save(doc, sim, doc.path.clone());
            }
            if ui.button("Save as").on_hover_text(hint(&save_as_key)).clicked() || save_as_pressed {
                save(doc, sim, None);
            }
            ui.separator();
            if sim.running {
                if ui.button("Stop").clicked() {
                    sim.running = false;
                }
                theme::chip(ui, "RUNNING", theme::engaged());
            } else {
                if ui.add(theme::primary("Start")).clicked() {
                    sim.running = true;
                }
                theme::chip(ui, "STOPPED", theme::muted());
            }
            ui.separator();
            if ui.button("Top").clicked() {
                cam.pitch = OrbitCam::PITCH_TOP;
                cam.yaw = 0.0;
            }
            if ui.button("3D").clicked() {
                cam.pitch = OrbitCam::PITCH_3D;
            }
            let place = selected.0.and_then(|id| shown.0.get(&id));
            if ui.add_enabled(place.is_some(), egui::Button::new("Focus")).clicked()
                && let Some(p) = place
            {
                focus_on(cam, p.position);
            }
            ui.add_enabled_ui(place.is_some(), |ui| ui.toggle_value(&mut state.follow, "Follow"));
            if ui.button("Reset view").clicked() {
                cam.reset(row_centre(&doc.scenario));
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.toggle_value(&mut state.settings, "Settings");
            });
        });
    });
}

fn open(doc: &mut Doc, sim: &mut Sim, selected: &mut Selected) {
    let Some(path) = rfd::FileDialog::new().add_filter("Scenario", &["toml"]).pick_file() else {
        return;
    };
    let scenario = std::fs::read_to_string(&path)
        .map_err(|e| e.to_string())
        .and_then(|t| Scenario::parse(&t));
    match scenario {
        Ok(scenario) => {
            *doc = Doc {
                scenario,
                path: Some(path),
                dirty: false,
            };
            sim.running = false;
            selected.0 = None;
        }
        Err(e) => sim.log(
            MavSeverity::MAV_SEVERITY_ERROR,
            format!("{} not opened: {e}", path.display()),
        ),
    }
}

/// Saves to `path`, or asks for a file when it is `None`.
fn save(doc: &mut Doc, sim: &Sim, path: Option<PathBuf>) {
    let Some(path) = path.or_else(|| {
        rfd::FileDialog::new()
            .add_filter("Scenario", &["toml"])
            .set_file_name("scenario.toml")
            .save_file()
    }) else {
        return;
    };
    let written = doc
        .scenario
        .to_toml()
        .and_then(|t| std::fs::write(&path, t).map_err(|e| e.to_string()));
    match written {
        Ok(()) => {
            sim.log(
                MavSeverity::MAV_SEVERITY_INFO,
                format!("Scenario saved to {}", path.display()),
            );
            doc.path = Some(path);
            doc.dirty = false;
        }
        Err(e) => sim.log(
            MavSeverity::MAV_SEVERITY_ERROR,
            format!("{} not saved: {e}", path.display()),
        ),
    }
}

fn distance(metres: f32, settings: &Settings) -> String {
    if settings.feet {
        format!("{:.0} ft", metres * FEET_PER_METRE)
    } else {
        format!("{metres:.1} m")
    }
}

fn kind(v: &Vehicle) -> &'static str {
    match (v.backend, v.firmware) {
        (Backend::Sitl, Firmware::Ardupilot) => "SITL ArduPilot",
        (Backend::Sitl, Firmware::Px4) => "SITL PX4",
        (Backend::Lite, Firmware::Ardupilot) => "Lite ArduPilot",
        (Backend::Lite, Firmware::Px4) => "Lite PX4",
    }
}

fn vehicle_list(
    ui: &mut egui::Ui,
    doc: &mut Doc,
    sim: &Sim,
    selected: &mut Selected,
    settings: &Settings,
    focus: Vec3,
) {
    ui.set_width(SIDE_WIDTH);
    theme::title(ui, "Vehicles");
    let sky = sim.sky.lock().ok();
    egui::Grid::new("vehicles")
        .num_columns(3)
        .spacing([SPACE_4, SPACE_2])
        .show(ui, |ui| {
            for v in &doc.scenario.vehicles {
                let id = v.system_id;
                let label = RichText::new(format!("System {id}"));
                if ui.selectable_label(selected.0 == Some(id), label).clicked() {
                    selected.0 = Some(id);
                }
                ui.label(theme::caption(kind(v)));
                let track = sky.as_ref().and_then(|s| s.vehicles.get(&id));
                match track.filter(|_| sim.running && sim.fleet.is_running(id)) {
                    Some(t) => {
                        ui.horizontal(|ui| {
                            if t.armed {
                                theme::chip(ui, "ARMED", theme::caution());
                            }
                            ui.label(theme::data(&t.mode));
                            ui.label(theme::data(distance(t.position.map_or(0.0, |p| p.y), settings)));
                        });
                    }
                    None if sim.running && sim.fleet.is_running(id) => {
                        ui.label(theme::caption("Waiting for data"));
                    }
                    None => {
                        ui.label("");
                    }
                }
                ui.end_row();
            }
        });
    drop(sky);
    ui.add_space(SPACE_2);
    ui.horizontal(|ui| {
        let free = doc.scenario.free_system_id();
        if ui.add_enabled(free.is_some(), egui::Button::new("Add")).clicked()
            && let Some(id) = free
        {
            let like = selected.0.and_then(|s| doc.index(s)).map(|i| &doc.scenario.vehicles[i]);
            let vehicle = Vehicle {
                backend: like.map_or(Backend::Sitl, |v| v.backend),
                firmware: like.map_or(Firmware::Ardupilot, |v| v.firmware),
                system_id: id,
                params: Vec::new(),
                offset: None,
                heading: None,
            };
            doc.scenario.vehicles.push(vehicle);
            let last = doc.scenario.vehicles.len() - 1;
            doc.scenario.set_local(last, [focus.x as f64, -focus.z as f64]);
            doc.dirty = true;
            selected.0 = Some(id);
        }
        if ui
            .add_enabled(selected.0.is_some(), egui::Button::new("Remove"))
            .clicked()
        {
            remove_selected(doc, selected);
        }
    });
}

fn inspector(ui: &mut egui::Ui, doc: &mut Doc, sim: &Sim, selected: &mut Selected, settings: &Settings, i: usize) {
    let id = doc.scenario.vehicles[i].system_id;
    theme::title(ui, &format!("System {id}"));
    let before = doc.scenario.vehicles[i].clone();
    let placement = doc.scenario.placement(i);
    let (mut lat, mut lon, mut heading) = (placement.lat, placement.lon, placement.heading_deg);
    let mut new_id = id;
    egui::Grid::new("inspector")
        .num_columns(2)
        .spacing([SPACE_4, SPACE_2])
        .show(ui, |ui| {
            ui.label("System ID");
            ui.add(egui::DragValue::new(&mut new_id).range(1..=255));
            ui.end_row();
            let v = &mut doc.scenario.vehicles[i];
            ui.label("Backend");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut v.backend, Backend::Sitl, "SITL");
                ui.selectable_value(&mut v.backend, Backend::Lite, "Lite");
            });
            ui.end_row();
            ui.label("Firmware");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut v.firmware, Firmware::Ardupilot, "ArduPilot");
                ui.selectable_value(&mut v.firmware, Firmware::Px4, "PX4");
            });
            ui.end_row();
            ui.label("Latitude");
            ui.add(
                egui::DragValue::new(&mut lat)
                    .speed(1e-6)
                    .fixed_decimals(7)
                    .suffix(" °"),
            );
            ui.end_row();
            ui.label("Longitude");
            ui.add(
                egui::DragValue::new(&mut lon)
                    .speed(1e-6)
                    .fixed_decimals(7)
                    .suffix(" °"),
            );
            ui.end_row();
            ui.label("Heading");
            ui.add(
                egui::DragValue::new(&mut heading)
                    .range(0.0..=359.0)
                    .speed(1.0)
                    .suffix(" °"),
            );
            ui.end_row();
        });
    if (lat, lon) != (placement.lat, placement.lon) {
        let local = doc.scenario.local(lat, lon);
        doc.scenario.set_local(i, local);
    }
    if heading != placement.heading_deg {
        doc.scenario.vehicles[i].heading = Some(heading);
    }
    if new_id != id {
        if doc.index(new_id).is_none() {
            doc.scenario.vehicles[i].system_id = new_id;
            selected.0 = Some(new_id);
        } else {
            ui.label(RichText::new(format!("System {new_id} exists. Select a different ID.")).color(theme::caution()));
        }
    }

    ui.add_space(SPACE_4);
    ui.label(RichText::new("Parameter files").strong())
        .on_hover_text("Loaded at each start, after the frame defaults. A change restarts the vehicle.");
    let base = doc.base();
    let params = &mut doc.scenario.vehicles[i].params;
    let mut remove = None;
    for (n, file) in params.iter().enumerate() {
        ui.horizontal(|ui| {
            if ui.small_button("✕").on_hover_text("Remove").clicked() {
                remove = Some(n);
            }
            ui.monospace(file.display().to_string());
        });
    }
    if let Some(n) = remove {
        params.remove(n);
    }
    if ui.button("Add file").clicked()
        && let Some(file) = rfd::FileDialog::new()
            .add_filter("Parameters", &["parm", "param", "params"])
            .pick_file()
    {
        params.push(file.strip_prefix(&base).map(Path::to_path_buf).unwrap_or(file));
    }

    if sim.running && sim.fleet.is_running(id) {
        load_params_now(ui, sim, id);
    }

    let track = sim.sky.lock().ok().and_then(|sky| {
        let t = sky.vehicles.get(&id)?;
        Some((t.armed, t.mode.clone(), t.position?))
    });
    if let Some((armed, mode, position)) = track.filter(|_| sim.running) {
        ui.add_space(SPACE_4);
        ui.horizontal(|ui| {
            theme::readout(ui, "State", if armed { "Armed" } else { "Disarmed" });
            ui.add_space(SPACE_4);
            theme::readout(ui, "Mode", mode);
            ui.add_space(SPACE_4);
            theme::readout(ui, "Altitude", distance(position.y, settings));
        });
    }
    if doc.scenario.vehicles.get(i) != Some(&before) {
        doc.dirty = true;
    }
}

/// Sends a parameter file to the running vehicle. The scenario does not change.
fn load_params_now(ui: &mut egui::Ui, sim: &Sim, id: u8) {
    let progress = sim.sky.lock().ok().and_then(|s| s.params_loaded(id));
    ui.horizontal(|ui| {
        let button = ui
            .add_enabled(progress.is_none(), egui::Button::new("Load into vehicle"))
            .on_hover_text("Send a parameter file to the running vehicle now. The scenario does not change.");
        if let Some((loaded, total)) = progress {
            ui.label(theme::caption(format!("{loaded} of {total} loaded")));
        }
        if !button.clicked() {
            return;
        }
        let Some(file) = rfd::FileDialog::new()
            .add_filter("Parameters", &["parm", "param", "params"])
            .pick_file()
        else {
            return;
        };
        match params::load(&[&file]) {
            Ok(p) => {
                sim.log(
                    MavSeverity::MAV_SEVERITY_INFO,
                    format!("System {id}: sending {} parameters from {}", p.len(), file.display()),
                );
                if let Ok(mut sky) = sim.sky.lock() {
                    sky.load_params(id, p);
                }
            }
            Err(e) => sim.log(MavSeverity::MAV_SEVERITY_ERROR, e),
        }
    });
}

fn world(ui: &mut egui::Ui, doc: &mut Doc) {
    theme::title(ui, "Scenario");
    let before = doc.scenario.world.clone();
    let w = &mut doc.scenario.world;
    egui::Grid::new("world")
        .num_columns(2)
        .spacing([SPACE_4, SPACE_2])
        .show(ui, |ui| {
            ui.label("Home latitude");
            ui.add(
                egui::DragValue::new(&mut w.home[0])
                    .speed(1e-6)
                    .fixed_decimals(7)
                    .suffix(" °"),
            );
            ui.end_row();
            ui.label("Home longitude");
            ui.add(
                egui::DragValue::new(&mut w.home[1])
                    .speed(1e-6)
                    .fixed_decimals(7)
                    .suffix(" °"),
            );
            ui.end_row();
            ui.label("Ground altitude");
            ui.add(egui::DragValue::new(&mut w.altitude).speed(1.0).suffix(" m"));
            ui.end_row();
            ui.label("Heading");
            ui.add(egui::DragValue::new(&mut w.heading).range(0.0..=359.0).suffix(" °"));
            ui.end_row();
            ui.label("Spacing");
            ui.add(
                egui::DragValue::new(&mut w.spacing)
                    .range(1.0..=100.0)
                    .speed(0.1)
                    .suffix(" m"),
            );
            ui.end_row();
            ui.label("Ground station");
            ui.text_edit_singleline(&mut w.gcs);
            ui.end_row();
            ui.label("Speed");
            ui.add(
                egui::DragValue::new(&mut w.speedup)
                    .range(0.1..=10.0)
                    .speed(0.05)
                    .suffix(" ×"),
            );
            ui.end_row();
        });
    if doc.scenario.world != before {
        doc.dirty = true;
    }

    ui.add_space(SPACE_4);
    let before = doc.scenario.ntrip.clone();
    let mut on = before.is_some();
    ui.checkbox(&mut on, RichText::new("NTRIP caster").strong())
        .on_hover_text("A simulated RTK base station at home. It sends RTCM 3 corrections to NTRIP clients.");
    match (on, &doc.scenario.ntrip) {
        (true, None) => doc.scenario.ntrip = Some(Ntrip::default()),
        (false, Some(_)) => doc.scenario.ntrip = None,
        _ => {}
    }
    if let Some(n) = &mut doc.scenario.ntrip {
        egui::Grid::new("ntrip")
            .num_columns(2)
            .spacing([SPACE_4, SPACE_2])
            .show(ui, |ui| {
                ui.label("Port");
                ui.add(egui::DragValue::new(&mut n.port).range(1..=65535));
                ui.end_row();
                ui.label("Mountpoint");
                ui.text_edit_singleline(&mut n.mountpoint);
                ui.end_row();
            });
        ui.label(theme::caption(format!(
            "Ground station NTRIP client: {}:{}, mountpoint {}, any user and password.",
            doc.scenario
                .world
                .gcs
                .rsplit_once(':')
                .map_or("127.0.0.1", |(host, _)| host),
            n.port,
            n.mountpoint
        )));
    }
    if doc.scenario.ntrip != before {
        doc.dirty = true;
    }
}

fn messages(ui: &mut egui::Ui, sim: &Sim) {
    ui.set_width(MESSAGES_WIDTH);
    theme::title(ui, "Messages");
    let Ok(sky) = sim.sky.lock() else { return };
    egui::ScrollArea::vertical()
        .max_height(MESSAGES_HEIGHT)
        .min_scrolled_height(MESSAGES_HEIGHT)
        .stick_to_bottom(true)
        .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysVisible)
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.set_min_height(MESSAGES_HEIGHT);
            for m in &sky.messages {
                let colour = theme::severity_color(m.severity);
                let text = match theme::severity_word(m.severity) {
                    Some(word) => format!("{}{word} {}", theme::severity_prefix(m.severity), m.text),
                    None => m.text.clone(),
                };
                let warning = m.severity as u8 <= MavSeverity::MAV_SEVERITY_WARNING as u8;
                let tint = if m.severity as u8 <= MavSeverity::MAV_SEVERITY_ERROR as u8 {
                    theme::warning()
                } else {
                    theme::caution()
                };
                let frame = egui::Frame::new().fill(if warning {
                    tint.gamma_multiply(0.15)
                } else {
                    Color32::TRANSPARENT
                });
                frame.show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(RichText::new(text).color(colour));
                });
            }
        });
}

/// A chip with the system ID above each vehicle. A click selects the vehicle.
fn labels(ctx: &egui::Context, shown: &Shown, selected: &mut Selected, camera: &Camera, transform: &GlobalTransform) {
    for (&id, place) in &shown.0 {
        let Ok(at) = camera.world_to_viewport(transform, place.position + Vec3::Y * 0.5) else {
            continue;
        };
        let chosen = selected.0 == Some(id);
        let response = egui::Area::new(egui::Id::new(("label", id)))
            .order(egui::Order::Background)
            .fixed_pos([at.x, at.y])
            .pivot(Align2::CENTER_BOTTOM)
            .show(ctx, |ui| {
                let stroke = if chosen { theme::command() } else { theme::hairline() };
                egui::Frame::new()
                    .fill(theme::surface())
                    .stroke(egui::Stroke::new(1.0, stroke))
                    .corner_radius(theme::RADIUS_CONTROL)
                    .inner_margin(egui::Margin::symmetric(SPACE_2 as i8, 0))
                    .show(ui, |ui| ui.label(theme::data(id.to_string())));
            })
            .response
            .interact(egui::Sense::click());
        if response.clicked() {
            selected.0 = Some(id);
        }
    }
}

/// Dims the scene behind a modal panel. A click on the dimmed scene calls `dismiss`.
fn dim(ctx: &egui::Context, dismiss: impl FnOnce()) {
    let screen = ctx.content_rect();
    egui::Area::new(egui::Id::new("dim"))
        .order(egui::Order::Middle)
        .fixed_pos(screen.min)
        .show(ctx, |ui| {
            let response = ui.allocate_rect(screen, egui::Sense::click());
            ui.painter().rect_filled(screen, 0.0, Color32::from_black_alpha(120));
            if response.clicked() {
                dismiss();
            }
        });
}

/// Asks what to do with the unsaved changes. Returns true when the waiting action can continue.
fn unsaved_dialog(ctx: &egui::Context, doc: &mut Doc, sim: &Sim, state: &mut UiState) -> bool {
    let mut close = false;
    let before = match state.confirm {
        Some(Confirm::Open) => "another scenario opens",
        _ => "OxideSim closes",
    };
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        state.confirm = None;
        return false;
    }
    dim(ctx, || {});
    egui::Area::new(egui::Id::new("closing"))
        .order(egui::Order::Foreground)
        .anchor(Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            theme::panel().show(ui, |ui| {
                theme::title(ui, "Unsaved changes");
                ui.label(format!("Save the changes to {} before {before}?", file_name(doc)));
                ui.add_space(SPACE_2);
                ui.horizontal(|ui| {
                    if ui.add(theme::primary("Save")).clicked() {
                        save(doc, sim, doc.path.clone());
                        close = !doc.dirty;
                    }
                    if ui.button("Discard").clicked() {
                        close = true;
                    }
                    if ui.button("Cancel").clicked() {
                        state.confirm = None;
                    }
                });
            });
        });
    close
}

fn settings_panel(ctx: &egui::Context, settings: &mut Settings, state: &mut UiState, sim: &Sim) {
    dim(ctx, || state.settings = false);
    egui::Area::new(egui::Id::new("settings"))
        .order(egui::Order::Foreground)
        .anchor(Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            theme::panel().show(ui, |ui| {
                ui.set_width(SETTINGS_WIDTH);
                ui.horizontal(|ui| {
                    theme::title(ui, "Settings");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("Close").clicked() {
                            state.settings = false;
                        }
                    });
                });
                ui.add_space(SPACE_2);
                egui::Grid::new("settings")
                    .num_columns(2)
                    .spacing([SPACE_4, SPACE_2])
                    .show(ui, |ui| {
                        ui.label("Theme");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut settings.bright, false, "Dark");
                            ui.selectable_value(&mut settings.bright, true, "Bright");
                        });
                        ui.end_row();
                        ui.label("Units");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut settings.feet, false, "Metres");
                            ui.selectable_value(&mut settings.feet, true, "Feet");
                        });
                        ui.end_row();
                        ui.label("Map");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut settings.map, MapSource::Off, "Off");
                            ui.selectable_value(&mut settings.map, MapSource::Satellite, "Satellite");
                            ui.selectable_value(&mut settings.map, MapSource::Street, "Street");
                        });
                        ui.end_row();
                        ui.label("Paths");
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut settings.paths, "Show");
                            if ui.button("Clear").clicked()
                                && let Ok(mut sky) = sim.sky.lock()
                            {
                                sky.vehicles.values_mut().for_each(|t| t.path.clear());
                            }
                        });
                        ui.end_row();
                        ui.label("Scene");
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut settings.grid, "Grid");
                            ui.checkbox(&mut settings.labels, "Labels");
                            ui.checkbox(&mut settings.missions, "Missions and home");
                        });
                        ui.end_row();
                        ui.label("Quality");
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut settings.shadows, "Shadows");
                            ui.checkbox(&mut settings.antialias, "Anti-aliasing");
                        });
                        ui.end_row();
                        ui.label("ArduCopter SITL");
                        ui.vertical(|ui| {
                            let binary = crate::ardupilot::binary(settings.arducopter.as_deref());
                            ui.monospace(binary.display().to_string());
                            ui.horizontal(|ui| {
                                if ui.button("Select").clicked()
                                    && let Some(file) = rfd::FileDialog::new().pick_file()
                                {
                                    settings.arducopter = Some(file);
                                }
                                if ui
                                    .add_enabled(settings.arducopter.is_some(), egui::Button::new("Automatic"))
                                    .clicked()
                                {
                                    settings.arducopter = None;
                                }
                            });
                        });
                        ui.end_row();
                    });
            });
        });
}
