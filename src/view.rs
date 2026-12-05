//! The window: the 3D scene, the camera, and the editing of the start positions with the mouse. The panels are in
//! `ui.rs`.

use std::collections::BTreeMap;
use std::f32::consts::{FRAC_PI_2, TAU};
use std::net::UdpSocket;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bevy::ecs::system::NonSendMarker;
use bevy::input::mouse::{AccumulatedMouseMotion, MouseScrollUnit, MouseWheel};
use bevy::picking::mesh_picking::ray_cast::{MeshRayCast, MeshRayCastSettings};
use bevy::prelude::*;
use bevy::window::{PrimaryWindow, WindowCloseRequested};
use bevy::winit::{UpdateMode, WinitSettings};
use bevy_egui::input::{egui_wants_any_keyboard_input, egui_wants_any_pointer_input};
use bevy_egui::{EguiPlugin, EguiPrimaryContextPass};
use mavlink::dialects::ardupilotmega::MavSeverity;

use crate::fleet::{Event, Fleet};
use crate::map::{MapState, update_map};
use crate::scenario::Scenario;
use crate::telemetry::{self, Sky};
use crate::theme;
use crate::ui::{self, Settings, UiState};

/// The scenario that the user edits.
#[derive(Resource)]
pub struct Doc {
    pub scenario: Scenario,
    pub path: Option<PathBuf>,
    pub dirty: bool,
}

impl Doc {
    /// The directory that the parameter files are relative to.
    pub fn base(&self) -> PathBuf {
        self.path
            .as_deref()
            .and_then(Path::parent)
            .unwrap_or(Path::new("."))
            .to_path_buf()
    }

    pub fn index(&self, sysid: u8) -> Option<usize> {
        self.scenario.vehicles.iter().position(|v| v.system_id == sysid)
    }
}

#[derive(Resource)]
pub struct Sim {
    pub fleet: Fleet,
    /// Run mode: the vehicles of the scenario run. Edit mode: no vehicle runs.
    pub running: bool,
    pub sky: Arc<Mutex<Sky>>,
    stop: Arc<AtomicBool>,
}

impl Sim {
    pub fn log(&self, severity: MavSeverity, text: impl Into<String>) {
        if let Ok(mut sky) = self.sky.lock() {
            sky.log(severity, text);
        }
    }
}

#[derive(Resource, Default)]
pub struct Selected(pub Option<u8>);

/// Where each vehicle is in the scene this frame.
#[derive(Resource, Default)]
pub struct Shown(pub BTreeMap<u8, Place>);

#[derive(Clone, Copy)]
pub struct Place {
    /// From the telemetry in Run mode, else the start position.
    pub position: Vec3,
    pub rotation: Quat,
    pub start: Vec3,
}

/// The camera turns about `focus`. Yaw 0 looks north, pitch is down from the horizon.
#[derive(Component)]
pub struct OrbitCam {
    pub focus: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

impl OrbitCam {
    pub const PITCH_3D: f32 = 0.6;
    pub const PITCH_TOP: f32 = FRAC_PI_2 - 0.001;

    pub fn reset(&mut self, focus: Vec3) {
        *self = OrbitCam {
            focus,
            yaw: 0.0,
            pitch: Self::PITCH_3D,
            distance: 20.0,
        };
    }
}

/// What the held mouse button moves.
#[derive(Resource, Default)]
enum Grab {
    #[default]
    None,
    /// The ground point that stays below the pointer, and the pointer position at the press.
    Pan(Vec3, Vec2),
    Orbit,
    Move(u8),
    Heading(u8),
}

/// A part that the pointer can grab. `ring` is the heading handle of the selected vehicle.
#[derive(Component)]
struct Pick {
    sysid: u8,
    ring: bool,
}

#[derive(Component)]
struct Model;

#[derive(Component)]
struct Puck;

#[derive(Resource)]
struct Kit {
    body: Handle<Mesh>,
    arm: Handle<Mesh>,
    rotor: Handle<Mesh>,
    nose: Handle<Mesh>,
    puck: Handle<Mesh>,
    airframe: Handle<StandardMaterial>,
    rotor_material: Handle<StandardMaterial>,
    red: Handle<StandardMaterial>,
    puck_material: Handle<StandardMaterial>,
    puck_selected: Handle<StandardMaterial>,
}

pub fn rgb(hex: u32) -> Color {
    Color::srgb_u8((hex >> 16) as u8, (hex >> 8) as u8, hex as u8)
}

/// Opens the window in Edit mode. Returns when the window closes or `stop` is set.
pub fn run(scenario: Scenario, path: Option<PathBuf>, stop: Arc<AtomicBool>) {
    let mut sky = Sky::default();
    sky.origin = scenario.world.home;
    let sky = Arc::new(Mutex::new(sky));
    let socket = UdpSocket::bind("127.0.0.1:0").and_then(|s| Ok((s.local_addr()?, s)));
    let view = match socket {
        Ok((address, socket)) => {
            let (into, until) = (sky.clone(), stop.clone());
            std::thread::spawn(move || telemetry::receive(&socket, &into, &until));
            Some(address)
        }
        Err(e) => {
            if let Ok(mut sky) = sky.lock() {
                sky.log(
                    MavSeverity::MAV_SEVERITY_ERROR,
                    format!("No telemetry in the view: {e}"),
                );
            }
            None
        }
    };
    let settings = Settings::load();
    let mut fleet = Fleet::new(view);
    fleet.arducopter = settings.arducopter.clone();
    let window = Window {
        title: "OxideSim".into(),
        // The app ID on Wayland and the class on X11: the desktop file with the icon has the same name.
        name: Some("oxidesim".into()),
        resize_constraints: WindowResizeConstraints {
            min_width: 1024.0,
            min_height: 640.0,
            ..default()
        },
        ..default()
    };
    App::new()
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(window),
                // `close_requested` asks first when the scenario has unsaved changes.
                close_when_requested: false,
                ..default()
            }),
            EguiPlugin::default(),
        ))
        // At most 60 frames per second, as OxideGroundControl. In the background, 10.
        .insert_resource(WinitSettings {
            focused_mode: UpdateMode::reactive(Duration::from_secs_f64(1.0 / 60.0)),
            unfocused_mode: UpdateMode::reactive_low_power(Duration::from_millis(100)),
        })
        .insert_resource(ClearColor(rgb(theme::SCENE_SKY)))
        .insert_resource(Doc {
            scenario,
            path,
            dirty: false,
        })
        .insert_resource(Sim {
            fleet,
            running: false,
            sky,
            stop,
        })
        .insert_resource(settings)
        .init_resource::<Selected>()
        .init_resource::<Shown>()
        .init_resource::<UiState>()
        .init_resource::<Grab>()
        .init_resource::<MapState>()
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                (
                    press.run_if(not(egui_wants_any_pointer_input)),
                    keys.run_if(not(egui_wants_any_keyboard_input)),
                    hold,
                    sync_fleet.run_if(not(egui_wants_any_keyboard_input)),
                    sync_scene,
                    follow,
                    place_camera,
                )
                    .chain(),
                apply_settings.run_if(resource_changed::<Settings>),
                quit,
                close_requested,
                window_title,
                window_icon,
                update_map,
            ),
        )
        .add_systems(EguiPrimaryContextPass, ui::panels)
        .add_systems(Last, stop_on_exit)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    doc: Res<Doc>,
) {
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(4000.0, 4000.0))),
        // Below the map tiles.
        Transform::from_xyz(0.0, -0.05, 0.0),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: rgb(theme::SCENE_GROUND),
            perceptual_roughness: 1.0,
            ..default()
        })),
    ));
    commands.spawn((
        DirectionalLight {
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(30.0, 60.0, 20.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    let mut cam = OrbitCam {
        focus: Vec3::ZERO,
        yaw: 0.0,
        pitch: 0.0,
        distance: 0.0,
    };
    cam.reset(row_centre(&doc.scenario));
    commands.spawn((Camera3d::default(), Msaa::Sample4, Transform::default(), cam));
    let unlit = |hex: u32, alpha: f32| StandardMaterial {
        base_color: rgb(hex).with_alpha(alpha),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    };
    // Holybro X500: 500 mm between the motors on the diagonal, 10 inch propellers.
    commands.insert_resource(Kit {
        body: meshes.add(Cuboid::new(0.14, 0.06, 0.20)),
        arm: meshes.add(Cuboid::new(0.50, 0.02, 0.02)),
        rotor: meshes.add(Cylinder::new(0.127, 0.004)),
        nose: meshes.add(Cuboid::new(0.04, 0.02, 0.06)),
        puck: meshes.add(Annulus::new(0.45, 0.6)),
        airframe: materials.add(rgb(theme::SCENE_AIRFRAME)),
        rotor_material: materials.add(rgb(theme::SCENE_ROTOR)),
        red: materials.add(rgb(theme::SCENE_NOSE)),
        puck_material: materials.add(unlit(theme::SCENE_PUCK, 0.6)),
        puck_selected: materials.add(unlit(theme::SCENE_PUCK_SELECTED, 0.9)),
    });
}

/// The middle of the start positions.
pub fn row_centre(s: &Scenario) -> Vec3 {
    let n = s.vehicles.len().max(1) as f32;
    (0..s.vehicles.len()).map(|i| start_of(s, i).0).sum::<Vec3>() / n
}

/// The start position in the scene and the start heading in radians.
fn start_of(s: &Scenario, index: usize) -> (Vec3, f32) {
    let p = s.placement(index);
    let [east, north] = s.local(p.lat, p.lon);
    (Vec3::new(east as f32, 0.0, -north as f32), p.heading_deg.to_radians())
}

fn ground_under_pointer(window: &Window, camera: &Camera, transform: &GlobalTransform) -> Option<(Ray3d, Vec3)> {
    let ray = camera.viewport_to_world(transform, window.cursor_position()?).ok()?;
    let distance = ray.intersect_plane(Vec3::ZERO, InfinitePlane3d::new(Vec3::Y))?;
    Some((ray, ray.get_point(distance)))
}

/// A press starts a grab: a vehicle or its heading handle under the pointer, else the camera.
#[allow(clippy::too_many_arguments)]
fn press(
    mouse: Res<ButtonInput<MouseButton>>,
    mut wheel: MessageReader<MouseWheel>,
    window: Single<&Window, With<PrimaryWindow>>,
    camera: Single<(&Camera, &GlobalTransform, &mut OrbitCam)>,
    mut ray_cast: MeshRayCast,
    picks: Query<&Pick>,
    parents: Query<&ChildOf>,
    mut grab: ResMut<Grab>,
    mut selected: ResMut<Selected>,
    mut state: ResMut<UiState>,
) {
    let (camera, transform, mut cam) = camera.into_inner();
    let zoom: f32 = wheel
        .read()
        .map(|w| match w.unit {
            MouseScrollUnit::Line => w.y,
            MouseScrollUnit::Pixel => w.y / 40.0,
        })
        .sum();
    cam.distance = (cam.distance * 0.85_f32.powf(zoom)).clamp(1.5, 3000.0);

    let Some((ray, ground)) = ground_under_pointer(&window, camera, transform) else {
        return;
    };
    if mouse.just_pressed(MouseButton::Right) {
        *grab = Grab::Orbit;
    } else if mouse.just_pressed(MouseButton::Middle) {
        *grab = Grab::Pan(ground, window.cursor_position().unwrap_or_default());
        state.follow = false;
    } else if mouse.just_pressed(MouseButton::Left) {
        let hit = ray_cast
            .cast_ray(ray, &MeshRayCastSettings::default())
            .first()
            .map(|(e, _)| *e);
        // The hit mesh can be a child of the part, as the arms of a model.
        let pick = hit.and_then(|e| {
            std::iter::once(e)
                .chain(parents.iter_ancestors(e))
                .find_map(|e| picks.get(e).ok())
        });
        *grab = match pick {
            Some(p) if p.ring => Grab::Heading(p.sysid),
            Some(p) => {
                selected.0 = Some(p.sysid);
                Grab::Move(p.sysid)
            }
            None => {
                state.follow = false;
                Grab::Pan(ground, window.cursor_position().unwrap_or_default())
            }
        };
    }
}

/// Moves what the held button grabbed. The release ends the grab.
fn hold(
    mouse: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    window: Single<&Window, With<PrimaryWindow>>,
    camera: Single<(&Camera, &GlobalTransform, &mut OrbitCam)>,
    mut grab: ResMut<Grab>,
    mut doc: ResMut<Doc>,
    mut selected: ResMut<Selected>,
) {
    let (camera, transform, mut cam) = camera.into_inner();
    let ground = ground_under_pointer(&window, camera, transform).map(|(_, g)| g);
    apply_grab(&grab, ground, motion.delta, &mut cam, &mut doc);
    if mouse.get_just_released().next().is_some()
        && !mouse.any_pressed([MouseButton::Left, MouseButton::Right, MouseButton::Middle])
    {
        // A click on the ground without a drag clears the selection.
        if let Grab::Pan(_, at) = *grab
            && mouse.just_released(MouseButton::Left)
            && window.cursor_position().is_some_and(|now| now.distance(at) < 4.0)
        {
            selected.0 = None;
        }
        *grab = Grab::None;
    }
}

/// Moves what `grab` holds. `ground` is the ground point below the pointer, `delta` the pointer movement.
fn apply_grab(grab: &Grab, ground: Option<Vec3>, delta: Vec2, cam: &mut OrbitCam, doc: &mut Doc) {
    match (grab, ground) {
        (Grab::Pan(start, _), Some(now)) => cam.focus += *start - now,
        (Grab::Orbit, _) => {
            cam.yaw -= delta.x * 0.005;
            cam.pitch = (cam.pitch + delta.y * 0.005).clamp(0.05, OrbitCam::PITCH_TOP);
        }
        (Grab::Move(id), Some(now)) => {
            if let Some(i) = doc.index(*id) {
                doc.scenario.set_local(i, [now.x as f64, -now.z as f64]);
                doc.dirty = true;
            }
        }
        (Grab::Heading(id), Some(now)) => {
            if let Some(i) = doc.index(*id) {
                let v = now - start_of(&doc.scenario, i).0;
                let heading = v.x.atan2(-v.z).rem_euclid(TAU).to_degrees().round() % 360.0;
                doc.scenario.vehicles[i].heading = Some(heading);
                doc.dirty = true;
            }
        }
        _ => {}
    }
}

fn keys(
    keys: Res<ButtonInput<KeyCode>>,
    mut doc: ResMut<Doc>,
    mut selected: ResMut<Selected>,
    mut state: ResMut<UiState>,
    shown: Res<Shown>,
    mut cam: Single<&mut OrbitCam>,
) {
    let place = selected.0.and_then(|id| shown.0.get(&id));
    if keys.just_pressed(KeyCode::KeyF)
        && let Some(p) = place
    {
        focus_on(&mut cam, p.position);
    }
    if keys.just_pressed(KeyCode::KeyT) {
        cam.pitch = OrbitCam::PITCH_TOP;
        cam.yaw = 0.0;
    }
    if keys.just_pressed(KeyCode::Home) {
        cam.reset(row_centre(&doc.scenario));
    }
    if keys.just_pressed(KeyCode::Delete) {
        ui::remove_selected(&mut doc, &mut selected);
    }
    if keys.just_pressed(KeyCode::Escape) {
        selected.0 = None;
        state.settings = false;
    }
}

pub fn focus_on(cam: &mut OrbitCam, at: Vec3) {
    cam.focus = at;
    cam.distance = cam.distance.min(15.0);
}

/// Starts, stops and restarts vehicles so that they agree with the scenario. It waits while a mouse button is held,
/// so that a drag restarts a vehicle only once.
fn sync_fleet(mut sim: ResMut<Sim>, doc: Res<Doc>, mouse: Res<ButtonInput<MouseButton>>, settings: Res<Settings>) {
    let sim = &mut *sim;
    sim.fleet.arducopter.clone_from(&settings.arducopter);
    let mut events = sim.fleet.poll();
    if !mouse.any_pressed([MouseButton::Left, MouseButton::Right, MouseButton::Middle]) {
        events.extend(sim.fleet.sync(sim.running.then_some(&doc.scenario), &doc.base()));
    }
    let Ok(mut sky) = sim.sky.lock() else { return };
    sky.ground = doc.scenario.world.altitude;
    if sky.origin != doc.scenario.world.home {
        sky.origin = doc.scenario.world.home;
        sky.vehicles.clear();
    }
    for event in events {
        match event {
            Event::Info(text) => sky.log(MavSeverity::MAV_SEVERITY_INFO, text),
            Event::Error(text) => sky.log(MavSeverity::MAV_SEVERITY_ERROR, text),
            Event::Stopped(id) => {
                sky.vehicles.remove(&id);
            }
        }
    }
}

/// Puts the models, the start positions, the heading handle and the paths into the scene.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn sync_scene(
    mut commands: Commands,
    doc: Res<Doc>,
    sim: Res<Sim>,
    kit: Res<Kit>,
    selected: Res<Selected>,
    settings: Res<Settings>,
    mut shown: ResMut<Shown>,
    mut models: Query<(Entity, &Pick, &mut Transform), (With<Model>, Without<Puck>)>,
    mut pucks: Query<(Entity, &mut Pick, &mut Transform, &mut MeshMaterial3d<StandardMaterial>), With<Puck>>,
    eye: Single<&GlobalTransform, With<Camera3d>>,
    mut gizmos: Gizmos,
) {
    let eye = eye.translation();
    // The real size near the camera. Further away, the same size on the screen.
    let size = |at: Vec3| (eye.distance(at) / 25.0).max(1.0);
    let Ok(sky) = sim.sky.lock() else { return };
    shown.0.clear();
    for (i, v) in doc.scenario.vehicles.iter().enumerate() {
        let (start, heading) = start_of(&doc.scenario, i);
        let track = sky.vehicles.get(&v.system_id).filter(|_| sim.running);
        let place = Place {
            position: track.and_then(|t| t.position).unwrap_or(start),
            rotation: track
                .filter(|t| t.position.is_some())
                .map_or(Quat::from_rotation_y(-heading), |t| t.attitude),
            start,
        };
        shown.0.insert(v.system_id, place);
        let colour = rgb(theme::SCENE_PATHS[i % theme::SCENE_PATHS.len()]);
        if let Some(t) = track.filter(|_| settings.paths) {
            gizmos.linestrip(t.path.iter().copied(), colour);
        }
        if let Some(t) = track.filter(|_| settings.missions) {
            let route = rgb(theme::SCENE_ROUTE);
            gizmos.linestrip(t.mission.iter().copied(), route);
            for &point in &t.mission {
                gizmos.line(point, point.with_y(0.0), route.with_alpha(0.4));
                gizmos.circle(ground_circle(point.with_y(0.03)), 0.5 * size(point), route);
            }
            if let Some(home) = t.home {
                let home_colour = rgb(theme::SCENE_GRID);
                let r = size(home);
                gizmos.circle(ground_circle(home.with_y(0.03)), 1.2 * r, home_colour);
                gizmos.line(
                    home + Vec3::new(-0.6, 0.03, 0.0) * r,
                    home + Vec3::new(0.6, 0.03, 0.0) * r,
                    home_colour,
                );
                gizmos.line(
                    home + Vec3::new(0.0, 0.03, -0.6) * r,
                    home + Vec3::new(0.0, 0.03, 0.6) * r,
                    home_colour,
                );
            }
        }
        if place.position.y > 0.05 {
            gizmos.line(
                place.position,
                place.position.with_y(0.0),
                rgb(theme::SCENE_GRID).with_alpha(0.4),
            );
        }
        let ahead = start + Quat::from_rotation_y(-heading) * Vec3::NEG_Z * 0.9;
        gizmos.line(
            start.with_y(0.01),
            ahead.with_y(0.01),
            rgb(theme::SCENE_GRID).with_alpha(0.7),
        );
    }
    if settings.grid {
        gizmos.grid(
            Isometry3d::new(Vec3::Y * 0.01, Quat::from_rotation_x(FRAC_PI_2)),
            UVec2::splat(100),
            Vec2::splat(10.0),
            rgb(theme::SCENE_GRID).with_alpha(0.15),
        );
    }

    for (entity, pick, mut transform) in &mut models {
        match shown.0.get(&pick.sysid) {
            Some(p) => {
                *transform = Transform::from_translation(p.position)
                    .with_rotation(p.rotation)
                    .with_scale(Vec3::splat(size(p.position)))
            }
            None => commands.entity(entity).despawn(),
        }
    }
    let mut ring_done = false;
    for (entity, mut pick, mut transform, mut material) in &mut pucks {
        // The ring of the selected vehicle is its heading handle. It is a larger puck.
        if pick.ring {
            match selected.0.and_then(|id| shown.0.get(&id).map(|p| (id, p))) {
                Some((id, p)) => {
                    pick.sysid = id;
                    *transform = puck_transform(p.start, 1.6 * size(p.start));
                }
                None => *transform = Transform::from_scale(Vec3::ZERO),
            }
            ring_done = true;
            continue;
        }
        match shown.0.get(&pick.sysid) {
            Some(p) => {
                *transform = puck_transform(p.start, size(p.start));
                let wanted = if selected.0 == Some(pick.sysid) {
                    &kit.puck_selected
                } else {
                    &kit.puck_material
                };
                if material.0 != *wanted {
                    material.0 = wanted.clone();
                }
            }
            None => commands.entity(entity).despawn(),
        }
    }
    if !ring_done {
        commands.spawn((
            Puck,
            Pick { sysid: 0, ring: true },
            Mesh3d(kit.puck.clone()),
            MeshMaterial3d(kit.puck_selected.clone()),
            Transform::from_scale(Vec3::ZERO),
        ));
    }
    for (&sysid, place) in &shown.0 {
        if models.iter().all(|(_, p, _)| p.sysid != sysid) {
            spawn_model(&mut commands, &kit, sysid, place);
            commands.spawn((
                Puck,
                Pick { sysid, ring: false },
                Mesh3d(kit.puck.clone()),
                MeshMaterial3d(kit.puck_material.clone()),
                puck_transform(place.start, 1.0),
            ));
        }
    }
}

fn ground_circle(at: Vec3) -> Isometry3d {
    Isometry3d::new(at, Quat::from_rotation_x(FRAC_PI_2))
}

fn puck_transform(at: Vec3, scale: f32) -> Transform {
    Transform::from_translation(at.with_y(0.02))
        .with_rotation(Quat::from_rotation_x(-FRAC_PI_2))
        .with_scale(Vec3::splat(scale))
}

fn spawn_model(commands: &mut Commands, kit: &Kit, sysid: u8, place: &Place) {
    let part = |mesh: &Handle<Mesh>, material: &Handle<StandardMaterial>, at: Transform| {
        (Mesh3d(mesh.clone()), MeshMaterial3d(material.clone()), at)
    };
    let rotor = |x: f32, z: f32| part(&kit.rotor, &kit.rotor_material, Transform::from_xyz(x, 0.04, z));
    let r = 0.177; // 250 mm along the diagonal.
    let arm = |angle: f32| Transform::from_xyz(0.0, 0.0, 0.0).with_rotation(Quat::from_rotation_y(angle));
    commands.spawn((
        Model,
        Pick { sysid, ring: false },
        Transform::from_translation(place.position).with_rotation(place.rotation),
        Visibility::default(),
        children![
            part(&kit.body, &kit.airframe, Transform::from_xyz(0.0, 0.0, 0.0)),
            part(&kit.nose, &kit.red, Transform::from_xyz(0.0, 0.03, -0.11)),
            part(&kit.arm, &kit.airframe, arm(FRAC_PI_2 / 2.0)),
            part(&kit.arm, &kit.airframe, arm(-FRAC_PI_2 / 2.0)),
            rotor(r, r),
            rotor(-r, r),
            rotor(r, -r),
            rotor(-r, -r),
        ],
    ));
}

fn follow(state: Res<UiState>, selected: Res<Selected>, shown: Res<Shown>, mut cam: Single<&mut OrbitCam>) {
    if let Some(p) = selected.0.and_then(|id| shown.0.get(&id)).filter(|_| state.follow) {
        cam.focus = p.position;
    }
}

fn place_camera(mut camera: Single<(&OrbitCam, &mut Transform)>) {
    let (cam, transform) = &mut *camera;
    let offset = Quat::from_euler(EulerRot::YXZ, cam.yaw, -cam.pitch, 0.0) * Vec3::Z * cam.distance;
    **transform = Transform::from_translation(cam.focus + offset).looking_at(cam.focus, Vec3::Y);
}

fn apply_settings(
    settings: Res<Settings>,
    mut lights: Query<&mut DirectionalLight>,
    mut cameras: Query<&mut Msaa, With<Camera3d>>,
) {
    for mut light in &mut lights {
        light.shadow_maps_enabled = settings.shadows;
    }
    for mut msaa in &mut cameras {
        *msaa = if settings.antialias { Msaa::Sample4 } else { Msaa::Off };
    }
}

fn quit(sim: Res<Sim>, mut exit: MessageWriter<AppExit>) {
    if sim.stop.load(Ordering::Relaxed) {
        exit.write(AppExit::Success);
    }
}

fn close_requested(
    mut requests: MessageReader<WindowCloseRequested>,
    doc: Res<Doc>,
    mut state: ResMut<UiState>,
    mut exit: MessageWriter<AppExit>,
) {
    if requests.read().next().is_some() {
        if doc.dirty {
            state.confirm = Some(ui::Confirm::Close);
        } else {
            exit.write(AppExit::Success);
        }
    }
}

/// The file name and a mark for unsaved changes, as in other editors.
fn window_title(doc: Res<Doc>, mut window: Single<&mut Window, With<PrimaryWindow>>) {
    let title = format!(
        "{}{} - OxideSim",
        if doc.dirty { "● " } else { "" },
        ui::file_name(&doc)
    );
    if window.title != title {
        window.title = title;
    }
}

/// Sets the icon of the window on X11 and Windows, once the window exists. Wayland takes the icon of the desktop
/// file (`oxidesim.desktop`, in the AppImage).
fn window_icon(_main_thread: NonSendMarker, mut done: Local<bool>) {
    if *done {
        return;
    }
    let Ok(image) = image::load_from_memory(include_bytes!("../assets/icon.png")) else {
        *done = true;
        return;
    };
    let rgba = image.to_rgba8();
    let (width, height) = rgba.dimensions();
    let Ok(icon) = winit::window::Icon::from_rgba(rgba.into_raw(), width, height) else {
        *done = true;
        return;
    };
    bevy::winit::WINIT_WINDOWS.with_borrow(|windows| {
        for window in windows.windows.values() {
            window.set_window_icon(Some(icon.clone()));
            *done = true;
        }
    });
}

fn stop_on_exit(mut exit: MessageReader<AppExit>, mut sim: ResMut<Sim>) {
    if exit.read().next().is_some() {
        sim.fleet.sync(None, Path::new("."));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn doc() -> Doc {
        Doc {
            scenario: Scenario::parse(include_str!("../scenarios/dortmund-x500.toml")).expect("parses"),
            path: None,
            dirty: false,
        }
    }

    fn cam() -> OrbitCam {
        let mut cam = OrbitCam {
            focus: Vec3::ZERO,
            yaw: 0.0,
            pitch: 0.0,
            distance: 0.0,
        };
        cam.reset(Vec3::ZERO);
        cam
    }

    #[test]
    fn dragging_a_vehicle_moves_its_start() {
        let (mut doc, mut cam) = (doc(), cam());
        apply_grab(
            &Grab::Move(2),
            Some(Vec3::new(8.0, 0.0, -3.0)),
            Vec2::ZERO,
            &mut cam,
            &mut doc,
        );
        let (start, _) = start_of(&doc.scenario, 1);
        assert!(start.distance(Vec3::new(8.0, 0.0, -3.0)) < 1e-3, "{start}");
        assert!(doc.dirty);
    }

    #[test]
    fn dragging_the_ring_turns_the_heading() {
        let (mut doc, mut cam) = (doc(), cam());
        let (start, _) = start_of(&doc.scenario, 0);
        // A point east of the vehicle: heading 90°. South: 180°.
        apply_grab(
            &Grab::Heading(1),
            Some(start + Vec3::X * 2.0),
            Vec2::ZERO,
            &mut cam,
            &mut doc,
        );
        assert_eq!(doc.scenario.vehicles[0].heading, Some(90.0));
        apply_grab(
            &Grab::Heading(1),
            Some(start + Vec3::Z * 2.0),
            Vec2::ZERO,
            &mut cam,
            &mut doc,
        );
        assert_eq!(doc.scenario.vehicles[0].heading, Some(180.0));
    }

    #[test]
    fn panning_keeps_the_ground_point_below_the_pointer() {
        let (mut doc, mut cam) = (doc(), cam());
        let grabbed = Vec3::new(1.0, 0.0, 1.0);
        apply_grab(
            &Grab::Pan(grabbed, Vec2::ZERO),
            Some(Vec3::new(4.0, 0.0, -1.0)),
            Vec2::ZERO,
            &mut cam,
            &mut doc,
        );
        assert_eq!(cam.focus, Vec3::new(-3.0, 0.0, 2.0));
        assert!(!doc.dirty);
    }

    #[test]
    fn orbit_stays_above_the_ground_and_below_the_top() {
        let (mut doc, mut cam) = (doc(), cam());
        apply_grab(&Grab::Orbit, None, Vec2::new(0.0, 10_000.0), &mut cam, &mut doc);
        assert_eq!(cam.pitch, OrbitCam::PITCH_TOP);
        apply_grab(&Grab::Orbit, None, Vec2::new(0.0, -10_000.0), &mut cam, &mut doc);
        assert_eq!(cam.pitch, 0.05);
    }
}
