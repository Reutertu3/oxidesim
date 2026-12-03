//! Map tiles on the ground: satellite imagery or OpenStreetMap, the sources of OxideGroundControl. The user selects
//! the source in Settings. OxideSim keeps the tiles in its cache directory. It also uses the offline store of
//! OxideGroundControl when it has the tile.

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use mavlink::dialects::ardupilotmega::MavSeverity;
use serde::{Deserialize, Serialize};

use crate::ardupilot::cache_dir;
use crate::ui::Settings;
use crate::view::{Doc, Sim};

/// At zoom 17, a tile is approximately 190 m wide in central Europe. The map is 13 × 13 tiles around home.
const ZOOM: u8 = 17;
const RADIUS: i32 = 6;
const USER_AGENT: &str = concat!(
    "OxideSim/",
    env!("CARGO_PKG_VERSION"),
    " (+https://github.com/Reutertu3/oxidesim)"
);
/// New tiles that go into the scene in one frame, so that a frame does not stop for long.
const TILES_PER_FRAME: usize = 8;

#[derive(Clone, Copy, PartialEq, Eq, Default, Debug, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MapSource {
    #[default]
    Off,
    Satellite,
    Street,
}

impl MapSource {
    fn name(self) -> &'static str {
        match self {
            MapSource::Satellite => "esri",
            _ => "osm",
        }
    }

    fn url(self, t: TileId) -> String {
        match self {
            MapSource::Satellite => format!(
                "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{}/{}/{}",
                t.z, t.y, t.x
            ),
            _ => format!("https://tile.openstreetmap.org/{}/{}/{}.png", t.z, t.x, t.y),
        }
    }

    pub fn attribution(self) -> &'static str {
        match self {
            MapSource::Off => "",
            MapSource::Satellite => "Esri, Maxar, Earthstar Geographics",
            MapSource::Street => "© OpenStreetMap contributors",
        }
    }

    /// The tile policy of OpenStreetMap permits only a small number of connections.
    fn connections(self) -> usize {
        if self == MapSource::Street { 2 } else { 6 }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TileId {
    z: u8,
    x: u32,
    y: u32,
}

/// The tile that contains a position (Web Mercator).
fn tile_xy(lat: f64, lon: f64, zoom: u8) -> (u32, u32) {
    let n = 2f64.powi(zoom as i32);
    let lat = lat.clamp(-85.0511, 85.0511).to_radians();
    let x = ((lon + 180.0) / 360.0 * n).floor().clamp(0.0, n - 1.0);
    let y = ((1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / PI) / 2.0 * n)
        .floor()
        .clamp(0.0, n - 1.0);
    (x as u32, y as u32)
}

/// Latitude and longitude of the north-west corner of a tile (Web Mercator).
fn tile_corner(x: u32, y: u32, zoom: u8) -> (f64, f64) {
    let n = 2f64.powi(zoom as i32);
    let lon = x as f64 / n * 360.0 - 180.0;
    let lat = (PI * (1.0 - 2.0 * y as f64 / n)).sinh().atan().to_degrees();
    (lat, lon)
}

/// The tiles around `home`, the nearest first.
fn around([lat, lon]: [f64; 2]) -> Vec<TileId> {
    let (cx, cy) = tile_xy(lat, lon, ZOOM);
    let mut tiles: Vec<(i32, TileId)> = Vec::new();
    for dy in -RADIUS..=RADIUS {
        for dx in -RADIUS..=RADIUS {
            let (x, y) = (cx as i32 + dx, cy as i32 + dy);
            if x >= 0 && y >= 0 {
                let t = TileId {
                    z: ZOOM,
                    x: x as u32,
                    y: y as u32,
                };
                tiles.push((dx * dx + dy * dy, t));
            }
        }
    }
    tiles.sort_by_key(|(d, _)| *d);
    tiles.into_iter().map(|(_, t)| t).collect()
}

fn tile_path(t: TileId) -> PathBuf {
    PathBuf::from(t.z.to_string())
        .join(t.x.to_string())
        .join(format!("{}.tile", t.y))
}

/// The offline store of OxideGroundControl. It has satellite tiles only.
fn ground_station_store(source: MapSource) -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("LOCALAPPDATA").map(PathBuf::from))
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cache")))?;
    (source == MapSource::Satellite).then(|| base.join("oxide-gcs").join("offline").join("esri"))
}

fn fetch(agent: &ureq::Agent, source: MapSource, t: TileId) -> Result<Vec<u8>, String> {
    let cached = cache_dir().join("tiles").join(source.name()).join(tile_path(t));
    let stores = [
        Some(cached.clone()),
        ground_station_store(source).map(|d| d.join(tile_path(t))),
    ];
    if let Some(bytes) = stores.into_iter().flatten().find_map(|f| std::fs::read(f).ok()) {
        return Ok(bytes);
    }
    let bytes = agent
        .get(source.url(t))
        .call()
        .and_then(|r| r.into_body().read_to_vec())
        .map_err(|e| e.to_string())?;
    if let Some(dir) = cached.parent() {
        let _ = std::fs::create_dir_all(dir).and_then(|_| std::fs::write(&cached, &bytes));
    }
    Ok(bytes)
}

type Loaded = (TileId, Result<image::RgbaImage, String>);

/// Threads that load and decode the tiles. When it is dropped, the threads stop after their current tile.
struct Loader {
    tiles: Mutex<Receiver<Loaded>>,
    cancel: Arc<AtomicBool>,
}

impl Loader {
    fn start(source: MapSource, home: [f64; 2]) -> Self {
        let queue = Arc::new(Mutex::new(VecDeque::from(around(home))));
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, tiles) = std::sync::mpsc::channel();
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .user_agent(USER_AGENT)
            .timeout_global(Some(Duration::from_secs(20)))
            .build()
            .into();
        for _ in 0..source.connections() {
            let (queue, cancel, tx, agent): (_, _, Sender<Loaded>, _) =
                (queue.clone(), cancel.clone(), tx.clone(), agent.clone());
            std::thread::spawn(move || {
                while !cancel.load(Ordering::Relaxed) {
                    let Some(t) = queue.lock().ok().and_then(|mut q| q.pop_front()) else {
                        return;
                    };
                    let image = fetch(&agent, source, t)
                        .and_then(|bytes| image::load_from_memory(&bytes).map_err(|e| e.to_string()))
                        .map(|i| i.to_rgba8());
                    if tx.send((t, image)).is_err() {
                        return;
                    }
                }
            });
        }
        Self {
            tiles: Mutex::new(tiles),
            cancel,
        }
    }
}

impl Drop for Loader {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

#[derive(Resource, Default)]
pub struct MapState {
    shows: Option<(MapSource, [f64; 2])>,
    loader: Option<Loader>,
    failed: bool,
}

#[derive(Component)]
pub struct MapTile;

/// Loads the tiles of the selected source around home, and puts them on the ground.
#[allow(clippy::too_many_arguments)]
pub fn update_map(
    mut commands: Commands,
    mut state: ResMut<MapState>,
    settings: Res<Settings>,
    doc: Res<Doc>,
    sim: Res<Sim>,
    tiles: Query<Entity, With<MapTile>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut quad: Local<Option<Handle<Mesh>>>,
) {
    let wanted = (settings.map, doc.scenario.world.home);
    if state.shows != Some(wanted) {
        tiles.iter().for_each(|e| commands.entity(e).despawn());
        state.loader = (settings.map != MapSource::Off).then(|| Loader::start(settings.map, wanted.1));
        state.shows = Some(wanted);
        state.failed = false;
    }
    let quad = quad.get_or_insert_with(|| meshes.add(Plane3d::new(Vec3::Y, Vec2::splat(0.5))));
    for _ in 0..TILES_PER_FRAME {
        let next = state.loader.as_ref().and_then(|l| l.tiles.lock().ok()?.try_recv().ok());
        let Some((t, loaded)) = next else { break };
        let rgba = match loaded {
            Ok(rgba) => rgba,
            Err(e) => {
                if !state.failed {
                    state.failed = true;
                    sim.log(MavSeverity::MAV_SEVERITY_WARNING, format!("Map tiles not loaded: {e}"));
                }
                continue;
            }
        };
        let size = Extent3d {
            width: rgba.width(),
            height: rgba.height(),
            depth_or_array_layers: 1,
        };
        let image = Image::new(
            size,
            TextureDimension::D2,
            rgba.into_raw(),
            TextureFormat::Rgba8UnormSrgb,
            RenderAssetUsages::RENDER_WORLD,
        );
        let material = materials.add(StandardMaterial {
            base_color_texture: Some(images.add(image)),
            perceptual_roughness: 1.0,
            reflectance: 0.0,
            ..default()
        });
        let (lat0, lon0) = tile_corner(t.x, t.y, t.z);
        let (lat1, lon1) = tile_corner(t.x + 1, t.y + 1, t.z);
        let [w, n] = doc.scenario.local(lat0, lon0);
        let [e, s] = doc.scenario.local(lat1, lon1);
        commands.spawn((
            MapTile,
            Mesh3d(quad.clone()),
            MeshMaterial3d(material),
            Transform::from_xyz(((w + e) / 2.0) as f32, 0.0, (-(n + s) / 2.0) as f32).with_scale(Vec3::new(
                (e - w) as f32,
                1.0,
                (n - s) as f32,
            )),
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tile_math_matches_known_tiles() {
        // Zurich at zoom 10 is tile 536/358 in the standard slippy-map scheme.
        assert_eq!(tile_xy(47.3769, 8.5417, 10), (536, 358));
        for (x, y, zoom) in [(0, 0, 0), (68_000, 43_600, 17), (5, 9, 4)] {
            let (lat, lon) = tile_corner(x, y, zoom);
            // A point just inside the corner is in the same tile.
            assert_eq!(tile_xy(lat - 1e-9, lon + 1e-9, zoom), (x, y));
        }
    }

    #[test]
    fn the_map_starts_at_home() {
        let home = [51.4933536474, 7.4245319308];
        let tiles = around(home);
        assert_eq!(tiles.len(), 13 * 13);
        assert_eq!((tiles[0].x, tiles[0].y), tile_xy(home[0], home[1], ZOOM));
        assert_eq!(
            MapSource::Satellite
                .url(tiles[0])
                .matches(&tiles[0].x.to_string())
                .count(),
            1
        );
    }
}
