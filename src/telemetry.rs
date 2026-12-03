//! What the vehicles report: position, attitude, armed state, mode, home, mission and messages. Each vehicle sends a
//! copy of its MAVLink to the socket of the window. The window asks each vehicle for its mission and home on that
//! link, so that the ground station link is not used.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::net::{SocketAddr, UdpSocket};
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use bevy::math::{EulerRot, Quat, Vec3};
use mavlink::dialects::ardupilotmega::{
    self as apm, MavAutopilot, MavCmd, MavFrame, MavMessage, MavMissionType, MavModeFlag, MavSeverity, MavType,
};

use crate::scenario::METERS_PER_DEG;

const PATH_POINTS: usize = 20_000;
const MESSAGES: usize = 500;
/// How often the window asks each vehicle for its mission and home.
const REQUEST_PERIOD: Duration = Duration::from_secs(5);
/// The window is a MAVLink component of its own, not a ground station: it sends no heartbeat.
const VIEW_SYSID: u8 = 250;
const VIEW_COMPID: u8 = 190;

/// Bevy axes: x is east, y is up, -z is north, in metres from `origin` (latitude, longitude).
#[derive(Default)]
pub struct Sky {
    pub origin: [f64; 2],
    /// The ground altitude above mean sea level, for mission items with an absolute altitude.
    pub ground: f32,
    pub vehicles: BTreeMap<u8, Track>,
    pub messages: VecDeque<Message>,
}

#[derive(Default)]
pub struct Track {
    pub position: Option<Vec3>,
    pub attitude: Quat,
    pub path: Vec<Vec3>,
    pub armed: bool,
    pub mode: String,
    pub home: Option<Vec3>,
    /// The positions of the mission items that have a position, in sequence.
    pub mission: Vec<Vec3>,
    px4: bool,
    /// The mission items during a download. ArduPilot sends home as item 0.
    loading: Vec<Option<Vec3>>,
}

pub struct Message {
    pub severity: MavSeverity,
    pub text: String,
}

impl Sky {
    pub fn log(&mut self, severity: MavSeverity, text: impl Into<String>) {
        if self.messages.len() == MESSAGES {
            self.messages.pop_front();
        }
        self.messages.push_back(Message {
            severity,
            text: text.into(),
        });
    }

    /// The point in the scene, `up` metres above the ground.
    fn point(&self, lat_e7: i32, lon_e7: i32, up: f32) -> Vec3 {
        let [lat0, lon0] = self.origin;
        let (lat, lon) = (lat_e7 as f64 / 1e7, lon_e7 as f64 / 1e7);
        let east = (lon - lon0) * METERS_PER_DEG * lat0.to_radians().cos();
        let north = (lat - lat0) * METERS_PER_DEG;
        Vec3::new(east as f32, up, -north as f32)
    }

    /// Updates the vehicle with the message, and returns the replies to send to it.
    pub fn update(&mut self, sysid: u8, msg: &MavMessage) -> Vec<MavMessage> {
        match msg {
            MavMessage::GLOBAL_POSITION_INT(p) if p.lat != 0 || p.lon != 0 => {
                // Baro noise puts a vehicle on the ground a few centimetres below it.
                let at = self.point(p.lat, p.lon, (p.relative_alt as f32 / 1000.0).max(0.0));
                let track = self.vehicles.entry(sysid).or_default();
                track.position = Some(at);
                if track.path.last().is_none_or(|last| last.distance(at) > 0.5) {
                    // ponytail: drops the older half of a long path, a ring buffer if that shows.
                    if track.path.len() >= PATH_POINTS {
                        track.path.drain(..PATH_POINTS / 2);
                    }
                    track.path.push(at);
                }
            }
            MavMessage::ATTITUDE(a) => {
                // NED roll, pitch, yaw to Bevy: yaw turns about up, pitch about right, roll about forward (-z).
                self.vehicles.entry(sysid).or_default().attitude =
                    Quat::from_euler(EulerRot::YXZ, -a.yaw, a.pitch, -a.roll);
            }
            MavMessage::HEARTBEAT(h) if h.mavtype != MavType::MAV_TYPE_GCS => {
                let track = self.vehicles.entry(sysid).or_default();
                track.armed = h.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                track.px4 = h.autopilot == MavAutopilot::MAV_AUTOPILOT_PX4;
                track.mode = mode_name(track.px4, h.custom_mode);
            }
            MavMessage::HOME_POSITION(h) if h.latitude != 0 || h.longitude != 0 => {
                let home = self.point(h.latitude, h.longitude, 0.0);
                self.vehicles.entry(sysid).or_default().home = Some(home);
            }
            MavMessage::MISSION_COUNT(c) if c.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION => {
                let track = self.vehicles.entry(sysid).or_default();
                track.loading = vec![None; c.count as usize];
                if c.count == 0 {
                    track.mission.clear();
                    return Vec::new();
                }
                return vec![item_request(sysid, 0)];
            }
            MavMessage::MISSION_ITEM_INT(item) if item.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION => {
                let point = self.mission_point(item);
                let Some(track) = self.vehicles.get_mut(&sysid) else {
                    return Vec::new();
                };
                let seq = item.seq as usize;
                if seq >= track.loading.len() {
                    return Vec::new();
                }
                track.loading[seq] = point.filter(|_| seq > 0 || track.px4);
                if seq + 1 < track.loading.len() {
                    return vec![item_request(sysid, item.seq + 1)];
                }
                track.mission = track.loading.drain(..).flatten().collect();
                return vec![MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
                    target_system: sysid,
                    target_component: 1,
                    ..Default::default()
                })];
            }
            MavMessage::STATUSTEXT(t) => {
                let text = String::from_utf8_lossy(&t.text.to_vec())
                    .trim_end_matches('\0')
                    .to_string();
                self.log(t.severity, format!("System {sysid}: {text}"));
            }
            _ => {}
        }
        Vec::new()
    }

    /// The position of a mission item that goes to a place, as a waypoint or a landing.
    fn mission_point(&self, item: &apm::MISSION_ITEM_INT_DATA) -> Option<Vec3> {
        let navigation = (item.command as u32) < 100;
        if !navigation || (item.x == 0 && item.y == 0) {
            return None;
        }
        // Older ground stations still upload missions in the deprecated frame.
        #[allow(deprecated)]
        let absolute = matches!(item.frame, MavFrame::MAV_FRAME_GLOBAL | MavFrame::MAV_FRAME_GLOBAL_INT);
        let up = if absolute { item.z - self.ground } else { item.z };
        Some(self.point(item.x, item.y, up.max(0.0)))
    }

    /// The periodic questions to each known vehicle: its mission and its home.
    pub fn requests(&self) -> Vec<(u8, MavMessage)> {
        let mut out = Vec::new();
        for &sysid in self.vehicles.keys() {
            out.push((
                sysid,
                MavMessage::MISSION_REQUEST_LIST(apm::MISSION_REQUEST_LIST_DATA {
                    target_system: sysid,
                    target_component: 1,
                    mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
                }),
            ));
            out.push((
                sysid,
                MavMessage::COMMAND_LONG(apm::COMMAND_LONG_DATA {
                    target_system: sysid,
                    target_component: 1,
                    command: MavCmd::MAV_CMD_REQUEST_MESSAGE,
                    param1: 242.0, // HOME_POSITION
                    ..Default::default()
                }),
            ));
        }
        out
    }
}

fn item_request(sysid: u8, seq: u16) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
        seq,
        target_system: sysid,
        target_component: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    })
}

/// Puts the MAVLink that arrives on `socket` into `sky` until `stop` is set.
pub fn receive(socket: &UdpSocket, sky: &Mutex<Sky>, stop: &AtomicBool) {
    let _ = socket.set_read_timeout(Some(Duration::from_millis(200)));
    let mut buf = [0u8; 2048];
    let mut senders: HashMap<u8, SocketAddr> = HashMap::new();
    let mut sequence = 0u8;
    let mut send = |to: SocketAddr, msg: &MavMessage| {
        let header = mavlink::MavHeader {
            system_id: VIEW_SYSID.into(),
            component_id: VIEW_COMPID,
            sequence,
        };
        sequence = sequence.wrapping_add(1);
        let mut bytes = Vec::new();
        if mavlink::write_versioned_msg(&mut bytes, mavlink::MavlinkVersion::V2, header, msg).is_ok() {
            let _ = socket.send_to(&bytes, to);
        }
    };
    let mut last_requests = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        if last_requests.elapsed() >= REQUEST_PERIOD {
            last_requests = Instant::now();
            let requests = sky.lock().map(|s| s.requests()).unwrap_or_default();
            for (sysid, msg) in requests {
                if let Some(&to) = senders.get(&sysid) {
                    send(to, &msg);
                }
            }
        }
        let Ok((n, from)) = socket.recv_from(&mut buf) else {
            continue;
        };
        let mut reader = mavlink::MavlinkReader::new(&buf[..n]);
        while let Ok((header, msg)) = reader.read_any_message::<MavMessage>() {
            let Ok(sysid) = u8::try_from(header.system_id) else {
                continue;
            };
            senders.insert(sysid, from);
            let replies = sky.lock().map(|mut s| s.update(sysid, &msg)).unwrap_or_default();
            for reply in replies {
                send(from, &reply);
            }
        }
    }
}

const fn px4_mode(main: u32, sub: u32) -> u32 {
    (main << 16) | (sub << 24)
}

const PX4_MODES: &[(&str, u32)] = &[
    ("Manual", px4_mode(1, 0)),
    ("Stabilized", px4_mode(7, 0)),
    ("Acro", px4_mode(5, 0)),
    ("Altitude", px4_mode(2, 0)),
    ("Position", px4_mode(3, 0)),
    ("Offboard", px4_mode(6, 0)),
    ("Hold", px4_mode(4, 3)),
    ("Mission", px4_mode(4, 4)),
    ("Return", px4_mode(4, 5)),
    ("Land", px4_mode(4, 6)),
    ("Takeoff", px4_mode(4, 2)),
    ("Follow Me", px4_mode(4, 8)),
    ("Precision Land", px4_mode(4, 9)),
];

const COPTER_MODES: &[(&str, u32)] = &[
    ("Stabilize", 0),
    ("Acro", 1),
    ("AltHold", 2),
    ("Auto", 3),
    ("Guided", 4),
    ("Loiter", 5),
    ("RTL", 6),
    ("Circle", 7),
    ("Land", 9),
    ("Drift", 11),
    ("Sport", 13),
    ("Flip", 14),
    ("AutoTune", 15),
    ("PosHold", 16),
    ("Brake", 17),
    ("Throw", 18),
    ("Guided NoGPS", 20),
    ("Smart RTL", 21),
    ("FlowHold", 22),
    ("Follow", 23),
    ("ZigZag", 24),
    ("Auto RTL", 27),
];

fn mode_name(px4: bool, custom_mode: u32) -> String {
    let (modes, main_only) = if px4 {
        (PX4_MODES, custom_mode & 0x00ff_0000)
    } else {
        (COPTER_MODES, custom_mode)
    };
    let lookup = |mode: u32| modes.iter().find(|(_, m)| *m == mode).map(|(n, _)| n.to_string());
    lookup(custom_mode)
        .or_else(|| lookup(main_only))
        .unwrap_or_else(|| format!("Mode {custom_mode}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{ATTITUDE_DATA, GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA};
    use std::f32::consts::FRAC_PI_2;

    fn position(lat: f64, lon: f64, up_m: f32) -> MavMessage {
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat: (lat * 1e7) as i32,
            lon: (lon * 1e7) as i32,
            relative_alt: (up_m * 1000.0) as i32,
            ..Default::default()
        })
    }

    fn sky() -> Sky {
        Sky {
            origin: [51.0, 7.0],
            ..Default::default()
        }
    }

    #[test]
    fn positions_are_metres_from_the_origin() {
        let mut sky = sky();
        sky.update(1, &position(0.0, 0.0, 0.0)); // no fix yet: ignored
        assert_eq!(sky.vehicles.get(&1).and_then(|t| t.position), None);
        sky.update(1, &position(51.0, 7.0, -0.1));
        sky.update(2, &position(51.0 + 10.0 / METERS_PER_DEG, 7.0, 20.0));
        assert_eq!(sky.vehicles[&1].position, Some(Vec3::ZERO));
        let p = sky.vehicles[&2].position.unwrap_or_default();
        assert!(
            p.x.abs() < 0.02 && (p.y - 20.0).abs() < 0.02 && (p.z + 10.0).abs() < 0.02,
            "{p}"
        );
    }

    #[test]
    fn path_skips_small_steps() {
        let mut sky = sky();
        for i in 0..10 {
            sky.update(1, &position(51.0 + i as f64 * 1e-7, 7.0, 0.0)); // 1.1 cm steps
        }
        sky.update(1, &position(51.0, 7.0, 5.0));
        assert_eq!(sky.vehicles[&1].path.len(), 2);
    }

    #[test]
    fn yaw_east_points_the_nose_east() {
        let mut sky = sky();
        let attitude = ATTITUDE_DATA {
            yaw: FRAC_PI_2,
            ..Default::default()
        };
        sky.update(1, &MavMessage::ATTITUDE(attitude));
        let nose = sky.vehicles[&1].attitude * Vec3::NEG_Z;
        assert!(nose.distance(Vec3::X) < 1e-5, "{nose}");
    }

    #[test]
    fn downloads_the_mission_item_by_item() {
        let mut sky = sky();
        sky.ground = 100.0;
        let count = MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
            count: 3,
            ..Default::default()
        });
        assert!(matches!(&sky.update(1, &count)[..], [MavMessage::MISSION_REQUEST_INT(r)] if r.seq == 0));
        let item = |seq, frame, z| {
            MavMessage::MISSION_ITEM_INT(apm::MISSION_ITEM_INT_DATA {
                seq,
                x: 510_000_000,
                y: 70_000_000,
                z,
                frame,
                command: MavCmd::MAV_CMD_NAV_WAYPOINT,
                ..Default::default()
            })
        };
        // ArduPilot: item 0 is home, not a part of the route.
        sky.update(1, &item(0, MavFrame::MAV_FRAME_GLOBAL, 100.0));
        sky.update(1, &item(1, MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT, 20.0));
        assert!(sky.vehicles[&1].mission.is_empty(), "not complete");
        let last = sky.update(1, &item(2, MavFrame::MAV_FRAME_GLOBAL, 130.0));
        assert!(matches!(&last[..], [MavMessage::MISSION_ACK(_)]));
        assert_eq!(
            sky.vehicles[&1].mission,
            [Vec3::new(0.0, 20.0, 0.0), Vec3::new(0.0, 30.0, 0.0)]
        );
        assert_eq!(sky.requests().len(), 2, "mission and home of vehicle 1");
    }

    #[test]
    fn heartbeat_gives_armed_state_and_mode() {
        let mut sky = sky();
        let beat = |autopilot, custom_mode| {
            MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                autopilot,
                custom_mode,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
                ..Default::default()
            })
        };
        sky.update(1, &beat(MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA, 4));
        sky.update(2, &beat(MavAutopilot::MAV_AUTOPILOT_PX4, px4_mode(4, 4)));
        assert!(sky.vehicles[&1].armed);
        assert_eq!(
            (sky.vehicles[&1].mode.as_str(), sky.vehicles[&2].mode.as_str()),
            ("Guided", "Mission")
        );
    }
}
