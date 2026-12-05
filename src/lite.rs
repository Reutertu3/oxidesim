//! The Lite backend: a protocol-level multicopter without a flight model, for testing a ground station without
//! firmware. It answers like PX4 or ArduCopter on a Holybro X500: the parameters are the defaults of that frame,
//! the modes and commands are those of the firmware. It flies with limited acceleration, at the speeds of its
//! parameters (WPNAV_*, LAND_SPEED, RTL_ALT; MPC_*, RTL_RETURN_ALT), and its battery drains. With RTCM corrections
//! (GPS_RTCM_DATA), its GPS goes to RTK float and then to RTK fixed.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{self as apm, MavCmd, MavMessage, MavParamType};
use mavlink::{MavConnection, Message};

use crate::ntrip;
use crate::scenario::{METERS_PER_DEG, Placement};

const GRAVITY: f64 = 9.81;
/// Without corrections for this time, the GPS goes back to a 3D fix.
const RTCM_TIMEOUT: Duration = Duration::from_secs(5);
/// A vehicle that is armed on the ground disarms after this time, as ArduPilot does with DISARM_DELAY.
const DISARM_DELAY: Duration = Duration::from_secs(10);

type Params = (&'static [(&'static str, i32)], &'static [(&'static str, f32)]);

/// Holybro X500 V2 (airframe 4019), Pixhawk 6C, 4S battery with PM02, PX4 1.15.
const PX4_X500: Params = (
    &[
        ("SYS_AUTOSTART", 4019),
        ("MAV_TYPE", 2),
        ("CA_AIRFRAME", 0),
        ("CA_ROTOR_COUNT", 4),
        ("RC_MAP_FLTMODE", 5),
        ("COM_FLTMODE1", 0),
        ("COM_FLTMODE2", 1),
        ("COM_FLTMODE3", 2),
        ("COM_FLTMODE4", 2),
        ("COM_FLTMODE5", 3),
        ("COM_FLTMODE6", 5),
        ("COM_RC_IN_MODE", 0),
        ("COM_ARM_WO_GPS", 1),
        ("NAV_RCL_ACT", 2),
        ("NAV_DLL_ACT", 0),
        ("COM_LOW_BAT_ACT", 3),
        ("GF_ACTION", 1),
        ("PWM_MAIN_FUNC1", 101),
        ("PWM_MAIN_FUNC2", 102),
        ("PWM_MAIN_FUNC3", 103),
        ("PWM_MAIN_FUNC4", 104),
        ("PWM_MAIN_FUNC5", 0),
        ("PWM_MAIN_FUNC6", 0),
        ("PWM_MAIN_MIN1", 1100),
        ("PWM_MAIN_MAX1", 1900),
        ("PWM_MAIN_DIS1", 900),
        ("PWM_MAIN_MIN2", 1100),
        ("PWM_MAIN_MAX2", 1900),
        ("PWM_MAIN_DIS2", 900),
        ("PWM_MAIN_MIN3", 1100),
        ("PWM_MAIN_MAX3", 1900),
        ("PWM_MAIN_DIS3", 900),
        ("PWM_MAIN_MIN4", 1100),
        ("PWM_MAIN_MAX4", 1900),
        ("PWM_MAIN_DIS4", 900),
        ("BAT1_SOURCE", 0),
        ("BAT1_N_CELLS", 4),
        ("GPS_1_CONFIG", 201),
        ("GPS_1_PROTOCOL", 1),
        ("EKF2_GPS_CTRL", 7),
        ("SDLOG_PROFILE", 1),
    ],
    &[
        ("CA_ROTOR0_PX", 0.175),
        ("CA_ROTOR0_PY", 0.175),
        ("CA_ROTOR0_KM", 0.05),
        ("CA_ROTOR1_PX", -0.175),
        ("CA_ROTOR1_PY", -0.175),
        ("CA_ROTOR1_KM", 0.05),
        ("CA_ROTOR2_PX", 0.175),
        ("CA_ROTOR2_PY", -0.175),
        ("CA_ROTOR2_KM", -0.05),
        ("CA_ROTOR3_PX", -0.175),
        ("CA_ROTOR3_PY", 0.175),
        ("CA_ROTOR3_KM", -0.05),
        ("BAT_LOW_THR", 0.15),
        ("BAT_CRIT_THR", 0.07),
        ("BAT_EMERGEN_THR", 0.05),
        ("BAT1_CAPACITY", 5000.0),
        ("BAT1_V_CHARGED", 4.2),
        ("BAT1_V_EMPTY", 3.5),
        ("BAT1_V_DIV", 18.1),
        ("BAT1_A_PER_V", 36.4),
        ("RTL_RETURN_ALT", 30.0),
        ("RTL_DESCEND_ALT", 10.0),
        ("GF_MAX_HOR_DIST", 500.0),
        ("GF_MAX_VER_DIST", 120.0),
        ("MIS_TAKEOFF_ALT", 2.5),
        ("MPC_XY_CRUISE", 8.0),
        ("MPC_XY_VEL_MAX", 12.0),
        ("MPC_Z_VEL_MAX_UP", 3.0),
        ("MPC_Z_VEL_MAX_DN", 1.5),
        ("MPC_TKO_SPEED", 1.5),
        ("MPC_LAND_SPEED", 0.7),
        ("MPC_THR_HOVER", 0.35),
        ("MC_ROLL_P", 6.5),
        ("MC_PITCH_P", 6.5),
        ("MC_YAW_P", 2.8),
        ("MC_ROLLRATE_P", 0.14),
        ("MC_ROLLRATE_I", 0.2),
        ("MC_ROLLRATE_D", 0.003),
        ("MC_PITCHRATE_P", 0.14),
        ("MC_PITCHRATE_I", 0.2),
        ("MC_PITCHRATE_D", 0.003),
        ("MC_YAWRATE_P", 0.2),
        ("MC_YAWRATE_I", 0.1),
        ("IMU_GYRO_CUTOFF", 40.0),
    ],
);

/// Holybro X500 V2, Pixhawk 6C, 4S battery with PM02, ArduCopter 4.5.
const ARDUPILOT_X500: Params = (
    &[
        ("FORMAT_VERSION", 120),
        ("SYSID_MYGCS", 255),
        ("FRAME_CLASS", 1),
        ("FRAME_TYPE", 1),
        ("FLTMODE_CH", 5),
        ("FLTMODE1", 0),
        ("FLTMODE2", 2),
        ("FLTMODE3", 5),
        ("FLTMODE4", 6),
        ("FLTMODE5", 3),
        ("FLTMODE6", 9),
        ("ARMING_CHECK", 1),
        ("FS_THR_ENABLE", 1),
        ("FS_THR_VALUE", 975),
        ("FS_GCS_ENABLE", 0),
        ("FS_EKF_ACTION", 1),
        ("BATT_MONITOR", 4),
        ("BATT_CAPACITY", 5000),
        ("BATT_FS_LOW_ACT", 2),
        ("BATT_FS_CRT_ACT", 1),
        ("RTL_ALT", 1500),
        ("RTL_LOIT_TIME", 5000),
        ("LAND_SPEED", 50),
        ("WPNAV_SPEED", 800),
        ("WPNAV_SPEED_UP", 300),
        ("WPNAV_SPEED_DN", 150),
        ("WPNAV_RADIUS", 200),
        ("WPNAV_ACCEL", 250),
        ("PILOT_SPEED_UP", 250),
        ("ANGLE_MAX", 3000),
        ("MOT_PWM_TYPE", 0),
        ("MOT_PWM_MIN", 1000),
        ("MOT_PWM_MAX", 2000),
        ("SERVO1_FUNCTION", 33),
        ("SERVO2_FUNCTION", 34),
        ("SERVO3_FUNCTION", 35),
        ("SERVO4_FUNCTION", 36),
        ("GPS_TYPE", 1),
        ("GPS_AUTO_CONFIG", 1),
        ("COMPASS_USE", 1),
        ("COMPASS_AUTODEC", 1),
        ("FENCE_ENABLE", 0),
        ("FENCE_ACTION", 1),
        ("FENCE_ALT_MAX", 100),
        ("FENCE_RADIUS", 300),
        ("ESC_CALIBRATION", 0),
        ("LOG_BITMASK", 176_126),
    ],
    &[
        ("BATT_LOW_VOLT", 14.4),
        ("BATT_CRT_VOLT", 13.6),
        ("BATT_VOLT_MULT", 18.0),
        ("BATT_AMP_PERVLT", 36.4),
        ("MOT_SPIN_ARM", 0.1),
        ("MOT_SPIN_MIN", 0.15),
        ("MOT_THST_HOVER", 0.35),
        ("MOT_THST_EXPO", 0.65),
        ("MOT_BAT_VOLT_MAX", 16.8),
        ("MOT_BAT_VOLT_MIN", 13.2),
        ("INS_GYRO_FILTER", 40.0),
        ("INS_ACCEL_FILTER", 20.0),
        ("ATC_ANG_RLL_P", 4.5),
        ("ATC_ANG_PIT_P", 4.5),
        ("ATC_ANG_YAW_P", 4.5),
        ("ATC_RAT_RLL_P", 0.135),
        ("ATC_RAT_RLL_I", 0.135),
        ("ATC_RAT_RLL_D", 0.0036),
        ("ATC_RAT_PIT_P", 0.135),
        ("ATC_RAT_PIT_I", 0.135),
        ("ATC_RAT_PIT_D", 0.0036),
        ("ATC_RAT_YAW_P", 0.18),
        ("ATC_RAT_YAW_I", 0.018),
    ],
);

struct Sim {
    ardupilot: bool,
    armed: bool,
    custom_mode: u32,
    pos: (f64, f64),
    /// Metres per second east and north, and up.
    vel: (f64, f64),
    climb: f32,
    /// Roll and pitch in radians, and their rates.
    tilt: (f32, f32),
    tilt_rate: (f32, f32),
    /// Where the vehicle stands at the start: its home and its return point.
    home: (f64, f64),
    home_amsl: f32,
    alt: f32,
    target: Option<(f64, f64, f32)>,
    /// The targets after `target`, outside of a mission: for example the climb, the return and the landing of RTL.
    route: VecDeque<(f64, f64, f32)>,
    heading: f32,
    params: Vec<(String, f32, MavParamType)>,
    mission: Vec<apm::MISSION_ITEM_INT_DATA>,
    fence: Vec<apm::MISSION_ITEM_INT_DATA>,
    rally: Vec<apm::MISSION_ITEM_INT_DATA>,
    /// (list, item count) of the upload in progress.
    mission_upload: Option<(apm::MavMissionType, u16)>,
    mission_index: Option<usize>,
    /// Calibration messages, sent one per second.
    cal_script: VecDeque<MavMessage>,
    /// GPS_RTCM_DATA fragments being joined: (sequence, bytes).
    rtcm: (u8, Vec<u8>),
    /// The first and the last valid RTCM frame of the current corrections.
    corrections: Option<(Instant, Instant)>,
    /// Battery: the charge used, the current in amperes, and whether the low battery warning was given.
    used_mah: f64,
    current: f64,
    battery_low: bool,
    /// Since when the vehicle is armed on the ground without a target.
    idle_since: Option<Instant>,
    /// A camera driver in the autopilot, as ArduPilot has one.
    photos: i32,
    recording_since: Option<Instant>,
    gimbal: (f32, f32),
    /// Commanded ground speed (DO_CHANGE_SPEED).
    speed: f64,
    /// End of the hold time at the current waypoint.
    hold_until: Option<Instant>,
}

impl Sim {
    fn new(ardupilot: bool, sysid: u32) -> Self {
        let (ints, floats) = if ardupilot { ARDUPILOT_X500 } else { PX4_X500 };
        let int = MavParamType::MAV_PARAM_TYPE_INT32;
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        let id = if ardupilot { "SYSID_THISMAV" } else { "MAV_SYS_ID" };
        let mut params: Vec<(String, f32, MavParamType)> = vec![(id.into(), sysid as f32, int)];
        params.extend(ints.iter().map(|(n, v)| (n.to_string(), *v as f32, int)));
        params.extend(floats.iter().map(|(n, v)| (n.to_string(), *v, real)));
        for ch in 1..=8 {
            for (suffix, value) in [("MIN", 1000.0), ("MAX", 2000.0), ("TRIM", 1500.0)] {
                params.push((format!("RC{ch}_{suffix}"), value, real));
            }
        }
        let mut sim = Self {
            photos: 0,
            recording_since: None,
            gimbal: (0.0, 0.0),
            speed: 0.0,
            hold_until: None,
            ardupilot,
            armed: false,
            custom_mode: if ardupilot { 5 } else { 3 << 16 },
            pos: (0.0, 0.0),
            vel: (0.0, 0.0),
            climb: 0.0,
            tilt: (0.0, 0.0),
            tilt_rate: (0.0, 0.0),
            home: (0.0, 0.0),
            home_amsl: 0.0,
            alt: 0.0,
            target: None,
            route: VecDeque::new(),
            heading: 0.0,
            params,
            mission: Vec::new(),
            fence: Vec::new(),
            rally: Vec::new(),
            mission_upload: None,
            mission_index: None,
            cal_script: VecDeque::new(),
            rtcm: (0, Vec::new()),
            corrections: None,
            used_mah: 0.0,
            current: 0.0,
            battery_low: false,
            idle_since: None,
        };
        sim.speed = sim.limits().speed;
        sim
    }

    fn param(&self, name: &str) -> Option<f32> {
        self.params.iter().find(|p| p.0 == name).map(|p| p.1)
    }

    /// Sets a parameter from a file. A name that the vehicle does not have is added as a float.
    fn set_param(&mut self, name: &str, value: f32) {
        match self.params.iter_mut().find(|p| p.0 == name) {
            Some(p) => p.1 = value,
            None => self
                .params
                .push((name.into(), value, MavParamType::MAV_PARAM_TYPE_REAL32)),
        }
    }

    /// The flight limits from the parameters, in metres and seconds.
    fn limits(&self) -> Limits {
        let p = |name: &str, scale: f32, default: f32| self.param(name).map_or(default, |v| v * scale) as f64;
        if self.ardupilot {
            Limits {
                speed: p("WPNAV_SPEED", 0.01, 8.0),
                up: p("WPNAV_SPEED_UP", 0.01, 3.0),
                down: p("WPNAV_SPEED_DN", 0.01, 1.5),
                land: p("LAND_SPEED", 0.01, 0.5),
                accel: p("WPNAV_ACCEL", 0.01, 2.5),
                rtl_alt: p("RTL_ALT", 0.01, 15.0),
                takeoff_alt: 2.5,
            }
        } else {
            Limits {
                speed: p("MPC_XY_CRUISE", 1.0, 5.0),
                up: p("MPC_Z_VEL_MAX_UP", 1.0, 3.0),
                down: p("MPC_Z_VEL_MAX_DN", 1.0, 1.5),
                land: p("MPC_LAND_SPEED", 1.0, 0.7),
                accel: 3.0,
                rtl_alt: p("RTL_RETURN_ALT", 1.0, 60.0),
                takeoff_alt: p("MIS_TAKEOFF_ALT", 1.0, 2.5),
            }
        }
    }

    /// Flies to the first point of `route`, then to the others. It ends a mission.
    fn go(&mut self, route: impl IntoIterator<Item = (f64, f64, f32)>) {
        self.route = route.into_iter().collect();
        self.target = self.route.pop_front();
        self.mission_index = None;
        self.hold_until = None;
    }

    /// Climbs to the return altitude, flies home and lands.
    fn return_home(&mut self) {
        let alt = self.alt.max(self.limits().rtl_alt as f32);
        let (lat, lon) = self.home;
        self.go([(self.pos.0, self.pos.1, alt), (lat, lon, alt), (lat, lon, 0.0)]);
    }

    fn land(&mut self) {
        self.go([(self.pos.0, self.pos.1, 0.0)]);
    }

    fn start_mission(&mut self) {
        // Auto on ArduCopter, Mission on PX4.
        self.custom_mode = if self.ardupilot { COPTER_AUTO } else { px4_mode(4, 4) };
        self.speed = self.limits().speed;
        self.route.clear();
        self.enter(usize::from(self.ardupilot));
    }

    /// Does what the firmware does when it enters the current mode. Returns false when the mode is not possible.
    fn enter_mode(&mut self) -> bool {
        let m = self.custom_mode;
        let action = if self.ardupilot {
            match m {
                COPTER_RTL | 21 | 27 => Action::Return,
                COPTER_LAND => Action::Land,
                COPTER_AUTO => Action::Mission,
                _ => Action::Hold,
            }
        } else {
            match ((m >> 16) & 0xff, m >> 24) {
                (4, 5) => Action::Return,
                (4, 6) => Action::Land,
                (4, 4) => Action::Mission,
                (4, 2) => Action::Takeoff,
                _ => Action::Hold,
            }
        };
        match action {
            Action::Mission if self.mission.len() <= usize::from(self.ardupilot) => return false,
            Action::Mission if self.armed => self.start_mission(),
            Action::Mission => {}
            Action::Return if self.alt > 0.2 => self.return_home(),
            Action::Land if self.alt > 0.2 => self.land(),
            Action::Takeoff if self.armed => {
                let alt = self.limits().takeoff_alt as f32;
                self.go([(self.pos.0, self.pos.1, alt)]);
            }
            _ => self.go([]),
        }
        true
    }

    fn set_mode(&mut self, mode: u32) -> bool {
        if mode == self.custom_mode {
            return true;
        }
        let old = self.custom_mode;
        self.custom_mode = mode;
        let ok = self.enter_mode();
        if !ok {
            self.custom_mode = old;
        }
        ok
    }

    /// GPS fix, horizontal and vertical accuracy in millimetres. Corrections give DGPS, after 2 s RTK float, after
    /// 10 s RTK fixed.
    fn gps(&self, now: Instant) -> (apm::GpsFixType, u32, u32) {
        use apm::GpsFixType::*;
        match self.corrections {
            Some((since, last)) if now - last < RTCM_TIMEOUT => match (now - since).as_secs() {
                10.. => (GPS_FIX_TYPE_RTK_FIXED, 14, 20),
                2.. => (GPS_FIX_TYPE_RTK_FLOAT, 250, 400),
                _ => (GPS_FIX_TYPE_DGPS, 600, 900),
            },
            _ => (GPS_FIX_TYPE_3D_FIX, 900, 1400),
        }
    }

    fn rtcm_received(&mut self, data: &[u8]) {
        if ntrip::frame_types(data).is_empty() {
            return;
        }
        let now = Instant::now();
        let since = match self.corrections {
            Some((since, last)) if now - last < RTCM_TIMEOUT => since,
            _ => now,
        };
        self.corrections = Some((since, now));
    }

    fn accel_position(&self, pos: f32) -> MavMessage {
        MavMessage::COMMAND_LONG(apm::COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            param1: pos,
            target_system: 255,
            target_component: 190,
            ..Default::default()
        })
    }

    /// Queues what the real firmware reports while calibrating.
    fn start_calibration(&mut self, c: &apm::COMMAND_LONG_DATA) {
        let accel = c.param5 == 1.0;
        if self.ardupilot {
            if accel {
                self.cal_script
                    .push_back(self.text("Place vehicle level and press any key."));
                self.cal_script.push_back(self.accel_position(1.0));
            }
            return;
        }
        if c.param7 == 1.0 {
            for text in [
                "[cal] calibration started: 2 esc",
                "[cal] Connect battery now",
                "[cal] Battery connected",
                "[cal] calibration done: esc",
            ] {
                self.cal_script.push_back(self.text(text));
            }
            return;
        }
        let sensor = if accel {
            "accel"
        } else if c.param2 == 1.0 {
            "mag"
        } else {
            "gyro"
        };
        let mut script = vec![format!("[cal] calibration started: 2 {sensor}")];
        if accel || sensor == "mag" {
            script.push("[cal] pending: back front left right up down".into());
            for (i, side) in ["down", "left", "right"].iter().enumerate() {
                script.push(format!("[cal] {side} orientation detected"));
                script.push(format!("[cal] progress {}", (i + 1) * 16));
                script.push(format!("[cal] {side} side done, rotate to a different side"));
            }
        } else {
            script.push("[cal] progress 50".into());
            script.push(format!("[cal] calibration done: {sensor}"));
        }
        for text in script {
            self.cal_script.push_back(self.text(&text));
        }
    }

    fn wire_value(&self, i: usize) -> f32 {
        let (_, v, t) = &self.params[i];
        if !self.ardupilot && *t == MavParamType::MAV_PARAM_TYPE_INT32 {
            f32::from_bits(*v as i32 as u32)
        } else {
            *v
        }
    }

    fn param_value(&self, i: usize) -> MavMessage {
        let (name, _, ptype) = &self.params[i];
        MavMessage::PARAM_VALUE(apm::PARAM_VALUE_DATA {
            param_value: self.wire_value(i),
            param_count: self.params.len() as u16,
            param_index: i as u16,
            param_id: name.as_str().into(),
            param_type: *ptype,
        })
    }

    fn text(&self, text: &str) -> MavMessage {
        status(apm::MavSeverity::MAV_SEVERITY_INFO, text)
    }

    fn warning(&self, text: &str) -> MavMessage {
        status(apm::MavSeverity::MAV_SEVERITY_WARNING, text)
    }

    fn list(&mut self, kind: apm::MavMissionType) -> &mut Vec<apm::MISSION_ITEM_INT_DATA> {
        match kind {
            apm::MavMissionType::MAV_MISSION_TYPE_FENCE => &mut self.fence,
            apm::MavMissionType::MAV_MISSION_TYPE_RALLY => &mut self.rally,
            _ => &mut self.mission,
        }
    }

    /// Goes to mission item `i`. Items that do not go to a place (command 100 and more) take effect at once; of them,
    /// only a speed change has an effect here. The next navigation item becomes the target.
    fn enter(&mut self, mut i: usize) {
        while let Some(item) = self.mission.get(i).filter(|it| it.command as u32 >= 100) {
            if item.command == MavCmd::MAV_CMD_DO_CHANGE_SPEED && item.param2 > 0.0 {
                self.speed = item.param2 as f64;
            }
            i += 1;
        }
        if self
            .mission
            .get(i)
            .is_some_and(|it| it.command == MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH)
        {
            self.return_home();
            return;
        }
        self.route.clear();
        self.mission_index = (i < self.mission.len()).then_some(i);
        self.target = self.mission_target(i);
        self.hold_until = None;
    }

    fn mission_target(&self, i: usize) -> Option<(f64, f64, f32)> {
        let item = self.mission.get(i)?;
        let (lat, lon) = if item.x == 0 && item.y == 0 {
            self.pos
        } else {
            (item.x as f64 / 1e7, item.y as f64 / 1e7)
        };
        let alt = if item.command == MavCmd::MAV_CMD_NAV_LAND {
            0.0
        } else {
            item.z
        };
        Some((lat, lon, alt))
    }

    fn handle(&mut self, msg: MavMessage) -> Vec<MavMessage> {
        let mut out = Vec::new();
        let ack = |command, result| {
            MavMessage::COMMAND_ACK(apm::COMMAND_ACK_DATA {
                command,
                result,
                ..Default::default()
            })
        };
        match msg {
            MavMessage::GPS_RTCM_DATA(d) => {
                let chunk = &d.data[..(d.len as usize).min(180)];
                let (fragmented, fragment, sequence) = (d.flags & 1 == 1, (d.flags >> 1) & 3, d.flags >> 3);
                if !fragmented {
                    self.rtcm_received(chunk);
                } else {
                    if fragment == 0 || self.rtcm.0 != sequence {
                        self.rtcm = (sequence, Vec::new());
                    }
                    self.rtcm.1.extend_from_slice(chunk);
                    if chunk.len() < 180 || fragment == 3 {
                        let joined = std::mem::take(&mut self.rtcm.1);
                        self.rtcm_received(&joined);
                    }
                }
            }
            MavMessage::LOG_REQUEST_LIST(_) => {
                for (i, size) in LOG_SIZES.iter().enumerate() {
                    out.push(MavMessage::LOG_ENTRY(apm::LOG_ENTRY_DATA {
                        time_utc: 1_796_200_000 + i as u32 * 3600,
                        size: *size,
                        id: i as u16 + 1,
                        num_logs: LOG_SIZES.len() as u16,
                        last_log_num: LOG_SIZES.len() as u16,
                    }));
                }
            }
            MavMessage::LOG_REQUEST_DATA(r) => {
                let Some(&size) = r.id.checked_sub(1).and_then(|i| LOG_SIZES.get(i as usize)) else {
                    return out;
                };
                let end = (r.ofs as u64 + r.count as u64).min(size as u64) as u32;
                for ofs in (r.ofs..end).step_by(90) {
                    let count = (end - ofs).min(90);
                    let mut data = [0u8; 90];
                    for (k, b) in data.iter_mut().take(count as usize).enumerate() {
                        *b = ((ofs as usize + k) * 7 + r.id as usize) as u8;
                    }
                    out.push(MavMessage::LOG_DATA(apm::LOG_DATA_DATA {
                        ofs,
                        id: r.id,
                        count: count as u8,
                        data,
                    }));
                }
            }
            MavMessage::PARAM_REQUEST_LIST(_) => out.extend((0..self.params.len()).map(|i| self.param_value(i))),
            MavMessage::PARAM_REQUEST_READ(r) => {
                // An index of -1 asks by name.
                let name = r.param_id.to_str().unwrap_or_default();
                let i = usize::try_from(r.param_index)
                    .ok()
                    .or_else(|| self.params.iter().position(|(n, _, _)| n == name));
                if let Some(i) = i.filter(|i| *i < self.params.len()) {
                    out.push(self.param_value(i));
                }
            }
            MavMessage::PARAM_SET(s) => {
                let name = s.param_id.to_str().unwrap_or_default();
                if let Some(i) = self.params.iter().position(|(n, _, _)| n == name) {
                    // PX4 sends an integer as its bytes in the float. The sender tells the type.
                    let bytewise = !self.ardupilot && s.param_type == MavParamType::MAV_PARAM_TYPE_INT32;
                    self.params[i].1 = if bytewise {
                        s.param_value.to_bits() as i32 as f32
                    } else {
                        s.param_value
                    };
                    out.push(self.param_value(i));
                }
            }
            MavMessage::MISSION_COUNT(c) => {
                *self.list(c.mission_type) = Vec::with_capacity(c.count as usize);
                if c.count == 0 {
                    self.mission_upload = None;
                    out.push(mission_ack(c.mission_type));
                } else {
                    self.mission_upload = Some((c.mission_type, c.count));
                    out.push(mission_request(0, c.mission_type));
                }
            }
            // A repeated item (a resend after a lost request) is not stored twice.
            MavMessage::MISSION_ITEM_INT(item)
                if self
                    .mission_upload
                    .is_some_and(|(k, _)| k == item.mission_type && item.seq as usize == self.list(k).len()) =>
            {
                let (kind, count) = self.mission_upload.unwrap_or_default();
                let list = self.list(kind);
                list.push(item);
                let seq = list.len() as u16;
                if seq == count {
                    self.mission_upload = None;
                    out.push(mission_ack(kind));
                    out.push(self.text(&format!("{kind:?} received: {count} items")));
                } else {
                    out.push(mission_request(seq, kind));
                }
            }
            MavMessage::MISSION_REQUEST_LIST(r) => {
                out.push(MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
                    count: self.list(r.mission_type).len() as u16,
                    target_system: 255,
                    target_component: 190,
                    mission_type: r.mission_type,
                    ..Default::default()
                }));
            }
            MavMessage::MISSION_REQUEST_INT(r) => {
                if let Some(item) = self.list(r.mission_type).get(r.seq as usize) {
                    out.push(MavMessage::MISSION_ITEM_INT(item.clone()));
                }
            }
            MavMessage::MISSION_CLEAR_ALL(c) => {
                self.list(c.mission_type).clear();
                out.push(mission_ack(c.mission_type));
            }
            MavMessage::COMMAND_LONG(c) => {
                let result = match c.command {
                    // ArduCopter arms only in a mode that a pilot can fly.
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
                        if c.param1 > 0.5
                            && self.ardupilot
                            && matches!(self.custom_mode, COPTER_AUTO | COPTER_RTL | COPTER_LAND | 21 | 27) =>
                    {
                        out.push(self.warning("Arm: Mode not armable"));
                        apm::MavResult::MAV_RESULT_FAILED
                    }
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
                        self.armed = c.param1 > 0.5;
                        self.idle_since = None;
                        out.push(self.text(if self.armed { "Armed" } else { "Disarmed" }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_SET_MODE => {
                        let mode = if self.ardupilot {
                            c.param2 as u32
                        } else {
                            px4_mode(c.param2 as u32, c.param3 as u32)
                        };
                        if self.set_mode(mode) {
                            apm::MavResult::MAV_RESULT_ACCEPTED
                        } else {
                            apm::MavResult::MAV_RESULT_FAILED
                        }
                    }
                    // ArduCopter takes off only in Guided.
                    MavCmd::MAV_CMD_NAV_TAKEOFF if self.ardupilot && self.custom_mode != COPTER_GUIDED => {
                        apm::MavResult::MAV_RESULT_FAILED
                    }
                    MavCmd::MAV_CMD_NAV_TAKEOFF if self.armed => {
                        // PX4 gets an altitude above mean sea level, or NaN for MIS_TAKEOFF_ALT.
                        let alt = match (self.ardupilot, c.param7.is_finite()) {
                            (true, _) => c.param7,
                            (false, true) => c.param7 - self.home_amsl,
                            (false, false) => self.limits().takeoff_alt as f32,
                        };
                        if !self.ardupilot {
                            self.custom_mode = px4_mode(4, 2);
                        }
                        self.go([(self.pos.0, self.pos.1, alt)]);
                        out.push(self.text(&format!("Taking off to {alt:.0} m")));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_NAV_LAND => {
                        self.custom_mode = if self.ardupilot { COPTER_LAND } else { px4_mode(4, 6) };
                        self.land();
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                        self.custom_mode = if self.ardupilot { COPTER_RTL } else { px4_mode(4, 5) };
                        self.return_home();
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_MISSION_START if self.armed && self.mission.len() > usize::from(self.ardupilot) => {
                        self.start_mission();
                        out.push(self.text("Mission started"));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_CHANGE_SPEED if c.param2 > 0.0 => {
                        self.speed = c.param2 as f64;
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION if !self.armed => {
                        self.start_calibration(&c);
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_MOTOR_TEST if !self.armed => {
                        out.push(self.text(&format!("Motor {} at {:.0} %", c.param1, c.param3)));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_IMAGE_START_CAPTURE => {
                        self.photos += 1;
                        out.push(self.text("Photo taken"));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_VIDEO_START_CAPTURE | MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE => {
                        let started = c.command == MavCmd::MAV_CMD_VIDEO_START_CAPTURE;
                        self.recording_since = started.then(Instant::now);
                        out.push(self.text(if started { "Recording" } else { "Recording stopped" }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_REQUEST_MESSAGE if c.param1 == 259.0 => {
                        let text = |s: &str| {
                            let mut b = [0u8; 32];
                            b[..s.len()].copy_from_slice(s.as_bytes());
                            b
                        };
                        out.push(MavMessage::CAMERA_INFORMATION(apm::CAMERA_INFORMATION_DATA {
                            vendor_name: text("Sim"),
                            model_name: text("Cam 4K"),
                            ..Default::default()
                        }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_REQUEST_MESSAGE if c.param1 == 262.0 => {
                        out.push(MavMessage::CAMERA_CAPTURE_STATUS(apm::CAMERA_CAPTURE_STATUS_DATA {
                            video_status: u8::from(self.recording_since.is_some()),
                            recording_time_ms: self.recording_since.map_or(0, |t| t.elapsed().as_millis() as u32),
                            available_capacity: 30_000.0,
                            image_count: self.photos,
                            ..Default::default()
                        }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW => {
                        self.gimbal = (c.param1, c.param2);
                        out.push(self.text(&format!("Gimbal pitch {:.0}°, yaw {:.0}°", c.param1, c.param2)));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                        let next = c.param1 + 1.0;
                        let msg = if next > 6.0 {
                            self.accel_position(16_777_215.0)
                        } else {
                            self.accel_position(next)
                        };
                        self.cal_script.push_back(msg);
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    _ => apm::MavResult::MAV_RESULT_DENIED,
                };
                out.push(ack(c.command, result));
            }
            _ => {}
        }
        out
    }

    /// Moves the vehicle by `dt` seconds: towards the target with limited acceleration, slower near it so that it
    /// stops there. Drains the battery.
    fn step(&mut self, dt: f64, now: Instant) -> Vec<MavMessage> {
        if dt <= 0.0 {
            return Vec::new();
        }
        let mut out = self.battery(dt);
        let l = self.limits();
        let cos_lat = self.pos.0.to_radians().cos();
        if !self.armed {
            // Disarmed in the air: it falls.
            self.target = None;
            self.route.clear();
            self.vel = (0.0, 0.0);
            self.climb = if self.alt > 0.0 {
                self.climb - (GRAVITY * dt) as f32
            } else {
                0.0
            };
            self.alt = (self.alt + self.climb * dt as f32).max(0.0);
            self.tilt = (0.0, 0.0);
            return out;
        }
        let (want, dz, dist) = match self.target {
            Some((lat, lon, alt)) => {
                let (dn, de) = (
                    (lat - self.pos.0) * METERS_PER_DEG,
                    (lon - self.pos.1) * METERS_PER_DEG * cos_lat,
                );
                let dist = dn.hypot(de);
                let speed = self.speed.min((2.0 * l.accel * dist).sqrt());
                let want = if dist > 0.01 {
                    (de / dist * speed, dn / dist * speed)
                } else {
                    (0.0, 0.0)
                };
                (want, alt - self.alt, dist)
            }
            None => ((0.0, 0.0), 0.0, 0.0),
        };
        let old = self.vel;
        let (ae, an) = (want.0 - old.0, want.1 - old.1);
        let change = ae.hypot(an);
        let limit = (l.accel * dt).min(change);
        if change > 0.0 {
            self.vel = (old.0 + ae / change * limit, old.1 + an / change * limit);
        }
        self.pos.0 += self.vel.1 * dt / METERS_PER_DEG;
        self.pos.1 += self.vel.0 * dt / (METERS_PER_DEG * cos_lat);
        let ground_speed = self.vel.0.hypot(self.vel.1);
        if ground_speed > 1.0 {
            self.heading = self.vel.0.atan2(self.vel.1).to_degrees().rem_euclid(360.0) as f32;
        }
        let rate = if dz > 0.0 {
            l.up
        } else if self.alt < 10.0 {
            l.land
        } else {
            l.down
        } as f32;
        let dz_step = (rate * dt as f32).min(dz.abs());
        self.alt += dz.signum() * dz_step;
        self.climb = dz.signum() * dz_step / dt as f32;

        // Tilt: the acceleration and the drag at speed (about 10° at 8 m/s), in the body axes, filtered.
        let force = |i: usize| {
            let (a, v) = if i == 0 {
                ((self.vel.0 - old.0) / dt, self.vel.0)
            } else {
                ((self.vel.1 - old.1) / dt, self.vel.1)
            };
            a + 0.22 * v
        };
        let (fe, fn_) = (force(0), force(1));
        let h = (self.heading as f64).to_radians();
        let forward = fn_ * h.cos() + fe * h.sin();
        let right = -fn_ * h.sin() + fe * h.cos();
        let wanted = ((right / GRAVITY).atan() as f32, (-forward / GRAVITY).atan() as f32);
        let k = (dt * 8.0).min(1.0) as f32;
        let tilt = (
            self.tilt.0 + (wanted.0 - self.tilt.0) * k,
            self.tilt.1 + (wanted.1 - self.tilt.1) * k,
        );
        self.tilt_rate = ((tilt.0 - self.tilt.0) / dt as f32, (tilt.1 - self.tilt.1) / dt as f32);
        self.tilt = tilt;

        if self.target.is_none() || dist > 0.5 || dz.abs() >= 0.2 || ground_speed > 0.5 {
            if self.target.is_none() && self.alt < 0.2 {
                // Armed on the ground without a task: it disarms after a time.
                let since = *self.idle_since.get_or_insert(now);
                if now - since > DISARM_DELAY {
                    self.armed = false;
                    self.idle_since = None;
                    out.push(self.text("Disarming motors"));
                }
            }
            return out;
        }
        self.idle_since = None;
        let finished = match self.mission_index {
            Some(i) if i + 1 < self.mission.len() => {
                let item = &self.mission[i];
                let holds = matches!(
                    item.command,
                    MavCmd::MAV_CMD_NAV_WAYPOINT | MavCmd::MAV_CMD_NAV_LOITER_TIME
                );
                if holds && item.param1 > 0.0 {
                    let until = *self
                        .hold_until
                        .get_or_insert(now + Duration::from_secs_f32(item.param1));
                    if now < until {
                        return out;
                    }
                }
                self.enter(i + 1);
                false
            }
            Some(_) => {
                self.mission_index = None;
                true
            }
            None => match self.route.pop_front() {
                Some(next) => {
                    self.target = Some(next);
                    false
                }
                None => true,
            },
        };
        if finished {
            self.target = None;
            if !self.ardupilot && self.custom_mode == px4_mode(4, 2) {
                self.custom_mode = px4_mode(4, 3); // after the takeoff, PX4 holds
            }
            if self.alt < 0.2 {
                self.armed = false;
                out.push(self.text("Landed, disarmed"));
            }
        }
        out
    }

    /// The battery of the X500: 4S, the capacity of the parameters, 22 A in flight, 20 mΩ. Below the low voltage,
    /// ArduCopter warns and returns (BATT_FS_LOW_ACT 2). Below the low level, PX4 warns.
    fn battery(&mut self, dt: f64) -> Vec<MavMessage> {
        self.current = match (self.armed, self.alt > 0.2) {
            (false, _) => 0.4,
            (true, false) => 3.0,
            (true, true) => 22.0 + 0.3 * self.vel.0.hypot(self.vel.1),
        };
        self.used_mah += self.current * dt / 3.6;
        if self.battery_low || !self.armed {
            return Vec::new();
        }
        let low = if self.ardupilot {
            self.voltage() < self.param("BATT_LOW_VOLT").unwrap_or(14.4)
        } else {
            self.remaining() < self.param("BAT_LOW_THR").unwrap_or(0.15) * 100.0
        };
        if !low {
            return Vec::new();
        }
        self.battery_low = true;
        let used = self.used_mah.min(self.capacity());
        if !self.ardupilot {
            return vec![self.warning("Low battery level! Return advised")];
        }
        let text = format!("Battery 1 is low {:.2}V used {used:.0} mAh", self.voltage());
        let mut out = vec![self.warning(&text)];
        if self.param("BATT_FS_LOW_ACT") == Some(2.0) && self.alt > 0.2 {
            self.custom_mode = COPTER_RTL;
            self.return_home();
            out.push(self.warning("Battery failsafe: RTL"));
        }
        out
    }

    fn capacity(&self) -> f64 {
        self.param(if self.ardupilot {
            "BATT_CAPACITY"
        } else {
            "BAT1_CAPACITY"
        })
        .filter(|c| *c > 0.0)
        .unwrap_or(5000.0) as f64
    }

    /// Per cent of the capacity that is left.
    fn remaining(&self) -> f32 {
        (100.0 * (1.0 - self.used_mah / self.capacity())).clamp(0.0, 100.0) as f32
    }

    /// From 16.8 V full to 13.6 V empty, less the drop at the current.
    fn voltage(&self) -> f32 {
        (16.8 - 3.2 * (1.0 - self.remaining() as f64 / 100.0) - 0.02 * self.current) as f32
    }

    /// Position, attitude and speed, for 10 Hz.
    fn fast_telemetry(&self, boot_ms: u32) -> Vec<MavMessage> {
        let ground_speed = self.vel.0.hypot(self.vel.1) as f32;
        let (roll, pitch) = self.tilt;
        let yaw = self.heading.to_radians();
        vec![
            MavMessage::ATTITUDE(apm::ATTITUDE_DATA {
                time_boot_ms: boot_ms,
                roll,
                pitch,
                yaw,
                rollspeed: self.tilt_rate.0,
                pitchspeed: self.tilt_rate.1,
                yawspeed: 0.0,
            }),
            MavMessage::ATTITUDE_TARGET(apm::ATTITUDE_TARGET_DATA {
                time_boot_ms: boot_ms,
                q: quaternion(roll, pitch, yaw),
                body_roll_rate: self.tilt_rate.0,
                body_pitch_rate: self.tilt_rate.1,
                ..Default::default()
            }),
            MavMessage::GIMBAL_DEVICE_ATTITUDE_STATUS(apm::GIMBAL_DEVICE_ATTITUDE_STATUS_DATA {
                time_boot_ms: boot_ms,
                q: quaternion(0.0, self.gimbal.0.to_radians(), self.gimbal.1.to_radians()),
                ..Default::default()
            }),
            MavMessage::GLOBAL_POSITION_INT(apm::GLOBAL_POSITION_INT_DATA {
                time_boot_ms: boot_ms,
                lat: (self.pos.0 * 1e7) as i32,
                lon: (self.pos.1 * 1e7) as i32,
                alt: ((self.home_amsl + self.alt) * 1000.0) as i32,
                relative_alt: (self.alt * 1000.0) as i32,
                vx: (self.vel.1 * 100.0) as i16,
                vy: (self.vel.0 * 100.0) as i16,
                vz: (-self.climb * 100.0) as i16,
                hdg: (self.heading * 100.0) as u16,
            }),
            MavMessage::VFR_HUD(apm::VFR_HUD_DATA {
                airspeed: ground_speed,
                groundspeed: ground_speed,
                heading: self.heading as i16,
                throttle: if self.alt > 0.2 { 38 } else { 0 },
                alt: self.home_amsl + self.alt,
                climb: self.climb,
            }),
        ]
    }

    /// GPS, battery, RC, traffic and mission state, for 2 Hz.
    fn slow_telemetry(&self, boot_ms: u32, t: f32, now: Instant) -> Vec<MavMessage> {
        let (fix_type, h_acc, v_acc) = self.gps(now);
        let mut out = vec![
            MavMessage::GPS_RAW_INT(apm::GPS_RAW_INT_DATA {
                time_usec: boot_ms as u64 * 1000,
                fix_type,
                lat: (self.pos.0 * 1e7) as i32,
                lon: (self.pos.1 * 1e7) as i32,
                alt: ((self.home_amsl + self.alt) * 1000.0) as i32,
                eph: if h_acc < 100 { 60 } else { 80 },
                epv: 120,
                vel: (self.vel.0.hypot(self.vel.1) * 100.0) as u16,
                cog: (self.heading * 100.0) as u16,
                satellites_visible: 14,
                h_acc,
                v_acc,
                vel_acc: 150,
                hdg_acc: 0,
                ..Default::default()
            }),
            MavMessage::GPS_STATUS(apm::GPS_STATUS_DATA {
                satellites_visible: 14,
                satellite_prn: std::array::from_fn(|i| {
                    [2, 5, 7, 9, 13, 15, 18, 20, 23, 27, 66, 72, 81, 88, 0, 0, 0, 0, 0, 0][i]
                }),
                satellite_used: std::array::from_fn(|i| u8::from(i < 11)),
                satellite_snr: std::array::from_fn(|i| (48 - (i as f32 * 2.5) as u8 + (t as u8 % 3)).max(12)),
                ..Default::default()
            }),
            MavMessage::SYS_STATUS(apm::SYS_STATUS_DATA {
                voltage_battery: (self.voltage() * 1000.0) as u16,
                current_battery: (self.current * 100.0) as i16,
                battery_remaining: self.remaining() as i8,
                ..Default::default()
            }),
            adsb(self.home, self.home_amsl, 0xA1B2C3, "DLH4AB", t * 0.05, 600.0, 120.0),
            adsb(
                self.home,
                self.home_amsl,
                0x3C6544,
                "SWR12",
                t * 0.02 + 2.0,
                2500.0,
                900.0,
            ),
            MavMessage::RC_CHANNELS(apm::RC_CHANNELS_DATA {
                time_boot_ms: boot_ms,
                chan1_raw: (1500.0 + 400.0 * (t * 0.9).sin()) as u16,
                chan2_raw: (1500.0 + 400.0 * (t * 0.6).cos()) as u16,
                chan3_raw: (1100.0 + 300.0 * (t * 0.3).sin().abs()) as u16,
                chan4_raw: 1500,
                chan5_raw: 1550,
                chan6_raw: 1000,
                chan7_raw: 2000,
                chan8_raw: 1500,
                chancount: 8,
                rssi: 200,
                ..Default::default()
            }),
        ];
        if let Some(i) = self.mission_index {
            out.push(MavMessage::MISSION_CURRENT(apm::MISSION_CURRENT_DATA {
                seq: i as u16,
                total: self.mission.len() as u16,
                ..Default::default()
            }));
        }
        out
    }

    fn heartbeat(&self) -> MavMessage {
        let mut base_mode = apm::MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if self.armed {
            base_mode |= apm::MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
        }
        MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
            custom_mode: self.custom_mode,
            mavtype: apm::MavType::MAV_TYPE_QUADROTOR,
            autopilot: if self.ardupilot {
                apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA
            } else {
                apm::MavAutopilot::MAV_AUTOPILOT_PX4
            },
            base_mode,
            system_status: if self.armed {
                apm::MavState::MAV_STATE_ACTIVE
            } else {
                apm::MavState::MAV_STATE_STANDBY
            },
            mavlink_version: 3,
        })
    }
}

const COPTER_AUTO: u32 = 3;
const COPTER_GUIDED: u32 = 4;
const COPTER_RTL: u32 = 6;
const COPTER_LAND: u32 = 9;

const fn px4_mode(main: u32, sub: u32) -> u32 {
    (main << 16) | (sub << 24)
}

struct Limits {
    speed: f64,
    up: f64,
    down: f64,
    land: f64,
    accel: f64,
    rtl_alt: f64,
    takeoff_alt: f64,
}

enum Action {
    Return,
    Land,
    Mission,
    Takeoff,
    Hold,
}

fn status(severity: apm::MavSeverity, text: &str) -> MavMessage {
    MavMessage::STATUSTEXT(apm::STATUSTEXT_DATA {
        severity,
        text: text.into(),
        ..Default::default()
    })
}

/// Roll, pitch and yaw (radians) as a quaternion w, x, y, z.
fn quaternion(roll: f32, pitch: f32, yaw: f32) -> [f32; 4] {
    let ((sr, cr), (sp, cp), (sy, cy)) = ((roll / 2.0).sin_cos(), (pitch / 2.0).sin_cos(), (yaw / 2.0).sin_cos());
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

const LOG_SIZES: [u32; 3] = [40_000, 120_000, 9_000];

/// An aircraft circling home at `radius` metres, `above` metres over home.
fn adsb(home: (f64, f64), amsl: f32, icao: u32, callsign: &str, angle: f32, radius: f64, above: f32) -> MavMessage {
    let (sin, cos) = (angle as f64).sin_cos();
    MavMessage::ADSB_VEHICLE(apm::ADSB_VEHICLE_DATA {
        ICAO_address: icao,
        lat: ((home.0 + radius * cos / METERS_PER_DEG) * 1e7) as i32,
        lon: ((home.1 + radius * sin / (METERS_PER_DEG * home.0.to_radians().cos())) * 1e7) as i32,
        altitude: ((amsl + above) * 1000.0) as i32,
        heading: (((angle.to_degrees() + 90.0).rem_euclid(360.0)) * 100.0) as u16,
        callsign: callsign.into(),
        ..Default::default()
    })
}

/// Runs one vehicle on its own connection until `stop` is set. `params` overwrite the defaults of the frame. `view`
/// gets a copy of the telemetry.
#[allow(clippy::too_many_arguments)]
pub fn run(
    address: &str,
    sysid: u32,
    ardupilot: bool,
    at: Placement,
    params: &[(String, f32)],
    view: Option<std::net::SocketAddr>,
    stop: &AtomicBool,
) -> std::io::Result<()> {
    let conn = mavlink::connect::<MavMessage>(address)?;
    let view = view
        .map(|a| mavlink::connect::<MavMessage>(&format!("udpout:{a}")))
        .transpose()?;
    let mut header = mavlink::MavHeader {
        system_id: sysid,
        component_id: 1,
        sequence: 0,
    };
    let mut sim = Sim::new(ardupilot, sysid);
    for (name, value) in params {
        sim.set_param(name, *value);
    }
    sim.speed = sim.limits().speed;
    sim.pos = (at.lat, at.lon);
    sim.home = sim.pos;
    sim.home_amsl = at.alt_amsl;
    sim.heading = at.heading_deg;

    let start = Instant::now();
    let mut last_tick = start;
    let mut greeted = false;
    // Ticks of 50 ms: commands at 20 Hz, position and attitude at 10 Hz, the rest at 2 Hz and 1 Hz.
    for tick in 0u64.. {
        if stop.load(Ordering::Relaxed) {
            break;
        }
        // The window of OxideSim asks for the mission and home on its own link.
        for link in std::iter::once(&conn).chain(view.as_ref()) {
            while let Ok((_, msg)) = link.try_recv() {
                // The ground station sends to all vehicles; each one answers only its own messages.
                if msg.target_system_id().is_some_and(|t| t != 0 && t as u32 != sysid) {
                    continue;
                }
                for reply in sim.handle(msg) {
                    let _ = link.send(&header, &reply);
                    header.sequence = header.sequence.wrapping_add(1);
                }
            }
        }
        let now = Instant::now();
        let mut out = sim.step((now - last_tick).as_secs_f64(), now);
        last_tick = now;
        let boot_ms = (now - start).as_millis() as u32;
        let t = (now - start).as_secs_f32();
        if tick.is_multiple_of(2) {
            out.extend(sim.fast_telemetry(boot_ms));
        }
        if tick.is_multiple_of(10) {
            out.extend(sim.slow_telemetry(boot_ms, t, now));
        }
        if tick.is_multiple_of(20) {
            out.push(sim.heartbeat());
            if t > 2.0 && !greeted {
                greeted = true;
                let firmware = if ardupilot { "ArduPilot" } else { "PX4" };
                out.push(sim.text(&format!("System {sysid} ready ({firmware})")));
            }
            out.extend(sim.cal_script.pop_front());
            out.push(MavMessage::HOME_POSITION(apm::HOME_POSITION_DATA {
                latitude: (sim.home.0 * 1e7) as i32,
                longitude: (sim.home.1 * 1e7) as i32,
                altitude: (sim.home_amsl * 1000.0) as i32,
                ..Default::default()
            }));
        }
        for msg in out {
            let _ = conn.send(&header, &msg);
            if let Some(view) = &view {
                let _ = view.send(&header, &msg);
            }
            header.sequence = header.sequence.wrapping_add(1);
        }
        std::thread::sleep(Duration::from_millis(50).saturating_sub(now.elapsed()));
    }
    Ok(())
}

fn mission_request(seq: u16, mission_type: apm::MavMissionType) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
        seq,
        target_system: 255,
        target_component: 190,
        mission_type,
    })
}

fn mission_ack(mission_type: apm::MavMissionType) -> MavMessage {
    MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
        target_system: 255,
        target_component: 190,
        mavtype: apm::MavMissionResult::MAV_MISSION_ACCEPTED,
        mission_type,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn x500_parameters_are_unique_and_carry_the_system_id() {
        for (ardupilot, id) in [(false, "MAV_SYS_ID"), (true, "SYSID_THISMAV")] {
            let sim = Sim::new(ardupilot, 7);
            let mut names: Vec<&str> = sim.params.iter().map(|p| p.0.as_str()).collect();
            names.sort_unstable();
            let count = names.len();
            names.dedup();
            assert_eq!(names.len(), count, "a parameter name is repeated");
            assert!(sim.params.iter().any(|p| p.0 == id && p.1 == 7.0));
            assert_eq!(sim.params.iter().any(|p| p.0 == "SYS_AUTOSTART"), !ardupilot);
        }
    }

    /// Steps `sim` for `seconds` at 20 Hz from `t`. Returns the time at the end and the highest altitude.
    fn fly(sim: &mut Sim, t: &mut Instant, seconds: f64) -> f32 {
        let mut top = sim.alt;
        for _ in 0..(seconds * 20.0) as usize {
            *t += Duration::from_millis(50);
            sim.step(0.05, *t);
            top = top.max(sim.alt);
        }
        top
    }

    fn command(sim: &mut Sim, command: MavCmd, p1: f32, p2: f32, p7: f32) -> apm::MavResult {
        let c = apm::COMMAND_LONG_DATA {
            command,
            param1: p1,
            param2: p2,
            param7: p7,
            ..Default::default()
        };
        let out = sim.handle(MavMessage::COMMAND_LONG(c));
        out.iter()
            .find_map(|m| match m {
                MavMessage::COMMAND_ACK(a) => Some(a.result),
                _ => None,
            })
            .unwrap_or(apm::MavResult::MAV_RESULT_DENIED)
    }

    #[test]
    fn rtl_mode_climbs_returns_lands_and_disarms() {
        let mut sim = Sim::new(true, 1);
        let mut t = Instant::now();
        assert_eq!(
            command(&mut sim, MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 5.0),
            apm::MavResult::MAV_RESULT_FAILED,
            "not in Guided"
        );
        command(&mut sim, MavCmd::MAV_CMD_DO_SET_MODE, 1.0, COPTER_GUIDED as f32, 0.0);
        command(&mut sim, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0, 0.0);
        command(&mut sim, MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 5.0);
        fly(&mut sim, &mut t, 5.0);
        assert!((sim.alt - 5.0).abs() < 0.2, "{}", sim.alt);
        sim.target = Some((40.0 / METERS_PER_DEG, 0.0, 5.0));
        fly(&mut sim, &mut t, 15.0);
        assert!((sim.pos.0 * METERS_PER_DEG - 40.0).abs() < 0.5, "flew north");
        assert!(sim.vel.0.hypot(sim.vel.1) < 0.5, "stopped at the target");
        command(&mut sim, MavCmd::MAV_CMD_DO_SET_MODE, 1.0, COPTER_RTL as f32, 0.0);
        let top = fly(&mut sim, &mut t, 60.0);
        assert!(top > 14.8 && top < 15.3, "RTL_ALT 15 m: {top}");
        assert!(
            sim.pos.0.abs() * METERS_PER_DEG < 0.5 && sim.alt == 0.0,
            "home, on the ground"
        );
        assert!(!sim.armed, "disarmed after the landing");
        assert!(sim.used_mah > 0.0 && sim.remaining() < 100.0);
    }

    #[test]
    fn mission_skips_do_items_and_auto_needs_a_mission() {
        let mut sim = Sim::new(true, 1);
        command(&mut sim, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0, 0.0);
        assert!(!sim.set_mode(COPTER_AUTO), "no mission");
        let item = |command, z| apm::MISSION_ITEM_INT_DATA {
            command,
            z,
            ..Default::default()
        };
        sim.mission = vec![
            item(MavCmd::MAV_CMD_NAV_WAYPOINT, 0.0), // home
            item(MavCmd::MAV_CMD_NAV_TAKEOFF, 10.0),
            item(MavCmd::MAV_CMD_DO_SET_SERVO, 0.0),
            item(MavCmd::MAV_CMD_DO_CHANGE_SPEED, 0.0),
            item(MavCmd::MAV_CMD_NAV_WAYPOINT, 12.0),
        ];
        sim.mission[3].param2 = 3.0;
        assert!(sim.set_mode(COPTER_AUTO));
        assert_eq!(sim.mission_index, Some(1));
        sim.enter(2);
        assert_eq!(sim.mission_index, Some(4), "DO items take effect at once");
        assert_eq!(sim.target.map(|t| t.2), Some(12.0));
        assert_eq!(sim.speed, 3.0);
    }

    #[test]
    fn corrections_give_rtk_and_stop_after_the_timeout() {
        let mut sim = Sim::new(false, 1);
        let now = Instant::now();
        sim.rtcm_received(&[0xD3, 0, 2, 0x4C, 0xE0, 0, 0, 0]);
        assert_eq!(sim.corrections, None, "bad checksum");
        let mut frame = vec![0xD3, 0, 4, 0x4C, 0xE0, 0, 0];
        let crc = ntrip::crc24q(&frame);
        frame.extend(&crc.to_be_bytes()[1..]);
        sim.rtcm_received(&frame);
        assert!(sim.corrections.is_some());
        sim.corrections = Some((now, now));
        let fix = |sim: &Sim, after: u64| sim.gps(now + Duration::from_secs(after)).0;
        assert_eq!(fix(&sim, 0), apm::GpsFixType::GPS_FIX_TYPE_DGPS);
        sim.corrections = Some((now, now + Duration::from_secs(11)));
        assert_eq!(fix(&sim, 11), apm::GpsFixType::GPS_FIX_TYPE_RTK_FIXED);
        assert_eq!(fix(&sim, 17), apm::GpsFixType::GPS_FIX_TYPE_3D_FIX);
    }

    #[test]
    fn params_from_files_change_the_flight_and_reads_by_name_answer() {
        let mut sim = Sim::new(true, 1);
        sim.set_param("WPNAV_SPEED", 1200.0);
        sim.set_param("MY_NEW", 2.0);
        assert_eq!(sim.limits().speed, 12.0);
        let read = apm::PARAM_REQUEST_READ_DATA {
            param_id: "MY_NEW".into(),
            param_index: -1,
            ..Default::default()
        };
        let out = sim.handle(MavMessage::PARAM_REQUEST_READ(read));
        assert!(matches!(&out[..], [MavMessage::PARAM_VALUE(v)] if v.param_value == 2.0));
        let log = apm::LOG_REQUEST_DATA_DATA {
            id: 0,
            ..Default::default()
        };
        assert!(
            sim.handle(MavMessage::LOG_REQUEST_DATA(log)).is_empty(),
            "log 0 does not exist"
        );
        let empty = apm::MISSION_COUNT_DATA {
            count: 0,
            ..Default::default()
        };
        assert!(matches!(
            &sim.handle(MavMessage::MISSION_COUNT(empty))[..],
            [MavMessage::MISSION_ACK(_)]
        ));
    }
}
