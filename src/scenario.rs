//! The scenario file: where the vehicles stand and what they run.

use std::path::PathBuf;

use serde::{Deserialize, Serialize};

pub const METERS_PER_DEG: f64 = 111_320.0;

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub world: World,
    /// An NTRIP caster with an RTK base station at home. Without this table, there is no caster.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ntrip: Option<Ntrip>,
    #[serde(rename = "vehicle", default)]
    pub vehicles: Vec<Vehicle>,
}

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct World {
    /// Latitude and longitude of the first vehicle, in degrees.
    pub home: [f64; 2],
    #[serde(default)]
    pub altitude: f32,
    #[serde(default)]
    pub heading: f32,
    #[serde(default = "spacing")]
    pub spacing: f64,
    #[serde(default = "gcs")]
    pub gcs: String,
    #[serde(default = "speedup")]
    pub speedup: f32,
}

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Ntrip {
    /// The TCP port of the caster.
    #[serde(default = "ntrip_port")]
    pub port: u16,
    #[serde(default = "mountpoint")]
    pub mountpoint: String,
}

impl Default for Ntrip {
    fn default() -> Self {
        Self {
            port: ntrip_port(),
            mountpoint: mountpoint(),
        }
    }
}

fn ntrip_port() -> u16 {
    2101
}
fn mountpoint() -> String {
    "OXIDESIM".into()
}
fn spacing() -> f64 {
    5.0
}
fn gcs() -> String {
    "127.0.0.1:14550".into()
}
fn speedup() -> f32 {
    1.0
}

#[derive(Debug, Deserialize, Serialize, Clone, Copy, PartialEq)]
#[serde(rename_all = "lowercase")]
pub enum Backend {
    Sitl,
    Lite,
}

#[derive(Debug, Deserialize, Serialize, Clone, Copy, PartialEq)]
#[serde(rename_all = "lowercase")]
pub enum Firmware {
    Ardupilot,
    Px4,
}

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Vehicle {
    pub backend: Backend,
    pub firmware: Firmware,
    pub system_id: u8,
    /// Parameter files, relative to the scenario file.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub params: Vec<PathBuf>,
    /// Metres forward and to the right of home, in place of the place in the row.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub offset: Option<[f64; 2]>,
    /// Degrees from north, in place of the heading of the world.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub heading: Option<f32>,
}

/// Where a vehicle starts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    pub lat: f64,
    pub lon: f64,
    pub alt_amsl: f32,
    pub heading_deg: f32,
}

impl Scenario {
    pub fn parse(text: &str) -> Result<Self, String> {
        let s: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut ids: Vec<u8> = s.vehicles.iter().map(|v| v.system_id).collect();
        ids.sort_unstable();
        if ids.contains(&0) {
            return Err("system_id 0 is not a vehicle".into());
        }
        if ids.windows(2).any(|w| w[0] == w[1]) {
            return Err("two vehicles have the same system_id".into());
        }
        let name_ok = |m: &str| !m.is_empty() && m.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-');
        if let Some(n) = &s.ntrip
            && !name_ok(&n.mountpoint)
        {
            return Err("ntrip mountpoint: use letters, digits, _ and - only".into());
        }
        Ok(s)
    }

    pub fn to_toml(&self) -> Result<String, String> {
        toml::to_string(self).map_err(|e| e.to_string())
    }

    /// The lowest system ID that no vehicle uses.
    pub fn free_system_id(&self) -> Option<u8> {
        (1..=255).find(|id| self.vehicles.iter().all(|v| v.system_id != *id))
    }

    /// Writes the place in the row into each vehicle without an offset, so that a removed vehicle does not move the
    /// others.
    pub fn freeze_offsets(&mut self) {
        for i in 0..self.vehicles.len() {
            if self.vehicles[i].offset.is_none() {
                self.vehicles[i].offset = Some(self.offset_of(i));
            }
        }
    }

    fn offset_of(&self, index: usize) -> [f64; 2] {
        self.vehicles[index]
            .offset
            .unwrap_or([0.0, index as f64 * self.world.spacing])
    }

    /// Metres east and north of home.
    pub fn local(&self, lat: f64, lon: f64) -> [f64; 2] {
        let [lat0, lon0] = self.world.home;
        [
            (lon - lon0) * METERS_PER_DEG * lat0.to_radians().cos(),
            (lat - lat0) * METERS_PER_DEG,
        ]
    }

    /// Latitude and longitude of the point `east` and `north` metres from home.
    pub fn global(&self, [east, north]: [f64; 2]) -> [f64; 2] {
        let [lat0, lon0] = self.world.home;
        [
            lat0 + north / METERS_PER_DEG,
            lon0 + east / (METERS_PER_DEG * lat0.to_radians().cos()),
        ]
    }

    /// Moves vehicle `index` to `east` and `north` metres from home.
    pub fn set_local(&mut self, index: usize, [east, north]: [f64; 2]) {
        let h = (self.world.heading as f64).to_radians();
        let forward = north * h.cos() + east * h.sin();
        let right = -north * h.sin() + east * h.cos();
        self.vehicles[index].offset = Some([forward, right]);
    }

    /// The start of vehicle `index`: by default in a row to the right of the heading, `spacing` apart.
    pub fn placement(&self, index: usize) -> Placement {
        let w = &self.world;
        let [forward, right] = self.offset_of(index);
        let h = (w.heading as f64).to_radians();
        let north = forward * h.cos() - right * h.sin();
        let east = forward * h.sin() + right * h.cos();
        Placement {
            lat: w.home[0] + north / METERS_PER_DEG,
            lon: w.home[1] + east / (METERS_PER_DEG * w.home[0].to_radians().cos()),
            alt_amsl: w.altitude,
            heading_deg: self.vehicles[index].heading.unwrap_or(w.heading),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_scenario_puts_a_row_to_the_right() {
        let s = Scenario::parse(include_str!("../scenarios/dortmund-x500.toml")).expect("parses");
        assert_eq!(s.vehicles.len(), 3);
        let (a, c) = (s.placement(0), s.placement(2));
        // Facing north, right is east: same latitude, 10 m further east.
        assert!((a.lat - c.lat).abs() < 1e-9);
        let east = (c.lon - a.lon) * METERS_PER_DEG * a.lat.to_radians().cos();
        assert!((east - 10.0).abs() < 1e-6, "{east}");
    }

    #[test]
    fn offset_turns_with_the_heading() {
        let text = r#"
            [world]
            home = [0.0, 0.0]
            heading = 90.0
            [[vehicle]]
            backend = "lite"
            firmware = "px4"
            system_id = 7
            offset = [10.0, 0.0]
        "#;
        let p = Scenario::parse(text).expect("parses").placement(0);
        // Facing east, forward is east.
        assert!(p.lat.abs() < 1e-9);
        assert!((p.lon * METERS_PER_DEG - 10.0).abs() < 1e-6);
    }

    #[test]
    fn set_local_and_save_keep_the_position() {
        let mut s = Scenario::parse(include_str!("../scenarios/dortmund-x500.toml")).expect("parses");
        s.world.heading = 30.0;
        s.set_local(1, [12.0, -7.0]);
        s.vehicles[1].heading = Some(90.0);
        let saved = Scenario::parse(&s.to_toml().expect("saves")).expect("parses again");
        let p = saved.placement(1);
        let [east, north] = saved.local(p.lat, p.lon);
        assert!(
            (east - 12.0).abs() < 1e-6 && (north + 7.0).abs() < 1e-6,
            "{east} {north}"
        );
        assert_eq!(p.heading_deg, 90.0);
    }

    #[test]
    fn global_is_the_inverse_of_local() {
        let s = Scenario::parse(include_str!("../scenarios/dortmund-x500.toml")).expect("parses");
        let [lat, lon] = s.global([120.0, -45.0]);
        let [east, north] = s.local(lat, lon);
        assert!((east - 120.0).abs() < 1e-6 && (north + 45.0).abs() < 1e-6);
    }

    #[test]
    fn freeze_offsets_keeps_the_row_when_a_vehicle_goes() {
        let mut s = Scenario::parse(include_str!("../scenarios/dortmund-x500.toml")).expect("parses");
        let third = s.placement(2);
        s.freeze_offsets();
        s.vehicles.remove(1);
        assert_eq!(s.placement(1), third);
        assert_eq!(s.free_system_id(), Some(2));
    }

    #[test]
    fn ntrip_table_is_optional_and_saved() {
        let s = Scenario::parse(include_str!("../scenarios/dortmund-x500.toml")).expect("parses");
        assert_eq!(s.ntrip, None);
        let with = Scenario::parse("[world]\nhome=[0.0,0.0]\n[ntrip]\nport=2102\n").expect("parses");
        assert_eq!(
            with.ntrip.as_ref().map(|n| (n.port, n.mountpoint.as_str())),
            Some((2102, "OXIDESIM"))
        );
        let saved = Scenario::parse(&with.to_toml().expect("saves")).expect("parses again");
        assert_eq!(saved.ntrip, with.ntrip);
        assert!(Scenario::parse("[world]\nhome=[0.0,0.0]\n[ntrip]\nmountpoint=\"A B\"\n").is_err());
    }

    #[test]
    fn rejects_bad_scenarios() {
        let two = "[world]\nhome=[0.0,0.0]\n[[vehicle]]\nbackend=\"lite\"\nfirmware=\"px4\"\nsystem_id=1\n";
        let vehicle = &two[two.find("[[vehicle]]").unwrap_or(0)..];
        assert!(Scenario::parse(&format!("{two}{vehicle}")).is_err(), "same system_id");
        assert!(Scenario::parse(&two.replace("system_id=1", "system_id=0")).is_err());
        assert!(Scenario::parse(&two.replace("lite", "gazebo")).is_err());
        assert!(Scenario::parse(&format!("{two}colour=1\n")).is_err(), "unknown key");
    }
}
