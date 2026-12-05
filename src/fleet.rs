//! The running vehicles. The fleet follows the scenario: it starts, stops and restarts vehicles until each one runs
//! with the configuration that the scenario gives.

use std::collections::BTreeMap;
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::path::{Path, PathBuf};
use std::process::Child;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;

use crate::ntrip::Caster;
use crate::scenario::{Backend, Firmware, Ntrip, Placement, Scenario, Vehicle, World};
use crate::{ardupilot, lite, params};

pub enum Event {
    Info(String),
    Error(String),
    /// The vehicle with this system ID stopped. Its old telemetry is not valid.
    Stopped(u8),
}

/// What a vehicle was started with. A change restarts the vehicle.
#[derive(Clone, PartialEq)]
struct Config {
    vehicle: Vehicle,
    at: Placement,
    world: World,
}

enum Process {
    Sitl(Child),
    Lite(Arc<AtomicBool>, JoinHandle<std::io::Result<()>>),
    /// It stopped by itself or did not start. It starts again when its configuration changes.
    Failed,
}

/// What the caster was started with: its settings, the base position and the address it listens on.
#[derive(Clone, PartialEq)]
struct CasterConfig(Ntrip, [f64; 3], IpAddr);

pub struct Fleet {
    running: BTreeMap<u8, (Config, Process)>,
    /// `None` in the second field: the caster did not start. It starts again when its configuration changes.
    caster: Option<(CasterConfig, Option<Caster>)>,
    /// Gets a copy of the MAVLink of each vehicle.
    view: Option<SocketAddr>,
    pub arducopter: Option<PathBuf>,
}

impl Fleet {
    pub fn new(view: Option<SocketAddr>) -> Self {
        Self {
            running: BTreeMap::new(),
            caster: None,
            view,
            arducopter: None,
        }
    }

    pub fn is_running(&self, sysid: u8) -> bool {
        matches!(
            self.running.get(&sysid),
            Some((_, Process::Sitl(_) | Process::Lite(..)))
        )
    }

    /// Brings the running vehicles to `scenario`. `None` stops all of them. Paths of parameter files are relative
    /// to `base`.
    pub fn sync(&mut self, scenario: Option<&Scenario>, base: &Path) -> Vec<Event> {
        let wanted: BTreeMap<u8, Config> = scenario
            .map(|s| {
                let config = |(i, v): (usize, &Vehicle)| Config {
                    vehicle: v.clone(),
                    at: s.placement(i),
                    world: s.world.clone(),
                };
                s.vehicles
                    .iter()
                    .enumerate()
                    .map(|e| (e.1.system_id, config(e)))
                    .collect()
            })
            .unwrap_or_default();
        let mut events = Vec::new();
        self.sync_caster(scenario, &mut events);
        let changed: Vec<u8> = self
            .running
            .iter()
            .filter(|(id, (config, _))| wanted.get(id) != Some(config))
            .map(|(id, _)| *id)
            .collect();
        for id in changed {
            self.stop(id);
            events.push(Event::Stopped(id));
        }
        for (id, config) in wanted {
            if !self.running.contains_key(&id) {
                let process = self.start(&config, base, &mut events);
                self.running.insert(id, (config, process));
            }
        }
        events
    }

    fn sync_caster(&mut self, scenario: Option<&Scenario>, events: &mut Vec<Event>) {
        let wanted = scenario.and_then(|s| {
            let w = &s.world;
            // A ground station on this computer: the caster is not open to the network.
            let local = w
                .gcs
                .parse::<SocketAddr>()
                .map_or(w.gcs.starts_with("localhost:"), |a| a.ip().is_loopback());
            let bind = if local {
                Ipv4Addr::LOCALHOST
            } else {
                Ipv4Addr::UNSPECIFIED
            };
            let base = [w.home[0], w.home[1], w.altitude as f64];
            Some(CasterConfig(s.ntrip.clone()?, base, bind.into()))
        });
        if self.caster.as_ref().map(|(c, _)| c) == wanted.as_ref() {
            return;
        }
        self.caster = wanted.map(|c| {
            let caster = Caster::start(c.2, &c.0, c.1);
            match &caster {
                Ok(caster) => events.push(Event::Info(format!(
                    "NTRIP caster on {}, mountpoint {}",
                    caster.address, c.0.mountpoint
                ))),
                Err(e) => events.push(Event::Error(format!("NTRIP caster on port {}: {e}", c.0.port))),
            }
            (c, caster.ok())
        });
    }

    /// Reports the vehicles that stopped by themselves, and the clients of the caster.
    pub fn poll(&mut self) -> Vec<Event> {
        let mut events = Vec::new();
        if let Some((_, Some(caster))) = &self.caster
            && let Ok(clients) = caster.events.lock()
        {
            events.extend(clients.try_iter().map(Event::Info));
        }
        for (id, (_, process)) in &mut self.running {
            let ended = match process {
                Process::Sitl(child) => child.try_wait().ok().flatten().is_some(),
                Process::Lite(_, thread) => thread.is_finished(),
                Process::Failed => false,
            };
            if !ended {
                continue;
            }
            let text = match std::mem::replace(process, Process::Failed) {
                Process::Sitl(mut child) => {
                    let status = child.wait().map(|s| s.to_string()).unwrap_or_default();
                    let log = ardupilot::cache_dir().join(format!("run/{id}/sitl.log"));
                    format!("System {id}: SITL stopped ({status}). Refer to {}", log.display())
                }
                Process::Lite(_, thread) => match thread.join() {
                    Ok(Err(e)) => format!("System {id}: Lite vehicle stopped: {e}"),
                    _ => format!("System {id}: Lite vehicle stopped"),
                },
                Process::Failed => continue,
            };
            events.push(Event::Error(text));
            events.push(Event::Stopped(*id));
        }
        events
    }

    fn start(&self, c: &Config, base: &Path, events: &mut Vec<Event>) -> Process {
        let id = c.vehicle.system_id;
        let gcs = &c.world.gcs;
        let files: Vec<_> = c.vehicle.params.iter().map(|p| base.join(p)).collect();
        let params = match params::load(&files) {
            Ok(p) => p,
            Err(e) => {
                events.push(Event::Error(format!("System {id}: {e}")));
                return Process::Failed;
            }
        };
        match (c.vehicle.backend, c.vehicle.firmware) {
            (Backend::Sitl, Firmware::Ardupilot) => {
                let binary = ardupilot::binary(self.arducopter.as_deref());
                let instance = id as usize - 1;
                match ardupilot::spawn(instance, id, c.at, &c.world, &params, self.view, &binary) {
                    Ok(child) => {
                        events.push(Event::Info(format!(
                            "System {id}: ArduCopter SITL started, sends to {gcs}"
                        )));
                        return Process::Sitl(child);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::NotFound => events.push(Event::Info(format!(
                        "System {id}: no ArduCopter SITL at {}. It runs as a Lite vehicle. Set the binary in Settings.",
                        binary.display()
                    ))),
                    Err(e) => {
                        events.push(Event::Error(format!("System {id}: {}: {e}", binary.display())));
                        return Process::Failed;
                    }
                }
            }
            (Backend::Sitl, Firmware::Px4) => events.push(Event::Info(format!(
                "System {id}: PX4 SITL is not available yet. It runs as a Lite vehicle."
            ))),
            (Backend::Lite, _) => events.push(Event::Info(format!(
                "System {id}: Lite vehicle started, sends to {gcs}"
            ))),
        }
        let stop = Arc::new(AtomicBool::new(false));
        let (address, flag, view, at) = (format!("udpout:{gcs}"), stop.clone(), self.view, c.at);
        let ardupilot = c.vehicle.firmware == Firmware::Ardupilot;
        let thread = std::thread::spawn(move || lite::run(&address, id as u32, ardupilot, at, &params, view, &flag));
        Process::Lite(stop, thread)
    }

    fn stop(&mut self, id: u8) {
        match self.running.remove(&id) {
            Some((_, Process::Sitl(mut child))) => {
                let _ = child.kill();
                let _ = child.wait();
            }
            Some((_, Process::Lite(stop, thread))) => {
                stop.store(true, Ordering::Relaxed);
                let _ = thread.join();
            }
            _ => {}
        }
    }
}

impl Drop for Fleet {
    fn drop(&mut self) {
        let ids: Vec<u8> = self.running.keys().copied().collect();
        for id in ids {
            self.stop(id);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn events(fleet: &mut Fleet, s: Option<&Scenario>) -> Vec<String> {
        let text = |e: Event| match e {
            Event::Info(t) | Event::Error(t) => t,
            Event::Stopped(id) => format!("stopped {id}"),
        };
        fleet.sync(s, Path::new(".")).into_iter().map(text).collect()
    }

    #[test]
    fn follows_the_scenario() {
        let text = "[world]\nhome=[0.0,0.0]\ngcs=\"127.0.0.1:9\"\n\
                    [[vehicle]]\nbackend=\"lite\"\nfirmware=\"px4\"\nsystem_id=1\n\
                    [[vehicle]]\nbackend=\"sitl\"\nfirmware=\"ardupilot\"\nsystem_id=2\n";
        let mut s = Scenario::parse(text).expect("parses");
        let mut fleet = Fleet::new(None);
        fleet.arducopter = Some("/nonexistent/arducopter".into());
        let first = events(&mut fleet, Some(&s));
        assert!(first[1].contains("runs as a Lite vehicle"), "{first:?}");
        assert!(fleet.is_running(1) && fleet.is_running(2));
        assert!(events(&mut fleet, Some(&s)).is_empty(), "no change, no restart");
        s.set_local(0, [3.0, 4.0]);
        assert_eq!(events(&mut fleet, Some(&s))[0], "stopped 1", "a moved vehicle restarts");
        s.vehicles.remove(1);
        assert_eq!(events(&mut fleet, Some(&s)), ["stopped 2"]);
        events(&mut fleet, None);
        assert!(!fleet.is_running(1));
    }
}
