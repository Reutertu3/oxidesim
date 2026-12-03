//! OxideSim: simulated vehicles for OxideGroundControl.

mod ardupilot;
mod lite;
mod scenario;

use std::process::{Child, ExitCode};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use scenario::{Backend, Firmware, Scenario};

const DEFAULT_SCENARIO: &str = include_str!("../scenarios/dortmund-x500.toml");
const USAGE: &str = "usage: oxidesim run [SCENARIO.toml]
       oxidesim --version

Without a scenario file, three ArduCopter SITL Holybro X500 start in Dortmund.
OXIDESIM_ARDUCOPTER sets the arducopter SITL binary.";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["--version" | "-V"] => println!("oxidesim {}", env!("CARGO_PKG_VERSION")),
        ["run"] => return run(DEFAULT_SCENARIO, std::path::Path::new(".")),
        ["run", file] => {
            let path = std::path::Path::new(file);
            return match std::fs::read_to_string(path) {
                Ok(text) => run(&text, path.parent().unwrap_or(std::path::Path::new("."))),
                Err(e) => fail(&format!("{file}: {e}")),
            };
        }
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    }
    ExitCode::SUCCESS
}

fn fail(message: &str) -> ExitCode {
    eprintln!("oxidesim: {message}");
    ExitCode::FAILURE
}

fn run(text: &str, base: &std::path::Path) -> ExitCode {
    let s = match Scenario::parse(text) {
        Ok(s) => s,
        Err(e) => return fail(&format!("scenario: {e}")),
    };
    let stop = Arc::new(AtomicBool::new(false));
    let flag = stop.clone();
    if let Err(e) = ctrlc::set_handler(move || flag.store(true, Ordering::Relaxed)) {
        return fail(&e.to_string());
    }

    let mut children: Vec<(u8, Child)> = Vec::new();
    let mut threads = Vec::new();
    let mut error = None;
    for (i, v) in s.vehicles.iter().enumerate() {
        let at = s.placement(i);
        match (v.backend, v.firmware) {
            (Backend::Lite, firmware) => {
                let (address, stop) = (format!("udpout:{}", s.world.gcs), stop.clone());
                let sysid = v.system_id as u32;
                let ardupilot = firmware == Firmware::Ardupilot;
                threads.push(std::thread::spawn(move || {
                    lite::run(&address, sysid, ardupilot, at, 1.0, &stop)
                }));
            }
            (Backend::Sitl, Firmware::Ardupilot) => {
                let params: Vec<_> = v.params.iter().map(|p| base.join(p)).collect();
                match ardupilot::spawn(i, v.system_id, at, &s.world, &params) {
                    Ok(child) => {
                        println!("ArduCopter SITL, system {}, sends to {}", v.system_id, s.world.gcs);
                        children.push((v.system_id, child));
                    }
                    Err(e) => {
                        error = Some(format!(
                            "system {}: {}: {e}",
                            v.system_id,
                            ardupilot::binary().display()
                        ));
                        break;
                    }
                }
            }
            (Backend::Sitl, Firmware::Px4) => {
                error = Some(format!(
                    "system {}: PX4 SITL is not available yet, use backend \"lite\"",
                    v.system_id
                ));
                break;
            }
        }
    }

    // Run until Ctrl+C, or until a SITL process ends by itself.
    while error.is_none() && !stop.load(Ordering::Relaxed) {
        for (sysid, child) in &mut children {
            if let Ok(Some(status)) = child.try_wait() {
                let log = ardupilot::cache_dir().join(format!("run/{sysid}/sitl.log"));
                error = Some(format!(
                    "system {sysid}: SITL stopped ({status}), see {}",
                    log.display()
                ));
            }
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    stop.store(true, Ordering::Relaxed);
    for (_, child) in &mut children {
        let _ = child.kill();
        let _ = child.wait();
    }
    for t in threads {
        if let Ok(Err(e)) = t.join() {
            error.get_or_insert(e.to_string());
        }
    }
    match error {
        Some(e) => fail(&e),
        None => ExitCode::SUCCESS,
    }
}
