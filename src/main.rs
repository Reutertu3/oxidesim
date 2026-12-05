//! OxideSim: simulated vehicles for OxideGroundControl.

mod ardupilot;
mod fleet;
mod lite;
mod map;
mod ntrip;
mod params;
mod scenario;
mod telemetry;
mod theme;
mod ui;
mod view;

use std::path::Path;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use fleet::{Event, Fleet};
use scenario::Scenario;

const DEFAULT_SCENARIO: &str = include_str!("../scenarios/dortmund-x500.toml");
const USAGE: &str = "usage: oxidesim [run] [--headless] [SCENARIO.toml]
       oxidesim --version

OxideSim opens a window to edit and run the scenario in 3D.
--headless starts the vehicles at once and opens no window.
Without a scenario file, three ArduCopter SITL Holybro X500 start in Dortmund.
OXIDESIM_ARDUCOPTER sets the arducopter SITL binary.";

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let headless = args.iter().any(|a| a == "--headless");
    args.retain(|a| a != "--headless");
    if args.first().is_some_and(|a| a == "run") {
        args.remove(0);
    }
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["--version" | "-V"] => println!("oxidesim {}", env!("CARGO_PKG_VERSION")),
        [] => return start(DEFAULT_SCENARIO, None, headless),
        [file] if !file.starts_with('-') => {
            let path = Path::new(file);
            return match std::fs::read_to_string(path) {
                Ok(text) => start(&text, Some(path), headless),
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

/// Opens the window, or with `headless` runs the vehicles until Ctrl+C.
fn start(text: &str, path: Option<&Path>, headless: bool) -> ExitCode {
    let scenario = match Scenario::parse(text) {
        Ok(s) => s,
        Err(e) => return fail(&format!("scenario: {e}")),
    };
    let stop = Arc::new(AtomicBool::new(false));
    let flag = stop.clone();
    if let Err(e) = ctrlc::set_handler(move || flag.store(true, Ordering::Relaxed)) {
        return fail(&e.to_string());
    }
    if !headless {
        view::run(scenario, path.map(Path::to_path_buf), stop);
        return ExitCode::SUCCESS;
    }
    let base = path.and_then(Path::parent).unwrap_or(Path::new("."));
    let mut fleet = Fleet::new(None);
    let mut error = None;
    let mut events = fleet.sync(Some(&scenario), base);
    // Run until Ctrl+C, or until a vehicle stops by itself.
    while error.is_none() && !stop.load(Ordering::Relaxed) {
        for event in events.drain(..) {
            match event {
                Event::Info(text) => println!("{text}"),
                Event::Error(text) => error = Some(text),
                Event::Stopped(_) => {}
            }
        }
        std::thread::sleep(Duration::from_millis(200));
        events = fleet.poll();
    }
    drop(fleet);
    match error {
        Some(e) => fail(&e),
        None => ExitCode::SUCCESS,
    }
}
