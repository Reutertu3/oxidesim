//! ArduCopter SITL with its own multicopter physics. One process for each vehicle.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

use crate::scenario::{Placement, World};

const X500_FRAME: &str = include_str!("../assets/ardupilot/x500.json");
const X500_PARAMS: &str = include_str!("../assets/ardupilot/x500.parm");

/// The path from the settings, else `OXIDESIM_ARDUCOPTER`, else a build in the OxideSim cache, else `arducopter` on
/// the PATH.
pub fn binary(configured: Option<&Path>) -> PathBuf {
    if let Some(path) = configured {
        return path.into();
    }
    if let Some(path) = std::env::var_os("OXIDESIM_ARDUCOPTER") {
        return path.into();
    }
    let built = cache_dir().join("src/ardupilot/build/sitl/bin/arducopter");
    if built.is_file() { built } else { "arducopter".into() }
}

pub fn cache_dir() -> PathBuf {
    std::env::var_os("XDG_CACHE_HOME")
        .or_else(|| std::env::var_os("LOCALAPPDATA"))
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| Path::new(&h).join(".cache")))
        .unwrap_or_else(std::env::temp_dir)
        .join("oxidesim")
}

/// Starts instance `instance` (its TCP ports are 5760 + 10 × instance). SITL reads files only below its
/// working directory, so the frame and all parameter files are copied there. `view` gets the MAVLink of `serial1`.
pub fn spawn(
    instance: usize,
    sysid: u8,
    at: Placement,
    world: &World,
    params: &[PathBuf],
    view: Option<SocketAddr>,
    binary: &Path,
) -> std::io::Result<Child> {
    let dir = cache_dir().join("run").join(sysid.to_string());
    std::fs::create_dir_all(&dir)?;
    std::fs::write(dir.join("x500.json"), X500_FRAME)?;
    std::fs::write(dir.join("x500.parm"), X500_PARAMS)?;
    let mut defaults = vec!["x500.parm".to_string()];
    for (i, file) in params.iter().enumerate() {
        let name = format!("user{i}.parm");
        std::fs::copy(file, dir.join(&name)).map_err(|e| std::io::Error::other(format!("{}: {e}", file.display())))?;
        defaults.push(name);
    }
    let log = std::fs::File::create(dir.join("sitl.log"))?;
    Command::new(binary)
        .current_dir(&dir)
        .args(["--model", "x:x500.json", "--wipe"])
        .arg("--home")
        .arg(format!("{},{},{},{}", at.lat, at.lon, at.alt_amsl, at.heading_deg))
        .args(["-I", &instance.to_string(), "--sysid", &sysid.to_string()])
        .args(["--speedup", &world.speedup.to_string()])
        .args(["--defaults", &defaults.join(",")])
        .arg("--serial0")
        .arg(format!("udpclient:{}", world.gcs))
        .args(
            view.iter()
                .flat_map(|a| ["--serial1".to_string(), format!("udpclient:{a}")]),
        )
        .stdin(Stdio::null())
        .stdout(log.try_clone()?)
        .stderr(log)
        .spawn()
}
