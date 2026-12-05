//! Parameter files. OxideSim reads the ArduPilot format (`NAME VALUE` or `NAME,VALUE`, as Mission Planner writes
//! it) and the QGroundControl export (`system component NAME VALUE type`, tab-separated). `#` starts a comment.

use std::path::Path;

pub type Params = Vec<(String, f32)>;

pub fn parse(text: &str) -> Result<Params, String> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or_default().trim();
        if line.is_empty() {
            continue;
        }
        let fields: Vec<&str> = line
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|f| !f.is_empty())
            .collect();
        let (name, value) = match fields[..] {
            [name, value] | [name, value, "@READONLY"] => (name, value),
            [_, _, name, value, _] => (name, value),
            _ => return Err(format!("line {}: \"{line}\" is not NAME VALUE", n + 1)),
        };
        if name.len() > 16 {
            return Err(format!("line {}: {name} has more than 16 characters", n + 1));
        }
        let value: f32 = value
            .parse()
            .map_err(|_| format!("line {}: {value} is not a number", n + 1))?;
        out.push((name.to_string(), value));
    }
    Ok(out)
}

/// The system ID comes from the scenario. A file of a real vehicle must not give all vehicles the same ID.
const SYSTEM_ID: [&str; 2] = ["SYSID_THISMAV", "MAV_SYS_ID"];

/// The parameters of all files, in sequence, without the system ID. A later value overwrites an earlier one.
pub fn load(files: &[impl AsRef<Path>]) -> Result<Params, String> {
    let mut out: Params = Vec::new();
    for file in files {
        let file = file.as_ref();
        let text = std::fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
        for (name, value) in parse(&text).map_err(|e| format!("{}: {e}", file.display()))? {
            if SYSTEM_ID.contains(&name.as_str()) {
                continue;
            }
            match out.iter_mut().find(|(n, _)| *n == name) {
                Some(p) => p.1 = value,
                None => out.push((name, value)),
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_ardupilot_mission_planner_and_qgc_files() {
        let text = "# Onboard parameters\nFRAME_CLASS 1\nWPNAV_SPEED,1000 # cm/s\nSTAT_RUNTIME 4 @READONLY\n\n\
                    1\t1\tRTL_ALT\t2500\t9\n";
        let p = parse(text).expect("parses");
        assert_eq!(
            p,
            [
                ("FRAME_CLASS".into(), 1.0),
                ("WPNAV_SPEED".into(), 1000.0),
                ("STAT_RUNTIME".into(), 4.0),
                ("RTL_ALT".into(), 2500.0)
            ]
        );
        assert!(parse("RTL_ALT").is_err());
        assert!(parse("RTL_ALT high").is_err());
        assert!(parse("A_NAME_THAT_IS_LONG 1").is_err());
    }

    #[test]
    fn load_joins_files_and_keeps_the_system_id_of_the_scenario() {
        let dir = std::env::temp_dir().join(format!("oxidesim-params-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("temp dir");
        let (a, b) = (dir.join("a.parm"), dir.join("b.params"));
        std::fs::write(&a, "SYSID_THISMAV 1\nRTL_ALT 2000\nLAND_SPEED 50\n").expect("write");
        std::fs::write(&b, "1\t1\tRTL_ALT\t3000\t4\n").expect("write");
        let p = load(&[&a, &b]);
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(p, Ok(vec![("RTL_ALT".into(), 3000.0), ("LAND_SPEED".into(), 50.0)]));
    }
}
