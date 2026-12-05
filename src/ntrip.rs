//! An NTRIP caster with a simulated RTK base station at home. The NTRIP client of the ground station connects to it
//! and sends the corrections to the vehicles (GPS_RTCM_DATA). Once per second the caster sends RTCM 3.3: 1005 (the
//! base position), MSM4 observations of GPS, GLONASS, Galileo and BeiDou (1074, 1084, 1094, 1124), and 1230
//! (GLONASS biases). The observations come from a simple sky model, not from orbits: a real receiver cannot compute a
//! position from them. Their structure, satellite counts, rates and checksums are correct.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{IpAddr, SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::scenario::Ntrip;

const STATION: u64 = 0;
/// The 1005 and 1230 messages go out every this many epochs, the observations every epoch.
const SLOW_EVERY: u64 = 10;
const LIGHT_MS: f64 = 299_792.458; // metres per millisecond
const EARTH_RADIUS: f64 = 6_371_000.0;

pub struct Caster {
    pub address: SocketAddr,
    /// Connections and disconnections of clients, for the messages of the window.
    pub events: Mutex<Receiver<String>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Caster {
    /// Listens on `bind`. `base` is latitude, longitude (degrees) and height (metres) of the base station.
    pub fn start(bind: IpAddr, config: &Ntrip, base: [f64; 3]) -> std::io::Result<Self> {
        let listener = TcpListener::bind((bind, config.port))?;
        listener.set_nonblocking(true)?;
        let address = listener.local_addr()?;
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, events) = std::sync::mpsc::channel();
        let (flag, mountpoint) = (stop.clone(), config.mountpoint.clone());
        let thread = std::thread::spawn(move || {
            while !flag.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, peer)) => {
                        let (flag, mountpoint, tx) = (flag.clone(), mountpoint.clone(), tx.clone());
                        std::thread::spawn(move || serve(stream, peer, &mountpoint, base, &flag, &tx));
                    }
                    Err(_) => std::thread::sleep(Duration::from_millis(100)),
                }
            }
        });
        Ok(Self {
            address,
            events: Mutex::new(events),
            stop,
            thread: Some(thread),
        })
    }
}

impl Drop for Caster {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// Answers one client: the source table, or the stream of the mountpoint until the client goes or `stop` is set.
fn serve(
    stream: TcpStream,
    peer: SocketAddr,
    mountpoint: &str,
    base: [f64; 3],
    stop: &AtomicBool,
    events: &Sender<String>,
) {
    // On Windows and macOS, the stream gets the non-blocking mode of the listener.
    let _ = stream.set_nonblocking(false);
    let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
    let Ok(clone) = stream.try_clone() else { return };
    // A client can send at most 8 KiB of request: the length of a line is not limited otherwise.
    let mut reader = BufReader::new(clone).take(8192);
    let mut request = String::new();
    loop {
        let mut line = String::new();
        match reader.read_line(&mut line) {
            Ok(n) if n > 0 && !line.trim().is_empty() => request.push_str(&line),
            Ok(n) if n > 0 => break,
            _ => return,
        }
    }
    let v2 = request.lines().any(|l| {
        let l = l.to_ascii_lowercase();
        l.starts_with("ntrip-version:") && l.contains("2.0")
    });
    let path = request.split_whitespace().nth(1).unwrap_or("/");
    let mut stream = stream;
    if mountpoint.is_empty() || path.trim_start_matches('/') != mountpoint {
        let _ = stream.write_all(source_table(mountpoint, base, v2).as_bytes());
        return;
    }
    let head = if v2 {
        "HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nServer: NTRIP OxideSim\r\nContent-Type: gnss/data\r\n\
         Transfer-Encoding: chunked\r\nConnection: close\r\n\r\n"
    } else {
        "ICY 200 OK\r\nServer: NTRIP OxideSim\r\n\r\n"
    };
    if stream.write_all(head.as_bytes()).is_err() {
        return;
    }
    let _ = events.send(format!("NTRIP: {peer} receives {mountpoint}"));
    let ecef = ecef(base);
    let start = Instant::now();
    for n in 0.. {
        let unix_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_millis() as u64);
        let data = epoch(ecef, unix_ms / 1000 * 1000, start.elapsed().as_secs_f64(), n);
        let sent = if v2 {
            stream
                .write_all(format!("{:X}\r\n", data.len()).as_bytes())
                .and_then(|_| stream.write_all(&data))
                .and_then(|_| stream.write_all(b"\r\n"))
        } else {
            stream.write_all(&data)
        };
        if sent.is_err() {
            break;
        }
        let next = start + Duration::from_secs(n + 1);
        while Instant::now() < next {
            if stop.load(Ordering::Relaxed) {
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }
    let _ = events.send(format!("NTRIP: {peer} disconnected"));
}

fn source_table(mountpoint: &str, [lat, lon, _]: [f64; 3], v2: bool) -> String {
    let body = format!(
        "STR;{mountpoint};OxideSim;RTCM 3.3;1005(10),1074(1),1084(1),1094(1),1124(1),1230(10);2;GPS+GLO+GAL+BDS;\
         OxideSim;XXX;{lat:.2};{lon:.2};0;0;OxideSim;none;N;N;2400;simulated\r\nENDSOURCETABLE\r\n"
    );
    let head = if v2 {
        "HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nContent-Type: gnss/sourcetable\r\nConnection: close"
    } else {
        "SOURCETABLE 200 OK\r\nContent-Type: text/plain"
    };
    format!(
        "{head}\r\nServer: NTRIP OxideSim\r\nContent-Length: {}\r\n\r\n{body}",
        body.len()
    )
}

/// Earth-centred coordinates (WGS84) of latitude, longitude and ellipsoid height.
fn ecef([lat, lon, h]: [f64; 3]) -> [f64; 3] {
    let (a, f) = (6_378_137.0, 1.0 / 298.257_223_563);
    let e2 = f * (2.0 - f);
    let ((slat, clat), (slon, clon)) = (lat.to_radians().sin_cos(), lon.to_radians().sin_cos());
    let n = a / (1.0 - e2 * slat * slat).sqrt();
    [
        (n + h) * clat * clon,
        (n + h) * clat * slon,
        (n * (1.0 - e2) + h) * slat,
    ]
}

/// CRC-24Q of the RTCM 3 transport layer.
pub fn crc24q(data: &[u8]) -> u32 {
    let mut crc = 0u32;
    for &b in data {
        crc ^= (b as u32) << 16;
        for _ in 0..8 {
            crc <<= 1;
            if crc & 0x100_0000 != 0 {
                crc ^= 0x186_4CFB;
            }
        }
    }
    crc & 0xFF_FFFF
}

/// The message numbers of the complete RTCM 3 frames with a correct checksum in `data`. Other bytes are skipped.
pub fn frame_types(data: &[u8]) -> Vec<u16> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 6 <= data.len() {
        let len = (((data[i + 1] & 3) as usize) << 8) | data[i + 2] as usize;
        let end = i + 3 + len + 3;
        if data[i] == 0xD3 && end <= data.len() && len >= 2 {
            let crc = u32::from_be_bytes([0, data[end - 3], data[end - 2], data[end - 1]]);
            if crc24q(&data[i..end - 3]) == crc {
                out.push(((data[i + 3] as u16) << 4) | (data[i + 4] as u16 >> 4));
                i = end;
                continue;
            }
        }
        i += 1;
    }
    out
}

#[derive(Default)]
struct Bits {
    bytes: Vec<u8>,
    len: usize,
}

impl Bits {
    fn put(&mut self, value: u64, n: usize) {
        for i in (0..n).rev() {
            if self.len.is_multiple_of(8) {
                self.bytes.push(0);
            }
            if (value >> i) & 1 == 1
                && let Some(last) = self.bytes.last_mut()
            {
                *last |= 0x80 >> (self.len % 8);
            }
            self.len += 1;
        }
    }

    fn signed(&mut self, value: i64, n: usize) {
        self.put(value as u64 & ((1u64 << n) - 1), n);
    }

    /// The payload in a transport frame: preamble, length, payload, CRC-24Q.
    fn frame(self) -> Vec<u8> {
        let len = self.bytes.len();
        let mut out = vec![0xD3, (len >> 8) as u8 & 3, len as u8];
        out.extend(self.bytes);
        let crc = crc24q(&out);
        out.extend(&crc.to_be_bytes()[1..]);
        out
    }
}

fn msg1005(ecef: [f64; 3]) -> Vec<u8> {
    let mut b = Bits::default();
    b.put(1005, 12);
    b.put(STATION, 12);
    b.put(0, 6); // ITRF realisation year
    b.put(0b1110, 4); // GPS, GLONASS, Galileo; a physical station
    let unit = |m: f64| (m * 10_000.0).round() as i64;
    b.signed(unit(ecef[0]), 38);
    b.put(0b10, 2); // single receiver oscillator, reserved
    b.signed(unit(ecef[1]), 38);
    b.put(0, 2); // quarter cycle indicator
    b.signed(unit(ecef[2]), 38);
    b.frame()
}

fn msg1230() -> Vec<u8> {
    let mut b = Bits::default();
    b.put(1230, 12);
    b.put(STATION, 12);
    b.put(0, 8); // biases not aligned, reserved, no bias values
    b.frame()
}

struct Constellation {
    message: u64,
    sats: &'static [u8],
    /// MSM signal IDs: the first and second frequency.
    signals: [u8; 2],
    orbit_m: f64,
}

const SKY: [Constellation; 4] = [
    Constellation {
        message: 1074,
        sats: &[2, 5, 7, 9, 13, 15, 18, 20, 23, 27],
        signals: [2, 16], // L1 C/A, L2C (L)
        orbit_m: 20_200_000.0,
    },
    Constellation {
        message: 1084,
        sats: &[1, 2, 8, 9, 17, 18, 23, 24],
        signals: [2, 8], // G1 C/A, G2 C/A
        orbit_m: 19_100_000.0,
    },
    Constellation {
        message: 1094,
        sats: &[1, 4, 9, 11, 19, 26, 31, 33],
        signals: [2, 15], // E1 C, E5b Q
        orbit_m: 23_222_000.0,
    },
    Constellation {
        message: 1124,
        sats: &[6, 9, 14, 16, 19, 20, 21, 27],
        signals: [2, 14], // B1I, B2I
        orbit_m: 21_528_000.0,
    },
];

/// The epoch time field of a constellation, from the time in milliseconds since 1970 (UTC).
fn epoch_time(message: u64, unix_ms: u64) -> u64 {
    const WEEK_MS: u64 = 604_800_000;
    // GPS time started on 1980-01-06 and has 18 leap seconds more than UTC.
    let gps_tow = (unix_ms + 18_000).saturating_sub(315_964_800_000) % WEEK_MS;
    match message {
        1084 => {
            // GLONASS: day of the week (0 is Sunday) and the time of day, in Moscow time.
            let moscow = unix_ms + 3 * 3_600_000;
            let day = (moscow / 86_400_000 + 4) % 7; // 1970-01-01 was a Thursday
            (day << 27) | (moscow % 86_400_000)
        }
        1124 => (gps_tow + WEEK_MS - 14_000) % WEEK_MS, // BeiDou time is 14 s behind GPS time
        _ => gps_tow,
    }
}

/// An MSM4 message: the pseudorange, phase range, lock time and signal strength of each satellite and signal.
fn msm4(c: &Constellation, unix_ms: u64, t: f64, last: bool) -> Vec<u8> {
    let mut b = Bits::default();
    b.put(c.message, 12);
    b.put(STATION, 12);
    b.put(epoch_time(c.message, unix_ms), 30);
    b.put(u64::from(!last), 1); // more MSM messages of this epoch follow
    b.put(0, 3 + 7 + 2 + 2 + 1 + 3); // IODS, reserved, clock steering, external clock, smoothing
    b.put(c.sats.iter().fold(0, |m, &s| m | 1 << (64 - s as u64)), 64);
    b.put(c.signals.iter().fold(0, |m, &s| m | 1 << (32 - s as u64)), 32);
    let cells = c.sats.len() * c.signals.len();
    b.put((1u64 << cells) - 1, cells);

    // Each satellite moves on a 12 h sine between 10° and 80° elevation.
    let elevation = |sat: u8| {
        let phase = sat as f64 * 1.7 + c.message as f64;
        (45.0 + 35.0 * (phase + t * std::f64::consts::TAU / 43_200.0).sin()).to_radians()
    };
    let range_ms = |sat: u8| {
        let s = EARTH_RADIUS * elevation(sat).sin();
        ((s * s + 2.0 * EARTH_RADIUS * c.orbit_m + c.orbit_m * c.orbit_m).sqrt() - s) / LIGHT_MS
    };
    // The rough range is rounded to 1/1024 ms. The signals carry the rest, as a delay and an advance by the
    // ionosphere: more on the second frequency (factor 1.65), smaller at a high elevation.
    let rough: Vec<u64> = c.sats.iter().map(|&s| (range_ms(s) * 1024.0).round() as u64).collect();
    for r in &rough {
        b.put(r >> 10, 8);
    }
    for r in &rough {
        b.put(r & 1023, 10);
    }
    let mut fine = Vec::with_capacity(cells);
    for (&sat, r) in c.sats.iter().zip(&rough) {
        let e = elevation(sat);
        let iono_ms = 3.0 / (e.sin() + 0.1) / LIGHT_MS;
        for k in 0..2 {
            let delay = iono_ms * if k == 0 { 1.0 } else { 1.65 };
            let rest = range_ms(sat) - *r as f64 / 1024.0;
            let cn0 = 30.0 + 20.0 * e.sin() - 3.0 * k as f64;
            fine.push((rest + delay, rest - delay, cn0));
        }
    }
    for (code, _, _) in &fine {
        b.signed((code * (1u64 << 24) as f64).round() as i64, 15);
    }
    for (_, phase, _) in &fine {
        b.signed((phase * (1u64 << 29) as f64).round() as i64, 22);
    }
    // Lock time indicator: i means at least 32 × 2^(i-1) ms.
    let ms = (t * 1000.0) as u64;
    let lock = if ms < 32 {
        0
    } else {
        ((ms / 32).ilog2() as u64 + 1).min(15)
    };
    for _ in &fine {
        b.put(lock, 4);
    }
    b.put(0, cells); // no half-cycle ambiguity
    for (_, _, cn0) in &fine {
        b.put(cn0.round() as u64, 6);
    }
    b.frame()
}

/// The RTCM frames of epoch `n` at `unix_ms`, `t` seconds after the start of the stream.
fn epoch(ecef: [f64; 3], unix_ms: u64, t: f64, n: u64) -> Vec<u8> {
    let mut out = Vec::new();
    if n.is_multiple_of(SLOW_EVERY) {
        out.extend(msg1005(ecef));
        out.extend(msg1230());
    }
    for (i, c) in SKY.iter().enumerate() {
        out.extend(msm4(c, unix_ms, t, i + 1 == SKY.len()));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(bytes: &[u8], from: usize, n: usize) -> u64 {
        (from..from + n).fold(0, |v, i| (v << 1) | ((bytes[i / 8] >> (7 - i % 8)) & 1) as u64)
    }

    #[test]
    fn crc24q_check_value() {
        assert_eq!(crc24q(b"123456789"), 0xCD_E703);
    }

    #[test]
    fn base_position_round_trips() {
        let base = [51.4933536474, 7.4245319308, 147.0];
        let frame = msg1005(ecef(base));
        assert_eq!(frame_types(&frame), [1005]);
        let payload = &frame[3..frame.len() - 3];
        assert_eq!(payload.len(), 19);
        let coordinate = |from| {
            let raw = read(payload, from, 38);
            ((raw << 26) as i64 >> 26) as f64 / 10_000.0
        };
        let [x, y, z] = [coordinate(34), coordinate(74), coordinate(114)];
        let lon = y.atan2(x).to_degrees();
        let radius = (x * x + y * y + z * z).sqrt();
        assert!((lon - base[1]).abs() < 1e-8, "{lon}");
        assert!((6_360_000.0..6_370_000.0).contains(&radius), "{radius}");
    }

    #[test]
    fn epochs_carry_all_messages_and_plausible_ranges() {
        let data = epoch(ecef([51.0, 7.0, 100.0]), 1_796_200_000_000, 600.0, 0);
        assert_eq!(frame_types(&data), [1005, 1230, 1074, 1084, 1094, 1124]);
        assert_eq!(frame_types(&epoch([0.0; 3], 0, 1.0, 1)), [1074, 1084, 1094, 1124]);
        // The first GPS satellite: 64 to 90 ms away (20 000 to 26 000 km).
        let gps = &data[(3 + 19 + 3) + (3 + 4 + 3)..]; // after 1005 and 1230
        let rough_ms = read(&gps[3..], 169 + 20, 8);
        assert!((64..90).contains(&rough_ms), "{rough_ms}");
        // A GPS week starts on Sunday 2027-01-03 at 00:00:00 GPS time.
        assert_eq!(epoch_time(1074, 1_798_934_400_000 - 18_000), 0);
    }

    #[test]
    fn frame_types_skip_noise_and_bad_checksums() {
        let mut data = vec![0x00, 0xD3, 0x00];
        data.extend(msg1230());
        let mut bad = msg1230();
        bad[4] ^= 1;
        data.extend(bad);
        assert_eq!(frame_types(&data), [1230]);
    }

    #[test]
    fn caster_sends_the_table_and_the_stream() {
        let config = Ntrip {
            port: 0,
            mountpoint: "TEST".into(),
        };
        let caster = Caster::start([127, 0, 0, 1].into(), &config, [51.0, 7.0, 100.0]).expect("listens");
        let ask = |request: &str, bytes: usize| {
            let mut stream = TcpStream::connect(caster.address).expect("connects");
            stream.set_read_timeout(Some(Duration::from_secs(5))).expect("timeout");
            stream.write_all(request.as_bytes()).expect("sends");
            let mut got = Vec::new();
            let mut buf = [0u8; 4096];
            while got.len() < bytes {
                match stream.read(&mut buf) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => got.extend_from_slice(&buf[..n]),
                }
            }
            got
        };
        let table = ask("GET / HTTP/1.0\r\nUser-Agent: NTRIP test\r\n\r\n", usize::MAX);
        let table = String::from_utf8_lossy(&table);
        assert!(
            table.starts_with("SOURCETABLE 200 OK") && table.contains("STR;TEST;"),
            "{table}"
        );
        let v1 = ask("GET /TEST HTTP/1.0\r\nAuthorization: Basic dTpw\r\n\r\n", 600);
        assert!(v1.starts_with(b"ICY 200 OK\r\n"));
        assert!(
            frame_types(&v1).starts_with(&[1005, 1230, 1074]),
            "{:?}",
            frame_types(&v1)
        );
        let v2 = ask("GET /TEST HTTP/1.1\r\nNtrip-Version: Ntrip/2.0\r\n\r\n", 600);
        assert!(v2.starts_with(b"HTTP/1.1 200 OK\r\n"));
        assert!(frame_types(&v2).starts_with(&[1005]));
        let events: Vec<String> = caster.events.lock().map(|e| e.try_iter().collect()).unwrap_or_default();
        assert!(events.iter().any(|e| e.contains("receives TEST")), "{events:?}");
    }
}
