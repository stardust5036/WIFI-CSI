use std::collections::BTreeMap;
use std::env;
use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::net::{Ipv4Addr, UdpSocket};
use std::path::Path;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const ROOM_HEADER: &str = "CSI_ROOM_V1";
const MIN_FRAMES: usize = 5;
const MIN_WINDOWS: usize = 20;
const MAX_LINKS: usize = 32;
const WINDOW: Duration = Duration::from_secs(1);

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

fn decode(packet: &[u8]) -> Option<(String, Vec<f32>)> {
    if packet.len() < 42 || &packet[..6] != b"CSIU\x01\x01" {
        return None;
    }
    let header_len = usize::from(u16::from_le_bytes(packet[6..8].try_into().ok()?));
    let payload_len = usize::from(u16::from_le_bytes(packet[8..10].try_into().ok()?));
    let raw_len = usize::from(u16::from_le_bytes(packet[38..40].try_into().ok()?));
    if header_len != 42
        || payload_len > 2048
        || payload_len != raw_len
        || packet.len() != header_len + payload_len
    {
        return None;
    }
    let format = packet[26];
    let width = match format {
        0 => 2,
        1 => 4,
        _ => return None,
    };
    if payload_len < 16 * width || payload_len % width != 0 {
        return None;
    }
    let amplitudes: Vec<_> = packet[header_len..]
        .chunks_exact(width)
        .map(|sample| {
            let (i, q) = if width == 2 {
                (sample[0] as i8 as f32, sample[1] as i8 as f32)
            } else {
                (
                    i16::from_le_bytes([sample[0], sample[1]]) as f32,
                    i16::from_le_bytes([sample[2], sample[3]]) as f32,
                )
            };
            i.hypot(q)
        })
        .collect();
    let mac: String = packet[20..26]
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect();
    Some((format!("{mac}/{format}/{}", amplitudes.len()), amplitudes))
}

fn distance(a: &[f32], b: &[f32]) -> f32 {
    (a.iter().zip(b).map(|(x, y)| (x - y).powi(2)).sum::<f32>() / a.len() as f32).sqrt()
}

struct Sample {
    shape: Vec<f32>,
    motion: f32,
}

#[derive(Default)]
struct Window {
    frames: usize,
    sum: Vec<f32>,
    previous: Vec<f32>,
    motion_sum: f32,
}

impl Window {
    fn add(&mut self, mut shape: Vec<f32>) {
        let mean = shape.iter().sum::<f32>() / shape.len() as f32;
        if mean < 1.0 {
            return;
        }
        for value in &mut shape {
            *value /= mean;
        }
        if self.frames == 0 {
            self.sum = vec![0.0; shape.len()];
        } else {
            self.motion_sum += distance(&shape, &self.previous);
        }
        for (sum, value) in self.sum.iter_mut().zip(&shape) {
            *sum += value;
        }
        self.previous = shape;
        self.frames += 1;
    }

    fn finish(self) -> Option<Sample> {
        (self.frames >= MIN_FRAMES).then(|| Sample {
            shape: self
                .sum
                .into_iter()
                .map(|x| x / self.frames as f32)
                .collect(),
            motion: self.motion_sum / (self.frames - 1) as f32,
        })
    }
}

struct Baseline {
    shape: Vec<f32>,
    shape_limit: f32,
    motion_limit: f32,
}

fn percentile(values: &mut [f32], fraction: f32) -> f32 {
    values.sort_by(f32::total_cmp);
    values[((values.len() - 1) as f32 * fraction).round() as usize]
}

impl Baseline {
    fn fit(samples: &[Sample]) -> Self {
        let shape: Vec<_> = (0..samples[0].shape.len())
            .map(|i| {
                percentile(
                    &mut samples.iter().map(|s| s.shape[i]).collect::<Vec<_>>(),
                    0.5,
                )
            })
            .collect();
        let mut shifts: Vec<_> = samples.iter().map(|s| distance(&shape, &s.shape)).collect();
        let mut motions: Vec<_> = samples.iter().map(|s| s.motion).collect();
        Self {
            shape,
            shape_limit: (percentile(&mut shifts, 0.95) * 1.5).max(0.035),
            motion_limit: (percentile(&mut motions, 0.95) * 1.5).max(0.025),
        }
    }
}

type Room = BTreeMap<String, Baseline>;

fn parse_room(contents: &str) -> io::Result<Room> {
    let mut lines = contents.lines();
    if lines.next() != Some(ROOM_HEADER) {
        return Err(invalid("invalid room header"));
    }
    let mut room = Room::new();
    for line in lines {
        let mut fields = line.split_whitespace();
        let key = fields.next().ok_or_else(|| invalid("missing room link"))?;
        let mut parts = key.split('/');
        let mac = parts.next().unwrap_or_default();
        let format = parts.next();
        let len: usize = parts
            .next()
            .and_then(|s| s.parse().ok())
            .unwrap_or_default();
        if mac.len() != 12
            || !mac.bytes().all(|b| b.is_ascii_hexdigit())
            || !matches!(format, Some("0" | "1"))
            || parts.next().is_some()
            || !(16..=1024).contains(&len)
        {
            return Err(invalid("invalid room link"));
        }
        let values: Vec<f32> = fields
            .map(|field| {
                field
                    .parse::<f32>()
                    .ok()
                    .filter(|x| x.is_finite() && *x >= 0.0)
                    .ok_or_else(|| invalid("invalid room value"))
            })
            .collect::<io::Result<_>>()?;
        if values.len() != len + 2
            || values[0] <= 0.0
            || values[1] <= 0.0
            || room.contains_key(key)
            || room.len() >= MAX_LINKS
        {
            return Err(invalid("invalid room profile"));
        }
        room.insert(
            key.to_owned(),
            Baseline {
                shape_limit: values[0],
                motion_limit: values[1],
                shape: values[2..].to_vec(),
            },
        );
    }
    Ok(room)
}

fn save_room(path: &Path, room: &Room) -> io::Result<()> {
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_nanos();
    let temp = path.with_file_name(format!("room.{}.{nonce}.tmp", std::process::id()));
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temp)?;
    let result = (|| {
        writeln!(file, "{ROOM_HEADER}")?;
        for (key, baseline) in room {
            write!(
                file,
                "{key} {} {}",
                baseline.shape_limit, baseline.motion_limit
            )?;
            for value in &baseline.shape {
                write!(file, " {value}")?;
            }
            writeln!(file)?;
        }
        file.sync_all()?;
        drop(file);
        fs::rename(&temp, path)
    })();
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}

#[derive(Default)]
struct Decision {
    present: Option<bool>,
    high: u8,
    low: u8,
}

impl Decision {
    fn update(&mut self, score: f32) {
        self.high = if score >= 1.0 {
            self.high.saturating_add(1)
        } else {
            0
        };
        self.low = if score <= 0.7 {
            self.low.saturating_add(1)
        } else {
            0
        };
        if self.high >= 2 {
            self.present = Some(true);
        } else if self.low >= if self.present == Some(true) { 5 } else { 2 } {
            self.present = Some(false);
        }
    }
}

fn main() -> io::Result<()> {
    let mut bind = Ipv4Addr::UNSPECIFIED;
    let mut port = 5005_u16;
    let mut collect = false;
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--help" | "-h" => {
                println!("csi_presence_service [--collect] [--bind 0.0.0.0] [--port 5005]");
                return Ok(());
            }
            "--collect" => collect = true,
            "--bind" => {
                bind = args
                    .next()
                    .and_then(|arg| arg.parse().ok())
                    .ok_or_else(|| invalid("invalid --bind"))?
            }
            "--port" => {
                port = args
                    .next()
                    .and_then(|arg| arg.parse().ok())
                    .filter(|port| *port != 0)
                    .ok_or_else(|| invalid("invalid --port"))?
            }
            _ => return Err(invalid("unknown option; use --help")),
        }
    }

    let path = env::current_exe()?.with_file_name("room");
    let socket = UdpSocket::bind((bind, port))?;
    socket.set_read_timeout(Some(Duration::from_millis(100)))?;
    let room = if collect {
        Room::new()
    } else {
        match fs::read_to_string(&path) {
            Ok(data) => parse_room(&data)?,
            Err(error) if error.kind() == io::ErrorKind::NotFound => {
                let default = Room::new();
                save_room(&path, &default)?;
                default
            }
            Err(error) => return Err(error),
        }
    };
    eprintln!("listening on {bind}:{port}; room={}", path.display());
    if collect {
        eprintln!("leave the room now; collection starts in 10 seconds");
    }

    let start = Instant::now()
        + if collect {
            Duration::from_secs(10)
        } else {
            Duration::ZERO
        };
    let mut deadline = start + WINDOW;
    let mut windows = 0;
    let mut packet = [0; 65536];
    let mut current = BTreeMap::<String, Window>::new();
    let mut collected = BTreeMap::<String, Vec<Sample>>::new();
    let mut decisions = BTreeMap::<String, Decision>::new();

    loop {
        let received = match socket.recv(&mut packet) {
            Ok(length) => Some(length),
            Err(error)
                if matches!(
                    error.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                ) =>
            {
                None
            }
            Err(error) => return Err(error),
        };
        let now = Instant::now();
        if now < start {
            continue;
        }
        while now >= deadline {
            let mut live = BTreeMap::new();
            for (link, window) in std::mem::take(&mut current) {
                let Some(sample) = window.finish() else {
                    continue;
                };
                if collect {
                    if collected.contains_key(&link) || collected.len() < MAX_LINKS {
                        collected.entry(link).or_default().push(sample);
                    }
                    continue;
                }
                let (mode, score) = match room.get(&link) {
                    Some(baseline) => (
                        "calibrated",
                        (sample.motion / baseline.motion_limit)
                            .max(distance(&sample.shape, &baseline.shape) / baseline.shape_limit),
                    ),
                    None => ("default", sample.motion / 0.06),
                };
                let mut decision = decisions.remove(&link).unwrap_or_default();
                decision.update(score);
                live.insert(link, (decision, mode, score));
            }
            decisions.clear();

            if collect {
                windows += 1;
                if windows == 30 {
                    let profiles: Room = collected
                        .into_iter()
                        .filter(|(_, samples)| samples.len() >= MIN_WINDOWS)
                        .map(|(link, samples)| (link, Baseline::fit(&samples)))
                        .collect();
                    if profiles.is_empty() {
                        return Err(invalid(
                            "insufficient empty-room CSI; existing room file preserved",
                        ));
                    }
                    save_room(&path, &profiles)?;
                    eprintln!(
                        "saved {} link profile(s) to {}",
                        profiles.len(),
                        path.display()
                    );
                    return Ok(());
                }
            } else if live.is_empty() {
                println!("presence=unknown reason=insufficient_csi");
            } else {
                for (link, (decision, mode, score)) in live {
                    let presence = match decision.present {
                        Some(true) => "present",
                        Some(false) => "absent",
                        None => "unknown",
                    };
                    println!("link={link} presence={presence} mode={mode} score={score:.3}");
                    decisions.insert(link, decision);
                }
            }
            deadline += WINDOW;
        }

        if let Some((link, amplitudes)) = received.and_then(|length| decode(&packet[..length])) {
            if current.contains_key(&link) || current.len() < MAX_LINKS {
                current.entry(link).or_default().add(amplitudes);
            }
        }
    }
}
