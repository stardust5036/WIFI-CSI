//! The room's resting level, persisted between runs.
//!
//! Presence is judged against the level the room sits at when nobody moves, and the
//! only way to learn that level is to watch the room for `PRESENCE_CALIBRATION_TICKS`
//! scored evaluations. Recomputing it at every start costs 6 s of `校准中` and bets
//! those 6 s on the room being empty — a bet the tool loses every time the process is
//! restarted while somebody is inside. Saving the measured level makes the second
//! start answer immediately.
//!
//! The file is deliberately a hand-editable INI rather than a binary blob: the number
//! in it is close to being the whole room model, so an operator standing in the room is
//! the only authority on whether it still holds. Deleting a `[mac]` section (or the
//! file) re-collects that device; `--calibrate` re-collects every device it sees.
//!
//! Reading is lenient and writing is strict: comments and unknown keys are ignored on
//! read, so a field a newer binary adds cannot make an old file unreadable.

use std::collections::BTreeMap;
use std::fs;
use std::io::{Read, Write};
use std::sync::atomic::{AtomicU64, Ordering};
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

/// What one device's saved profile carries.
///
/// Presence uses q25 as a scale and a valid q95 as its upper empty-room reference.
/// The grid fields describe the sampling conditions under which they were measured.
#[derive(Debug, Clone, PartialEq)]
pub struct Profile {
    /// The resting level injected into the detector (q25 of the collected energies).
    pub presence_base: f32,
    /// How many evaluation ticks the anchor was taken from.
    pub energy_n: usize,
    /// The anchor itself, kept for display.
    pub energy_q25: f32,
    pub energy_median: f32,
    pub energy_q95: f32,
    pub capture_channel: u8,
    /// Slot grid in force when the samples were taken.
    pub grid_pps: u32,
    pub window_ms: u32,
    pub eval_ms: u32,
    pub lag_slots: usize,
    /// Unix seconds, so a stale room can be spotted without a calendar app.
    pub collected_at: u64,
}

impl Profile {
    pub fn quiet_q95(&self) -> Option<f32> {
        (self.energy_n >= crate::detect::PRESENCE_MIN_COLLECTED
            && self.energy_q95.is_finite()
            && self.energy_q95 >= self.presence_base)
            .then_some(self.energy_q95)
    }
}

/// Saved profiles keyed by source MAC: several emitters can share one file.
pub type Profiles = BTreeMap<[u8; 6], Profile>;

/// Read a profile file. A missing file is not an error — creating it is the caller's
/// job — but a file that exists and cannot be read is, so a typo in `--room-file` does
/// not silently mean "no saved room" on a run that then re-anchors to whatever the room
/// happened to be doing.
pub fn load(path: &Path) -> Result<(Profiles, Vec<String>), String> {
    const MAX_PROFILE_BYTES: u64 = 1_048_576;
    let mut text = String::new();
    match fs::metadata(path) {
        Ok(metadata) if metadata.is_file() && metadata.len() <= MAX_PROFILE_BYTES => {
            fs::File::open(path)
                .and_then(|file| file.take(MAX_PROFILE_BYTES + 1).read_to_string(&mut text))
                .map_err(|err| format!("{}: {err}", path.display()))?;
            if text.len() as u64 > MAX_PROFILE_BYTES {
                return Err(format!("{}: room file exceeds 1 MiB", path.display()));
            }
        }
        Ok(_) => return Err(format!("{}: expected a regular room file of at most 1 MiB", path.display())),
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
            return Ok((Profiles::new(), Vec::new()));
        }
        Err(err) => return Err(format!("{}: {err}", path.display())),
    }
    let mut profiles = Profiles::new();
    let mut warnings = Vec::new();
    // The section being filled and the MAC it was declared with. A section whose header
    // cannot be parsed is skipped whole rather than guessed at: a typo in one device's
    // header must not hand its baseline to the next device in the file.
    let mut current: Option<([u8; 6], Profile)> = None;
    let mut last_line = 0usize;
    for (index, raw) in text.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with(';') {
            continue;
        }
        let line_no = index + 1;
        last_line = line_no;
        if line.starts_with('[') {
            flush(&mut current, &mut profiles, &mut warnings, line_no);
            let Some(key) = line.strip_prefix('[').and_then(|line| line.strip_suffix(']')) else {
                warnings.push(format!("line {line_no}: invalid room section"));
                continue;
            };
            match parse_mac_key(key) {
                Some(mac) => current = Some((mac, blank_profile())),
                None => warnings.push(format!("line {line_no}: 忽略无法识别的设备段 [{key}]")),
            }
            continue;
        }
        let Some((key, value)) = line.split_once('=') else {
            warnings.push(format!(
                "line {line_no}: 忽略不是 key = value 的一行「{line}」"
            ));
            continue;
        };
        let Some((_, profile)) = current.as_mut() else {
            // A key outside any device section belongs to the file itself (`schema`) or
            // to a header that failed to parse, which is already reported where it
            // happened. It cannot reach a detector, so it is not worth a line per run.
            continue;
        };
        apply(profile, key.trim(), value.trim());
    }
    flush(&mut current, &mut profiles, &mut warnings, last_line);
    Ok((profiles, warnings))
}

/// One `key = value` line. Unknown keys are dropped rather than rejected: an older
/// binary must still read a file a newer one wrote.
fn apply(profile: &mut Profile, key: &str, value: &str) {
    match key {
        // presence_base is the one number the detector consumes, so it is also the one
        // that has to be a plausible level: 0 or NaN would judge every tick as 有人.
        "presence_base" | "energy_q25" => match value.parse::<f32>() {
            Ok(parsed) if parsed.is_finite() && parsed > 0.0 => {
                if key == "presence_base" {
                    profile.presence_base = parsed;
                }
                profile.energy_q25 = parsed;
            }
            _ => {}
        },
        "energy_median" => profile.energy_median = parse_float(value),
        "energy_q95" => profile.energy_q95 = parse_float(value),
        "capture_channel" => profile.capture_channel = value.parse::<u8>().unwrap_or_default(),
        "energy_n" => profile.energy_n = value.parse::<usize>().unwrap_or_default(),
        "grid_pps" => profile.grid_pps = value.parse::<u32>().unwrap_or_default(),
        "window_ms" => profile.window_ms = value.parse::<u32>().unwrap_or_default(),
        "eval_ms" => profile.eval_ms = value.parse::<u32>().unwrap_or_default(),
        "lag_slots" => profile.lag_slots = value.parse::<usize>().unwrap_or_default(),
        "collected_at" => profile.collected_at = parse_stamp(value).unwrap_or_default(),
        _ => {}
    }
}

fn parse_float(value: &str) -> f32 {
    value.parse::<f32>().ok().filter(|value| value.is_finite()).unwrap_or_default()
}

/// Write every profile back to `path`, replacing it. Written through a temporary file
/// and renamed, so an interrupted write cannot leave the operator with a half profile
/// they only discover at the next start.
pub fn save(path: &Path, profiles: &Profiles) -> Result<(), String> {
    let mut out = String::new();
    out.push_str("# csi-motion-monitor 房间特征（presence 基线）\n");
    out.push_str(
        "# 每个设备一段。删掉某段 = 下次见到该设备时重新预采集；删掉整个文件 = 全部重采。\n",
    );
    out.push_str(
        "# 手改 presence_base 之前先确认房间里确实没人 —— 这个数就是判「有人/无人」的尺子。\n",
    );
    out.push_str("schema = 1\n");
    for (mac, profile) in profiles {
        out.push_str(&format!("\n[{}]\n", mac_key(mac)));
        out.push_str(&format!("collected_at = {}\n", stamp(profile.collected_at)));
        // Plain `Display`, not `{:.6}`: writing the file again when a second device
        // reports in must not shift the number an operator has been reading, and six
        // decimals is a rounding step on a level that sits near 0.01.
        out.push_str(&format!("presence_base = {}\n", profile.presence_base));
        out.push_str(&format!("energy_q25 = {}\n", profile.energy_q25));
        out.push_str(&format!("energy_median = {}\n", profile.energy_median));
        out.push_str(&format!("energy_q95 = {}\n", profile.energy_q95));
        out.push_str(&format!("energy_n = {}\n", profile.energy_n));
        // One key per line: the reader is a plain `split_once('=')`, so packing four
        // values onto one line would make the whole line an unparsable `grid_pps`.
        out.push_str(&format!("capture_channel = {}\n", profile.capture_channel));
        out.push_str(&format!("grid_pps = {}\n", profile.grid_pps));
        out.push_str(&format!("window_ms = {}\n", profile.window_ms));
        out.push_str(&format!("eval_ms = {}\n", profile.eval_ms));
        out.push_str(&format!("lag_slots = {}\n", profile.lag_slots));
    }
    if let Some(dir) = path.parent().filter(|dir| !dir.as_os_str().is_empty()) {
        fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    }
    let name = path.file_name().ok_or_else(|| "missing room file name".to_string())?;
    static NEXT_TEMP: AtomicU64 = AtomicU64::new(0);
    let mut options = fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    let (temp, mut file) = loop {
        let mut temp_name = name.to_os_string();
        let index = NEXT_TEMP.fetch_add(1, Ordering::Relaxed);
        temp_name.push(format!(".{}.{}.tmp", std::process::id(), index));
        let temp = path.with_file_name(temp_name);
        match options.open(&temp) {
            Ok(file) => break (temp, file),
            Err(err) if err.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(err) => return Err(format!("{}: {err}", temp.display())),
        }
    };
    let written = file.write_all(out.as_bytes()).and_then(|_| file.sync_all());
    drop(file);
    let result = written
        .map_err(|err| format!("{}: {err}", temp.display()))
        .and_then(|_| fs::rename(&temp, path).map_err(|err| format!("{}: {err}", path.display())));
    if result.is_err() {
        let _ = fs::remove_file(&temp);
    }
    result
}

/// `30:ae:a4:9c:65:5c` — the same spelling the report and the CSV use.
pub fn mac_key(mac: &[u8; 6]) -> String {
    mac.iter()
        .map(|byte| format!("{byte:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn parse_mac_key(text: &str) -> Option<[u8; 6]> {
    let parts: Vec<&str> = text.split(':').collect();
    if parts.len() != 6 {
        return None;
    }
    let mut mac = [0u8; 6];
    for (slot, part) in mac.iter_mut().zip(parts) {
        *slot = u8::from_str_radix(part, 16).ok()?;
    }
    Some(mac)
}

fn blank_profile() -> Profile {
    Profile {
        presence_base: 0.0,
        energy_n: 0,
        energy_q25: 0.0,
        energy_median: 0.0,
        energy_q95: 0.0,
        capture_channel: 0,
        grid_pps: 0,
        window_ms: 0,
        eval_ms: 0,
        lag_slots: 0,
        collected_at: 0,
    }
}

/// Commit the section being read once its successor (or the end of file) is reached.
fn flush(
    current: &mut Option<([u8; 6], Profile)>,
    profiles: &mut Profiles,
    warnings: &mut Vec<String>,
    line: usize,
) {
    if let Some((mac, profile)) = current.take() {
        if profile.presence_base > 0.0 {
            profiles.insert(mac, profile);
        } else {
            warnings.push(format!(
                "line {line}: 设备段 [{}] 没有 presence_base，已忽略",
                mac_key(&mac)
            ));
        }
    }
}

/// Unix seconds for a newly measured profile.
pub fn now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|delta| delta.as_secs())
        .unwrap_or_default()
}

/// `1_764_000_000` → `2025-11-24T13:20:00Z`. UTC because a wall clock reading without a
/// zone is exactly the ambiguity that makes "was this before or after the furniture
/// moved" unanswerable.
pub fn stamp(epoch: u64) -> String {
    let secs = epoch as i64;
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    let (year, month, day) = civil_from_days(days);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        rem / 3_600,
        (rem / 60) % 60,
        rem % 60
    )
}

/// The inverse of [`stamp`], so a hand-edited timestamp survives a read/rewrite cycle.
fn parse_stamp(text: &str) -> Option<u64> {
    let (date, time) = text.strip_suffix('Z')?.split_once('T')?;
    let mut date = date.split('-');
    let year: i64 = date.next()?.parse().ok()?;
    let month: i64 = date.next()?.parse().ok()?;
    let day: i64 = date.next()?.parse().ok()?;
    let mut time = time.split(':');
    let hours: i64 = time.next()?.parse().ok()?;
    let minutes: i64 = time.next()?.parse().ok()?;
    let seconds: i64 = time.next()?.parse().ok()?;
    if date.next().is_some() || time.next().is_some()
        || !(1970..=9999).contains(&year)
        || !(1..=12).contains(&month)
        || !(1..=31).contains(&day)
        || !(0..=23).contains(&hours)
        || !(0..=59).contains(&minutes)
        || !(0..=59).contains(&seconds)
    {
        return None;
    }
    let days = days_from_civil(year, month, day);
    if civil_from_days(days) != (year, month as u32, day as u32) {
        return None;
    }
    u64::try_from(days * 86_400 + hours * 3_600 + minutes * 60 + seconds).ok()
}

// Days ↔ civil date, after Howard Hinnant's `civil_from_days`: the usual `tm` helpers
// live in libc, and this crate deliberately links nothing.
fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let year = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if month <= 2 { year + 1 } else { year }, month, day)
}

fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    let year = if month <= 2 { year - 1 } else { year };
    let era = if year >= 0 { year } else { year - 399 } / 400;
    let yoe = year - era * 400;
    let month = if month > 2 { month - 3 } else { month + 9 };
    let doy = (153 * month + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}
#[cfg(test)]
mod tests {
    use super::*;

    fn sample(base: f32) -> Profile {
        Profile {
            presence_base: base,
            energy_n: 24,
            energy_q25: base,
            energy_median: base * 1.06,
            energy_q95: base * 1.3,
            capture_channel: 6,
            grid_pps: 20,
            window_ms: 1000,
            eval_ms: 250,
            lag_slots: 1,
            collected_at: 1_764_000_000,
        }
    }

    fn scratch(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("csi-room-{}-{name}", std::process::id()));
        fs::create_dir_all(&dir).expect("temp dir");
        dir.join("profiles.ini")
    }

    /// The file is the only thing carrying the room model across a restart, so writing
    /// then reading has to return identical numbers — including the timestamp, which is
    /// stored as a human string and must parse back to the same instant.
    #[test]
    fn a_saved_profile_reads_back_identically_for_every_device() {
        let path = scratch("round");
        let mut profiles = Profiles::new();
        profiles.insert([0x30, 0xae, 0xa4, 0x9c, 0x65, 0x5c], sample(0.012_34));
        profiles.insert([1, 2, 3, 4, 5, 6], sample(0.004));
        save(&path, &profiles).expect("save");
        let (loaded, warnings) = load(&path).expect("load");
        assert!(warnings.is_empty(), "a clean file warned: {warnings:?}");
        assert_eq!(loaded, profiles, "the round trip changed the profiles");
        fs::remove_dir_all(path.parent().unwrap()).ok();
    }

    /// A missing file is the normal state on a first run, not a failure.
    #[test]
    fn a_missing_file_is_an_empty_profile_set_not_an_error() {
        let path = scratch("absent").join("nothing-here.ini");
        let (profiles, warnings) = load(&path).expect("a missing file must not fail");
        assert!(profiles.is_empty() && warnings.is_empty());
    }

    /// A freshly copied program directory has no room file in it yet, and the first thing to
    /// create one is a calibration run. Refusing the write because the directory the default
    /// names does not exist would break the default on exactly the machine that needs it most,
    /// so the writer makes the directory instead of asking an operator to mkdir first.
    #[test]
    fn saving_creates_the_directory_it_was_pointed_at() {
        let seeded = scratch("nested");
        let outside = seeded.parent().unwrap().join("does-not-exist-yet");
        fs::remove_dir_all(&outside).ok();
        assert!(
            !outside.exists(),
            "the test needs the directory genuinely absent"
        );
        let path = outside.join("room.ini");
        let mut profiles = Profiles::new();
        profiles.insert([9, 8, 7, 6, 5, 4], sample(0.02));
        save(&path, &profiles).expect("saving through a missing directory must create it");
        let (loaded, _) = load(&path).expect("load");
        assert_eq!(loaded, profiles, "the profile written into a new directory");
        fs::remove_dir_all(&outside).ok();
    }

    /// Comments, unknown keys and one broken section must not cost the operator the
    /// devices that are recorded correctly — and a section that carries no level must
    /// never reach the detector, where it would judge every tick against zero.
    #[test]
    fn unknown_keys_and_broken_sections_are_skipped_without_losing_the_rest() {
        let path = scratch("loose");
        fs::write(
            &path,
            "# comment\nschema = 1\n[not-a-mac]\npresence_base = 0.5\n\n\
             [30:ae:a4:9c:65:5c]\npresence_base = 0.02\nfuture_metric = 7\nenergy_n = 24\n\n\
             [00:11:22:33:44:55]\nenergy_n = 24\n",
        )
        .expect("write");
        let (profiles, warnings) = load(&path).expect("load");
        assert_eq!(
            profiles.len(),
            1,
            "only the good section survives: {profiles:?}"
        );
        let kept = profiles
            .get(&[0x30, 0xae, 0xa4, 0x9c, 0x65, 0x5c])
            .expect("the good device");
        assert_eq!((kept.presence_base, kept.energy_n), (0.02, 24));
        assert_eq!(
            warnings.len(),
            2,
            "the unreadable header and the base-less section must both be reported: {warnings:?}"
        );
        fs::remove_dir_all(path.parent().unwrap()).ok();
    }

    /// A profile saved with a zero or negative level is unusable by definition.
    #[test]
    fn a_non_positive_level_is_never_accepted() {
        let path = scratch("zero");
        fs::write(&path, "[00:11:22:33:44:55]\npresence_base = 0.0\n").expect("write");
        let (profiles, warnings) = load(&path).expect("load");
        assert!(
            profiles.is_empty(),
            "zero must not be adopted: {profiles:?}"
        );
        assert_eq!(warnings.len(), 1);
        fs::remove_dir_all(path.parent().unwrap()).ok();
    }

    #[test]
    fn timestamps_survive_their_human_readable_form() {
        for epoch in [
            0u64,
            1_764_000_000,
            1_764_000_001,
            2_000_000_000,
            2_147_483_648,
        ] {
            let text = stamp(epoch);
            assert_eq!(
                parse_stamp(&text),
                Some(epoch),
                "stamp {text} did not round trip"
            );
        }
        assert_eq!(stamp(1_764_000_000), "2025-11-24T16:00:00Z");
        // The day arithmetic crosses a leap day without help from libc.
        assert_eq!(stamp(1_708_742_400), "2024-02-24T02:40:00Z");
    }
}
