//! Parsing of the `CSIU` datagrams emitted by the V5 `wifi_sensing_demo`
//! firmware (`main/csi_udp_broadcast.c`).
//!
//! Wire layout, mirrored from the packed struct at
//! `WIFI-CSI-main/esp-csi/examples/esp-radar/wifi_sensing_demo/main/csi_udp_broadcast.c:40-58`.
//! Everything is little-endian and packed (no padding), 42 bytes total:
//!
//! | Off | Size | Field | Notes |
//! |----:|-----:|-------|-------|
//! | 0 | 4 | `magic` | `CSIU` |
//! | 4 | 1 | `version` | `1` |
//! | 5 | 1 | `type` | `1` = RAW (carries CSI), `2` = RESULT (header only) |
//! | 6 | 2 | `header_len` | `42` |
//! | 8 | 2 | `payload_len` | `0` on RESULT frames |
//! | 10 | 2 | `rx_info` | `(capture channel << 8) or rx rate index`; `0` on older firmware |
//! | 12 | 4 | `sequence` | esp-radar `seq_id`, **counted per source MAC** |
//! | 16 | 4 | `timestamp_us` | MAC RX timestamp, **wraps every ~71.6 min** |
//! | 20 | 6 | `source_mac` | |
//! | 26 | 1 | `data_type` | `0` = int8 samples, `1` = int16 samples (`esp_radar.h:186`) |
//! | 27 | 1 | `motion_active` | firmware FSM `state == PROCESS_ACTIVE` |
//! | 28 | 1 | `presence_active` | firmware `presence_someone_status` |
//! | 29 | 1 | `probe_seq8` | low 8 bits of the newest `CSIS` probe the receiver's sink delivered; `0` while the sink is off |
//! | 30 | 4 | `jitter` | `float`, esp-radar `waveform_jitter` |
//! | 34 | 4 | `wander` | `float`, esp-radar `waveform_wander` |
//! | 38 | 2 | `raw_len` | bytes of the driver CSI buffer |
//! | 40 | 2 | `valid_len` | length *after* esp-radar filtering — do **not** index RAW with it |
//!
//! The RAW payload is `info->buf` copied verbatim (`csi_udp_broadcast.c:344`),
//! i.e. the **unfiltered** driver buffer including invalid subcarriers, and it
//! never went through `esp_csi_gain_ctrl_compensate_rx_gain` (esp-radar only
//! compensates `valid_data`, `esp_radar.c:705`). That is harmless here because
//! every feature used downstream is a ratio and therefore invariant under the
//! AGC gain steps this stream still carries.
//!
//! ## Second protocol: ADR-018 (`csi_sensing_udp`)
//!
//! The sibling firmware `csi_sensing_udp` pushes the *same* driver buffer behind
//! its own 20-byte header (magic `0xC511_0001` little-endian,
//! `csi_sensing_udp/main/app_main.c:160-228`). [`Frame::parse`] accepts both
//! magics and maps ADR-018 onto the header above, so the detector path stays
//! single-sourced. Three fields do not exist on that wire and are synthesised:
//!
//! * `source_mac` → `a4:01:00:00:00:<node_id>`; the header carries only a node id.
//! * `timestamp_us` → left at 0. The caller must stamp it (see `main.rs`, which
//!   substitutes the host arrival clock) because the admission grid and every
//!   timing rule read it, and ADR-018 has no MAC timestamp field at all.
//! * `motion_active` / `presence_active` / `jitter` / `wander` → neutral. That
//!   firmware ships its verdicts in separate packets (`0xC5110F02` / `0xC5110F03`)
//!   which this consumer ignores, so the comparison column simply stays empty.
//!
//! `data_type` is likewise absent from the ADR-018 header. It is reported as
//! [`DATA_TYPE_INT8`], which is what the ESP32-S3 driver produces here:
//! `esp_radar.c:1625` only switches to int16 when `lltf_bit_mode` is set, and
//! that flag is forced `false` on every target except ESP32-C5
//! (`esp_radar.c:1571-1592`).

/// Magic of an ADR-018 CSI frame, `csi_sensing_udp/main/app_main.c:45`.
pub const ADR018_MAGIC: u32 = 0xC511_0001;
/// ADR-018 header size, `CSI_HEADER_SIZE` (`app_main.c:77`).
pub const ADR018_HEADER_LEN: usize = 20;
/// The magic as it appears on the wire, for a `starts_with` test.
pub const ADR018_MAGIC_BYTES: [u8; 4] = ADR018_MAGIC.to_le_bytes();

/// True when a datagram carries an ADR-018 header instead of `CSIU`.
///
/// `Frame::parse` already dispatches on this; callers only need it to decide
/// whether the timestamp they received is real device time or a placeholder.
pub fn is_adr018(buf: &[u8]) -> bool {
    buf.starts_with(&ADR018_MAGIC_BYTES)
}

use std::fmt;

/// Datagram magic, `csi_udp_broadcast.c:18`.
pub const MAGIC: [u8; 4] = *b"CSIU";
/// Firmware protocol version, `csi_udp_broadcast.c:19`.
pub const VERSION: u8 = 1;
pub const MAX_PAYLOAD_LEN: usize = 2048;
pub const MAX_DATAGRAM_LEN: usize = HEADER_LEN + MAX_PAYLOAD_LEN;
/// RAW frame type (carries CSI payload), `csi_udp_broadcast.c:20`.
pub const TYPE_RAW: u8 = 1;
/// RESULT frame type (header only, 100 ms cadence), `csi_udp_broadcast.c:21`.
pub const TYPE_RESULT: u8 = 2;
/// Header size in bytes; the firmware writes `sizeof(header)`.
pub const HEADER_LEN: usize = 42;
/// `WIFI_CSI_DATA_TYPE_INT8`.
pub const DATA_TYPE_INT8: u8 = 0;
/// `WIFI_CSI_DATA_TYPE_INT16`.
pub const DATA_TYPE_INT16: u8 = 1;

/// First live subcarrier of the centered HT20 band.
pub const BAND_LOW: usize = 4;
/// Last live subcarrier of the centered HT20 band.
pub const BAND_HIGH: usize = 60;
/// DC null of the centered layout.
pub const DC_BIN: usize = 32;
/// The 12 tones the detector measures on (ESPectre `DEFAULT_SUBCARRIERS`).
pub const TONES: [usize; 12] = [4, 8, 13, 18, 23, 28, 36, 41, 46, 51, 56, 60];
/// Half-width of the adjacent-bin aggregation window (`W = 5`).
pub const AGG_HALF: isize = 2;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParseError {
    TooShort { have: usize, need: usize },
    BadMagic([u8; 4]),
    UnsupportedVersion(u8),
    UnknownType(u8),
    HeaderLenMismatch(u16),
    PayloadTruncated { declared: u16, have: usize },
    PayloadLength,
    DataType(u8),
    AntennaCount(u8),
    Oversize,
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooShort { have, need } => {
                write!(f, "datagram too short: have {have} bytes, need {need}")
            }
            Self::BadMagic(m) => write!(f, "bad magic {:02x?} (not a CSIU datagram?)", m),
            Self::UnsupportedVersion(v) => write!(f, "unsupported protocol version {v}"),
            Self::UnknownType(t) => write!(f, "unknown frame type {t}"),
            Self::HeaderLenMismatch(n) => {
                write!(f, "unexpected header_len {n}, expected {HEADER_LEN}")
            }
            Self::PayloadTruncated { declared, have } => write!(
                f,
                "payload truncated: header declares {declared}, datagram carries {have}"
            ),
            Self::PayloadLength => f.write_str("invalid CSI payload length"),
            Self::DataType(kind) => write!(f, "unsupported CSI data type {kind}"),
            Self::AntennaCount(count) => write!(f, "unsupported ADR-018 antenna count {count}"),
            Self::Oversize => f.write_str("CSI datagram exceeds protocol limit"),
        }
    }
}

impl ParseError {
    pub fn label(&self) -> &'static str {
        match self {
            Self::TooShort { .. } => "short header",
            Self::BadMagic(_) => "bad magic",
            Self::UnsupportedVersion(_) => "unsupported version",
            Self::UnknownType(_) => "unknown frame type",
            Self::HeaderLenMismatch(_) => "bad header length",
            Self::PayloadTruncated { .. } => "truncated payload",
            Self::PayloadLength => "bad payload length",
            Self::DataType(_) => "unsupported data type",
            Self::AntennaCount(_) => "unsupported antenna layout",
            Self::Oversize => "oversized datagram",
        }
    }
}

impl std::error::Error for ParseError {}

/// Why a payload could not be turned into amplitudes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LayoutError {
    TooShort { bins: usize },
    Empty,
}

impl fmt::Display for LayoutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooShort { bins } => write!(
                f,
                "only {bins} subcarrier bins present, need at least {}",
                BAND_HIGH + 1
            ),
            Self::Empty => write!(f, "empty payload"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameKind {
    /// CSI payload; feeds the detector.
    Raw,
    /// Firmware FSM snapshot (legacy RESULT frame); counted, never compared.
    Result,
}

/// Decoded 42-byte header.
#[derive(Debug, Clone, Copy)]
pub struct Header {
    pub kind: FrameKind,
    #[allow(dead_code)]
    pub header_len: u16, // validated against HEADER_LEN above, kept for the wire mirror
    #[allow(dead_code)]
    pub payload_len: u16, // validated against the datagram tail above
    pub sequence: u32,
    /// Raw, still wrapping. Run it through [`TsUnwrap`] before arithmetic.
    pub timestamp_us: u32,
    pub source_mac: [u8; 6],
    pub data_type: u8,
    /// Channel the receiver captured this frame on, `0` when the firmware does
    /// not report it. Off-channel captures belong to a different subcarrier
    /// grid than the room's baseline, and only the firmware can reject them -
    /// the payload carries no channel of its own.
    pub rx_channel: u8,
    /// ESP-IDF bitrate index of the frame this CSI came from. Legacy OFDM and
    /// HT frames have different subcarrier grids, so more than one value here
    /// means two populations were averaged into one baseline.
    pub rx_rate: u8,
    /// Low 8 bits of the newest probe sequence the receiver's sink had delivered
    /// when this frame went out; `0` while the sink is disabled. Gaps in it are
    /// probes lost before the CSI path ever saw them - the emission rate, as
    /// opposed to everything the arrival-based counters can only ever measure.
    /// The same value twice in a row means two CSI samples were made from one
    /// probe, i.e. the sender's MAC retransmitted it (possible now that unicast
    /// probes are acknowledged), which is a duplicate and not an extra sounding.
    pub probe_seq8: u8,
    #[allow(dead_code)] // wire mirror: the device no longer uploads its own verdict
    pub motion_active: bool,
    #[allow(dead_code)] // wire mirror, unread for the same reason
    pub presence_active: bool,
    #[allow(dead_code)] // wire mirror: a reserved zero on the CSI-only stream
    pub jitter: f32,
    #[allow(dead_code)] // wire mirror: a reserved zero on the CSI-only stream
    pub wander: f32,
    pub raw_len: u16,
    pub valid_len: u16,
}

/// One received datagram.
#[derive(Debug, Clone)]
pub struct Frame {
    pub header: Header,
    /// Empty for RESULT frames.
    pub payload: Vec<u8>,
}

impl Frame {
    /// Parse one datagram. No resynchronisation is attempted: UDP preserves
    /// frame boundaries, so a bad datagram is dropped whole and the next
    /// `recv_from` is already a fresh frame boundary.
    pub fn parse(buf: &[u8]) -> Result<Frame, ParseError> {
        if buf.len() > HEADER_LEN + MAX_PAYLOAD_LEN {
            return Err(ParseError::Oversize);
        }
        if is_adr018(buf) {
            return Self::parse_adr018(buf);
        }
        if buf.len() < HEADER_LEN {
            return Err(ParseError::TooShort {
                have: buf.len(),
                need: HEADER_LEN,
            });
        }
        let magic: [u8; 4] = [buf[0], buf[1], buf[2], buf[3]];
        if magic != MAGIC {
            return Err(ParseError::BadMagic(magic));
        }
        let version = buf[4];
        if version != VERSION {
            return Err(ParseError::UnsupportedVersion(version));
        }
        let kind = match buf[5] {
            TYPE_RAW => FrameKind::Raw,
            TYPE_RESULT => FrameKind::Result,
            other => return Err(ParseError::UnknownType(other)),
        };
        let header_len = u16::from_le_bytes([buf[6], buf[7]]);
        if header_len as usize != HEADER_LEN {
            return Err(ParseError::HeaderLenMismatch(header_len));
        }
        let payload_len = u16::from_le_bytes([buf[8], buf[9]]);
        let rx_info = u16::from_le_bytes([buf[10], buf[11]]);
        let sequence = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
        let timestamp_us = u32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]);
        let mut source_mac = [0u8; 6];
        source_mac.copy_from_slice(&buf[20..26]);
        let header = Header {
            kind,
            header_len,
            payload_len,
            sequence,
            timestamp_us,
            source_mac,
            data_type: buf[26],
            rx_channel: (rx_info >> 8) as u8,
            rx_rate: (rx_info & 0xff) as u8,
            probe_seq8: buf[29],
            motion_active: buf[27] != 0,
            presence_active: buf[28] != 0,
            jitter: f32::from_le_bytes([buf[30], buf[31], buf[32], buf[33]]),
            wander: f32::from_le_bytes([buf[34], buf[35], buf[36], buf[37]]),
            raw_len: u16::from_le_bytes([buf[38], buf[39]]),
            valid_len: u16::from_le_bytes([buf[40], buf[41]]),
        };

        let tail = &buf[HEADER_LEN..];
        if kind == FrameKind::Result {
            // The firmware sends RESULT frames header-only
            // (`csi_udp_broadcast.c:276`), so payload_len is expected to be 0.
            if payload_len != 0 || !tail.is_empty() {
                return Err(ParseError::PayloadLength);
            }
            return Ok(Frame {
                header,
                payload: Vec::new(),
            });
        }
        if (payload_len as usize) > tail.len() {
            return Err(ParseError::PayloadTruncated {
                declared: payload_len,
                have: tail.len(),
            });
        }
        let pair_width = match header.data_type {
            DATA_TYPE_INT8 => 2,
            DATA_TYPE_INT16 => 4,
            other => return Err(ParseError::DataType(other)),
        };
        if tail.len() > MAX_PAYLOAD_LEN
            || tail.len() != payload_len as usize
            || tail.len() % pair_width != 0
            || tail.len() / pair_width <= BAND_HIGH
        {
            return Err(ParseError::PayloadLength);
        }
        Ok(Frame {
            header,
            payload: tail.to_vec(),
        })
    }

    /// Decode an ADR-018 frame from the `csi_sensing_udp` firmware
    /// (`csi_sensing_udp/main/app_main.c:160-228`).
    ///
    /// Wire layout, little-endian and unpacked, 20 bytes of header:
    ///
    /// | Off | Size | Field | Mapped to |
    /// |----:|-----:|-------|-----------|
    /// | 0 | 4 | `magic` = `0xC5110001` | dispatch key |
    /// | 4 | 1 | `node_id` | last byte of `source_mac` |
    /// | 5 | 1 | `n_antennas` | length check only (firmware always writes 1) |
    /// | 6 | 2 | `n_subcarriers` | length check only |
    /// | 8 | 4 | `freq_mhz` | dropped (the detector tunes by frame, not channel) |
    /// | 12 | 4 | `sequence` | `sequence` |
    /// | 16 | 1 | `rssi` | dropped |
    /// | 17 | 1 | `noise_floor` | dropped |
    /// | 18 | 1 | `ppdu_type` | dropped |
    /// | 19 | 1 | `flags` (bit0 40 MHz, bit5 first word sanitized) | dropped |
    /// | 20 | n | int8 I/Q pairs, `n_subcarriers * 2 * n_antennas` | `payload` |
    ///
    /// The sequence is written by the sender task *after* serialisation
    /// (`app_main.c:303-304`), so the value seen on the wire is final and can be
    /// fed to [`SeqStats`] unchanged.
    fn parse_adr018(buf: &[u8]) -> Result<Frame, ParseError> {
        if buf.len() < ADR018_HEADER_LEN {
            return Err(ParseError::TooShort {
                have: buf.len(),
                need: ADR018_HEADER_LEN,
            });
        }
        let node_id = buf[4];
        let n_antennas = buf[5];
        if n_antennas != 1 {
            return Err(ParseError::AntennaCount(n_antennas));
        }
        let n_subcarriers = u16::from_le_bytes([buf[6], buf[7]]);
        let tail = &buf[ADR018_HEADER_LEN..];
        // `n_subcarriers` is derived from the copy length in the firmware
        // (`iq_len / (2 * n_antennas)`, `app_main.c:166-167`), so a mismatch means
        // the datagram was truncated on the way here.
        let declared = n_subcarriers as usize * 2;
        if declared > tail.len() {
            return Err(ParseError::PayloadTruncated {
                declared: declared.min(u16::MAX as usize) as u16,
                have: tail.len(),
            });
        }
        if declared != tail.len() || tail.len() > MAX_PAYLOAD_LEN
            || n_subcarriers as usize <= BAND_HIGH
        {
            return Err(ParseError::PayloadLength);
        }
        let header = Header {
            kind: FrameKind::Raw,
            header_len: ADR018_HEADER_LEN as u16,
            payload_len: tail.len() as u16,
            sequence: u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]),
            // No MAC timestamp exists on this protocol: the caller stamps it.
            timestamp_us: 0,
            source_mac: node_mac(node_id),
            data_type: DATA_TYPE_INT8,
            // The 20-byte ADR-018 header carries neither the RX channel/rate nor
            // a probe sequence, so these stay at the "firmware does not report
            // it" value and every consumer must treat 0 as unknown.
            rx_channel: 0,
            rx_rate: 0,
            probe_seq8: 0,
            motion_active: false,
            presence_active: false,
            jitter: 0.0,
            wander: 0.0,
            raw_len: tail.len() as u16,
            // Unknown: esp-radar never reports the post-filter length here, and
            // nothing may index RAW with it anyway.
            valid_len: 0,
        };
        Ok(Frame {
            header,
            payload: tail.to_vec(),
        })
    }
}

/// ADR-018 only carries a 1-byte node id, but every consumer keys sources by MAC.
/// `a4:01:` echoes the `a4:` prefix real Espressif NICs carry, the tail is the
/// node id, so a mixed CSIU/ADR-018 capture still splits per emitter.
pub fn node_mac(node_id: u8) -> [u8; 6] {
    [0xa4, 0x01, 0x00, 0x00, 0x00, node_id]
}

/// Render a MAC the way ESP-IDF logs it, so host and firmware lines line up.
pub fn mac_str(mac: &[u8; 6]) -> String {
    let mut out = String::with_capacity(17);
    for (i, b) in mac.iter().enumerate() {
        if i > 0 {
            out.push(':');
        }
        out.push_str(&format!("{b:02x}"));
    }
    out
}

/// Monotonic unwrapping of the 32-bit MAC timestamp.
///
/// Implements the ESPectre rule from `detector_timing.h`: a delta at or past
/// half the counter range is a clock that went backwards rather than a real
/// gap, and counts as zero elapsed so callers ignore it instead of inventing an
/// hour of coverage. Without this, the ~71.6 minute wrap would look like a
/// 4-billion-millisecond stall.
#[derive(Debug, Default)]
pub struct TsUnwrap {
    last: Option<u32>,
    now: u64,
    pub backwards: u64,
}

impl TsUnwrap {
    pub fn is_backwards(&self, raw: u32) -> bool {
        self.last.is_some_and(|last| (raw.wrapping_sub(last) as i32) < 0)
    }

    pub fn unwrap(&mut self, raw: u32) -> u64 {
        match self.last {
            None => {
                self.last = Some(raw);
                self.now = u64::from(raw);
            }
            Some(last) => {
                // Signed reading of the modular difference absorbs the wrap.
                let delta = raw.wrapping_sub(last) as i32;
                if delta > 0 {
                    self.now += u64::from(delta as u32);
                    self.last = Some(raw);
                } else if delta < 0 {
                    self.backwards += 1;
                }
            }
        }
        self.now
    }
}

/// Per-source `seq_id` continuity, mirroring `csi_udp_track_sequence`: esp-radar
/// numbers each peer separately, so loss has to be tracked per MAC.
///
/// `lost_frames` is an **upper bound**: a datagram that arrives early makes the
/// next one look like a gap of its skip distance, and the late arrival is then
/// booked as `out_of_order` instead of refunding it. Read the two together — a
/// `lost` of a few frames next to a matching `out_of_order` is reordering, not
/// an air loss.
#[derive(Debug, Default)]
pub struct SeqStats {
    pub frames: u64,
    pub gap_events: u64,
    pub lost_frames: u64,
    pub out_of_order: u64,
    last: Option<u32>,
}

impl SeqStats {
    pub fn observe(&mut self, seq: u32) {
        self.frames += 1;
        if let Some(last) = self.last {
            // Ring arithmetic (RFC 1982): a forward hop is the *small* half of the
            // circle. `seq.wrapping_sub(last) as i64` — the previous form — stays
            // positive for every value, so a step backwards read as ~2^32 and the
            // `<= 0` branch below it was unreachable: a 40 s unicast run with three
            // reordered datagrams printed `lost=4294967296`.
            let forward = seq.wrapping_sub(last);
            if forward >= 1 << 31 || forward == 0 {
                // Behind `last` (a datagram that overtook its neighbour on the way
                // through the air) or an exact duplicate. Neither is a loss.
                self.out_of_order += 1;
                return;
            } else if forward > 1 {
                self.gap_events += 1;
                self.lost_frames += (forward - 1) as u64;
            }
        }
        self.last = Some(seq);
    }
}

/// Amplitudes extracted from one RAW payload.
#[derive(Debug, Clone, Copy)]
pub struct Amplitudes {
    /// `|I + jQ|` on the 12 detector tones.
    pub tones: [f32; 12],
    /// Mean amplitude of each tone's five-bin live-band neighbourhood (DC
    /// skipped, edges clamped to 4..60), as in ESPectre's aggregated path.
    pub aggregated: [f32; 12],
}

impl Amplitudes {
    /// Spatial coefficient of variation `std / mean` for both paths.
    ///
    /// Gain invariant by construction, which is what makes the uncompensated AGC
    /// steps in this stream harmless. `None` when a mean is degenerate (all
    /// subcarriers silent), which the caller must treat as an **invalid** slot —
    /// never as a zero, because a fabricated zero poisons the lag features.
    pub fn turbulence(&self) -> Option<(f32, f32)> {
        let cv = |values: &[f32; 12]| -> Option<f32> {
            let mean = values.iter().copied().sum::<f32>() / values.len() as f32;
            if !mean.is_finite() || mean < 1e-6 {
                return None;
            }
            let var =
                values.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / values.len() as f32;
            Some(var.sqrt() / mean)
        };
        Some((cv(&self.tones)?, cv(&self.aggregated)?))
    }
}

/// Decode a RAW payload into band amplitudes.
///
/// Supported shapes: the 64-bin centered HT20 buffer the demo produces (int8 =
/// 128 B, int16 = 256 B), and the compact LLTF band (53 bins ordered `-26..+26`),
/// which maps onto the centered layout with `centered = source + 6` so DC lands
/// on bin 32 — the same padding ESPectre applies in its normalization table.
/// Sample order inside a bin does not matter: only `|I + jQ|` is used.
pub fn extract_amplitudes(payload: &[u8], data_type: u8) -> Result<Amplitudes, LayoutError> {
    if payload.is_empty() {
        return Err(LayoutError::Empty);
    }
    let width = if data_type == DATA_TYPE_INT16 {
        2usize
    } else {
        1usize
    };
    let bins = payload.len() / (2 * width);
    let offset: isize = if bins >= 64 {
        0
    } else if bins >= 53 {
        6
    } else {
        return Err(LayoutError::TooShort { bins });
    };

    let sample = |bin: isize| -> f32 {
        let src = bin - offset;
        if src < 0 || (src as usize) >= bins {
            return 0.0;
        }
        let base = (src as usize) * 2 * width;
        let (i, q) = if width == 2 {
            let i = i16::from_le_bytes([payload[base], payload[base + 1]]);
            let q = i16::from_le_bytes([payload[base + 2], payload[base + 3]]);
            (f32::from(i), f32::from(q))
        } else {
            (payload[base] as f32, payload[base + 1] as f32)
        };
        (i * i + q * q).sqrt()
    };

    let mut tones = [0.0f32; 12];
    let mut aggregated = [0.0f32; 12];
    for (slot, tone) in TONES.iter().enumerate() {
        tones[slot] = sample(*tone as isize);

        let mut sum = 0.0f32;
        let mut count = 0u32;
        for shift in -AGG_HALF..=AGG_HALF {
            let bin = (*tone as isize) + shift;
            if bin < BAND_LOW as isize || bin > BAND_HIGH as isize || bin as usize == DC_BIN {
                continue;
            }
            sum += sample(bin);
            count += 1;
        }
        aggregated[slot] = if count > 0 {
            sum / count as f32
        } else {
            tones[slot]
        };
    }
    Ok(Amplitudes { tones, aggregated })
}

/// Bins the radio reports as exact nulls in one bin order while the other order
/// carries data there. `detect_ht20_bin_layout` counts energy in these bins to
/// tell the two conventions apart; bins 0 and 32 are null in both and are
/// therefore useless as evidence. Mirrors
/// `HT20_CLASSIC_ONLY_NULL_BINS` / `HT20_CENTERED_ONLY_NULL_BINS`
/// (`espectre/src/cpp/core/csi_format.h:46-48`).
const CLASSIC_ONLY_NULL_BINS: [usize; 6] = [29, 30, 31, 33, 34, 35];
const CENTERED_ONLY_NULL_BINS: [usize; 6] = [1, 2, 3, 61, 62, 63];

/// Bin ordering of a 64-bin HT20 payload.
///
/// The detector's tone list (`{4,8,…,60}`) and DC bin 32 are defined for
/// [`BinLayout::Centered`] (`bin = subcarrier + 32`). Classic-MAC parts — which
/// includes the ESP32-S3 the demo runs on — deliver Espressif's native
/// `0~31, -32~-1` order with DC in bin 0, where the same indices land on
/// different physical subcarriers. Reading a classic payload as centered is not
/// a harmless off-by-nothing: tone 8 becomes subcarrier +8 instead of -24.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinLayout {
    /// `bin = subcarrier + 32`, DC at bin 32. What the features expect.
    Centered,
    /// `bin = subcarrier mod 64`, DC at bin 0. Needs a half-FFT rotation.
    Classic,
    /// The guard nulls did not decide it — report rather than guess.
    Unknown,
}

impl fmt::Display for BinLayout {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            BinLayout::Centered => "centered",
            BinLayout::Classic => "classic",
            BinLayout::Unknown => "unknown",
        })
    }
}

fn sample_width(data_type: u8) -> usize {
    if data_type == DATA_TYPE_INT16 {
        2
    } else {
        1
    }
}

/// Decide the bin order from the guard nulls, exactly as
/// `detect_ht20_bin_layout()` does: the radio writes hardware nulls as exact
/// zeros, so the bins that are data under one convention and null under the
/// other settle it. Anything but a clean read is [`BinLayout::Unknown`] — a
/// wrong guess would silently retune every tone.
pub fn detect_ht20_bin_layout(payload: &[u8], data_type: u8) -> BinLayout {
    let width = sample_width(data_type) * 2;
    if payload.len() / width < 64 {
        return BinLayout::Unknown;
    }
    let live = |bin: usize| -> bool {
        let base = bin * width;
        payload[base..base + width].iter().any(|&byte| byte != 0)
    };
    let full = CLASSIC_ONLY_NULL_BINS.len();
    let classic_energy = CLASSIC_ONLY_NULL_BINS
        .iter()
        .filter(|&&bin| live(bin))
        .count();
    let centered_energy = CENTERED_ONLY_NULL_BINS
        .iter()
        .filter(|&&bin| live(bin))
        .count();
    if classic_energy == 0 && centered_energy == full {
        BinLayout::Classic
    } else if centered_energy == 0 && classic_energy == full {
        BinLayout::Centered
    } else {
        BinLayout::Unknown
    }
}

/// Rotate the first 64-bin block, which is the only one used by the detector.
/// Rotating by half the FFT size is its own inverse, so the same operation works
/// in both directions (`csi_format.h:189`). Only whole 64-bin payloads rotate: a
/// compact LLTF capture has no halves to exchange.
pub fn rotate_classic_to_centered(payload: &[u8], data_type: u8) -> Option<Vec<u8>> {
    let width = sample_width(data_type) * 2;
    if payload.len() < 64 * width || payload.len() % width != 0 {
        return None;
    }
    let mut out = payload.to_vec();
    out[..64 * width].rotate_left(32 * width);
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a 64-bin int8 payload whose nulls follow one convention.
    fn payload_with_nulls(nulls: &[usize]) -> Vec<u8> {
        let mut out = vec![0u8; 128];
        for bin in 0..64 {
            if nulls.contains(&bin) {
                continue;
            }
            out[bin * 2] = 7;
            out[bin * 2 + 1] = 9;
        }
        out
    }

    #[test]
    fn guard_nulls_tell_the_two_bin_orders_apart() {
        // Both conventions null bins 0 and 32; the deciding evidence is the pair
        // of triples that only one of them nulls.
        let centered = payload_with_nulls(&[0, 32, 1, 2, 3, 61, 62, 63]);
        assert_eq!(
            detect_ht20_bin_layout(&centered, DATA_TYPE_INT8),
            BinLayout::Centered
        );
        let classic = payload_with_nulls(&[0, 32, 29, 30, 31, 33, 34, 35]);
        assert_eq!(
            detect_ht20_bin_layout(&classic, DATA_TYPE_INT8),
            BinLayout::Classic
        );
        // Data everywhere: neither signature holds, so nothing is claimed.
        assert_eq!(
            detect_ht20_bin_layout(&[3u8; 128], DATA_TYPE_INT8),
            BinLayout::Unknown
        );
        assert_eq!(
            detect_ht20_bin_layout(&[3u8; 40], DATA_TYPE_INT8),
            BinLayout::Unknown
        );
    }

    #[test]
    fn rotating_a_classic_payload_puts_dc_where_the_tones_expect_it() {
        let classic = payload_with_nulls(&[0, 32, 29, 30, 31, 33, 34, 35]);
        let rotated = rotate_classic_to_centered(&classic, DATA_TYPE_INT8).expect("64 bins rotate");
        assert_eq!(rotated.len(), classic.len());
        assert_eq!(
            detect_ht20_bin_layout(&rotated, DATA_TYPE_INT8),
            BinLayout::Centered
        );
        // Rotation is its own inverse.
        assert_eq!(
            rotate_classic_to_centered(&rotated, DATA_TYPE_INT8).unwrap(),
            classic
        );
        // Half the payload moves: the subcarrier that classic bin 36 held
        // (-28) lands on centered bin 4, which is the first detector tone.
        assert_eq!(&rotated[4 * 2..4 * 2 + 2], &classic[36 * 2..36 * 2 + 2]);
        assert!(rotate_classic_to_centered(&[3u8; 106], DATA_TYPE_INT8).is_none());
    }

    const MAC: [u8; 6] = [0xa4, 0xcf, 0x12, 0x34, 0x56, 0x78];

    /// Build a datagram exactly the way `csi_udp_broadcast.c` does.
    fn datagram(kind: u8, seq: u32, ts: u32, mac: [u8; 6], payload: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; HEADER_LEN + payload.len()];
        out[0..4].copy_from_slice(&MAGIC);
        out[4] = VERSION;
        out[5] = kind;
        out[6..8].copy_from_slice(&(HEADER_LEN as u16).to_le_bytes());
        out[8..10].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        // (capture channel << 8) | rx rate index, and the newest probe sequence
        // the receiver's sink delivered: both reused from formerly-zero bytes.
        out[10..12].copy_from_slice(&((11u16 << 8) | 2u16).to_le_bytes());
        out[29] = 0x2a;
        out[12..16].copy_from_slice(&seq.to_le_bytes());
        out[16..20].copy_from_slice(&ts.to_le_bytes());
        out[20..26].copy_from_slice(&mac);
        out[26] = DATA_TYPE_INT8;
        out[27] = 1; // motion_active
        out[28] = 1; // presence_active
        out[30..34].copy_from_slice(&0.25f32.to_le_bytes());
        out[34..38].copy_from_slice(&0.5f32.to_le_bytes());
        out[38..40].copy_from_slice(&128u16.to_le_bytes());
        out[40..42].copy_from_slice(&104u16.to_le_bytes());
        out[HEADER_LEN..].copy_from_slice(payload);
        out
    }

    #[test]
    fn raw_header_round_trips_field_by_field() {
        let payload = vec![7u8; 128];
        let frame = Frame::parse(&datagram(TYPE_RAW, 4242, 999, MAC, &payload)).unwrap();
        let h = &frame.header;
        assert_eq!(h.kind, FrameKind::Raw);
        assert_eq!(h.sequence, 4242);
        assert_eq!(h.timestamp_us, 999);
        assert_eq!(h.source_mac, MAC);
        assert!(h.motion_active && h.presence_active);
        assert_eq!((h.jitter, h.wander), (0.25, 0.5));
        assert_eq!((h.raw_len, h.valid_len), (128, 104));
        assert_eq!((h.rx_channel, h.rx_rate, h.probe_seq8), (11, 2, 0x2a));
        assert_eq!(frame.payload.len(), 128);
    }

    #[test]
    fn a_firmware_that_reports_nothing_reads_as_unknown_not_as_channel_zero_traffic() {
        // Older firmware leaves bytes 10..12 and 29 at zero. Consumers must be
        // able to tell "not reported" from a real value, so parse must yield
        // zeros without inventing anything.
        let mut quiet = datagram(TYPE_RAW, 1, 1, MAC, &[0u8; 128]);
        quiet[10..12].copy_from_slice(&0u16.to_le_bytes());
        quiet[29] = 0;
        let h = Frame::parse(&quiet).unwrap().header;
        assert_eq!((h.rx_channel, h.rx_rate, h.probe_seq8), (0, 0, 0));
    }

    #[test]
    fn result_frames_never_carry_a_payload() {
        let frame = Frame::parse(&datagram(TYPE_RESULT, 7, 100, MAC, &[])).unwrap();
        assert_eq!(frame.header.kind, FrameKind::Result);
        assert!(frame.payload.is_empty());
    }

    #[test]
    fn foreign_or_truncated_datagrams_are_rejected_whole() {
        let mut foreign = datagram(TYPE_RAW, 1, 1, MAC, &[0u8; 128]);
        foreign[0] = b'X';
        assert!(matches!(
            Frame::parse(&foreign),
            Err(ParseError::BadMagic(m)) if m == *b"XSIU"
        ));
        assert!(matches!(
            Frame::parse(&[0u8; 10]),
            Err(ParseError::TooShort { have: 10, need: 42 })
        ));

        let mut cut = datagram(TYPE_RAW, 1, 1, MAC, &[0u8; 10]);
        cut.truncate(HEADER_LEN + 4); // header still claims a 10-byte payload
        assert!(matches!(
            Frame::parse(&cut),
            Err(ParseError::PayloadTruncated {
                declared: 10,
                have: 4
            })
        ));
    }

    #[test]
    fn timestamp_wrap_advances_forward_and_backwards_clocks_are_ignored() {
        let mut ts = TsUnwrap::default();
        assert_eq!(ts.unwrap(0xFFFF_FFF0), 0xFFFF_FFF0);
        // Wrapped by 0x20 us: must land just past 2^32, not restart at 32.
        assert_eq!(ts.unwrap(0x0000_0010), 0x1_0000_0010);
        let before = ts.now;
        assert_eq!(ts.unwrap(0x0000_0010u32.wrapping_sub(100)), before);
        assert_eq!(ts.backwards, 1);
        assert_eq!(ts.unwrap(0x0000_0020), before + 16);
    }

    #[test]
    fn sequence_gaps_are_counted_per_source_semantics() {
        let mut seq = SeqStats::default();
        for value in [1u32, 2, 5, 5, 7] {
            seq.observe(value);
        }
        assert_eq!(seq.frames, 5);
        assert_eq!(seq.gap_events, 2);
        assert_eq!(seq.lost_frames, 3);
        assert_eq!(seq.out_of_order, 1, "the repeated 5 is not a new frame");
    }

    #[test]
    fn a_step_backwards_is_reordering_not_a_four_gigabyte_gap() {
        // The regression this pins: `wrapping_sub` cast to i64 stays positive, so
        // this sequence used to report gap_events=1 and lost_frames=2^32-2 while
        // out_of_order stayed 0 forever.
        let mut seq = SeqStats::default();
        for value in [3u32, 2] {
            seq.observe(value);
        }
        assert_eq!(seq.gap_events, 0, "a late datagram is not a gap");
        assert_eq!(seq.lost_frames, 0);
        assert_eq!(seq.out_of_order, 1);
    }

    #[test]
    fn sequence_numbers_keep_counting_across_the_u32_wrap() {
        let mut seq = SeqStats::default();
        seq.observe(u32::MAX - 1);
        seq.observe(u32::MAX);
        seq.observe(1); // skipped 0 → one genuine loss across the wrap
        assert_eq!(seq.gap_events, 1);
        assert_eq!(seq.lost_frames, 1);
        assert_eq!(
            seq.out_of_order, 0,
            "the wrap itself must not look backwards"
        );
    }

    #[test]
    fn mac_rendering_matches_esp_idf_logging() {
        assert_eq!(mac_str(&MAC), "a4:cf:12:34:56:78");
    }

    #[test]
    fn amplitudes_and_band_cv_match_hand_computed_values() {
        // Bin b carries I = b + 1, Q = 0, so amplitude is the bin number plus one.
        let mut payload = vec![0u8; 128];
        for bin in 0..64 {
            payload[2 * bin] = (bin + 1) as u8;
        }
        let amps = extract_amplitudes(&payload, DATA_TYPE_INT8).unwrap();
        assert_eq!(amps.tones[0], 5.0, "tone 4 -> amplitude 5");
        assert_eq!(amps.tones[1], 9.0, "tone 8 -> amplitude 9");
        // Tone 4 sits at the band edge, so its five-bin window is clamped to 4..6.
        assert_eq!(amps.aggregated[0], (5.0 + 6.0 + 7.0) / 3.0);
        // Tone 36 is far from DC, so all five bins contribute.
        assert_eq!(amps.aggregated[6], (35.0 + 36.0 + 37.0 + 38.0 + 39.0) / 5.0);
        let (cv, cv_aggr) = amps.turbulence().unwrap();
        // std/mean over [5,9,14,19,24,29,37,42,47,52,57,61] is about 0.55.
        assert!((cv - 0.5547).abs() < 0.01, "band CV was {cv}");
        assert!(cv_aggr > 0.4, "aggregated CV was {cv_aggr}");
    }

    #[test]
    fn flat_band_reads_as_zero_turbulence_and_dc_is_skipped_in_aggregation() {
        let mut payload = vec![0u8; 128];
        for bin in 0..64 {
            payload[2 * bin] = 42;
        }
        let amps = extract_amplitudes(&payload, DATA_TYPE_INT8).unwrap();
        assert!(
            amps.turbulence().unwrap().0.abs() < 1e-6,
            "flat band must be turbulence-free"
        );

        // A DC spike must not leak into tone 31..33 neighbourhoods. Tone 28's window
        // is bins 26..30, so it stays at the flat level even though bin 32 is loud.
        payload[2 * DC_BIN] = 120;
        let amps = extract_amplitudes(&payload, DATA_TYPE_INT8).unwrap();
        assert_eq!(
            amps.aggregated[5], 42.0,
            "DC bin must be excluded from aggregation"
        );
        assert_eq!(amps.tones[6], 42.0);
    }

    #[test]
    fn silent_payload_is_invalid_rather_than_zero() {
        // Returning 0 here would fabricate a perfect (turbulence-free) room out of a
        // dead link, so the slot has to stay empty instead.
        let payload = vec![0u8; 128];
        assert!(extract_amplitudes(&payload, DATA_TYPE_INT8)
            .unwrap()
            .turbulence()
            .is_none());
    }

    #[test]
    fn compact_lltf_maps_onto_the_centered_band() {
        // 53 bins ordered -26..+26: centered tone 36 must read source bin 30, while
        // tone 60 lies outside the LLTF band.
        let mut payload = vec![0u8; 106];
        payload[2 * 30] = 10;
        let amps = extract_amplitudes(&payload, DATA_TYPE_INT8).unwrap();
        assert_eq!(amps.tones[6], 10.0);
        assert_eq!(amps.tones[11], 0.0, "tone 60 is out of band for LLTF");
        assert_eq!(
            amps.aggregated[6], 2.0,
            "only one of five bins carries energy"
        );
    }

    #[test]
    fn int16_payloads_are_read_as_four_bytes_per_bin() {
        let mut payload = vec![0u8; 64 * 4];
        payload[4 * 4] = 3; // bin 4, I low byte
        payload[4 * 4 + 2] = 4; // bin 4, Q low byte
        let amps = extract_amplitudes(&payload, DATA_TYPE_INT16).unwrap();
        assert_eq!(amps.tones[0], 5.0);
    }

    #[test]
    fn too_few_bins_is_reported_not_guessed() {
        assert!(matches!(
            extract_amplitudes(&[0u8; 32], DATA_TYPE_INT8),
            Err(LayoutError::TooShort { bins: 16 })
        ));
        assert!(matches!(
            extract_amplitudes(&[], DATA_TYPE_INT8),
            Err(LayoutError::Empty)
        ));
    }

    /// Build an ADR-018 datagram the way `csi_sensing_udp/main/app_main.c` does.
    fn adr018_datagram(node_id: u8, seq: u32, payload: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; ADR018_HEADER_LEN + payload.len()];
        out[0..4].copy_from_slice(&ADR018_MAGIC_BYTES);
        out[4] = node_id;
        out[5] = 1; // n_antennas
        out[6..8].copy_from_slice(&((payload.len() / 2) as u16).to_le_bytes());
        out[8..12].copy_from_slice(&2437u32.to_le_bytes()); // freq_mhz
        out[12..16].copy_from_slice(&seq.to_le_bytes());
        out[16] = -55i8 as u8; // rssi
        out[17] = -95i8 as u8; // noise_floor
        out[20..].copy_from_slice(payload);
        out
    }

    #[test]
    fn adr018_datagrams_reach_the_same_frame_type() {
        let payload = payload_with_nulls(&[0, 32, 1, 2, 3, 61, 62, 63]);
        let datagram = adr018_datagram(7, 4242, &payload);
        assert!(is_adr018(&datagram));
        let frame = Frame::parse(&datagram).expect("ADR-018 framing must parse");
        assert_eq!(frame.header.kind, FrameKind::Raw);
        assert_eq!(frame.header.sequence, 4242);
        assert_eq!(frame.header.source_mac, node_mac(7));
        assert_eq!(frame.header.data_type, DATA_TYPE_INT8);
        // The protocol carries neither a verdict nor a MAC timestamp.
        assert!(!frame.header.motion_active);
        assert_eq!(frame.header.timestamp_us, 0);
        assert_eq!(frame.payload, payload);
        // ...and the payload feeds the detector exactly like a CSIU one.
        assert_eq!(
            detect_ht20_bin_layout(&frame.payload, frame.header.data_type),
            BinLayout::Centered
        );
        assert!(extract_amplitudes(&frame.payload, frame.header.data_type).is_ok());
    }

    #[test]
    fn adr018_malformed_datagrams_are_rejected_whole() {
        let payload = payload_with_nulls(&[0, 32, 1, 2, 3, 61, 62, 63]);
        let pkt = adr018_datagram(1, 1, &payload);
        // Shorter than the header itself.
        assert!(matches!(
            Frame::parse(&pkt[..ADR018_HEADER_LEN - 1]),
            Err(ParseError::TooShort { .. })
        ));
        // Header intact, payload clipped: dropped whole, never rescanned.
        let mut cut = pkt.clone();
        cut.truncate(ADR018_HEADER_LEN + 40);
        assert!(matches!(
            Frame::parse(&cut),
            Err(ParseError::PayloadTruncated { .. })
        ));
        // Empty payload is not a CSI frame either.
        let empty = adr018_datagram(1, 2, &[]);
        assert!(matches!(
            Frame::parse(&empty),
            Err(ParseError::PayloadLength)
        ));
        // A CSIU datagram must still be routed to the 42-byte parser.
        let csiu = datagram(TYPE_RAW, 1, 1, MAC, &payload);
        assert!(!is_adr018(&csiu));
        assert_eq!(
            Frame::parse(&csiu)
                .expect("CSIU still parses")
                .header
                .source_mac,
            MAC
        );
    }
}
