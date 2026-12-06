//! Per-source pipeline: slot admission and detector feed.
//!
//! One [`Source`] exists per observed `source_mac` (the demo broadcasts for the
//! connected AP plus two configured peers, so expect up to three). Keeping them
//! separate matters because esp-radar numbers each peer independently and each
//! peer has its own channel state — averaging two peers into one detector would
//! blur exactly the difference this tool is measuring.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use crate::csiu::{
    detect_ht20_bin_layout, extract_amplitudes, rotate_classic_to_centered, BinLayout, Header,
    SeqStats, TsUnwrap,
};
use crate::detect::{
    window_ms_for_slots, window_slots_without_slack, Config, Detector, Eval, Sample, MIN_OCCUPANCY,
};

/// Everything worth knowing about the link itself, kept next to the verdict so a
/// stalled reading can be attributed to the link rather than to the algorithm.
#[derive(Debug, Default)]
pub struct Stats {
    pub raw_frames: u64,
    /// CSIU RESULT frames (type=2) seen. The firmware no longer uploads them, and
    /// nothing is compared with them any more — the counter only lets a run prove
    /// that what it received was CSI only.
    pub result_frames: u64,
    pub admitted: u64,
    /// Payloads that decoded but produced a degenerate CV.
    pub invalid_samples: u64,
    /// Frames that arrived after their slot had already been committed.
    pub stale: u64,
    /// Frames discarded because another frame held the slot closer to its centre.
    pub excess: u64,
    pub gap_clears: u64,
    pub layout_errors: u64,
    /// Payloads whose guard nulls proved the centered bin order.
    pub layout_centered: u64,
    /// Payloads read in Espressif's classic order (DC in bin 0) and rotated.
    pub layout_classic: u64,
    /// Payloads whose bin order the guard nulls could not decide.
    pub layout_unknown: u64,
    pub seq: SeqStats,
    pub ts_backwards: u64,
    pub first_ts: Option<u64>,
    pub last_ts: Option<u64>,
    /// Host clock of the last frame that reached the ring, so a verdict can be
    /// marked stale when the stream stops while the window is still full.
    pub last_admitted: Option<Instant>,
    /// How many times the slot grid was retuned to the measured rate
    /// (`--pps auto`). The first tuning measures the whole stream; each later one
    /// measures only the arrivals since the previous tuning, and only ever raises
    /// the grid unless the window's measured occupancy fell under the scoring floor
    /// (see `main::retarget_to_rate`). More than a few means the stream is
    /// not steady and the operator should pin `--pps` explicitly.
    pub retargets: u32,
    /// Rate-tuning baseline: the arrival counters as of the last retune, so a repeat
    /// tuning cannot be vetoed or dragged by the stretch of stream it is correcting.
    /// `None`/zero until the first retune, when the whole stream is the window.
    pub rate_base_ts: Option<u64>,
    pub rate_base_distinct: u64,
    pub rate_base_raw: u64,
    pub rate_base_gaps: [u64; 6],
    /// Per-slot window occupancy **measured** by the ring since the last grid retune:
    /// ticks counted, their sum, and the worst of them.
    ///
    /// The grid search predicts this figure from the arrival histogram (`window_occupancy`
    /// in `main.rs`) and then promises it out loud ("预测最差窗口占用 100%"). Nothing in
    /// the tool used to check that promise: on a real V5 stream the predicted grid ran at
    /// a measured 0.82 (10th percentile) with 162 of 885 ticks under the 85% confidence
    /// bar, and the log still said the window would be full. These three counters are the
    /// ring's own answer, and the evidence a rate number cannot supply — a grid can match
    /// the measured rate perfectly and still be too fine for the link to fill.
    ///
    /// Reset with the grid: occupancy belongs to the slot size that produced it.
    ///
    /// `occ_starved` counts the ticks under [`MIN_OCCUPANCY`] — the ones that could not
    /// be scored for want of slots. A single such tick is a hiccup on any link; the grid
    /// is only moved on a stretch of them.
    pub occ_ticks: u64,
    pub occ_sum: f64,
    pub occ_starved: u64,
    pub occ_worst: Option<f32>,
    /// Distinct device timestamps seen — the number of actual CSI *samples*.
    ///
    /// Packets are what the link delivers; instants are what a slot grid can ever
    /// fill. A broadcaster that forwards one sample as several packets repeats its
    /// timestamp, and then the two counts differ by a factor the window feels
    /// directly as missing slots, so they are kept apart instead of collapsed into
    /// one number called "pps".
    pub distinct_ts: u64,
    /// Packets that repeated the previous packet's timestamp.
    pub ts_repeats: u64,
    /// Arrival structure: gaps between consecutive packet timestamps, bucketed in ms
    /// as `<1, 1-5, 5-20, 20-50, 50-100, >=100`. The two ways a stream starves the
    /// grid look identical in a rate and are opposite in cause — samples sharing one
    /// timestamp (`ts_repeats` grows, bucket 0 stays empty) versus genuine samples
    /// delivered in tight bursts (bucket 0 fills, then a long gap) — and they need
    /// different fixes, so both shapes are recorded.
    pub ts_gaps: [u64; 6],
    /// Timestamp of the previous raw packet, which the two counters above compare
    /// against. Packets, not admitted frames: this describes the link.
    pub last_raw_ts: Option<u64>,
    /// Packets whose payload is **byte for byte** the previous packet's.
    ///
    /// A fresh resample always carries this receiver's own noise in every tone, so
    /// an exact repeat is not a second measurement — it is the same 802.11 frame
    /// heard twice, a MAC retransmission the sniffer cannot tell apart from a new
    /// one. Distinct device timestamps do not rule it out either: the driver stamps
    /// every reception anew, which is why `ts_repeats` stayed at 0 while the window
    /// still starved. Copies cannot fill a second slot, they only weight the slot
    /// they land in by the retry count, so occupancy falls *and* the level of what
    /// remains tracks the link's retry state instead of the room.
    pub payload_repeats: u64,
    /// ... of those, the ones stamped within 2 ms of the original: a retransmission
    /// follows SIFS + ACK and lands microseconds later, while a broadcaster that
    /// genuinely forwards the same buffer twice does so on its own millisecond clock.
    pub payload_repeats_close: u64,
}

impl Stats {
    /// Measured CSI rate from the device timestamps, which is what the slot grid
    /// and the trained weights actually need to match.
    pub fn effective_pps(&self) -> f64 {
        match (self.first_ts, self.last_ts) {
            (Some(first), Some(last)) if last > first && self.admitted > 1 => {
                self.admitted as f64 * 1_000_000.0 / (last - first) as f64
            }
            _ => 0.0,
        }
    }

    /// Rate at which frames actually arrived, counting the ones the grid dropped.
    ///
    /// `effective_pps` is measured over *admitted* frames, so a grid that is too
    /// slow agrees with itself: 45 frames/s offered to a 20 pps grid reports 20 and
    /// the retune would never fire. Retuning has to be driven by what the link
    /// delivered, which is what this counts.
    pub fn arrival_pps(&self) -> f64 {
        match (self.first_ts, self.last_ts) {
            (Some(first), Some(last)) if last > first && self.raw_frames > 1 => {
                self.raw_frames as f64 * 1_000_000.0 / (last - first) as f64
            }
            _ => 0.0,
        }
    }

    /// Rate of *distinct* device timestamps. A grid faster than this cannot be
    /// filled no matter how the slots are chosen, so whenever this sits well below
    /// [`Self::arrival_pps`] the surplus packets are duplicates of a sample rather
    /// than extra measurements.
    pub fn sample_pps(&self) -> f64 {
        match (self.first_ts, self.last_ts) {
            (Some(first), Some(last)) if last > first && self.distinct_ts > 1 => {
                self.distinct_ts as f64 * 1_000_000.0 / (last - first) as f64
            }
            _ => 0.0,
        }
    }
    /// The arrivals a tuning should be measured on: everything since the last retune,
    /// or the whole stream before the first one. `(span_us, distinct samples, gaps)`.
    ///
    /// Without this, the rate justifying a repeat tuning is an average over the whole
    /// run *including* the grid it is about to correct, so it converges towards the
    /// value it is supposed to be escaping and never escapes it.
    ///
    /// It is still an average over everything since that tuning, so the first repeat
    /// lands between the old rate and the new one and the grid walks towards the
    /// stream in a few steps: each tuning re-anchors the baseline, and `RETUNE_MAX`
    /// bounds the walk.
    pub fn rate_window(&self) -> Option<(u64, u64, [u64; 6])> {
        let first = match self.rate_base_ts {
            Some(base) => base,
            None => self.first_ts?,
        };
        let last = self.last_ts?;
        if last <= first {
            return None;
        }
        let gaps = std::array::from_fn(|i| self.ts_gaps[i].saturating_sub(self.rate_base_gaps[i]));
        Some((
            last - first,
            self.distinct_ts.saturating_sub(self.rate_base_distinct),
            gaps,
        ))
    }

    /// Distinct samples per second over [`Self::rate_window`].
    pub fn rate_window_pps(&self) -> f64 {
        match self.rate_window() {
            Some((span, samples, _)) if samples > 1 => samples as f64 * 1_000_000.0 / span as f64,
            _ => 0.0,
        }
    }

    /// Packets per second over the same span as [`Self::rate_window`], for the
    /// message that has to explain the difference between packets and samples.
    pub fn rate_window_arrival_pps(&self) -> f64 {
        match self.rate_window() {
            Some((span, _, _)) if self.raw_frames > self.rate_base_raw => {
                (self.raw_frames - self.rate_base_raw) as f64 * 1_000_000.0 / span as f64
            }
            _ => 0.0,
        }
    }

    /// Record the ring's per-slot occupancy for one tick, and return nothing.
    ///
    /// Sampled from the ring rather than from an [`Eval`] because the ticks worth
    /// knowing about are the ones the detector refused to score: a window too empty to
    /// score never produces a row, which is exactly how a grid too fine for the link
    /// stayed invisible behind a promise of 100%.
    pub fn note_occupancy(&mut self, occupancy: f32) {
        self.occ_ticks += 1;
        self.occ_sum += f64::from(occupancy);
        if occupancy < MIN_OCCUPANCY {
            self.occ_starved += 1;
        }
        self.occ_worst = Some(match self.occ_worst {
            Some(worst) => worst.min(occupancy),
            None => occupancy,
        });
    }

    /// `(mean, worst)` measured occupancy since the last grid retune, or `None` while
    /// no full window has been measured yet.
    pub fn occupancy_window(&self) -> Option<(f64, f32)> {
        if self.occ_ticks == 0 {
            return None;
        }
        Some((self.occ_sum / self.occ_ticks as f64, self.occ_worst?))
    }

    /// The arrival histogram as one compact field, in ms.
    /// Share of the packets received since the first that repeat the previous payload
    /// byte for byte — reported as a rate, because the decision is a threshold one:
    /// a few percent is the odd retry on a busy channel and can be ignored, tens of
    /// percent means the copies are what the window is starving on and the fix is
    /// upstream (the sender's link to the AP), not in any window constant.
    pub fn payload_repeat_share(&self) -> f64 {
        let pairs = self.raw_frames.saturating_sub(1);
        if pairs == 0 {
            0.0
        } else {
            self.payload_repeats as f64 / pairs as f64
        }
    }

    pub fn ts_gap_summary(&self) -> String {
        const BUCKETS: [&str; 6] = ["<1", "1-5", "5-20", "20-50", "50-100", ">=100"];
        let body: Vec<String> = BUCKETS
            .iter()
            .zip(self.ts_gaps.iter())
            .map(|(label, count)| format!("{label}:{count}"))
            .collect();
        format!("[{}]", body.join(" "))
    }
}

/// Bucket for an inter-packet gap, matching [`Stats::ts_gaps`]. Public so the
/// bucket edges are testable: every one of these bounds was an exclusive range once,
/// which silently filed a 999 µs gap in the `>=100ms` bucket.
pub fn ts_gap_bucket(gap_us: u64) -> usize {
    match gap_us {
        0..=999 => 0,
        1_000..=4_999 => 1,
        5_000..=19_999 => 2,
        20_000..=49_999 => 3,
        50_000..=99_999 => 4,
        _ => 5,
    }
}

/// One frame per slot, closest to the slot centre wins, with a two-slot commit
/// horizon so a late frame can still claim the slot it belongs to.
///
/// Upstream solves the same problem with an explicit "the loser may take the
/// neighbouring free slot" rule; rounding to the nearest slot plus the horizon
/// reaches the same outcome in the common case without a second queue.
#[derive(Debug)]
pub struct Admission {
    slot_us: i64,
    base: Option<i64>,
    pending: BTreeMap<u64, (i64, Sample)>,
    newest: Option<u64>,
    committed: u64,
}

impl Admission {
    pub fn new(target_pps: u32) -> Admission {
        let pps = i64::from(target_pps.clamp(1, 1_000_000));
        Admission {
            slot_us: (1_000_000 + pps / 2) / pps,
            base: None,
            pending: BTreeMap::new(),
            newest: None,
            committed: 0,
        }
    }

    /// Offer a decoded sample stamped with an unwrapped device timestamp.
    /// Returns the slots that just aged out of the horizon (oldest first, `None`
    /// where nothing was admitted) plus how many frames were dropped on the way.
    pub fn offer(&mut self, ts_us: u64, sample: Sample) -> Offered {
        let base = match self.base {
            Some(b) => b,
            None => {
                self.base = Some(ts_us as i64);
                ts_us as i64
            }
        };
        let rel = ts_us as i64 - base;
        if rel < 0 {
            // Timestamp older than the first frame ever seen: keep it out of the grid.
            return Offered::default();
        }
        let slot = ((rel + self.slot_us / 2) / self.slot_us) as u64;
        let center = base + (slot as i64) * self.slot_us;
        let dist = (ts_us as i64 - center).abs();

        let mut out = Offered::default();
        if slot < self.committed {
            out.stale = 1;
            return out; // already handed to the detector
        }
        match self.pending.get(&slot) {
            Some((best_dist, _)) if *best_dist <= dist => out.excess = 1,
            Some(_) => {
                self.pending.insert(slot, (dist, sample));
                // The previous holder of the slot lost the comparison.
                out.excess = 1;
            }
            None => {
                self.pending.insert(slot, (dist, sample));
            }
        }
        if self.newest.map(|n| slot > n).unwrap_or(true) {
            self.newest = Some(slot);
        }

        // Commit horizon: a slot stays open until two later slots have been seen, so
        // a frame that arrives late relative to its own slot can still win it.
        // `checked_sub` matters: with only slots 0 and 1 seen, saturating the
        // subtraction would commit slot 0 immediately and leave it unprotected.
        let Some(horizon) = self.newest.unwrap().checked_sub(2) else {
            return out;
        };
        if self.committed <= horizon {
            let newer = self.pending.split_off(&(horizon + 1));
            let ready = std::mem::replace(&mut self.pending, newer);
            out.committed.extend(ready.into_iter().map(|(slot, (_, sample))| (slot, Some(sample))));
            // Detector::push already fills or clears missing slots in bulk. A
            // trailing empty slot is enough to advance it to the commit horizon.
            if !out.committed.last().is_some_and(|(slot, _)| *slot == horizon) {
                out.committed.push((horizon, None));
            }
            self.committed = horizon + 1;
        }
        out
    }
}

/// What one [`Admission::offer`] produced.
#[derive(Debug, Default)]
pub struct Offered {
    pub committed: Vec<(u64, Option<Sample>)>,
    pub stale: u64,
    pub excess: u64,
}

/// One evaluation tick's evidence: the host verdict and what it was scored from.
#[derive(Debug, Clone)]
pub struct Row {
    pub mac: [u8; 6],
    /// Seconds since this tool started receiving, wall clock.
    pub t_s: f64,
    /// `None` while the detector refuses to score (window not filled / occupancy low).
    pub eval: Option<Eval>,
    /// `(valid_slots, window_slots, needed_slots)` at this tick, so an unscored tick
    /// can say *which* rule blocked it instead of leaving "窗口未满或已停流" to be
    /// guessed at — the difference between "still filling", "can never fill at this
    /// rate" and "the stream stopped" is the whole question when nothing is printed.
    pub readiness: (usize, usize, usize),
    /// `(slots received, slots a window needs)` when `eval` is `None`. Kept apart from
    /// [`Row::readiness`] on purpose: readiness counts *evidence* over whichever is larger
    /// of the two, so a tick blocked by a half-filled ring prints an evidence count that
    /// already satisfies its own rule. Filling the ring resolves by itself within a window;
    /// evidence short inside a full ring means the emitter is silent. Only the second is a
    /// fault, so the blocked line has to be able to tell them apart.
    pub ring: (usize, usize),
    /// Seconds since the last frame reached the ring, once past the 2 s the stream
    /// counts as stopped. `Some` is therefore the reason `eval` is `None` even though
    /// the window is full of an old room state.
    pub stalled_s: Option<f64>,
}

/// Per-MAC pipeline.
pub struct Source {
    pub mac: [u8; 6],
    pub det: Detector,
    /// The window length this source was **configured** with, before any grid retune
    /// lengthened it for a slow grid. [`Source::retarget`] recomputes from this instead
    /// of stretching the current value, so one slow grid cannot leave every later, faster
    /// grid verdicting on the long window the slow one needed.
    configured_window_ms: u32,
    adm: Admission,
    ts: TsUnwrap,
    last_sequence: Option<u32>,
    last_packet_at: Option<Instant>,
    last_retune_check: Option<Instant>,
    channel: Option<u8>,
    channel_candidate: Option<(u8, u8)>,
    /// The previous RAW payload, kept only to notice a byte-identical repeat.
    /// Copying 256 bytes per packet is the entire cost of telling "the same frame
    /// heard again" apart from "the room measured twice" — something no timestamp
    /// counter can do, because the driver stamps every reception anew.
    last_raw_payload: Vec<u8>,
    pub stats: Stats,
    pub started: Instant,
    pub evals: u64,
}

impl Source {
    pub fn new(mac: [u8; 6], cfg: Config) -> Source {
        let adm = Admission::new(cfg.target_pps);
        let configured_window_ms = cfg.window_ms;
        let det = Detector::new(cfg);
        Source {
            mac,
            det,
            configured_window_ms,
            adm,
            ts: TsUnwrap::default(),
            last_sequence: None,
            last_packet_at: None,
            last_retune_check: None,
            channel: None,
            channel_candidate: None,
            last_raw_payload: Vec::new(),
            stats: Stats::default(),
            started: Instant::now(),
            evals: 0,
        }
    }

    /// Retune the slot grid and the detector window to a measured rate, and return
    /// the new window length in slots.
    ///
    /// The window, the autocorrelation lag and every calibration sample are
    /// counted in slots, so a rate change means starting the detector again:
    /// carrying the old ring over would score a window that mixes two different
    /// physical quantities, which is the very error the retune exists to remove.
    /// The link counters survive — they are not a function of the grid — and so does
    /// the calibration, which is a function of wall-clock medians (see
    /// [`detect::Detector::carry_calibration_from`]).
    /// The arrival counters are re-baselined so the next tuning is measured on the
    /// stream that follows this one, not on the average that includes it.
    pub fn retarget(&mut self, pps: u32) -> usize {
        let mut cfg = self.det.config().clone();
        cfg.target_pps = pps.max(1);
        // A grid this slow needs a window long enough for the features to have
        // anything to count: at 8 pps the configured 1 s is 8 slots, exactly the
        // floor both features demand, which would demand 100% occupancy to score
        // anything at all.
        //
        // The floor is applied to the **configured** length, not stretched off the current
        // one: the current one may itself be a floor left by a slower grid. Measured at 6 pps
        // that floor is 2 s, and a grid that later delivers 60 pps would then verdict on 2 s
        // of history for the rest of the run — entry and leave latency are exactly what that
        // costs, and the run would carry it from a rate the stream no longer delivers.
        cfg.window_ms = self.configured_window_ms.max(window_ms_for_slots(
            cfg.target_pps,
            window_slots_without_slack(),
        ));
        let prior = std::mem::replace(&mut self.det, Detector::new(cfg));
        self.det.carry_calibration_from(&prior);
        self.adm = Admission::new(pps.max(1));
        self.stats.retargets += 1;
        self.stats.rate_base_ts = self.stats.last_ts;
        self.stats.rate_base_distinct = self.stats.distinct_ts;
        self.stats.rate_base_raw = self.stats.raw_frames;
        self.stats.rate_base_gaps = self.stats.ts_gaps;
        // The measured occupancy describes the grid being abandoned, not the one that
        // replaces it, so the next tuning is judged on its own arrivals — same reason
        // the rate baseline moves.
        self.stats.occ_ticks = 0;
        self.stats.occ_sum = 0.0;
        self.stats.occ_starved = 0;
        self.stats.occ_worst = None;
        self.det.window()
    }

    pub fn capture_channel(&self) -> Option<u8> {
        self.channel
    }

    pub fn retune_due(&mut self, now: Instant) -> bool {
        if self.last_retune_check.is_some_and(|last| now.duration_since(last) < Duration::from_secs(1)) {
            return false;
        }
        self.last_retune_check = Some(now);
        true
    }

    pub fn restart_stream(&mut self) {
        let cfg = self.det.config().clone();
        let prior = std::mem::replace(&mut self.det, Detector::new(cfg));
        self.det.carry_calibration_from(&prior);
        self.adm = Admission::new(self.det.config().target_pps);
        self.ts = TsUnwrap::default();
        self.stats = Stats::default();
        self.evals = 0;
        self.last_sequence = None;
        self.last_packet_at = None;
        self.last_retune_check = None;
        self.channel_candidate = None;
        self.last_raw_payload.clear();
    }

    /// Count a CSIU RESULT frame (type=2).
    ///
    /// The firmware used to publish its own `motion_active` / `presence_active` /
    /// `jitter` in these frames and the tool compared them tick by tick. The device
    /// now uploads CSI only, so nothing is cached or compared: the frame is counted so
    /// a run can still prove which wire it was fed.
    pub fn on_result(&mut self, _header: &Header) {
        self.stats.result_frames += 1;
    }

    /// Feed one RAW payload. `jitter` is the optional firmware motion measurement
    /// (`detect::Fusion::Jitter`); the CSI-only wire carries none — the header field
    /// is a reserved zero — so callers pass `None` and the detector scores the ratio
    /// pair.
    ///
    /// Returns a message the first time a payload layout is not understood, so the
    /// operator is told once instead of a hundred times a second.
    pub fn on_raw(
        &mut self,
        payload: &[u8],
        header: &Header,
        jitter: Option<f32>,
        received: Instant,
    ) -> Option<String> {
        let sequence_back = self.last_sequence.is_some_and(|last| {
            (header.sequence.wrapping_sub(last) as i32) < 0
        });
        let idle = self.last_packet_at.is_some_and(|at| {
            received.duration_since(at) >= Duration::from_secs(1)
        });
        if self.ts.is_backwards(header.timestamp_us) && sequence_back
            && header.sequence < 100 && idle
        {
            self.restart_stream();
        }

        if self.ts.is_backwards(header.timestamp_us) {
            self.stats.raw_frames += 1;
            self.stats.seq.observe(header.sequence);
            self.ts.unwrap(header.timestamp_us);
            self.stats.ts_backwards = self.ts.backwards;
            self.stats.stale += 1;
            return None;
        }

        let mut channel_notice = None;
        if header.rx_channel != 0 {
            if let Some(previous) = self.channel.filter(|previous| *previous != header.rx_channel) {
                let seen = self.channel_candidate
                    .filter(|(channel, _)| *channel == header.rx_channel)
                    .map_or(1, |(_, count)| count + 1);
                if seen < 3 {
                    self.channel_candidate = Some((header.rx_channel, seen));
                    return None;
                }
                self.restart_stream();
                self.det.forget_presence_calibration();
                channel_notice = Some(format!(
                    "capture channel changed {previous} -> {}; room baseline needs remeasurement",
                    header.rx_channel,
                ));
            }
            self.channel = Some(header.rx_channel);
            self.channel_candidate = None;
        }
        self.stats.raw_frames += 1;
        self.stats.seq.observe(header.sequence);
        if !sequence_back || self.last_sequence.is_none() {
            self.last_sequence = Some(header.sequence);
        }
        self.last_packet_at = Some(received);
        let ts = self.ts.unwrap(header.timestamp_us);
        self.stats.ts_backwards = self.ts.backwards;
        self.stats.first_ts.get_or_insert(ts);
        self.stats.last_ts = Some(ts);
        // Arrival structure of the *packets*, counted before anything can reject
        // them: whether the link's shortfall is duplicates of one sample or real
        // samples bunched together decides the fix, and a rate alone cannot tell the
        // two apart.
        let raw_gap = match self.stats.last_raw_ts {
            Some(prev) if prev == ts => {
                self.stats.ts_repeats += 1;
                Some(0u64)
            }
            Some(prev) => {
                let gap = ts.saturating_sub(prev);
                self.stats.ts_gaps[ts_gap_bucket(gap)] += 1;
                self.stats.distinct_ts += 1;
                Some(gap)
            }
            None => {
                self.stats.distinct_ts += 1;
                None
            }
        };
        // The payload tells the one thing timestamps cannot: whether this is a
        // second measurement or the first one heard again. Every tone of a real
        // resample moves with the receiver's own noise, so nothing but a replayed
        // buffer is byte-identical — and each retransmission is stamped as freshly
        // received, which is exactly why `ts_repeats` reads 0 on a stream that is
        // half copies. Kept on the raw payload, before any rotation: the rotation is
        // a function of the payload, so comparing afterwards would count the same
        // pairs while looking further down a path a copy never travels.
        if let Some(gap) = raw_gap {
            if !payload.is_empty() && payload == self.last_raw_payload.as_slice() {
                self.stats.payload_repeats += 1;
                if gap <= 2_000 {
                    self.stats.payload_repeats_close += 1;
                }
            }
        }
        self.last_raw_payload.clear();
        self.last_raw_payload.extend_from_slice(payload);
        self.stats.last_raw_ts = Some(ts);

        // The demo forwards the driver buffer unchanged, and a classic-MAC part orders
        // its bins `0~31, -32~-1` (DC in bin 0) while the tone list and DC bin are
        // defined for `bin = subcarrier + 32`. Reading a classic payload as
        // centered would score subcarrier +8 where tone 8 means -24, so decide from
        // the guard nulls every frame and rotate when needed. Undecidable payloads
        // are counted and reported, never silently reinterpreted.
        let layout = detect_ht20_bin_layout(payload, header.data_type);
        match layout {
            BinLayout::Centered => self.stats.layout_centered += 1,
            BinLayout::Classic => self.stats.layout_classic += 1,
            BinLayout::Unknown => self.stats.layout_unknown += 1,
        }
        let rotated = match layout {
            BinLayout::Classic => rotate_classic_to_centered(payload, header.data_type),
            _ => None,
        };
        let payload: &[u8] = rotated.as_deref().unwrap_or(payload);
        let notice = match layout {
            BinLayout::Classic if self.stats.layout_classic == 1 => Some(
                "payload bins are in Espressif classic order (DC in bin 0): rotating to centered \
                 before feature extraction"
                    .to_string(),
            ),
            BinLayout::Unknown if self.stats.layout_unknown == 1 => Some(
                "guard nulls do not decide the payload bin order: reading it as centered, check \
                 whether the tones land on the expected subcarriers"
                    .to_string(),
            ),
            _ => None,
        };

        let amps = match extract_amplitudes(payload, header.data_type) {
            Ok(amps) => amps,
            Err(err) => {
                self.stats.layout_errors += 1;
                return if self.stats.layout_errors == 1 {
                    Some(format!(
                        "RAW payload rejected: {err} (data_type={}, raw_len={}, payload={} B)",
                        header.data_type,
                        header.raw_len,
                        payload.len()
                    ))
                } else {
                    None
                };
            }
        };
        let Some((turb, turb_aggr)) = amps.turbulence() else {
            // Degenerate CV: leave the slot empty rather than inventing a value.
            self.stats.invalid_samples += 1;
            return channel_notice;
        };

        let offered = self.adm.offer(
            ts,
            Sample {
                turb,
                turb_aggr,
                jitter,
            },
        );
        self.stats.stale += offered.stale;
        self.stats.excess += offered.excess;
        for (slot, sample) in offered.committed {
            if self.det.push(slot, sample) {
                self.stats.gap_clears += 1;
            }
            if sample.is_some() {
                self.stats.admitted += 1;
                self.stats.last_admitted = Some(received);
            }
        }
        channel_notice.or(notice)
    }

    /// The floor of the stall timeout, and the floor of [`Source::stall_timeout_s`]: however
    /// fast the grid, less than two seconds of silence is a normal gap in a ping-driven
    /// CSI stream, not a stopped one.
    const STALL_TIMEOUT_S: f64 = 2.0;

    /// How long the stream must be silent before a tick counts as *stalled* rather than
    /// merely gapped: [`Source::STALL_TIMEOUT_S`], or three slots of the grid in force
    /// when the grid is that slow.
    ///
    /// The flat 2 s was written for a 100 pps stream, where it is two hundred frames of
    /// silence. On a burst-fed link the tool itself sizes the grid to the arrival
    /// clusters, and at a 1 pps grid the room's own cadence *is* one event per second: a
    /// board uploading three frames every couple of seconds crossed the 2 s line between
    /// every batch, which both discarded the tick's verdict (the ring holds a past room
    /// state) and alternated the refusal line with the verdict line forever. Three slots
    /// says the same thing in the grid's own units — a stream that missed a whole grid
    /// period's worth of events is genuinely not delivering.
    fn stall_timeout_s(pps: u32) -> f64 {
        (3.0 / pps.max(1) as f64).max(Self::STALL_TIMEOUT_S)
    }

    /// Produce the next comparison row. Called on a wall-clock tick so the report
    /// keeps a steady cadence even while the detector is still filling its window.
    pub fn evaluate(&mut self) -> Row {
        let timeout = Self::stall_timeout_s(self.det.config().target_pps);
        let stalled_s = self
            .stats
            .last_admitted
            .map(|at| at.elapsed().as_secs_f64())
            .filter(|age| *age > timeout);
        let eval = if stalled_s.is_some() {
            // A stopped stream leaves the ring full of a past room state, and
            // re-scoring it every tick would present that verdict as current. Past
            // this age the tick is reported as unscorable instead. 2 s is deliberately
            // loose: short gaps in a ping-driven CSI stream are normal.
            self.det.interrupt_presence();
            None
        } else {
            self.det.evaluate()
        };
        if eval.is_some() {
            self.evals += 1;
        }
        // The ring's per-slot occupancy, sampled on every tick that has a full window
        // and a live stream — whether or not the tick scored. The grid search predicts
        // this figure once and then runs on that promise; this is the measurement that
        // can contradict it. A stalled stream is skipped: its ring holds a past room
        // state at a frozen fill level, and re-sampling it every tick would read as
        // evidence about the grid rather than about the outage.
        if stalled_s.is_none() && self.det.ring_full() {
            let occupancy = self.det.slot_occupancy();
            self.stats.note_occupancy(occupancy);
        }
        Row {
            mac: self.mac,
            t_s: self.started.elapsed().as_secs_f64(),
            eval,
            readiness: self.det.readiness(),
            ring: self.det.ring_progress(),
            stalled_s,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_slow_grid_widens_the_stall_timeout_to_its_own_cadence() {
        // A 100 pps stream quiet for 2 s has missed two hundred frames: that is a stopped
        // link. A 1 pps grid — which the tool itself picks for a burst-fed board — goes
        // quiet for 2 s after every ordinary batch, so the flat timeout declared 停流
        // between batches, threw the tick's verdict away with it, and alternated the
        // refusal line with the verdict line for the whole run.
        assert_eq!(Source::stall_timeout_s(100), 2.0);
        assert_eq!(Source::stall_timeout_s(8), 2.0);
        assert_eq!(Source::stall_timeout_s(2), 2.0, "the floor holds at 2 s");
        assert_eq!(
            Source::stall_timeout_s(1),
            3.0,
            "three events of the grid actually in force"
        );
    }

    #[test]
    fn a_slow_grid_does_not_leave_the_next_grid_verdicting_on_its_long_window() {
        // The window floor a slow grid needs belongs to that grid, not to the run.
        // Stretched off the current window instead of the configured one, a single slow
        // reading lengthens it for every grid that follows: the room starts moving, the grid goes
        // back up, and the verdicts keep being made on seconds of history the current rate
        // does not need — entry and leave latency is exactly what that costs.
        let mut source = Source::new([0; 6], Config::default());
        let configured = source.det.config().window_ms;
        let slots = source.retarget(6);
        assert!(
            source.det.config().window_ms > configured,
            "6 pps cannot fill the configured {configured} ms window with the \
             {} slots both features need, so it has to grow; got {}",
            window_slots_without_slack(),
            source.det.config().window_ms
        );
        assert!(
            slots >= window_slots_without_slack(),
            "the grown window must actually hold the floor, got {slots} slots"
        );
        source.retarget(60);
        assert_eq!(
            source.det.config().window_ms,
            configured,
            "a grid that fills the configured window must get it back instead of keeping \
             the slow grid's"
        );
    }

    #[test]
    fn a_grid_retune_forgets_the_occupancy_the_old_grid_measured() {
        let mut stats = Stats::default();
        assert_eq!(
            stats.occupancy_window(),
            None,
            "no tick measured must read as no claim, not as an empty window"
        );
        stats.note_occupancy(0.90);
        stats.note_occupancy(0.62);
        stats.note_occupancy(0.94);
        let (mean, worst) = stats.occupancy_window().expect("three ticks measured");
        assert!(
            (mean - (0.90 + 0.62 + 0.94) / 3.0).abs() < 1e-6,
            "the mean is over ticks, got {mean}"
        );
        // The worst tick, not the mean, is what the retune reacts to: an average of 82%
        // with a fifth of the windows under the floor is what an operator experiences as
        // the verdict stopping every few seconds.
        assert!((worst - 0.62).abs() < 1e-6, "got {worst}");
        // Only the tick under the scoring floor counts as starvation: a retune is gated
        // on a stretch of those, and 0.90/0.94 sit inside the band that still scores.
        assert_eq!(
            stats.occ_starved, 1,
            "one tick under the floor out of three, got {}",
            stats.occ_starved
        );

        let mut source = Source::new([0; 6], Config::default());
        source.stats.note_occupancy(0.62);
        assert!(source.stats.occupancy_window().is_some());
        assert_eq!(source.stats.occ_starved, 1);
        let _ = source.retarget(45);
        assert_eq!(
            source.stats.occupancy_window(),
            None,
            "0.62 describes a slot width that no longer exists; the new grid must not \
             answer for it, and must not be retuned again on its account"
        );
        assert_eq!(
            source.stats.occ_starved, 0,
            "the starvation streak counter belongs to the abandoned grid too, or one \
             early dip on the new grid would be enough to move it again"
        );
    }

    /// A repeated payload is the only evidence that separates "the same frame heard
    /// again" from "the room measured twice": a retransmission gets a fresh RX
    /// timestamp from the driver, so `ts_repeats` stays at 0 and the packet rate
    /// looks healthy while a third of the stream is copies of another third. The
    /// counters sit before extraction on purpose — a payload the decoder rejects was
    /// still delivered, and the link report describes delivery.
    #[test]
    fn a_repeated_payload_is_counted_even_though_its_timestamp_is_new() {
        fn datagram(seq: u32, ts: u32, payload: &[u8]) -> Vec<u8> {
            let head = crate::csiu::HEADER_LEN;
            let mut out = vec![0u8; head + payload.len()];
            out[0..4].copy_from_slice(&crate::csiu::MAGIC);
            out[4] = crate::csiu::VERSION;
            out[5] = crate::csiu::TYPE_RAW;
            out[6..8].copy_from_slice(&(head as u16).to_le_bytes());
            out[8..10].copy_from_slice(&(payload.len() as u16).to_le_bytes());
            out[12..16].copy_from_slice(&seq.to_le_bytes());
            out[16..20].copy_from_slice(&ts.to_le_bytes());
            out[head..].copy_from_slice(payload);
            out
        }

        let mut source = Source::new([1; 6], Config::default());
        let first = [3u8; 40];
        let mut second = [3u8; 40];
        second[39] = 4;
        for (seq, ts, payload) in [
            (1u32, 1_000u32, first.as_slice()),
            (2, 1_030, first.as_slice()), // 30 us later: heard again
            (3, 60_000, second.as_slice()),
            (4, 60_040, second.as_slice()), // and again
        ] {
            let buf = datagram(seq, ts, payload);
            let frame = crate::csiu::Frame::parse(&buf).expect("header parses");
            let _ = source.on_raw(&frame.payload, &frame.header, None, Instant::now());
        }

        assert_eq!(source.stats.payload_repeats, 2);
        assert_eq!(
            source.stats.payload_repeats_close, 2,
            "both land inside the retry window, which is what names them retries"
        );
        assert_eq!(source.stats.ts_repeats, 0, "distinct timestamps hid copies");
        assert!(
            (source.stats.payload_repeat_share() - 2.0 / 3.0).abs() < 1e-9,
            "share is over the {} pairs, not the packets",
            source.stats.raw_frames
        );
    }
}
