//! Host-side motion detector for the V5 CSIU stream.
//!
//! Feature space, fusion weights and calibration follow the ESPectre lightweight
//! motion detector (`espectre/src/cpp/core/lightweight_detector.{h,cpp}`,
//! GPL-3.0-only, plus `docs/ALGORITHMS.md`). Porting that detector instead of
//! reusing the firmware's own feature is the point of this tool: its two features
//! are **ratios** (a coefficient of variation, an IQR over a mean), so they are
//! invariant under the AGC gain steps this stream carries, whereas the firmware
//! threshold scales with absolute magnitude and therefore drifts with the very
//! signal it is meant to detect.
//!
//! Deliberate deviations from upstream, each forced by this stream:
//! * No debouncing at all, exactly like upstream C++ — the FSM and its
//!   confirm-count belong to the firmware, and comparing debounced-against-
//!   debounced would hide the feature-level difference this tool exists to measure.
//! * The lowpass filter is not implemented: it defaults to OFF upstream, and its
//!   coefficients are normalised to a 100 Hz nominal rate that a 20 Hz stream
//!   would silently misapply.
//! * Frame selection uses nearest-slot rounding plus a two-slot commit horizon
//!   instead of upstream's explicit "loser may take the neighbouring free slot"
//!   rule; same effect in the common case, one less queue to get wrong.
//! * Nothing is interpolated. A missing slot stays invalid, and a gap as long as
//!   the window clears the history at once (upstream stall rule). Interpolating
//!   the gap would fabricate smoothness and inflate the autocorrelation feature.

use std::collections::VecDeque;

// --- Fusion constants (verbatim from lightweight_detector.cpp) --------------
pub const AUTOCORR_CENTER: f32 = 0.3919344866784947;
pub const AUTOCORR_SCALE: f32 = 0.3798648330757351;
pub const AUTOCORR_WEIGHT: f32 = 5.083034533668216;
pub const IQR_CENTER: f32 = 0.24612139211074338;
pub const IQR_SCALE: f32 = 0.20056599613462603;
pub const IQR_WEIGHT: f32 = 4.997501915217463;
pub const INTERCEPT: f32 = 1.0776769868761;
/// Empty-room q95 that the startup calibration is anchored to.
pub const TRAIN_IDLE_Q95_LOGIT: f32 = -2.253902812716911;
/// Shipped operating point, used until calibration replaces it.
pub const DEFAULT_THRESHOLD: f32 = 0.6621854538596202;

// --- Jitter fusion (fitted on the 2026-11-19 labelled capture) --------------
//
// The pair above measures the *frequency-domain* spread of the amplitude series.
// Against human labels that quantity tracks where a stationary body sits, not
// whether anybody is moving: `iqr_over_mean` ranks **below chance** (AUC 0.420,
// walk p50 0.371 < sit p50 0.432) because a body held still near the link deepens
// the frequency-selective fade, which is exactly what an IQR over subcarriers
// reads as "busy". `lag_autocorrelation` contributes nothing at this grid (0.411).
//
// The firmware's `waveform_jitter` is the RMS over subcarriers of
// `|amp[t] − amp[t−1]| / amp[t−1]` (`csi_pipeline_reference.c:119-146`): a ratio,
// so the AGC steps this stream carries cancel just as they do for the upstream
// pair (`csiu.rs:28-33`), and it is a *time-domain* change measure, which is what
// motion actually is. Over the labelled walk/sit ranges its window median reaches
// **AUC 0.995** (quiet p50 0.0086 / p95 0.0752, walk p50 0.6659 / p5 0.1925;
// 421 × 200 tick pairs) against the ratio fusion's 0.386.
pub const JITTER_CENTER: f32 = 0.021272;
pub const JITTER_SCALE: f32 = 0.308276;
pub const JITTER_WEIGHT: f32 = 5.405993;
pub const JITTER_INTERCEPT: f32 = -3.691457;
/// Idle q95 of the fitting capture in this logit's own scale. The startup
/// calibration is anchored here, exactly as [`TRAIN_IDLE_Q95_LOGIT`] anchors the
/// ratio fusion, so a room whose clutter matches the fitting room keeps the bar
/// where the fit put it.
pub const JITTER_IDLE_Q95_LOGIT: f32 = -2.745949;
/// The probability that anchor maps to, i.e. the fixed point of the calibration
/// rule for a room like the one this was fitted on.
pub const JITTER_DEFAULT_THRESHOLD: f32 = 0.060316;
/// Window samples the jitter median needs before it is an answer, and the **cap** on the
/// readiness bar (`jitter_required_reports` scales it down to what the link delivers).
/// Feature packets arrive at about 4.4/s on the device this was fitted on and one per frame
/// in the simulator, so this number reads as "a handful of reports", not as "40% of a
/// second": below four the median is one packet's luck rather than a window statistic, and
/// on a slower link the bar drops to two rather than refusing every tick.
pub const MIN_JITTER_SAMPLES: usize = 4;
/// Evaluations with jitter evidence before the jitter fusion is adopted. Two ticks
/// proves the field is reported; twenty proves it is being reported *continuously*,
/// which is what an operating point has to be derived from.
pub const JITTER_ADOPT_EVALS: usize = 20;

/// Evaluations a verdict may keep riding on the last **measured** window jitter after the
/// firmware's feature packets stop arriving.
///
/// The firmware publishes jitter from a second task (`feature_snapshot`, UDP 5006) that
/// loses packets independently of the CSI push, so a window can hold fewer than
/// [`MIN_JITTER_SAMPLES`] snapshots while a person is mid-stride — on a link measured at
/// 4.4 reports/s with a median of 4 per window, that is a routine dip and not an outage.
/// Such a window says nothing about the room. Scoring it at the idle centre used to print
/// 空闲 during a walk: the reading a missing snapshot defaulted to *was* the idle centre, so
/// the more packets the feature link lost, the more certainly the room looked empty.
/// Holding the last measurement for `2 × eval_ms = 0.5 s` bridges a feature gap without
/// inventing motion in an empty room; past that the tick is **not scored** and the display
/// says why, because "no evidence" and "the room is still" must never print the same line.
pub const JITTER_HOLD_EVALS: u32 = 2;

/// Fraction of the link's **own measured report rate** a window must carry for the tick to
/// be treated as confident evidence under the jitter fusion.
///
/// [`CONFIDENT_OCCUPANCY`] is a statement about CSI *frames*: lag-1 autocorrelation needs
/// a near-complete, equidistant grid or the lag it measures changes meaning. The jitter is
/// a median of firmware reports inside a wall-clock window, so its thin-evidence signal is
/// the count of those reports — and that count is the firmware's report rate, which has to
/// be measured rather than assumed: the device that prompted this delivers **4.4 reports per
/// second** (median 4, `fw_age` median 51 ms), while the simulator delivers one per frame.
/// A fixed bar of 8 reports — the natural reading of "80% of a 10 Hz window" — is therefore
/// unreachable on the real link and marked every honest tick 低置信, which quietly removes it
/// from the agreement statistics; the same bar was trivially met in simulation. Counting
/// against the rate the link actually delivers is what makes one constant fit both.
pub const JITTER_CONFIDENT_FRACTION: f64 = 0.8;

/// How much of the measured report rate a window may lose before the tick stops being scored
/// at all (see [`JITTER_CONFIDENT_FRACTION`] for the step before that, which only flags it).
/// Clamped into `2..=MIN_JITTER_SAMPLES`: two reports is the least a median can mean
/// something, and a link delivering more than [`MIN_JITTER_SAMPLES`] per window is held to
/// that number rather than to a looser one.
const JITTER_REQUIRED_FRACTION: f64 = 0.5;

/// Weight of one observation in the feature-report rate estimate: the rate is a property of
/// the firmware's publishing task, so a thin window should nudge it, not move it.
const JITTER_CADENCE_ALPHA: f64 = 0.2;

/// How far below the level the room is *seen* at when the detector believes it is at rest
/// the window must fall before MOTION is released, in logits.
///
/// Releasing at the bar that entered is what split one walk into several episodes: a
/// pause inside a walk drops the window median to the room floor while the person is
/// still in the room, and one tick down started the release counter. Requiring a return
/// to the room's rest level — one margin below it, and never above the entry bar — makes
/// that pause irrelevant. Only the jitter fusion uses it; the ratio pair keeps the
/// upstream single-bar contract.
///
/// The room's rest level is measured, not assumed: [`Detector::rest_logit`] is the level
/// the scored statistic sits at while the verdict is idle, and the release bar is
/// `min(entry, max(fitted floor, room + margin))`. The fitted floor — [`JITTER_IDLE_Q95_LOGIT`]
/// minus one margin, probability 0.0476 — is the empty room of the capture the weights were
/// fitted on, and a room that never gets that quiet (a fan, a pet, a noisier link) would
/// otherwise latch: its resting ticks land in the band, the release counter never advances,
/// and the verdict stays 运动 forever. Anchoring to the room's own level removes that; where
/// the room's level plus the margin would exceed the entry bar, the `min` collapses the bar
/// onto entry — the upstream single-bar behaviour, which can split an episode but cannot
/// latch, and splitting is the failure an operator can see.
pub const JITTER_RELEASE_MARGIN_LOGITS: f32 = 0.25;

/// Weight of one tick in the room's rest level. The level is a property of the room, so a
/// single tick should nudge it; and since only ticks the detector itself calls at rest feed
/// it, the estimate has to be able to follow a room that changes (a door opened, a desk
/// vacated) within tens of seconds rather than tens of minutes.
const REST_LEVEL_ALPHA: f32 = 0.05;

/// Consecutive at-rest ticks a room must show before its level starts being learned. Without
/// this, the couple of ticks it takes the entry debounce to fire would seed the estimate with
/// the walking level itself, and the release bar would collapse onto the entry bar during the
/// one crossing it was meant to smooth.
const REST_MIN_IDLE_TICKS: u32 = 8;

/// Which feature pair produced a tick's logit, and therefore which anchor its
/// operating point was derived from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fusion {
    /// Upstream ESPectre pair: `lag_autocorrelation` + `iqr_over_mean`.
    Ratios,
    /// Window median of a reported `waveform_jitter`, the quantity the firmware
    /// used to publish in its feature snapshot. Kept because scoring it is a
    /// detector capability, not a comparison: a stream that carries jitter (the
    /// header field, or a future in-band report) still gets scored by it. The
    /// CSI-only stream the device uploads today never selects this arm — every
    /// tick it delivers arrives with `jitter = None` and scores on [`Fusion::Ratios`].
    Jitter,
}

impl Fusion {
    pub fn label(self) -> &'static str {
        match self {
            Fusion::Ratios => "ratios",
            Fusion::Jitter => "jitter",
        }
    }
}

// --- Verdict state machine (espectre_light.py ON_HITS / OFF_HITS) -----------
// One evaluation crossing the threshold is not a state change: upstream needs
// four consecutive MOTION evaluations to assert motion and three consecutive
// IDLE evaluations to release it, both on the 250 ms evaluation tick. Without
// this the printed state flickers on a single noisy window and the report shows a
// state that is not in the detector's design.
//
// **This tool ships 2 entry hits, not 4.** The scored statistic is already a 1 s window
// median, so the debounce stacks `on_hits × eval_ms` of pure delay on top of evidence that
// integrates a second by itself: replaying `captures/cal.csv` through this state machine
// (933/933 ticks reproduced) put the first 运动 at +1.0 s with four hits and +0.5 s with
// two. The measured cost of the change is idle misjudge area 3.0% → 7.7% on that one
// labelled walk — entry latency was the reported complaint, and `--on-hits 4` restores the
// upstream debounce at runtime without a rebuild.
pub const DEFAULT_ON_HITS: u32 = 2;
pub const DEFAULT_OFF_HITS: u32 = 3;

// --- Startup calibration (verbatim) ----------------------------------------
const STARTUP_QUANTILE: f32 = 0.95;
const CALIBRATION_STRENGTH: f32 = 0.5;
const CALIBRATION_SAMPLE_LIMIT: usize = 120;
const CALIBRATION_BASE_SAMPLES: usize = 40;
const CALIBRATION_RECHECK_SAMPLES: usize = 12;
const CALIBRATION_BURST_SAMPLES: usize = 20;
const CALIBRATION_BURST_LOGITS: f32 = 2.5;
const CALIBRATION_MIN_SAMPLES: usize = 28;
const CALIBRATION_MOTION_LOGIT: f32 = 5.0;
const CALIBRATION_MAX_THRESHOLD: f32 = 0.987;

// --- Local addition: two-population guard (upstream has no equivalent) ---------
/// A calibration buffer whose q95 sits further than this above its own median describes
/// two populations, not one room at rest, and its q95 must not become the room's idle
/// level.
///
/// The upstream trim above can only remove one contiguous run, and it skips every
/// removal that would leave fewer than [`CALIBRATION_MIN_SAMPLES`] behind — so on the
/// first decision, with exactly [`CALIBRATION_BASE_SAMPLES`] collected, removing
/// [`CALIBRATION_BURST_SAMPLES`] leaves 20 < 28 and *every* removal is skipped: `best`
/// equals `all`, the drop is 0, no burst is reported, and the q95 of a buffer containing
/// walking is accepted as the room's floor. Measured live on the V5 board that produced
/// `thr=0.7054` with `burst_rejects=0` — a bar needing a window median jitter of 0.28
/// against a walking median of 0.64 and a walking p5 of 0.19, i.e. the more it calibrates
/// the more motion it misses.
///
/// 2.5 logits is the upstream rule's own boundary between "room clutter" and "that run
/// was motion", reused here on the whole buffer instead of on one removable window, so no
/// new constant is introduced. Crossing it extends the calibration window first (the fix
/// is more evidence of the room at rest); only a buffer that is still two-populated once
/// the sample budget is exhausted is refused outright, which keeps the shipped bar — the
/// fitting room's own idle q95, a known operating point rather than a wrong one.
const CALIBRATION_MAX_IDLE_SPREAD_LOGITS: f32 = CALIBRATION_BURST_LOGITS;

/// Share of a calibration buffer that may come from windows too thinly filled to carry
/// a room level (the frame-occupancy half of [`is_low_confidence`]) before the whole
/// buffer is refused.
///
/// Two thirds, not a third: a link that fills its grid most of the time still measures
/// this room honestly, while a buffer that is *mostly* empty-window samples measures the
/// frames that happened to arrive. That is the case the flat ceiling let through on the
/// bench board — 83% of its evaluations were low-confidence, and the threshold that came
/// out of them was the highest value the calibration is allowed to print.
const CALIBRATION_MAX_THIN_SHARE: f32 = 2.0 / 3.0;
/// The level a room at rest cannot reach, in the logit each fusion scores: a buffer whose q95
/// sits here describes somebody walking, however *consistent* that reading is.
///
/// The spread guard above compares the buffer against itself and has nothing to say about the
/// case an operator actually hits — a person crossing the room for the whole calibration
/// window. That buffer is tight (q95 ≈ median), passes the spread test, and measured
/// `thr=0.7553` on the V5 board: the shipped bar's logit plus half the distance to the walking
/// level, needing a window median of 0.28 where walking runs 0.64. In the fitting capture an
/// idle room's q95 sits 1.15 logits above its median and 4.4 below its walking p5, so a ceiling
/// between the two says something about the room, not about the buffer's shape.
/// −0.5 logits is a window median jitter of 0.20.
const CALIBRATION_MAX_IDLE_LOGITS: f32 = -0.5;
/// Evaluations a clean startup calibration collects at minimum, so a report can state
/// how long the room has to stay still before the threshold it prints is that room's
/// own rather than the shipped one.
pub const CALIBRATION_SAMPLES_NEEDED: usize = CALIBRATION_BASE_SAMPLES;
/// Reported when the threshold sits on the empty-room floor yet a reading exceeded
/// this probability: the calibration evidence was too weak to trust the verdict.
/// Diagnostic only — it never changes the decision.
pub const NOISY_LINK_THRESHOLD: f32 = 0.89;

// --- Settled-level recovery (verbatim) -------------------------------------
const SETTLE_BLOCK_EVALS: usize = 20;
const SETTLE_BLOCK_LIMIT: usize = 12;
const SETTLE_MARGIN_LOGITS: f32 = 2.7;
/// The same margin in the logit the jitter fusion produces.
///
/// 2.7 is the ratio pair's own idle-to-motion step, measured in that pair's logit spread.
/// The jitter logit spreads an idle room over ~1.1 logits and a walk over ~10, so asking for
/// 2.7 above the quietest block maximum asked for a level above the entry bar in every state a
/// real device reached — the correction never fired once. 1.0 logits is about
/// the fitting room's own idle spread (its p50→p95 measured 1.15), which is the quantity this
/// margin is meant to clear.
const SETTLE_MARGIN_JITTER_LOGITS: f32 = 1.0;

/// A window needs this fraction of valid slots before it may be scored.
pub const MIN_OCCUPANCY: f32 = 0.70;
/// Valid samples each feature needs before it will produce a number:
/// `lag_autocorrelation` and `iqr_over_mean` both refuse below this, and either
/// refusal makes the whole tick unscorable. This is a **second, absolute** floor
/// that `MIN_OCCUPANCY` cannot express: a 1 s window on an 8 pps grid has 8 slots,
/// so 70% (6 slots) passes the ratio rule while both features still refuse — the
/// real bar there is 8 of 8, i.e. 100%. [`Detector::needed_slots`] folds the two
/// together so the reported requirement is the one actually applied.
pub const FEATURE_MIN_SAMPLES: usize = 8;
/// Valid lag-1 pairs the autocorrelation needs on top of the sample floor.
pub const MIN_LAG_PAIRS: usize = 4;

/// Window slots under which the ratio rule has no slack over [`FEATURE_MIN_SAMPLES`]
/// — below this the operator needs a longer `--window-ms`, not a lower threshold,
/// because the absolute feature floor is what decides.
pub fn window_slots_without_slack() -> usize {
    (FEATURE_MIN_SAMPLES as f32 / MIN_OCCUPANCY).ceil() as usize
}

/// Window length (ms) that keeps at least `slots` slots at `pps`.
///
/// Used to stop a slow grid from silently producing a window the features cannot
/// score: 1 s at 8 pps is 8 slots, which is exactly [`FEATURE_MIN_SAMPLES`], so the
/// 70% rule would promise a verdict the sample floor then refuses. Lengthening the
/// window is the only lever that restores slack there — lowering the threshold does
/// not create the missing samples.
pub fn window_ms_for_slots(pps: u32, slots: usize) -> u32 {
    let pps = pps.max(1) as u64;
    ((slots as u64 * 1_000_000).div_ceil(pps) / 1_000) as u32
}
/// ...and this fraction before its verdict is worth comparing against the
/// firmware. Between the two a tick still scores — upstream's contract — but the
/// features describe a fraction of the window the threshold was calibrated on, so
/// charging the host for the resulting flip is measuring the link, not the algorithm.
pub const CONFIDENT_OCCUPANCY: f32 = 0.85;

/// Whether one tick's evidence is too thin to be compared: a mostly empty window,
/// or a reading that only crosses a threshold sitting on the empty-room floor
/// ([`NOISY_LINK_THRESHOLD`]). Suppressed ticks are still shown, they are just not
/// allowed into the agreement or the lag statistics.
pub fn is_low_confidence(occupancy: f32, noisy_link: bool) -> bool {
    occupancy < CONFIDENT_OCCUPANCY || noisy_link
}

/// What one tick from a window too thin to trust counts for toward **entering** 有人,
/// where a confident tick counts `1.0`. Releasing keeps the full weight — see
/// [`Detector::update_presence`].
///
/// A thin tick is not discarded: a link that never fills its window would then never be
/// allowed to answer at all, and a jittery verdict is better answered than silenced. It is
/// discounted, so the arrival pattern alone cannot pay the price of a transition.
///
/// The size is the bench board's own noise, not a round number. Its level ran above the
/// entry band in streaks of one to three seconds; `energy` is the mean of the recent quarter
/// of the ring, so the mean keeps reading high for another five slots after the frames turn
/// over, and a plausible streak is therefore nine scoring ticks long. At a third each that
/// still buys the two-tick confirmation and the room keeps changing verdict; at an eighth a
/// streak of nine is worth one tick, and only a quarter-minute of *consistent* deviation
/// crosses — which is what a person walking in actually looks like.
pub const THIN_TICK_WEIGHT: f32 = 1.0 / 8.0;

pub fn sigmoid(x: f32) -> f32 {
    1.0 / (1.0 + (-x).exp())
}

pub fn logit(p: f32) -> f32 {
    let eps = f32::EPSILON;
    let p = p.clamp(eps, 1.0 - eps);
    (p / (1.0 - p)).ln()
}

/// One admitted CSI frame: the two turbulence scalars, plus the firmware's jitter
/// report as it stood when this frame arrived.
///
/// `jitter` is `None` when no firmware feature packet has been seen recently —
/// ADR-018 carries no jitter field in its frame header at all
/// (`csiu.rs:41-49`), so on that wire the value comes from the separate 10 Hz
/// `0xC5110F03` snapshot and goes `None` the moment those packets stop. It is
/// deliberately optional rather than 0.0: a firmware that never fills the field
/// must not be read as "the room is perfectly still".
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    pub turb: f32,
    pub turb_aggr: f32,
    pub jitter: Option<f32>,
}

/// Tunables. Only the rates and the two pre-filters are exposed; the fusion
/// weights are the trained ones and are not meant to be hand-tuned.
#[derive(Debug, Clone)]
pub struct Config {
    /// Nominal CSI rate the slot grid is built on. **The shipped weights assume
    /// 100**: lag and window lengths are frame counts, so lowering this without
    /// refitting changes the physical quantity being measured.
    pub target_pps: u32,
    pub window_ms: u32,
    pub eval_ms: u32,
    pub hampel: bool,
    pub hampel_window: usize,
    pub hampel_nsigma: f32,
    pub base_threshold: f32,
    /// Lag in slots (upstream 10 ms = 1 slot at 100 pps).
    pub lag_slots: usize,
    /// Consecutive above-threshold evaluations needed to assert MOTION.
    pub on_hits: u32,
    /// Consecutive below-threshold evaluations needed to release MOTION.
    pub off_hits: u32,
    /// Collect the presence baseline only while the room is at rest, discarding a
    /// partial window whenever the motion verdict fires or the level jumps away from the
    /// streak (see [`PRESENCE_STILL_TOLERANCE`]). This is `--calibrate`: a baseline is
    /// about to be written to the room file and kept for future runs, so it has to be
    /// a level the room actually held at rest. Off by default, because a room whose
    /// door is open would otherwise never finish calibrating and never score.
    pub presence_wait_still: bool,
    pub presence_allow_provisional: bool,
    /// Fold the motion verdict into the presence score as
    /// `PRESENCE_ACTIVITY_WEIGHT × activity`, the way the reference does.
    ///
    /// `false` — what the tool ships with — scores presence on the room's energy level
    /// alone, which is the only reading in the expression that measures the room. With it
    /// `true`, presence is a lagged copy of the motion verdict and inherits every fault
    /// the motion operating point has; see [`PRESENCE_ACTIVITY_WEIGHT`] for what that
    /// looked like on the bench board. It says nothing about
    /// [`Self::presence_wait_still`]: the motion verdict stays a witness for the calibration
    /// streak in both modes, because a streak gathering the room's "empty" level still has
    /// to know whether somebody was crossing it.
    pub presence_follows_motion: bool,
    /// How many at-rest evaluations the room's resting level is frozen from, and the only
    /// count that decides when the freeze happens.
    ///
    /// The shipped default is [`PRESENCE_CALIBRATION_TICKS`]: the shortest stretch that
    /// yields a usable q25. A run whose whole purpose is measuring the room — the
    /// collect-for-N-seconds mode — sizes this to that N instead, so the level written to
    /// the room file is the q25 of the window the operator actually asked for rather than of
    /// its first six seconds.
    pub presence_calibration_ticks: usize,
    /// Presence's entry band, as a fraction above the room's resting level: `0.055` reads as
    /// "5.5% over the level this room sits at".
    ///
    /// The shipped number is the reference's operating point, chosen for a link sampled at
    /// tens of Hz with a one-second window. A link the grid has had to drop to 1–2 pps —
    /// because the arrivals come in clusters, or because most of them never arrive — measures
    /// its room over 6–12 s, and the energy estimate of such a window moves by more than 5.5%
    /// on the loss pattern alone. The verdict then flips on the network, not on the room.
    /// `--presence-enter` is the knob for that case; the default is the reference's value so
    /// an untouched run behaves exactly as before.
    pub presence_enter: f32,
    /// Presence's release band, also a fraction above the resting level, and it has to stay
    /// **below** [`Self::presence_enter`] — a release line at or above the entry line is not a
    /// hysteresis band, it is a comparator, and the parser refuses it for that reason.
    pub presence_exit: f32,
    /// Required entry and release evidence, expressed in evaluation periods.
    pub presence_on_ticks: u32,
    pub presence_off_ticks: u32,
    pub direction_polarity: DirectionPolarity,
    /// `--presence-only`: answer 有人/无人 and nothing else.
    ///
    /// The motion verdict is the reference's own bar, fitted to a feature pair this link has
    /// never filled: a 12-minute capture on the bench board calibrated **nothing** (every one
    /// of 2820 scored ticks carried `threshold_source = shipped`) and reported `p=1.000` for
    /// 59% of them, including the minutes the room demonstrably sat still (its own motion
    /// median was 0.10 in the first three minutes, 1.00 afterwards with nobody in it). Asking
    /// that bar a question and printing its answer therefore costs the operator a column of
    /// noise beside every verdict, and costs this tool a calibration loop that has never once
    /// completed.
    ///
    /// With this set, the motion threshold is not calibrated at all and the `链路差` flag —
    /// which is a statement about that bar, not about the room — is not claimed. Presence is
    /// untouched: it never read the motion verdict in the first place
    /// ([`Self::presence_follows_motion`] is off by default), so the 有人/无人 answer is
    /// bit-for-bit what it was. The motion score is still computed internally and still
    /// written to the CSV, because the CSV is how the link is diagnosed after the fact.
    pub presence_only: bool,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            target_pps: 100,
            window_ms: 1000,
            eval_ms: 250,
            hampel: true,
            hampel_window: 7,
            hampel_nsigma: 5.0,
            base_threshold: DEFAULT_THRESHOLD,
            lag_slots: 1,
            on_hits: DEFAULT_ON_HITS,
            off_hits: DEFAULT_OFF_HITS,
            presence_wait_still: false,
            presence_allow_provisional: true,
            presence_follows_motion: false,
            presence_calibration_ticks: PRESENCE_CALIBRATION_TICKS,
            presence_enter: PRESENCE_ENTER,
            presence_exit: PRESENCE_EXIT,
            presence_on_ticks: PRESENCE_ENTER_TICKS,
            presence_off_ticks: PRESENCE_RELEASE_TICKS,
            direction_polarity: DirectionPolarity::RisingNear,
            presence_only: false,
        }
    }
}

/// Result of one evaluation tick. Only produced once the window is complete and carries the
/// evidence the active fusion scores on — [`MIN_OCCUPANCY`] of its slots for the ratio pair,
/// [`MIN_JITTER_SAMPLES`] firmware reports for the jitter one — so a returned value is always
/// a verdict the detector was willing to make.
#[derive(Debug, Clone)]
pub struct Eval {
    /// Lag-1 autocorrelation of the turbulence series; `None` when the window held too few
    /// valid CSI slots to form one. Scored only under [`Fusion::Ratios`]: the jitter fusion
    /// must keep scoring when the CSI link is the part that is lossy, so a ratio feature
    /// that cannot be formed is reported as absent instead of making the tick unscorable.
    pub autocorr: Option<f32>,
    /// IQR-over-mean of the aggregate turbulence series; `None` under the same condition as
    /// [`Eval::autocorr`].
    pub iqr: Option<f32>,
    pub logit: f32,
    pub prob: f32,
    pub threshold: f32,
    pub threshold_source: &'static str,
    /// The probability this evaluation was released against, reported so a capture can tell
    /// whether motion actually falls under the bar after somebody stops moving. Equal to
    /// `threshold` under the ratio fusion, which has no hysteresis. See
    /// [`Detector::release_bar`].
    pub release_bar: f32,
    /// This tick's threshold comparison, before the hit-count state machine.
    pub raw_motion: bool,
    pub motion_available: bool,
    /// The debounced state, what the operator sees in the report.
    pub motion: bool,
    /// Whole-window energy above the empty-room reference, divided by q25.
    pub drift: f32,
    pub presence: bool,
    /// `false` while the presence baseline is still collecting its calibration
    /// ticks. The verdict is then *not yet formed* rather than "room is empty",
    /// which matters because one tick is `Config::eval_ms` long.
    pub presence_calibrated: bool,
    /// `(collected, needed)` calibration ticks, so the display can show 校准中 as
    /// a countdown instead of a bare state the operator cannot time.
    pub presence_calibration: (usize, usize),
    /// The level [`Self::drift`] is measured against, in the units of `turb_aggr`.
    ///
    /// Recorded because the presence score is a *ratio*: `PRESENCE_ENTER` means "5.5% above
    /// this number", so a capture whose score cannot be judged without knowing what it was
    /// divided by. It is the one quantity the empty-room distribution has to be compared
    /// against, and until now it lived only in the room file.
    pub presence_base: f32,
    /// Where [`Self::presence_base`] came from: `restored` from the room file, `measured` by
    /// this run, or `provisional` — the shipped [`PRESENCE_DEFAULT_BASE`] standing in for a
    /// room nobody has measured, which is marked 未标定 on screen and in the CSV.
    pub presence_base_source: Option<BaseSource>,
    /// Recent-quarter mean for diagnosing bursts and the whole-window score input.
    pub presence_energy: f32,
    pub presence_rest_energy: f32,
    /// Upper empty-room reference used by the presence score.
    pub presence_reference: f32,
    pub presence_fresh: bool,
    pub direction: Option<Direction>,
    pub occupancy: f32,
    pub valid: usize,
    pub window: usize,
    pub noisy_link: bool,
    pub calibrated: bool,
    /// Window median of the firmware jitter this tick was scored on, `None` when
    /// the window carried too few reports to have one.
    pub jitter: Option<f32>,
    /// Slots in this window that carried a firmware jitter report: the evidence the jitter
    /// fusion scored on, and what [`Eval::low_confidence`] counts under that rule.
    pub jitter_slots: usize,
    /// Reports this link delivers in a window at its own measured rate, of which
    /// [`JITTER_CONFIDENT_FRACTION`] counts as confident. Reported beside [`Eval::jitter_slots`]
    /// because a count on its own cannot say whether four reports is a healthy window or a
    /// starving one — the same number means different things on a 4 Hz and a 100 Hz link.
    pub jitter_confident: usize,
    /// `true` when this window carried no jitter of its own and was scored on the value held
    /// from the last measured window, at most [`JITTER_HOLD_EVALS`] evaluations back.
    pub evidence_held: bool,
    /// Which feature pair produced [`Eval::logit`], and therefore which idle anchor
    /// [`Eval::threshold`] was derived from.
    pub fusion: Fusion,
}

impl Eval {
    /// The tick scored, but on evidence that should not be charged to either side — see
    /// [`is_low_confidence`] for the frame-occupancy rule and [`JITTER_CONFIDENT_FRACTION`]
    /// for the jitter one. Each fusion is measured against its own statistic: the ratio pair
    /// needs a full equidistant frame grid, the jitter needs feature reports, and a lossy CSI
    /// link does not reduce the second.
    pub fn low_confidence(&self) -> bool {
        match self.fusion {
            // A lossy CSI link is exactly what the frame-occupancy rule measures.
            Fusion::Ratios => is_low_confidence(self.occupancy, self.noisy_link),
            // And it is not what the jitter rule measures: this pair is a median of feature
            // reports, so the count of those reports against what this link normally
            // delivers is the thin-evidence signal, and how full the CSI grid happened to be
            // belongs in `occupancy`, not in the flag.
            Fusion::Jitter => self.jitter_slots < self.jitter_confident || self.noisy_link,
        }
    }
}

/// Sliding-window detector over an absolute slot grid.
pub struct Detector {
    cfg: Config,
    window: usize,
    /// Ring of the last `window` slots; `None` marks a genuinely missing slot.
    ring: VecDeque<Option<Sample>>,
    /// Absolute slot number the next push must supply.
    next_slot: u64,
    started: bool,
    valid_in_ring: usize,
    threshold: f32,
    calibrated: bool,
    threshold_source: &'static str,
    /// Which feature pair owns the operating point. Adopted from the stream; switching
    /// voids the threshold and reopens calibration (see [`Detector::recalibrate_for_fusion`]),
    /// so a threshold can never be applied to a logit other than the one its anchor was
    /// measured on. The switch is one-way.
    fusion: Fusion,
    /// Pushed slots whose ring held at least [`MIN_JITTER_SAMPLES`] jitter reports — the
    /// window-level count that adopts the jitter fusion after [`JITTER_ADOPT_EVALS`] of them.
    jitter_evals: usize,
    /// Whether any jitter seen was non-zero. A firmware that does not fill the field
    /// reports exactly 0.0 forever, and that is absence of data, not an empty room.
    jitter_reported: bool,
    /// Slots in the newest window that carried a jitter report. Maintained on push rather
    /// than recomputed in [`Detector::evaluate`], because [`Detector::is_ready`] consults it
    /// *before* the window is read.
    jitter_slots: usize,
    /// Feature reports per second this source delivers, estimated across windows
    /// (`JITTER_CADENCE_ALPHA`). Both jitter bars are fractions of it: the two links this tool
    /// runs against differ by a factor of twenty in report rate, so an absolute report count
    /// is unreachable on one and trivially met on the other. `0.0` until a window carries one.
    jitter_report_hz: f64,
    /// Last window jitter that was genuinely measured, and how many scored evaluations have
    /// run since. Together they implement [`JITTER_HOLD_EVALS`].
    jitter_held: Option<f32>,
    jitter_stale: u32,
    /// Diagnostics, reported in the summary: evaluations scored on a held value, and
    /// evaluations refused because even the hold had run out. The second number is the one
    /// that says the feature link, not the room, is the problem.
    evidence_holds: u64,
    evidence_gaps: u64,
    logits: Vec<f32>,
    calib_bursts: u64,
    /// `true` while the newest calibration attempt was rejected as contaminated: the room's
    /// own level is still unknown and the printed bar is the shipped one. The attempt is
    /// retried on the next quiet stretch (see [`Detector::calibrate_startup`]), so this is a
    /// pending state rather than a terminal refusal.
    calib_rejected: bool,
    /// Calibration attempts discarded as contaminated so far, so the report can say how long
    /// the room has been refusing to hold still.
    calib_attempts: u32,
    /// Highest motion level share any calibration attempt measured, refused or not.
    calib_motion_share: f32,
    /// Calibration samples whose own window was too thinly filled to carry a room level
    /// — the frame-occupancy half of [`is_low_confidence`], counted per sample.
    calib_thin: usize,
    /// Highest thin-sample share any calibration attempt measured, refused or not.
    calib_thin_share: f32,
    /// Which test the newest rejected attempt failed — `"motion"`, `"thin"`, `"ceiling"`
    /// or `"none"` — so the report names the reason it is still waiting instead of
    /// implying the room was walked through when the evidence was simply too sparse.
    calib_reason: &'static str,
    settle_ring: VecDeque<f32>,
    block_max: f32,
    block_evals: usize,
    /// The level this room is actually seen at while the verdict is idle, in the active
    /// fusion's logit; `None` until the room has shown [`REST_MIN_IDLE_TICKS`] consecutive
    /// at-rest ticks. The release bar needs a room's own level — the fitted anchor is another
    /// room's floor, and a room that cannot reach it would never release (see
    /// [`Detector::release_bar`]).
    rest_logit: Option<f32>,
    /// Consecutive at-rest ticks so far, which is what keeps the ticks the entry debounce
    /// needs to fire — still measured at the walking level — out of [`Self::rest_logit`].
    rest_streak: u32,
    evals: u64,
    motion: bool,
    /// Consecutive-evaluation counters implementing the upstream hit-count state
    /// machine: `raw_motion` must repeat `cfg.on_hits` times before `motion`
    /// asserts, and its negation `cfg.off_hits` times before it releases.
    hold_enter: u32,
    hold_release: u32,
    /// Presence state lives outside the ring on purpose: its reference level must
    /// survive far longer than one window, or a seated person is silently adopted
    /// as the new definition of an empty room.
    presence: Presence,
}

/// Presence evidence and its debounced verdict, ported from `CsiDetector` in
/// `csi_algorithms/reference/algorithm_reference.py` and kept beside the
/// detector's own hit-count contract so both verdicts behave alike.
#[derive(Debug, Default, Clone)]
struct Presence {
    /// Fixed q25 of the empty-room window means.
    base: f32,
    quiet_q95: Option<f32>,
    last_sample_slot: Option<u64>,
    last_vote: Option<(u64, u64)>,
    tick: u64,
    fresh: bool,
    direction: Option<Direction>,
    // (evaluation tick, high/quiet, weighted evidence)
    votes: VecDeque<(u64, bool, f32)>,
    /// Energy of each calibration tick, until [`Self::calib_need`] are
    /// collected and `base` is frozen from them.
    calib: Vec<f32>,
    /// How many of those ticks are wanted, from [`Config::presence_calibration_ticks`].
    /// Kept on the collection set rather than read from the config at each use because the
    /// count is what the progress display, the freeze and the stored distribution all have to
    /// agree on.
    calib_need: usize,
    /// Index into `calib` where the current grid's samples start. A grid retarget changes
    /// what one evaluation averages — eval and window lengths, ring size, how many samples
    /// the presence energy means over — so a level collected before it belongs to a different
    /// distribution and may not be quantiled together with the ones after it. See
    /// [`Detector::note_grid_change`].
    calib_epoch: usize,
    /// Set when a window ended short of its floor after a grid change and the baseline was
    /// frozen from the whole window instead — mixed grids, which the report has to admit to
    /// rather than present as one distribution.
    calib_mixed: bool,
    score: f32,
    scored: f32,
    scored_rest: f32,
    /// EMA of the motion verdict — the reference's `activity` term, which is what
    /// keeps presence asserted for a moment after the last visible movement.
    activity: f32,
    /// Debounced verdict shown to the operator.
    state: bool,
    /// Which level `base` currently holds, or `None` while nothing is being claimed about
    /// this room. Kept as a *source* rather than a flag because both a placeholder and a
    /// measurement let the verdict answer, and only the measurement may be stored in the
    /// room file or read as an answer.
    source: Option<BaseSource>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DirectionPolarity {
    RisingNear,
    FallingNear,
    Off,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    Approaching,
    Receding,
}

impl Presence {
    fn reference(&self) -> f32 {
        self.quiet_q95.unwrap_or(self.base)
    }

    fn clear_votes(&mut self) {
        self.votes.clear();
        self.last_vote = None;
        self.direction = None;
        self.fresh = false;
    }

    /// `true` once a level exists to score against — measured, restored, or the shipped
    /// placeholder. The verdict answers in all three cases; [`Self::provisional`] says whether
    /// the answer rests on a measurement of this room yet.
    fn calibrated(&self) -> bool {
        self.source.is_some()
    }

    /// `true` while the level is [`PRESENCE_DEFAULT_BASE`]: an answer, but not one about
    /// this room, so it must be marked and must never be stored.
    fn provisional(&self) -> bool {
        matches!(self.source, Some(BaseSource::Provisional))
    }

    /// The collected levels sharing the grid this run is on — the only ones a baseline may
    /// be frozen from, and the only ones its reported distribution may describe.
    fn calib_set(&self) -> &[f32] {
        &self.calib[self.calib_epoch.min(self.calib.len())..]
    }

    /// Whether the collection set still has work: no level yet, or only the placeholder it
    /// exists to replace. A level this run froze, or one read back from the room file, is
    /// never re-formed.
    fn collecting(&self) -> bool {
        !matches!(
            self.source,
            Some(BaseSource::Measured) | Some(BaseSource::Restored)
        )
    }

    /// `(collected, needed)`, so the display can state how much longer 校准中
    /// lasts instead of leaving the operator to wonder whether the tool hung. A baseline
    /// read back from the room file reports itself complete: there is nothing left to
    /// collect. A placeholder reports its progress, because the countdown is how the
    /// operator sees the placeholder being replaced.
    fn calibration(&self) -> (usize, usize) {
        if !self.collecting() {
            return (self.calib_need, self.calib_need);
        }
        (self.calib_set().len().min(self.calib_need), self.calib_need)
    }
}

/// Presence hysteresis, taken verbatim from the reference's `presence_enter` /
/// `presence_exit`. These are the reference's own operating points, not tuned
/// against labelled data from this link.
pub const PRESENCE_ENTER: f32 = 0.055;
pub const PRESENCE_EXIT: f32 = 0.025;
/// The reference's coupling of the motion verdict into the presence score. Kept named and
/// reachable because it is what lets a reference run be reproduced tick for tick
/// (`--presence-fused`), and off by default because it is not a presence measurement: the
/// term is `0.5 × activity`, a moving average of the *motion* verdict, so on a link whose
/// motion bar is mis-set it alone reaches [`PRESENCE_ENTER`] — a 25% motion duty cycle
/// contributes 0.12, over twice the entry bar — and the room's own energy level stops
/// mattering. Measured on the bench board: ten 无人 moments in five minutes, all ten
/// reproducible from the motion timeline with the energy term pinned at zero.
pub const PRESENCE_ACTIVITY_WEIGHT: f32 = 0.5;
/// Presence's own confirm/release counts, deliberately apart from [`Config::on_hits`] and
/// [`Config::off_hits`]: those are the *motion* debounce and are sized by `--hold-ms` and
/// `--release-ms`. Reading them meant retuning the motion verdict silently retuned the
/// presence verdict with it. Both equal the counts the old shared defaults produced
/// (2 in, `max(off_hits, 5)` = 5 out at the shipped 500/750 ms), so this separates the two
/// knobs without moving the operating point.
pub const PRESENCE_ENTER_TICKS: u32 = 2;
pub const PRESENCE_RELEASE_TICKS: u32 = 5;
/// How far one `--calibrate` tick's level may sit above the lowest level of the streak it
/// is joining, as a fraction. Loose enough for a room whose readings breathe by a few
/// percent, tight enough that somebody crossing it breaks the streak. Only the storing
/// path consults it: the ordinary path keeps the fixed-count rule so a room that is never
/// quiet can still start scoring.
pub const PRESENCE_STILL_TOLERANCE: f32 = 0.10;
/// Evaluation ticks that define the starting level. The reference took 50 frames
/// of its own ~20 Hz feed; here one tick is one evaluation (250 ms), so 50 meant
/// **12.5 s of 校准中** before a presence verdict existed at all — longer than the
/// runs this tool is typically pointed at. 24 ticks is 6 s, and the baseline is
/// now a low quantile of those ticks instead of their single quietest one, which
/// is what made the long tail look necessary.
pub const PRESENCE_CALIBRATION_TICKS: usize = 24;
/// The fewest scored evaluations a finished collection window may be frozen from.
///
/// A timed `--collect` run is ended by its window, not by a count: an operator standing
/// outside the room said it was empty, and the link decides how many evaluations it can
/// score inside that window (a 70 %-occupancy floor rejects the rest). Making the startup
/// count also decide whether those 30 s are storable would throw away the operator's
/// measurement because of a property of the radio. A q25 of two samples is one packet's
/// opinion though, so a floor remains.
pub const PRESENCE_MIN_COLLECTED: usize = 12;
/// Which low moment of the calibration window becomes the empty-room level. The
/// reference used the quietest tick so that a room which already holds somebody
/// still yields *something* quiet instead of adopting the occupied level as
/// "empty". That intent survives at q25, while one lucky quiet frame can no
/// longer pin the baseline for good — a running minimum did, and the baseline
/// then crept back at only 1% per tick, keeping the room "occupied" for minutes.
const PRESENCE_BASE_QUANTILE: f32 = 0.25;

/// The resting level a room nobody has measured is judged against.
///
/// No constant is right for every link — measured empty-room floors of this firmware's energy
/// have been seen near 0.012 on a board and near 0.31 in the simulator — so this value is not
/// a claim about a room. It is what presence scores against for the first
/// [`PRESENCE_CALIBRATION_TICKS`] scored ticks of a run that has no stored level, and it is
/// **replaced** by that run's own q25 the moment the count fills. Everything taken while it is
/// in force is marked 未标定 on screen and `provisional` in the CSV, and none of it is ever
/// written to the room file: reading a placeholder verdict as a measured one is the failure
/// this constant could otherwise cause. Its direction of error is deliberate — a placeholder
/// below the room's floor reads 有人, above it reads 无人 — so an unknown room announces
/// itself instead of looking empty.
pub const PRESENCE_DEFAULT_BASE: f32 = 0.05;

/// Where the presence resting level currently in force came from, which decides how far the
/// verdict built on it may be trusted and whether it may be stored.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaseSource {
    /// Read back from the room file: measured by an earlier run, trusted across restarts.
    Restored,
    /// Frozen from this run's first [`PRESENCE_CALIBRATION_TICKS`] scored ticks.
    Measured,
    /// [`PRESENCE_DEFAULT_BASE`]: nothing has been measured, and this run is collecting the
    /// level that will replace it.
    Provisional,
}

impl BaseSource {
    /// The form the CSV records this in, so an offline pass can decide how much to trust a
    /// verdict without the room file beside the capture.
    pub fn as_str(self) -> &'static str {
        match self {
            BaseSource::Restored => "restored",
            BaseSource::Measured => "measured",
            BaseSource::Provisional => "provisional",
        }
    }
}

/// `active_filter_ms = 350` at the default 250 ms report cadence. The firmware holds
/// ACTIVE for at least this long, so motion here cannot be released sooner either.
pub const FW_HOST_HOLD_TICKS: u32 = 2;

impl Detector {
    pub fn new(cfg: Config) -> Detector {
        let window = ((cfg.window_ms as usize * cfg.target_pps as usize) + 500) / 1000;
        // A collection set of zero would never freeze a baseline, and a caller that sizes
        // the window is asking for a count, not for silence.
        let calib_need = cfg.presence_calibration_ticks.max(1);
        let threshold = cfg.base_threshold;
        Detector {
            window: window.max(8),
            cfg,
            ring: VecDeque::new(),
            next_slot: 0,
            started: false,
            valid_in_ring: 0,
            threshold,
            calibrated: false,
            threshold_source: "shipped",
            fusion: Fusion::Ratios,
            jitter_evals: 0,
            jitter_reported: false,
            jitter_slots: 0,
            jitter_report_hz: 0.0,
            jitter_held: None,
            jitter_stale: 0,
            evidence_holds: 0,
            evidence_gaps: 0,
            logits: Vec::with_capacity(CALIBRATION_SAMPLE_LIMIT),
            calib_bursts: 0,
            calib_rejected: false,
            calib_attempts: 0,
            calib_motion_share: 0.0,
            calib_thin: 0,
            calib_thin_share: 0.0,
            calib_reason: "none",
            settle_ring: VecDeque::new(),
            block_max: f32::MIN,
            block_evals: 0,
            rest_logit: None,
            rest_streak: 0,
            presence: Presence {
                calib_need,
                ..Presence::default()
            },
            evals: 0,
            motion: false,
            hold_enter: 0,
            hold_release: 0,
        }
    }

    /// Slot window the detector scores, so callers can report what rate the
    /// configured window actually covers — and so `--pps auto` can state the window
    /// it just rebuilt.
    pub fn window(&self) -> usize {
        self.window
    }
    pub fn threshold(&self) -> f32 {
        self.threshold
    }
    pub fn is_calibrated(&self) -> bool {
        self.calibrated
    }

    /// The configuration this detector is running on, including the slot rate the
    /// grid, the window and the lag are currently counted in.
    pub fn config(&self) -> &Config {
        &self.cfg
    }

    /// Resize presence's own confirm/release counts, in ticks.
    ///
    /// A slot-grid retune rebuilds the detector from the configuration it was running, which
    /// carries presence's debounce over from a window that no longer exists: those counts are
    /// *ticks*, and the window they were sized against just changed length. An unnamed debounce
    /// means "sized to the window this verdict is measured over", so whoever knows why the
    /// window moved pushes the re-derived numbers here rather than leaving the old guess to
    /// answer for a four-second window at a one-second debounce.
    pub fn set_presence_ticks(&mut self, on: u32, off: u32) {
        self.cfg.presence_on_ticks = on.max(1);
        self.cfg.presence_off_ticks = off.max(1);
    }
    pub fn calib_bursts(&self) -> u64 {
        self.calib_bursts
    }

    /// Whether the room's own level is still unknown, how many calibration attempts have been
    /// discarded as contaminated, and the motion share of the worst one. This is a *reported*
    /// state: the printed threshold is the shipped one, and an operator who never learns that
    /// room calibration has not completed reads that bar as if the room had been measured.
    pub fn calibration_pending(&self) -> (bool, u32, f32) {
        (
            !self.calibrated,
            self.calib_attempts,
            self.calib_motion_share,
        )
    }

    /// Which test the newest rejected attempt failed — `"motion"`, `"thin"`, `"ceiling"` or
    /// `"none"` — and the thin-sample share of the worst attempt.
    ///
    /// The three causes need three different things from the operator: hold still, fix the
    /// link, or stop trusting this room's floor and pin a threshold. Naming the wrong one
    /// sends them off fixing the wrong thing, which is what the single
    /// "the room was walked through" sentence did on a board whose windows were merely
    /// twelve seconds wide and two thirds empty.
    pub fn calibration_rejection(&self) -> (&'static str, f32) {
        (self.calib_reason, self.calib_thin_share)
    }

    /// `(evaluations scored on held evidence, evaluations refused for want of evidence)`.
    /// The second only grows when the firmware's feature link stayed silent longer than
    /// [`JITTER_HOLD_EVALS`] evaluations, so a non-zero value there diagnoses a link, not a
    /// room.
    pub fn evidence_diagnostics(&self) -> (u64, u64) {
        (self.evidence_holds, self.evidence_gaps)
    }

    /// `true` while the verdict is scored from the upstream ratio pair, whose features
    /// count frames — so their meaning depends on the slot grid rate. The jitter logit
    /// does not: it is a median over a wall-clock window of a firmware measurement.
    pub fn scores_frame_counts(&self) -> bool {
        self.fusion == Fusion::Ratios
    }

    /// `true` once a full window exists with at least [`MIN_OCCUPANCY`] valid
    /// slots. Upstream refuses to score below that rather than emit a
    /// low-confidence reading, and this tool keeps that contract.
    /// How full the window is and how full it must get before the detector scores:
    /// `(valid_slots, window_slots, needed_slots)`. Reported apart from `is_ready` so
    /// an operator can tell "still filling" from "can never fill at this rate" — at
    /// 18 frames/s a window sized for 100 frames/s stays unready forever, which
    /// looks like a broken tool rather than a misconfigured one.
    /// Score the same full-window mean used to measure the empty room.
    pub fn update_presence(&mut self) -> f32 {
        self.presence.fresh = false;
        let values: Vec<f32> = self.ring.iter().flatten()
            .map(|sample| sample.turb_aggr)
            .filter(|value| value.is_finite())
            .collect();
        if values.len() < FEATURE_MIN_SAMPLES {
            self.presence.direction = None;
            return self.presence.score;
        }
        let rest_energy = values.iter().sum::<f32>() / values.len() as f32;
        let recent = &values[values.len() - values.len() / 4..];
        self.presence.scored = recent.iter().sum::<f32>() / recent.len() as f32;
        self.presence.scored_rest = rest_energy;

        let Some(slot) = self.presence.last_sample_slot else {
            return self.presence.score;
        };
        if self.presence.last_vote.is_some_and(|(_, last_slot)| last_slot == slot) {
            return self.presence.score;
        }
        let tick = self.presence.tick;
        let slot_ticks = (1000.0 / (self.cfg.target_pps.max(1) as f32
            * self.cfg.eval_ms.max(1) as f32)).max(1.0);
        let elapsed = self.presence.last_vote.map_or(1, |(last_tick, _)| tick - last_tick);
        let weight = (elapsed.max(1) as f32).min(slot_ticks);
        self.presence.last_vote = Some((tick, slot));
        self.presence.fresh = true;

        if self.presence.source.is_none() && self.cfg.presence_allow_provisional
            && !self.cfg.presence_wait_still
        {
            self.presence.base = PRESENCE_DEFAULT_BASE;
            self.presence.source = Some(BaseSource::Provisional);
        }
        if self.presence.collecting() {
            if self.cfg.presence_wait_still && !self.at_rest_for_calibration(rest_energy) {
                self.presence.calib.truncate(self.presence.calib_epoch);
                return 0.0;
            }
            if self.presence.calib_set().len() < self.presence.calib_need {
                self.presence.calib.push(rest_energy);
            }
            if self.presence.calib_set().len() >= self.presence.calib_need {
                if self.freeze_presence_level() {
                    self.presence.clear_votes();
                    self.presence.last_vote = Some((tick, slot));
                    self.presence.fresh = true;
                    self.presence.state = false;
                } else {
                    self.presence.calib.truncate(self.presence.calib_epoch);
                }
            }
            if !self.presence.calibrated() {
                return 0.0;
            }
        }

        let base = self.presence.base.max(1e-3);
        let reference = self.presence.reference();
        let deviation = (rest_energy - reference) / base;
        self.presence.activity = 0.8 * self.presence.activity + 0.2 * (self.motion as u8) as f32;
        let activity = if self.cfg.presence_follows_motion {
            PRESENCE_ACTIVITY_WEIGHT * self.presence.activity
        } else {
            0.0
        };
        let score = (deviation + activity).max(0.0);
        self.presence.score = score;

        let was_occupied = self.presence.state;
        let occupancy = self.slot_occupancy();
        let confidence = if self.ring_full() && occupancy >= CONFIDENT_OCCUPANCY {
            1.0
        } else if self.ring_full() && occupancy >= MIN_OCCUPANCY {
            0.75
        } else {
            THIN_TICK_WEIGHT
        };
        self.vote_presence(score, weight, confidence, slot_ticks);
        self.presence.direction = if !self.presence.provisional()
            && (was_occupied || self.presence.state || score >= self.cfg.presence_enter)
            && self.ring_full() && occupancy >= MIN_OCCUPANCY
        {
            self.direction_trend(reference + base * self.cfg.presence_enter)
        } else {
            None
        };
        score
    }

    fn vote_presence(&mut self, score: f32, weight: f32, confidence: f32, slot_ticks: f32) {
        let presence = &mut self.presence;
        let needed = if presence.state {
            self.cfg.presence_off_ticks
        } else {
            self.cfg.presence_on_ticks
        }.max(1);
        let tick = presence.tick;
        // Keep enough history to tolerate gaps and outliers. Old votes expire even
        // if subsequent ticks had no usable measurement.
        let horizon = 2 * u64::from(needed).max(slot_ticks.ceil() as u64);
        while presence.votes.front().is_some_and(|(at, _, _)| tick - *at >= horizon) {
            presence.votes.pop_front();
        }
        let high_now = score >= self.cfg.presence_enter;
        let quiet_now = score <= self.cfg.presence_exit;
        if high_now {
            presence.votes.push_back((tick, true, weight * confidence));
        } else if quiet_now {
            presence.votes.push_back((tick, false, weight));
        }
        let (high, quiet) = presence.votes.iter().fold((0.0, 0.0),
            |(high, quiet), &(_, occupied, weight)| {
                if occupied { (high + weight, quiet) } else { (high, quiet + weight) }
            });
        if !presence.state && high_now && high >= needed as f32 && high >= 2.0 * quiet {
            presence.state = true;
            presence.votes.clear();
        } else if presence.state && quiet_now && quiet >= needed as f32 && quiet > high {
            presence.state = false;
            presence.votes.clear();
        }
    }

    fn direction_trend(&self, entry_level: f32) -> Option<Direction> {
        let polarity = self.cfg.direction_polarity;
        if polarity == DirectionPolarity::Off {
            return None;
        }
        let recent_slots = (self.cfg.target_pps as usize).saturating_mul(3).max(6);
        let block = self.ring.len().min(recent_slots) / 3;
        if block < 2 {
            return None;
        }
        let start = self.ring.len() - 3 * block;
        let level = |offset| {
            let values: Vec<f32> = self.ring.iter().skip(start + offset).take(block)
                .flatten().map(|sample| sample.turb_aggr).filter(|value| value.is_finite())
                .collect();
            if values.len() * 4 < block * 3 || values.len() < 2 {
                return None;
            }
            median(&values)
        };
        let (early, middle, late) = (level(0)?, level(block)?, level(2 * block)?);
        let delta = late - early;
        let min_change = (0.15 * self.presence.base)
            .max(0.5 * (self.presence.reference() - self.presence.base));
        if early.max(late) <= entry_level || delta.abs() < min_change {
            return None;
        }
        // Require two meaningful steps in the same direction.
        let step = 0.2 * delta.abs();
        if (middle - early) * delta.signum() < step
            || (late - middle) * delta.signum() < step
        {
            return None;
        }
        Some(if (delta > 0.0) == (polarity == DirectionPolarity::RisingNear) {
            Direction::Approaching
        } else {
            Direction::Receding
        })
    }

    /// Whether this tick may join a `--calibrate` streak: the room has to read at rest both
    /// to the motion verdict and to its own level.
    ///
    /// The motion clause stays in force whichever way presence is scored. It is not the
    /// score's old coupling wearing a different hat: presence no longer reads that verdict,
    /// but the verdict is still the only witness this function has that nobody was crossing
    /// the room while its "empty" level was being written down, and the energy test alone
    /// cannot see a person who moves at a constant level. Dropping it made `--calibrate`
    /// freeze a walking room's level as the empty-room level in the test that covers
    /// exactly that, and a wrong baseline is worse than none: it is kept in the room file
    /// and answers every later run.
    fn at_rest_for_calibration(&self, energy: f32) -> bool {
        if !self.cfg.presence_only && self.motion {
            return false;
        }
        // Judged against the *lowest* level of the streak, not its last tick: comparing
        // neighbours lets any drift under the tolerance walk the baseline up to wherever
        // the room happened to be by the twenty-fourth tick.
        let Some(floor) = self.presence.calib.iter().copied().reduce(f32::min) else {
            return true; // the first tick of a candidate streak has nothing to be late against
        };
        energy <= floor * (1.0 + PRESENCE_STILL_TOLERANCE) + 1e-6
    }

    /// The room's resting level, once one exists — frozen from this run's calibration
    /// or adopted from an earlier one by [`Self::restore_presence_base`]. This is what
    /// [`crate::room`] persists: presence is the one verdict whose input outlives a run.
    pub fn presence_base(&self) -> Option<f32> {
        self.presence.source.is_some().then_some(self.presence.base)
    }

    /// Where [`Self::presence_base`] came from, or `None` while the run is withholding a
    /// verdict entirely. This is the difference between a number that measured this room and
    /// one it is only standing in for, so nothing may be stored or reported as measured
    /// without consulting it.
    pub fn presence_base_source(&self) -> Option<BaseSource> {
        self.presence.source
    }

    /// `(collected, needed)` for the resting level, so a report can state how much of the
    /// collection window actually qualified as at rest. A window that ended with 9 of 120 is
    /// a different outcome from one that never saw a still room at all, and only this says
    /// which happened.
    pub fn presence_calibration_progress(&self) -> (usize, usize) {
        self.presence.calibration()
    }

    /// Close a collection window: freeze the empty-room level from every scored evaluation
    /// the window actually delivered, and report whether anything storable came of it.
    ///
    /// The collection run's own deadline, not a sample count, is what ends collection: the
    /// operator declared the room empty and the radio decides how many evaluations fit in
    /// the window. So the configured target is a target here — reaching it early freezes
    /// the level during the run as before, falling short of it freezes the window's q25 at
    /// the deadline as long as [`PRESENCE_MIN_COLLECTED`] samples were scored. Idempotent:
    /// a level already frozen or restored is left exactly as it stands.
    pub fn finish_presence_collection(&mut self) -> bool {
        if !self.presence.collecting() {
            return matches!(self.presence.source, Some(BaseSource::Measured));
        }
        let floor = self.presence.calib_need.min(PRESENCE_MIN_COLLECTED);
        if self.presence.calib_set().len() < floor {
            // The grid moved late and what remains on it is too thin to quantile. Falling
            // back to the whole window keeps the operator's measurement (the run was started
            // by somebody who had just confirmed the room was empty) instead of throwing it
            // away, and says so in the report rather than presenting a mixed set as one
            // distribution.
            if self.presence.calib.len() < floor {
                return false;
            }
            self.presence.calib_epoch = 0;
            self.presence.calib_mixed = true;
        }
        self.freeze_presence_level()
    }

    fn freeze_presence_level(&mut self) -> bool {
        let samples = self.presence.calib_set();
        let Some(base) = quantile(samples, PRESENCE_BASE_QUANTILE).filter(|base| *base > 0.0)
        else {
            return false;
        };
        let quiet_q95 = quantile(samples, 0.95);
        self.presence.base = base;
        self.presence.quiet_q95 = quiet_q95;
        self.presence.source = Some(BaseSource::Measured);
        true
    }

    /// Note that this source's measurement grid changed: every level collected before it was
    /// measured on another distribution and no longer counts toward the baseline. The grid
    /// itself is free to move — on a burst-delivered link it has to — what it may not do is
    /// leave a collection window holding two different kinds of sample at once.
    pub fn note_grid_change(&mut self) {
        self.presence.calib_epoch = self.presence.calib.len();
    }

    /// How many collected levels a grid change set aside. Says "the window crossed K grid
    /// changes" rather than "the link delivered nothing", which is a different complaint and
    /// has a different fix (`--pps` pinned).
    pub fn presence_calibration_dropped(&self) -> usize {
        self.presence.calib_epoch
    }

    /// Whether the stored level had to be frozen across a grid change (mixed grids) rather
    /// than on one grid. The report says so on the line the operator reads.
    pub fn presence_calibration_mixed(&self) -> bool {
        self.presence.calib_mixed
    }

    /// The level that may be written to the room file: `Some` only when the level actually
    /// measured this room. The shipped placeholder stands in for an answer and is not a
    /// measurement, and storing it would make the next run load a constant as this room's
    /// resting level and print its verdicts as answers.
    pub fn storable_presence_base(&self) -> Option<f32> {
        match self.presence.source {
            Some(BaseSource::Restored) | Some(BaseSource::Measured) => Some(self.presence.base),
            _ => None,
        }
    }

    /// The distribution the baseline was frozen from: `(q25, median, q95, samples)`.
    ///
    /// `None` for a restored baseline, which has no samples of its own. Recorded when a
    /// baseline is written down because a lone constant cannot be questioned later: "the
    /// quietest quarter of 24 ticks sat at 0.0123 while their median was 0.0131" is what
    /// tells an operator whether that level was measured in an empty room or a busy one.
    pub fn presence_calibration_stats(&self) -> Option<(f32, f32, f32, usize)> {
        let samples = self.presence.calib_set();
        if samples.len() < self.presence.calib_need.min(PRESENCE_MIN_COLLECTED) {
            return None;
        }
        let q25 = quantile(samples, PRESENCE_BASE_QUANTILE)?;
        let mid = median(samples)?;
        let q95 = quantile(samples, 0.95)?;
        Some((q25, mid, q95, samples.len()))
    }

    /// Adopt a resting level measured on an earlier run, skipping 校准中 entirely.
    ///
    /// Returns `false` and changes nothing for a value that cannot be a level: a 0 or
    /// NaN baseline would divide every deviation by nothing and report the room as
    /// occupied forever, which is a worse failure than asking to calibrate again.
    pub fn restore_presence_base(&mut self, base: f32) -> bool {
        if !base.is_finite() || base <= 0.0 {
            return false;
        }
        self.presence.base = base;
        self.presence.source = Some(BaseSource::Restored);
        self.presence.quiet_q95 = None;
        self.presence.clear_votes();
        self.presence.state = false;
        true
    }

    pub fn restore_presence_distribution(&mut self, base: f32, q95: Option<f32>) -> bool {
        if !self.restore_presence_base(base) {
            return false;
        }
        self.presence.quiet_q95 = q95.filter(|q95| q95.is_finite() && *q95 >= base);
        true
    }

    pub fn forget_presence_calibration(&mut self) {
        self.presence = Presence {
            calib_need: self.cfg.presence_calibration_ticks.max(1),
            ..Presence::default()
        };
    }

    pub fn interrupt_presence(&mut self) {
        self.presence.clear_votes();
        self.presence.last_sample_slot = None;
        self.presence.activity = 0.0;
    }

    fn presence_needed_slots(&self) -> usize {
        FEATURE_MIN_SAMPLES.max(self.window.saturating_mul(2).div_ceil(3))
    }

    pub fn needed_slots(&self) -> usize {
        ((self.window as f32 * MIN_OCCUPANCY).ceil() as usize).max(FEATURE_MIN_SAMPLES)
    }

    /// Reports this source delivers in one window at its measured rate, or `0` while that
    /// rate is unobserved. [`Config::window_ms`] is the observation span, so a window of two
    /// seconds expects twice as many reports as a window of one.
    fn jitter_window_reports(&self) -> f64 {
        self.jitter_report_hz * (self.cfg.window_ms as f64 / 1000.0)
    }

    /// Below this the window is an outage, not a measurement, and the tick is refused.
    /// Scales with the link and never exceeds [`MIN_JITTER_SAMPLES`], so a fast link is held
    /// to the fitted bar while a 4 Hz link — the real device — is not refused for delivering
    /// what it is capable of.
    fn jitter_required_reports(&self) -> usize {
        let expected = self.jitter_window_reports();
        if expected <= 0.0 {
            return MIN_JITTER_SAMPLES;
        }
        (((expected * JITTER_REQUIRED_FRACTION).ceil()) as usize).clamp(2, MIN_JITTER_SAMPLES)
    }

    /// At least this many reports and the tick counts in the agreement statistics; fewer and
    /// it is shown but not charged to either side (see [`Eval::low_confidence`]). Always at
    /// least [`jitter_required_reports`], so a window is never both refused and merely
    /// flagged.
    fn jitter_confident_reports(&self) -> usize {
        let required = self.jitter_required_reports();
        let expected = self.jitter_window_reports();
        if expected <= 0.0 {
            return required;
        }
        (((expected * JITTER_CONFIDENT_FRACTION).ceil()) as usize).max(required)
    }

    /// Track the report rate from a window that carried some. Only a window with reports
    /// observes the rate: a starved window would otherwise drive the estimate — and with it
    /// both bars — towards zero, which is how an outage would end up proving itself.
    fn observe_jitter_rate(&mut self, slots_with_report: usize) {
        if slots_with_report == 0 || self.window == 0 {
            return;
        }
        let observed = slots_with_report as f64 * (1000.0 / self.cfg.window_ms as f64);
        self.jitter_report_hz = if self.jitter_report_hz <= 0.0 {
            observed
        } else {
            (1.0 - JITTER_CADENCE_ALPHA) * self.jitter_report_hz + JITTER_CADENCE_ALPHA * observed
        };
    }

    /// Evidence the active fusion needs before it will score, and how much the current window
    /// holds: `(have, need)`.
    ///
    /// The two rules differ because the two statistics differ. The ratio pair is computed
    /// from the frame grid and refuses below [`FEATURE_MIN_SAMPLES`] valid slots while
    /// [`MIN_OCCUPANCY`] governs the rest, so a partial grid changes what lag-1 means. The
    /// jitter is a median of firmware reports inside a wall-clock window: what makes one is a
    /// fraction of the rate this link delivers (`jitter_required_reports`), and how full the
    /// CSI grid happened to be is a separate question that the `occupancy` column already
    /// answers. Gating the jitter run on frame occupancy made a
    /// working detector print 不计分 for most of its ticks on a real device, because the
    /// 70% frame bar needs a packet rate the hardware does not deliver at a 1 s window.
    fn evidence(&self) -> (usize, usize) {
        match self.fusion {
            Fusion::Ratios => (self.valid_in_ring, self.needed_slots()),
            Fusion::Jitter => (self.jitter_slots, self.jitter_required_reports()),
        }
    }

    /// `true` while a held measurement may still carry the verdict — see
    /// [`JITTER_HOLD_EVALS`]. Checked here as well as in [`Detector::evaluate`] so the
    /// readiness report and the decision agree on which ticks the detector scores.
    fn hold_is_live(&self) -> bool {
        self.fusion == Fusion::Jitter
            && self.jitter_held.is_some()
            && self.jitter_stale <= JITTER_HOLD_EVALS
    }

    pub fn readiness(&self) -> (usize, usize, usize) {
        let (have, need) = if self.cfg.presence_only && !self.cfg.presence_follows_motion {
            (self.valid_in_ring, self.presence_needed_slots())
        } else {
            self.evidence()
        };
        (have, self.ring.len().max(self.window), need)
    }

    pub fn is_ready(&self) -> bool {
        if self.ring.len() < self.window {
            return false;
        }
        let (have, need) = self.evidence();
        // The hold has to be part of readiness, not just of the score: the window that lost
        // its feature packets fails the snapshot count, and refusing the tick there is what
        // `JITTER_HOLD_EVALS` exists to postpone.
        have >= need || self.hold_is_live()
    }

    /// Fraction of the window's slots that hold a valid CSI sample — the per-slot
    /// figure the `occupancy` column reports, readable also on a tick the detector
    /// refuses to score. A refused tick is precisely the case the grid choice needs
    /// to hear about, and it is the case [`Detector::evaluate`] stays silent on.
    pub fn slot_occupancy(&self) -> f32 {
        self.valid_in_ring as f32 / self.ring.len().max(1) as f32
    }

    /// `true` once the ring holds a whole window. Before that the ratio above counts
    /// valid slots over the slots *received so far*, so it describes the fill ramp
    /// after a start or a grid retune rather than what the grid can sustain — which is
    /// why a caller measuring occupancy has to wait for this.
    pub fn ring_full(&self) -> bool {
        self.ring.len() >= self.window
    }

    /// `(slots received, slots a window needs)` for the ring itself, independent of how
    /// much evidence each received slot carries.
    ///
    /// [`Detector::readiness`] reports evidence over `ring.len().max(window)`, which is
    /// the right denominator for a *score* and the wrong one for an explanation: while
    /// the ring is still filling — after a start, and after every grid retune — the
    /// shortage is the ring, and a message that only shows the evidence count reads as
    /// though the evidence rule failed. This is the figure that says otherwise.
    pub fn ring_progress(&self) -> (usize, usize) {
        (self.ring.len(), self.window)
    }

    /// Hand one absolute slot to the ring, filling any skipped slots as missing.
    ///
    /// A stall of at least one full window clears the history first: the old
    /// samples describe a channel state that is no longer reachable, and keeping
    /// them would let a stale window drive today's decision.
    pub fn push(&mut self, slot: u64, sample: Option<Sample>) -> bool {
        let carried_jitter = sample.and_then(|value| value.jitter);
        if !self.started {
            self.started = true;
            self.next_slot = slot;
        }
        if slot < self.next_slot {
            return false; // late duplicate for a slot already committed
        }
        let missing = slot - self.next_slot;
        let cleared = if missing >= self.window as u64 {
            self.clear_history();
            true
        } else {
            for _ in 0..missing {
                self.push_slot(None);
            }
            false
        };
        self.push_slot(sample);
        if sample.is_some() {
            self.presence.last_sample_slot = Some(slot);
        }
        self.next_slot = slot + 1;
        self.adopt_jitter_fusion(carried_jitter);
        cleared
    }

    /// Adopt the jitter fusion from what the ring holds, without waiting for a scored tick.
    ///
    /// This used to happen inside [`Detector::evaluate`], which made the decision depend on
    /// the rule it replaces: when the CSI link is lossy enough that the frame-occupancy bar
    /// never clears, the ratio rule refuses every tick, so no evaluation ever sees the jitter
    /// the firmware is reporting, so the detector stays on the rule that refuses. A ring
    /// holding [`MIN_JITTER_SAMPLES`] reports — of which at least one non-zero, since a
    /// firmware that does not fill the field reports 0.0 forever — is the whole evidence the
    /// switch needs, and it is available at push time.
    ///
    /// The switch must not stop at calibration either: the feature snapshot is a second,
    /// independent link, and a board whose sensing task reaches STABLE seconds after its CSI
    /// push would otherwise be stranded on the ratio pair — which ranks motion *below* quiet
    /// on the labelled capture (AUC 0.386) — for the rest of the run. A switch therefore voids
    /// the operating point and lets calibration rebuild it on the logit now being scored. It
    /// stays one-way, so the two fusions can never thrash a threshold back and forth.
    fn adopt_jitter_fusion(&mut self, carried: Option<f32>) {
        if self.fusion != Fusion::Ratios {
            return;
        }
        if matches!(carried, Some(value) if value > 0.0) {
            self.jitter_reported = true;
        }
        if self.jitter_slots >= self.jitter_required_reports() {
            self.jitter_evals += 1;
        }
        if self.jitter_reported && self.jitter_evals >= JITTER_ADOPT_EVALS {
            self.fusion = Fusion::Jitter;
            self.recalibrate_for_fusion();
        }
    }

    fn push_slot(&mut self, sample: Option<Sample>) {
        if self.ring.len() == self.window {
            if let Some(evicted) = self.ring.pop_front().flatten() {
                self.valid_in_ring -= 1;
                if evicted.jitter.is_some() {
                    self.jitter_slots -= 1;
                }
            }
        }
        if sample.is_some() {
            self.valid_in_ring += 1;
        }
        if sample.and_then(|value| value.jitter).is_some() {
            self.jitter_slots += 1;
        }
        self.ring.push_back(sample);
    }

    /// Drop the sample history but keep the calibrated threshold: after a long
    /// silence the room may have changed, so the features must be rebuilt while
    /// the agreed operating point stays put.
    fn clear_history(&mut self) {
        self.ring.clear();
        self.interrupt_presence();
        self.hold_enter = 0;
        self.hold_release = 0;
        self.valid_in_ring = 0;
        self.jitter_slots = 0;
        self.motion = false;
        // A gap this long also invalidates what is being held: the last measured jitter
        // describes the channel state that was just discarded.
        self.jitter_held = None;
        self.jitter_stale = 0;
    }

    /// `(slots carrying a report, median over them)`; the median is `None` below
    /// [`MIN_JITTER_SAMPLES`].
    ///
    /// Median rather than mean because one chair-scrape inside the window must not
    /// move the verdict, and because the firmware's own tooling filters the same
    /// way (`console_test/main/app_main.c:434` takes a median of its jitter
    /// buffer). This is also the statistic the shipped constants were fitted on:
    /// the same labelled capture scores AUC 0.896 per packet but **0.995** per
    /// window median, so averaging or sampling the feature differently would silently
    /// change what the constants mean.
    fn jitter_window(&self) -> (usize, Option<f32>) {
        let values: Vec<f32> = self
            .ring
            .iter()
            .filter_map(|slot| slot.and_then(|sample| sample.jitter))
            .collect();
        debug_assert_eq!(
            self.jitter_slots,
            values.len(),
            "the pushed-slot counter must agree with the ring"
        );
        if values.len() < MIN_JITTER_SAMPLES {
            return (values.len(), None);
        }
        (values.len(), median(&values))
    }

    /// The empty-room level the operating point is anchored to, in the logit the
    /// active fusion actually produces.
    fn idle_anchor(&self) -> f32 {
        match self.fusion {
            Fusion::Jitter => JITTER_IDLE_Q95_LOGIT,
            Fusion::Ratios => TRAIN_IDLE_Q95_LOGIT,
        }
    }

    /// The probability MOTION has to fall under to release, never above the entry bar.
    ///
    /// Two floors and the entry bar as a ceiling. The first floor is where this room is
    /// actually seen at rest, one margin up, so a room that never reaches the fitted floor
    /// still releases; the second is the fitted empty-room floor from [`Self::idle_anchor`],
    /// which is the higher of the two in the kind of quiet room the weights were fitted on and
    /// therefore leaves that case behaving exactly as before. Clamping to `self.threshold` is
    /// what makes latching impossible rather than merely unlikely: at worst the two bars
    /// coincide, one tick below which the release counter advances — the upstream single-bar
    /// behaviour, which can split an episode but cannot hold 运动 forever.
    fn release_bar(&self) -> f32 {
        match self.fusion {
            Fusion::Ratios => self.threshold,
            Fusion::Jitter => {
                let floor = sigmoid(self.idle_anchor() - JITTER_RELEASE_MARGIN_LOGITS);
                let room = self
                    .rest_logit
                    .map_or(floor, |rest| sigmoid(rest + JITTER_RELEASE_MARGIN_LOGITS));
                room.max(floor).min(self.threshold)
            }
        }
    }

    /// Fold one tick into the room's rest level, gated on a streak of at-rest ticks.
    ///
    /// Only ticks the verdict itself calls idle feed the estimate, so it describes the room
    /// rather than the crossing passing through it. The streak matters for the same reason:
    /// the ticks the entry debounce needs are idle in verdict but measured at the walking
    /// level, and seeding from them would collapse the release bar onto the entry bar during
    /// exactly the crossing this hysteresis exists to smooth.
    fn observe_rest_level(&mut self, at_rest: bool, fused: f32) {
        if !at_rest {
            self.rest_streak = 0;
            return;
        }
        self.rest_streak += 1;
        if self.rest_streak < REST_MIN_IDLE_TICKS {
            return;
        }
        self.rest_logit = Some(match self.rest_logit {
            None => fused,
            Some(previous) => previous + REST_LEVEL_ALPHA * (fused - previous),
        });
    }
}

/// Linear-interpolated quantile (same convention as the Python reference, i.e.
/// `numpy.quantile(..., method="linear")`).
pub fn quantile(values: &[f32], q: f32) -> Option<f32> {
    let mut sorted: Vec<f32> = values.iter().copied().filter(|v| v.is_finite()).collect();
    if sorted.is_empty() {
        return None;
    }
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    if sorted.len() == 1 {
        return Some(sorted[0]);
    }
    let pos = q.clamp(0.0, 1.0) * (sorted.len() - 1) as f32;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    if lo == hi {
        return Some(sorted[lo]);
    }
    let frac = pos - lo as f32;
    Some(sorted[lo] + (sorted[hi] - sorted[lo]) * frac)
}

pub fn median(values: &[f32]) -> Option<f32> {
    quantile(values, 0.5)
}

/// Hampel outlier rejection over the slot grid.
///
/// Operates on positions, not on the compacted valid list: a missing slot stays
/// missing and simply does not contribute to a neighbour's median. Replacing an
/// outlier with the local median keeps the slot *valid*, which is what upstream
/// does and what keeps the lag features aligned across the window.
pub fn hampel(slots: &[Option<f32>], window: usize, nsigma: f32) -> Vec<Option<f32>> {
    if window < 3 {
        return slots.to_vec();
    }
    let half = (window / 2) as isize;
    let mut out: Vec<Option<f32>> = Vec::with_capacity(slots.len());
    for (i, cur) in slots.iter().enumerate() {
        let Some(value) = cur else {
            out.push(None);
            continue;
        };
        let lo = (i as isize - half).max(0) as usize;
        let hi = (i as isize + half).min(slots.len() as isize - 1) as usize;
        let neighbourhood: Vec<f32> = slots[lo..=hi]
            .iter()
            .filter_map(|v| *v)
            .filter(|v| v.is_finite())
            .collect();
        if neighbourhood.len() < 4 {
            out.push(*cur);
            continue;
        }
        let Some(center) = median(&neighbourhood) else {
            out.push(*cur);
            continue;
        };
        let deviations: Vec<f32> = neighbourhood.iter().map(|v| (v - center).abs()).collect();
        let Some(mad) = median(&deviations) else {
            out.push(*cur);
            continue;
        };
        // 1.4826 rescales the MAD of a normal distribution to one sigma.
        let scale = 1.4826 * mad;
        if scale > f32::EPSILON && (value - center).abs() > nsigma * scale {
            out.push(Some(center));
        } else {
            out.push(*cur);
        }
    }
    out
}

/// Lag-`lag` autocorrelation of the turbulence series.
///
/// Stationary human motion makes the spatial CV pattern persist from one frame to
/// the next, so this rises under motion and falls to noise level in an empty room.
/// Both sides of every pair must be valid — this is precisely the property that
/// gap interpolation destroys, which is why missing slots are never filled here.
pub fn lag_autocorrelation(slots: &[Option<f32>], lag: usize) -> Option<f32> {
    if lag == 0 || slots.len() <= lag {
        return None;
    }
    let valid: Vec<f32> = slots
        .iter()
        .filter_map(|v| *v)
        .filter(|v| v.is_finite())
        .collect();
    if valid.len() < FEATURE_MIN_SAMPLES {
        return None;
    }
    let mean = valid.iter().copied().sum::<f32>() / valid.len() as f32;
    let var = valid.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / valid.len() as f32;
    // A constant series has no correlation to measure, and the upstream core
    // (`calc_autocorrelation`, `variance < 1e-10`) reports that as *zero*, not as
    // "unknown". Reporting None here instead would make the monitor fall silent in
    // the one situation it matters most — a still room drives turbulence towards
    // constant — and every quiet tick would then count as "host had no opinion"
    // while the firmware confidently reports IDLE.
    if var <= 1e-10 {
        return Some(0.0);
    }
    let mut cov = 0.0f32;
    let mut pairs = 0u32;
    for i in lag..slots.len() {
        if let (Some(a), Some(b)) = (slots[i], slots[i - lag]) {
            if a.is_finite() && b.is_finite() {
                cov += (a - mean) * (b - mean);
                pairs += 1;
            }
        }
    }
    if pairs < MIN_LAG_PAIRS as u32 {
        return None;
    }
    Some((cov / pairs as f32) / var)
}

/// Interquartile range over mean of the aggregated turbulence series.
///
/// Where autocorrelation captures how steady the pattern is, this captures how
/// uneven the room response is across the band. The mean in the denominator makes
/// it a ratio again, so a stronger or weaker received signal does not move it.
pub fn iqr_over_mean(values: &[f32]) -> Option<f32> {
    let clean: Vec<f32> = values.iter().copied().filter(|v| v.is_finite()).collect();
    if clean.len() < FEATURE_MIN_SAMPLES {
        return None;
    }
    let mean = clean.iter().copied().sum::<f32>() / clean.len() as f32;
    if mean <= 1e-6 {
        return None;
    }
    let q25 = quantile(&clean, 0.25)?;
    let q75 = quantile(&clean, 0.75)?;
    Some((q75 - q25) / mean)
}

/// Outcome of one startup-calibration attempt.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Calib {
    /// Not enough clean evidence yet; keep the shipped threshold.
    Waiting,
    /// A contiguous burst was detected; keep collecting instead of adapting to it.
    Burst,
    /// q95 of the clean calibration evidence, in logits.
    Ready(f32),
}

impl Detector {
    /// Evaluate the current window. `None` means the detector declines to score: fewer than a
    /// full window, too little evidence for the active fusion (see [`Detector::evidence`]),
    /// ratio features that cannot be formed under the ratio rule, or a jitter gap longer than
    /// [`JITTER_HOLD_EVALS`] evaluations.
    pub fn evaluate(&mut self) -> Option<Eval> {
        self.presence.tick += 1;
        let presence_ready = self.cfg.presence_only && !self.cfg.presence_follows_motion
            && self.ring_full() && self.valid_in_ring >= self.presence_needed_slots();
        if !self.is_ready() && !presence_ready {
            self.presence.direction = None;
            return None;
        }
        let turb_raw: Vec<Option<f32>> = self.ring.iter().map(|s| s.map(|v| v.turb)).collect();
        let aggr_raw: Vec<Option<f32>> = self.ring.iter().map(|s| s.map(|v| v.turb_aggr)).collect();
        let (turb, aggr) = if self.cfg.hampel {
            (
                hampel(&turb_raw, self.cfg.hampel_window, self.cfg.hampel_nsigma),
                hampel(&aggr_raw, self.cfg.hampel_window, self.cfg.hampel_nsigma),
            )
        } else {
            (turb_raw, aggr_raw)
        };

        // Neither ratio feature may silence the tick on its own: under the jitter fusion
        // they are reported, not scored, and a lossy CSI link is no reason to stop reporting a
        // room the firmware is still measuring. The `?`s that consumed them here were
        // a ratio-fusion requirement leaking into a score that never reads them.
        let autocorr = lag_autocorrelation(&turb, self.cfg.lag_slots.max(1));
        let aggr_vals: Vec<f32> = aggr.iter().filter_map(|v| *v).collect();
        let iqr = iqr_over_mean(&aggr_vals);
        // Which fusion owns this tick is decided in `push`, where the evidence for it exists even
        // when this rule refuses to score — see [`Detector::adopt_jitter_fusion`].
        let (jitter_slots, jitter) = self.jitter_window();
        // The report rate is learned from every window that carries reports, including the
        // ratio-fusion ones before the jitter fusion is adopted, so the bars the switch is
        // judged against already describe this link.
        self.observe_jitter_rate(jitter_slots);

        let mut evidence_held = false;
        let fused = match self.fusion {
            Fusion::Ratios => {
                match (autocorr, iqr) {
                    (Some(autocorr), Some(iqr)) if self.is_ready() => {
                        let z_autocorr = (autocorr - AUTOCORR_CENTER) / AUTOCORR_SCALE;
                        let z_iqr = (iqr - IQR_CENTER) / IQR_SCALE;
                        INTERCEPT + AUTOCORR_WEIGHT * z_autocorr + IQR_WEIGHT * z_iqr
                    }
                    _ if presence_ready => f32::NAN,
                    _ => return None,
                }
            }
            Fusion::Jitter => {
                let scored = match jitter {
                    Some(value) => {
                        self.jitter_held = Some(value);
                        self.jitter_stale = 0;
                        value
                    }
                    // The window holds no measurement of the room. Hold the last one for
                    // [`JITTER_HOLD_EVALS`] evaluations — a walk does not end because the
                    // feature task dropped packets, and an empty room does not start one
                    // because they arrived — then stop answering. The `map_or(0.0, ..)` this
                    // replaces scored the case at the idle centre, which printed 空闲 while a
                    // person was walking.
                    None => {
                        self.jitter_stale += 1;
                        match self.jitter_held {
                            Some(held) if self.jitter_stale <= JITTER_HOLD_EVALS => {
                                evidence_held = true;
                                self.evidence_holds += 1;
                                held
                            }
                            _ => {
                                self.evidence_gaps += 1;
                                if presence_ready {
                                    f32::NAN
                                } else {
                                    return None;
                                }
                            }
                        }
                    }
                };
                JITTER_INTERCEPT + JITTER_WEIGHT * (scored - JITTER_CENTER) / JITTER_SCALE
            }
        };

        // `--presence-only` leaves the motion bar exactly where the factory put it. That loop
        // needs a window the room spent at rest, and on this link the window has never once
        // assembled — 12 minutes of capture, 2820 scored ticks, every one still reporting
        // `threshold_source = shipped` — so running it adopts nothing and prints a rejection
        // the operator cannot act on. The score itself is still computed below: the CSV
        // carries it, and `release_bar` keeps its meaning for an offline look.
        let motion_available = fused.is_finite();
        if motion_available && !self.cfg.presence_only {
            self.calibrate_startup(fused);
            self.track_settled_level(fused);
        }

        let prob = sigmoid(fused);
        // Floor case: with the threshold sitting on the empty-room floor the calibration
        // evidence was too weak to separate motion from clutter. `noisy_link` is
        // reported as a diagnostic; the decision itself stays a plain threshold
        // comparison so behaviour remains reproducible.
        let at_floor = (self.threshold - sigmoid(self.idle_anchor())).abs() < 1e-4;
        // A statement about the motion bar, not about the room: under `--presence-only` that
        // bar is the factory one by definition, so claiming 链路差 from it would flag every
        // tick of a healthy link — and `low_confidence()` folds this flag in, which would put
        // an unfitted motion bar into the presence tick's confidence.
        let noisy_link = !self.cfg.presence_only && at_floor && prob > NOISY_LINK_THRESHOLD;
        // Upstream state machine: one window over the threshold is not a state change.
        // `raw_motion` is this tick's verdict, `motion` the debounced state that is
        // actually reported, so a single noisy window cannot flip the display.
        let raw_motion = prob > self.threshold;
        // Release on a lower bar than entry whenever the jitter fusion owns the verdict: see
        // [`JITTER_RELEASE_MARGIN_LOGITS`] and [`Detector::release_bar`]. `release_bar` never
        // exceeds the entry bar, so the ratio fusion (where the two are equal) reproduces the
        // upstream single bar.
        let release_bar = self.release_bar();
        // The room's rest level is learned from ticks the verdict calls idle, which has to be
        // judged before this tick's debounce has spoken.
        let at_rest = !self.motion && !raw_motion;
        if !motion_available {
            self.hold_enter = 0;
            self.hold_release = 0;
        } else if raw_motion {
            self.hold_enter = self.hold_enter.saturating_add(1);
            self.hold_release = 0;
            if self.hold_enter >= self.cfg.on_hits {
                self.motion = true;
            }
        } else if prob > release_bar {
            // Inside the band: the tick confirms neither motion nor the room at rest, so the
            // state holds and only the entry streak resets, as it does below the bar.
            self.hold_enter = 0;
        } else {
            self.hold_release = self.hold_release.saturating_add(1);
            self.hold_enter = 0;
            if self.hold_release >= self.cfg.off_hits.max(FW_HOST_HOLD_TICKS) {
                self.motion = false;
            }
        }
        if motion_available {
            self.observe_rest_level(at_rest, fused);
        }
        self.evals += 1;

        Some(Eval {
            autocorr,
            iqr,
            logit: fused,
            prob,
            threshold: self.threshold,
            threshold_source: self.threshold_source,
            release_bar,
            raw_motion,
            motion_available,
            motion: self.motion,
            occupancy: self.slot_occupancy(),
            drift: self.update_presence(),
            presence: self.presence.state,
            presence_calibrated: self.presence.calibrated(),
            presence_calibration: self.presence.calibration(),
            // Read after `update_presence` above: that call is what moves the baseline (it
            // learns while the room reads empty), and this field is the level the drift
            // beside it was divided by.
            presence_base: self.presence.base,
            // Read after `update_presence` above, which is the tick that may freeze the real
            // level and retire the placeholder.
            presence_base_source: self.presence.source,
            // Likewise read after `update_presence`: these are the two levels that tick was
            // scored on, and the CSV row is where they have to survive to be useful.
            presence_energy: self.presence.scored,
            presence_rest_energy: self.presence.scored_rest,
            presence_reference: self.presence.reference(),
            presence_fresh: self.presence.fresh,
            direction: self.presence.direction,
            valid: self.valid_in_ring,
            window: self.ring.len(),
            noisy_link,
            calibrated: self.calibrated,
            jitter,
            jitter_slots,
            jitter_confident: self.jitter_confident_reports(),
            evidence_held,
            fusion: self.fusion,
        })
    }

    /// Void an operating point that was measured on the other fusion's logit.
    ///
    /// Both bars are statements about one quantity — `TRAIN_IDLE_Q95_LOGIT` for the
    /// ratio pair, `JITTER_IDLE_Q95_LOGIT` for the jitter — so switching fusions
    /// mid-run has to reopen calibration instead of carrying a threshold across. The
    /// evidence buffer goes with it: logits collected under the ratio pair say nothing
    /// about the jitter logit's idle level. Until that calibration completes again the
    /// detector scores against the jitter logit's shipped bar, which sits well above a
    /// seated room, so the gap between switching and re-anchoring errs towards idle.
    fn recalibrate_for_fusion(&mut self) {
        self.logits.clear();
        // The buffer this counter described is gone with the fusion that filled it, and a
        // rejection reason measured in the other logit would be reported against a
        // calibration that has not been attempted yet.
        self.calib_thin = 0;
        self.calib_reason = "none";
        self.calibrated = false;
        self.threshold_source = "shipped";
        self.threshold = JITTER_DEFAULT_THRESHOLD;
        // The settle tracker remembers how high the *other* logit ran; feeding that
        // history to a threshold it never produced would lower the bar for no reason.
        self.settle_ring.clear();
        self.block_max = f32::MIN;
        self.block_evals = 0;
        // Same reason for the release bar's anchor: the level the room rests at was measured
        // in the other fusion's logit, where the same number means something else.
        self.rest_logit = None;
        self.rest_streak = 0;
    }

    /// Room-condition calibration, in logit space and one-sided.
    ///
    /// A room whose clutter already sits at the trained empty-room level must not
    /// be normalised to the usual operating point, so the observed q95 is added at
    /// half strength and the bar rises only as far as that room's own idle level
    /// requires. A contiguous motion burst inside the calibration window is
    /// rejected outright instead of being averaged into the floor — the classic
    /// failure where someone walks past while the detector is calibrating. A buffer that
    /// is still two-populated after that — its q95 sitting far above its own median — has
    /// no room level to report, and widens or refuses instead (see
    /// [`CALIBRATION_MAX_IDLE_SPREAD_LOGITS`]).
    fn calibrate_startup(&mut self, fused: f32) {
        if self.calibrated {
            return;
        }
        if self.logits.len() < CALIBRATION_SAMPLE_LIMIT {
            // Counted per sample, and only the frame-occupancy half of the low-confidence
            // rule: the other half, `noisy_link`, is derived from the threshold this
            // calibration is trying to set, so it cannot vote on its own result.
            if self.slot_occupancy() < CONFIDENT_OCCUPANCY {
                self.calib_thin += 1;
            }
            self.logits.push(fused);
        }
        let count = self.logits.len();
        if count < CALIBRATION_MIN_SAMPLES {
            return;
        }
        let wanted =
            CALIBRATION_BASE_SAMPLES + self.calib_bursts as usize * CALIBRATION_RECHECK_SAMPLES;
        let at_limit = count >= CALIBRATION_SAMPLE_LIMIT;
        if count < wanted && !at_limit {
            return;
        }
        match startup_quantile(&self.logits, at_limit) {
            Calib::Waiting => {}
            Calib::Burst => self.calib_bursts += 1,
            Calib::Ready(q95) => {
                // Two populations inside one "room at rest" reading: the q95 about to
                // become the room's floor sits further above this buffer's own median
                // than the upstream rule is willing to call clutter. Extend the window
                // while there is budget left — the missing evidence is simply more time
                // with the room still — and refuse only a buffer that is still
                // two-populated once the budget is exhausted.
                let median = quantile(&self.logits, 0.5).unwrap_or(q95);
                // Either half of the test can fail: the buffer's own spread, or its level.
                // The ceiling is what catches a room that was walked through for the entire
                // calibration window — tight, self-consistent, and not the room at rest.
                let ceiling = match self.fusion {
                    Fusion::Jitter => CALIBRATION_MAX_IDLE_LOGITS,
                    Fusion::Ratios => CALIBRATION_MOTION_LOGIT,
                };
                if q95 - median > CALIBRATION_MAX_IDLE_SPREAD_LOGITS || q95 > ceiling {
                    // Two populations inside one "room at rest" reading: the q95 about to
                    // become the room's floor sits further above this buffer's own median than
                    // the upstream rule is willing to call clutter. These samples are not the
                    // room at rest, so they are dropped and calibration waits for the next
                    // quiet stretch — keeping them and re-asking after a wider window only
                    // reads the same walking twice, which is what the widening path did on the
                    // V5 board (seven rejections consuming the whole 120-sample budget, then a
                    // refusal, with the room occupied throughout). The worst motion share seen
                    // is kept for the report and the shipped bar stays in force meanwhile: a
                    // known operating point rather than a wrong one. Deferring costs this
                    // room's own threshold; it never costs the ability to answer.
                    self.calib_motion_share =
                        self.calib_motion_share.max(motion_share(&self.logits));
                    self.reject_calibration("motion");
                    return;
                }
                // Sparse is not quiet. A buffer assembled mostly from windows that could
                // not fill their grid has no room level in it however still the room was —
                // it reports the frames that happened to arrive — so it is refused under
                // its own name rather than being counted as another walking-through.
                let thin_share = self.calib_thin as f32 / count.max(1) as f32;
                self.calib_thin_share = self.calib_thin_share.max(thin_share);
                if thin_share > CALIBRATION_MAX_THIN_SHARE {
                    self.reject_calibration("thin");
                    return;
                }
                let (anchor, base) = match self.fusion {
                    Fusion::Jitter => (JITTER_IDLE_Q95_LOGIT, JITTER_DEFAULT_THRESHOLD),
                    Fusion::Ratios => (TRAIN_IDLE_Q95_LOGIT, self.cfg.base_threshold),
                };
                let adapted = logit(base) + CALIBRATION_STRENGTH * (q95 - anchor);
                // The ceiling is a refusal, not a value. A measured floor implying a bar
                // above [`CALIBRATION_MAX_THRESHOLD`] is not a room with a high floor but a
                // measurement that never saw the room at rest; clamping it to the ceiling
                // and calling that calibration left the bench board comparing every verdict
                // against 0.987, where only a saturated probability reports 运动 and every
                // ordinary one reads 低置信.
                let adopted = sigmoid(adapted);
                if adopted > CALIBRATION_MAX_THRESHOLD {
                    self.reject_calibration("ceiling");
                    return;
                }
                self.threshold = adopted.max(sigmoid(anchor));
                self.calibrated = true;
                self.calib_reason = "none";
                self.threshold_source = "startup";
            }
        }
    }

    /// Discard a calibration attempt that does not describe the room at rest, naming the
    /// test it failed. The shipped bar stays in force meanwhile, and the next quiet
    /// stretch tries again — this is a deferral, not a terminal refusal.
    fn reject_calibration(&mut self, reason: &'static str) {
        self.calib_attempts += 1;
        self.calib_rejected = true;
        self.calib_reason = reason;
        self.logits.clear();
        self.calib_thin = 0;
    }
}

impl Detector {
    /// Keep this room's threshold across a slot-grid retune.
    ///
    /// A retune rebuilds the detector because every feature is counted in slots — except
    /// the jitter. Its threshold is the fitted curve evaluated at a median of firmware
    /// reports inside a wall-clock window, and it also drives the release bar, so throwing
    /// it away at a retune would silently send a calibrated run back to the shipped
    /// constant mid-capture. The ratio pair *is* a slot quantity, so there the calibration
    /// is dropped exactly as before.
    pub fn carry_calibration_from(&mut self, prior: &Detector) {
        // Presence crosses a retune whatever the fusion measures. Its resting level is a
        // per-frame quantity — the slot grid only decides how deeply it is averaged — so
        // a baseline, especially one read back from the room file, must not be thrown
        // away the first time the grid retunes and send the run back to 校准中.
        self.presence = prior.presence.clone();
        self.interrupt_presence();
        if prior.fusion != Fusion::Jitter || !prior.calibrated_to_room() {
            return;
        }
        self.fusion = Fusion::Jitter;
        self.jitter_report_hz = prior.jitter_report_hz;
        self.threshold = prior.threshold;
        self.threshold_source = prior.threshold_source;
        self.calibrated = prior.calibrated;
        self.calib_rejected = prior.calib_rejected;
        self.calib_bursts = prior.calib_bursts;
        self.calib_attempts = prior.calib_attempts;
        self.calib_motion_share = prior.calib_motion_share;
        self.calib_thin_share = prior.calib_thin_share;
        self.calib_reason = prior.calib_reason;
    }

    /// Reopen a threshold that calibration pushed too high.
    ///
    /// Long recordings keep their quietest stretches near the front, so a
    /// threshold derived from them can stay unreachable once a room settles. Every
    /// [`SETTLE_BLOCK_EVALS`] evaluations the loudest logit of the block is kept;
    /// once [`SETTLE_BLOCK_LIMIT`] blocks exist, the median of those maxima plus
    /// the margin is a genuinely observed quiet level. This path only ever lowers
    /// the threshold, so it cannot manufacture false positives.
    fn track_settled_level(&mut self, fused: f32) {
        // Runs while the room's own level is still unknown (`calib_rejected`) as well: the bar in
        // force then is the shipped one, measured in another room, and this room's quietest
        // blocks are the only evidence about it that exists. The path only ever lowers a bar,
        // so waiting for a calibration that may never complete buys nothing.
        if !self.calibrated && !self.calib_rejected {
            return;
        }
        self.block_max = self.block_max.max(fused);
        self.block_evals += 1;
        if self.block_evals < SETTLE_BLOCK_EVALS {
            return;
        }
        self.block_evals = 0;
        if self.settle_ring.len() == SETTLE_BLOCK_LIMIT {
            self.settle_ring.pop_front();
        }
        self.settle_ring.push_back(self.block_max);
        self.block_max = f32::MIN;
        if self.settle_ring.len() < SETTLE_BLOCK_LIMIT {
            return;
        }
        let block_maxima: Vec<f32> = self.settle_ring.iter().copied().collect();
        let Some(median_max) = median(&block_maxima) else {
            return;
        };
        // The margin and the floor must live in the logit being scored. `SETTLE_MARGIN_LOGITS`
        // is the ratio pair's idle-to-motion step; applying it to a jitter logit asked for a
        // level above the entry bar in every state the device reached, so this recovery never
        // ran. The floor is `idle_anchor()` for the same reason — it was hardcoded to the
        // ratio pair's anchor, which the jitter logit sits on with a different threshold.
        let margin = match self.fusion {
            Fusion::Jitter => SETTLE_MARGIN_JITTER_LOGITS,
            Fusion::Ratios => SETTLE_MARGIN_LOGITS,
        };
        let candidate = median_max + margin;
        if candidate <= self.idle_anchor() {
            return;
        }
        let candidate_prob = sigmoid(candidate);
        if candidate_prob < self.threshold {
            self.threshold = candidate_prob;
            self.threshold_source = "settled";
        }
    }
}

/// Share of the calibration buffer sitting more than
/// [`CALIBRATION_MAX_IDLE_SPREAD_LOGITS`] above the buffer's own median: the ticks an
/// operator saw printed as 运动 while the tool was calibrating.
///
/// Measured against the median rather than against the absolute
/// [`CALIBRATION_MOTION_LOGIT`], because the scored statistic is a window median: a walk
/// lasting a few seconds lifts the windows it overlaps without necessarily reaching the
/// absolute motion bar, and a report reading "0%" while a third of the screen said 运动
/// would be a report nobody can check against what they were doing. Reported, never
/// decided on — the decision is the spread of the q95 itself.
fn motion_share(logits: &[f32]) -> f32 {
    if logits.is_empty() {
        return 0.0;
    }
    let median = match quantile(logits, 0.5) {
        Some(value) => value,
        None => return 0.0,
    };
    let cut = median + CALIBRATION_MAX_IDLE_SPREAD_LOGITS;
    let high = logits.iter().filter(|value| **value > cut).count();
    high as f32 / logits.len() as f32
}

/// Startup q95 with contiguous-burst rejection, matching upstream
/// `_collect_calibration_sample` / `_trim_burst`.
fn startup_quantile(logits: &[f32], at_limit: bool) -> Calib {
    let Some(all) = quantile(logits, STARTUP_QUANTILE) else {
        return Calib::Waiting;
    };
    if logits.len() <= CALIBRATION_BURST_SAMPLES {
        // Uncapped on purpose. The accept site compares this against
        // [`CALIBRATION_MOTION_LOGIT`] to decide whether the buffer is the room at rest at
        // all, and a value clamped to that ceiling cannot pass a `>` test against it: the
        // clamp made the test structurally unable to fire, and the bench board's starved,
        // twelve-second windows were adopted at 0.9866 — a hair under the bar the clamp
        // existed to enforce.
        return Calib::Ready(all);
    }
    // Removing the worst contiguous run always lowers the q95 somewhat; if it
    // lowers it by a lot, that run was motion rather than room clutter.
    let mut best = all;
    for start in 0..=(logits.len() - CALIBRATION_BURST_SAMPLES) {
        let rest: Vec<f32> = logits[..start]
            .iter()
            .chain(logits[start + CALIBRATION_BURST_SAMPLES..].iter())
            .copied()
            .collect();
        if rest.len() < CALIBRATION_MIN_SAMPLES {
            continue;
        }
        if let Some(q) = quantile(&rest, STARTUP_QUANTILE) {
            if q < best {
                best = q;
            }
        }
    }
    if all - best > CALIBRATION_BURST_LOGITS {
        return if at_limit {
            Calib::Ready(best)
        } else {
            Calib::Burst
        };
    }
    Calib::Ready(all)
}

impl Detector {
    /// Does the operating point come from *this* room — a calibration window or a
    /// settled block — rather than the shipped constant fitted elsewhere?
    pub fn calibrated_to_room(&self) -> bool {
        matches!(self.threshold_source, "startup" | "settled")
    }

    /// Which rule currently owns the operating point, for the report line.
    pub fn threshold_source_label(&self) -> &'static str {
        self.threshold_source
    }

    /// Which feature pair is being scored: `jitter` once the firmware reports it,
    /// `ratios` while it does not. A verdict means something different in each, so
    /// the report line has to say which one produced it.
    pub fn fusion_label(&self) -> &'static str {
        self.fusion.label()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic uniform source; test outcomes must not depend on the platform
    /// RNG implementation.
    struct Lcg(u64);
    impl Lcg {
        fn unit(&mut self) -> f32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 40) as f32) / ((1u64 << 24) as f32)
        }
    }

    fn run_series(values: &[f32]) -> Option<Eval> {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut last = None;
        for (i, value) in values.iter().enumerate() {
            det.push(
                i as u64,
                Some(Sample {
                    turb: *value,
                    turb_aggr: *value,
                    jitter: None,
                }),
            );
            if i >= det.window() - 1 && i % 25 == 0 {
                last = det.evaluate();
            }
        }
        last
    }

    #[test]
    fn quantile_uses_linear_interpolation() {
        assert_eq!(quantile(&[1.0, 2.0, 3.0, 4.0], 0.5), Some(2.5));
        assert_eq!(quantile(&[4.0, 1.0, 3.0, 2.0], 0.0), Some(1.0));
        assert_eq!(quantile(&[4.0, 1.0, 3.0, 2.0], 1.0), Some(4.0));
        assert_eq!(quantile(&[], 0.5), None);
    }

    /// Feed one slot and return this tick's verdict, the way the live pipeline does.
    fn tick(det: &mut Detector, slot: u64, value: f32) -> Option<Eval> {
        det.push(
            slot,
            Some(Sample {
                turb: value,
                turb_aggr: value,
                jitter: None,
            }),
        );
        det.evaluate()
    }

    /// As [`tick`], but with the firmware's jitter report stated separately.
    fn feed(det: &mut Detector, slot: u64, turb: f32, jitter: Option<f32>) -> Option<Eval> {
        det.push(
            slot,
            Some(Sample {
                turb,
                turb_aggr: turb,
                jitter,
            }),
        );
        det.evaluate()
    }

    #[test]
    fn saved_empty_room_envelope_blocks_late_false_entry_and_releases_after_gaps() {
        let mut det = Detector::new(Config {
            target_pps: 4,
            window_ms: 3000,
            presence_only: true,
            presence_on_ticks: 12,
            presence_off_ticks: 12,
            ..Config::default()
        });
        assert!(det.restore_presence_distribution(0.30427608, Some(0.4732417)));
        for slot in 0..1440 {
            let level = 0.36 + 0.1 * (slot as f32 * 0.3).sin();
            tick(&mut det, slot, level);
            assert!(!det.presence.state);
        }
        for slot in 1440..1470 {
            tick(&mut det, slot, 0.65);
        }
        assert!(det.presence.state);
        for slot in 1470..1530 {
            if slot % 5 == 0 {
                det.push(slot, None);
                det.evaluate();
            } else {
                tick(&mut det, slot, if slot % 7 == 0 { 0.6 } else { 0.38 });
            }
        }
        assert!(!det.presence.state);
        assert_eq!(det.presence_base(), Some(0.30427608));
    }

    #[test]
    fn unchanged_ring_never_earns_more_presence_votes() {
        let mut det = Detector::new(Config::default());
        assert!(det.restore_presence_distribution(0.3, Some(0.4)));
        for slot in 0..100 {
            tick(&mut det, slot, 0.65);
        }
        assert!(!det.presence.state);
        for _ in 0..20 {
            assert!(!det.evaluate().unwrap().presence_fresh);
        }
        assert!(!det.presence.state);
        for slot in 100..105 {
            tick(&mut det, slot, 0.65);
        }
        assert!(det.presence.state);
    }

    #[test]
    fn release_votes_survive_an_outlier_but_expire_across_a_long_gap() {
        let mut det = Detector::new(Config::default());
        det.presence.state = true;
        for score in [0.0, 0.0, 0.8, 0.0, 0.0, 0.0] {
            det.presence.tick += 1;
            det.vote_presence(score, 1.0, 1.0, 1.0);
        }
        assert!(!det.presence.state);

        det.presence.state = true;
        for _ in 0..4 {
            det.presence.tick += 1;
            det.vote_presence(0.0, 1.0, 1.0, 1.0);
        }
        det.presence.tick += 12;
        det.vote_presence(0.0, 1.0, 1.0, 1.0);
        assert!(det.presence.state);
    }

    #[test]
    fn direction_uses_three_covered_blocks_and_supports_polarity() {
        let trend = |levels: [f32; 3], polarity| {
            let mut det = Detector::new(Config {
                target_pps: 12,
                presence_only: true,
                direction_polarity: polarity,
                ..Config::default()
            });
            assert!(det.restore_presence_distribution(0.3, Some(0.47)));
            for slot in 0..12 {
                tick(&mut det, slot, levels[slot as usize / 4]);
            }
            det.presence.direction
        };
        assert_eq!(trend([0.32, 0.50, 0.72], DirectionPolarity::RisingNear), Some(Direction::Approaching));
        assert_eq!(trend([0.72, 0.50, 0.32], DirectionPolarity::RisingNear), Some(Direction::Receding));
        assert_eq!(trend([0.32, 0.50, 0.72], DirectionPolarity::FallingNear), Some(Direction::Receding));
        assert_eq!(trend([0.32, 0.32, 0.72], DirectionPolarity::RisingNear), None);
        assert_eq!(trend([0.32, 0.50, 0.72], DirectionPolarity::Off), None);
    }

    #[test]
    fn presence_baseline_ignores_its_quietest_single_tick() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        // A quiet room whose level is steady, disturbed once: four slots an order of
        // magnitude calmer than the room (an AGC step, a door closing). The Hampel
        // filter protects the motion features from it, but the presence energy is read
        // from the raw ring, so this is the stretch a floor-anchored baseline used to
        // be able to seize on.
        //
        // Two things now stop that, and the test states both. The baseline is frozen at
        // the low quantile of the calibration ticks rather than at their minimum, and
        // the stored level is the mean of the whole window, which dilutes four slots in
        // a hundred under the resolution the verdict even has: the deviation between
        // this room's typical level and its very floor is below `PRESENCE_ENTER`, so
        // anchoring on the floor could not claim presence either. Widening the notch to
        // a quarter of the window would restore the old arithmetic, but then the room
        // really did spend a quarter second being calmer — that is a level change, not a
        // measurement artefact, and it belongs to the EMA's learning contract instead.
        let mut rng = Lcg(0x51E7);
        let mut slot = 0u64;
        let mut last = None;
        for i in 0..400u64 {
            slot += 1;
            let notch = (118..=121).contains(&slot);
            let jitter = 0.30 + 0.004 * (i as f32 * 1.7).sin() + 0.002 * rng.unit();
            last = tick(&mut det, slot, if notch { 0.05 } else { jitter });
        }
        let eval = last.expect("the window stays filled");
        assert!(
            eval.presence_calibrated,
            "24 ticks of 250 ms must be enough to form a presence verdict"
        );
        assert!(
            !eval.presence,
            "a steady room must not claim presence, score={:.3}",
            eval.drift
        );

        let calib: Vec<f32> = det.presence.calib.clone();
        let floor = calib.iter().copied().fold(f32::INFINITY, f32::min);
        let typical = quantile(&calib, 0.5).expect("a median exists once calibrated");
        let q25 = quantile(&calib, PRESENCE_BASE_QUANTILE).expect("24 samples exist");
        assert!(
            floor < q25,
            "the set has to contain something quieter than its low quantile, or the \
             q25 rule is untested: floor {floor:.4} q25 {q25:.4}"
        );
        assert!(
            det.presence.base > q25 * 0.95 && det.presence.base < q25 * 1.05,
            "the baseline must stay at the low quantile of the calibration ticks \
             ({q25:.4}), not drift to the floor: base={:.4}",
            det.presence.base
        );
        let floor_span = (typical - floor) / floor.max(1e-3);
        assert!(
            floor_span < PRESENCE_ENTER,
            "a four-slot blip in a hundred slots must not span the enter bar once the \
             level is read over the window: {floor_span:.3}"
        );
    }

    #[test]
    fn a_settling_room_releases_presence_instead_of_holding_it() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut slot = 0u64;
        for _ in 0..200 {
            slot += 1;
            tick(&mut det, slot, 0.30);
        }
        assert!(
            !det.presence.state,
            "the calibrated empty room must not claim presence"
        );

        // The room calms down: clutter falls well below the learned level. The
        // step itself is a change, so the reference's `activity` term reacts to it
        // for a few ticks — that part is deliberate and kept. What must not happen
        // is presence *staying* asserted: the reference compared |deviation|
        // because its energy is a raw amplitude that rises on arrival and falls on
        // departure, and here that read a permanently calmer room as somebody
        // being present, forever.
        for _ in 0..400 {
            slot += 1;
            tick(&mut det, slot, 0.18);
        }
        assert!(
            !det.presence.state,
            "a room that stayed calmer than its baseline must release presence, \
             base={:.4} score={:.4}",
            det.presence.base, det.presence.score
        );
    }

    #[test]
    fn a_widened_presence_band_holds_a_room_that_only_swinged_with_the_arrivals() {
        // What the bench link looked like once the grid had fallen to 1 pps: the window's level
        // rode alternately ~10% over and ~1% over the frozen baseline as the burst pattern
        // filled and emptied it. The room did not change; the arrival pattern did. Against the
        // shipped band — enter +5.5%, release +2.5%, 2 ticks in and 5 out — that is a verdict
        // flipping on the network. Against a band spanning the swing it is one verdict, held.
        //
        fn flaps(cfg: Config, swing: &[f32]) -> usize {
            let mut det = Detector::new(cfg);
            let mut slot = 0u64;
            for _ in 0..200 {
                slot += 1;
                tick(&mut det, slot, 0.30);
            }
            assert!(!det.presence.state, "the room is at rest before the swing");
            let mut changes = 0;
            let mut last = det.presence.state;
            for level in swing {
                slot += 1;
                tick(&mut det, slot, *level);
                if det.presence.state != last {
                    changes += 1;
                    last = det.presence.state;
                }
            }
            changes
        }

        // Keep each step long enough to move the whole-window mean.
        let mut swing = Vec::new();
        for _ in 0..3 {
            swing.extend(std::iter::repeat(0.330).take(90)); // +10% over the resting level
            swing.extend(std::iter::repeat(0.303).take(120)); // +1%
        }

        let shipped = flaps(Config::default(), &swing);
        assert!(
            shipped >= 4,
            "a 3%-wide band must flip on a swing three times as wide, got {shipped}"
        );

        let wide = flaps(
            Config {
                presence_enter: 0.14,
                presence_exit: 0.06,
                ..Config::default()
            },
            &swing,
        );
        assert_eq!(
            wide, 0,
            "a band that spans the swing holds the verdict the room actually holds"
        );

        // And the shipped pair still is the shipped pair: nothing here moved a default.
        assert_eq!(Config::default().presence_enter, PRESENCE_ENTER);
        assert_eq!(Config::default().presence_exit, PRESENCE_EXIT);
        assert_eq!(Config::default().presence_on_ticks, PRESENCE_ENTER_TICKS);
        assert_eq!(Config::default().presence_off_ticks, PRESENCE_RELEASE_TICKS);
    }

    #[test]
    fn presence_reports_its_calibration_countdown() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut progress = Vec::new();
        for slot in 1..=140u64 {
            if let Some(eval) = tick(&mut det, slot, 0.30) {
                progress.push((eval.presence_calibration, eval.presence_base_source));
            }
        }
        let first = progress.first().expect("the window fills during this run");
        assert_eq!(first.0 .0, 1, "the countdown starts at one collected tick");
        assert_eq!(
            first.1,
            Some(BaseSource::Provisional),
            "the first tick answers on the shipped default, so the countdown has to run under a \
             verdict rather than instead of one"
        );
        assert_eq!(
            progress[PRESENCE_CALIBRATION_TICKS - 1].0 .0,
            PRESENCE_CALIBRATION_TICKS
        );
        assert_eq!(
            progress[PRESENCE_CALIBRATION_TICKS - 1].1,
            Some(BaseSource::Measured),
            "the default must be retired the tick the room's own level freezes"
        );
        assert!(
            progress[..PRESENCE_CALIBRATION_TICKS - 1]
                .iter()
                .all(|(_, src)| *src == Some(BaseSource::Provisional)),
            "every tick before the freeze is a placeholder verdict and must be marked as one"
        );
        assert!(
            progress[PRESENCE_CALIBRATION_TICKS..]
                .iter()
                .all(|(_, src)| *src == Some(BaseSource::Measured)),
            "and none after it may still claim to be one"
        );
    }

    #[test]
    fn a_held_level_step_raises_presence_and_survives_the_window_refilling() {
        let mut det = Detector::new(Config::default());
        let mut slot = 0u64;
        for _ in 0..300 {
            slot += 1;
            tick(&mut det, slot, 0.30);
        }
        assert!(!det.presence.state, "a quiet room must not claim presence");

        // Someone walks in and sits down: the response level steps up, then holds
        // perfectly still — invisible to both motion features by construction.
        // The whole-window mean rises as fresh occupied samples replace quiet samples.
        for i in 0..60 {
            slot += 1;
            let eval = tick(&mut det, slot, 0.45).expect("the window stays filled");
            assert!(
                eval.drift > if i < 45 { 0.0 } else { 0.2 },
                "the step must show up as drift {:+.3}",
                eval.drift
            );
        }
        assert!(det.presence.state, "a held step must raise presence");

        // The window now holds nothing but the occupied level and the room is still.
        // The baseline must refuse to adopt it, so presence persists instead of
        // decaying after one window the way a within-window comparison would.
        for _ in 0..400 {
            slot += 1;
            tick(&mut det, slot, 0.45);
        }
        assert!(
            det.presence.state,
            "presence must survive the window filling with the occupied level"
        );
    }

    #[test]
    fn presence_independent_of_the_motion_verdict_is_the_shipped_behaviour() {
        // Same feed, two detectors: the only difference is whether the reference's
        // `+ 0.5 × activity` term is folded in. The energy level never moves, so a presence
        // verdict from the independent detector would have to be invented.
        let mut det = Detector::new(Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        });
        det.fusion = Fusion::Jitter;
        let mut det_fused = Detector::new(Config {
            target_pps: 100,
            window_ms: 1000,
            presence_follows_motion: true,
            ..Config::default()
        });
        det_fused.fusion = Fusion::Jitter;

        // Rest first so both freeze a baseline at this level, then the motion bar starts
        // firing on its own while the room's level does not change by one unit. The hot phase
        // runs long because the scored statistic is a window median: a handful of hot ticks
        // cannot move a window full of resting ones.
        for phase in [0.068_f32, 0.65_f32] {
            for i in 0..300 {
                let slot = if phase < 0.2 { i + 1 } else { 301 + i };
                feed(&mut det, slot, 0.30, Some(phase));
                feed(&mut det_fused, slot, 0.30, Some(phase));
            }
        }
        assert!(
            det.motion,
            "the fixture is worthless unless the hot jitter asserts motion while the room's \
             level never moves"
        );

        assert!(
            !det.presence.state,
            "presence rose on the motion verdict alone, which is the coupling this separates: \
             base={:.4} score={:.4}",
            det.presence.base, det.presence.score
        );
        assert!(
            det_fused.presence.state,
            "and the reference's coupling does raise presence on that same feed — the \
             --presence-fused escape hatch must stay the reference's machine"
        );
        assert!(
            det.presence.score <= PRESENCE_EXIT,
            "the room's own level has to read at rest for this to mean anything: score={:.4}",
            det.presence.score
        );
    }

    #[test]
    fn a_calibrate_streak_still_waits_for_the_motion_witness_it_no_longer_scores() {
        // Presence no longer reads the motion verdict, so nothing in the *score* explains why
        // a streak gathered while that verdict fired has to be thrown away. This is the
        // reason, pinned: the verdict is the witness that nobody crossed the room, and
        // without it `--calibrate` writes a level the room held under somebody's footsteps
        // into the room file as "this room doing nothing" — where it answers every later run.
        let run = |follows_motion: bool| {
            let mut det = Detector::new(Config {
                target_pps: 100,
                window_ms: 1000,
                presence_wait_still: true,
                presence_follows_motion: follows_motion,
                ..Config::default()
            });
            det.fusion = Fusion::Jitter;
            for i in 0..300u64 {
                feed(&mut det, i, 0.30, Some(0.65));
            }
            (det.presence_base(), det.motion)
        };

        for follows_motion in [false, true] {
            let (base, moving) = run(follows_motion);
            assert!(
                moving,
                "the fixture must keep the motion verdict firing (follows_motion={follows_motion})"
            );
            assert_eq!(
                base, None,
                "the streak has to be voided while the motion verdict fires, whatever presence \
                 is scored from (follows_motion={follows_motion})"
            );
        }
    }

    #[test]
    fn the_presence_debounce_does_not_follow_the_motion_knobs() {
        // 9 in / 9 out for the motion verdict. Presence has its own counts, so a step in the
        // room's level asserts it after PRESENCE_ENTER_TICKS above-bar evaluations rather
        // than nine — retuning the motion debounce used to retune this verdict with it.
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            on_hits: 9,
            off_hits: 9,
            ..Config::default()
        };
        let mut det = Detector::new(cfg.clone());
        let on_hits = cfg.on_hits;
        let mut slot = 0u64;
        for _ in 0..300 {
            slot += 1;
            tick(&mut det, slot, 0.30);
        }
        assert!(!det.presence.state, "a quiet room must not claim presence");

        let mut above = 0;
        let mut asserted_at = None;
        for i in 0..120 {
            slot += 1;
            let eval = tick(&mut det, slot, 0.45).expect("the window stays filled");
            if eval.drift >= PRESENCE_ENTER {
                above += 1;
            }
            if det.presence.state && asserted_at.is_none() {
                asserted_at = Some((i, above));
            }
        }
        let (at, above) = asserted_at.expect("a held step must raise presence even at on_hits=9");
        assert!(
            above <= PRESENCE_ENTER_TICKS as usize + 2 && (above as u32) < on_hits,
            "presence waited {above} above-bar evaluations with the motion knob at {on_hits} — \
             it is reading that knob again (first asserted after {at} stepped ticks)"
        );
    }

    /// The calibration buffer's q95 is handed to the accept site uncapped, because that is
    /// where it meets [`CALIBRATION_MOTION_LOGIT`]: clamping it to that same constant here
    /// made the comparison `x > 5.0` structurally unable to fire for an `x.min(5.0)`, and
    /// that is how the bench board adopted 0.9866 as this room's floor — the highest bar
    /// the calibration is allowed to print, reached because its starved, twelve-second
    /// windows pinned the q95 on the cap rather than measuring anything about the room.
    #[test]
    fn the_calibration_q95_is_handed_over_uncapped() {
        let hot: Vec<f32> = (0..40)
            .map(|i| CALIBRATION_MOTION_LOGIT + 1.0 + 0.01 * i as f32)
            .collect();
        let Calib::Ready(q95) = startup_quantile(&hot, true) else {
            panic!("a tight, self-consistent buffer must be decided, not deferred");
        };
        assert!(
            q95 > CALIBRATION_MOTION_LOGIT,
            "the ceiling test needs the real number, got {q95}"
        );
    }

    /// A calibration window that never filled its grid is refused under its own name.
    ///
    /// The bench board's grid could not fill its window — 83% of its evaluations came out
    /// 低置信 — and the calibration accepted those samples, producing the ceiling bar
    /// above. Such a buffer reports the frames that happened to arrive rather than the
    /// room's rest level, so 标定 must wait for windows it can actually read: sparse is
    /// not quiet, and the shipped bar is a known operating point while a 0.987 bar is not.
    #[test]
    fn a_calibration_window_that_never_filled_is_refused() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        for slot in 1..=400u64 {
            // Three quarters of the slots valid: above the scoring floor, below the
            // confidence one, so every evaluation this run scores is a thin one.
            let value = if slot % 4 == 0 {
                None
            } else {
                Some(0.30 + 0.02 * (slot as f32 * 1.7).sin())
            };
            det.push(
                slot,
                value.map(|v| Sample {
                    turb: v,
                    turb_aggr: v,
                    jitter: None,
                }),
            );
            det.evaluate();
        }
        let (pending, attempts, _) = det.calibration_pending();
        let (reason, thin_share) = det.calibration_rejection();
        assert!(pending, "a refused buffer leaves the room unmeasured");
        assert!(
            attempts > 0,
            "the refusal has to be counted, got {attempts}"
        );
        assert_eq!(reason, "thin", "refused for the window, not for motion");
        assert!(
            thin_share > 0.5,
            "and the report has to say how thin, got {:.0}%",
            thin_share * 100.0
        );
        assert!(
            det.threshold() < 0.75,
            "the shipped bar stays in force, got {:.3}",
            det.threshold()
        );
    }

    #[test]
    fn a_scorable_but_sparse_window_is_flagged_low_confidence() {
        // 75% of the slots valid clears MIN_OCCUPANCY, so the tick still scores —
        // upstream's contract — but its features describe three quarters of a window
        // rather than the window the threshold was calibrated on. Such a tick may be
        // displayed, it may not decide the agreement rate.
        let values: Vec<Option<f32>> = (0..140)
            .map(|i| {
                if i % 4 == 0 {
                    None
                } else {
                    Some(0.30 + 0.02 * (i as f32 * 1.7).sin())
                }
            })
            .collect();
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut last = None;
        for (i, value) in values.iter().enumerate() {
            det.push(
                i as u64 + 1,
                value.map(|v| Sample {
                    turb: v,
                    turb_aggr: v,
                    jitter: None,
                }),
            );
            last = det.evaluate();
        }
        let eval = last.expect("75% occupancy still scores");
        assert!(
            eval.occupancy >= MIN_OCCUPANCY && eval.occupancy < CONFIDENT_OCCUPANCY,
            "the fixture must land between the two floors, got {:.2}",
            eval.occupancy
        );
        assert!(eval.low_confidence(), "and must be flagged as such");
        // The helper decides the flag, so pin both of its reasons.
        assert!(is_low_confidence(0.95, true), "floor threshold counts too");
        assert!(
            !is_low_confidence(0.95, false),
            "a full clean window does not"
        );
    }

    #[test]
    fn reported_jitter_owns_the_verdict_instead_of_the_ratio_pair() {
        // A window that is numerically *identical* in both ratio features, with only
        // the firmware's jitter measurement moving. Under the ratio fusion the second
        // half could not be distinguished from the first at all, which is the failure
        // the labelled capture showed (iqr ranks motion *below* quiet there).
        let mut quiet = Detector::new(Config::default());
        let mut moving = Detector::new(Config::default());
        let mut last_quiet = None;
        let mut last_moving = None;
        for slot in 0..200u64 {
            if let Some(eval) = feed(&mut quiet, slot, 0.5, Some(0.008)) {
                last_quiet = Some(eval);
            }
            if let Some(eval) = feed(&mut moving, slot, 0.5, Some(0.65)) {
                last_moving = Some(eval);
            }
        }
        let quiet = last_quiet.expect("a full window of samples must score");
        let moving = last_moving.expect("a full window of samples must score");
        assert_eq!(quiet.fusion, Fusion::Jitter, "jitter must be adopted");
        assert_eq!(moving.fusion, Fusion::Jitter);
        assert!(
            !quiet.motion && quiet.prob < quiet.threshold,
            "an idle room must sit under the bar: P={:.3} thr={:.3}",
            quiet.prob,
            quiet.threshold
        );
        assert!(
            moving.motion,
            "the same window with a walking-room jitter must assert motion: P={:.3} thr={:.3}",
            moving.prob, moving.threshold
        );
        // The operating point must come from the jitter anchor, not the ratio one:
        // a silent room like the fitting capture's keeps the bar at its fixed point.
        assert!(
            (quiet.threshold - JITTER_DEFAULT_THRESHOLD).abs() < 0.02,
            "threshold {:.4} should sit on the jitter anchor {:.4}",
            quiet.threshold,
            JITTER_DEFAULT_THRESHOLD
        );
    }

    #[test]
    fn a_thin_window_holds_the_presence_answer_instead_of_changing_it() {
        // The live failure. On the bench board's 21%-loss link at a 20 pps grid the window
        // filled 15 of 20 slots as often as not, and the level read from those frames swung far
        // outside the presence band: 有人/无人 changed every few seconds in a room that sat
        // still. Such a tick *does* score — it clears MIN_OCCUPANCY — and is marked 低置信,
        // which until now only ever decorated the line instead of grounding the verdict.
        let cfg = Config {
            target_pps: 20,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut slot = 0u64;
        // A resting room, arriving every slot: a full window, and the baseline freezes here.
        for _ in 0..60 {
            slot += 1;
            let _ = feed(&mut det, slot, 0.02, None);
        }
        assert!(
            det.ring_full() && det.slot_occupancy() >= CONFIDENT_OCCUPANCY,
            "a room that filled its grid must read as confident, got {:.2}",
            det.slot_occupancy()
        );
        assert!(
            !det.presence.state,
            "a resting room must not claim presence"
        );
        let resting_base = det.presence.base;
        assert!(det.restore_presence_distribution(resting_base, Some(0.11)));

        // First the link degrades — same resting level, a quarter of the slots missing. The
        // window settles at 15 of 20: it still scores, and is no longer to be believed. The
        // settle comes first because occupancy is a property of the whole ring: pushing the
        // holes and the level jump in the same breath asks the ring to be full and thin at
        // once, and the two ticks it takes to drain are legitimately confident.
        let mut scored = 0;
        let step = |det: &mut Detector, slot: u64, energy: f32| {
            det.push(
                slot,
                (slot % 4 != 3).then_some(Sample {
                    turb: energy,
                    turb_aggr: energy,
                    jitter: None,
                }),
            );
            det.evaluate().is_some()
        };
        for _ in 0..20 {
            slot += 1;
            if step(&mut det, slot, 0.02) {
                scored += 1;
            }
        }
        assert!(
            (MIN_OCCUPANCY..CONFIDENT_OCCUPANCY).contains(&det.slot_occupancy()),
            "the fixture must score without being confident, got {:.2}",
            det.slot_occupancy()
        );

        // Brief bursts fit inside the measured empty-room envelope.
        for _ in 0..6 {
            for _ in 0..5 {
                slot += 1;
                scored += step(&mut det, slot, 0.14) as usize;
            }
            for _ in 0..5 {
                slot += 1;
                scored += step(&mut det, slot, 0.02) as usize;
            }
        }
        assert!(scored > 0);
        assert!(
            !det.presence.state,
            "a hovering window must not buy 有人: score={:.3}",
            det.presence.score
        );
        assert!(
            (det.presence.base - resting_base).abs() < 1e-6,
            "nor may it drag the resting level toward the frames that happened to arrive"
        );

        // A step that *holds* on the same thin window is a different piece of evidence, and
        // presence still has to be able to say 有人: discounting is not silencing. It costs
        // eight times the ticks a full window charges, and then it arrives.
        let needed = (det.cfg.presence_on_ticks as f32 / THIN_TICK_WEIGHT).ceil() as usize + 8;
        for _ in 0..needed {
            slot += 1;
            let _ = step(&mut det, slot, 0.20);
        }
        assert!(
            det.presence.state,
            "a held step on a thin window must still be believed, score={:.3}",
            det.presence.score
        );

        // And it comes back down at full speed: the discount prices accusing the room, not
        // taking the accusation back.
        for _ in 0..needed {
            slot += 1;
            let _ = step(&mut det, slot, 0.02);
        }
        assert!(
            !det.presence.state,
            "releasing must not pay the entry discount, score={:.3}",
            det.presence.score
        );
    }

    #[test]
    fn the_presence_keeps_answering_when_the_link_never_fills_a_window() {
        // The discount must not become a mute button. A link too lossy to ever fill a window has
        // no confident ticks to wait for, so a verdict that only trusted whole windows would
        // sit at whatever it guessed in the first second and call the room empty with a
        // person in it. Trading a jittery answer for a frozen one is not a fix: the thin
        // ticks keep voting, and enough of them in one direction still move the answer.
        let cfg = Config {
            target_pps: 20,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut scored = 0;
        for slot in 1..=120u64 {
            // A quarter of the slots missing forever: the window scores, and never once is
            // it full enough to be believed.
            let energy = if slot < 60 { 0.02 } else { 0.30 };
            det.push(
                slot,
                (slot % 4 != 3).then_some(Sample {
                    turb: energy,
                    turb_aggr: energy,
                    jitter: None,
                }),
            );
            if det.evaluate().is_some() {
                scored += 1;
            }
        }
        assert!(
            det.ring_full() && det.slot_occupancy() < CONFIDENT_OCCUPANCY,
            "the fixture must run a whole window and never fill it: {:.2}",
            det.slot_occupancy()
        );
        assert!(scored > 0, "and the run must still produce evaluations");
        assert!(
            det.presence.state,
            "a link that never fills its window must still be answered, score={:.3}",
            det.presence.score
        );
    }

    #[test]
    fn a_room_that_never_stays_still_keeps_the_shipped_bar_and_keeps_looking() {
        // The live failure, reproduced. Motion kept arriving through the whole
        // calibration budget, so no placement of the contiguous window the upstream trim
        // removes could clear it: the q95 of the evidence sat at a walking level and the
        // bar moved 0.0603 → 0.7054, which asks for a window median of 0.28 while a
        // walking window's median is 0.64 and its p5 is 0.19 — the more it calibrates,
        // the more motion it misses. Per-tick alternation would not reproduce this: the
        // scored statistic is a window median, which averages a single tick away.
        //
        // The contract is now *deferred* rather than refused: contaminated evidence is
        // discarded, the shipped bar stays in force, and the next quiet stretch gets
        // measured. Booting the tool therefore no longer requires the room to hold still —
        // it only requires it to hold still sometime.
        let cfg = Config {
            target_pps: 20,
            window_ms: 500,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        for slot in 0..240u64 {
            // A few seconds of movement every few seconds, for a minute.
            let walking = slot % 15 < 5;
            let _ = feed(
                &mut det,
                slot,
                0.5,
                Some(if walking { 0.65 } else { 0.008 }),
            );
        }
        let (pending, attempts, share) = det.calibration_pending();
        assert!(
            pending,
            "a window that never goes still cannot describe a room at rest"
        );
        assert!(
            attempts > 0,
            "the tool must have thrown contaminated evidence away, got {attempts} attempts"
        );
        assert!(
            share > 0.02,
            "the report should carry a share an operator can check, got {share:.3}"
        );
        assert!(
            !det.is_calibrated(),
            "contaminated evidence must not produce an operating point"
        );
        assert_eq!(
            det.threshold(),
            JITTER_DEFAULT_THRESHOLD,
            "the shipped bar has to survive while calibration stays deferred"
        );
        assert_eq!(det.threshold_source_label(), "shipped");
        assert!(
            !det.scores_frame_counts(),
            "jitter was reported all along, so the frame-count weight warning must not fire"
        );
    }

    #[test]
    fn one_walk_past_widens_the_calibration_window_and_still_gets_a_bar() {
        // The guard must not swallow what a room can recover from: one person crossing
        // the room is evidence the window can outlast. Widening the calibration is the
        // cheap fix; refusing would leave every room that was ever entered running on
        // shipped constants, and accepting would have printed the 0.7553 bar this test
        // measured before the two-population rule existed.
        let cfg = Config {
            target_pps: 20,
            window_ms: 500,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        for slot in 0..200u64 {
            // One crossing, well clear of the fusion switch, so the burst rule is what
            // is being exercised rather than the buffer reset that switch performs.
            let walking = (40..58).contains(&slot);
            let _ = feed(
                &mut det,
                slot,
                0.5,
                Some(if walking { 0.65 } else { 0.008 }),
            );
        }
        let (pending, _attempts, share) = det.calibration_pending();
        assert!(
            !pending,
            "a single crossing must not defer this room's own bar forever, share {share:.3}"
        );
        assert!(
            det.is_calibrated(),
            "the room must still get its own operating point, bursts rejected {}",
            det.calib_bursts()
        );
        assert!(
            det.threshold() <= JITTER_DEFAULT_THRESHOLD,
            "an idle room's own bar must not end up above the shipped one: {:.4}",
            det.threshold()
        );
    }

    #[test]
    fn a_late_feature_snapshot_adopts_and_reopens_the_bar() {
        // The feature snapshot is a second, independent link and can come up seconds
        // after the CSI push — i.e. after room-condition calibration has already fixed a
        // threshold on the ratio logit. Freezing the fusion there would strand the source
        // on a pair that ranks motion *below* quiet (AUC 0.386 on the labelled capture)
        // for the rest of the run, so the switch voids that threshold and lets
        // calibration rebuild it on the logit actually being scored.
        let cfg = Config {
            target_pps: 20,
            window_ms: 500,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut before = None;
        let mut last = None;
        for slot in 0..220u64 {
            // The CSI stream runs from the first slot; the sensing task only starts
            // reporting jitter 90 slots (4.5 s) later.
            let jitter = if slot < 90 { None } else { Some(0.65) };
            if let Some(eval) = feed(&mut det, slot, 0.5, jitter) {
                if slot == 80 {
                    before = Some(eval.clone());
                }
                last = Some(eval);
            }
        }
        let before = before.expect("the ratio fusion must score and calibrate first");
        assert_eq!(before.fusion, Fusion::Ratios);
        assert_eq!(
            before.threshold_source, "startup",
            "the room must already have an operating point to void"
        );
        assert!(!before.motion, "a steady room stays idle: {before:?}");

        let eval = last.expect("a full window of samples must score");
        assert_eq!(
            eval.fusion,
            Fusion::Jitter,
            "a snapshot that arrives after calibration must still be adopted"
        );
        assert!(
            eval.motion,
            "a walking room's jitter must assert MOTION: P={:.3} thr={:.3}",
            eval.prob, eval.threshold
        );
        assert!(
            eval.prob > 0.9,
            "the jitter logit must separate this from an idle room: {:.3}",
            eval.prob
        );
    }
    /// A slot-grid retune rebuilds the detector, because every ratio feature is
    /// counted in slots. The jitter threshold is not: it is the fitted curve evaluated
    /// at a median of firmware reports inside a wall-clock window, so a run that has
    /// found its room must not fall back to the shipped constant because the device
    /// started reporting faster.
    #[test]
    fn a_grid_retune_keeps_the_bar_of_a_room_that_calibrated_on_jitter() {
        let quiet = Config {
            target_pps: 20,
            window_ms: 500,
            ..Config::default()
        };
        let mut det = Detector::new(quiet.clone());
        for slot in 0..220u64 {
            // A quiet room whose firmware starts reporting jitter after 90 slots: the
            // snapshot rate is what the fusion is adopted from, and the level is what
            // lets the calibration window be accepted rather than rejected as occupied.
            feed(&mut det, slot, 0.5, Some(0.002).filter(|_| slot >= 90));
        }
        assert!(
            det.calibrated_to_room(),
            "the fixture must hold this room's operating point: {}",
            det.threshold_source_label()
        );
        let bar = det.threshold();

        let mut retuned = Detector::new(Config {
            target_pps: 90,
            window_ms: 500,
            ..Config::default()
        });
        retuned.carry_calibration_from(&det);
        assert_eq!(retuned.threshold(), bar, "the bar must survive the retune");
        assert_eq!(retuned.threshold_source_label(), "startup");
        assert_eq!(retuned.fusion_label(), "jitter");

        // The ratio pair is a slot quantity: carrying its threshold across a grid change
        // is the mixing error the retune exists to remove, so it stays where it was.
        let mut ratios = Detector::new(quiet);
        for slot in 0..220u64 {
            feed(&mut ratios, slot, 0.5 + (slot % 7) as f32 * 0.2, None);
        }
        assert_eq!(ratios.fusion_label(), "ratios");
        let mut plain = Detector::new(Config {
            target_pps: 90,
            ..Config::default()
        });
        let shipped = plain.threshold();
        plain.carry_calibration_from(&ratios);
        assert_eq!(
            plain.threshold(),
            shipped,
            "a ratio bar must not cross grids"
        );
        assert!(!plain.calibrated_to_room());
    }

    #[test]
    fn a_firmware_that_never_fills_jitter_stays_on_the_ratio_fusion() {
        // 0.0 is what ADR-018 synthesises and what an untrained firmware reports. It
        // is the absence of a measurement, and reading it as "perfectly still" would
        // let a dead feature field silence the detector forever.
        let mut det = Detector::new(Config::default());
        let mut last = None;
        for slot in 0..200u64 {
            if let Some(eval) = feed(&mut det, slot, 0.5 + (slot % 7) as f32 * 0.2, Some(0.0)) {
                last = Some(eval);
            }
        }
        let eval = last.expect("a full window of samples must score");
        assert_eq!(eval.fusion, Fusion::Ratios);
        assert_eq!(det.fusion_label(), "ratios");
        assert_eq!(eval.jitter, Some(0.0), "the value is still reported");
    }

    #[test]
    fn the_evidence_bars_follow_the_report_rate_the_link_delivers() {
        // The two links this tool runs against differ twentyfold in feature rate: the device
        // that prompted the jitter fusion delivers 4.4 reports/s (median 4 in a 1 s window),
        // the simulator delivers one per frame. A fixed report count is therefore wrong on
        // one of them — the natural reading of "80% of a 10 Hz window", 8 reports, was
        // unreachable on the real device and marked every honest tick 低置信, which quietly
        // removed it from the agreement statistics. Both bars are fractions of the rate this
        // source is measured at, so one constant fits both.
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        // 100 pps grid, one report every 25 slots = 4 reports per window: the real link.
        let mut slow = Detector::new(cfg);
        for slot in 0..400u64 {
            let jitter = if slot % 25 == 0 { Some(0.05) } else { None };
            feed(&mut slow, slot, 0.5, jitter);
        }
        assert_eq!(
            slow.jitter_required_reports(),
            2,
            "a 4 Hz link is refused only when the feature link is near an outage"
        );
        assert_eq!(
            slow.jitter_confident_reports(),
            4,
            "what this link delivers normally cannot be thin evidence"
        );
        let eval = slow.evaluate().expect("a measured window must score");
        assert_eq!(
            eval.fusion,
            Fusion::Jitter,
            "4 reports/s is enough to adopt"
        );
        assert_eq!(
            eval.jitter_slots, 4,
            "the window holds one report per 25 slots"
        );
        assert!(
            !eval.low_confidence(),
            "4 reports of a 4 Hz link is a full window: {} of {} needed",
            eval.jitter_slots,
            eval.jitter_confident
        );

        // Every slot carrying a report — the simulator's link — has to be held to a
        // proportionally higher bar, or the flag stops meaning anything there.
        let mut fast = Detector::new(Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        });
        for slot in 0..400u64 {
            feed(&mut fast, slot, 0.5, Some(0.05));
        }
        assert_eq!(
            fast.jitter_required_reports(),
            MIN_JITTER_SAMPLES,
            "a fast link is held to the fitted count, not to a looser one"
        );
        assert_eq!(
            fast.jitter_confident_reports(),
            80,
            "eight of ten is the rule the constant was named for, now derived"
        );
        assert!(
            eval.jitter_slots < fast.jitter_confident_reports(),
            "the same window is thin on one link and full on the other"
        );
    }
    #[test]
    fn a_jitter_gap_holds_the_last_verdict_then_stops_scoring() {
        // The firmware publishes jitter from its own task and loses those packets
        // independently of the CSI push, so a window can carry no jitter while a person is
        // mid-stride. Scoring that window at the idle centre — what `map_or(0.0, ..)` did —
        // printed 空闲 over a walking room. The verdict now rides the last measured window
        // for JITTER_HOLD_EVALS evaluations and the tick is refused after that: "no evidence"
        // and "the room is at rest" never produce the same line.
        let cfg = Config {
            target_pps: 100,
            window_ms: 100,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut measured = None;
        let mut held: Vec<Eval> = Vec::new();
        let mut refused = 0;
        for slot in 0..200u64 {
            let jitter = if slot < 120 { Some(0.65) } else { None };
            match feed(&mut det, slot, 0.5, jitter) {
                Some(eval) if eval.evidence_held => held.push(eval),
                Some(eval) if jitter.is_some() => measured = Some(eval),
                Some(_) => {}
                None => refused += 1,
            }
        }
        let measured = measured.expect("a walking room that reports jitter must score");
        assert!(
            measured.motion,
            "the fixture has to assert motion before the gap: {:?}",
            measured.jitter
        );
        assert!(
            !held.is_empty(),
            "the evaluations right after the feature link went silent must ride the held value"
        );
        assert!(
            held.iter().all(|eval| eval.motion),
            "a held tick keeps the motion verdict instead of printing 空闲"
        );
        assert!(
            held.iter().all(|eval| eval.jitter.is_none()),
            "a held tick still reports that this window measured nothing"
        );
        assert!(refused > 0, "an endless feature gap must stop scoring");
        let (holds, gaps) = det.evidence_diagnostics();
        assert_eq!(holds, held.len() as u64, "every held tick is counted");
        assert!(gaps > 0, "and every refusal after the hold is counted");
    }

    #[test]
    fn the_jitter_fusion_scores_on_a_grid_the_frame_occupancy_rule_refuses() {
        // The 70% frame bar exists because lag autocorrelation needs an equidistant grid.
        // The jitter is a median of firmware reports inside a wall-clock window, so a
        // half-filled CSI grid is a lossy link — reported as 低置信 — and not a reason to
        // stop answering. On the device that prompted this the bar sat above the rate the
        // hardware delivers and oscillated around its own requirement, so a working detector
        // printed 不计分 for most of its ticks.
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut last = None;
        for slot in 0..(det.window() as u64 * 3) {
            let sample = if slot % 2 == 0 {
                Some(Sample {
                    turb: 0.5,
                    turb_aggr: 0.5,
                    jitter: Some(0.65),
                })
            } else {
                None
            };
            det.push(slot, sample);
            if let Some(eval) = det.evaluate() {
                last = Some(eval);
            }
        }
        let eval =
            last.expect("a half-filled grid carrying jitter must score once jitter owns the bar");
        assert_eq!(eval.fusion, Fusion::Jitter);
        assert!(
            eval.occupancy < MIN_OCCUPANCY,
            "the fixture must sit under the frame-occupancy bar: {:.2}",
            eval.occupancy
        );
        assert!(
            eval.low_confidence(),
            "a thin grid is still reported as thin evidence"
        );
        assert!(
            eval.motion,
            "the walking room must not be lost to a CSI link fault"
        );
    }

    /// The latching case the fitted release bar allowed, pinned so it cannot come back: a room
    /// that cannot get as quiet as the capture the weights were fitted on.
    #[test]
    fn a_room_that_rests_inside_the_band_still_releases() {
        let mut det = Detector::new(Config::default());
        det.fusion = Fusion::Jitter;
        // A resting window median landing between the fitted bars: above the empty-room floor
        // (probability 0.0476), under the bar that enters. A fan, a pet, a noisier link.
        let rest = 0.068_f32;
        let fitted_floor = sigmoid(JITTER_IDLE_Q95_LOGIT - JITTER_RELEASE_MARGIN_LOGITS);
        let mut idle = None;
        for i in 0..300 {
            idle = feed(&mut det, i, rest, Some(rest));
        }
        let idle = idle.unwrap();
        assert!(
            idle.prob > fitted_floor && idle.prob < idle.threshold,
            "fixture must rest inside the band: prob {} against floor {} and entry {}",
            idle.prob,
            fitted_floor,
            idle.threshold
        );
        assert!(
            !idle.motion,
            "a room that has rested for two minutes must not be reported as moving"
        );

        // A walk, then the room returns to the only level it has ever rested at. Under the
        // fitted bar every one of those resting ticks confirmed neither motion nor rest, the
        // release counter never advanced, and the verdict stayed 运动 for the rest of the run.
        // The stretches are window-long rather than crossing-long: the scored statistic is a
        // median over the window, so moving it takes a window's worth of ticks.
        let mut walked = None;
        for i in 300..460 {
            walked = feed(&mut det, i, 0.65, Some(0.65));
        }
        let moved = walked.unwrap();
        assert!(
            moved.motion,
            "walking at the usual level has to assert motion: prob {} threshold {} source {} \
             rest_level_bar {}",
            moved.prob, moved.threshold, moved.threshold_source, moved.release_bar
        );
        let mut back = None;
        for i in 460..660 {
            back = feed(&mut det, i, rest, Some(rest));
        }
        let back = back.unwrap();
        assert!(
            !back.motion,
            "the room came back to its own rest level for 50 s and the verdict never came off: \
             prob {} against release bar {}",
            back.prob, back.release_bar
        );
    }

    /// The anchor is a floor, never a ceiling: whatever the room's rest level turns out to be,
    /// the bar that releases cannot end up above the bar that enters.
    #[test]
    fn the_release_bar_never_rises_above_the_entry_bar() {
        let mut det = Detector::new(Config::default());
        det.fusion = Fusion::Jitter;
        // A room resting above its own entry bar — the worst the anchor can produce. Clamping
        // onto the entry bar is the upstream single bar: it can split an episode, which an
        // operator can see, rather than latch.
        det.rest_logit = Some(3.0);
        assert!(
            det.release_bar() <= det.threshold,
            "release bar {} escaped above entry bar {}",
            det.release_bar(),
            det.threshold
        );
        // And before the room has shown a rest stretch, the fitted floor still governs.
        det.rest_logit = None;
        assert_eq!(
            det.release_bar(),
            sigmoid(JITTER_IDLE_Q95_LOGIT - JITTER_RELEASE_MARGIN_LOGITS).min(det.threshold)
        );
    }

    #[test]
    fn a_pause_inside_a_walk_does_not_release_the_verdict() {
        // Entry and release shared one bar, so a pause that dipped the window median under
        // the entry bar ended the episode while the person was still in the room. Release now
        // waits for the room's rest level, JITTER_RELEASE_MARGIN_LOGITS below its anchor,
        // which a pause does not reach.
        let cfg = Config {
            target_pps: 100,
            window_ms: 200,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let paused = 0.068f32;
        let prob =
            sigmoid(JITTER_INTERCEPT + JITTER_WEIGHT * (paused - JITTER_CENTER) / JITTER_SCALE);
        assert!(
            prob < JITTER_DEFAULT_THRESHOLD && prob > sigmoid(JITTER_IDLE_Q95_LOGIT - 0.25),
            "fixture: the pause must land between the entry and the release bar, P={prob:.4}"
        );
        let mut during_pause = Vec::new();
        for slot in 0..120u64 {
            // Walking long enough to adopt the jitter fusion, then the pause.
            let jitter = if slot < 80 { Some(0.65) } else { Some(paused) };
            if let Some(eval) = feed(&mut det, slot, 0.5, jitter) {
                if slot >= 80 {
                    during_pause.push(eval.motion);
                }
            }
        }
        assert!(
            during_pause.len() > det.config().off_hits as usize,
            "the pause has to outlast the release counter, got {} ticks",
            during_pause.len()
        );
        assert!(
            during_pause.iter().all(|motion| *motion),
            "the verdict must ride the pause: {during_pause:?}"
        );
    }

    #[test]
    fn calibration_waits_for_a_quiet_stretch_instead_of_refusing_forever() {
        // Removing "keep the room still at boot" only works if the room can still be
        // measured later: contaminated evidence is discarded and the next quiet stretch
        // becomes the calibration sample. That is the deferred contract in one test.
        let cfg = Config {
            target_pps: 20,
            window_ms: 500,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        for slot in 0..200u64 {
            // Nothing here is long enough to be called the room at rest.
            let walking = slot % 15 < 8;
            let _ = feed(
                &mut det,
                slot,
                0.5,
                Some(if walking { 0.65 } else { 0.008 }),
            );
        }
        let (pending, attempts, _) = det.calibration_pending();
        assert!(pending && attempts > 0, "a busy room defers calibration");
        assert_eq!(
            det.threshold(),
            JITTER_DEFAULT_THRESHOLD,
            "deferral must not invent a bar"
        );
        for slot in 200..340u64 {
            let _ = feed(&mut det, slot, 0.5, Some(0.008));
        }
        let (pending, _, _) = det.calibration_pending();
        assert!(
            det.is_calibrated() && !pending,
            "the first quiet stretch has to complete what the busy room deferred"
        );
        assert!(
            det.threshold() <= JITTER_DEFAULT_THRESHOLD,
            "and this room's own bar may not sit above the shipped one: {:.4}",
            det.threshold()
        );
    }

    #[test]
    fn a_constant_series_scores_zero_correlation_instead_of_staying_silent() {
        // An empty room flattens the turbulence series. The upstream core returns a
        // correlation of zero for that, which yields a real IDLE verdict; refusing to
        // answer would leave the host mute exactly where the firmware is loudest.
        let slots = vec![Some(0.5f32); 40];
        assert_eq!(lag_autocorrelation(&slots, 1), Some(0.0));
    }

    #[test]
    fn motion_state_rises_on_four_ticks_and_falls_on_three() {
        // Empty, then moving, then empty again, evaluated every slot so the
        // hit-count state machine is observable. Startup calibration is left on, so
        // the assertion is about the invariant the state machine guarantees rather
        // than about where the threshold happens to land: the debounced state may
        // only rise after four consecutive above-threshold ticks, and may only fall
        // after three consecutive below-threshold ticks.
        let phase = std::f32::consts::PI * 2.0 / 12.0;
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            // Stated explicitly, because the shipped entry default is 2 (see
            // `DEFAULT_ON_HITS`): this test documents what the counters do, not what the tool
            // ships, and it would silently follow any future default change.
            on_hits: 4,
            off_hits: 3,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut raw: Vec<bool> = Vec::new();
        let mut state: Vec<bool> = Vec::new();
        let mut rng = Lcg(0xB0B);
        for slot in 0..520usize {
            // Boot into an empty room, which is what startup calibration assumes:
            // the first 10 s of evaluations become the room's own reference level.
            // The empty stretches are noise-like rather than smooth, because a
            // smooth turbulence series is exactly what the trained weights read as
            // motion — a smooth filler would test the feature model, not this rule.
            let moving = (150..280).contains(&slot);
            let value = if moving {
                0.45 + 0.12 * (slot as f32 * phase).sin()
            } else {
                0.30 + 0.02 * (rng.unit() - 0.5) * 2.0
            };
            det.push(
                slot as u64,
                Some(Sample {
                    turb: value,
                    turb_aggr: value,
                    jitter: None,
                }),
            );
            if slot >= det.window() {
                if let Some(eval) = det.evaluate() {
                    raw.push(eval.raw_motion);
                    state.push(eval.motion);
                }
            }
        }
        assert!(state.iter().any(|v| *v), "a moving room must assert motion");
        // Index `k` is slot `k + window`, and the window keeps reading the moving
        // stretch for a full window after it ends: indices 330..400 are slots
        // 430..500, deep inside the closing empty run.
        assert!(
            state[330..400].iter().all(|v| !*v),
            "an empty stretch must release motion"
        );
        for tick in 1..state.len() {
            if state[tick] && !state[tick - 1] {
                let lead = &raw[tick.saturating_sub(3)..=tick];
                assert!(
                    lead.iter().all(|v| *v),
                    "rose at {tick} without four raw verdicts"
                );
            }
            if !state[tick] && state[tick - 1] {
                let lead = &raw[tick.saturating_sub(2)..=tick];
                assert!(
                    lead.iter().all(|v| !*v),
                    "fell at {tick} without three idle verdicts"
                );
            }
        }
    }

    #[test]
    fn idle_room_and_moving_room_separate_by_large_margin() {
        let mut rng = Lcg(0x5EED);
        // Empty room: spatial CV wanders a little, frame to frame, with no structure.
        let idle: Vec<f32> = (0..400)
            .map(|_| 0.30 + 0.02 * (rng.unit() - 0.5) * 2.0)
            .collect();
        let idle = run_series(&idle).expect("idle series must score");

        let phase = std::f32::consts::PI * 2.0 / 12.0;
        let moving: Vec<f32> = (0..400)
            .map(|i| 0.45 + 0.12 * (i as f32 * phase).sin() + 0.004 * (rng.unit() - 0.5))
            .collect();
        let moving = run_series(&moving).expect("moving series must score");

        assert!(
            idle.prob < 0.10 && moving.prob > 0.90,
            "idle P={:.4} (logit {:.2}) vs moving P={:.4} (logit {:.2})",
            idle.prob,
            idle.logit,
            moving.prob,
            moving.logit
        );
        assert!(!idle.motion, "empty room must not raise motion");
        assert!(moving.motion, "stationary motion must raise motion");
        let (idle_autocorr, moving_autocorr) = (
            idle.autocorr
                .expect("a ratio-fusion tick must report its autocorrelation"),
            moving
                .autocorr
                .expect("a ratio-fusion tick must report its autocorrelation"),
        );
        assert!(
            moving_autocorr > idle_autocorr + 0.4,
            "autocorrelation must separate them: idle {idle_autocorr:.3} moving {moving_autocorr:.3}"
        );
    }

    #[test]
    fn a_window_sized_gap_clears_history() {
        let mut det = Detector::new(Config::default());
        for slot in 0..(det.window() as u64) {
            det.push(
                slot,
                Some(Sample {
                    turb: 0.3,
                    turb_aggr: 0.3,
                    jitter: None,
                }),
            );
        }
        assert!(det.is_ready());
        let cleared = det.push(
            det.window() as u64 * 2,
            Some(Sample {
                turb: 0.3,
                turb_aggr: 0.3,
                jitter: None,
            }),
        );
        assert!(cleared, "a stall as long as the window must report a clear");
        assert!(!det.is_ready(), "history must be rebuilt from scratch");
    }

    #[test]
    fn readiness_needs_seventy_percent_valid_slots() {
        let mut det = Detector::new(Config::default());
        // Three quarters valid: enough to score.
        for slot in 0..(det.window() as u64 * 2) {
            let sample = if slot % 4 == 3 {
                None
            } else {
                Some(Sample {
                    turb: 0.3,
                    turb_aggr: 0.3,
                    jitter: None,
                })
            };
            det.push(slot, sample);
        }
        assert_eq!(det.valid_in_ring * 4, det.ring.len() * 3);
        assert!(det.is_ready(), "75% occupancy must be accepted");

        let mut sparse = Detector::new(Config::default());
        for slot in 0..(sparse.window() as u64 * 2) {
            let sample = if slot % 2 == 1 {
                None
            } else {
                Some(Sample {
                    turb: 0.3,
                    turb_aggr: 0.3,
                    jitter: None,
                })
            };
            sparse.push(slot, sample);
        }
        assert!(!sparse.is_ready(), "50% occupancy must refuse to score");
    }

    #[test]
    fn gaps_stay_gaps_instead_of_being_interpolated() {
        // Only even slots are valid and they ramp monotonically. An implementation
        // that interpolated the missing half would report a strong positive lag-1
        // autocorrelation off the invented values; a gap-aware one must refuse the
        // lag-1 reading entirely, because no adjacent pair is fully valid.
        let slots: Vec<Option<f32>> = (0..40)
            .map(|i| {
                if i % 2 == 0 {
                    Some(0.2 + i as f32 * 0.01)
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(
            lag_autocorrelation(&slots, 1),
            None,
            "a series with no valid adjacent pair must not produce a lag-1 value"
        );
        // The same ramp sampled two slots apart is real signal and must still be used.
        // A 20-point linear ramp has a true lag-one autocorrelation of about 0.895,
        // so the bound below is the expected value with margin, not a fitted one.
        let ac_lag2 = lag_autocorrelation(&slots, 2).expect("lag 2 pairs are fully valid");
        assert!(
            (0.89..=0.90).contains(&ac_lag2),
            "lag 2 must report the ramp's own autocorrelation (~0.895), got {ac_lag2:.4}"
        );
    }

    #[test]
    fn hampel_replaces_spikes_but_keeps_smooth_motion() {
        let clean: Vec<Option<f32>> = (0..30)
            .map(|i| Some(0.4 + 0.05 * (i as f32 * 0.3).sin()))
            .collect();
        let before = lag_autocorrelation(&clean, 1).unwrap();
        let mut spiked = clean.clone();
        spiked[12] = Some(9.0);
        let raw = lag_autocorrelation(&spiked, 1).unwrap();
        let filtered = lag_autocorrelation(&hampel(&spiked, 7, 5.0), 1).unwrap();
        assert!(raw < before, "a spike must damage the raw feature");
        assert!(
            (filtered - before).abs() < (raw - before).abs(),
            "hampel must recover it: clean {before:.3} raw {raw:.3} filtered {filtered:.3}"
        );
    }

    /// A baseline read back from the room file replaces the calibration window outright:
    /// the reason it is stored is that the first scored tick already answers 有人/无人,
    /// while a cold detector is still counting calibration ticks at that very moment.
    #[test]
    fn a_restored_baseline_answers_where_a_cold_detector_is_still_calibrating() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut cold = Detector::new(cfg.clone());
        let mut warm = Detector::new(cfg);
        assert!(
            warm.restore_presence_base(0.30),
            "a plausible level must be accepted"
        );
        assert_eq!(warm.presence_base(), Some(0.30));

        let mut rng = Lcg(0x2024);
        let mut cold_first = None;
        let mut warm_first = None;
        let mut warm_last = None;
        for slot in 1..=1_200u64 {
            // The room rests at 0.30, then somebody stays in it at slot 800: the level
            // steps up and holds, which is the case presence exists to catch.
            let level = if slot < 800 { 0.30 } else { 0.48 };
            let value = level + 0.004 * (slot as f32 * 1.7).sin() + 0.002 * rng.unit();
            if let Some(eval) = tick(&mut cold, slot, value) {
                if cold_first.is_none() {
                    cold_first = Some(eval);
                }
            }
            if let Some(eval) = tick(&mut warm, slot, value) {
                if warm_first.is_none() {
                    warm_first = Some(eval.clone());
                }
                warm_last = Some(eval);
            }
        }

        let cold_first = cold_first.expect("the cold detector does score eventually");
        assert_eq!(
            cold_first.presence_base_source,
            Some(BaseSource::Provisional),
            "a cold run answers on the shipped default; what the room file removes is the 未标定 \
             mark and the countdown under it, not the answer itself"
        );
        let warm_first = warm_first.expect("the warm detector scores on the same schedule");
        assert!(
            warm_first.presence_calibrated,
            "a stored baseline must leave nothing to calibrate"
        );
        assert_eq!(
            warm_first.presence_base_source,
            Some(BaseSource::Restored),
            "a level read back from the file measured this room, just on an earlier run"
        );
        assert_eq!(warm_first.presence_calibration.0, 24);
        assert!(
            !warm_first.presence,
            "a room at its stored level is an empty room"
        );
        let warm_last = warm_last.expect("the warm detector keeps scoring");
        assert!(
            warm_last.presence,
            "a level held 60% above the stored baseline must read 有人, score={:.3}",
            warm_last.drift
        );
    }

    /// What the room file exists for: surviving a restart in a room that is *not* empty. A
    /// stored level used to be re-learned anyway — the collection set was gated on its own
    /// length alone, so every run froze its first `PRESENCE_CALIBRATION_TICKS` over the stored
    /// number, and printed `无人` for those ticks with no 校准中 to show for it (a restored
    /// baseline reports its calibration complete). The test the bug shipped with could not see
    /// it: that room rests at the value it restores, so overwriting the level changed nothing.
    #[test]
    fn a_stored_baseline_survives_a_run_started_in_an_occupied_room() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        assert!(det.restore_presence_base(0.01));
        let mut rng = Lcg(0x5EED);
        for slot in 1..=400u64 {
            // Thirty times the stored level and holding: somebody is in the room, and was when
            // the process restarted. A re-learn would freeze this as "the room doing nothing".
            let value = 0.30 + 0.004 * (slot as f32 * 1.7).sin() + 0.002 * rng.unit();
            tick(&mut det, slot, value);
        }
        // The two ticks presence needs to assert do learn (the room reads 无人 until they
        // pass), which lifts the level by ~2% of the gap and then stops. Anything past that is
        // the collection set running again — a re-learn would land here at 0.30, the room's own
        // level, and every later run would call this room empty.
        let base = det
            .presence_base()
            .expect("the stored level is still there");
        assert!(
            base < 0.02,
            "a level adopted from the room file must outlive a run measured in an occupied room, \
             got {base:.6} after the two warm-up ticks that must be the only ones learning"
        );
        assert!(
            det.presence.state,
            "thirty times the stored level must read 有人, not a room still collecting: score={:.3}",
            det.presence.score
        );
    }

    /// The shipped default exists so a room nobody has measured still answers, and so that the
    /// answer admits what it rests on. Two things the constant must never do: read an unknown
    /// room as empty, and reach the room file.
    #[test]
    fn an_unmeasured_room_answers_on_the_default_and_retires_it_once_measured() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut rng = Lcg(0xD0DE);
        let mut early: Vec<Eval> = Vec::new();
        let mut settled = None;
        let mut placeholder_storable: Option<Option<f32>> = None;
        for slot in 1..=400u64 {
            let value = 0.30 + 0.004 * (slot as f32 * 1.7).sin() + 0.002 * rng.unit();
            if let Some(eval) = tick(&mut det, slot, value) {
                if early.len() == 3 && placeholder_storable.is_none() {
                    // Asked mid-placeholder: nothing here is worth writing to the room file.
                    placeholder_storable = Some(det.storable_presence_base());
                }
                if early.len() < 3 {
                    early.push(eval.clone());
                }
                settled = Some(eval);
            }
        }
        let first = &early[0];
        assert_eq!(first.presence_base_source, Some(BaseSource::Provisional));
        assert!(
            (PRESENCE_DEFAULT_BASE..PRESENCE_DEFAULT_BASE * 1.1).contains(&first.presence_base),
            "the first answer divides by the shipped default — plus the one learning step the \
             tick before presence asserts is allowed — got {:.6}",
            first.presence_base
        );
        assert!(
            first.drift >= PRESENCE_ENTER,
            "a room far above the default must show its evidence from the first scored tick, \
             got score={:.3}",
            first.drift
        );
        // Presence keeps its own two-tick confirmation even on a placeholder: the run announces
        // itself one tick later, not by dropping the debounce under the operator's feet.
        assert!(
            early[1].presence,
            "the unknown room must announce itself, not read empty: tick 2 score={:.3}",
            early[1].drift
        );
        assert_eq!(
            placeholder_storable,
            Some(None),
            "a placeholder level must never reach the room file"
        );

        let settled = settled.expect("the run keeps scoring");
        assert_eq!(
            settled.presence_base_source,
            Some(BaseSource::Measured),
            "the placeholder lasts exactly the collection window"
        );
        assert!(
            (0.2..0.4).contains(&settled.presence_base),
            "the run must freeze this room's own level, got {:.4}",
            settled.presence_base
        );
        assert!(
            !settled.presence,
            "once the level is this room's, a room that never moves is an empty room: score={:.3}",
            settled.drift
        );
        assert_eq!(
            det.storable_presence_base(),
            Some(settled.presence_base),
            "the measured level is the one worth storing"
        );
    }

    /// `--calibrate` asks for a measurement, so it gets the countdown instead of an answer:
    /// answering a run that exists to measure the room from a constant would report that
    /// constant as the room's resting level.
    #[test]
    fn a_calibrating_run_never_answers_on_the_default() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            presence_wait_still: true,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut rng = Lcg(0xCA11);
        let (mut placeholder_ticks, mut withheld_ticks) = (0, 0);
        for slot in 1..=200u64 {
            let value = 0.30 + 0.004 * (slot as f32 * 1.7).sin() + 0.002 * rng.unit();
            if let Some(eval) = tick(&mut det, slot, value) {
                if eval.presence_base_source == Some(BaseSource::Provisional) {
                    placeholder_ticks += 1;
                }
                if eval.presence_base_source.is_none() {
                    withheld_ticks += 1;
                }
            }
        }
        assert_eq!(
            placeholder_ticks, 0,
            "a measuring run must never answer from the shipped default"
        );
        assert!(
            withheld_ticks >= PRESENCE_CALIBRATION_TICKS - 1,
            "it spends its collection window saying 校准中 instead, got {withheld_ticks}"
        );
    }

    /// 0 and NaN are not levels: adopting one would divide every deviation by nothing and
    /// report the room as occupied forever, so a broken file has to fall back to asking.
    #[test]
    fn a_restored_baseline_has_to_actually_be_a_level() {
        let mut det = Detector::new(Config::default());
        for unusable in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            assert!(
                !det.restore_presence_base(unusable),
                "{unusable} must be rejected"
            );
        }
        assert_eq!(
            det.presence_base(),
            None,
            "a rejected level must leave the detector calibrating"
        );
        assert!(!det.update_presence().is_infinite());
    }

    /// A grid retarget changes what one evaluation means, so a collection window that crossed
    /// one must not quantile the two kinds of sample together: the level stored has to be the
    /// q25 of the grid the room will actually be judged on.
    #[test]
    fn a_grid_change_leaves_the_other_grids_samples_out_of_the_baseline() {
        let cfg = Config {
            target_pps: 4,
            window_ms: 1000,
            presence_calibration_ticks: 120,
            ..Config::default()
        };
        let mut det = Detector::new(cfg);
        let mut rng = Lcg(0x5EED);
        // A room resting at 0.60, then the same room measured on a grid that reports it at
        // 0.20 — a step of the grid, not of the room.
        for slot in 1..=30 {
            tick(&mut det, slot, 0.60 + 0.01 * (rng.unit() - 0.5) * 2.0);
        }
        det.note_grid_change();
        for slot in 31..=70 {
            tick(&mut det, slot, 0.20 + 0.01 * (rng.unit() - 0.5) * 2.0);
        }
        assert!(
            det.finish_presence_collection(),
            "the post-change window is storable"
        );
        let base = det.presence_base().expect("frozen");
        let (q25, _mid, _q95, samples) = det
            .presence_calibration_stats()
            .expect("distribution of what was stored");
        assert!(
            base < 0.30,
            "the level must describe the grid the run ended on, got {base:.3}"
        );
        assert!(
            samples >= 30,
            "only the current grid's samples are the distribution, got {samples}"
        );
        assert!(
            q25 < 0.30,
            "the reported spread is the stored set's, got {q25:.3}"
        );
        assert!(
            det.presence_calibration_dropped() >= 1,
            "the pre-change samples are the ones set aside"
        );
        assert!(
            !det.presence_calibration_mixed(),
            "40 post-change samples are enough on their own grid"
        );
    }

    /// What the room file keeps must be a property of the room. The bench had the same
    /// empty room freeze 0.583 and 0.263 forty seconds apart, because the level was read
    /// as the mean of the window's *last quarter* — three to five samples, which on a link
    /// that delivers in bursts is one burst. Freeze it from the whole window and the same
    /// fixture yields one number.
    ///
    /// The fixture is a room resting at 0.30 whose delivery pattern ends every window with
    /// a cluster of three high samples at 0.90 (period == window, so every tick sees the
    /// same ring): the whole window means 0.39, the last quarter means 0.66. The stored
    /// level has to be the first, and the verdict still has to react to a walk-in on the
    /// next tick, which is the reason the two statistics are not simply merged.
    #[test]
    fn the_stored_resting_level_is_the_whole_window_and_not_the_last_cluster() {
        let cfg = Config {
            target_pps: 20,
            window_ms: 1000,
            presence_calibration_ticks: 20,
            ..Config::default()
        };
        let mut det = Detector::new(cfg.clone());
        for slot in 1..=60u64 {
            let value = if slot % 20 >= 17 { 0.90 } else { 0.30 };
            tick(&mut det, slot, value);
        }

        let base = det.presence_base().expect("frozen");
        assert!(
            base < 0.45,
            "the level must be the window's 0.39, not the last quarter's 0.66, got {base:.3}"
        );
        assert!(
            base > 0.34,
            "and it must still sit above the room's floor of 0.30, got {base:.3}"
        );
        let (q25, _mid, q95, samples) = det
            .presence_calibration_stats()
            .expect("distribution of what was stored");
        assert!(
            q95 / q25.max(1e-6) < 1.02,
            "repeated collections of this room now agree, instead of 2.2x apart: \
             q25 {q25:.3} q95 {q95:.3}"
        );
        assert!(
            samples >= 20,
            "the whole collection window counts: {samples}"
        );

        // A repeat burst leaves the whole-window level unchanged. Sustained new
        // samples do exceed that level and replace the empty-room verdict.
        for slot in 61..=80 {
            tick(&mut det, slot, 0.90);
        }
        assert!(det.presence.score > cfg.presence_enter);
        assert!(det.presence.state);
    }

    /// `--presence-only` is a switch about what the operator is *told*, not a second
    /// algorithm: the same stream scored by both settings has to hand back the same presence
    /// verdict, the same score and the same divisor on every single tick. The one thing it
    /// does stop is the motion threshold's calibration loop — a loop that on the bench board
    /// completed zero times in 2820 scored ticks while its bar printed 运动 for an empty room
    /// — and that has to leave its mark where it should: the bar stays exactly where the
    /// factory left it, and the `链路差` flag derived from it is never claimed.
    #[test]
    fn presence_only_silences_the_motion_bar_without_moving_the_presence_verdict() {
        let run = |presence_only: bool| {
            let cfg = Config {
                target_pps: 20,
                window_ms: 1000,
                presence_calibration_ticks: 20,
                presence_only,
                ..Config::default()
            };
            let mut det = Detector::new(cfg);
            let mut trace = Vec::new();
            for slot in 1..=200u64 {
                // The room rests, then a burst goes through it, over and over: the spread a
                // threshold calibration wants, so the flag is the run's only difference.
                let value = if slot % 20 >= 17 { 0.90 } else { 0.30 };
                if let Some(ev) = tick(&mut det, slot, value) {
                    trace.push((ev.presence, ev.drift, ev.presence_base, ev.noisy_link));
                }
            }
            (trace, det.is_calibrated(), det.threshold())
        };

        let (plain, calibrated_plain, bar_plain) = run(false);
        let (only, calibrated_only, bar_only) = run(true);

        assert_eq!(
            plain.len(),
            only.len(),
            "both settings must score the same ticks"
        );
        for (index, (a, b)) in plain.iter().zip(only.iter()).enumerate() {
            assert_eq!(a.0, b.0, "tick {index} changed its 有人/无人 verdict");
            assert_eq!(a.1, b.1, "tick {index} changed its presence score");
            assert_eq!(a.2, b.2, "tick {index} divided by another level");
        }
        assert!(
            plain.iter().any(|t| t.0),
            "the fixture must actually reach 有人, or this compares two runs of nothing"
        );
        assert!(
            only.iter().all(|t| !t.3),
            "链路差 is a statement about the motion bar; the mode that does not fit one \
             must not claim it"
        );
        assert!(
            !calibrated_only && (bar_only - DEFAULT_THRESHOLD).abs() < 1e-6,
            "the bar must stay exactly as shipped: calibrated {calibrated_only}, \
             bar {bar_only} vs shipped {DEFAULT_THRESHOLD}"
        );
        // Only worth asserting if it is true of this fixture: the ordinary run does move its
        // bar, which is what makes the line above a difference and not a tautology.
        if calibrated_plain {
            assert!(
                (bar_only - bar_plain).abs() > 1e-6,
                "the ordinary run fitted {bar_plain}, so the shipped {bar_only} must differ"
            );
        }
    }

    /// A timed collection run is ended by its deadline, not by a count the radio may never
    /// reach inside it: the evaluations the window scored *are* the room's empty level, so
    /// long as some were scored. Freezing happens at the deadline, from what arrived.
    #[test]
    fn an_ended_collection_window_freezes_what_it_measured() {
        let collecting = |ticks: u64| {
            let cfg = Config {
                target_pps: 4,
                window_ms: 1000,
                presence_calibration_ticks: 120,
                ..Config::default()
            };
            let mut det = Detector::new(cfg);
            let mut rng = Lcg(0x5EED);
            for slot in 1..=ticks {
                tick(&mut det, slot, 0.30 + 0.02 * (rng.unit() - 0.5) * 2.0);
            }
            let stored = det.finish_presence_collection();
            (stored, det.presence_base_source(), det.presence_base())
        };
        // 40 scored ticks is short of the 120 the run asked for, and still a measured room.
        let (stored, source, base) = collecting(40);
        assert!(stored, "a window that scored 40 evaluations is storable");
        assert!(
            matches!(source, Some(BaseSource::Measured)),
            "the deadline must hand over a level the room file can keep"
        );
        let base = base.expect("frozen at the deadline");
        assert!(
            (0.28..0.32).contains(&base),
            "the window's own level, got {base:.3}"
        );
        // A window with almost nothing in it stays a non-result rather than inventing a
        // level out of two packets.
        let (stored, source, _) = collecting(5);
        assert!(!stored, "five evaluations are not an empty-room level");
        assert!(
            !matches!(source, Some(BaseSource::Measured)),
            "a rejected window must leave the run calibrating"
        );
    }

    /// `--calibrate` is the path that writes the room file, so a calibration window a
    /// person walked through must not be kept. The ordinary path keeps freezing a baseline
    /// after a fixed count whatever the room was doing: a room whose door is open must
    /// still be able to start scoring.
    #[test]
    fn calibrating_for_the_room_file_waits_for_a_still_room() {
        let collect = |wait_still: bool| -> (Option<f32>, Option<f32>) {
            let cfg = Config {
                target_pps: 100,
                window_ms: 1000,
                presence_wait_still: wait_still,
                ..Config::default()
            };
            let mut det = Detector::new(cfg);
            let mut rng = Lcg(0x7EE7);
            let phase = std::f32::consts::PI * 2.0 / 12.0;
            let mut at_walk_end = None;
            let mut settled = None;
            for slot in 1..=3_000u64 {
                // Somebody walking through the room while the tool starts up, then the
                // room genuinely at rest. The walking series is the one the motion tests
                // use, so it is a room the detector itself calls 运动 rather than a level
                // this fixture merely claims is busy.
                let value = if slot <= 1_200 {
                    0.45 + 0.12 * (slot as f32 * phase).sin() + 0.004 * (rng.unit() - 0.5)
                } else {
                    0.30 + 0.02 * (rng.unit() - 0.5) * 2.0
                };
                tick(&mut det, slot, value);
                if slot == 1_200 {
                    at_walk_end = det.presence_base();
                }
                if slot == 3_000 {
                    settled = det.presence_base();
                }
            }
            (at_walk_end, settled)
        };
        let (plain_at_walk, plain_settled) = collect(false);
        let (calibrate_at_walk, calibrate_settled) = collect(true);

        let frozen_on_walking = plain_at_walk.expect("the ordinary path freezes on schedule");
        assert!(
            frozen_on_walking > 0.40,
            "the fixture must walk through the ordinary calibration window, got \
             {frozen_on_walking:.3}"
        );
        assert_eq!(
            calibrate_at_walk, None,
            "--calibrate must not freeze — and so must not store — a level the room held \
             while somebody was walking"
        );
        // Both paths end at the resting level, and that is worth stating: while the room
        // reads 无人 the baseline keeps learning, so an ordinary run drifts down to the
        // truth on its own. What it cannot undo is the file written at freeze time, which
        // is why the storing path is the one that waits.
        for stored in [
            plain_settled.expect("the ordinary path keeps a baseline"),
            calibrate_settled.expect("a still stretch eventually arrives"),
        ] {
            assert!(
                (0.29..0.32).contains(&stored),
                "the resting level must be what gets stored, got {stored:.3}"
            );
        }
    }
    /// A collection window crossed by one grid change still has to close.
    ///
    /// The auto grid retunes once, on purpose, within a run's first seconds — and the cap that
    /// decides when collection is over used to count every sample ever pushed, including the
    /// ones that change had already set aside. The cap then closed while the current-grid set
    /// the freeze behind it needs was still short, and the run spent its whole deadline at
    /// 校准中 15/24 and wrote nothing: a room that had sat still the entire time was reported
    /// as one that never settled. Measured on the bench simulator, 32 seconds, no level stored.
    #[test]
    fn one_grid_change_mid_collection_still_freezes_a_level() {
        let mut det = Detector::new(Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        });
        let mut rng = Lcg(0xC0FF_EE);
        let mut crossed = false;
        for slot in 1..=400u64 {
            let value = 0.30 + 0.003 * (slot as f32 * 1.3).sin() + 0.002 * rng.unit();
            if let Some(_eval) = tick(&mut det, slot, value) {
                if !crossed && det.presence_calibration_progress().0 >= 8 {
                    // The grid moving mid-window is the entire test: everything collected
                    // before it belongs to another distribution and stops counting.
                    det.note_grid_change();
                    crossed = true;
                }
                if det.presence_base_source() == Some(BaseSource::Measured) {
                    break;
                }
            }
        }
        let (got, need) = det.presence_calibration_progress();
        assert!(crossed, "the grid change has to land inside the collection");
        assert_eq!(
            det.presence_base_source(),
            Some(BaseSource::Measured),
            "the window must freeze after the grid moved, not stall at {got}/{need} with {} \
             samples set aside on the old grid",
            det.presence_calibration_dropped()
        );
        assert!(det.presence_base().is_some(), "and the level is a number");
    }

    /// A slot-grid retune rebuilds the detector because features are counted in slots.
    /// Presence is not, and re-anchoring it would throw away exactly the level the room
    /// file exists to keep.
    #[test]
    fn a_grid_retune_keeps_the_presence_baseline() {
        let mut prior = Detector::new(Config {
            target_pps: 20,
            ..Config::default()
        });
        assert!(prior.restore_presence_base(0.0125));
        let mut retuned = Detector::new(Config {
            target_pps: 60,
            ..Config::default()
        });
        assert_eq!(
            retuned.presence_base(),
            None,
            "a rebuilt detector starts with no level of its own"
        );
        retuned.carry_calibration_from(&prior);
        assert_eq!(retuned.presence_base(), Some(0.0125));
    }
}
