//! Host-side CSI motion monitor for the V5 `wifi_sensing_demo`.
//!
//! Listens for the firmware's `CSIU` UDP broadcast and runs an independent,
//! scale-invariant motion detector on the CSI payloads — no serial console, no
//! reflash, no DEBUG build. The device uploads **CSI only**: the tool no longer
//! receives, caches or compares any firmware verdict, threshold or FSM state.
//!
//! ```text
//! cargo run --release -- --port 5005 --pps 20 --csv run.csv
//! ```
//!
//! Run `--list` first if you only want to confirm the broadcast reaches this host
//! at all: it parses headers and reports rates without running a detector.

mod csiu;
mod detect;
mod room;
mod source;

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fs::File;
use std::io::{self, BufRead, BufReader, LineWriter, Read, Write};
use std::net::{IpAddr, UdpSocket};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use csiu::{mac_str, Frame, FrameKind};
use detect::Config;
use source::{Row, Source};

/// Runtime options, after parsing.
#[derive(Debug)]
struct Args {
    listen: String,
    port: u16,
    /// Nominal CSI rate the slot grid is built on. `None` is `--pps auto`: the grid
    /// starts at [`AUTO_START_PPS`] and is retuned once to the fastest grid the
    /// measured arrival shape can keep full (see [`rate_retarget`]).
    target_pps: Option<u32>,
    window_ms: u32,
    eval_ms: u32,
    csv: Option<PathBuf>,
    /// Board flash is small, so CSV stops growing at this size (KB) by rotating the
    /// current file to `<name>.1` and starting a fresh one.
    csv_max_kb: u64,
    duration_s: f64,
    /// `--collect`: measure the room's resting level and then stop. Without it the run is the
    /// ordinary long-running monitor — verdict lines, summaries, loading whatever level the
    /// room file already holds — which is what `./csi-motion-monitor` with no arguments means.
    collect: bool,
    /// Seconds thrown away before anything is measured, in either mode.
    ///
    /// A link needs a moment to be what it is going to be — the driver restarting its
    /// broadcast, the auto grid taking its first reading, the room's own energy settling after
    /// the tool attached — and a resting level frozen over that stretch describes the
    /// start-up, not the room. Nothing is counted during it: not datagrams, not the grid,
    /// not the baseline. Zero by default because a monitor that answers late for ten seconds
    /// on every boot is worse than one that measures a slightly greener first window.
    warmup_s: f64,
    /// How long the collection mode measures for, when it is on: the room's resting level is
    /// collected over this stretch, the run reports what it found and exits. The window is
    /// deliberately far longer than the 24 ticks a freeze needs — the extra stretch is what
    /// makes the stored q25 a level the room *held* rather than a level it happened to be at,
    /// and it lets the motion threshold (40 ticks) calibrate inside the same window.
    ///
    /// Naming a value turns the collection mode on; `0` turns it off.
    collect_s: f64,
    only_mac: Option<[u8; 6]>,
    only_peer: Option<IpAddr>,
    list: bool,
    quiet: bool,
    /// Print the link-shape commentary: the `[rate]` retune line, the fusion-weights
    /// caveat, the re-derived presence debounce, and the stretched-window warning.
    ///
    /// Off by default. Each of those four says something true about the *link*, and
    /// none of them says anything about the room — which is the question the operator
    /// asked. A link that batches its frames at the MAC layer printed all four within
    /// its first ten seconds and then fell silent, so the cost of leaving them on by
    /// default is a screenful of link diagnosis in front of every verdict line.
    /// `--verbose` puts them back for the run where the link *is* the question.
    verbose: bool,
    summary_every: u64,
    hampel: bool,
    threshold: f32,
    lag_slots: usize,
    /// Verdict state machine hit counts. `1 / 1` reproduces the C++ core, which
    /// compares every tick; the defaults match the upstream Python port.
    /// Confirmation window for MOTION, in milliseconds of scored ticks. Converted to
    /// hit counts against `--eval-ms`, so changing the report cadence cannot silently
    /// change how long the host takes to assert (see [`hits_for`]).
    ///
    /// 500 ms, not the reference detector's 1000: the scored statistic is already a 1 s
    /// window median, so the debounce adds delay on top of evidence that integrated a second
    /// by itself. Replaying `captures/cal.csv` put the first 运动 at +1.0 s with 1000 ms and
    /// +0.5 s with 500 ms, at a measured cost of idle misjudge area 3.0% → 7.7% on that one
    /// labelled walk. `--hold-ms 1000` restores the reference debounce.
    hold_ms: u32,
    /// Release window for MOTION, in milliseconds. Same conversion; the detector
    /// still floors it at `FW_HOST_HOLD_TICKS`, the firmware's own filter length.
    release_ms: u32,
    /// Escape hatch: hit counts directly, overriding `--hold-ms`/`--release-ms`.
    on_hits: Option<u32>,
    off_hits: Option<u32>,
    max_sources: usize,
    /// `--calibrate`: measure the presence baseline now, collecting only during a
    /// stretch with no motion, and store it in `--room-file` for the runs that follow.
    calibrate: bool,
    /// `--assume-empty`: the operator has personally confirmed the room is empty, so
    /// the baseline is collected from every scored tick instead of only from a stretch
    /// the room spent at rest.
    ///
    /// This drops the motion witness from `at_rest_for_calibration`, which is the right
    /// trade when the *motion* verdict is untrustworthy while the *level* is not — a
    /// saturated or mis-set motion bar (a stream delivering its frames in driver-side
    /// duplicates reads `p=1.000` forever, so no stretch ever qualifies) still leaves a
    /// perfectly usable empty-room energy. It is not a shortcut: the guard rejects a
    /// room with somebody walking through it, so trusting past it stores whatever the
    /// room happened to be doing, and that number answers every later run.
    assume_empty: bool,
    /// Score presence the reference's way: `deviation + 0.5 × activity`, where `activity` is
    /// a moving average of the motion verdict. Off by default — presence then reads the
    /// room's own level and nothing else. See [`detect::PRESENCE_ACTIVITY_WEIGHT`].
    presence_follows_motion: bool,
    /// `--presence-enter <比例>` / `--presence-exit <比例>`: the presence hysteresis band,
    /// measured as a fraction above the room's own resting level. The shipped pair (0.055 /
    /// 0.025) is the reference's operating point for a one-second window; on a link whose grid
    /// has been pushed down to 1–2 pps the window is 6–12 s and its energy estimate swings
    /// through a 3% band on the loss pattern alone, so the verdict flickers on the network.
    /// Widening the band is the fix for that, and it is not a fix for a baseline that was
    /// measured with somebody in the room — see `--collect`.
    presence_enter: f32,
    presence_exit: f32,
    /// `--presence-hold-ms` / `--presence-release-ms`: how long the room has to stay on one
    /// side of the band before 有人 asserts or releases.
    ///
    /// `None` sizes the debounce to the window the verdict is measured over — one window to
    /// claim presence, three to give it back, floored at the shipped 2-in/5-out. The shipped
    /// pair was fitted to a one-second window and the level it compares is an average over that
    /// window, so keeping it as a bare default let a verdict change in half a second about a
    /// room described over four. Naming a duration converts it to ticks at this run's cadence.
    presence_hold_ms: Option<u32>,
    presence_release_ms: Option<u32>,
    direction_polarity: detect::DirectionPolarity,
    /// The answer this tool gives **by default**: 有人/无人, and nothing else.
    ///
    /// The motion verdict is the reference's own bar, fitted to a feature pair this link has
    /// never filled: a 12-minute capture on the bench board calibrated **nothing** (every one
    /// of 2820 scored ticks carried `threshold_source = shipped`) and reported `p=1.000` for
    /// 59% of them, including the minutes the room demonstrably sat still (its own motion
    /// median was 0.10 in the first three minutes, 1.00 afterwards with nobody in it). A
    /// verdict that cannot be calibrated, cannot be interpreted and contradicts the room it is
    /// printed beside is not a free extra column: every line of the report would carry it, and
    /// every run would report `标定未完成` for a calibration that can never complete.
    ///
    /// So the default is presence alone. `--with-motion` puts the old screen back — the
    /// verdict word, its probability and its release bar, the `链路差` flag derived from the
    /// threshold, and the threshold's own calibration loop. Naming any motion knob
    /// (`--threshold`, `--hold-ms`, `--release-ms`, `--on-hits`, `--off-hits`,
    /// `--presence-fused`) also turns it back on: an option that means nothing on the run it
    /// was passed to would otherwise sit there silently promising something.
    ///
    /// What is *measured* does not change with either setting. The room's level, its stored
    /// resting baseline and the 有人/无人 verdict are bit-for-bit identical either way —
    /// presence never read the motion verdict ([`Self::presence_follows_motion`] is off by
    /// default) — and the CSV keeps every column, because that is where the link gets
    /// diagnosed after the fact.
    presence_only: bool,
    /// Where the room's presence baseline is kept between runs. A missing file is not an
    /// error: the first baseline this run measures is written there, so a first run needs
    /// no extra step and every later one starts already anchored.
    room_file: PathBuf,
}

impl Default for Args {
    fn default() -> Args {
        Args {
            listen: "0.0.0.0".into(),
            port: 5005,
            // `auto`: build the grid at the rate the demo firmware is known to send (~20 Hz,
            // driven by a router ping) and retune it from the stream itself. A fixed
            // default was wrong twice over — 100 left the window permanently unfilled
            // on real hardware, and any hand-pinned value also decides the calibrated
            // threshold: the same 15 Hz stream calibrated to 0.63 on a 16 pps grid and
            // to 0.91 on a 20 pps one, which is a bigger effect than most of what the
            // comparison is trying to measure.
            target_pps: None,
            window_ms: 1000,
            eval_ms: 250,
            csv: None,
            csv_max_kb: 4096,
            duration_s: 0.0,
            // No arguments means the monitor: answer continuously, load whatever the room
            // file already knows. Measuring the room is something the operator asks for by
            // name (`--collect`), and when they do, these are the two numbers that make the
            // measurement worth storing — ten seconds of silence so the window holds ordinary
            // seconds of the link, then half a minute of collection.
            collect: false,
            warmup_s: 0.0,
            collect_s: 30.0,
            only_mac: None,
            only_peer: None,
            list: false,
            quiet: false,
            verbose: false,
            // No periodic block. Everything the summary said that mattered is already
            // edge-triggered: one line when the answer moves, one explanation when the link
            // stops being decidable, then silence. A wall of health numbers every five seconds
            // is a debugging aid, and `--summary-every 20` is one keystroke away.
            summary_every: 0,
            hampel: true,
            threshold: detect::DEFAULT_THRESHOLD,
            lag_slots: 1,
            on_hits: None,
            off_hits: None,
            // 4 and 3 scored ticks at the default 250 ms cadence: one second of
            // confirmation, 750 ms of release, exactly what the ESPectre state
            // machine does. Expressed in time now so `--eval-ms 100` reports sooner
            // without quietly shortening the confirmation window to 400 ms.
            hold_ms: 500,
            release_ms: 750,
            max_sources: 8,
            calibrate: false,
            assume_empty: false,
            presence_follows_motion: false,
            presence_enter: detect::PRESENCE_ENTER,
            presence_exit: detect::PRESENCE_EXIT,
            presence_hold_ms: None,
            presence_release_ms: None,
            direction_polarity: detect::DirectionPolarity::RisingNear,
            presence_only: true,
            room_file: default_room_file(),
        }
    }
}

/// The name the room file carries wherever it lives.
const ROOM_FILE_NAME: &str = "csi-room.ini";

/// Where the room file lives when the operator did not name one: **beside the executable**.
///
/// The room file and the binary are two halves of one deployment — the level inside was
/// measured through this build, on this antenna, in this room — and they get moved onto a
/// board together. One directory then means one directory to deploy, one to back up and one
/// to point a service unit at, which is what the bench had been doing by hand with
/// `--room-file /opt/csi/csi-room.ini`.
///
/// Two defaults came before this one and both of their failures are still worth avoiding,
/// which is why the fallback below is a directory of its own rather than the working one:
///
/// * a bare relative `csi-room.ini` made the file a function of wherever the process happened
///   to start, so a service without `WorkingDirectory=` looked in `/`, found nothing, and
///   silently re-measured the room on every boot;
/// * `/var/lib/csi/csi-room.ini` survived `cargo clean` and re-clones, at the cost of the room
///   and the binary drifting apart — a measured room left behind by a deleted build, and a
///   freshly copied build that knows nothing about what this machine already learned.
///
/// The price of the current choice is stated rather than hidden: in a checkout that directory
/// is `target/debug`, so the next `cargo clean` takes the measured room away with the
/// binaries and the run after it re-collects. Whoever wants a level to survive that names
/// `--room-file`.
fn default_room_file() -> PathBuf {
    // `current_exe` can fail — a binary deleted under a running process, a platform that will
    // not say — and the room file still needs exactly one absolute home, so the machine's
    // state directory is the fallback. The working directory is not: see above.
    std::env::current_exe()
        .ok()
        .and_then(|exe| exe.parent().map(|dir| dir.to_path_buf()))
        .unwrap_or_else(state_dir)
        .join(ROOM_FILE_NAME)
}

/// The machine's own state directory, reached only when the executable's location cannot be
/// determined. `/etc` holds what a person wrote; `/var/lib/<package>` holds what the program
/// measured about this machine, which is what this file is.
#[cfg(unix)]
fn state_dir() -> PathBuf {
    PathBuf::from("/var/lib/csi")
}

/// Windows keeps per-machine state outside the program folder for the same reason: it is not
/// per-user, and it must survive the program being replaced.
#[cfg(not(unix))]
fn state_dir() -> PathBuf {
    let root = std::env::var_os("PROGRAMDATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(r"C:\ProgramData"));
    root.join("csi")
}

const USAGE: &str = "\
csi-motion-monitor — 本机 CSI 运动检测器（设备只上传 CSI，不再接收/比较固件判决）

USAGE:
    csi-motion-monitor [OPTIONS]

OPTIONS:
    --listen <ip>        Bind address (default 0.0.0.0; the firmware broadcasts to
                         255.255.255.255:5005, so binding 0.0.0.0 is enough)
    --port <port>        UDP port (default 5005 = CSI_UDP_BROADCAST_PORT)
    --pps <n|auto>     Slot grid rate (default auto: start at 20 pps, what the demo
                         firmware sends, then retune the grid and the window once to
                         the fastest grid the measured arrival shape can keep full —
                         a bursty stream gets a grid at its burst cadence, not at its
                         packet rate). The shipped fusion weights were trained
                         at 100 pps: lag and window are frame counts, so a 15 pps
                         stream measures a different physical quantity. Pin a number
                         to keep the grid fixed; either way read the warning and read
                         有人/无人 rather than absolute probabilities.
    --window-ms <ms>     Detector window (default 1000)
    --eval-ms <ms>       Report cadence (default 250)
    --lag-slots <n>      Autocorrelation lag in slots (default 1 = 10 ms at 100 pps)
    --threshold <p>      Operating point used until startup calibration replaces it
                         (default 0.66218, the shipped value). 默认只判存在、不跑运动判决，
                         此项因此无从生效——命名它就等于同时要了 --with-motion
    --no-hampel          Disable the 5-sigma Hampel outlier pre-filter
    --presence-only      默认模式，输出 有人/无人 与方向趋势。保留可计算的 CSV 运动特征
    --with-motion        把运动判决那一栏要回来：判定行恢复 运动/空闲 与 p/bar，运动门限
                         恢复标定。命名任一运动旋钮（--threshold/--hold-ms/--release-ms/
                         --on-hits/--off-hits/--presence-fused）也等于要了它
    --hold-ms <ms>         Scored time above threshold before MOTION asserts (default 500,
                         converted to hit counts from --eval-ms; 1000 restores the
                         reference detector's debounce)
    --release-ms <ms>      Scored time below threshold before MOTION releases
                         (default 750; floored at the firmware's own filter length)
    --on-hits <n>          Low-level form of --hold-ms, in scored ticks (overrides it)
    --off-hits <n>         Low-level form of --release-ms, in scored ticks; both are
                         floored at 1, and 1/1 reproduces the single-tick C++ core
    --csv <path>         Append to the current schema, archive older headers as .legacy.N
    --csv-max-kb <kb>    Rotate CSV to <path>.1 past this size (default 4096, floor 64)
    --duration <sec>     Stop after N seconds and print the final summary
    --collect              Measure the room's resting level, report it and exit — the mode an
                         argument-free run is NOT: without this the tool is the long-running
                         monitor. Waits --warmup-s, collects the level over --collect-s,
                         implies --calibrate, sizes the freeze to nine tenths of the window
                         (so --room-file stores the q25 of the window named), prints the
                         level with its q25/median/q95 spread and the energy numbers it
                         implies. It does NOT verify the room was at rest — you started it,
                         your word that the room is empty is the input, and every scored
                         evaluation in the window becomes the level; check the printed
                         q95/q25 afterwards. Exits 3 only when too few evaluations were
                         scored to freeze a q25 at all
    --warmup-s <sec>     Discard everything received during the first N seconds (default 0,
                         i.e. the monitor answers from the first second). Applies to either
                         mode: no tick, no grid reading and no baseline during the silence,
                         because a link is not itself for its first seconds — the driver is
                         re-broadcasting and the auto grid is reading its first samples
    --collect-s <sec>    Window for --collect (default 30; 0 turns the collection mode off
                         and keeps the monitor). Naming a window implies --collect
    --only-peer <ip>     Allow only datagrams from this receiver IP, before queueing
    --only-mac <mac>     Ignore frames from other sources (aa:bb:cc:dd:ee:ff)
    --max-sources <n>    Track at most N source MACs (default 8)
    --list               Parse headers and report rates only; no detection
    --quiet              Suppress per-tick lines (summary and CSV still written)
    --verbose            额外打印链路形态的解释: [rate] 调栅行、融合权重口径、
                         存在判定重算、窗口被拉长告警（默认不打；判定不受影响）
    --summary-every <n>  每 n 个评估检查一次要不要打「链路健康」整块（default 0 = 不打）
                         默认输出全是边沿触发的：判得动 → 只有判定变了才打一行；
                         判不动 → 把原因说一次然后完全静默，能判定了自动继续
                         排查链路时传 20，每 5 秒拿回一块健康数字（占用、权重、退避史）
    --calibrate          空房时重新测量并保存 q25/q95；先等电平稳定，带 --with-motion 时也要求运动静止
    --assume-empty      配合 --calibrate，按操作员确认的空房采样，采集接受所有有新 CSI 的合格窗口
    --room-file 供以后开机直接用；本指令期间坚持 校准中，不会拿默认值凑答案。
                         本次没有运动判决，也就没有「刚才没人走过」那个证人：房间是否真空着由你
                         确认，请在空房间里采（加 --with-motion 才会两个证人一起验）。
                         不加本指令时：文件里有本设备就直接用（开机即出有人/无人，不再预采集）；
                         没有就先用内置默认电平（PRESENCE_DEFAULT_BASE，现 0.05）出结论——这期间
                         判定行标 未标定n/24（黄）、CSV 记 presence_base_src=provisional，采满 24
                         个评估后换成本房间实测值，且默认值期间的结果不写进房间文件
    --assume-empty      配合不带 --collect 的 --calibrate 长跑：你已确认房间没人，采基线时
                         **不再**要求运动判决为假（默认不跑运动判决，加了 --with-motion 才有这一条）、
                         也不因电平抬升丢窗（--collect 本来就不做
                         这套验证，加了它也不改变什么）。代价是它不再替你挡「有人走过时把
                         走动电平存成基准」——那个数会被以后每次开机复用
    --room-file <path>   静止电平存放位置；default 是**可执行文件同目录**下的 csi-room.ini
                         （房间电平和这个二进制是一套部署：拷一个目录就走，服务单元也只用
                         指这一个目录。只有取不到可执行文件位置时才退回 /var/lib/csi/；
                         默认绝不走相对路径——那会让它变成「从哪个目录启动」的函数，服务
                         没写 WorkingDirectory= 就每次开机悄悄重测房间。代价：checkout 里
                         跑就是落在 target/debug 下，cargo clean 会连房间一起删，想留住
                         就指名本项）
                         启动 banner 会把解析后的绝对路径打出来；
                         每个设备一段 [mac]，删掉某段 = 该设备下次重新预采集
    --presence-fused     让存在判定按上游那样再叠加 0.5×运动判决的滑动平均。**默认不叠**：
                         那一项测的是运动判决本身，不是房间——运动门定歪时它自己就能越过
                         存在门槛（实测 25% 的运动占空比贡献 0.12，门槛 0.055），此时
                         有人/无人 只是运动判决的滞后副本。叠加上来是为了逐 tick 复刻上游，
                         代价是存在判定继承运动门的一切毛病，且叠上它等于把运动判决一起要了回来
                         （即 --with-motion）。至于 --calibrate 采基线的证人：默认那一次只有电平，
                         要「刚才没人走过」那个证人得先加 --with-motion
    --presence-enter <比例>  进入线 = 空房 q95 + q25 × 比例（默认 0.055）
    --presence-exit <比例>   释放线 = 空房 q95 + q25 × 比例（默认 0.025），必须小于进入比例
                         只有 q25 的旧档用 q25 代替 q95
    --presence-hold-ms <ms>  进入累计所需的证据时长（默认一个判定窗，至少 2 个评估周期）
    --presence-release-ms <ms>  释放累计所需的证据时长（默认一个判定窗，至少 5 个评估周期）
    --direction-polarity <rising-near|falling-near|off>
                         固定走位上升对应靠近（默认），也可反转或关闭方向趋势
    -h, --help           This text

EXIT STATUS:
    0  finished (e.g. --duration elapsed)
    2  bad arguments, or the socket could not be bound
    3  a collection run (--collect) ended without measuring a resting level: the room never
       settled inside the window, so nothing was written and the next run still pre-collects
";

fn parse_mac(text: &str) -> Result<[u8; 6], String> {
    let parts: Vec<&str> = text.split(':').collect();
    if parts.len() != 6 {
        return Err(format!("expected 6 hex octets, got {}", parts.len()));
    }
    let mut mac = [0u8; 6];
    for (i, part) in parts.iter().enumerate() {
        mac[i] = u8::from_str_radix(part, 16).map_err(|e| format!("octet {i}: {e}"))?;
    }
    Ok(mac)
}

fn parse_u16(key: &str, raw: &str) -> Result<u16, String> {
    raw.parse().map_err(|e| format!("{key}: {e}"))
}
fn parse_u32(key: &str, raw: &str) -> Result<u32, String> {
    raw.parse().map_err(|e| format!("{key}: {e}"))
}
fn parse_u64(key: &str, raw: &str) -> Result<u64, String> {
    raw.parse().map_err(|e| format!("{key}: {e}"))
}
fn parse_f32(key: &str, raw: &str) -> Result<f32, String> {
    raw.parse().map_err(|e| format!("{key}: {e}"))
}
fn parse_f64(key: &str, raw: &str) -> Result<f64, String> {
    raw.parse().map_err(|e| format!("{key}: {e}"))
}

/// Sentinel error meaning "help was requested".
const HELP: &str = "__help__";

fn parse_args(argv: &[String]) -> Result<Args, String> {
    let mut args = Args::default();
    // Whether the operator named the silence themselves. Collection mode supplies a ten-second
    // wait when they did not, and a hand-set value — including 0 — is never overwritten.
    let mut warmup_named = false;
    // The same for the collection window: its default is non-zero because `--collect` needs a
    // window to be worth naming, so the mode can only be switched on by the flag or by an
    // explicitly named window — never by the default alone.
    let mut collect_named = false;
    // Which verdict this run answers with. Presence is the default (see [`Args::presence_only`]),
    // so what the parse loop has to notice is the operator *choosing* otherwise: either
    // explicitly (`--with-motion` / `--presence-only`, last word wins) or by naming an option
    // that only the motion verdict can honour, which counts as asking for it.
    let mut verdict_named = false;
    let mut motion_named = false;
    let mut i = 0usize;
    // Hand-rolled: keeping the crate dependency-free is worth ten match arms.
    while i < argv.len() {
        let key = argv[i].as_str();
        match key {
            "--no-hampel" => {
                args.hampel = false;
                i += 1;
                continue;
            }
            "--list" => {
                args.list = true;
                i += 1;
                continue;
            }
            "--quiet" => {
                args.quiet = true;
                i += 1;
                continue;
            }
            "--verbose" => {
                args.verbose = true;
                i += 1;
                continue;
            }
            "--calibrate" => {
                args.calibrate = true;
                i += 1;
                continue;
            }
            "--assume-empty" => {
                args.assume_empty = true;
                i += 1;
                continue;
            }
            "--collect" => {
                args.collect = true;
                i += 1;
                continue;
            }
            "--presence-fused" => {
                args.presence_follows_motion = true;
                // The term this adds *is* the motion verdict, so asking for it asks for the
                // verdict: leaving the default in place would silently score presence without
                // the half the operator just asked to add.
                if !verdict_named {
                    motion_named = true;
                }
                i += 1;
                continue;
            }
            "--presence-only" => {
                args.presence_only = true;
                verdict_named = true;
                i += 1;
                continue;
            }
            "--with-motion" => {
                args.presence_only = false;
                verdict_named = true;
                i += 1;
                continue;
            }
            "-h" | "--help" => return Err(HELP.into()),
            _ => {}
        }
        let raw: &str = argv
            .get(i + 1)
            .ok_or_else(|| format!("{key} needs a value"))?;
        i += 2;
        match key {
            "--listen" => args.listen = raw.to_string(),
            "--port" => args.port = parse_u16(key, raw)?,
            "--pps" => {
                args.target_pps = if raw.eq_ignore_ascii_case("auto") {
                    None
                } else {
                    Some(parse_u32(key, raw)?)
                };
            }
            "--window-ms" => args.window_ms = parse_u32(key, raw)?,
            "--eval-ms" => args.eval_ms = parse_u32(key, raw)?,
            "--lag-slots" => args.lag_slots = parse_usize(key, raw)?,
            // Zero would make the state machine vacuous, so the floor is one tick,
            // which is also how the C++ core behaves (it compares every evaluation).
            // These are the low-level form: they override the time-based knobs.
            "--on-hits" => args.on_hits = Some(parse_u32(key, raw)?.max(1)),
            "--off-hits" => args.off_hits = Some(parse_u32(key, raw)?.max(1)),
            "--hold-ms" => args.hold_ms = parse_u32(key, raw)?.max(1),
            "--release-ms" => args.release_ms = parse_u32(key, raw)?.max(1),
            "--presence-enter" => args.presence_enter = parse_f64(key, raw)? as f32,
            "--presence-exit" => args.presence_exit = parse_f64(key, raw)? as f32,
            "--presence-hold-ms" => args.presence_hold_ms = Some(parse_u32(key, raw)?.max(1)),
            "--presence-release-ms" => {
                args.presence_release_ms = Some(parse_u32(key, raw)?.max(1));
            }
            "--direction-polarity" => {
                args.direction_polarity = match raw {
                    "rising-near" => detect::DirectionPolarity::RisingNear,
                    "falling-near" => detect::DirectionPolarity::FallingNear,
                    "off" => detect::DirectionPolarity::Off,
                    _ => return Err("--direction-polarity expects rising-near, falling-near or off".into()),
                };
            }
            "--threshold" => args.threshold = parse_f32(key, raw)?,
            "--csv" => args.csv = Some(PathBuf::from(raw)),
            "--csv-max-kb" => args.csv_max_kb = parse_u64(key, raw)?.max(64),
            "--duration" => args.duration_s = parse_f64(key, raw)?,
            "--warmup-s" => {
                args.warmup_s = parse_f64(key, raw)?;
                warmup_named = true;
            }
            "--collect-s" => {
                args.collect_s = parse_f64(key, raw)?;
                collect_named = true;
            }
            "--only-mac" => args.only_mac = Some(parse_mac(raw)?),
            "--only-peer" => {
                args.only_peer = Some(raw.parse().map_err(|_| "--only-peer expects an IP address")?);
            }
            "--max-sources" => args.max_sources = parse_usize(key, raw)?,
            "--summary-every" => args.summary_every = parse_u64(key, raw)?,
            "--room-file" => args.room_file = PathBuf::from(raw),
            other => return Err(format!("unknown option {other}")),
        }
        // Options the motion verdict is the only thing that can honour. Naming one is asking
        // for the verdict it configures — a `--threshold` on a run that scores no motion would
        // otherwise sit there doing nothing while its name promises it set something. An
        // explicit `--with-motion` / `--presence-only` already settled the question.
        if !verdict_named
            && matches!(
                key,
                "--threshold" | "--hold-ms" | "--release-ms" | "--on-hits" | "--off-hits"
            )
        {
            motion_named = true;
        }
    }
    if args.target_pps.is_some_and(|pps| !(1..=1000).contains(&pps)) {
        return Err("--pps must be 1..=1000, or auto".into());
    }
    if args.window_ms == 0 || args.eval_ms == 0 {
        return Err("--window-ms and --eval-ms must be >= 1".into());
    }
    let max_pps = args.target_pps.unwrap_or(RATE_MAX_PPS) as u64;
    if max_pps * u64::from(args.window_ms) > 6_000_000 {
        return Err("--window-ms and --pps must fit within 6000 detector slots".into());
    }
    if !(1..=64).contains(&args.max_sources) {
        return Err("--max-sources must be 1..=64".into());
    }
    if args.lag_slots > 6000 {
        return Err("--lag-slots must be <= 6000".into());
    }
    if !(0.0..=1.0).contains(&args.threshold) {
        return Err("--threshold must be within 0..=1".into());
    }
    // The presence band is a hysteresis, so its shape is the entire point: a release line at or
    // above the entry line leaves a comparator on a single noisy estimate — the verdict would
    // then change on whichever side of one number the window happened to land. Better to
    // refuse the pair than to run it and let the operator discover the flapping.
    if !(0.0..=1.0).contains(&args.presence_enter) || !(0.0..=1.0).contains(&args.presence_exit) {
        return Err(
            "--presence-enter/--presence-exit 是相对静止电平的比例，取 0..1（默认 0.055 / 0.025）"
                .into(),
        );
    }
    if args.presence_exit >= args.presence_enter {
        return Err(format!(
            "--presence-exit {:.3} 必须严格小于 --presence-enter {:.3}：释放线不低于进入线就没有迟滞，\
             判定会跟着单个窗口的噪声来回跳",
            args.presence_exit, args.presence_enter
        ));
    }
    for (name, seconds) in [
        ("--duration", args.duration_s),
        ("--warmup-s", args.warmup_s),
        ("--collect-s", args.collect_s),
    ] {
        if !(0.0..=31_536_000.0).contains(&seconds) {
            return Err(format!("{name} must be a finite duration between 0 and one year"));
        }
    }
    if args.csv_max_kb > u64::MAX / 1024 {
        return Err("--csv-max-kb is too large".into());
    }
    // Naming a window is also asking for the mode that uses it, so `--collect-s 60` stands on
    // its own and `--collect` takes the default half minute. `--collect-s 0` is the explicit
    // way back to the monitor, whichever of the two options got there first.
    args.collect = (args.collect || collect_named) && args.collect_s > 0.0;
    // Trusting the operator that the room is empty only changes the collection guard,
    // and the ordinary monitor has no such guard to drop — saying so here beats letting
    // the flag sit there doing nothing while its name promises something changed.
    if args.assume_empty && !args.calibrate && !args.collect && !collect_named {
        return Err(
            "--assume-empty 只对 --calibrate / --collect 有意义：普通监控模式采基线本来就不验静止。"
                .into(),
        );
    }
    if baseline_run(&args) {
        // A collection run that was not given a wait gets the ten seconds that make the
        // window worth storing; `--collect --warmup-s 0` stays instant, and the monitor never
        // waits unless it is asked. It is also `--calibrate` with a deadline: whatever it
        // stores is read by every run that follows, so the level is collected only while the
        // room reads at rest, and a room that never settles says so instead of storing
        // whatever happened to drift by.
        if !warmup_named {
            args.warmup_s = 10.0;
        }
        // A `--duration` shorter than the collection it has to cover would end the run inside
        // the silence, and the run would then report a window too short — a wrong-sounding
        // reason for what is really two clocks fighting. Say which knob to drop instead.
        if args.duration_s > 0.0 && args.duration_s < args.warmup_s + args.collect_s + 2.0 {
            return Err(format!(
                "--duration {:.0} 比它要装的采集窗口（静默 {:.0} + 采集 {:.0}）还短；\
                 去掉 --duration，或把它调到 >= {:.0}",
                args.duration_s,
                args.warmup_s,
                args.collect_s,
                args.warmup_s + args.collect_s + 2.0
            ));
        }
        args.calibrate = true;
    }
    // The verdict this run answers with, now that every option has had its say: presence
    // unless the operator asked for the other one, either by name or by configuring it.
    if !verdict_named {
        args.presence_only = !motion_named;
    }
    Ok(args)
}

/// How many at-rest evaluations a collection window holds, which is the count the room's
/// resting level is frozen from in that mode.
///
/// The budget is **nine tenths** of the window, not all of it. A window does not deliver its
/// first evaluation the instant it opens — the ring fills, and the auto grid may retune once,
/// which restarts the window and the calibration with it. A budget that spent the entire
/// window could then only ever end at "凑到 112 / 120": the run would exit 3 for a reason
/// built into its own arithmetic rather than for a room that never settled.
///
/// The shipped floor is [`detect::PRESENCE_CALIBRATION_TICKS`]: below that the q25 is too
/// thin to defend, so a shorter window keeps the floor and simply ends early.
fn baseline_presence_ticks(collect_s: f64, eval_ms: u32) -> usize {
    if collect_s <= 0.0 || eval_ms == 0 {
        return detect::PRESENCE_CALIBRATION_TICKS;
    }
    let span = (collect_s * 1000.0 / eval_ms as f64 * 0.9).floor();
    let budget = span.min(16_384.0) as usize;
    budget.max(detect::PRESENCE_CALIBRATION_TICKS)
}

/// Whether this run exists to measure the room and stop — a mode the operator asks for by
/// name (`--collect`, or a `--collect-s <sec>` window), never because the tool was run. An
/// argument-free run is the monitor. `--list` watches the wire instead of the room, so it is
/// never a collection run whatever the timing options say.
fn baseline_run(args: &Args) -> bool {
    args.collect && !args.list
}

fn parse_usize(key: &str, raw: &str) -> Result<usize, String> {
    raw.parse().map_err(|e| format!("{key}: {e}"))
}

/// A datagram plus the peer that sent it.
struct Datagram {
    bytes: Vec<u8>,
    peer: IpAddr,
    received: Instant,
}

/// What `--list` remembers about one (peer, frame kind) pair: the arrival record that
/// answers "how fast is this thing really arriving, and in what shape" without running
/// a detector, which is the only reason the option exists. Gaps are bucketed with the
/// same edges on **both** clocks — host arrival and device RX — because on a starving
/// link the shape (a burst, then ten seconds of nothing) is the diagnosis and a bare
/// average hides it, and because only comparing the two says who made the burst.
#[derive(Default)]
struct ListStat {
    count: u64,
    reported_count: u64,
    reported_distinct: u64,
    mac: [u8; 6],
    first: Option<Instant>,
    last: Option<Instant>,
    fastest: Option<f64>,
    slowest: Option<f64>,
    gaps: [u64; 6],
    seq_first: u32,
    seq_last: u32,
    seq_gaps: u64,
    ts_distinct: u64,
    ts_backwards: u64,
    ts_last: u32,
    /// Gaps measured on the **device** clock — the clock the slot grid is built
    /// on, and therefore the only one that can say whether a clump existed before
    /// the frame was queued for delivery. Clumping the host histogram alone shows
    /// is made by the link (aggregation, NIC coalescing, station power save) and
    /// costs nothing but latency; clumping in this histogram was already there in
    /// the air, and no amount of network tuning will fill those slots.
    dev_gaps: [u64; 6],
    /// Frames whose payload is byte for byte the previous frame's. A fresh
    /// resample always carries the receiver's own noise in every tone, so an exact
    /// repeat is the same 802.11 frame heard again — a MAC retransmission that the
    /// sniffer counted as another measurement of the room.
    dup_payload: u64,
    /// ... of those, the ones stamped within 2 ms of the original: a
    /// retransmission follows SIFS + ACK, a resample follows the sender's clock.
    dup_close: u64,
    last_payload: Vec<u8>,
}

impl ListStat {
    /// Fold one datagram in, returning the seconds since the previous arrival.
    fn observe(&mut self, frame: &Frame, now: Instant) -> Option<f64> {
        let h = &frame.header;
        let seq_delta = h.sequence.wrapping_sub(self.seq_last) as i32;
        let ts_delta = h.timestamp_us.wrapping_sub(self.ts_last) as i32;
        if self.count == 0 {
            self.mac = h.source_mac;
            self.seq_first = h.sequence;
            self.seq_last = h.sequence;
            self.ts_last = h.timestamp_us;
            self.ts_distinct = 1;
        } else {
            if seq_delta > 0 {
                self.seq_gaps += (seq_delta - 1) as u64;
                self.seq_last = h.sequence;
            }
            if ts_delta < 0 {
                self.ts_backwards += 1;
            } else {
                if ts_delta > 0 {
                    self.ts_distinct += 1;
                }
                self.dev_gaps[source::ts_gap_bucket(ts_delta as u64)] += 1;
                if !frame.payload.is_empty() && frame.payload == self.last_payload {
                    self.dup_payload += 1;
                    if ts_delta < 2_000 {
                        self.dup_close += 1;
                    }
                }
                self.ts_last = h.timestamp_us;
            }
        }
        if self.count == 0 || ts_delta >= 0 {
            self.last_payload.clone_from(&frame.payload);
        }
        self.count += 1;

        let waited = self.last.map(|at| now.duration_since(at).as_secs_f64());
        if let Some(seconds) = waited {
            self.gaps[source::ts_gap_bucket((seconds * 1e6) as u64)] += 1;
            self.fastest = Some(self.fastest.map_or(seconds, |f| f.min(seconds)));
            self.slowest = Some(self.slowest.map_or(seconds, |s| s.max(seconds)));
        }
        self.first.get_or_insert(now);
        self.last = Some(now);
        waited
    }
}

/// Receive on a dedicated thread so the evaluation cadence never depends on
/// socket timing, and the socket never blocks on a slow console write.
///
/// The channel is bounded: if the consumer falls behind, frames are dropped and
/// counted instead of queued without limit. That is the same trade the firmware's
/// TX task makes, and a stale CSI frame is worth nothing here.
fn spawn_reader(
    bind: &str,
    port: u16,
    only_peer: Option<IpAddr>,
    dropped: Arc<AtomicU64>,
) -> std::io::Result<mpsc::Receiver<Datagram>> {
    let socket = UdpSocket::bind((bind, port))?;
    socket.set_read_timeout(Some(Duration::from_millis(400)))?;
    let (tx, rx) = mpsc::sync_channel::<Datagram>(512);
    thread::Builder::new()
        .name("csi-rx".into())
        .spawn(move || {
            // A guard byte detects datagrams truncated by Unix recv_from.
            let mut buf = [0u8; csiu::MAX_DATAGRAM_LEN + 1];
            loop {
                match socket.recv_from(&mut buf) {
                    Ok((0, _)) => continue,
                    Ok((n, peer)) => {
                        if n > csiu::MAX_DATAGRAM_LEN
                            || only_peer.is_some_and(|ip| ip != peer.ip())
                        {
                            continue;
                        }
                        let received = Instant::now();
                        let datagram = Datagram {
                            bytes: buf[..n].to_vec(),
                            peer: peer.ip(),
                            received,
                        };
                        match tx.try_send(datagram) {
                            Ok(()) => {}
                            Err(mpsc::TrySendError::Full(_)) => {
                                dropped.fetch_add(1, Ordering::Relaxed);
                            }
                            Err(mpsc::TrySendError::Disconnected(_)) => break,
                        }
                    }
                    Err(ref err)
                        if matches!(
                            err.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                                | io::ErrorKind::Interrupted | io::ErrorKind::ConnectionReset
                        ) || (cfg!(windows) && err.raw_os_error() == Some(10040)) =>
                    {
                        continue;
                    }
                    Err(err) => {
                        eprintln!("[rx] recv_from failed: {err}");
                        break;
                    }
                }
            }
        })?;
    Ok(rx)
}

/// Host verdict counters, kept per source so one noisy peer cannot dilute
/// another peer's numbers.
#[derive(Debug, Default)]
struct Tally {
    host_scored: u64,
    /// Ticks the host scored on evidence too thin to trust (sparse window or
    /// floor threshold): shown, never counted with the rest.
    low_confidence: u64,
}

/// Startup rate for `--pps auto`. The demo firmware drives CSI with a router ping
/// and measures ~20 Hz on real hardware, so the grid is right often enough to
/// produce verdicts immediately, and retuned from the stream within a few seconds.
const AUTO_START_PPS: u32 = 20;
/// A rate measurement the grid may be retuned on. Both floors exist because
/// `effective_pps` is a ratio over a timestamp span: with a handful of frames or a
/// sub-second span it is dominated by jitter, and retuning on that would reset the
/// detector for nothing.
const RATE_MIN_FRAMES: u64 = 60;
const RATE_MIN_SPAN_US: u64 = 3_000_000;
/// How long the stream must hold a different rate before the grid is retuned again
/// after the first tuning. Every retune restarts the slot-counted window, so tuning
/// on a momentary burst would leave the run scoring nothing; 30 s is long enough that
/// a person walking (which is what raises this device's rate) counts as sustained and
/// a door slamming does not.
const RETUNE_MIN_SPAN_US: u64 = 30_000_000;
/// Cap on retunes. Past this the stream is not steady, and the operator has to pin
/// `--pps` rather than have the tool rebuild the detector every half minute.
const RETUNE_MAX: u32 = 3;
/// Ticks measured **under the scoring floor** before the measurement may justify a
/// retune. One such tick is a hiccup any link produces — a stall that clears the ring, a
/// burst of duplicates, the moment a rate changes — and a window is refilled from empty
/// after a start or a retune, so a single reading describes neither the link nor the
/// grid. A stretch of them does. At the default 250 ms tick this is 3 s; every repeat
/// tuning is also gated by [`RETUNE_MIN_SPAN_US`], so this floor mainly disciplines the
/// first one.
const OCC_MIN_TICKS: u64 = 12;
/// Relative error the current grid is allowed to have before it is worth losing
/// the window and the calibration to rebuild it. Inside it — 20% inclusive, which
/// is what the retune message claims — the grid already measures the same physical
/// quantity, and 20% of a 15 Hz stream is 3 frames/s, well inside the jitter of a
/// ping-driven link.
const RATE_TOLERANCE: f64 = 0.20;
/// Search bound for a grid: nothing on this link is sampled faster, and a grid far
/// above the sample rate only manufactures dropped frames.
///
/// It has to sit at or above the rate the shipped weights were trained at (100 pps),
/// because the auto search walks *downwards* from this cap: while the bound was 60, no
/// `--pps auto` run could reach the grid the fusion was fitted on no matter what the
/// link did, and the tool then reported that mismatch as a warning on every summary —
/// a warning its own constant made unavoidable. The V5 board streams 100.1 pps, so 100
/// is simultaneously the trained rate, the measured rate, and the bound.
const RATE_MAX_PPS: u32 = 100;
/// Worst-window occupancy the auto-rate settles for, as the 10th percentile of
/// sliding windows rather than the mean: an average of 91% with a fifth of the
/// windows under the floor is what an operator experiences as "the verdict stops
/// every few seconds", which is the exact complaint this rule exists to remove.
///
/// It sits well above the 70% scoring floor on purpose. On the measured link a
/// 12 pps grid averages 84% and dips to 78%, which clears the floor and still
/// flickered; 8 pps holds 92% in the same dips. A target just above the floor
/// re-tunes to a grid that fails almost immediately.
const RATE_TARGET_OCCUPANCY: f64 = 0.85;

/// What the next report owes the operator.
#[derive(Debug, PartialEq, Eq)]
enum Report {
    /// The room cannot answer, or this is the first block of the run or its closing one:
    /// this is where the tool says what is missing, and the last thing it prints until
    /// either the room can answer again or the reason for not answering changes.
    Full,
    /// The room is answering — the verdict lines are that report — or nothing has moved
    /// since the block already on screen.
    Silent,
}

/// Decide that from the state the last block reported (`None` before the first one), the
/// state now, and whether the room can answer.
///
/// The rule is the operator's own, in their words: 有 CSI 就判定输出，没有就提示一下然后
/// 停止输出. While the room answers, the verdict lines are the output and a periodic block
/// only competes with them; when it cannot, one block explains why and repeating it at any
/// cadence would be the noise this replaced. So a block is owed by the *first* report, by
/// a room that stops being able to answer, and by a reason for not answering that has
/// changed — nothing else. There is deliberately no heartbeat: an hour of silence means an
/// hour of dead link, which is the truth, and the CSV keeps recording it either way.
fn summary_report(printed: Option<&str>, current: &str, stuck: bool) -> Report {
    let Some(seen) = printed else {
        return Report::Full;
    };
    if stuck && seen != current {
        Report::Full
    } else {
        Report::Silent
    }
}
/// Bucket midpoints and upper edges matching `source::Stats::ts_gaps`; bucket 5 is
/// open-ended.
const GAP_MID_US: [u64; 6] = [500, 3_000, 10_000, 30_000, 75_000, 150_000];
const GAP_EDGE_US: [u64; 5] = [1_000, 5_000, 20_000, 50_000, 100_000];
/// A gap of at least this is taken to separate two arrival *events* rather than to
/// carry another packet of the same one. The V5 board forwards the driver buffer in
/// batches — 3.9 packets 5-20 ms apart, then ~159 ms of silence — so the events are
/// what the link actually delivers; the packets are that many readings of one event.
/// Bucket 4 of the histogram is the first whose whole range is above this edge.
const CLUSTER_GAP_EDGE_US: u64 = GAP_EDGE_US[3];

/// Scored ticks needed to cover `ms` of confirmation at the configured cadence.
///
/// The state machine counts evaluations, not milliseconds, so a faster report
/// cadence shortens the window silently: at `--eval-ms 100` the shipped 2-in/3-out would be
/// 200 ms of confirmation rather than the 500 ms an operator asked for with `--hold-ms`.
/// Converting here keeps the promise an operator can state — "the host needs one
/// second of motion" — whatever the cadence, which is what makes a faster cadence
/// usable at all: the verdict arrives sooner without the hysteresis shrinking.
fn hits_for(ms: u32, eval_ms: u32) -> u32 {
    ((ms as f64 / eval_ms.max(1) as f64).ceil() as u32).max(1)
}

/// How many windows of agreement below the release band presence wants before it says 无人,
/// when the operator did not name a duration. Entry costs one window, release costs this.
const PRESENCE_RELEASE_WINDOWS: u32 = 1;

/// Presence's confirm/release counts, in ticks.
///
/// A named duration is that duration read at this run's cadence: three seconds of
/// confirmation is twelve ticks at 250 ms and thirty at 100 ms.
///
/// Unnamed is **sized to the window the verdict is measured over** — one window of evidence for either transition,
/// floored at the shipped counts. The
/// shipped pair (2 in / 5 out, half a second and 1.25) was fitted to a one-second window, and
/// the level it compares is an average over that window; a verdict allowed to change in half a
/// second about a room described over four or twelve seconds is reporting which frames happened
/// to arrive. That is the failure this whole thread is about, so the bare run gets the safe
/// reading and naming a duration still means exactly the duration named.
fn presence_ticks(
    hold_ms: Option<u32>,
    release_ms: Option<u32>,
    eval_ms: u32,
    window_ms: u32,
) -> (u32, u32) {
    let sized = |windows: u32, shipped: u32| {
        hits_for(window_ms.saturating_mul(windows), eval_ms).max(shipped)
    };
    (
        hold_ms
            .map(|ms| hits_for(ms, eval_ms))
            .unwrap_or_else(|| sized(1, detect::PRESENCE_ENTER_TICKS)),
        release_ms
            .map(|ms| hits_for(ms, eval_ms))
            .unwrap_or_else(|| sized(PRESENCE_RELEASE_WINDOWS, detect::PRESENCE_RELEASE_TICKS)),
    )
}

/// What a grid away from 100 pps costs, in one line.
///
/// The fusion weights were fitted where lag = 1 slot meant 10 ms; on any other grid the same
/// slot counts describe a different physical quantity, so verdict *changes* carry across and
/// absolute probabilities do not. The run that lets the grid find itself (`--pps auto`, the
/// default) must not say this about the rate it started guessing at — it says it once the grid
/// has stated the rate it picked, next to the retune that changed it.
fn weights_note(pps: u32) -> String {
    format!(
        "[warn] 栅格按 {} pps 打分，而融合权重是在 100 pps（lag=1 槽 = 10 ms）下训练的：\
         换了栅格只能比判定的变化，不能比绝对概率，直到权重按这个速率重训。",
        pps
    )
}

/// Cap on the reconstructed timeline: a long run yields hundreds of thousands of
/// gaps, and a few thousand characterise the arrival shape.
const RATE_MAX_GAPS: usize = 4_000;

/// Representative arrival timestamps implied by the gap histogram.
///
/// The histogram records the gaps but not the order they arrived in; see the
/// reconstruction inside for why it is spread evenly rather than sorted or shuffled.
/// The same input always produces the same timeline.
fn arrival_timeline(gaps: &[u64; 6], samples: u64, span_us: u64) -> Vec<u64> {
    let total_gaps: u64 = gaps.iter().sum();
    if samples < 2 || span_us == 0 || total_gaps == 0 {
        return Vec::new();
    }
    let scale = (total_gaps as f64 / RATE_MAX_GAPS as f64).max(1.0);
    // Bucket midpoints stand in for the gaps, except for the bucket holding the
    // measured mean: an even 45/s stream (22 ms gaps, reported in the 20-50 bucket)
    // would otherwise replay at 30 ms and look bursty when it is not.
    let mean_gap = (span_us / samples.max(2)).max(1);
    let mean_bucket = GAP_EDGE_US
        .iter()
        .position(|edge| mean_gap < *edge)
        .unwrap_or(5);
    let mut steps: Vec<u64> = Vec::new();
    for (bucket, count) in gaps.iter().enumerate() {
        if *count == 0 {
            continue;
        }
        let step = if bucket == mean_bucket {
            mean_gap
        } else {
            GAP_MID_US[bucket]
        };
        let take = (*count as f64 / scale).round().max(1.0) as usize;
        steps.extend((0..take).map(|_| step));
    }
    // Midpoints describe the *shape* only; the measured mean gap is exact. The
    // open-ended top bucket makes the naive sum shorter than the run it came from —
    // the V5 probe reconstructed 3.84 s for a 4.95 s span — and that missing tail is
    // a stretch of slots no sample can ever fill, which depressed every grid's
    // occupancy by some 20 points and pushed the choice onto the slowest grid
    // available. Scale the reconstruction onto the measured span so the one exact
    // number in the measurement is the one the estimate honours.
    let reconstructed: u128 = steps.iter().map(|step| u128::from(*step)).sum();
    if reconstructed > 0 {
        for step in &mut steps {
            *step = ((*step as u128 * span_us as u128 / reconstructed) as u64).max(1);
        }
    }
    // The histogram carries no arrival order, so gaps are spread through the timeline
    // by a low-discrepancy (golden-ratio) sequence — the least-assumption
    // reconstruction. Sorting would pack every long gap into one artificial outage;
    // shuffling would dissolve the bursts into Poisson noise and promise a window
    // fullness that bursts never deliver. Spreading them evenly is what a link that
    // batches samples and then goes quiet actually does.
    steps.sort_unstable();
    let len = steps.len();
    const GOLDEN_RATIO_CONVERSE: f64 = 0.618_033_988_749_894_9;
    let mut order = vec![0u64; len];
    let mut taken = vec![false; len];
    for (rank, step) in steps.into_iter().enumerate() {
        let mut slot = ((rank as f64 + 0.5) * GOLDEN_RATIO_CONVERSE % 1.0 * len as f64) as usize;
        while taken[slot] {
            slot = (slot + 1) % len;
        }
        taken[slot] = true;
        order[slot] = step;
    }
    let mut stamps = Vec::with_capacity(len + 1);
    let mut t = 0u64;
    stamps.push(t);
    for step in order {
        t = t.saturating_add(step).min(span_us);
        stamps.push(t);
    }
    stamps
}

/// Window occupancy a `pps` grid reaches on those arrivals, as
/// `(mean, 10th percentile)` over sliding windows of `window_ms`.
///
/// The rate alone cannot answer this, and it is what the scoring floor depends on:
/// 24 samples/s spread evenly fill a 20 pps grid completely, while the same 24/s
/// arriving as four samples 10 ms apart followed by 90 ms of silence fills barely
/// half of it, because those four collide in one slot and three are dropped as
/// excess. That is how a 24 pps grid on a 24 pps stream never once scored.
fn window_occupancy(stamps: &[u64], span_us: u64, pps: u32, window_ms: u32) -> (f64, f64) {
    if pps == 0 || stamps.len() < 2 || span_us == 0 {
        return (0.0, 0.0);
    }
    let slot_us = (1_000_000 + u64::from(pps) / 2) / u64::from(pps);
    if slot_us == 0 {
        return (0.0, 0.0);
    }
    let slots = (span_us / slot_us).saturating_add(1);
    let mut occupied: Vec<u64> = stamps.iter().map(|stamp| stamp / slot_us)
        .filter(|slot| *slot < slots).collect();
    occupied.sort_unstable();
    occupied.dedup();
    let width = (u64::from(window_ms) * 1000 / slot_us).clamp(1, slots);
    let starts = (slots - width) / 2 + 1;
    let checks = starts.min(RATE_MAX_GAPS as u64);
    let mut ratios = Vec::with_capacity(checks as usize);
    for index in 0..checks {
        let start = if checks > 1 {
            2 * (u128::from(index) * u128::from(starts - 1) / u128::from(checks - 1)) as u64
        } else {
            0
        };
        let first = occupied.partition_point(|slot| *slot < start);
        let end = occupied.partition_point(|slot| *slot < start + width);
        ratios.push((end - first) as f64 / width as f64);
    }
    ratios.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mean = ratios.iter().sum::<f64>() / ratios.len() as f64;
    let worst = ratios[((ratios.len() as f64 * 0.10) as usize).min(ratios.len() - 1)];
    (mean, worst)
}

/// First histogram bucket holding only gaps of at least `edge_us`, i.e. the first
/// bucket that counts as an arrival boundary.
const fn first_cluster_bucket(edge_us: u64) -> usize {
    let mut i = 0;
    while i < GAP_EDGE_US.len() {
        if GAP_EDGE_US[i] >= edge_us {
            return i + 1;
        }
        i += 1;
    }
    GAP_EDGE_US.len()
}
const CLUSTER_BUCKET: usize = first_cluster_bucket(CLUSTER_GAP_EDGE_US);

/// Rate of arrival *events* and the packets each event delivers, or `None` when the
/// stream is not bursty and packets already are events.
///
/// This is the quantity a slot grid has to be built on. A slot can only be filled by
/// an event, so a grid finer than the inter-event period leaves slots that no packet
/// can reach, and the mean occupancy of such a grid is capped at `slot_us /
/// event_us` — 90% for the 7 pps grid the V5 board settled on, whose events arrive
/// every 159 ms. That ceiling comes from the link, not from the occupancy estimate,
/// and the bars the tick is judged against (`MIN_OCCUPANCY` 70%, `CONFIDENT_OCCUPANCY`
/// 85%) sit at and above it: 85% of 12 slots is 11 slots, i.e. 92%. Hence 47 of 63
/// steady-state ticks on the real device were flagged 低置信 on a grid that was
/// otherwise working — the bar was asking for samples the firmware never sends.
///
/// `None` in two cases, both seen on real streams: a handful of long gaps is jitter
/// rather than batching, and a stream whose every gap is long (an even 10 Hz link)
/// has as many events as packets, so capping on it would slow a stream that fills its
/// window perfectly.
fn arrival_clusters(gaps: &[u64; 6], samples: u64, span_us: u64) -> Option<(f64, f64)> {
    if samples < 2 || span_us == 0 {
        return None;
    }
    let events = 1 + gaps[CLUSTER_BUCKET..].iter().sum::<u64>();
    if events < 4 || events * 2 > samples {
        return None;
    }
    Some((
        events as f64 * 1_000_000.0 / span_us as f64,
        samples as f64 / events as f64,
    ))
}

/// What `--pps auto` decided to change the grid to, and what that grid promises.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Retune {
    pps: u32,
    window_ms: u32,
    worst: f64,
    /// Arrival-event rate the grid was capped at, and the packets per event.
    /// `None` when the stream delivers one packet per event.
    clusters: Option<(f64, f64)>,
    /// Whether the ring's *measured* window occupancy demanded this move. Such a
    /// retune is allowed to lower the grid (see [`retarget_to_rate`]): a grid can match
    /// the stream's rate exactly and still be too fine for the link to fill, and the
    /// arrival reconstruction that chose it cannot see that on its own.
    starved: bool,
}

/// `Some(retune)` when the stream has said something reliable about its own shape
/// and the grid no longer serves it. Pure, so the floors, the tolerance and the
/// occupancy estimate are testable without a socket.
///
/// Two independent reasons to move: the grid no longer measures the stream's rate
/// (`RATE_TOLERANCE`), or the grid's windows cannot stay full enough to score
/// (`RATE_TARGET_OCCUPANCY`). The second is the one that mattered on real hardware,
/// where the first alone moved the grid *towards* the packet rate and made the
/// starved window worse.
///
/// The search is bounded by the rate of arrival *events* rather than of packets, so a
/// batching link is never given a grid whose slots it cannot physically reach — see
/// [`arrival_clusters`].
///
/// `measured_worst` is the lowest window occupancy the ring has actually reported on
/// the current grid since it was set (`None` until one has been measured). Where the
/// reconstruction above predicts a full window and the ring says otherwise, the ring
/// wins: below [`detect::MIN_OCCUPANCY`] most ticks cannot be judged at all, and the
/// search is then capped at half the failing grid — coarsening only, and by a step big
/// enough to be worth losing the window for.
fn rate_retarget(
    gaps: &[u64; 6],
    samples: u64,
    span_us: u64,
    current_pps: u32,
    window_ms: u32,
    measured_worst: Option<f32>,
) -> Option<Retune> {
    if samples < RATE_MIN_FRAMES || span_us < RATE_MIN_SPAN_US {
        return None;
    }
    let measured = samples as f64 * 1_000_000.0 / span_us as f64;
    if !measured.is_finite() || measured < 1.0 {
        return None;
    }
    let stamps = arrival_timeline(gaps, samples, span_us);
    let clusters = arrival_clusters(gaps, samples, span_us);
    let scored = |pps: u32| -> Retune {
        // Whatever grid is chosen, the window must stay long enough for both
        // features to have samples to count.
        let w = window_ms.max(detect::window_ms_for_slots(
            pps,
            detect::window_slots_without_slack(),
        ));
        let (_mean, worst) = window_occupancy(&stamps, span_us, pps, w);
        Retune {
            pps,
            window_ms: w,
            worst,
            clusters,
            starved: false,
        }
    };
    let current = scored(current_pps);
    let rate_off = ((measured - current_pps as f64) / current_pps as f64).abs() > RATE_TOLERANCE;
    // Measured starvation is a third, independent reason to move, and the only one that
    // can fire when the arrival shape says the current grid is perfect. The
    // reconstruction replays the gap histogram as an evenly spread stream, so it reports
    // a slot filled whenever any sample could reach it; the ring has to *hold* a valid
    // sample in that slot, which is a stricter question and the one the 低置信 column
    // has been answering on its own.
    let starved = measured_worst.is_some_and(|worst| worst < detect::MIN_OCCUPANCY);
    if !rate_off && current.worst >= RATE_TARGET_OCCUPANCY && !starved {
        return None;
    }
    // Fastest grid whose worst window clears the target, searched downwards from a
    // cap; where the target is unreachable, degrade to the best available grid rather
    // than keeping one that cannot score.
    //
    // The cap is the arrival-event rate where there is batching, and the sample rate
    // where there is not. It is not a preference: a slot boundary that falls inside
    // an inter-event gap cannot be filled by any packet, so above the event cadence
    // the occupancy the tick is judged against is unreachable however good the link
    // is — the 7 pps grid this rule replaced averaged 90% against an 85%-of-12-slots
    // confidence bar, which is 11 slots, and spent most ticks flagged 低置信.
    //
    // Measured starvation never comes here with a finer grid in hand: coarsening is the
    // only direction that fills a slot, and the failing grid is by construction the
    // fastest one the prediction approves, so approving it again is not an option. Half
    // is then the honest step, and nothing cleverer — this window still describes mostly
    // the regime being abandoned, and its handful of transition gaps are read by the
    // cluster estimate as a batching link running at a fraction of a Hz, which once sized
    // a 12 s window off a two-second lull. The measurement only proves the slots are too
    // fine, so coarsen by half and let the walk continue under `RETUNE_MAX` if the next
    // window, which will describe the new regime, still disagrees. The step this link
    // actually needed was of this size: 12 pps at a measured worst of 78% recovered to
    // 92% at 8 pps.
    let cap = if starved {
        current_pps.div_ceil(2).max(1)
    } else {
        clusters
            .map(|(rate, _)| rate.floor() as u32)
            .unwrap_or(measured.round() as u32)
            .clamp(1, RATE_MAX_PPS)
    };
    let mut pass = None;
    let mut fallback = current;
    for pps in (1..=cap).rev() {
        let candidate = scored(pps);
        if candidate.worst >= RATE_TARGET_OCCUPANCY {
            pass = Some(candidate);
            break;
        }
        if candidate.worst > fallback.worst {
            fallback = candidate;
        }
    }
    let best = Retune {
        starved,
        ..pass.unwrap_or(fallback)
    };
    (best.pps != current_pps).then_some(best)
}

/// Retune one source to the shape its own stream reports. Returns the line the
/// operator should see, or `None` while the stream has said nothing reliable yet.
///
/// The first tuning reads the whole stream. A later one reads only the arrivals since
/// the previous tuning: measured cumulatively, the rate always includes the grid it is
/// meant to correct, so it drifts towards that grid and can never leave it. A repeat
/// also has to be sustained (`RETUNE_MIN_SPAN_US`), may only raise the grid — unless the
/// window's measured occupancy has fallen under the scoring floor, which only coarser
/// slots can fix — and stops at `RETUNE_MAX`. Those limits exist because a retune
/// restarts the slot-counted window — a run must not rebuild its detector every time
/// somebody walks past and the device starts reporting faster.
///
/// A free function rather than an `App` method: the caller already holds the
/// source's mutable borrow, which an `&mut self` call would collide with.
fn retarget_to_rate(source: &mut Source) -> Option<String> {
    if source.stats.retargets >= RETUNE_MAX {
        return None;
    }
    let repeat = source.stats.retargets > 0;
    let (span_us, samples, gaps) = source.stats.rate_window()?;
    if repeat && span_us < RETUNE_MIN_SPAN_US {
        return None;
    }
    // The packet and sample rates of the span being judged, read before the retune
    // re-baselines them.
    let arriving = source.stats.rate_window_arrival_pps();
    let measured = source.stats.rate_window_pps();
    let grid = source.det.config().target_pps;
    let window_ms = source.det.config().window_ms;
    // The worst window occupancy the ring has measured on this grid, which is the one
    // quantity the grid choice promises and never checks. Only a sustained shortfall is
    // passed on: one tick under the floor is a hiccup, not a mis-sized grid.
    let measured_worst = source
        .stats
        .occupancy_window()
        .filter(|_| source.stats.occ_starved >= OCC_MIN_TICKS)
        .map(|(_mean, worst)| worst);
    // Mean and worst together, read before the retune clears them: the message has to
    // quote the measurement that motivated the move, not the one that follows it.
    let occ_before = source.stats.occupancy_window();
    // Distinct samples and the gap histogram, not the packet rate: on a link that
    // forwards bursts, the packet rate is the one number that points the grid in the
    // wrong direction.
    let retune = rate_retarget(&gaps, samples, span_us, grid, window_ms, measured_worst)?;
    // A repeat raises the grid or leaves it alone. Lowering it would rebuild the
    // detector to serve a lull, and a grid momentarily ahead of the stream only costs
    // occupancy, which the 低置信 column already reports; a grid behind it silently
    // discards frames — 59% of them on the V5 board, where a grid tuned while the room
    // was empty met the 90 pps the device delivers once someone is walking, and once
    // was the most it was ever allowed to notice.
    //
    // Measured starvation is the exception, and the two failures are not symmetric: a
    // lull ends by itself, while a grid finer than the link can fill scores nothing for
    // as long as it is kept.
    if repeat && retune.pps <= grid && !retune.starved {
        return None;
    }
    let slots = source.retarget(retune.pps);
    // Everything collected before this moment was measured on the abandoned grid: it stays
    // in the history, but the baseline the room file gets must be a quantile of one
    // distribution, not of two grids' worth of levels averaged together.
    source.det.note_grid_change();
    let applied_ms = source.det.config().window_ms;
    // The grid being abandoned, measured on the same timeline the choice used.
    let stamps = arrival_timeline(&gaps, samples, span_us);
    let (_grid_mean, grid_worst) = window_occupancy(&stamps, span_us, grid, window_ms);
    // Name the rule that fired. On a fast even stream the old grid filled its window
    // perfectly and only the rate was wrong, and "最差只填到 100%，低于门槛 85%" is
    // not a reason for anything. The order matters: where the reconstruction already
    // shows a starved grid, that is the reason, and crediting the measurement with a
    // move the prediction would have made anyway misstates which evidence was acted on.
    let reason = if grid_worst < RATE_TARGET_OCCUPANCY {
        format!(
            "栅格 {grid} pps 的窗口最差只填到 {:.0}%，低于判分门槛 {:.0}%",
            grid_worst * 100.0,
            RATE_TARGET_OCCUPANCY * 100.0
        )
    } else if retune.starved {
        // The prediction said this grid could fill its window and the ring disagreed:
        // the histogram cannot see the frames that never became a valid sample. Worth
        // naming separately, because the fix it points at is the opposite of the one
        // the rate suggests — coarsen the slots, do not chase the packet rate.
        format!(
            "栅格 {grid} pps 上窗口实测最差只填到 {:.0}%（低于判分线 {:.0}%），而到达形状认为栅格填得满——栅格比这条链路填得满的更细",
            measured_worst.unwrap_or(0.0) * 100.0,
            detect::MIN_OCCUPANCY * 100.0
        )
    } else {
        format!(
            "与实测采样速率相差 {:.0}%（窗口本身填得满）",
            100.0 * (measured - grid as f64).abs() / grid.max(1) as f64
        )
    };
    // State honestly whether the new grid actually clears the target. Reporting
    // "预测最差窗口占用 75%" next to "低于判分门槛 85%" as if it were a fix is how the
    // fallback branch lied on the real device, where no grid cleared the target and
    // the slowest available one was taken.
    let promise = if retune.worst >= RATE_TARGET_OCCUPANCY {
        format!("预测最差窗口占用 {:.0}%", retune.worst * 100.0)
    } else {
        format!(
            "没有栅格能达到 {:.0}%，已取其中最好的：预测最差窗口占用 {:.0}%（把 --window-ms 加大或接受判决间隔变长）",
            RATE_TARGET_OCCUPANCY * 100.0,
            retune.worst * 100.0
        )
    };
    // Quote the abandoned grid's own measurement next to the new grid's prediction.
    // The prediction is a reconstruction of a gap histogram and can only ever be as
    // good as that histogram; the measurement is what the window really held. Printed
    // side by side, an operator can tell a promise from a fact — which is what was
    // missing while a "预测最差窗口占用 100%" ran at a measured 82%.
    let promise = match occ_before {
        Some((mean, worst)) => format!(
            "{promise}；被放弃的栅格实测均 {:.0}%/最差 {:.0}%",
            mean * 100.0,
            worst * 100.0
        ),
        None => promise,
    };
    // Say what the link actually delivers, not just the packet count: the grid now
    // sits at the event cadence, which is below the packet rate on a batching link,
    // and an operator comparing 6 pps with the 25 pps in the tick line needs to be
    // told those 25 packets arrive as 6 events of 4 or the grid looks like a bug.
    let shape = match retune.clusters {
        Some((rate, per)) => format!(
            "包 {arriving:.1} pps · 到达簇 {:.1} 簇/秒，{:.1} 样本/簇",
            rate, per
        ),
        None => format!("包 {arriving:.1} pps 逐个到达"),
    };
    // Whether this retune kept the room's threshold. The jitter threshold is a
    // wall-clock quantity and survives (see `Detector::carry_calibration_from`); the
    // ratio pair does not, and saying so here is the difference between a retune the
    // operator can ignore and one that silently reset the run.
    let carry = if source.det.calibrated_to_room() {
        "jitter 阈值与标定沿用本房间已接受的结果"
    } else {
        "窗口与标定重新开始"
    };
    Some(format!(
        "[rate] {} 采样 {:.1} pps（{shape}）：{reason} → 栅格重设为 {pps} pps，\
         窗口 {applied_ms} ms（{slots} 槽），{promise}；{carry}。\
         第 {tunings} 次调栅（最多 {RETUNE_MAX} 次，之后栅格不再变动），\
         需要锁定就显式传 --pps {pps} --window-ms {applied_ms}",
        mac_str(&source.mac),
        measured,
        pps = retune.pps,
        tunings = source.stats.retargets,
    ))
}

impl Tally {
    fn observe(&mut self, row: &Row) {
        let Some(eval) = row.eval.as_ref() else {
            return;
        };
        // A tick whose window was mostly empty, or whose threshold sat on the
        // empty-room floor while the reading still crossed it, is displayed but not
        // counted with the rest: what it describes is the link, not the room.
        if eval.low_confidence() {
            self.low_confidence += 1;
            return;
        }
        self.host_scored += 1;
    }
}

/// Everything the loop mutates, grouped so `handle` takes one argument.
/// Ticks of complete silence before the tool explains the silence itself.
///
/// `tick()` renders and records one line per *source*, and a source only exists once a
/// frame carrying its MAC has been parsed. A run pointed at the wrong address or port
/// therefore prints nothing for its whole duration and leaves a CSV holding only its
/// header — indistinguishable, while it runs, from a tool that hung, and
/// indistinguishable afterwards from a capture that worked and found nothing.
const NO_DATA_HINT_TICKS: u64 = 12;

/// Why a block of ticks produced no verdict, or `None` while there is still something
/// to wait for. The two silences need different answers: nothing arriving at all is an
/// address, port or link problem, whereas datagrams that never become a source mean the
/// port is right and the framing is not.
fn no_data_hint(
    ticks: u64,
    eval_ms: u32,
    datagrams: u64,
    sources: usize,
    reason: Option<&str>,
) -> Option<String> {
    if sources > 0 || ticks < NO_DATA_HINT_TICKS {
        return None;
    }
    let seconds = ticks as f64 * eval_ms as f64 / 1000.0;
    Some(if datagrams == 0 {
        format!(
            "[warn] {seconds:.0}s 内一个数据报都没收到：屏幕不会有任何输出，CSV 也只会有表头。\
             检查固件的 CONFIG_CSI_TARGET_IP / CONFIG_CSI_TARGET_PORT(默认 5005)、\
             本机是否持有该地址（ip -4 addr）、以及网线/AP。"
        )
    } else {
        format!(
            "[warn] {seconds:.0}s 收到 {datagrams} 个数据报，但没有一个解析出信号源：{}\
             端口可能收到了别人的流量，或固件只在建链前期的报文。",
            reason
                .map(|text| format!("（最近原因：{text}）"))
                .unwrap_or_default()
        )
    })
}

struct App {
    args: Args,
    cfg: Config,
    sources: BTreeMap<[u8; 6], Source>,
    tallies: BTreeMap<[u8; 6], Tally>,
    parse_errs: HashMap<&'static str, u64>,
    csv: Option<LineWriter<File>>,
    dropped: Arc<AtomicU64>,
    list_stats: BTreeMap<(IpAddr, u8), ListStat>,
    /// Host clock used to stamp ADR-018 frames, which carry no device timestamp.
    boot: Instant,
    ticks: u64,
    datagrams: u64,
    /// The answer last put on screen per source, in the only form that earns a line
    /// (see [`verdict_key`]), and when it was put there. A scored tick prints when this
    /// moves. A blocked tick no longer clears it: the gap it opens used to make the next
    /// scored tick news even when it repeated the same words, which on a link whose window
    /// hovers over the occupancy bar meant verdict, refusal, verdict, refusal for the whole
    /// run. The words on screen are still true across a one-second gap, so only a gap long
    /// enough to make them stale earns a repeat (see [`verdict_is_news`]).
    verdict_shown: BTreeMap<[u8; 6], (VerdictKey, Instant)>,
    /// Whether each source's latest tick refused to score. This is the difference the
    /// operator asked to be told once and then left alone: CSI arriving and answering is
    /// reported by the verdict lines, and a room that cannot answer gets one block.
    blocked_now: BTreeMap<[u8; 6], bool>,
    /// The state the last summary block covered — the room's answer, the bar under it and
    /// the geometry it was measured on, and per source whether it is scoring at all.
    /// Counters (datagrams, evaluations, verdicts) are deliberately **not** in it: they
    /// climb on a healthy link, and a key that moves every report is a report that prints
    /// every five seconds forever, which is the noise this whole mechanism exists to kill.
    summary_state: Option<String>,
    /// The "nothing is arriving" hint is printed once per run, not once per tick.
    no_data_hinted: bool,
    /// The refusal family last shown per source, so one blocked tick explains itself
    /// and the next 500 identical ones do not fill the terminal. Cleared on a scored
    /// tick. Families, not causes: see [`blocked_family`]. Kept across scored ticks rather than
    /// cleared by them: on a link whose window straddles the occupancy bar the two states
    /// alternate several times a second, and a record that a scored tick wiped printed the
    /// refusal again on every one of them. See [`refusal_is_news`].
    blocked_shown: BTreeMap<[u8; 6], (&'static str, Instant)>,
    /// Summary notes already printed per source, so a note whose cause has not changed
    /// is not repeated on every `--summary-every`. The key carries the part of the cause
    /// worth re-announcing (a retuned grid, a fresh calibration rejection, a new stall),
    /// so a genuinely new situation still gets its one line.
    summary_notes: BTreeMap<[u8; 6], BTreeSet<String>>,
    /// The window-shape warning last printed per source, keyed on the **situation**: the grid
    /// in force and the window length it forced. Said once per situation — never keyed on a
    /// measured rate, which moves every tick and turned this note into the wall it replaced
    /// (see [`window_stretch_note`]).
    window_notes: BTreeMap<[u8; 6], (u32, u32)>,
    /// Room baselines read from `--room-file`, plus any this run measures. Written back
    /// the moment a baseline freezes rather than at exit: the run that measures it is
    /// usually the one that ends in Ctrl+C.
    profiles: room::Profiles,
    /// Sources whose baseline came from the file. Their profile is already on disk with
    /// the date it was measured, and re-writing it every start would make that date
    /// describe the restart instead of the measurement.
    room_injected: BTreeSet<[u8; 6]>,
    /// Sources whose stalled stream has already been told where its resting level came from.
    /// Re-armed by the next scored tick, so the next stall episode says it once again rather
    /// than once per run or four times a second.
    stall_hinted: BTreeSet<[u8; 6]>,
    /// Sources whose freshly measured baseline has already been written this run.
    room_written: BTreeSet<[u8; 6]>,
    /// Set after a failed write. The file is context for the next run, not an input to
    /// this run's verdicts, so a read-only flash is reported once and then left alone.
    room_failed: bool,
    /// Until when the start-up silence lasts: every datagram received before it passes is
    /// discarded, so the baseline describes the room and not the moment the tool attached
    /// (see [`Args::warmup_s`]). `None` once collecting, or when the warm-up is disabled.
    warmup_until: Option<Instant>,
    /// Datagrams discarded during that silence, so the closing report can tell "ignored on
    /// purpose" apart from "nothing arrived".
    warm_drops: u64,
    aged_drops: u64,
}

/// Whether a summary note is new for this source. `BTreeSet::insert` answers it directly:
/// a note that repeats with an unchanged cause tells the operator nothing they did not
/// already read in the previous summary.
fn note_is_new(notes: &mut BTreeMap<[u8; 6], BTreeSet<String>>, mac: [u8; 6], key: String) -> bool {
    notes.entry(mac).or_default().insert(key)
}

/// One line telling whoever is watching a collection run that it is still working.
///
/// A collection run is silent by design for its whole window: nothing it learns is worth a
/// line until the level freezes, and the first `--warmup-s` seconds throw every datagram away
/// without scoring it. On a terminal that is indistinguishable from a hang, and two collection
/// runs on the bench board were `Ctrl+C`'d for exactly that reason — ending with nothing
/// written and the operator re-running the room afterwards. So say once every ten seconds that
/// the run is alive, and how far the count has got: the count is the one number that separates
/// "the room is being measured" from "somebody keeps walking through it and the streak restarts
/// every time", and those two need very different actions.
fn collect_progress(
    elapsed_s: f64,
    warmup_total_s: f64,
    in_warmup: bool,
    devices: usize,
    // Datagrams actually heard this run, **including the ones the silence window
    // discarded on purpose** — "did the air deliver anything" is the question this
    // answers, and the warm-up drops count as an answer of "yes".
    heard: u64,
    collected: Option<(usize, usize)>,
) -> String {
    if in_warmup {
        return format!(
            "  [采集] 静默中 {elapsed_s:.0}/{warmup_total_s:.0} 秒 —— 这段时间的包全部丢弃，没有判定行是正常的"
        );
    }
    match collected {
        // Three states, not two. The first version called every empty count "没收到任何
        // 设备 CSI", which on the bench board sent an operator to check the firmware's
        // target IP while the run had already received 648 datagrams — during the silence
        // they are counted as received but no device is opened, and after it a device that
        // cannot fill its window scores nothing. Only the first of those three means
        // "nothing is arriving".
        None if heard == 0 => format!(
            "  [采集] 已跑 {elapsed_s:.0} 秒，还没收到任何设备 CSI：确认设备在广播、本机与它同网段"
        ),
        None if devices == 0 => format!(
            "  [采集] 已跑 {elapsed_s:.0} 秒，收到 {heard} 个数据报但一台设备都没认出来：\
             多半全落在静默期里丢掉了（那是按设计丢的），否则就是解析失败——往上翻有没有 magic/版本/载荷的报错"
        ),
        None => format!(
            "  [采集] 已跑 {elapsed_s:.0} 秒，{devices} 台设备都还没有一个**已判分**评估：\
             包到了但窗口填不满 70%（环刚起步头几秒是正常的，一直如此就是交付成簇，看下一轮报告里的逐字节重复）"
        ),
        Some((got, need)) => {
            let slowest = if devices > 1 {
                format!("（{devices} 台里最慢的一台）")
            } else {
                String::new()
            };
            format!(
                "  [采集] 空闲标准 {got}/{need}{slowest}：采到几个算几个，采集窗一到就自己出报告并\
                 退出（满 {need} 个会提前定下电平；少于 {} 个才判这次作废）",
                detect::PRESENCE_MIN_COLLECTED
            )
        }
    }
}

/// Snapshot of a source's presence baseline in the form the room file stores, or `None`
/// while it is still being collected.
fn room_profile(source: &Source) -> Option<room::Profile> {
    // Only a level that measured this room may be stored: the shipped placeholder stands in
    // for an answer, and a later run would load it as that room's resting level and print its
    // verdicts as measured ones.
    let presence_base = source.det.storable_presence_base()?;
    // A restored baseline has no samples of its own, and copying the value into every
    // distribution field would dress a number up that this run never measured.
    let (energy_q25, energy_median, energy_q95, energy_n) = source
        .det
        .presence_calibration_stats()
        .unwrap_or((presence_base, presence_base, presence_base, 0));
    let cfg = source.det.config();
    Some(room::Profile {
        presence_base,
        energy_n,
        energy_q25,
        energy_median,
        energy_q95,
        capture_channel: source.capture_channel().unwrap_or(0),
        grid_pps: cfg.target_pps,
        window_ms: cfg.window_ms,
        eval_ms: cfg.eval_ms,
        lag_slots: cfg.lag_slots,
        collected_at: room::now(),
    })
}

impl App {
    /// How far the presence baseline collection has got: the number of devices seen, and the
    /// count of the **slowest** one. The slowest is the one worth reporting, because the
    /// collection run ends on it — every other device finishing only means the room is
    /// understood for those emitters while this one still has no level to be judged against.
    fn presence_collection_progress(&self) -> (usize, Option<(usize, usize)>) {
        let mut slowest: Option<(usize, usize)> = None;
        for source in self.sources.values() {
            let progress = source.det.presence_calibration_progress();
            let replace = match slowest {
                None => true,
                Some((got, _)) => progress.0 < got,
            };
            if replace {
                slowest = Some(progress);
            }
        }
        (self.sources.len(), slowest)
    }

    fn handle(&mut self, datagram: Datagram) {
        if datagram.received.elapsed() > Duration::from_secs(1) {
            self.aged_drops += 1;
            return;
        }
        // The start-up silence discards data instead of scoring it. A frame admitted during
        // that stretch would land in the ring, in the grid's first rate estimate, and in the
        // baseline — so the level written to the room file would partly describe the moment
        // the tool attached rather than an ordinary second of this link.
        if let Some(until) = self.warmup_until {
            if datagram.received < until {
                self.warm_drops += 1;
                return;
            }
            self.warmup_until = None;
        }
        self.datagrams += 1;
        let mut frame = match Frame::parse(&datagram.bytes) {
            Ok(frame) => frame,
            Err(err) => {
                self.note_parse_error(err.label(), datagram.peer);
                return;
            }
        };

        // ADR-018 carries no MAC timestamp (its 20-byte header has no such field), so
        // its slot grid runs on the host arrival clock. That clock is monotonic and
        // `TsUnwrap` absorbs the u32 wrap exactly as it does for the device
        // counter, so no `backwards` events follow from this substitution.
        if csiu::is_adr018(&datagram.bytes) {
            frame.header.timestamp_us =
                datagram.received.saturating_duration_since(self.boot).as_micros() as u32;
        }

        if let Some(wanted) = self.args.only_mac {
            if frame.header.source_mac != wanted {
                return;
            }
        }

        let mac = frame.header.source_mac;
        if self.args.list {
            self.list_line(&frame, &datagram);
            return;
        }
        if !self.sources.contains_key(&mac)
            && (frame.header.kind != FrameKind::Raw || self.sources.len() >= self.args.max_sources)
        {
            return;
        }
        // A device seen for the first time this run is built already anchored when the
        // room file knows it: the alternative is spending the first
        // `PRESENCE_CALIBRATION_TICKS` in 校准中 on a level that was measured last week
        // and is sitting in a file next to the binary. `--calibrate` asks for a fresh
        // measurement, so it deliberately ignores what is on disk.
        if !self.sources.contains_key(&mac) {
            let mut fresh = Source::new(mac, self.cfg.clone());
            let saved = if self.args.calibrate {
                None
            } else {
                self.profiles.get(&mac).cloned()
            };
            if let Some(profile) = saved {
                if profile.capture_channel != 0 && frame.header.rx_channel != 0
                    && profile.capture_channel != frame.header.rx_channel
                {
                    eprintln!(
                        "[room] {} profile channel {} differs from receiver channel {}; measuring afresh",
                        mac_str(&mac), profile.capture_channel, frame.header.rx_channel,
                    );
                } else if fresh.det.restore_presence_distribution(profile.presence_base, profile.quiet_q95()) {
                    self.room_injected.insert(mac);
                    // Deliberately silent. The start-up banner already said how many devices
                    // the room file anchored, and this line repeated that per emitter before a
                    // single verdict existed — the only moment the provenance of the level
                    // matters is when the stream stops and the verdict keeps answering from a
                    // room nobody has measured since (see `stall_room_note`).
                } else {
                    eprintln!(
                        "[room] {} 存的静止电平 {:.6} 不是可用电平，本设备改为现场预采集",
                        room::mac_key(&mac),
                        profile.presence_base
                    );
                }
            }
            self.sources.insert(mac, fresh);
        }
        let source = self
            .sources
            .entry(frame.header.source_mac)
            .or_insert_with_key(|mac| Source::new(*mac, self.cfg.clone()));

        let warning = match frame.header.kind {
            FrameKind::Raw => {
                // The detector has an optional firmware-jitter input
                // (`detect::Fusion::Jitter`); this wire never feeds it. The device
                // uploads CSI only and the header's jitter field is a reserved zero,
                // so `None` — passing `Some(0.0)` would have the jitter fusion score a
                // measurement that was never made.
                source.on_raw(&frame.payload, &frame.header, None, datagram.received)
            }
            FrameKind::Result => {
                source.on_result(&frame.header);
                None
            }
        };
        if let Some(warning) = warning {
            if source.det.presence_base_source().is_none() {
                self.room_injected.remove(&mac);
                self.room_written.remove(&mac);
            }
            eprintln!("[{}] {warning}", mac_str(&mac));
        }

        // Rate lock, the default (`--pps auto`): grid, window and lag are all
        // counted in slots, so the configured rate is only a guess until the stream
        // has stated its own. Retune once, then leave the grid alone.
        if frame.header.kind == FrameKind::Raw && self.args.target_pps.is_none()
            && source.retune_due(datagram.received)
        {
            if let Some(note) = retarget_to_rate(source) {
                // The retune itself has already happened — this is only its narration,
                // and the grid, window and calibration moved whether or not it is read.
                if self.args.verbose {
                    println!("{note}");
                }
                // The grid now measures what it will keep measuring, which is the first moment
                // the weights' caveat is about a real number rather than a guess.
                if self.args.verbose
                    && source.stats.retargets == 1
                    && source.det.config().target_pps != 100
                {
                    let grid_pps = source.det.config().target_pps;
                    eprintln!("{}", weights_note(grid_pps));
                }
                // The window just changed length underneath a debounce counted in ticks.
                // Unnamed means "sized to the window", so it has to be re-derived: leaving the
                // start-up numbers in place is what made a 1 s debounce answer for a 4 s room.
                // The new numbers are printed because the start-up banner quoted the old ones,
                // and a debounce that moves without saying so reads as the room changing.
                if self.args.presence_hold_ms.is_none() || self.args.presence_release_ms.is_none() {
                    let (eval_ms, window_ms, prior) = {
                        let det_cfg = source.det.config();
                        (
                            det_cfg.eval_ms,
                            det_cfg.window_ms,
                            (det_cfg.presence_on_ticks, det_cfg.presence_off_ticks),
                        )
                    };
                    let (on, off) = presence_ticks(
                        self.args.presence_hold_ms,
                        self.args.presence_release_ms,
                        eval_ms,
                        window_ms,
                    );
                    if (on, off) != prior {
                        source.det.set_presence_ticks(on, off);
                        let seconds = |ticks: u32| ticks as f64 * eval_ms as f64 / 1000.0;
                        if self.args.verbose {
                            println!(
                                "      存在判定跟着新窗口重设: 确认 {} tick（{:.1} 秒）、释放 {} tick（{:.1} 秒）",
                                on,
                                seconds(on),
                                off,
                                seconds(off)
                            );
                        }
                    }
                }
            }
        }
    }

    /// Bucket remote errors into fixed labels and report each label once.
    fn note_parse_error(&mut self, label: &'static str, peer: IpAddr) {
        let count = self.parse_errs.entry(label).or_insert(0);
        *count += 1;
        if *count == 1 {
            eprintln!("[rx] {label} (first seen from {peer})");
        }
    }

    /// `--list` output: proves the stream arrives and shows what it carries,
    /// without pretending to detect anything.
    fn list_line(&mut self, frame: &Frame, datagram: &Datagram) {
        let kind_byte = match frame.header.kind {
            FrameKind::Raw => 1u8,
            FrameKind::Result => 2u8,
        };
        let key = (datagram.peer, kind_byte);
        if !self.list_stats.contains_key(&key) && self.list_stats.len() >= 2 * self.args.max_sources {
            return;
        }
        let now = datagram.received;
        let stat = self.list_stats.entry(key).or_default();
        let waited = stat.observe(frame, now);
        // The first frame from a peer says what it carries. After that an arrival that
        // had to wait for its turn *is* the news on a starving link, so it gets one
        // line naming how long the wait was; a stream that is actually running keeps the
        // old every-50th cadence instead of printing a hundred lines a second.
        let late = match waited {
            None => true,
            Some(seconds) => seconds > 1.0,
        };
        if !late && (self.args.quiet || stat.count % 50 != 0) {
            return;
        }
        let h = &frame.header;
        if stat.count == 1 {
            println!(
                "{:>6} {:<6} from {:<15} mac={} seq={} ts={:>10} dtype={} raw_len={} valid_len={} \
                 payload={} ch={} rate={} probe={}",
                stat.count,
                if kind_byte == 1 { "RAW" } else { "RESULT" },
                datagram.peer,
                mac_str(&h.source_mac),
                h.sequence,
                h.timestamp_us,
                h.data_type,
                h.raw_len,
                h.valid_len,
                frame.payload.len(),
                // Zero on all three means the firmware predates these fields, not
                // "channel 0". rate takes more than one value over a run when
                // legacy-OFDM and HT frames are being mixed into one baseline.
                h.rx_channel,
                h.rx_rate,
                h.probe_seq8,
            );
            return;
        }
        println!(
            "  隔 {:.1}s 又来一个：#{:<4} {:<6} from {} seq={} len={}",
            waited.unwrap_or_default(),
            stat.count,
            if kind_byte == 1 { "RAW" } else { "RESULT" },
            datagram.peer,
            h.sequence,
            frame.payload.len(),
        );
    }

    /// Rotate `--csv` once it passes `--csv-max-kb`: the finished file moves to
    /// `<name>.1` (replacing the previous rotation) and a fresh one is started with
    /// its header, so the pair stays bounded at 2x the cap on a small flash.
    fn rotate_csv(&mut self) {
        let Some(path) = self.args.csv.clone() else {
            self.csv = None;
            return;
        };
        let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
            self.csv = None;
            return;
        };
        // Dropping the writer flushes the line buffer, so nothing is lost by the
        // rename below.
        self.csv = None;
        let previous = path.with_file_name(format!("{name}.1"));
        if let Err(err) = std::fs::rename(&path, &previous) {
            eprintln!("[csv] rotate failed, disabling CSV output: {err}");
            return;
        }
        match private_csv_options().create_new(true).open(&path) {
            Ok(fresh) => {
                let mut writer = LineWriter::new(fresh);
                if let Err(err) = writer.write_all(CSV_HEADER.as_bytes()) {
                    eprintln!("[csv] cannot write header, disabling CSV output: {err}");
                    self.csv = None;
                    return;
                }
                self.csv = Some(writer);
                eprintln!(
                    "[csv] full at {} KB, keeping {} and writing {}",
                    self.args.csv_max_kb,
                    previous.display(),
                    path.display()
                );
            }
            Err(err) => {
                eprintln!(
                    "[csv] cannot reopen {}, disabling CSV output: {err}",
                    path.display()
                );
                self.csv = None;
            }
        }
    }

    /// One evaluation tick across every tracked source.
    fn tick(&mut self) {
        self.ticks += 1;
        // Checked once per tick, outside the per-source loop: rotation needs `&mut
        // self`, and the loop below already borrows the source map mutably.
        if self.csv.as_ref().is_some_and(|w| {
            w.get_ref().metadata().map(|m| m.len()).unwrap_or(0) > self.args.csv_max_kb * 1024
        }) {
            self.rotate_csv();
        }
        // Say out loud when the silence has an explanation, before the operator
        // mistakes an empty capture for a working one.
        if !self.no_data_hinted {
            let reason = self
                .parse_errs
                .iter()
                .max_by_key(|(_, count)| **count)
                .map(|(message, _)| *message);
            if let Some(hint) = no_data_hint(
                self.ticks,
                self.args.eval_ms,
                self.datagrams,
                self.sources.len(),
                reason,
            ) {
                self.no_data_hinted = true;
                eprintln!("{hint}");
            }
        }
        let mut lines = String::new();
        let mut fresh_rooms: Vec<([u8; 6], room::Profile)> = Vec::new();
        // Collected in the loop, applied after it: the loop holds each source mutably,
        // and the note has to be deduplicated against `self.window_notes`.
        let mut stretched: Vec<([u8; 6], (u32, u32), String)> = Vec::new();
        for (mac, source) in self.sources.iter_mut() {
            let row = source.evaluate();
            // A baseline that just froze belongs in the room file straight away: this run
            // is likely to end in Ctrl+C, and the next start is the only reason to have
            // measured it. Sources anchored from the file are skipped — their record is
            // already on disk, dated by the run that actually measured it.
            if self.args.calibrate && !self.room_failed
                && !self.room_written.contains(mac)
                && !self.room_injected.contains(mac)
            {
                if let Some(profile) = room_profile(source) {
                    fresh_rooms.push((*mac, profile));
                }
            }
            self.tallies.entry(*mac).or_default().observe(&row);
            if !self.args.quiet {
                // A refusal repeats verbatim for as long as its cause holds, and the
                // counts inside it drift every tick, so it reaches the screen once per
                // cause family (see `blocked_family`): the first blocked tick explains
                // itself, the hundredth would only bury the lines that follow. A scored
                // tick does not clear that record — a link hovering on the occupancy bar
                // alternates the two states several times a second, and would reprint the
                // refusal between every pair of answers (see `refusal_is_news`).
                match blocked_kind(&row) {
                    None => {
                        // Was the tick before this one a refusal? That is the gap this
                        // scored tick closes, and only a gap long enough to make the words
                        // on screen stale earns the repeat.
                        let ended_gap = self.blocked_now.get(mac).copied().unwrap_or(false);
                        self.blocked_now.insert(*mac, false);
                        // The stream is alive again, so the next stall is a new episode and
                        // gets its provenance line again. `blocked_shown` deliberately survives
                        // this tick: see `refusal_is_news`.
                        self.stall_hinted.remove(mac);
                        // A scored tick prints when the *answer* differs from the last
                        // one shown — 有人/无人, 运动/空闲, 低置信, or the calibration
                        // countdown crossing into its next eighth. A verdict that has not
                        // changed is already on screen, and repeating it four times a
                        // second buries the change when it finally comes.
                        let key = verdict_key(&row, source.det.config().presence_only);
                        if verdict_is_news(self.verdict_shown.get(mac).cloned(), key, ended_gap) {
                            lines.push_str(&render(
                                &row,
                                &source.stats,
                                source.det.config().presence_only,
                            ));
                            lines.push('\n');
                            self.verdict_shown.insert(*mac, (key, Instant::now()));
                        }
                    }
                    Some(kind) => {
                        self.blocked_now.insert(*mac, true);
                        // The verdict on screen stops being a statement about *now* while the
                        // tool refuses to score — but a one-second refusal does not make it
                        // false, and clearing the record here is what reprinted the same
                        // answer between every pair of refusals on a hovering link. The
                        // staleness rule lives in [`verdict_is_news`], keyed on how long the
                        // gap ran.
                        // A dead stream is where the room file stops being a convenience and
                        // starts being the answer, so this is the one place the restored level
                        // is worth naming — once per stall episode, re-armed by the next
                        // scored tick.
                        if row.stalled_s.is_some()
                            && self.room_injected.contains(mac)
                            && !self.stall_hinted.contains(mac)
                        {
                            if let Some(profile) = self.profiles.get(mac) {
                                lines.push_str(&stall_room_note(
                                    *mac,
                                    profile,
                                    &self.args.room_file,
                                ));
                                lines.push('\n');
                                self.stall_hinted.insert(*mac);
                            }
                        }
                        // Suppressed by cause *family*, not cause: see `blocked_family`.
                        let family = blocked_family(kind);
                        if refusal_is_news(self.blocked_shown.get(mac).cloned(), family) {
                            lines.push_str(&render(
                                &row,
                                &source.stats,
                                source.det.config().presence_only,
                            ));
                            lines.push('\n');
                            self.blocked_shown.insert(*mac, (family, Instant::now()));
                        }
                    }
                }
            }
            // The window the grid actually forced, said out loud once per distinct piece
            // of advice. No verdict line can show that it describes a 12-second-old room,
            // and the summary block only fires when the room *cannot* answer — this one
            // answers, badly. It is link diagnosis rather than a verdict, so like the
            // `[rate]` line it is off unless `--verbose` asked for it; the stretched
            // window itself is still what the verdict is measured over either way.
            match window_stretch_note(source.det.config(), self.args.window_ms) {
                Some((key, note)) => {
                    if self.args.verbose && self.window_notes.get(mac).copied() != Some(key) {
                        stretched.push((*mac, key, note));
                    }
                }
                // The window came back to what was asked for. Forget the advice, so a
                // later stretch of the same shape is news again instead of already said.
                None => {
                    self.window_notes.remove(mac);
                }
            }
            if let Some(writer) = self.csv.as_mut() {
                if let Err(err) = writeln!(
                    writer,
                    "{}",
                    csv_line(&row, &source.stats, source.det.config().target_pps)
                ) {
                    eprintln!("[csv] write failed, disabling CSV output: {err}");
                    self.csv = None;
                }
            }
        }
        for (mac, key, note) in stretched {
            self.window_notes.insert(mac, key);
            lines.push_str(&note);
            lines.push('\n');
        }
        if !lines.is_empty() {
            print!("{lines}");
        }
        if !fresh_rooms.is_empty() {
            self.persist_rooms(fresh_rooms);
        }
        if self.args.summary_every > 0 && self.ticks % self.args.summary_every == 0 {
            self.summary();
        }
    }

    /// Store baselines this run measured, keeping every other device's record intact.
    ///
    /// Writing the whole map rather than just the new section is what lets several
    /// emitters share one file: each run only sees the devices that transmitted, and a
    /// per-device append would erase the others.
    fn persist_rooms(&mut self, fresh: Vec<([u8; 6], room::Profile)>) {
        if self.room_failed {
            return;
        }
        for (mac, profile) in &fresh {
            self.profiles.insert(*mac, profile.clone());
        }
        let path = self.args.room_file.clone();
        match room::save(&path, &self.profiles) {
            Ok(()) => {
                for (mac, profile) in fresh {
                    self.room_written.insert(mac);
                    println!(
                        "  房间特征: 已写入 {} — {} 静止电平 {:.6}（{} 个评估, q25/中位/q95 = \
                         {:.6}/{:.6}/{:.6}）；下次开机直接出 有人/无人",
                        path.display(),
                        room::mac_key(&mac),
                        profile.presence_base,
                        profile.energy_n,
                        profile.energy_q25,
                        profile.energy_median,
                        profile.energy_q95,
                    );
                }
            }
            Err(err) => {
                self.room_failed = true;
                eprintln!(
                    "[warn] 房间特征写不进 {}: {err} —— 本次测到的静止电平不会被保留，\
                     开机仍要预采集；判决本身不受影响（想保留就加 --room-file <可写路径>）",
                    path.display()
                );
            }
        }
    }

    /// Per-source link and verdict report. The link numbers come first on purpose: a
    /// missing or shaky verdict is explained by the stream (rate, loss, stalls) far
    /// more often than by the algorithm.
    /// The closing report of a collection run: the room's resting level, how firm the evidence
    /// for it is, what that level implies as a verdict, and whether it reached the room file.
    ///
    /// This is the only output the default run produces, so it has to stand on its own —
    /// including for the run that measured nothing, which says so and says what it managed to
    /// collect rather than printing a table an operator reads as success.
    ///
    /// Returns whether at least one device ended with a level measured from *this* room.
    fn baseline_report(&self, ran: Duration) -> bool {
        let path = self.args.room_file.display();
        println!();
        println!(
            "=== 空闲基线采集结果（静默 {:.0}s + 采集 {:.0}s，实际运行 {:.1}s）===",
            self.args.warmup_s,
            self.args.collect_s,
            ran.as_secs_f64()
        );
        if self.warm_drops > 0 {
            println!(
                "  静默期丢弃 {} 个数据报（按设计不计入任何统计）",
                self.warm_drops
            );
        }
        if self.sources.is_empty() {
            println!(
                "  没有收到任何 CSI：确认设备在广播、本机与它同网段，必要时用 --listen/--port 换个端口再试"
            );
            return false;
        }
        let mut answered = 0usize;
        for (mac, source) in &self.sources {
            let (got, need) = source.det.presence_calibration_progress();
            let dropped = source.det.presence_calibration_dropped();
            // Delivery self-check, printed whether or not the level turned out worth
            // storing. Two reasons starve a window and the advice below picks one, so
            // the figures it picked on have to be on the page: this is the line read
            // over somebody's shoulder, and the one that proves which build ran.
            println!(
                "  [交付自查] {} 包 {:.1}/秒 采样 {:.1}/秒 逐字节重复={}({:.0}%) \
                 设备时钟 ≥50ms 空洞 {}/{}",
                mac_str(mac),
                source.stats.arrival_pps(),
                source.stats.sample_pps(),
                source.stats.payload_repeats,
                100.0 * source.stats.payload_repeat_share(),
                source.stats.ts_gaps[4] + source.stats.ts_gaps[5],
                source.stats.ts_gaps.iter().sum::<u64>(),
            );
            if !matches!(
                source.det.presence_base_source(),
                Some(detect::BaseSource::Measured)
            ) {
                println!(
                    "  {} 未采到空闲标准：采集窗里只有 {got} 个**已判分**评估，\
                     少于能定出一个可信 q25 的下限 {} 个",
                    mac_str(mac),
                    detect::PRESENCE_MIN_COLLECTED
                );
                // Two different reasons for a short collection set, and neither is the
                // room's fault any more: too few evaluations means the window was too
                // small, or the link never fills it.
                let span = self.args.collect_s * 1000.0 / self.args.eval_ms as f64;
                if span <= need as f64 {
                    println!(
                        "      采集窗只有 {:.0} 个评估，装不下 {need} 个的目标：--collect-s ≥ {:.0}",
                        span.floor(),
                        need as f64 * self.args.eval_ms as f64 / 900.0
                    );
                } else if dropped > 0 {
                    println!(
                        "      其中 {dropped} 个是**换栅格之前**采的，口径不同没有计入基准：钉住栅格再采\
                         （--pps <报告里的 pps> --window-ms 1000），整窗就是同一口径"
                    );
                } else {
                    // A starved window has two opposite causes and only one of them
                    // answers to a coarser grid: the link delivering too little,
                    // versus the link delivering the same measurement several times.
                    // The counters decide it, so the advice cannot send the operator
                    // to retune a grid that was never the problem.
                    let stats = &source.stats;
                    let share = stats.payload_repeat_share();
                    let gaps: u64 = stats.ts_gaps.iter().sum();
                    let holes = stats.ts_gaps[4] + stats.ts_gaps[5];
                    if share >= 0.10 {
                        println!(
                            "      采集窗里 {:.0}% 的包与前一包**逐字节相同**（{} 个，其中设备间隔 <2ms 的 {}）：\
                             同一次测量的副本。发端到 AP 的链路在重传，嗅探器把每一次重传当成一次新测量，\
                             而副本填不进新格子、只把所在格按次数加权 —— 换栅格救不了：先治发端（挪近路由器、\
                             换信道、降低发端速率），再重采。",
                            100.0 * share,
                            stats.payload_repeats,
                            stats.payload_repeats_close
                        );
                    } else if gaps > 20 && holes * 5 >= gaps {
                        println!(
                            "      几乎没有逐字节重复，但设备时钟里成片 ≥50ms 空洞（{holes}/{}）：\
                             接收机那段时间不在听，多半是它自己往监控机推数据的单播上行占着无线电。\
                             降发端速率或让收端离 AP 近些，再重采。",
                            gaps
                        );
                    } else {
                        println!(
                            "      这条链路在采集窗里没能判分这么多次（窗口占用率不足）：\
                             钉住栅格（如 --pps 16 --window-ms 1000）或把 --collect-s 加长"
                        );
                    }
                }
                continue;
            }
            let Some(base) = source.det.presence_base() else {
                continue;
            };
            answered += 1;
            // The three quantiles are the entire quality question: a level frozen from a
            // stretch that was really at rest has them close together, and one that adopted
            // a room with somebody crossing it does not. Saying the ratio, and what to do
            // about a bad one, is the difference between a number and a decision.
            let spread = match source.det.presence_calibration_stats() {
                Some((q25, mid, q95, samples)) => format!(
                    "样本 {samples}，q25/中位/q95 = {q25:.6}/{mid:.6}/{q95:.6}（q95/q25 = {:.2}）",
                    q95 / q25.max(1e-6),
                ),
                None => "样本分布不可用".to_string(),
            };
            let bar = if source.det.calibrated_to_room() {
                format!("{:.4}（本房间标定）", source.det.threshold())
            } else {
                let (_pending, attempts, _share) = source.det.calibration_pending();
                format!(
                    "{:.4}（出厂值，未标定{}）",
                    source.det.threshold(),
                    if attempts > 0 {
                        "，标定窗全被丢弃"
                    } else {
                        "，没凑满一个标定窗"
                    }
                )
            };
            let written = if self.room_written.contains(mac) {
                "已写入"
            } else if self.room_failed {
                "写入失败，见上面的 warn"
            } else {
                "未写入"
            };
            println!("  {} 空闲标准（静止电平 q25）= {:.6}", mac_str(mac), base);
            println!("      {spread}");
            // The lines this baseline will actually judge against, spelled out in level rather
            // than in ratios, because the operator's next question is "so what does it
            // take to call 有人 in this room" — and with a widened band
            // (`--presence-enter`) the constants would have been the wrong answer.
            let pcfg = source.det.config();
            let reference = source.det.presence_calibration_stats()
                .map_or(base, |(_, _, q95, _)| q95);
            let scale = base.max(1e-3);
            println!(
                "      整窗电平：释放 ≤ {:.6}、进入 ≥ {:.6}，近期证据达到 {} / {} tick",
                reference + scale * pcfg.presence_exit,
                reference + scale * pcfg.presence_enter,
                pcfg.presence_off_ticks,
                pcfg.presence_on_ticks,
            );
            // The motion bar is only worth printing when this run was asked to answer with it:
            // under `--presence-only` the number beside this line is the factory one by
            // definition, and a bar that judged nothing is not a result.
            let bar_note = if source.det.config().presence_only {
                String::new()
            } else {
                format!("｜运动门限 {bar}")
            };
            println!(
                "      栅格 {} pps{}{bar_note}｜房间特征 {written} {path}",
                source.det.config().target_pps,
                if dropped > 0 {
                    format!("（窗内换过栅格，换前的 {dropped} 个评估口径不同、未计入基准）")
                } else if source.det.presence_calibration_mixed() {
                    "（换过栅格且换后不足，基准用了全窗混合口径：钉住 --pps 重采更准）".to_string()
                } else {
                    String::new()
                }
            );
        }
        let stored = if !self.room_written.is_empty() {
            format!("已写入 {path}")
        } else if self.room_failed {
            format!("{path} 写入失败（见上面的 warn）")
        } else {
            format!("{path} 未更新")
        };
        if answered > 0 {
            println!(
                "  结论：{} 台设备，{} 台采到空闲标准；{stored}，下次开机直接出 有人/无人",
                self.sources.len(),
                answered
            );
        } else {
            println!(
                "  结论：{} 台设备，一台也没采到；{stored}，下次开机仍会预采集",
                self.sources.len()
            );
        }
        answered > 0
    }

    /// The closing report of a run, which is never collapsed: it is the block that
    /// gets copied into a bug report or compared with the CSV tail, so "与上次相同"
    /// is not an acceptable answer for it.
    fn summary_final(&mut self) {
        self.summary_state = None;
        self.summary();
    }

    /// What the summary block actually decides with: the room's answer, the bar it was
    /// judged against, whether the room has calibrated, and the geometry (grid, window)
    /// the answer was measured on — plus whether this source is scoring at all, because
    /// losing that is the one event worth a whole block.
    ///
    /// Counters are deliberately absent. Evaluations, verdicts and datagrams all climb on
    /// a healthy link, so a key built from them moves on every report and the report
    /// prints every `--summary-every` forever; that is exactly the wall of identical
    /// blocks this replaced. The window's *instantaneous* fill is absent for the same
    /// reason: on a starving link it oscillates between 0 and 1 slot per report.
    fn summary_state(&self) -> String {
        use std::fmt::Write as _;
        let mut state = String::new();
        for (mac, source) in &self.sources {
            let (_valid, window, needed) = source.det.readiness();
            let (cal_pending, cal_attempts, _) = source.det.calibration_pending();
            let answer = match self.verdict_shown.get(mac) {
                // The key alone, never the moment it was shown: this string is the summary
                // block's own dedupe key, and a timestamp in it would make every report
                // differ from the last by that timestamp — a summary that prints forever.
                Some((key, _)) => format!("{key:?}"),
                None => "未出分".to_string(),
            };
            let blocked = self.blocked_now.get(mac).copied().unwrap_or(true);
            // What presence is being divided by, and where that level came from. A report
            // that says 有人/无人 flipped without naming its resting level — or that it was
            // still the shipped placeholder — cannot be read by anyone but the operator
            // standing in front of the screen.
            let pbase = match (
                source.det.presence_base(),
                source.det.presence_base_source(),
            ) {
                (Some(base), Some(src)) => format!("{base:.6}({})", src.as_str()),
                _ => "无".to_string(),
            };
            let _ = write!(
                state,
                "{mac} answer={answer} blocked={blocked} window={window}/{needed} \
                 grid={grid} ret={ret} thr={thr:.4} cal={cal_pending}/{cal_attempts} \
                 pbase={pbase};",
                mac = mac_str(mac),
                grid = source.det.config().target_pps,
                ret = source.stats.retargets,
                thr = source.det.threshold(),
            );
        }
        state
    }

    /// Whether the room cannot answer right now: no source at all, or at least one source
    /// whose latest tick refused to score. This is the state the operator wants stated
    /// once and then left alone — everything else on the screen is the verdict lines.
    fn stuck(&self) -> bool {
        self.sources.is_empty() || self.blocked_now.values().any(|blocked| *blocked)
    }

    fn summary(&mut self) {
        let elapsed = self.ticks as f64 * self.args.eval_ms as f64 / 1000.0;
        // "有 CSI 就判定输出，没有就提示一下然后停止输出." The verdict lines carry the first
        // half of that; this carries the second, and prints only while the room cannot
        // answer — and only once, because the state of a room that cannot answer does not
        // move, and a state that does not move is not worth repeating at any cadence.
        let stuck = self.stuck();
        let state = self.summary_state();
        // `--list` dumps what arrived rather than what the room decided, so none of this
        // applies to it; its own report is the arrival record at the end of the run.
        match if self.args.list {
            Report::Full
        } else {
            summary_report(self.summary_state.as_deref(), &state, stuck)
        } {
            // The room is answering — its verdict lines are the report — or the block
            // already on screen is still the true one.
            Report::Silent => return,
            Report::Full => {}
        }
        self.summary_state = Some(state.clone());
        println!(
            "=== summary t={:.1}s datagrams={} channel_drops={} aged_drops={} ===",
            elapsed,
            self.datagrams,
            self.dropped.load(Ordering::Relaxed),
            self.aged_drops
        );
        // What the room is answering right now, in one line, next to the counters that
        // explain an answer that is missing. Everything below this is why: per-source
        // arrival bookkeeping and the calibration notes. This is the line to paste into a
        // report, and it is the line that has to say what presence divided by.
        if !state.is_empty() {
            println!("  判定态: {state}");
        }
        if self.sources.is_empty() {
            println!(
                "没有识别到任何信号源：CSV 里只有表头，本次不能用于标定或计分（datagrams={}）。",
                self.datagrams
            );
        }
        let empty = Tally::default();
        for (mac, source) in &self.sources {
            let tally = self.tallies.get(mac).unwrap_or(&empty);
            let eff = source.stats.effective_pps();
            // Compare against the grid the source is actually running on, which is
            // not what was configured once `--pps auto` has retuned it.
            let grid = source.det.config().target_pps;
            let retargets = source.stats.retargets;
            // What the window actually held on this grid, since the grid was set:
            // `mean/worst`. The `[rate]` line states a *predicted* occupancy once and
            // then runs on it for the rest of the run; this is the ring's answer, so a
            // grid too fine for the link shows up here as well as in 低置信 — and a
            // worst value under 0.70 is what the auto-rate now reacts to by coarsening.
            let occ = match source.stats.occupancy_window() {
                Some((mean, worst)) => format!("{:.2}/{:.2}", mean, worst),
                None => "-".to_string(),
            };
            // Rate drift is measured from what arrived, not from what the grid
            // admitted: a too-slow grid admits exactly its own rate and would then
            // certify itself as correct.
            let offered = source.stats.arrival_pps();
            let drift = if offered > 0.0 {
                (offered - grid as f64).abs() / grid as f64
            } else {
                0.0
            };
            println!(
                "  {} raw={raw} admitted={admitted} stale={stale} excess={excess} \
                 invalid={invalid} layout_err={layout} bin_order={centered}/{classic}/{unknown} \
                 gap_clears={gaps} \
                 seq_gaps={sgaps} lost={lost} out_of_order={oow} ts_backwards={tsw} \
                 observed={obs} evals={evals} pps_in={offered:.1} pps_sample={sample:.1} pps_eff={eff:.1} \
                 grid={grid} retargets={retargets} occ={occ} ts_rep={ts_rep} ts_gaps={ts_gaps}",
                mac_str(mac),
                raw = source.stats.raw_frames,
                admitted = source.stats.admitted,
                stale = source.stats.stale,
                excess = source.stats.excess,
                invalid = source.stats.invalid_samples,
                layout = source.stats.layout_errors,
                centered = source.stats.layout_centered,
                classic = source.stats.layout_classic,
                unknown = source.stats.layout_unknown,
                gaps = source.stats.gap_clears,
                sgaps = source.stats.seq.gap_events,
                lost = source.stats.seq.lost_frames,
                oow = source.stats.seq.out_of_order,
                tsw = source.stats.ts_backwards,
                obs = source.stats.seq.frames,
                evals = source.evals,
                // Packet rate, distinct-sample rate and the arrival shape together
                // say whether a half-empty window is duplicates of one sample or
                // genuine samples arriving in bursts — the two need opposite fixes.
                sample = source.stats.sample_pps(),
                ts_rep = source.stats.ts_repeats,
                ts_gaps = source.stats.ts_gap_summary(),
                eff = eff,
            );
            // Calibration that has not completed has to sit on the same line as the bar it left
            // alone: `cal=false` with the shipped threshold is also what a room that has not
            // been quiet yet prints, and the two mean opposite things. The evidence counters
            // answer the other question an operator asks of a missed walk — whether the room
            // was measured at all.
            let (mut cal_pending, cal_attempts, cal_share) = source.det.calibration_pending();
            // `--presence-only` does not start that calibration at all, so reporting it as
            // outstanding would blame the operator for a loop this run never entered.
            if source.det.config().presence_only {
                cal_pending = false;
            }
            let (cal_reason, cal_thin_share) = source.det.calibration_rejection();
            // Which test the newest rejected window failed decides what the operator can
            // actually do — hold still, fix the link, or stop trusting this room's floor —
            // so the short tag and the long note come out of the same match. Saying "房间
            // 里有人" about a window that was merely two thirds empty sent them to empty a
            // room that was already empty.
            let (cal_note, cal_long) = if !cal_pending {
                (String::new(), None)
            } else if cal_attempts == 0 {
                (
                    // Never reached a decision — a run shorter than the sample budget
                    // prints this, and saying 已丢弃 0 次污染窗 would blame a room that was
                    // never measured.
                    " 标定未完成(尚未凑满一个判定窗)".to_string(),
                    None,
                )
            } else {
                match cal_reason {
                    "thin" => (
                        format!(
                            " 标定未完成(已丢弃 {cal_attempts} 窗: 窗内 {:.0}% 的评估窗口未填满)",
                            cal_thin_share * 100.0
                        ),
                        Some(format!(
                            "    NOTE: 本机阈值仍为出厂值——已丢弃 {cal_attempts} 窗：窗内 {:.0}% 的评估是在窗口没填满的\\\
                             时候做的，量到的是恰好到货的那几帧而不是房间的静止电平。这类 q95 采纳进去只会把门限往上限\\\
                             顶（本板曾被顶到 0.987，此后只有 p 饱和才报得出运动、其余全标低置信），所以整窗丢弃。\\\
                             先按上面 WARNING 给的 --pps/--window-ms 把栅格调到链路填得满的一组，标定自己会重做。",
                            cal_thin_share * 100.0,
                        )),
                    ),
                    "ceiling" => (
                        format!(" 标定未完成(已丢弃 {cal_attempts} 窗: 拟出门限超出允许上限)"),
                        Some(
                            "    NOTE: 本机阈值仍为出厂值——这些窗测出的静止电平要把判决门限抬到本工具允许的上限之外，\
                             说明窗里压根没出现过静止（窗口被拉得太长、链路太稀，或整窗都在动）。采纳它就等于把门限钉死\
                             在上限上，而\"上限\"本来的意思是\"不接受\"，所以整窗丢弃。把 --pps/--window-ms 调成链路填得\
                             满的一组，或让房间安静一会儿，标定自己会重做。"
                                .to_string(),
                        ),
                    ),
                    // Rejected for motion: the room was measured and found occupied.
                    _ => (
                        format!(
                            " 标定未完成(已丢弃 {cal_attempts} 次污染窗, 窗内 {:.0}% 为运动)",
                            cal_share * 100.0
                        ),
                        Some(format!(
                            "    NOTE: 本机阈值仍为出厂值——已丢弃 {cal_attempts} 次标定窗：窗内 {:.0}% 的评估明显高于该窗\
                             中位数，或其 q95 高过静止房间到不了的电平（窗口中位 jitter 0.20），说明标定时房间里有人。\
                             这类窗的 q95 不是本房间的静止电平，采纳它会抬到 0.70 上下（走动窗中位数 0.64、其 p5 0.19，\
                             越标定越漏报），故整窗丢弃、等下一次静止再做。不用重启本工具，也不用在开机时保持不动。",
                            cal_share * 100.0,
                        )),
                    ),
                }
            };
            let (evidence_holds, evidence_gaps) = source.det.evidence_diagnostics();
            // `thr=`, `cal=` and `burst_rejects=` are statements about the motion bar and the
            // calibration that fits it. When this run answers with presence alone they were the
            // only numbers a reader tried to interpret and could not, so they leave the line;
            // `fusion` stays, because that is the rule this tick's occupancy — and therefore
            // its 低置信 — was judged against.
            let bar_note = if source.det.config().presence_only {
                String::new()
            } else {
                format!(
                    " thr={:.4} [{}] cal={}{} burst_rejects={}",
                    source.det.threshold(),
                    source.det.threshold_source_label(),
                    source.det.is_calibrated(),
                    cal_note,
                    source.det.calib_bursts(),
                )
            };
            println!(
                "    host verdicts={host_verdicts} low_conf={lc} | fusion={fusion}{bar_note} | \
                 证据保持={evidence_holds} 证据中断={evidence_gaps}",
                host_verdicts = tally.host_scored,
                lc = tally.low_confidence,
                fusion = source.det.fusion_label(),
            );
            if let Some(long) = &cal_long {
                // Keyed on the reason alone. The attempt count used to be part of the key,
                // so every fresh rejection re-earned the paragraph — right for a room walked
                // through once, ruinous for a room that never stays still at all, which
                // rejects a window every ten seconds (41 in seven minutes on the bench board)
                // and printed this paragraph under the line promising it prints once. The
                // count is not lost: the short tag on the summary line still reads 已丢弃 41
                // 次污染窗, and a rejection that turns out to fail a *different* test still
                // says something different. Only ever a *rejected* window reaches here — with
                // no window completed yet the short `标定未完成(尚未凑满一个判定窗)` above is
                // the whole truth, and this paragraph used to print "已丢弃 0 次标定窗 …
                // 说明标定时房间里有人" for a room that had never been measured at all.
                if note_is_new(
                    &mut self.summary_notes,
                    *mac,
                    format!("cal-pending:{cal_reason}"),
                ) {
                    println!("{long}");
                }
            }
            // A window sized for 100 frames/s can never fill at 18 frames/s, and an
            // endless "waiting" is otherwise indistinguishable from a broken tool.
            if source.evals == 0 && source.stats.admitted > 0 {
                let (valid, window, needed) = source.det.readiness();
                let pct = 100.0 * needed as f32 / window.max(1) as f32;
                let need_pps = (needed as f64 * 1000.0 / self.args.window_ms as f64).ceil() as u32;
                let suggested = eff.round().max(1.0) as u32;
                // Under `--pps auto` the grid has usually been retuned already, so
                // pointing at --pps again would send the operator in circles.
                // The key mirrors the branch chosen, so a second line is earned by a different rule
                // applying, not by the window count ticking up between summaries.
                let (advice, advice_key) = if self.args.target_pps.is_none() && retargets > 0 {
                    (
                        "the grid is already retuned to the measured rate, so shorten \
                         --window-ms (or accept the lower rate)"
                            .to_string(),
                        "retuned",
                    )
                } else if self.args.target_pps.is_none() {
                    // Still measuring, so the number to quote is not the one above:
                    // `eff` is the admitted frame rate, while the grid is sized to the
                    // arrival cadence. On the V5 board that difference was 6.5 frames/s
                    // against 3.9 events/s, and the suggestion contradicted the [rate]
                    // line by a factor of two some ticks later.
                    (
                        format!(
                            "--pps auto 仍在测量到达节拍（需 {} 个样本跨 {:.0} 秒），\
                             栅格由 [rate] 行给出，届时此行消失；想现在就定下来就显式传 --pps 与 --window-ms",
                            RATE_MIN_FRAMES,
                            RATE_MIN_SPAN_US as f64 / 1_000_000.0
                        ),
                        "measuring",
                    )
                } else {
                    (
                        format!(
                            "Rerun with --pps {suggested} (>= {need_pps}) to rebuild the slot grid \
                             for this rate, or shorten --window-ms."
                        ),
                        "explicit",
                    )
                };
                if note_is_new(
                    &mut self.summary_notes,
                    *mac,
                    format!("notscoring:{window}/{needed}:{advice_key}"),
                ) {
                    // Whether the stream can fill this window *at all*, as opposed to having only
                    // just lost it. A grid retune empties the ring, and a window that
                    // refills in six seconds is not one that can never fill — claiming
                    // otherwise, one second after the tool retuned the grid to match the
                    // stream, said the opposite of the `[rate]` line above it. The window
                    // in force is the detector's, in slots, not `--window-ms`: a retune
                    // replaced both the slot count and the seconds it stands for.
                    let window_s = if grid > 0 {
                        window as f64 / grid as f64
                    } else {
                        self.args.window_ms as f64 / 1000.0
                    };
                    let fills_in = needed as f64 / eff.max(0.001) as f64;
                    if fills_in > window_s {
                        println!(
                            "    NOT SCORING: window holds {valid}/{window} slots but needs \
                             {needed} ({pct:.0}%), and only {eff:.1} frames/s arrive — it can \
                             never fill. {advice}"
                        );
                    } else {
                        println!(
                            "    填充中: 窗口 {valid}/{window} 格需 {needed}，按 {eff:.1} 帧/秒 \
                             约再 {fills_in:.1}s 就能填满（刚开机或刚重设栅格都要重新填一轮）。\
                             填满仍不出判定再来找原因：{advice}"
                        );
                    }
                }
            }
            if let Some(at) = source.stats.last_admitted {
                // Keyed on the verdicts scored rather than on the admission the silence
                // began after. A link letting one frame through every few seconds
                // re-armed the old key at every stall, so the same "the verdict on
                // screen is stale" warning came back every five seconds for as long as
                // the board ran; a batch of verdicts is the operator's unit of account.
                if at.elapsed().as_millis() > 2_000
                    && note_is_new(
                        &mut self.summary_notes,
                        *mac,
                        format!("stale:{}", tally.host_scored),
                    )
                {
                    println!(
                        "    NOTE: 主机判决已停更 {:.1}s — 屏幕最后一条不代表当前状态",
                        at.elapsed().as_secs_f64()
                    );
                }
            }
            // The slot grid decides what a window and a lag physically are: both are frame
            // counts, so a grid far from the arrival rate scores a different quantity
            // than the one the shipped weights were fitted on.
            if self.args.verbose && drift > 0.25 && eff > 0.0 && source.det.scores_frame_counts() {
                let (note, note_key) = if self.args.target_pps.is_none() && retargets > 0 {
                    (
                        " (this grid was chosen on purpose: the arrivals come in bursts, and a \
                         grid at the packet rate cannot fill its window, so it is sized to the \
                         arrival clusters instead — the excess is expected rather than lost data. \
                         This warning is about the trained weights, not the grid.)",
                        "burst",
                    )
                } else {
                    ("", "plain")
                };
                // One line per grid: a retune changes what the warning is about, the arrival
                // rate drifting underneath the same grid does not.
                if note_is_new(
                    &mut self.summary_notes,
                    *mac,
                    format!("grid-drift:{grid}:{note_key}"),
                ) {
                    println!(
                        "    WARNING: measured {offered:.1} pps arriving (准入 {eff:.1}/s) while the slot \
                         grid measures at {grid} pps. \
                         Lag and window are frame counts, so the trained weights describe a \
                         different physical quantity at this rate.{note}"
                    );
                }
            }
        }
        if self.args.list {
            return;
        }
        if stuck {
            // The promise this block is making, said out loud: nothing more will be
            // printed until the room can answer again. An operator who was never told
            // assumes the program died; one who was told reads the silence as the link
            // it is.
            println!(
                "    （以上说明只打这一次：判不了就完全静默，能判定或原因变了再报；CSV 与逐帧判定照常在写。）"
            );
        }
    }

    fn list_interval(&mut self, interval: Duration) {
        let seconds = interval.as_secs_f64();
        for ((peer, kind), stat) in &mut self.list_stats {
            if *kind != 1 {
                continue;
            }
            let packets = stat.count - stat.reported_count;
            let distinct = stat.ts_distinct - stat.reported_distinct;
            stat.reported_count = stat.count;
            stat.reported_distinct = stat.ts_distinct;
            println!(
                "[rate] {peer} over {seconds:.1}s: host_rx={:.1} pps distinct={:.1} pps",
                packets as f64 / seconds,
                distinct as f64 / seconds,
            );
        }
    }

    /// `--list`'s closing report: what arrived, at what cadence, and what the device's
    /// own sequence numbers say about it. Without it a sparse link printed one header
    /// line and exited in silence, which reads like the tool giving up rather than like
    /// "one datagram in thirty seconds".
    fn list_report(&self) {
        println!(
            "=== list t={:.1}s datagrams={} channel_drops={} aged_drops={} ===",
            self.boot.elapsed().as_secs_f64(),
            self.datagrams,
            self.dropped.load(Ordering::Relaxed),
            self.aged_drops
        );
        if self.list_stats.is_empty() {
            println!("  一个数据报都没收到：不是慢，是没到。查固件里的目标 IP/端口、本机地址、以及两块板子的信道是否一致。");
            return;
        }
        for ((peer, kind), stat) in &self.list_stats {
            let span = match (stat.first, stat.last) {
                (Some(first), Some(last)) => last.duration_since(first).as_secs_f64(),
                _ => 0.0,
            };
            let rate = if span > 0.0 {
                stat.count as f64 / span
            } else {
                0.0
            };
            println!(
                "  {peer} {:<6} mac={} 包={}  {rate:.2} 包/秒（首包到末包 {span:.1}s）  \
                 seq {}..{} 缺口={}  不同时间戳={} 倒退={}",
                if *kind == 1 { "RAW" } else { "RESULT" },
                mac_str(&stat.mac),
                stat.count,
                stat.seq_first,
                stat.seq_last,
                stat.seq_gaps,
                stat.ts_distinct,
                stat.ts_backwards,
            );
            let pace = match (stat.fastest, stat.slowest) {
                (Some(fast), Some(slow)) => format!(
                    "到达间隔 最短 {fast:.2}s 最长 {slow:.2}s  {}",
                    source::Stats {
                        ts_gaps: stat.gaps,
                        ..Default::default()
                    }
                    .ts_gap_summary()
                ),
                _ => "只有一个包，测不出到达间隔".to_string(),
            };
            println!("      {pace}");
            if stat.ts_distinct == 0 {
                println!(
                    "      设备时间戳恒 0（ADR-018 或未上报的固件）：分不清簇是源头来的还是路上攒的，\
                     只能看上面那条到达间隔。"
                );
            } else {
                let pairs = stat.count.saturating_sub(1);
                println!(
                    "      设备时钟间隔 {}  逐字节重复={}/{}（{:.0}%），其中设备间隔<2ms 的={}",
                    source::Stats {
                        ts_gaps: stat.dev_gaps,
                        ..Default::default()
                    }
                    .ts_gap_summary(),
                    stat.dup_payload,
                    pairs,
                    100.0 * stat.dup_payload as f64 / pairs.max(1) as f64,
                    stat.dup_close,
                );
                // Two faults that look identical in the occupancy bar and need
                // opposite fixes, so name the one these numbers actually support.
                if stat.dup_payload * 8 >= stat.count {
                    println!(
                        "      → 重复占一成以上：同一次测量的副本（MAC 重传被嗅探器当成新样本）。它们填不进新格子，\n        只会把所在格子的均值按重传次数加权 —— 占用率和能量就跟着链路的重传状态走，房间没动也在动。"
                    );
                } else if (stat.dev_gaps[4] + stat.dev_gaps[5]) * 5 >= stat.count {
                    println!(
                        "      → 几乎没有逐字节重复，但设备时钟里成片 ≥50ms 空洞：接收机有整段时间没在听（多半是它自己\n        的单播上行占着无线电）。先降发端速率或让收端离路由器近些，栅格才有得填。"
                    );
                }
            }
        }
    }
}

fn state_label(motion: bool) -> &'static str {
    // 运动/静止 — the host's own debounced state, the same word the firmware used to
    // publish in its RESULT frame so the two columns could be read side by side. The
    // presence verdict (在场) is a separate bit because a still person can hold
    // 在场=1 while 运动=静止.
    if motion {
        "运动"
    } else {
        "静止"
    }
}

/// Colour only when stdout is a terminal, so `--csv`/piping stays clean and the
/// ARM board's serial log stays greppable.
fn colour_on() -> bool {
    use std::io::IsTerminal;
    std::io::stdout().is_terminal()
}

fn paint(text: &str, code: &str) -> String {
    if colour_on() {
        format!("\x1b[{code}m{text}\x1b[0m")
    } else {
        text.to_string()
    }
}

/// Why this tick was not scored.
///
/// These cases read alike in one line and mean opposite things, which is how a working
/// detector ended up describing itself as broken: a tick refused while the ring refills
/// after the start or a grid retune resolves by itself a window later and is not a fault
/// at all, while a shortage *inside a full ring* means the emitter really is silent. The
/// line therefore states the ring progress next to the evidence count.
fn blocked_reason(row: &Row) -> String {
    let (have, window, need) = row.readiness;
    let (filled, slots) = row.ring;
    match row.stalled_s {
        // The stream died: the window is a whole window of an old room state.
        Some(age) => format!("已停流 {age:.1}s，窗口里是 {have}/{window} 格旧数据"),
        None => {
            let fill = if window > 0 {
                100.0 * have as f64 / window as f64
            } else {
                0.0
            };
            // The CSI shortage keeps its "格有效" wording — a half-filled ring *is* a
            // partially valid window — and only gains the ring progress on top.
            let filling = if filled < slots {
                format!("，环还在填 {filled}/{slots} 格")
            } else {
                String::new()
            };
            format!("窗口 {have}/{window} 格有效，需 {need}（{fill:.0}%）{filling}")
        }
    }
}

/// Where a stalled emitter's 有人/无人 is coming from, said once when its stream dies.
///
/// While frames arrive the resting level is a detail — it is being checked four times a
/// second against a room that is being measured now. The moment the stream stops it is the
/// whole story: the verdict on screen keeps answering from the level the room file holds,
/// collected whenever that run happened, and nothing on the line says the room stopped being
/// measured. This is the moment the provenance earns a line, which is why nothing is printed
/// for it at start-up.
fn stall_room_note(mac: [u8; 6], profile: &room::Profile, path: &std::path::Path) -> String {
    format!(
        "  房间特征: {} 已停流，判定还挂着 {} 里 {} 采的静止电平 {:.6}（{} 个评估、栅格 {} \
         pps）—— 恢复前 有人/无人 说的是最后一次收到它的那一刻，不是现在",
        room::mac_key(&mac),
        path.display(),
        room::stamp(profile.collected_at),
        profile.presence_base,
        profile.energy_n,
        profile.grid_pps,
    )
}

/// Which rule is refusing this tick, named without the counts that drift every tick.
///
/// The refusal *text* moves constantly (`2/12` slots, then `3/12`, ...), so comparing
/// it for equality would reprint the line forever; this names the cause instead and
/// stays fixed while the cause does. `None` means the tick was scored. The precedence
/// matches [`blocked_reason`]: a dead stream outranks a thin window, which outranks a
/// ring still refilling after the start or a grid retune.
fn blocked_kind(row: &Row) -> Option<&'static str> {
    if row.eval.is_some() {
        return None;
    }
    if row.stalled_s.is_some() {
        Some("stalled")
    } else if row.ring.0 < row.ring.1 {
        Some("ring-filling")
    } else {
        Some("window-short")
    }
}

/// The dedupe key a refusal is suppressed by, coarser than the cause it prints.
///
/// On a starving link the three causes are one situation seen three times: a frame
/// lands, which clears the stall flag, and two seconds later the tick is blocked for
/// a thin window again. Keyed on the cause itself the suppression never fired — the
/// screen alternated between the two wordings forever, which is what the once-per-cause
/// rule exists to prevent. They share a key here; the *cause* still printed is whatever
/// the first blocked tick of the streak reported.
fn blocked_family(kind: &'static str) -> &'static str {
    match kind {
        "stalled" | "ring-filling" | "window-short" => "no-data",
        other => other,
    }
}

/// How often one refusal family may explain itself again while it keeps holding.
///
/// Ten seconds is roughly the length of the situation the line describes: a window that
/// straddles the occupancy bar changes its mind on the order of a second, so anything shorter
/// reprints the same sentence, and anything much longer lets a link that died an hour after
/// the last refusal go quiet with it.
const REFUSAL_REPEAT_GAP: Duration = Duration::from_secs(10);

/// Whether a blocked tick's refusal line reaches the screen.
///
/// New when the family differs from the one already shown, and new again once
/// [`REFUSAL_REPEAT_GAP`] has passed. The gap is what a *hovering* link needs: with the
/// record cleared by every scored tick, a window filling 58% one tick and 84% the next
/// printed the refusal, a verdict, the refusal, a verdict … for the whole run, which buries
/// the lines that carry the answer. The printed cause stays whatever the first blocked tick
/// of the streak said, as before.
fn refusal_is_news(shown: Option<(&'static str, Instant)>, family: &'static str) -> bool {
    match shown {
        None => true,
        Some((shown_family, at)) => shown_family != family || at.elapsed() >= REFUSAL_REPEAT_GAP,
    }
}

/// Whether a scored tick's answer reaches the screen.
///
/// New when the answer itself moved. The other half is the gap: after a refusal the words
/// already on screen are the last thing the tool measured, and the rule used to be that any
/// scored tick after one reprints them, on the grounds that they are no longer about *now*.
/// That is right for a stream that died and wrong for a window hovering over the occupancy
/// bar, where the refusal lasts one tick and the screen alternated answer, refusal, answer,
/// refusal all run long. So the repeat is earned by a gap long enough that the reading really
/// has gone stale — [`REFUSAL_REPEAT_GAP`], the same ten seconds the refusal line is held to,
/// because both are measuring how long this situation takes to mean something new.
fn verdict_is_news(
    shown: Option<(VerdictKey, Instant)>,
    key: VerdictKey,
    ended_gap: bool,
) -> bool {
    match shown {
        None => true,
        Some((shown_key, at)) => {
            shown_key != key || (ended_gap && at.elapsed() >= REFUSAL_REPEAT_GAP)
        }
    }
}

/// Warn when the grid in force cannot deliver the window length that was asked for.
///
/// A window is a frame count, so a slow grid stretches it: the features need
/// [`detect::window_slots_without_slack`] valid slots, and at 1 pps that is twelve seconds
/// of history. Nothing on the screen shows that — the tool simply keeps answering, now
/// about a room that left a while ago, which is also what stamps 低置信 onto most of those
/// answers. The summary block is the wrong host for this warning: it fires when the room
/// *cannot* answer, and here the room answers, badly.
///
/// Three things keep it from becoming the new wallpaper, all learned the hard way:
///
/// * keyed on the **situation** (grid, window in force) and not on any measured rate. A
///   key built from the live sample rate changes on every tick — the rate breathes by a
///   frame per second — and the note came back twenty times a minute.
/// * silent unless the latency at least doubled *and* reached three seconds. A 1 s window
///   becoming 2 s at a 6 pps grid is the retune doing its job, and the `[rate]` line that
///   just printed already gives the self-consistent pair to pin.
/// * it quotes no rate from this link. A burst-fed board delivering 57 packets/s in 6
///   clusters/s was told `--pps 55` by the first version of this note, which would have
///   widened the window to 55 slots the link cannot fill — advice contradicting, in the
///   same second, the summary's own "this grid was chosen on purpose".
///
/// Returns the key it was printed under so the caller can deduplicate.
fn window_stretch_note(cfg: &detect::Config, want_ms: u32) -> Option<((u32, u32), String)> {
    let want = want_ms.max(1);
    // Half again as long is the retune working; the operator has that in front of them
    // from the `[rate]` line. Speak when the verdict's floor has doubled and is now long
    // enough to be the thing they are misreading the screen by.
    if cfg.window_ms < want.saturating_mul(2) || cfg.window_ms < 3_000 {
        return None;
    }
    let slots = detect::window_slots_without_slack() as u32;
    // What the requested window would physically require, in the only unit the grid is
    // sized to: distinct arrival events per second, not packets.
    let need_pps = (1000.0 * slots as f64 / want as f64).ceil() as u32;
    let key = (cfg.target_pps, cfg.window_ms);
    let note = format!(
        "    WARNING: {} pps 的栅格下窗口最短只能到 {:.1}s（特征至少要 {slots} 格有效采样），你要的是 \
         {want} ms — 每条判定说的都是 {:.1}s 前的房间，低置信与判决来回跳多半就是这么来的。要 {want} ms \
         的窗，发送端得给出 ≥{need_pps} pps 的**有效事件**（现在 {grid}）；提不上去就接受这个延迟。\
         别按包速率钉栅格：突发链路里包速率远高于事件节拍，那样窗口只会填不满（[rate] 行的簇/秒才是这里的节拍）。",
        cfg.target_pps,
        cfg.window_ms as f64 / 1000.0,
        cfg.window_ms as f64 / 1000.0,
        grid = cfg.target_pps,
    );
    Some((key, note))
}

/// The answer in the only form that earns a line: the words the line is built from,
/// plus the calibration countdown in eighths so a several-second warm-up announces
/// itself a few times rather than four times a second. Two ticks with the same key print
/// the same sentence, which is the sentence the operator already read.
type VerdictKey = (bool, bool, u8, bool, bool, bool, Option<detect::Direction>);

fn verdict_key(row: &Row, presence_only: bool) -> VerdictKey {
    let Some(eval) = row.eval.as_ref() else {
        return (false, false, 0, false, false, false, None);
    };
    // A placeholder level answers, so the countdown has to keep running underneath the
    // answer: it is how the operator sees 未标定 about to disappear.
    let countdown = if eval.presence_calibrated
        && eval.presence_base_source != Some(detect::BaseSource::Provisional)
    {
        0
    } else {
        let (got, need) = eval.presence_calibration;
        (got.saturating_mul(8) / need.max(1)).min(7) as u8
    };
    (
        eval.presence_calibrated,
        eval.presence_base_source == Some(detect::BaseSource::Provisional),
        countdown,
        eval.presence,
        !presence_only && eval.motion,
        eval.noisy_link || eval.low_confidence(),
        eval.direction,
    )
}

/// One report line: what this host decided this tick, or why it refused to.
///
/// `presence_only` is `--presence-only`. It drops the three motion columns — the 运动/空闲
/// word, the `链路差` flag (a statement about the motion threshold, not about the link or the
/// room), and the `p= bar=` pair — because the bar they are read against is the factory one by
/// definition in that mode and has never been fitted to anything. The 有人/无人 word is
/// unaffected: presence scores the room's level and never consulted the motion verdict.
fn render(row: &Row, stats: &source::Stats, presence_only: bool) -> String {
    let host = match &row.eval {
        Some(eval) => {
            // 校准中 carries its own countdown: the operator can then tell a
            // calibrating tool from a stuck one, which the bare label could not
            // while it covered a quarter of the run.
            let (presence, code) = if !eval.presence_calibrated {
                let (got, need) = eval.presence_calibration;
                (format!("校准中{got}/{need}"), "90")
            } else if eval.presence_base_source == Some(detect::BaseSource::Provisional) {
                // The verdict is real, the level under it is not: same words, in yellow,
                // with the countdown that ends when this room's own level freezes.
                let (got, need) = eval.presence_calibration;
                let word = if eval.presence { "有人" } else { "无人" };
                (format!("{word}·未标定{got}/{need}"), "1;33")
            } else if eval.presence {
                ("有人".to_string(), "1;35")
            } else {
                ("无人".to_string(), "90")
            };
            // Assembled in parts rather than one `format!`, because `--presence-only` drops
            // three of the four pieces and an empty piece would leave both a stray space and
            // an empty ANSI pair on the line.
            let mut line = format!("本机: {}", paint(&presence, code));
            match eval.direction {
                Some(detect::Direction::Approaching) => line.push_str(" 靠近趋势"),
                Some(detect::Direction::Receding) => line.push_str(" 远离趋势"),
                None => {}
            }
            if presence_only {
                // Confidence still belongs to this verdict: a window too thin to score is a
                // statement about 有人/无人, not about the motion bar.
                if eval.low_confidence() {
                    line.push_str(&paint(" 低置信", "33"));
                }
            } else {
                line.push(' ');
                line.push_str(&paint(
                    if eval.motion { "运动" } else { "空闲" },
                    if eval.motion { "1;31" } else { "32" },
                ));
                line.push_str(&if eval.noisy_link {
                    paint(" 链路差", "33")
                } else if eval.low_confidence() {
                    // Sparse window: the verdict is still shown, but the tick is not
                    // counted with the scored ones in the summary.
                    paint(" 低置信", "33")
                } else {
                    String::new()
                });
                // Both bars in one glance. The question an operator can answer standing in the
                // room is not whether the verdict looks right but whether the level underneath
                // it comes back under the bar that releases once they stop moving — if it does
                // not, the room rests inside the hysteresis band and MOTION would hold for the
                // rest of the run (see `Detector::release_bar`).
                line.push_str(&paint(
                    &format!(" p={:.3} bar={:.3}", eval.prob, eval.release_bar),
                    "90",
                ));
            }
            line
        }
        None => {
            // Name the rule that blocked the verdict (see `blocked_reason`), then back it
            // with the link figures that answer whether the tool itself is broken: where the
            // dropped frames went, and what the packet rate versus the distinct-sample rate
            // says about the stream.
            let block = blocked_reason(row);
            // Copies of one sample, counted only when present: the difference
            // between "the link is dropping measurements" and "the link is
            // delivering the same measurement four times" is invisible in the two
            // rates above, and the two faults need opposite fixes.
            let dups = if stats.payload_repeats == 0 {
                String::new()
            } else {
                format!(
                    " 逐字节重复={}({:.0}%)",
                    stats.payload_repeats,
                    100.0 * stats.payload_repeat_share()
                )
            };
            paint(
                &format!(
                    "本机: 不计分({block} | 包 {:.1}/秒 采样 {:.1}/秒 重复ts={}{dups} | 掉帧 超量={} \
                     迟到={} 无效={})",
                    stats.arrival_pps(),
                    stats.sample_pps(),
                    stats.ts_repeats,
                    stats.excess,
                    stats.stale,
                    stats.invalid_samples,
                ),
                "90",
            )
        }
    };
    format!(
        "[{:7.2}s] {} {}",
        row.t_s,
        paint(&mac_str(&row.mac), "1;34"),
        host
    )
}

const CSV_HEADER: &str = "t_s,mac,host_state,prob,logit,threshold,threshold_source,autocorr,\
iqr_over_mean,occupancy,valid,window,calibrated,noisy_link,host_presence_score,host_presence,\
raw_frames,result_frames,admitted,stale,excess,invalid_samples,\
layout_errors,gap_clears,seq_gap_events,lost_frames,effective_pps,grid_pps,retargets,\
host_low_conf,pps_sample,ts_repeats,host_jitter,fusion,host_raw,jitter_slots,jitter_confident,evidence_held,host_release,presence_base,presence_base_src,presence_energy,presence_rest_energy,presence_reference,presence_fresh,direction\n";

fn opt_str(value: Option<String>) -> String {
    value.unwrap_or_default()
}

fn flag(value: bool) -> &'static str {
    if value {
        "1"
    } else {
        "0"
    }
}

/// One CSV row: the host verdict, the raw features behind it, and the link health,
/// so an offline read of the file needs no other context.
fn csv_line(row: &Row, stats: &source::Stats, grid_pps: u32) -> String {
    let eval = row.eval.as_ref();
    let motion = eval.filter(|e| e.motion_available);
    [
        format!("{:.3}", row.t_s),
        mac_str(&row.mac),
        motion.map(|e| state_label(e.motion).to_string())
            .unwrap_or_default(),
        opt_str(motion.map(|e| format!("{:.6}", e.prob))),
        opt_str(motion.map(|e| format!("{:.6}", e.logit))),
        opt_str(motion.map(|e| format!("{:.6}", e.threshold))),
        motion.map(|e| e.threshold_source.to_string())
            .unwrap_or_default(),
        opt_str(
            eval.and_then(|e| e.autocorr)
                .map(|value| format!("{:.6}", value)),
        ),
        opt_str(
            eval.and_then(|e| e.iqr)
                .map(|value| format!("{:.6}", value)),
        ),
        opt_str(eval.map(|e| format!("{:.3}", e.occupancy))),
        opt_str(eval.map(|e| e.valid.to_string())),
        opt_str(eval.map(|e| e.window.to_string())),
        opt_str(motion.map(|e| flag(e.calibrated).to_string())),
        opt_str(eval.map(|e| flag(e.noisy_link).to_string())),
        opt_str(eval.map(|e| format!("{:.4}", e.drift))),
        opt_str(
            eval.filter(|e| e.presence_calibrated)
                .map(|e| flag(e.presence).to_string()),
        ),
        stats.raw_frames.to_string(),
        stats.result_frames.to_string(),
        stats.admitted.to_string(),
        stats.stale.to_string(),
        stats.excess.to_string(),
        stats.invalid_samples.to_string(),
        stats.layout_errors.to_string(),
        stats.gap_clears.to_string(),
        stats.seq.gap_events.to_string(),
        stats.seq.lost_frames.to_string(),
        format!("{:.2}", stats.effective_pps()),
        // Forensics for the two rules that can silently change what a row means:
        // the grid the window and lag were counted in (auto may have retuned it
        // mid-run), and whether this tick was too thin to score.
        grid_pps.to_string(),
        stats.retargets.to_string(),
        eval.map(|e| flag(e.low_confidence()).to_string())
            .unwrap_or_default(),
        // Packet rate and distinct-sample rate per row: when they diverge, the
        // window's missing slots are duplicates rather than unmeasured time.
        format!("{:.2}", stats.sample_pps()),
        stats.ts_repeats.to_string(),
        // Appended at the end rather than inserted, so a capture taken before this
        // column existed stays column-for-column readable. `host_jitter` is the
        // window median the jitter fusion actually scored, which is what a later
        // refit has to be fitted on; `fusion` says whether that number or the ratio
        // pair owned this tick's threshold.
        eval.and_then(|e| e.jitter)
            .map(|value| format!("{:.6}", value))
            .unwrap_or_default(),
        motion.map(|e| e.fusion.label().to_string())
            .unwrap_or_default(),
        // The per-tick state before the hit-count debounce, which the README
        // documents and an offline look at the debouncing needs: `host_state` lags
        // this by `--on-hits`/`--off-hits` ticks by design.
        motion.map(|e| flag(e.raw_motion).to_string())
            .unwrap_or_default(),
        // How much of the window the scored statistic was built from, against the bar that
        // window was judged by, and whether this tick rode a held value. These three are what
        // separate "the room was still" from "the feature packets did not arrive" in an
        // offline look, which is the confusion this change set out to remove; the bar has to
        // be recorded because it is derived from the rate this link delivers, so the same
        // report count is thin evidence on one device and a full window on another.
        opt_str(eval.map(|e| e.jitter_slots.to_string())),
        opt_str(eval.map(|e| e.jitter_confident.to_string())),
        eval.map(|e| flag(e.evidence_held).to_string())
            .unwrap_or_default(),
        // The bar this tick would have released against, recorded rather than left to be
        // recomputed: it is anchored to the level the room is seen at rest, which only the
        // running detector knows. Scoring a capture's episode boundaries needs it — see the
        // README's "Scoring the verdict".
        motion.map(|e| format!("{:.6}", e.release_bar))
            .unwrap_or_default(),
        // The level `host_presence_score` is a ratio of, so the presence score can be read
        // offline against the entry bar without the room file beside the capture. Empty while
        // the baseline is still collecting, like the verdict beside it: a number the
        // detector has not measured yet must not look like a measurement of zero.
        eval.filter(|e| e.presence_calibrated)
            .map(|e| format!("{:.6}", e.presence_base))
            .unwrap_or_default(),
        // Whether that level measured this room or is only standing in for one nobody has: an
        // offline pass cannot tell a measured 0.05 from a shipped 0.05, and verdicts taken on
        // the two deserve different trust. `restored` and `measured` are both measurements —
        // of this room, just by an earlier or this run.
        eval.and_then(|e| e.presence_base_source)
            .map(|src| src.as_str().to_string())
            .unwrap_or_default(),
        // Keep the recent-quarter diagnostic alongside the whole-window score input.
        eval.filter(|e| e.presence_calibrated)
            .map(|e| format!("{:.6}", e.presence_energy))
            .unwrap_or_default(),
        eval.filter(|e| e.presence_calibrated)
            .map(|e| format!("{:.6}", e.presence_rest_energy))
            .unwrap_or_default(),
        opt_str(eval.filter(|e| e.presence_calibrated)
            .map(|e| format!("{:.6}", e.presence_reference))),
        eval.map(|e| flag(e.presence_fresh)).unwrap_or_default().to_string(),
        match eval.and_then(|e| e.direction) {
            Some(detect::Direction::Approaching) => "approaching",
            Some(detect::Direction::Receding) => "receding",
            None => "",
        }.to_string(),
    ]
    .join(",")
}

fn private_csv_options() -> std::fs::OpenOptions {
    let mut options = std::fs::OpenOptions::new();
    options.append(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    options
}

fn open_csv(path: &std::path::Path) -> io::Result<LineWriter<File>> {
    let file = match std::fs::symlink_metadata(path) {
        Ok(metadata) => {
            if !metadata.is_file() {
                return Err(io::Error::new(io::ErrorKind::InvalidInput, "CSV must be a regular file"));
            }
            let reader = BufReader::new(File::open(path)?);
            let mut header = Vec::new();
            reader.take((CSV_HEADER.len() + 2) as u64).read_until(b'\n', &mut header)?;
            if !header.is_empty() && header != CSV_HEADER.as_bytes() {
                let mut index = 0;
                let archive = loop {
                    let mut name = path.as_os_str().to_os_string();
                    name.push(format!(".legacy.{index}"));
                    let candidate = PathBuf::from(name);
                    match std::fs::symlink_metadata(&candidate) {
                        Err(err) if err.kind() == io::ErrorKind::NotFound => break candidate,
                        Ok(_) => index += 1,
                        Err(err) => return Err(err),
                    }
                };
                std::fs::rename(path, &archive)?;
                eprintln!("[csv] 旧列格式已保存在 {}", archive.display());
                private_csv_options().create_new(true).open(path)?
            } else {
                private_csv_options().open(path)?
            }
        }
        Err(err) if err.kind() == io::ErrorKind::NotFound => {
            private_csv_options().create_new(true).open(path)?
        }
        Err(err) => return Err(err),
    };
    let mut writer = LineWriter::new(file);
    if writer.get_ref().metadata()?.len() == 0 {
        writer.write_all(CSV_HEADER.as_bytes())?;
    }
    Ok(writer)
}

fn comparable_path(path: &std::path::Path) -> PathBuf {
    if let Ok(canonical) = path.canonicalize() {
        return canonical;
    }
    if let Some(name) = path.file_name() {
        let parent = path.parent().filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| std::path::Path::new("."));
        if let Ok(canonical) = parent.canonicalize() {
            return canonical.join(name);
        }
    }
    path.to_path_buf()
}

fn validate_state_paths(args: &Args) -> Result<(), &'static str> {
    let room = comparable_path(&args.room_file);
    if let Some(csv) = &args.csv {
        let mut rotated_name = csv.as_os_str().to_os_string();
        rotated_name.push(".1");
        for path in [comparable_path(csv), comparable_path(&PathBuf::from(rotated_name))] {
            if path == room {
                return Err("CSV and its rotation must be separate from the room file");
            }
        }
    }
    Ok(())
}

fn next_eval_after(deadline: Instant, now: Instant, period: Duration) -> Instant {
    // Advance by whole configured periods. Skip missed ticks without shifting
    // the phase or running consecutive evaluations on the same samples.
    let lag = now.duration_since(deadline).as_nanos() % period.as_nanos();
    now + (period - Duration::from_nanos(lag as u64))
}

fn main() {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut args = match parse_args(&argv) {
        Ok(args) => args,
        Err(err) if err == HELP => {
            print!("{USAGE}");
            return;
        }
        Err(err) => {
            eprintln!("error: {err}\n\n{USAGE}");
            std::process::exit(2);
        }
    };

    if args.only_peer.is_none() {
        if let Some(peer) = std::env::var_os("CSI_ONLY_PEER") {
            args.only_peer = peer.to_str().and_then(|peer| peer.parse().ok());
            if args.only_peer.is_none() {
                eprintln!("error: CSI_ONLY_PEER must be an IP address");
                std::process::exit(2);
            }
        }
    }
    if let Err(err) = validate_state_paths(&args) {
        eprintln!("error: {err}");
        std::process::exit(2);
    }
    let bind = args.listen.clone();
    let port = args.port;
    let dropped = Arc::new(AtomicU64::new(0));
    let boot = Instant::now();
    let receiver = match spawn_reader(&bind, port, args.only_peer, Arc::clone(&dropped)) {
        Ok(receiver) => receiver,
        Err(err) => {
            eprintln!("error: cannot bind {bind}:{port}: {err}");
            eprintln!("       (port already in use? another listener? try --port 5006)");
            std::process::exit(2);
        }
    };

    let csv = match args.csv.as_deref().map(open_csv).transpose() {
        Ok(writer) => writer,
        Err(err) => {
            eprintln!("error: cannot open CSV: {err}");
            std::process::exit(2);
        }
    };

    // Read the room file before the first frame, not at exit: a device that transmits
    // immediately has to be built already anchored, or the saved level would arrive one
    // verdict too late to be worth having.
    let (profiles, room_warnings) = match room::load(&args.room_file) {
        Ok(loaded) => loaded,
        Err(err) => {
            eprintln!("error: 房间特征文件读不了: {err}");
            std::process::exit(2);
        }
    };
    for warning in room_warnings {
        eprintln!("[room] {warning}");
    }

    // Presence's confirm/release counts, resolved once so the banner and the detector read the
    // same numbers. Unnamed, they are sized to the window named here; a grid retune that changes
    // the window re-derives them (see the retune in `on_frame`).
    let (presence_on_ticks, presence_off_ticks) = presence_ticks(
        args.presence_hold_ms,
        args.presence_release_ms,
        args.eval_ms,
        args.window_ms,
    );
    let cfg = Config {
        target_pps: args.target_pps.unwrap_or(AUTO_START_PPS),
        window_ms: args.window_ms,
        eval_ms: args.eval_ms,
        hampel: args.hampel,
        hampel_window: 7,
        hampel_nsigma: 5.0,
        base_threshold: args.threshold,
        lag_slots: args.lag_slots,
        // Hit counts come from the time the operator asked for, not from a tick count
        // that drifts when `--eval-ms` changes. An explicit `--on-hits`/`--off-hits`
        // still wins, for anyone reproducing an upstream run tick for tick.
        on_hits: args
            .on_hits
            .unwrap_or_else(|| hits_for(args.hold_ms, args.eval_ms)),
        off_hits: args
            .off_hits
            .unwrap_or_else(|| hits_for(args.release_ms, args.eval_ms)),
        presence_wait_still: args.calibrate && !baseline_run(&args) && !args.assume_empty,
        presence_allow_provisional: false,
        presence_follows_motion: args.presence_follows_motion,
        // In a collection run the level is frozen from the window the operator asked for, so
        // a 30 s collection stores the q25 of 30 s rather than of its first 6 s.
        presence_calibration_ticks: if baseline_run(&args) {
            baseline_presence_ticks(args.collect_s, args.eval_ms)
        } else {
            detect::PRESENCE_CALIBRATION_TICKS
        },
        // Presence's operating points, verbatim unless the operator named them. Both belong
        // to the room and the link rather than to the algorithm: the band is a fraction of
        // this room's resting level, and the counts are ticks of this run's cadence.
        presence_enter: args.presence_enter,
        presence_exit: args.presence_exit,
        presence_on_ticks,
        presence_off_ticks,
        direction_polarity: args.direction_polarity,
        presence_only: args.presence_only,
    };
    let mut app = App {
        args,
        cfg,
        sources: BTreeMap::new(),
        tallies: BTreeMap::new(),
        parse_errs: HashMap::new(),
        csv,
        dropped,
        list_stats: BTreeMap::new(),
        boot,
        ticks: 0,
        datagrams: 0,
        // No block has been printed yet, so the first summary of a run is always full.
        summary_state: None,
        verdict_shown: BTreeMap::new(),
        blocked_now: BTreeMap::new(),
        no_data_hinted: false,
        blocked_shown: BTreeMap::new(),
        summary_notes: BTreeMap::new(),
        window_notes: BTreeMap::new(),
        profiles,
        room_injected: BTreeSet::new(),
        stall_hinted: BTreeSet::new(),
        room_written: BTreeSet::new(),
        room_failed: false,
        warmup_until: None,
        warm_drops: 0,
        aged_drops: 0,
    };

    if !app.args.quiet {
        println!("bound {bind}:{port}, waiting for CSIU / ADR-018 datagrams (Ctrl+C to stop)");
        if app.args.list {
            println!("  --list: header dump only, no detector is run");
        } else {
            println!(
                "  window={}ms target_pps={} eval={}ms hampel={} threshold={:.5} lag_slots={}",
                app.args.window_ms,
                match app.args.target_pps {
                    Some(pps) => pps.to_string(),
                    None => format!("auto(起 {AUTO_START_PPS} → 实测后重设一次)"),
                },
                app.args.eval_ms,
                if app.args.hampel { "on(7,5σ)" } else { "off" },
                app.args.threshold,
                app.args.lag_slots,
            );
            println!(
                "  判定时间: hold={}ms → {} tick, release={}ms → {} tick（释放下限 {} tick 兜底）",
                app.args.hold_ms,
                app.cfg.on_hits,
                app.args.release_ms,
                app.cfg.off_hits,
                detect::FW_HOST_HOLD_TICKS
            );
            // Calibration is the one rule whose input the operator can control, and the
            // only way to know it is running is that the verdict is not yet the room's
            // own. Said once, up front, instead of a `cal=false` that has to be decoded.
            println!(
                "  本机阈值: 约 {:.0}s（{} 个评估）后由本房间标定。开机**不需要**保持房间不动：标定窗里混入走动\
                 就整窗丢弃、等下一次静止再做，期间沿用出厂阈值 {:.4}；房间始终没有静止段，就一直用出厂值",
                detect::CALIBRATION_SAMPLES_NEEDED as f64 * app.args.eval_ms as f64 / 1000.0,
                detect::CALIBRATION_SAMPLES_NEEDED,
                // The bar this run actually scores against until the room calibrates:
                // `--threshold` when given, the shipped fusion constant otherwise.
                // Naming another fusion's constant here once read 0.0603 while the very
                // next line printed thr=0.6622.
                app.args.threshold,
            );
            // Presence needs one number no algorithm can invent: the level this room sits at when
            // nobody moves. Say where it came from, because 有人/无人 means something
            // different when it is this run's measurement, an older run's, or a file from
            // a room that has since been re-furnished.
            let ticks = app.cfg.presence_calibration_ticks;
            let room_path = app.args.room_file.display().to_string();
            // The default run is a measurement with a deadline, and an operator who typed it
            // expecting a monitor needs to see that before the first line of data: the
            // silence is why nothing prints for ten seconds, and the window is why it stops.
            if baseline_run(&app.args) {
                println!(
                    "  采集计划: 先静默 {:.0}s（期间丢弃数据、不计入任何统计），再采集 {:.0}s 定空闲标准，\
                     然后打印结果并退出；要改节奏就 --warmup-s / --collect-s",
                    app.args.warmup_s,
                    app.args.collect_s
                );
            } else if app.args.warmup_s > 0.0 && !app.args.list {
                println!(
                    "  静默: 前 {:.0}s 收到的数据一律丢弃（不进栅格、窗口与静止电平），之后才开始判定",
                    app.args.warmup_s
                );
            }
            if app.args.calibrate {
                let rule = if !app.cfg.presence_wait_still {
                    "接收新的合格 CSI 窗口"
                } else if app.args.presence_only {
                    "接收电平稳定的新 CSI 窗口"
                } else {
                    "接收电平稳定且运动判决为空闲的新 CSI 窗口"
                };
                println!(
                    "  空房采集: {rule}，目标 {ticks} 个新评估，保存 q25/q95 到 {room_path}"
                );
            } else {
                println!(
                    "  房间特征: {room_path} 中有 {} 台设备的基线。新设备先采 {ticks} 个评估，                     所得基线在本次运行使用。空房时可用 --collect 保存基线。",
                    app.profiles.len(),
                );
            }
            println!(
                "  存在判定: {}｜门槛 +{:.1}% / 释放 +{:.1}%，确认 {} tick（{:.1} 秒）、释放 {} tick（{:.1} 秒）",
                if app.cfg.presence_follows_motion {
                    "能量抬升 + 0.5×运动判决滑动平均（上游口径）"
                } else {
                    "只看本房间静止电平之上的能量抬升，不掺运动判决"
                },
                app.cfg.presence_enter * 100.0,
                app.cfg.presence_exit * 100.0,
                app.cfg.presence_on_ticks,
                app.cfg.presence_on_ticks as f64 * app.cfg.eval_ms as f64 / 1000.0,
                app.cfg.presence_off_ticks,
                app.cfg.presence_off_ticks as f64 * app.cfg.eval_ms as f64 / 1000.0,
            );
            // Say so once, in the same words the operator will look for afterwards: without
            // this line the screen simply stops showing 运动, which reads like a link fault.
            if app.cfg.presence_only {
                println!(
                    "  运动判定: 本次不判（默认只判 有人/无人）——不标定运动门限，判定行不出现 运动/空闲 与 \
                     p/bar；要把那一栏拿回来加 --with-motion（或任一运动旋钮，如 --threshold）。"
                );
            }
            // Unnamed is sized to the window now, so this fires only for a debounce chosen by hand:
            // the tool no longer knows better, it only knows when the two disagree.
            if app.args.window_ms as u64 >= 5000
                && (app.args.presence_hold_ms.is_some() || app.args.presence_release_ms.is_some())
            {
                eprintln!(
                    "[warn] presence debounce was set by hand to {:.1}s/{:.1}s while its window \
                     describes {:.0}s of room — the verdict can change faster than the \
                     measurement it reads. Leave either one unnamed to size it to the window.",
                    app.cfg.presence_on_ticks as f64 * app.cfg.eval_ms as f64 / 1000.0,
                    app.cfg.presence_off_ticks as f64 * app.cfg.eval_ms as f64 / 1000.0,
                    app.args.window_ms as f64 / 1000.0,
                );
            }
            // A grid the operator pinned is known from the first second, so it can be warned about now;
            // an auto run has not chosen one yet and hears this from its first retune instead.
            if app.cfg.target_pps != 100 && app.args.target_pps.is_some() && app.args.verbose {
                eprintln!("{}", weights_note(app.cfg.target_pps));
            }
            // The occupancy rule and the features' sample floor only agree once the window
            // holds about twelve slots. Below that the absolute floor decides, and an
            // operator reading "需 6 槽" is being told a requirement the code does not
            // apply — this is what let a real device print 不计分 indefinitely. Read
            // from the config, not from the sources: no source exists until the first
            // packet arrives, and this has to be said before then.
            {
                let cfg = &app.cfg;
                let slots = (cfg.window_ms as u64 * cfg.target_pps as u64 / 1_000) as usize;
                let slack = detect::window_slots_without_slack();
                if slots < slack {
                    println!(
                        "  [warn] 窗口只有 {slots} 槽（{} pps × {} ms），不足 {slack} 槽：两个特征各需 \
                         ≥{} 个有效样本，实际要 {:.0}% 占用才出分，占用率门槛在此形同虚设；\
                         建议 --window-ms ≥ {}",
                        cfg.target_pps,
                        cfg.window_ms,
                        detect::FEATURE_MIN_SAMPLES,
                        100.0 * detect::FEATURE_MIN_SAMPLES as f64 / slots.max(1) as f64,
                        detect::window_ms_for_slots(cfg.target_pps, detect::window_slots_without_slack())
                    );
                }
            }
        }
    }

    let started = Instant::now();
    let gap = Duration::from_millis(app.cfg.eval_ms as u64);
    let mut next_eval = started + gap;
    // The start-up silence, available to either mode and off by default. The window holds only
    // ordinary seconds of this link: the driver re-broadcasting, the auto grid taking its
    // first reading and the room settling after the tool attached all describe the start,
    // not the room.
    if !app.args.list && app.args.warmup_s > 0.0 {
        app.warmup_until = Some(started + Duration::from_secs_f64(app.args.warmup_s));
    }
    // Whichever deadline arrives first ends the run: the operator's `--duration`, or the end
    // of the collection window (silence included, since nothing is measured during it).
    let collect_limit = if baseline_run(&app.args) {
        // One evaluation gap of grace. The tick that freezes the level is the last one the
        // window can produce, and waking a millisecond early would end the run reporting a
        // collection one sample short of the count it asked for.
        Duration::from_secs_f64(app.args.warmup_s + app.args.collect_s) + gap
    } else {
        Duration::MAX
    };
    let limit = if app.args.duration_s > 0.0 {
        Duration::from_secs_f64(app.args.duration_s).min(collect_limit)
    } else {
        collect_limit
    };
    // A collection run otherwise prints nothing at all until its report, which reads as a hang
    // on a terminal (see `collect_progress`). One line every ten seconds is the least that
    // answers "is it stuck?" without becoming the thing the operator reads instead of the room.
    let collecting = baseline_run(&app.args);
    let notice_gap = Duration::from_secs(10);
    let mut last_notice: Option<Instant> = None;
    let mut list_report_at = started;

    'run: loop {
        // A busy socket still gives the evaluation clock and the deadline a turn.
        for _ in 0..32 {
            if !app.args.list && Instant::now() >= next_eval {
                break;
            }
            match receiver.try_recv() {
                Ok(datagram) => app.handle(datagram),
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => break 'run,
            }
        }

        let now = Instant::now();
        // The silence is over on the clock, not on the last datagram: with no traffic at all
        // it still has to end, or nothing would ever be measured.
        if let Some(until) = app.warmup_until {
            if now >= until {
                app.warmup_until = None;
            }
        }
        if collecting && last_notice.map_or(true, |then| now - then >= notice_gap) {
            last_notice = Some(now);
            let (devices, collected) = app.presence_collection_progress();
            println!(
                "{}",
                collect_progress(
                    now.duration_since(started).as_secs_f64(),
                    app.args.warmup_s,
                    app.warmup_until.is_some(),
                    devices,
                    // The silence window's drops count as "the air delivered": without
                    // them a collect that heard 648 frames announced that no device was
                    // broadcasting at all.
                    app.datagrams + app.warm_drops,
                    collected,
                )
            );
        }
        if !app.args.list && now >= next_eval {
            next_eval = next_eval_after(next_eval, now, gap);
            if app.warmup_until.is_none() {
                app.tick();
            }
        }
        if app.args.list && !app.args.quiet && now.duration_since(list_report_at) >= Duration::from_secs(5) {
            app.list_interval(now.duration_since(list_report_at));
            list_report_at = now;
        }
        if now - started >= limit {
            break;
        }

        let now = Instant::now();
        let wait = if app.args.list {
            gap
        } else {
            next_eval.saturating_duration_since(now)
        };
        if wait.is_zero() {
            continue;
        }
        if let Ok(datagram) = receiver.recv_timeout(wait) {
            app.handle(datagram);
        }
    }

    if app.args.list {
        app.list_report();
    } else if baseline_run(&app.args) {
        // What the collection run learned about the room is its whole output; the arrival
        // bookkeeping of `summary_final` would bury the one number it was run for. Nothing
        // measured is a failed run, and scripts get to see that in the exit status.
        // The deadline is what ends collection, so every window's level is frozen from the
        // evaluations it managed to score before freezing the report. The room file is
        // normally written from inside the tick loop the moment a level freezes; a window
        // that ends short of its target freezes here instead, so the same write has to be
        // offered here — otherwise a run that measured the room reports exactly that and
        // leaves nothing on disk.
        let mut fresh_rooms: Vec<([u8; 6], room::Profile)> = Vec::new();
        for (mac, source) in app.sources.iter_mut() {
            if !source.det.finish_presence_collection() {
                continue;
            }
            if app.room_written.contains(mac) || app.room_injected.contains(mac) {
                continue;
            }
            if let Some(profile) = room_profile(source) {
                fresh_rooms.push((*mac, profile));
            }
        }
        app.persist_rooms(fresh_rooms);
        if !app.baseline_report(started.elapsed()) {
            std::process::exit(3);
        }
    } else {
        app.summary_final();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use csiu::{DATA_TYPE_INT8, HEADER_LEN, MAGIC, TYPE_RAW, TYPE_RESULT, VERSION};

    fn argv(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_string).collect()
    }

    /// The grid is sized to the link and the window is counted in slots, so a slow link
    /// silently lengthens the window every verdict is made on. That has to be said out loud:
    /// a verdict line cannot show it, and the summary block only fires when the room cannot
    /// answer at all — this room answers, about a room that left.
    ///
    /// And it has to be said **once**. The first version keyed the note on the advice it
    /// printed, that advice being derived from the live sample rate, and the rate breathes
    /// by a frame per second: twenty lines a minute on the bench board, which is the wall
    /// this change exists to take down. So the key is the situation, the gate is a verdict
    /// floor of at least 3 s *and* at least double what was asked for, and the sentence
    /// quotes no rate measured from the link — telling a board delivering 57 packets in 6
    /// clusters/s to pass `--pps 55` would have widened the window to 55 slots the link
    /// cannot fill, contradicting the summary's own "this grid was chosen on purpose" in
    /// the same second.
    #[test]
    fn evaluation_skips_missed_ticks_without_drifting() {
        let scheduled = Instant::now();
        let period = Duration::from_millis(250);
        let late = scheduled + Duration::from_millis(810);
        assert_eq!(
            next_eval_after(scheduled, late, period),
            scheduled + Duration::from_millis(1000)
        );
        assert_eq!(next_eval_after(scheduled, scheduled, period), scheduled + period);
    }

    #[test]
    fn a_stretched_window_is_mentioned_once_per_situation_and_never_nudges_the_rate() {
        let slow = detect::Config {
            target_pps: 1,
            window_ms: 12_000,
            ..detect::Config::default()
        };
        let (key, note) = window_stretch_note(&slow, 1_000).expect("12 s of history is news");
        assert_eq!(key, (1, 12_000), "keyed on grid and window alone");
        assert!(note.contains("12.0s 前的房间"), "says how stale: {note}");
        assert!(
            note.contains("≥12 pps 的**有效事件**"),
            "prices the asked-for window in events, not packets: {note}"
        );
        assert!(
            !note.contains("--pps 12"),
            "must not hand out a grid the link cannot fill: {note}"
        );
        // The note is one logical line: a stray escape in the continuation shows up on
        // the terminal as a literal backslash, which is how the first build read.
        assert!(
            !note.contains('\\'),
            "no escape artifacts in the sentence: {note}"
        );
        assert_eq!(
            note.lines().count(),
            1,
            "one line, not a wrapped paragraph: {note}"
        );

        // 1 s → 2 s at a 6 pps grid is the retune doing its job, and the `[rate]` line
        // that just printed already stated the self-consistent pair. This is the case
        // that printed twice a second before the gate existed.
        let retuned = detect::Config {
            target_pps: 6,
            window_ms: 2_000,
            ..detect::Config::default()
        };
        assert_eq!(
            window_stretch_note(&retuned, 1_000).map(|(key, _)| key),
            None,
            "a window that merely doubled stays quiet"
        );

        // The window that was configured needs no explaining, and saying it would be noise.
        let as_configured = detect::Config {
            target_pps: 20,
            window_ms: 1_000,
            ..detect::Config::default()
        };
        assert!(
            window_stretch_note(&as_configured, 1_000).is_none(),
            "a window that is what was asked for stays quiet"
        );
    }

    #[test]
    fn silence_is_explained_and_distinguishes_the_two_kinds() {
        // Two empty seconds at the default cadence are still plausibly "still starting".
        assert!(
            no_data_hint(4, 250, 0, 0, None).is_none(),
            "must not warn before the grace period"
        );
        let nothing = no_data_hint(40, 250, 0, 0, None).expect("10 s with no datagram");
        assert!(
            nothing.contains("一个数据报都没收到") && nothing.contains("表头"),
            "{nothing}"
        );
        // Bytes that never parse are a different fault, and saying "no datagram"
        // would send the operator to check a cable that is fine.
        let foreign = no_data_hint(40, 250, 900, 0, Some("bad magic")).expect("bytes, no source");
        assert!(
            foreign.contains("900") && foreign.contains("bad magic"),
            "{foreign}"
        );
        assert!(!foreign.contains("一个数据报都没收到"), "{foreign}");
        assert!(
            no_data_hint(40, 250, 900, 1, Some("bad magic")).is_none(),
            "a source exists, so the run is working"
        );
    }

    #[test]
    fn cli_defaults_match_the_firmware_broadcaster() {
        let args = parse_args(&argv("")).expect("defaults");
        assert_eq!(args.port, 5005, "must match CSI_UDP_BROADCAST_PORT");
        assert_eq!(args.listen, "0.0.0.0");
        assert_eq!(
            args.target_pps, None,
            "the grid must be taken from the stream, not hand-pinned"
        );
        assert_eq!(
            AUTO_START_PPS, 20,
            "the startup grid is the rate the demo firmware broadcasts at"
        );
        assert!(args.hampel);
        assert!((args.threshold - detect::DEFAULT_THRESHOLD).abs() < 1e-9);
    }

    #[test]
    fn cli_accepts_the_documented_options() {
        let args = parse_args(&argv(
            "--port 5006 --pps 20 --threshold 0.4 --no-hampel --duration 30 \
             --only-mac aa:bb:cc:dd:ee:ff --summary-every 0 --verbose",
        ))
        .expect("parse");
        assert_eq!(args.port, 5006);
        assert_eq!(args.target_pps, Some(20));
        assert!(!args.hampel);
        assert_eq!(args.only_mac, Some([0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff]));
        assert_eq!(args.summary_every, 0);
        assert!(args.verbose, "--verbose is a documented flag");
        assert!((args.duration_s - 30.0).abs() < 1e-9);
    }

    /// The link-shape commentary is opt-in: a bare run answers the room and says
    /// nothing about the link. Every one of those four lines fired within ten seconds
    /// of a real MAC-bursting link, in front of the verdict, every run.
    #[test]
    fn the_link_commentary_stays_silence_unless_asked_for() {
        assert!(
            !Args::default().verbose,
            "the default run must not narrate the link"
        );
        assert!(
            !parse_args(&argv("--port 5005")).unwrap().verbose,
            "an ordinary invocation inherits the silence"
        );
    }

    /// Trusting the operator that the room is empty is a property of the *collection*
    /// guard, so it is only accepted where such a guard runs at all.
    #[test]
    fn assuming_an_empty_room_needs_a_run_that_collects_a_baseline() {
        assert!(
            parse_args(&argv("--assume-empty")).is_err(),
            "the monitor has no at-rest guard to drop"
        );
        let collect = parse_args(&argv("--collect --assume-empty")).expect("collection run");
        assert!(collect.assume_empty && collect.collect);
        assert!(
            parse_args(&argv("--calibrate --assume-empty"))
                .expect("explicit calibration")
                .assume_empty
        );
    }

    #[test]
    fn cli_rejects_bad_input_rather_than_guessing() {
        assert!(parse_args(&argv("--pps")).is_err(), "missing value");
        assert!(
            parse_args(&argv("--pps 0")).is_err(),
            "zero rate would divide by zero"
        );
        assert!(parse_args(&argv("--only-mac zz:zz")).is_err(), "bad mac");
        assert!(
            parse_args(&argv("--threshold 1.5")).is_err(),
            "probability out of range"
        );
        assert!(parse_args(&argv("--wat")).is_err(), "unknown option");
        assert_eq!(parse_args(&argv("--help")).unwrap_err(), HELP);
    }

    #[test]
    fn pps_accepts_auto_and_an_explicit_number_alike() {
        assert!(parse_args(&argv("--pps auto"))
            .expect("auto")
            .target_pps
            .is_none());
        assert!(parse_args(&argv("--pps AUTO"))
            .expect("case insensitive")
            .target_pps
            .is_none());
        assert_eq!(
            parse_args(&argv("--pps 16")).expect("number").target_pps,
            Some(16)
        );
        assert!(
            parse_args(&argv("--pps maybe")).is_err(),
            "neither auto nor a rate"
        );
    }

    #[test]
    fn hold_and_release_are_stated_in_time_not_in_ticks() {
        // The shipped operating point: 2 in / 3 out at the 250 ms cadence.
        assert_eq!(hits_for(500, 250), detect::DEFAULT_ON_HITS);
        assert_eq!(hits_for(750, 250), detect::DEFAULT_OFF_HITS);
        // A faster cadence reports sooner but confirms for the same stretch of time,
        // which is the only reason asking for 100 ms is safe: without this the
        // confirmation window would silently shrink to 200 ms.
        assert_eq!(hits_for(500, 100), 5);
        assert_eq!(hits_for(750, 100), 8);
        // A sub-tick window still needs one scored tick before a state may flip.
        assert_eq!(hits_for(50, 250), 1);
        // And the defaults really are the ESPectre state machine.
        let args = Args::default();
        assert_eq!(
            hits_for(args.hold_ms, args.eval_ms),
            detect::DEFAULT_ON_HITS
        );
        assert_eq!(
            hits_for(args.release_ms, args.eval_ms),
            detect::DEFAULT_OFF_HITS
        );
    }

    #[test]
    fn explicit_hit_counts_override_the_time_knobs() {
        let args = parse_args(&argv("--hold-ms 2000 --on-hits 2")).expect("parse");
        let on_hits = args
            .on_hits
            .unwrap_or_else(|| hits_for(args.hold_ms, args.eval_ms));
        let off_hits = args
            .off_hits
            .unwrap_or_else(|| hits_for(args.release_ms, args.eval_ms));
        assert_eq!(on_hits, 2, "an explicit tick count wins");
        assert_eq!(off_hits, 3, "the side left alone follows the time knob");
    }

    #[test]
    fn the_presence_operating_points_are_configurable_and_the_defaults_stand_still() {
        // The bands themselves are untouched by any of this, and naming nothing is now the
        // *recommended* reading: bands as shipped, debounce sized to the window it reads.
        let quiet = Args::default();
        assert_eq!(quiet.presence_enter, detect::PRESENCE_ENTER);
        assert_eq!(quiet.presence_exit, detect::PRESENCE_EXIT);
        assert!(quiet.presence_hold_ms.is_none());
        assert!(quiet.presence_release_ms.is_none());
        // Unnamed is sized to the window the verdict describes: one window to enter, three to
        // release, floored at the shipped counts. The shipped half-second debounce was fitted to
        // a one-second window and is a *duration* now, so a faster cadence buys more ticks
        // rather than a shorter wait.
        assert_eq!(presence_ticks(None, None, 250, 1_000), (4, 5));
        assert_eq!(presence_ticks(None, None, 100, 1_000), (10, 10));
        assert_eq!(
            presence_ticks(None, None, 250, 4_000),
            (16, 16),
            "the window the board's link actually gets: four seconds to claim 有人, four to \
             give it up"
        );
        assert_eq!(
            presence_ticks(None, None, 250, 100),
            (detect::PRESENCE_ENTER_TICKS, detect::PRESENCE_RELEASE_TICKS),
            "a window shorter than the shipped counts never shortens them"
        );

        // A named duration is the duration, read at this run's cadence: three seconds of
        // confirmation is twelve ticks at 250 ms and thirty at 100 ms.
        assert_eq!(
            presence_ticks(Some(3000), Some(15000), 250, 1_000),
            (12, 60)
        );
        assert_eq!(
            presence_ticks(Some(3000), Some(15000), 100, 1_000),
            (30, 150)
        );

        let args = parse_args(&argv(
            "--presence-enter 0.1 --presence-exit 0.04 --presence-release-ms 15000",
        ))
        .expect("parse");
        assert_eq!(args.presence_enter, 0.1);
        assert_eq!(args.presence_exit, 0.04);
        assert_eq!(args.presence_hold_ms, None);
        assert_eq!(args.presence_release_ms, Some(15000));

        // The one configuration that cannot work is refused rather than run: a release line at
        // or above the entry line is a comparator, and the operator would meet it as flapping.
        for bad in [
            "--presence-enter 0.02 --presence-exit 0.05",
            "--presence-enter 0.05 --presence-exit 0.05",
            "--presence-enter 1.5",
            "--presence-exit -0.1",
        ] {
            assert!(parse_args(&argv(bad)).is_err(), "{bad} must be refused");
        }
    }

    #[test]
    fn a_bare_run_says_nothing_on_a_schedule() {
        // Every line a bare run prints is a change: the answer moved, or the link stopped being
        // decidable and said why once. The health block is opt-in (`--summary-every 20`) because
        // on a working link it is five seconds of numbers nobody reads, and on a broken one it
        // is a wall printed in front of the one line that is news.
        assert_eq!(Args::default().summary_every, 0);
    }

    /// A collection run prints nothing for its whole window by design, which on a terminal is
    /// indistinguishable from a hang — two bench-board collections were `Ctrl+C`'d mid-window
    /// for that reason and wrote nothing. The heartbeat has to name the phase it is in and the
    /// count that decides when the run ends, because those are the two things the operator
    /// cannot otherwise see.
    #[test]
    fn a_collection_run_says_it_is_alive_while_the_room_is_being_measured() {
        let silence = collect_progress(4.0, 15.0, true, 0, 0, None);
        assert!(silence.contains("静默中 4/15"), "silence reads: {silence}");

        let dark = collect_progress(12.0, 15.0, false, 0, 0, None);
        assert!(
            dark.contains("还没收到任何设备"),
            "no traffic reads: {dark}"
        );

        // Received-and-discarded must never read as "nothing is arriving": the bench
        // board's collect heard 648 datagrams in its silence window and was told the
        // device was not broadcasting, which sent the operator to the firmware.
        let discarded = collect_progress(12.0, 15.0, false, 0, 648, None);
        assert!(
            discarded.contains("648 个数据报"),
            "discarded traffic is counted as heard: {discarded}"
        );
        assert!(
            !discarded.contains("还没收到任何设备"),
            "must not claim silence while frames arrived: {discarded}"
        );

        let filling = collect_progress(12.0, 15.0, false, 1, 900, None);
        assert!(
            filling.contains("1 台设备都还没有"),
            "a device whose window cannot fill yet reads: {filling}"
        );

        let counting = collect_progress(40.0, 15.0, false, 1, 900, Some((137, 432)));
        assert!(counting.contains("137/432"), "counting reads: {counting}");
        assert!(
            !counting.contains("台里最慢"),
            "one device needs no such qualifier: {counting}"
        );

        let several = collect_progress(40.0, 15.0, false, 3, 900, Some((61, 432)));
        assert!(several.contains("3 台里最慢的一台"), "several: {several}");
        assert!(
            several.contains("61/432"),
            "the slowest one counts: {several}"
        );
    }

    /// `seconds` of perfectly even arrival at `pps`: histogram, sample count, span.
    fn even_stream(pps: u32, seconds: u64) -> ([u64; 6], u64, u64) {
        let samples = pps as u64 * seconds;
        let span_us = 1_000_000 * seconds;
        let mut gaps = [0u64; 6];
        gaps[source::ts_gap_bucket(span_us / samples)] = samples - 1;
        (gaps, samples, span_us)
    }

    #[test]
    fn the_grid_is_retuned_only_once_the_stream_has_said_enough() {
        let (gaps, samples, span_us) = even_stream(15, 8);
        // Too few samples, or too short a span: that ratio is jitter, not a rate, and
        // acting on it would throw away the window and the calibration for nothing.
        assert!(rate_retarget(&gaps, RATE_MIN_FRAMES - 1, span_us, 20, 1000, None).is_none());
        assert!(rate_retarget(&gaps, samples, RATE_MIN_SPAN_US - 1, 20, 1000, None).is_none());
        // Nothing recorded: the shape is unknown, so the grid stays where it is.
        assert!(rate_retarget(&[0; 6], 500, span_us, 20, 1000, None).is_none());
    }

    #[test]
    fn an_even_stream_is_matched_to_its_own_rate() {
        // Uniform streams are what the rate-based rule already handled; the
        // shape-based rule must not change them.
        for pps in [15u32, 45] {
            let (gaps, samples, span_us) = even_stream(pps, 8);
            let retune = rate_retarget(&gaps, samples, span_us, 20, 1000, None)
                .unwrap_or_else(|| panic!("{pps} fps on a 20 pps grid is far off and must retune"));
            assert_eq!(retune.pps, pps, "an even stream should get its own rate");
            assert!(
                retune.worst >= RATE_TARGET_OCCUPANCY,
                "the chosen grid must fill its window"
            );
            assert_eq!(retune.window_ms, 1000, "a fast grid needs no extension");
            // Already matched: leave the window and the calibration alone.
            assert!(rate_retarget(&gaps, samples, span_us, pps, 1000, None).is_none());
            // A measurement saying the window is full agrees, and changes nothing.
            assert!(
                rate_retarget(&gaps, samples, span_us, pps, 1000, Some(0.95)).is_none(),
                "a healthy measurement must never move a matched grid"
            );
        }
    }

    #[test]
    fn a_bursty_stream_gets_a_grid_its_window_can_actually_fill() {
        // Reconstructed from the real device (2026-11-19): ~24 packets/s, every
        // timestamp distinct, median gap 10 ms — a few samples every ~120 ms. A
        // 20-24 pps grid measured the packet rate exactly and still printed 不计分
        // forever: the burst members collide in one slot, so barely half its slots
        // ever hold anything.
        let gaps = [0u64, 1, 332, 33, 81, 39];
        let (samples, span_us) = (487u64, 16_238_000u64);
        let stamps = arrival_timeline(&gaps, samples, span_us);
        let (_mean, worst) = window_occupancy(&stamps, span_us, 24, 2000);
        assert!(
            worst < RATE_TARGET_OCCUPANCY,
            "the grid the packet rate would pick must be shown to fail, got {worst:.2}"
        );
        let retune = rate_retarget(&gaps, samples, span_us, 24, 1000, None)
            .expect("a grid whose window cannot stay full must move");
        assert!(
            (6..=12).contains(&retune.pps),
            "bursty arrivals need a grid near the burst cadence, got {}",
            retune.pps
        );
        assert!(retune.worst >= RATE_TARGET_OCCUPANCY);
        // The window is extended with it: at 8 pps a 1 s window is 8 slots, exactly the
        // floor both features refuse below — which is why the run line promised 需 6
        // while nothing was ever scored.
        assert!(
            retune.window_ms >= 1200,
            "the window must keep slack over the feature floor, got {} ms",
            retune.window_ms
        );
    }

    #[test]
    fn a_histogram_that_understates_its_span_is_rescaled_to_it() {
        // V5 probe3: ~20 samples/s in bursts, gaps mostly 5-20 ms with a long tail.
        // Bucket midpoints reconstruct only 3.84 s of a 4.95 s run, and that missing
        // tail is slots no sample can fill: every grid read some 20 points worse than
        // it is, none cleared the target, and the chooser fell through to the slowest
        // grid it could — 4 pps with a 3 s window, which starved mid-run.
        let gaps = [0u64, 0, 67, 2, 19, 11];
        let (samples, span_us) = (100u64, 4_950_000u64);
        let stamps = arrival_timeline(&gaps, samples, span_us);
        let (_mean, worst) = window_occupancy(&stamps, span_us, 6, 2000);
        assert!(
            worst >= RATE_TARGET_OCCUPANCY,
            "the rescaled timeline must clear the target, got {worst:.2}"
        );
        let retune = rate_retarget(&gaps, samples, span_us, 20, 1000, None)
            .expect("20 pps cannot fill its window on a bursty stream");
        assert!(
            (5..=10).contains(&retune.pps),
            "expected a grid at the burst cadence, got {}",
            retune.pps
        );
        assert!(
            retune.worst >= RATE_TARGET_OCCUPANCY,
            "the chosen grid must clear the target rather than fall back, got {:.2}",
            retune.worst
        );
    }

    #[test]
    fn a_measured_starved_window_moves_the_grid_down_that_the_prediction_certified() {
        // The gap histogram cannot see loss: a link that delivers 45 distinct
        // samples/s on a 45 pps grid looks, in the reconstruction, like a grid filled
        // to 100%. The ring is the only thing that knows it is holding valid samples in
        // two slots out of three — which is what the real V5 capture measured (10th
        // percentile 0.82, 162 of 885 ticks under the 85% confidence bar) while the
        // retune line promised 100%. Without this rule the tool certifies its own grid
        // and the operator reads 低置信 forever with no explanation and no remedy.
        let (gaps, samples, span_us) = even_stream(45, 8);
        let honest = rate_retarget(&gaps, samples, span_us, 45, 1000, None);
        assert!(
            honest.is_none(),
            "the arrival shape alone must leave a matched grid alone"
        );
        let retune = rate_retarget(&gaps, samples, span_us, 45, 1000, Some(0.55))
            .expect("a window measured under the 70% scoring floor cannot be left as it is");
        assert!(
            retune.starved,
            "the measurement must be named as the reason"
        );
        assert!(
            retune.pps <= 45u32.div_ceil(2),
            "coarsening by one slot rebuilds the detector for nothing, got {}",
            retune.pps
        );
        assert!(
            retune.worst >= RATE_TARGET_OCCUPANCY,
            "the coarser grid must clear the target, got {:.2}",
            retune.worst
        );
        // A measurement in the 低置信 band is not starvation: 70-85% still scores, and
        // trading a working window and its calibration for a few points of occupancy is
        // not a move worth making.
        assert!(
            rate_retarget(&gaps, samples, span_us, 45, 1000, Some(0.82)).is_none(),
            "a grid that fills 82% of its slots scores, and must be left running"
        );
    }

    #[test]
    fn a_starved_move_is_not_sized_by_the_clusters_the_abandoned_regime_left_behind() {
        // Real arrival counters from a mid-run lull: 52 s at 60 pps, then 8 pps. The
        // tuning window still describes the regime being abandoned, and the handful of
        // transition gaps are read as a batching link delivering 520 samples per event at
        // 0.1 events/s. Sizing the coarsened grid on that estimate — which the first
        // version of this rule did — settled the run on a 1 pps grid with a 12 s window:
        // a verdict every twelve seconds, bought by a two-second lull.
        let mut gaps = [0u64; 6];
        gaps[2] = 3_116; // 16 ms apart: 60 samples/s
        gaps[5] = 4; // the lull beginning
        let (samples, span_us) = (3_120u64, 54_000_000u64);
        let (rate, per) = arrival_clusters(&gaps, samples, span_us)
            .expect("the fixture must look like the batching link it was taken from");
        assert!(per > 100.0, "one event appears to carry {per:.0} samples");
        assert!(
            rate < 1.0,
            "at {rate:.2} events/s no grid could ever fill its slots"
        );
        let retune = rate_retarget(&gaps, samples, span_us, 60, 1000, Some(0.58))
            .expect("a grid measured under the scoring floor must move");
        assert!(retune.starved, "the measurement is the reason here");
        assert_eq!(
            retune.pps, 30,
            "half the failing grid and no further: the cluster estimate is describing \
             arrivals that are already over"
        );
        assert!(
            retune.window_ms <= 2_000,
            "a lull must not buy a 12 s verdict interval, got {} ms",
            retune.window_ms
        );
    }

    #[test]
    fn arrival_clusters_count_events_rather_than_packets() {
        // probe4 verbatim: 993 samples over 39.8 s, delivered in batches of ~4.
        let gaps = [14u64, 7, 665, 55, 154, 97];
        let (rate, per) = arrival_clusters(&gaps, 993, 39_800_000).expect("a batching link");
        assert!(
            (6.0..=6.7).contains(&rate),
            "251 gaps over 50 ms in 39.8 s is ~6.3 events/s, got {rate:.2}"
        );
        assert!(
            (3.5..=4.3).contains(&per),
            "993 samples over 252 events is ~4 packets each, got {per:.2}"
        );
    }

    #[test]
    fn an_even_stream_offers_no_clusters_to_slow_the_grid_for() {
        // 45 pps with 22 ms gaps: every gap in one bucket, so no event boundary is
        // ever crossed. Capping this grid on the odd long gap a jitter tail produces
        // would halve a stream that fills its window perfectly.
        assert_eq!(
            arrival_clusters(&[0, 0, 0, 450, 1, 0], 452, 10_000_000),
            None
        );
        // 10 pps with one 75 ms gap per sample: events equal packets, so the packet
        // rate remains the cap and the grid stays where the stream is.
        assert_eq!(
            arrival_clusters(&[0, 0, 0, 0, 100, 0], 101, 10_000_000),
            None
        );
    }

    #[test]
    fn the_grid_needs_no_slots_the_link_cannot_fill() {
        // probe4: 25.1 samples/s arriving as 6.3 batches of 3.9 packets. The 7 pps
        // grid chosen there averaged 90% occupancy against a confidence bar of 11 of
        // 12 slots, so 47 of 63 steady-state ticks carried 低置信 with nothing wrong
        // on the link. Slots the firmware never delivers must not be required.
        let gaps = [14u64, 7, 665, 55, 154, 97];
        let retune = rate_retarget(&gaps, 993, 39_800_000, 20, 1000, None)
            .expect("20 pps cannot fill its window on a batching link");
        assert!(
            (5..=7).contains(&retune.pps),
            "expected a grid at the batch cadence, got {}",
            retune.pps
        );
        let (events, _) = retune.clusters.expect("this link batches its packets");
        assert!(
            retune.pps as f64 <= events + 0.5,
            "the grid exceeded the event rate {events:.2}/s it is capped at"
        );
        assert!(retune.worst >= RATE_TARGET_OCCUPANCY);
        assert!(
            retune.window_ms as u64 * retune.pps as u64 / 1_000 >= 12,
            "the window must still hold 12 slots, got {} ms at {} pps",
            retune.window_ms,
            retune.pps
        );
    }

    #[test]
    fn a_short_window_reports_the_requirement_that_is_actually_applied() {
        // 8 slots pass the 70% rule with 6 filled, while both features need 8 valid
        // samples. The reported requirement is the one the code applies.
        let det = crate::detect::Detector::new(Config {
            target_pps: 8,
            window_ms: 1000,
            ..Config::default()
        });
        let (_valid, window, needed) = det.readiness();
        assert_eq!(window, 8);
        assert_eq!(needed, detect::FEATURE_MIN_SAMPLES);
        assert!(!det.is_ready(), "an empty window is never ready");
        // With slack the ratio rule is what decides.
        let det = crate::detect::Detector::new(Config {
            target_pps: 20,
            window_ms: 1000,
            ..Config::default()
        });
        assert_eq!(det.readiness().2, 14, "70% of 20 slots");
    }

    #[test]
    fn a_slow_grid_gets_a_window_long_enough_to_score() {
        let mut source = Source::new(
            [0x64, 0x80, 0xae, 0x1d, 0x2b, 0x3c],
            Config {
                target_pps: 20,
                window_ms: 1000,
                ..Config::default()
            },
        );
        let slots = source.retarget(8);
        assert_eq!(source.det.config().window_ms, 1500);
        assert_eq!(slots, 12);
    }

    #[test]
    fn retargeting_follows_seconds_not_the_configured_guess() {
        let cfg = Config {
            target_pps: 20,
            window_ms: 1000,
            ..Config::default()
        };
        let mut source = Source::new([7, 7, 7, 7, 7, 7], cfg);
        assert_eq!(source.det.window(), 20, "1000 ms at 20 pps");
        // The demo's real rate: the window keeps covering one second, in 15 slots.
        assert_eq!(source.retarget(15), 15);
        assert_eq!(source.det.config().target_pps, 15);
        assert_eq!(source.stats.retargets, 1);
        // A very slow grid gets a longer window instead of a window too short to score:
        // 3 pps × 1 s is 3 slots, and both features need 8 valid samples, so the window
        // is lengthened until the occupancy rule has slack over that floor.
        assert_eq!(source.retarget(3), 12);
        assert_eq!(source.det.config().window_ms, 4_000);
        // No timestamps have been recorded, so there is nothing for a tuning — first or
        // repeat — to measure, and the hook must say so by staying silent.
        assert!(
            retarget_to_rate(&mut source).is_none(),
            "a stream that has not stated its rate must not move the grid"
        );
    }

    /// A source whose grid was tuned to `grid` pps after `seconds` of steady traffic:
    /// exactly the state `Source::retarget` leaves behind, including the arrival
    /// baseline a repeat tuning measures from.
    fn tuned_after_quiet_run(grid: u32, seconds: u64) -> Source {
        let cfg = Config {
            target_pps: grid,
            window_ms: 1000,
            ..Config::default()
        };
        let mut source = Source::new([9, 9, 9, 9, 9, 9], cfg);
        let frames = grid as u64 * seconds;
        source.stats.first_ts = Some(0);
        source.stats.last_ts = Some(seconds * 1_000_000);
        source.stats.raw_frames = frames;
        source.stats.distinct_ts = frames;
        source.stats.ts_gaps[source::ts_gap_bucket(1_000_000 / grid as u64)] = frames - 1;
        source.retarget(grid);
        source
    }

    /// Deliver `packets` more samples at `pps` for `seconds` more seconds.
    fn stream_at(source: &mut Source, pps: u32, seconds: u64, packets: u64) {
        let at = source.stats.last_ts.unwrap_or(0) + seconds * 1_000_000;
        source.stats.last_ts = Some(at);
        source.stats.raw_frames += packets;
        source.stats.distinct_ts += packets;
        source.stats.ts_gaps[source::ts_gap_bucket(1_000_000 / pps as u64)] += packets;
    }

    #[test]
    fn a_sustained_rate_rise_retunes_the_grid_again() {
        // What the V5 board did for 85 s: the grid tuned itself to the 45 pps an empty
        // room produces, somebody started walking and the device delivered 90 pps
        // against a 45 slot grid — 59% of the frames discarded as `excess`, forever,
        // because the tuning was allowed to happen exactly once.
        let mut source = tuned_after_quiet_run(45, 40);
        stream_at(&mut source, 90, 40, 3_600);
        // The rate that matters is the one since the tuning, not the average over a
        // run that includes it — 67.5 pps would still say "close enough to 45".
        assert!(
            (source.stats.rate_window_pps() - 90.0).abs() < 1.0,
            "the tuning window reads {:.1} pps",
            source.stats.rate_window_pps()
        );
        let note = retarget_to_rate(&mut source).expect("a sustained doubling must retune");
        assert!(note.contains("栅格重设为 90 pps"), "{note}");
        assert_eq!(source.det.config().target_pps, 90);
        assert_eq!(source.stats.retargets, 2);
    }

    #[test]
    fn a_repeat_tuning_needs_a_sustained_rate_and_never_goes_down() {
        // A sprint is not a rate: 8 s of doubling cannot be worth rebuilding the
        // detector and its window.
        let mut brief = tuned_after_quiet_run(45, 40);
        stream_at(&mut brief, 90, 8, 720);
        assert!(
            retarget_to_rate(&mut brief).is_none(),
            "a momentary doubling must leave the grid alone"
        );

        // And when the room empties again, the honest retune points downwards — which
        // costs occupancy the 低置信 column already reports, rather than frames that
        // are gone for good. A grid only ever ratchets up.
        let mut lull = tuned_after_quiet_run(90, 40);
        stream_at(&mut lull, 20, 50, 1_000);
        assert!(
            retarget_to_rate(&mut lull).is_none(),
            "a lull must not retune the grid down"
        );
        assert_eq!(lull.det.config().target_pps, 90);
    }

    #[test]
    fn a_too_slow_grid_is_caught_by_arrival_rate_not_admitted_rate() {
        // 45 frames/s offered to a 20 pps grid. Admission keeps one frame per slot,
        // so measuring the *admitted* stream reports 20 and certifies the very grid
        // it was measured through; the retune has to look at what arrived. Caught by
        // running the broadcaster at 45 pps, not by reading the code.
        let cfg = Config {
            target_pps: 20,
            window_ms: 1000,
            ..Config::default()
        };
        let mut source = Source::new([8, 8, 8, 8, 8, 8], cfg);
        source.stats.first_ts = Some(0);
        source.stats.last_ts = Some(10_000_000);
        source.stats.raw_frames = 450;
        source.stats.admitted = 200;
        // Every packet carrying its own timestamp, evenly spaced: what the retune reads
        // is the sample stream and its shape, not the packet count.
        source.stats.distinct_ts = 450;
        source.stats.ts_gaps[source::ts_gap_bucket(22_000)] = 449;
        assert!((source.stats.arrival_pps() - 45.0).abs() < 0.1);
        assert!((source.stats.effective_pps() - 20.0).abs() < 0.1);

        let note = retarget_to_rate(&mut source).expect("an under-sized grid must be retuned");
        assert!(
            note.contains("45 pps"),
            "line should state the grid: {note}"
        );
        assert_eq!(source.det.config().target_pps, 45);
        assert_eq!(
            source.det.window(),
            45,
            "the window keeps covering one second"
        );
    }

    /// Build a RAW datagram the way the firmware does.
    fn raw_datagram(seq: u32, ts_us: u32, payload: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; HEADER_LEN + payload.len()];
        out[0..4].copy_from_slice(&MAGIC);
        out[4] = VERSION;
        out[5] = TYPE_RAW;
        out[6..8].copy_from_slice(&(HEADER_LEN as u16).to_le_bytes());
        out[8..10].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        out[12..16].copy_from_slice(&seq.to_le_bytes());
        out[16..20].copy_from_slice(&ts_us.to_le_bytes());
        out[20..26].copy_from_slice(&[0x01, 0x02, 0x03, 0x04, 0x05, 0x06]);
        out[26] = DATA_TYPE_INT8;
        out[38..40].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        out[HEADER_LEN..].copy_from_slice(payload);
        out
    }

    /// The occupancy bar starves two ways that look identical on screen and need
    /// opposite fixes: the same frame heard again (a MAC retransmission the
    /// sniffer counted twice — identical payload, microseconds apart, cannot fill a
    /// second slot), versus the receiver genuinely not listening for a stretch
    /// (distinct payloads, and a real hole in its own clock). `--list` has to be
    /// able to tell them apart, because that is where the tuning decision goes.
    #[test]
    fn list_tells_a_retransmitted_copy_apart_from_a_hole_in_the_devices_own_clock() {
        let same = [7u8; 64];
        let mut fresh = [7u8; 64];
        fresh[0] = 8;

        let mut stat = ListStat::default();
        let t0 = Instant::now();
        for (seq, ts, payload) in [
            (1u32, 1_000_000u32, same.as_slice()),
            (2, 1_000_020, same.as_slice()), // heard again 20 us later: an echo
            (3, 1_010_000, fresh.as_slice()),
            (4, 1_120_000, same.as_slice()),
        ] {
            let buf = raw_datagram(seq, ts, payload);
            let frame = Frame::parse(&buf).expect("firmware-shaped datagram");
            let _ = stat.observe(&frame, t0);
        }

        assert_eq!(stat.dup_payload, 1, "only the echo is byte-identical");
        assert_eq!(stat.dup_close, 1, "and it lands inside the retry window");
        assert_eq!(stat.dev_gaps[source::ts_gap_bucket(20)], 1);
        assert_eq!(stat.dev_gaps[source::ts_gap_bucket(9_980)], 1);
        assert_eq!(
            stat.dev_gaps[source::ts_gap_bucket(110_000)],
            1,
            "the 110 ms hole must land in the bucket the grid will feel"
        );
    }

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

    /// One HT20 frame. Quiet: a fixed spatial shape with only per-frame noise.
    /// Moving: the spatial pattern itself rotates slowly in time, which is what
    /// persistent multipath from a moving body does to the band.
    fn frame_payload(index: usize, moving: bool, rng: &mut Lcg) -> Vec<u8> {
        let turn = std::f32::consts::PI * 2.0 * index as f32 / 12.0;
        let mut payload = vec![0u8; 128];
        for bin in 0..64 {
            // A real radio reports the guard tones and DC as exact nulls, and the
            // monitor reads those nulls to decide the bin order — so the synthetic
            // frame has to carry them, otherwise its layout is undecidable.
            if bin < 4 || bin > 60 || bin == 32 {
                continue;
            }
            let shape = if moving {
                40.0 * turn.sin() * (bin as f32 * 0.9).cos()
            } else {
                6.0 * (bin as f32 * 1.7).sin()
            };
            let amplitude = 60.0 + shape + (rng.unit() - 0.5) * if moving { 4.0 } else { 2.0 };
            payload[2 * bin] = amplitude.clamp(1.0, 120.0) as u8;
        }
        payload
    }

    #[test]
    fn a_synthetic_stream_separates_a_quiet_room_from_a_moving_one() {
        let cfg = Config {
            target_pps: 100,
            window_ms: 1000,
            ..Config::default()
        };
        let mut source = Source::new([0x01, 0x02, 0x03, 0x04, 0x05, 0x06], cfg);
        let mut rng = Lcg(0xC51);

        let mut quiet_probs = Vec::new();
        let mut moving_probs = Vec::new();
        let mut final_row = None;

        for phase in 0..2 {
            let moving = phase == 1;
            for frame in 0..1500usize {
                let index = frame + phase * 1500;
                let payload = frame_payload(index, moving, &mut rng);
                let datagram = raw_datagram(index as u32, (index as u32) * 10_000, &payload);
                let parsed = Frame::parse(&datagram).expect("firmware framing must parse");
                assert!(source
                    .on_raw(&parsed.payload, &parsed.header, None, Instant::now())
                    .is_none());

                if frame >= 1400 && frame % 25 == 0 {
                    let row = source.evaluate();
                    let prob = row.eval.as_ref().expect("window must be ready").prob;
                    if moving {
                        moving_probs.push(prob);
                    } else {
                        quiet_probs.push(prob);
                    }
                    final_row = Some(row);
                }
            }
        }

        let mean = |values: &[f32]| values.iter().copied().sum::<f32>() / values.len() as f32;
        let (quiet, moving) = (mean(&quiet_probs), mean(&moving_probs));
        let final_row = final_row.expect("a row must exist");
        let final_eval = final_row.eval.as_ref().unwrap();
        assert!(
            moving > quiet + 0.2,
            "quiet mean P={quiet:.3} vs moving {moving:.3}"
        );
        assert!(
            final_eval.motion,
            "the motion phase must end in MOTION (P={:.3})",
            final_eval.prob
        );
        assert!(
            quiet < 0.2,
            "an empty room must stay well below the floor, P={quiet:.3}"
        );

        // The report line has to carry the host verdict, and the CSV row must line up
        // with the header column for column.
        let header_fields = CSV_HEADER.trim().split(',').count();
        assert_eq!(
            csv_line(&final_row, &source.stats, source.det.config().target_pps)
                .split(',')
                .count(),
            header_fields
        );
        let rendered = render(&final_row, &source.stats, false);
        assert!(
            rendered.contains("本机:"),
            "missing host verdict: {rendered}"
        );
        assert!(
            !rendered.contains("固件"),
            "the firmware column must be gone: {rendered}"
        );

        // `--presence-only`: the room's answer stays, the motion column and the two numbers
        // only that bar can interpret leave. This row ends inside MOTION, so an unstripped
        // line would say so — that is what makes the absence below an observation.
        let stripped = render(&final_row, &source.stats, true);
        assert!(
            stripped.contains("本机:") && (stripped.contains("有人") || stripped.contains("无人")),
            "the presence verdict must survive --presence-only: {stripped}"
        );
        for gone in ["运动", "空闲", "p=", "bar=", "链路差"] {
            assert!(
                !stripped.contains(gone),
                "--presence-only must not print {gone}: {stripped}"
            );
        }
        assert!(
            rendered.contains("运动") || rendered.contains("空闲"),
            "the ordinary line must still carry the motion word"
        );
    }

    #[test]
    fn result_frames_are_counted_and_never_feed_the_detector() {
        // The legacy RESULT frame carried the firmware's own motion/presence/jitter.
        // Those bytes are now unread: the frame is only counted, so a run can still
        // prove which wire it was fed without comparing anything with it.
        let mut source = Source::new([9, 9, 9, 9, 9, 9], Config::default());
        let mut datagram = raw_datagram(1, 1000, &[3u8; 128]);
        datagram[5] = TYPE_RESULT;
        datagram[8] = 0; // payload_len
        datagram[27] = 1; // motion_active (legacy field, unread)
        datagram[28] = 1; // presence_active (legacy field, unread)
        datagram[30..34].copy_from_slice(&0.75f32.to_le_bytes());
        let frame = Frame::parse(&datagram).unwrap();
        source.on_result(&frame.header);

        let row = source.evaluate();
        assert!(
            row.eval.is_none(),
            "a RESULT frame carries no CSI, so there is nothing to score"
        );
        assert_eq!(
            source.stats.raw_frames, 0,
            "RESULT must not be counted as CSI"
        );
        assert_eq!(source.stats.result_frames, 1);
    }

    #[test]
    fn arrival_gap_buckets_are_contiguous_with_no_hole_at_the_edges() {
        // Every boundary: an exclusive range here filed a 999 µs gap in the
        // `>=100ms` bucket, which is the one bucket that must stay near zero for a
        // healthy stream — a hole at an edge reads as a stall that never happened.
        let edges = [
            (0, 0),
            (999, 0),
            (1_000, 1),
            (4_999, 1),
            (5_000, 2),
            (19_999, 2),
            (20_000, 3),
            (49_999, 3),
            (50_000, 4),
            (99_999, 4),
            (100_000, 5),
            (5_000_000, 5),
        ];
        for (gap, bucket) in edges {
            assert_eq!(source::ts_gap_bucket(gap), bucket, "gap {gap} µs");
        }
    }

    #[test]
    fn packets_sharing_a_timestamp_count_as_one_sample_not_three() {
        // The whole point of the two rates: a link that forwards one sample as
        // several packets delivers packets faster than it measures the room, and a
        // slot grid can only ever be filled by the samples. Reporting one "pps"
        // hides exactly the shortfall that leaves the window unscorable.
        let mut source = Source::new(
            [7, 7, 7, 7, 7, 7],
            Config {
                target_pps: 20,
                ..Config::default()
            },
        );
        let mut rng = Lcg(0xC5C);
        for (seq, ts_us) in [0u32, 0, 0, 40_000, 40_000, 80_000].iter().enumerate() {
            let payload = frame_payload(seq, false, &mut rng);
            let datagram = raw_datagram(seq as u32, *ts_us, &payload);
            let parsed = Frame::parse(&datagram).expect("firmware framing must parse");
            source.on_raw(&parsed.payload, &parsed.header, None, Instant::now());
        }
        let stats = &source.stats;
        assert_eq!(stats.raw_frames, 6, "six packets arrived");
        assert_eq!(stats.distinct_ts, 3, "three instants were measured");
        assert_eq!(
            stats.ts_repeats, 3,
            "three packets repeated their predecessor's stamp"
        );
        // 40 ms between instants: the 20-50 bucket, seen twice. Nothing sub-ms,
        // which is what separates duplicates from a genuine tight burst.
        assert_eq!(stats.ts_gaps[3], 2, "two 40 ms gaps");
        assert_eq!(stats.ts_gaps[0], 0, "no sub-millisecond arrivals");
        assert_eq!(
            stats.ts_gap_summary(),
            "[<1:0 1-5:0 5-20:0 20-50:2 50-100:0 >=100:0]"
        );
        assert!(
            stats.sample_pps() < stats.arrival_pps(),
            "samples {} pps must read below packets {} pps",
            stats.sample_pps(),
            stats.arrival_pps()
        );

        // And an unscored tick has to say which rule blocked it, not just that
        // something is wrong: three samples cannot fill a 20-slot window.
        let rendered = render(&source.evaluate(), &source.stats, false);
        for fragment in ["不计分", "格有效", "采样", "掉帧"] {
            assert!(
                rendered.contains(fragment),
                "missing {fragment} in: {rendered}"
            );
        }
    }

    /// The blocked line has to name the rule that blocked the tick, in that rule's own unit.
    /// A blocked tick has to name the rule that blocked it. The two silences read alike
    /// in one line and mean opposite things: a ring that is still refilling after the
    /// start or a grid retune resolves by itself, while a shortage inside a full ring
    /// means the emitter really has gone quiet.
    #[test]
    fn a_blocked_tick_names_the_rule_that_actually_blocks_it() {
        let row = |have: usize, need: usize, ring: (usize, usize), stalled_s: Option<f64>| Row {
            mac: [1, 2, 3, 4, 5, 6],
            t_s: 1.0,
            eval: None,
            // `readiness` reports evidence over the larger of ring and window, which is the
            // honest denominator for a score and the misleading one for an explanation.
            readiness: (have, ring.1.max(have), need),
            ring,
            stalled_s,
        };
        let quiet = source::Stats::default();

        // The ring is the blocker, so the ring gets named alongside the evidence count:
        // this is the case that resolves by itself a window later and is not a fault.
        let filling = render(&row(3, 4, (3, 20), None), &quiet, false);
        assert!(filling.contains("3/20 格有效"), "got: {filling}");
        assert!(filling.contains("环还在填 3/20"), "got: {filling}");

        // Ring full, evidence genuinely short: the emitter is at fault, and the line
        // has to say so without blaming the link rate.
        let lossy = render(&row(12, 14, (20, 20), None), &quiet, false);
        assert!(lossy.contains("12/20 格有效"), "got: {lossy}");
        assert!(lossy.contains("60%"), "occupancy missing: {lossy}");
        assert!(!lossy.contains("环还在填"), "the ring is full: {lossy}");

        // A stall outranks both: the window is full of an old room state, and "still
        // filling" would send the operator looking for a rate fault instead of a dead one.
        let stalled = render(&row(34, 4, (60, 60), Some(4.2)), &quiet, false);
        assert!(stalled.contains("已停流 4.2s"), "got: {stalled}");
    }

    /// The refusal reaches the screen once per cause, not once per tick. Its text is
    /// useless for that comparison — the evidence count moves every tick (`3/20`, then
    /// `4/20`) while the operator's situation has not — so the cause is compared, and it
    /// has to survive those count changes while still separating the three silences.
    #[test]
    fn a_refusal_is_printed_once_per_cause_not_once_per_tick() {
        let row = |ring: (usize, usize), stalled_s: Option<f64>| Row {
            mac: [1, 2, 3, 4, 5, 6],
            t_s: 1.0,
            eval: None,
            readiness: (ring.0, ring.1.max(ring.0), ring.1),
            ring,
            stalled_s,
        };
        assert_eq!(
            blocked_kind(&row((3, 20), None)),
            blocked_kind(&row((4, 20), None)),
            "a moving evidence count must not count as a new cause"
        );
        assert_eq!(blocked_kind(&row((3, 20), None)), Some("ring-filling"));
        assert_eq!(blocked_kind(&row((20, 20), None)), Some("window-short"));
        assert_eq!(blocked_kind(&row((60, 60), Some(4.2))), Some("stalled"));
    }

    #[test]
    fn a_room_that_cannot_answer_is_explained_once_and_then_silent() {
        // The key is the room's *answer*, never its counters: a starving link lets two
        // frames through every five seconds and a healthy one scores every tick, so any
        // key built from evaluation or datagram counts moves on every report and the block
        // comes back every `--summary-every` forever — the wall of identical blocks this
        // replaced.
        let starved = "aa:bb:cc:dd:ee:ff answer=未出分 blocked=true window=2/20 grid=2 ret=1";
        let deeper = "aa:bb:cc:dd:ee:ff answer=未出分 blocked=true window=0/20 grid=2 ret=1";
        let scoring =
            "aa:bb:cc:dd:ee:ff answer=(true, 0, false, false, false) blocked=false window=12/12";
        // The first block of a run introduces the sources whatever the link is doing.
        assert_eq!(summary_report(None, starved, true), Report::Full);
        assert_eq!(summary_report(None, scoring, false), Report::Full);
        // A room that cannot answer is explained once. Nothing after it is owed: no pulse,
        // no heartbeat. An hour of silence is the honest output of a dead link, and the
        // CSV records it either way.
        assert_eq!(
            summary_report(Some(starved), starved, true),
            Report::Silent,
            "the explanation is already on screen"
        );
        // A *different* reason for not answering is worth saying again.
        assert_eq!(summary_report(Some(starved), deeper, true), Report::Full);
        // The room answering is the verdict line's job, not the block's, so neither a
        // recovery nor a long healthy stretch earns one.
        assert_eq!(
            summary_report(Some(starved), scoring, false),
            Report::Silent
        );
        assert_eq!(
            summary_report(Some(scoring), scoring, false),
            Report::Silent
        );
    }

    #[test]
    fn the_no_data_refusals_share_one_suppression_key() {
        // Every arriving frame clears the stall flag, so `stalled` and `window-short`
        // alternate a couple of seconds apart on a starving link. Keyed on the cause
        // itself, the once-per-cause suppression never fired.
        let row = |ring: (usize, usize), stalled_s: Option<f64>| Row {
            mac: [1, 2, 3, 4, 5, 6],
            t_s: 1.0,
            eval: None,
            readiness: (ring.0, ring.1.max(ring.0), ring.1),
            ring,
            stalled_s,
        };
        let kinds = [
            blocked_kind(&row((3, 20), None)).unwrap(),
            blocked_kind(&row((20, 20), None)).unwrap(),
            blocked_kind(&row((60, 60), Some(4.2))).unwrap(),
        ];
        assert!(
            kinds.iter().all(|k| blocked_family(k) == "no-data"),
            "{kinds:?} are one situation on the wire, not three"
        );
    }

    /// The other half of the same problem: a window straddling the occupancy bar alternates
    /// blocked and scored ticks several times a second, and the refusal reprinted between
    /// every pair of answers. One line per family per [`REFUSAL_REPEAT_GAP`] is the rule.
    #[test]
    fn a_hovering_link_prints_its_refusal_once_not_between_every_answer() {
        let shown = Instant::now();
        assert!(
            refusal_is_news(None, "no-data"),
            "nothing on screen yet, so it is news"
        );
        assert!(
            !refusal_is_news(Some(("no-data", shown)), "no-data"),
            "the same family seconds ago is the line already on screen"
        );
        assert!(
            refusal_is_news(Some(("no-data", shown)), "other"),
            "a different cause is a different sentence and gets printed"
        );
        let long_ago = shown - Duration::from_secs(60);
        assert!(
            refusal_is_news(Some(("no-data", long_ago)), "no-data"),
            "a link that died again an hour later must not be silent about it"
        );
    }

    /// The same hovering link, from the other side: it also used to reprint the *answer*
    /// between every pair of refusals, because a blocked tick cleared the record of what was
    /// on screen. The words are still true across a one-second gap.
    #[test]
    fn an_unchanged_answer_after_a_brief_refusal_is_already_on_screen() {
        let quiet = (true, false, 0, true, false, false, None);
        let moved = (true, false, 0, true, false, true, None);
        let shown = Instant::now();
        assert!(
            !verdict_is_news(Some((quiet, shown)), quiet, true),
            "one refusal, one second of it, and the same answer: the line is already there"
        );
        assert!(
            !verdict_is_news(Some((quiet, shown)), quiet, false),
            "and with no gap at all it is the same sentence twice"
        );
        assert!(
            verdict_is_news(Some((quiet, shown)), moved, true),
            "an answer that moved is news whatever the gap did"
        );
        let stale = shown - Duration::from_secs(60);
        assert!(
            verdict_is_news(Some((quiet, stale)), quiet, true),
            "a refusal long enough that the screen stops describing now must be corrected"
        );
        assert!(
            verdict_is_news(None, quiet, false),
            "nothing on screen yet, so it is news"
        );
    }

    #[test]
    fn admission_keeps_the_frame_closest_to_each_slot_centre() {
        let mut admission = source::Admission::new(100); // 10 ms slots
        let sample = |value: f32| detect::Sample {
            turb: value,
            turb_aggr: value,
            jitter: None,
        };
        let mut admitted: Vec<(u64, f32)> = Vec::new();
        let mut stale = 0;
        let mut excess = 0;

        // Slot 0 is centred on the first timestamp seen. Two exact-spacing frames and
        // one 2 ms late rival compete for slots 0 and 2; slot 4 then pushes the
        // horizon far enough for those slots to commit.
        for (ts, value) in [
            (1_000u64, 0.1f32),
            (20_000, 0.2),
            (23_000, 0.9),
            (40_000, 0.4),
        ] {
            let offered = admission.offer(ts, sample(value));
            for (slot, held) in offered.committed {
                if let Some(held) = held {
                    admitted.push((slot, held.turb));
                }
            }
            stale += offered.stale;
            excess += offered.excess;
        }
        assert_eq!(
            excess, 1,
            "the late rival must lose the slot to the closer frame"
        );
        assert_eq!(
            admitted,
            vec![(0, 0.1), (2, 0.2)],
            "slot 1 was never offered"
        );

        // A frame for an already committed slot is stale, not re-admitted.
        stale += admission.offer(10_000, sample(0.5)).stale;
        assert_eq!(stale, 1);
    }

    #[test]
    fn effective_rate_comes_from_device_timestamps() {
        let mut stats = source::Stats::default();
        stats.first_ts = Some(1_000_000);
        stats.last_ts = Some(1_100_000);
        stats.admitted = 10;
        assert!((stats.effective_pps() - 100.0).abs() < 1e-6);
        assert_eq!(source::Stats::default().effective_pps(), 0.0);
    }

    /// The verdict an argument-free run answers with is 有人/无人, and the three ways an operator
    /// can ask for the other one all have to reach it: naming the mode (`--with-motion`),
    /// naming an option that only the motion verdict can honour (`--threshold 0.4` — an option
    /// silently doing nothing is worse than one refused), and having both words to say, where
    /// the last one written wins because that is the one the shell history keeps.
    #[test]
    fn presence_is_the_verdict_until_the_operator_asks_for_motion() {
        assert!(
            parse_args(&[]).expect("no arguments").presence_only,
            "the bare run answers the room's question and no other"
        );
        assert!(
            parse_args(&["--collect".into()])
                .expect("a flag needs no value")
                .presence_only,
            "a collection run measures the level, so it has even less use for a motion bar"
        );
        assert!(
            !parse_args(&["--with-motion".into()])
                .expect("accepted")
                .presence_only,
            "the old screen is one flag away"
        );
        for knob in [
            &["--threshold".into(), "0.4".into()][..],
            &["--hold-ms".into(), "800".into()][..],
            &["--release-ms".into(), "900".into()][..],
            &["--on-hits".into(), "3".into()][..],
            &["--off-hits".into(), "6".into()][..],
            &["--presence-fused".into()][..],
        ] {
            assert!(
                !parse_args(knob).expect("accepted").presence_only,
                "naming {knob:?} asks for the verdict it configures"
            );
        }
        assert!(
            parse_args(&["--threshold".into(), "0.4".into(), "--presence-only".into()])
                .expect("accepted")
                .presence_only,
            "an explicit --presence-only outranks a knob that implies the other thing"
        );
        assert!(
            !parse_args(&["--presence-only".into(), "--with-motion".into()])
                .expect("accepted")
                .presence_only,
            "the last explicit word is the one that stands"
        );
    }

    /// An argument-free run is the monitor: it answers from the first second and keeps running.
    /// An argument-free run is the monitor: it answers from the first second and keeps running.
    /// Measuring the room is something the operator asks for by name, because the two are
    /// different jobs — one watches people, the other calibrates the room and gets out of the
    /// way — and defaulting to the calibration would leave a service answering ten seconds late
    /// on every boot while a collector needed neither verdicts nor a summary block.
    #[test]
    fn monitoring_is_the_default_and_measuring_the_room_is_asked_for_by_name() {
        let monitor = Args::default();
        assert!(
            !baseline_run(&monitor),
            "./csi-motion-monitor watches the room, it does not stop after measuring it"
        );
        assert_eq!(
            monitor.warmup_s, 0.0,
            "and it answers from the first second"
        );
        assert_eq!(
            monitor.collect_s, 30.0,
            "the window --collect measures over unless told otherwise"
        );
        assert!(
            !monitor.calibrate,
            "the monitor keeps the level the file already has"
        );

        let collecting = parse_args(&["--collect".into()]).expect("a flag needs no value");
        assert!(baseline_run(&collecting), "--collect measures and exits");
        assert!(
            collecting.calibrate,
            "which means measuring this room, not trusting the file"
        );
        assert_eq!(
            collecting.warmup_s, 10.0,
            "--collect without a wait still waits the ten seconds that make the window worth it"
        );
        let instant =
            parse_args(&["--collect".into(), "--warmup-s".into(), "0".into()]).expect("accepted");
        assert_eq!(instant.warmup_s, 0.0, "a named wait is never overwritten");
        // Two clocks, one run: a `--duration` that cannot contain the collection it is asked
        // to cover says so at once instead of ending inside the silence.
        assert!(
            parse_args(&["--collect".into(), "--duration".into(), "6".into()]).is_err(),
            "--duration shorter than the collection it must cover is refused up front"
        );

        // Naming a window names the mode; naming zero names the monitor, whichever order the
        // two options arrived in.
        let named = parse_args(&["--collect-s".into(), "60".into()]).expect("accepted");
        assert!(
            baseline_run(&named),
            "a window implies the mode that uses it"
        );
        let off =
            parse_args(&["--collect".into(), "--collect-s".into(), "0".into()]).expect("accepted");
        assert!(
            !baseline_run(&off),
            "--collect-s 0 is the explicit way back"
        );
        assert!(!off.calibrate, "and it restores the stored level too");

        // The silence is useful to the monitor on its own and must not turn it into a
        // collector.
        let quiet_start = parse_args(&["--warmup-s".into(), "10".into()]).expect("accepted");
        assert_eq!(quiet_start.warmup_s, 10.0);
        assert!(
            !baseline_run(&quiet_start),
            "a warm-up alone does not measure and exit"
        );

        // `--list` watches the wire rather than the room, so it is never a collection run.
        let listing = parse_args(&["--list".into(), "--collect".into()]).expect("accepted");
        assert!(!baseline_run(&listing), "--list does not collect and exit");
        assert!(
            parse_args(&["--warmup-s".into(), "-1".into()]).is_err(),
            "a negative silence is not a silence"
        );
    }

    /// The freeze is sized to the window the operator named, because a 30 s collection that
    /// froze at its sixth second would store six seconds of the room and measure the rest of
    /// the window for nothing.
    #[test]
    fn a_collection_window_sizes_the_level_it_freezes_from() {
        assert_eq!(baseline_presence_ticks(30.0, 250), 108);
        assert_eq!(baseline_presence_ticks(10.0, 100), 90);
        // The budget has to fit inside the window with room to spare: a ring that is still
        // filling and a grid that retunes once both eat evaluations, and a budget of the
        // whole window would then end every run at "凑到 112 / 120".
        assert!(
            baseline_presence_ticks(30.0, 250) * 250 < 30_000,
            "the freeze lands before the window closes"
        );
        // Too short a window to defend a q25 keeps the shipped floor ...
        assert_eq!(
            baseline_presence_ticks(2.0, 250),
            detect::PRESENCE_CALIBRATION_TICKS,
            "the floor is the shortest stretch worth storing"
        );
        // ... and no window at all is the ordinary detector contract.
        assert_eq!(
            baseline_presence_ticks(0.0, 250),
            detect::PRESENCE_CALIBRATION_TICKS
        );
        let mut cfg = detect::Config::default();
        cfg.presence_calibration_ticks = 120;
        let det = detect::Detector::new(cfg);
        assert_eq!(
            det.presence_calibration_progress().1,
            120,
            "the detector asks for the count it was configured with, so the countdown and \
             the freeze cannot disagree"
        );
    }

    /// The room file belongs beside the executable that measured the room, because the two are
    /// one deployment: one directory to copy onto a board, one to back up, one to point a
    /// service unit at. What the default must never be is *relative*, which was the original
    /// mistake: a service without `WorkingDirectory=` looked in `/`, found nothing, and
    /// silently re-measured the room on every boot.
    #[test]
    fn the_room_file_defaults_beside_the_executable() {
        let default = Args::default().room_file;
        assert!(
            default.is_absolute(),
            "a default cannot depend on where the process was started: {default:?}"
        );
        assert_eq!(
            default.file_name().and_then(|name| name.to_str()),
            Some(ROOM_FILE_NAME),
            "under the name the operator looks for"
        );
        let exe = std::env::current_exe().expect("the test binary knows where it is");
        assert_eq!(
            default.parent(),
            exe.parent(),
            "the room file sits where the binary that reads and writes it sits: {default:?} \
             against {exe:?}"
        );
        // Naming it is still naming it: no rewriting, relative or absolute.
        let args = parse_args(&["--room-file".into(), "/etc/csi-room.ini".into()])
            .expect("a room file path is accepted");
        assert_eq!(args.room_file, PathBuf::from("/etc/csi-room.ini"));
    }

    /// What goes into the room file is the detector's own baseline plus the grid it was
    /// measured on — not a number the reporting side recomputed, and not a level the
    /// detector never actually froze.
    #[test]
    fn a_frozen_baseline_is_captured_with_the_grid_that_measured_it() {
        let cfg = Config {
            target_pps: 20,
            window_ms: 1000,
            eval_ms: 250,
            ..Config::default()
        };
        let mut source = Source::new([1, 2, 3, 4, 5, 6], cfg);
        assert!(
            room_profile(&source).is_none(),
            "there is nothing to store before a baseline exists"
        );
        assert!(source.det.restore_presence_base(0.025));
        let profile = room_profile(&source).expect("a baseline exists now");
        assert_eq!(profile.presence_base, 0.025);
        assert_eq!(profile.grid_pps, 20);
        assert_eq!(
            (profile.window_ms, profile.eval_ms, profile.lag_slots),
            (1000, 250, 1)
        );
        assert_eq!(
            profile.energy_n, 0,
            "a level adopted from elsewhere has no samples of this run's to report"
        );
    }

    /// A level restored from the room file no longer announces itself at start-up. It announces
    /// itself when the stream stops, which is the only moment a verdict resting on a measurement
    /// from some other hour is the kind of thing an operator can be misled by.
    #[test]
    fn a_stalled_stream_names_the_level_its_verdict_is_still_resting_on() {
        let profile = room::Profile {
            presence_base: 0.160207,
            energy_n: 24,
            energy_q25: 0.15,
            energy_median: 0.16,
            energy_q95: 0.30,
            capture_channel: 0,
            grid_pps: 3,
            window_ms: 1000,
            eval_ms: 250,
            lag_slots: 1,
            collected_at: 1_764_772_800,
        };
        let note = stall_room_note(
            [0x30, 0xae, 0xa4, 0x9c, 0x65, 0x5c],
            &profile,
            std::path::Path::new("/var/lib/csi/csi-room.ini"),
        );
        assert!(note.contains("已停流"), "says which fault: {note}");
        assert!(note.contains("0.160207"), "names the level: {note}");
        assert!(
            note.contains("/var/lib/csi/csi-room.ini"),
            "names where it came from: {note}"
        );
        assert!(note.contains("24 个评估"), "the count is there: {note}");
        assert!(
            note.contains("栅格 3 pps"),
            "and the grid it was measured at: {note}"
        );
        assert!(!note.contains('\n'), "one line, not a paragraph: {note}");
    }
}
