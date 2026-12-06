# csi-motion-monitor

The current presence detector uses whole-window CSI, the empty-room q95, and
recent votes from fresh samples. The default output includes approach/recede
trends, configurable with `--direction-polarity`. For the current behaviour,
CSV fields and calibration workflow, see the
[project analysis and changes](../CSI_分析与修改说明.md). Older measurements
and prior detector behaviour are recorded below.

See the [link rate and reliability audit](../CSI_安全与稳定性审计.md) for how to
compare probe, capture, forwarding and host arrival rates. `--only-peer`
can optionally select the UDP source IP when a receiver has a fixed address.

Listens for the V5 `wifi_sensing_demo` CSI UDP stream (the firmware unicasts to
the host in its `CONFIG_CSI_TARGET_IP`, and falls back to subnet broadcast when
that option is empty) and runs an independent ESPectre-style motion detector on
the CSI payloads. The device uploads CSI only: no verdict, threshold or FSM
state comes back over the wire, so nothing here receives, caches or compares a
firmware result -- the state printed is the host detector's own.

Zero dependencies: `Cargo.toml` has an empty `[dependencies]` section and the
whole crate is `std` only, so it builds offline with no crates.io access.

```bash
cargo run --release -- --list            # 1. confirm the stream arrives
cargo run --release -- --pps 100 --csv run1.csv
```

## Two wire formats on one port

`Frame::parse` dispatches on the first four bytes, so both V5 firmwares feed the
same detector path:

| | `wifi_sensing_demo` | `csi_sensing_udp` |
|---|---|---|
| magic | `CSIU` (42-byte header) | `0xC5110001` LE (20-byte header, `main/app_main.c:160-228`) |
| payload | `info->buf` verbatim (int8 I/Q) | `info->buf` verbatim — the same buffer, unfiltered, uncompensated |
| device timestamp | yes (32-bit MAC clock) | **none** → the tool stamps host arrival time |
| source identity | real MAC | 1-byte `node_id` → synthetic MAC `a4:01:00:00:00:<id>` |

The RESULT frame (type=2) is the legacy carrier of the firmware's own motion,
presence and jitter, and the ADR-018 firmware had two further control datagrams
for the same purpose. The device sends none of them any more. The tool still
recognises the RESULT frame -- `result_frames` in the summary and the CSV records
how many arrived, so a run states which wire fed it -- and counts it and nothing
else: its verdict fields are never decoded into the detector.

## Why every feature is a ratio

The RAW payload is `info->buf` copied verbatim: unfiltered, and never passed
through `esp_csi_gain_ctrl_compensate_rx_gain`, so it still carries the driver's
AGC gain steps. Any threshold on absolute magnitude — which is what the firmware
FSM uses — therefore moves with gain and cannot be reached at default
sensitivity. Every feature used here is a ratio:

```
per frame   amplitude |I+jQ| on 12 tones  ->  turbulence = std / mean
            5-bin aggregated amplitudes    ->  turbulence_aggr = std / mean
per window  lag-1 autocorrelation of turbulence        (scale invariant)
            IQR / mean of turbulence_aggr              (scale invariant)
            -> standardised with the trained centre/scale
            -> logistic fusion -> probability -> threshold
```

`detect.rs` still carries a second fusion, one that scores a reported
`waveform_jitter` (its window statistic is a **median**, not a mean: on a
labelled capture the median separates sitting from walking at AUC 0.995 against
the mean's 0.896). Nothing on this wire reports jitter -- the header field is a
reserved zero and the feature packets are gone -- so every tick is scored by the
ratio pair. `fusion=` in the summary and the `fusion` column state that per tick
instead of leaving it implied.

Nothing is interpolated. A missing slot stays invalid, autocorrelation only uses
pairs whose two sides are both valid, and a stall as long as the window clears
the history. Filling gaps manufactures smoothness, which inflates the
autocorrelation feature and produces motion in empty rooms.

## Verdict reporting

`P` is this tick's probability, the state shown is the debounced one:
four consecutive evaluations above the threshold assert MOTION and three
consecutive below release it (`espectre_light.py` ON_HITS/OFF_HITS; the C++ core
at `lightweight_detector.cpp:176` compares single ticks — pass
`--on-hits 1 --off-hits 1` to reproduce that). The `host_raw` CSV column keeps
the per-tick comparison as well, so the debounce itself stays measurable offline.

The host's own presence verdict needs a room level, and a room with none — nothing stored,
nothing collected yet — is scored against a shipped placeholder, `PRESENCE_DEFAULT_BASE` = 0.05,
while the run collects its own. Those ticks answer in yellow as `有人·未标定n/24` / `无人·未标定n/24`
and are never stored: a placeholder stands in for an answer, it is not a measurement of this
room, and the room file is where measurements live. Its error direction is chosen on purpose —
an unknown room announces itself instead of reading empty, and the run replaces the constant with
this room's own level 24 scored ticks (6 s at the default `--eval-ms 250`) later. `--calibrate` is
the exception and keeps printing `校准中n/24`: a run asked to *measure* the room must not answer
from a constant. The baseline itself is the **q25** of those ticks rather than their
quietest one: a single calm instant (an AGC step, a door closing) used to pin the
level for the rest of the run, since the baseline only creeps back at 1% per tick
while presence is released. Presence evidence is one-sided for the same reason: a
room that stays *calmer* than its baseline releases instead of staying asserted.
The reference compared `|deviation|` because its energy is a raw amplitude that
rises on arrival and falls on departure, while this energy is a coefficient of
variation whose drop means the room settled.

Presence then scores on that deviation **alone**. The reference adds
`0.5 × activity` — a moving average of the *motion* verdict — and that term is not
a reading of the room, it is a copy of a verdict produced by a bar fitted to a
feature pair whose meaning depends on the slot grid. On the bench board the motion
bar fired on its own at a 25% duty cycle, which contributes 0.12: over twice the
0.055 entry bar, reached with the room's own level pinned at its baseline. Presence
had stopped measuring anything — ten `无人` moments in five minutes, every one of
them reproducible from the motion timeline alone with the energy term at zero, and
one line reading `无人` while the motion probability sat at 0.983.
`--presence-fused` puts the term back for anyone reproducing an upstream run tick
for tick, coupling and all.

**The verdict this tool answers with is 有人/无人, by default.** The motion verdict is off: no
运动/空闲 word, no `p= bar=` pair, no `链路差` flag, no `标定未完成` line, and the threshold's own
calibration loop is not run. It is off because that verdict is scored on a feature pair this wire
has never filled: in a 12-minute bench capture every one of 2820 scored ticks still carried
`threshold_source = shipped` — the bar was replaced zero times — while printing `p=1.000` for 59%
of them, including the minutes the room demonstrably sat still (its motion median was 0.10 in the
first three minutes, 1.00 afterwards with nobody in it). A column that can be neither calibrated
nor interpreted, printed beside every answer and contradicting the room, is not a free extra.

`--with-motion` puts it back — and so does naming any knob only that verdict can honour
(`--threshold`, `--hold-ms`, `--release-ms`, `--on-hits`, `--off-hits`, `--presence-fused`): an
option silently doing nothing on the run it was passed to is worse than one that implies the mode
it configures. `--presence-only` states the default explicitly; of the two flags, the last one
written wins.

What is *measured* does not change either way. Presence never read the motion verdict, so the
有人/无人 answer, the room's level and the stored baseline are bit-for-bit identical with motion on
or off — the test `presence_only_silences_the_motion_bar_without_moving_the_presence_verdict`
asserts that tick for tick — and the CSV keeps every column, because that is where the link gets
diagnosed after the fact.

What does change is what a stored baseline can claim. `--calibrate` on the long-running monitor
used to admit a tick to the collection set only while the motion verdict said nobody had walked
through recently; with no motion verdict to witness with, the guard is the **level** alone — a tick
counts while the room's whole-window level is not rising. The number written is therefore the level
the room actually held during the window, and the run says so at start-up: measure in an empty
room, because a baseline collected over people walking is an occupied room's baseline, and every
later run measures against it and reports 无人 through a full house. `--assume-empty` names that
intent outright and is the same path; `--collect` always took the operator's word as its input.

Presence also debounces on counts of its own, but since the thin-window discount those
counts are **derived from the window the verdict is measured over**: one whole window above
the entry band before 有人 asserts, three below the release line before 无人, floored at
the counts the shipped `--hold-ms 500` / `--release-ms 750` produced (2 in / 5 out). Naming
`--presence-hold-ms` / `--presence-release-ms` still means exactly the duration named, and
retuning the motion debounce does not touch this one.

The reason the bare default is derived rather than shipped: the 2-in/5-out pair was fitted to
a one-second window sampled at tens of Hz, while the level it compares is an average over
whatever window the grid actually delivers. A link the auto grid has had to drop to 1–3 pps
measures its room over 4–12 s, and the level of such a window moves by more than the 3% band
on the arrival pattern alone — the bench board's burst loss did exactly that, flipping
有人/无人 every few seconds while the room itself sat still. Widening the band (say
`--presence-enter 0.14 --presence-exit 0.06`) is the fix for a band narrower than the
window's own swing; the debounce no longer needs naming, and a run where the operator names
one that is shorter than the window says so once at start-up, because the mismatch is
invisible in the verdict lines themselves.

### The resting level survives a restart

That baseline is the one piece of room knowledge worth keeping: 24 scored ticks
have to be watched before the first 有人/无人 answer exists, and those 6 s are a
bet that nobody is in the room — a bet lost every time the process is restarted
while somebody is inside. So the measured level is written to `--room-file`
(default `csi-room.ini` **beside the executable** — the measured level and the binary that
measured it are one deployment, so one directory is copied, backed up and named by the service
unit; the resolved absolute path is printed in the start-up banner;
one `[mac]` section per emitter)
the moment it freezes,
and a later run loads it instead of collecting: the first scored tick already
answers, and nothing later in that run re-measures it — the collection set *forms* a level, it
does not refresh one, because a run that re-formed it from its own first 6 s would put this
case straight back. A file that does not exist is created by the first run that measures a
baseline, which is why the ordinary path needs no extra step.

Keeping the level beside the binary is what the bench actually does: `/opt/csi/csi-motion-monitor`
and `/opt/csi/csi-room.ini` travel together, so a board is provisioned by copying one directory
and a service unit names one path. The two jobs still stay separate — measure once, by hand, in a
room you have just emptied, and let the service only read:

```bash
sudo /opt/csi/csi-motion-monitor --collect   # 静默 10s → 采集 30s → 写同目录 csi-room.ini → 退出
sudo systemctl enable --now csi-motion-monitor   # 长期监控：裸跑即可，开机直接出 有人/无人
```

Two consequences are worth knowing before they bite. In a checkout the beside-the-binary
directory is `target/debug`, so `cargo clean` takes the measured room away with the binaries and
the next run re-collects — name `--room-file` when a development level has to survive that. And a
program directory that is read-only (a squashfs rootfs, an OTA image) cannot hold the file: the
run says so with a `[warn]` line, keeps answering from whatever it loaded or from the shipped
level, and loses nothing else. `--room-file` is the answer to that too, and to a machine that
keeps its state elsewhere (an unprivileged user, a separate data partition). The default falls
back to the machine's state directory `/var/lib/csi/csi-room.ini` only when the executable's own
location cannot be determined — and never to a relative path, which was the original mistake: a
service without `WorkingDirectory=` looked in `/`, found nothing, and silently re-measured the
room on every boot.
When the unit file itself lives in the deployment directory (the bench keeps
`csi-motion-monitor.service` and `csi-room.ini` together under `/hub/data/csi`, installed with
`systemctl link`), the unit has to name the room file: systemd never tells a service which unit
file started it, so the program can follow its own executable's directory and nothing else.
`tools/csi-motion-monitor.service` is that unit, with the two lines that matter:

```ini
RequiresMountsFor=/hub/data
ExecStart=/hub/data/csi/csi-motion-monitor --room-file /hub/data/csi/csi-room.ini …
```

`--room-file` makes the location independent of where the binary was copied to and of
`WorkingDirectory=`. `RequiresMountsFor=` is not decoration: on a data partition mounted later
than the service starts, the first boot sees no room file, falls back to the shipped level and
re-collects from the first seconds after boot — a verdict that looks fine and a baseline nobody
measured. `systemctl cat csi-motion-monitor` prints both the unit's own path and the resolved
`ExecStart`, which is the fastest way to see what a running board actually uses.

### Measuring the room is a mode, not the default

An argument-free run is the **monitor**: it answers from the first second and keeps running.
`--collect` is the mode that measures the room — it goes quiet for `--warmup-s` (10 s in this
mode), collects for `--collect-s` (30 s), prints what the room's resting level turned out to
be, and exits.

* The silence is not cosmetic. A link is not itself for its first seconds — the driver is
  re-broadcasting, the auto grid is reading its first samples — and a level frozen over that
  stretch partly describes the moment the tool attached. Every datagram in it is discarded and
  counted (`静默期丢弃 N 个数据报`), so neither the grid, nor the ring, nor the baseline sees it.
  `--warmup-s` also applies to the monitor, where its default is `0`: a service that answered
  ten seconds late on every boot would be worse than one measuring a slightly greener window.
* The window sizes the freeze: 30 s at the default cadence asks for 108 evaluations,
  nine tenths of what the window can deliver. A budget spending the whole window would finish
  every run one sample short, because filling the ring and a grid retarget eat evaluations too.
  That count is a **target, not a condition**: the collection run is ended by its own deadline,
  and whatever it scored by then is frozen (`PRESENCE_MIN_COLLECTED` evaluations is the floor,
  because a q25 of two samples is one packet's opinion). How many evaluations a window scores
  is a property of the radio — a link that cannot keep its window 70 % full scores fewer —
  and throwing away the operator's 30 s over that would lose the measurement, not protect it.
* Collection does **not** verify that the room was at rest. The run is started by somebody
  who has just confirmed the room is empty, so their word is the input and every scored
  evaluation in the window becomes the level; the report's `q95/q25` is what is left to check
  afterwards, and the operator reads it. The motion verdict is the least trustworthy number on
  a noisy link — a stream whose features sit outside the fitted range reads `p=1.000` in an
  empty room — and rejecting a room the operator can see through their own door only loses
  the baseline.
* The level is the q25 of that stretch and the report prints `q25/median/q95` with their
  ratio: a stretch that was really at rest has them close together, a room with somebody
  crossing it does not. That is how an operator tells a stored level from a lucky one.
* `--calibrate` is implied, because the level written is the one every later run reads.
* Exit status is `3` when the window closed with fewer than `PRESENCE_MIN_COLLECTED` scored
  evaluations — a window too short for the link, not a room that refused to settle — so a
  script cannot read an empty result as a success.

Naming a window implies the mode (`--collect-s 60`), and `--collect-s 0` switches it back off.

`--calibrate` is the deploy-time command on the monitor — a run without `--collect`, where
nobody is standing at the door to say the room is empty. It ignores what is stored and collects
only a stretch whose level is not rising: a tick whose level sits more than 10% above the
streak's lowest (`PRESENCE_STILL_TOLERANCE`) starts the count again. In the default mode that is
the whole guard, and it is weaker than the one it replaced — with no motion verdict running there
is no witness that nobody crossed the room, and a level test cannot see a person moving at a
constant level. The operator's confirmation is what stands in for it, which is why the run says so
at start-up and asks for an empty room; `--with-motion` puts the second witness back, since naming
that flag also implies the verdict the witness reads. A wrong baseline is worse than none — it is
kept in the file and answers every later run.

That guard exists only for the storing
path: the ordinary
path still freezes after 24 ticks whatever the room was doing, because a room whose
door is open must still be able to start scoring. The count that decides both is the number of
samples collected on the *current* measurement grid: the auto grid retunes once within a run's
first seconds on purpose, and levels collected before that were measured on another distribution,
so counting them toward the cap let a window reach its limit while staying short of what the
freeze needs — such a `--calibrate` run then sat at 校准中 15/24 to its deadline and wrote nothing
in a room that had sat still the whole time. The difference shows up in the file,
which is where it matters — an ordinary run drifts its baseline down to the truth
afterwards on its own (it keeps learning while the room reads 无人), but it has
already written the walking level by then.

The file is INI and meant to be read:

```ini
schema = 1

[30:ae:a4:9c:65:5c]
collected_at = 2026-12-02T05:40:00Z
presence_base = 0.01234
energy_q25 = 0.01234
energy_median = 0.01310
energy_q95 = 0.01520
energy_n = 24
grid_pps = 20
window_ms = 1000
eval_ms = 250
lag_slots = 1
```

Only `presence_base` is applied. The distribution beside it is what makes the number
questionable later — "q25 0.0123 with a median of 0.0131 over 24 ticks" says whether
that level was measured in an empty room or a busy one, where a bare constant says
nothing. Deleting a device's section (or the whole file) re-measures it; so does
`--calibrate`. A grid field that disagrees with this run is reported in the file and
ignored as a precondition: the resting level is a per-frame quantity, so a retune
changes how deeply it is averaged, not what it measures — and a retune no longer
discards presence state at all, which it used to do along with the slot-count
features.

**What the stored number is.** Each scored tick of a collection contributes the mean of
*every* valid sample its window holds, and the level is frozen at the 25th percentile of
those window means — the room's quietest stretch sets it, a single lucky frame does not.
Not the mean of the window's last quarter: that measures whichever burst happened to
arrive last, and on the bench two collections of the same empty room, 40 s apart, froze
0.583 and 0.263 (a factor 2.2, against a verdict that has to resolve 5.5%). The *live*
verdict still reads the freshest quarter, so somebody walking in is answered on the tick
they arrive — only what outlives the run reads the whole window.

A tick is *shown* as soon as the window fills, but it is printed as `低置信` when
its evidence was thin: a window less than 85% full (`CONFIDENT_OCCUPANCY`, while
70% is enough to score it), or a threshold sitting on the empty-room floor while
the reading still crossed it (`链路差`). Both describe the link rather than the
room, so they are shown and never counted as ordinary verdicts; the summary says
how many were flagged: `low_conf=…`.

### When nothing is scored

A tick with no host verdict prints why, in the numbers that decide it, because
"没有输出" has three different causes and the fix is opposite for each. The line is
printed **once per cause**, not once per tick: the counts inside it drift every tick
(`2/12`, then `3/12`) while the cause does not change, so the first blocked tick
explains itself and the next five hundred leave the screen alone. A scored tick clears
the record, so the line disappears when scoring resumes and reappears if anything
blocks it again. On a starving link the three wordings — thin window, refilling ring,
stalled stream — are one situation seen three times (each arriving frame clears the
stall flag, two seconds later the window is thin again), so they share one suppression
key and the screen keeps a single line. Examples:

```text
本机: 不计分(窗口 9/20 格有效，需 14（45%），环还在填 9/20 格 | 包 26.4/秒 采样 9.1/秒 重复ts=212 逐字节重复=104(39%) | 掉帧 超量=198 迟到=0 无效=0)
本机: 不计分(环还在填 49/60 格（刚启动或栅格刚重设） | 包 18.2/秒 采样 18.0/秒 重复ts=0 | 掉帧 超量=0 迟到=3 无效=0)
```

* `环还在填 a/b` — the ring has not received a whole window yet: after the start, and after
  **every** grid retune, because a retune rebuilds the ring from empty. It resolves by itself
  inside one window and is not a fault.

* `窗口 v/w 格有效，需 n` — `n` is the requirement actually applied:
  70% of the window (`MIN_OCCUPANCY`) or the 8 valid samples both features need
  (`FEATURE_MIN_SAMPLES`), whichever is larger. On a window of 12+ slots that is the
  70% rule; on a short window the sample floor is what decides, and the number shown
  is that one. Still filling in the first seconds is normal; stuck at a low
  percentage is not.
* `包 x/秒` versus `采样 y/秒` — packets delivered, and **distinct device
  timestamps**, which is all a slot grid can ever fill. If the packet rate is a
  multiple of the sample rate (`重复ts` climbing), the broadcaster forwards one
  sample as several packets and the grid has to follow the sample rate: pin
  `--pps <采样>`. If the two agree but the window still half-fills, the samples
  come in bursts — `ts_gaps` in the summary shows the shape (`[<1:0 1-5:0
  5-20:405 20-50:0 50-100:0 >=100:134]` means four stamps 10 ms apart, then a
  134 ms gap). A burst stream cannot fill a grid faster than the bursts, whatever
  its rate; `--pps auto` sizes the grid to the shape (see [Sampling rate]), and
  only a hand-pinned fast grid leaves it stuck.
* `逐字节重复=n(xx%)` — packets whose payload is byte for byte the previous packet's,
  shown only when non-zero. **Distinct timestamps do not rule copies out**: the driver
  stamps every reception anew, so a frame retransmitted by the sender's own link to the
  AP arrives again with a fresh timestamp and is counted as a new measurement of the
  room. No real resample can repeat: every tone carries the receiver's noise. Copies are
  the quiet failure — they cannot fill a second slot, they only weight the slot they land
  in by the retry count, so occupancy drops *and* the level that remains follows the
  link's retry state. Above ~10 % the fix is the sender's radio (closer to the AP, another
  channel, a slower send interval), not `--pps`; `--list` prints the device-clock gap
  histogram next to this so the two starvations can be told apart, and `--collect` says
  which one it hit when the window comes up short.
* `掉帧 超量/迟到/无效` — frames lost to slot collisions, to arriving after their
  slot committed, and to payloads that failed to decode. Non-zero `无效` or
  `layout_err` means the problem is the payload, not the rate.
* `seq_gaps` / `lost` / `out_of_order` in the summary — frames the radio never
  delivered, which the tick line cannot show. A halved arrival rate is usually this
  rather than the grid: one 40 s probe measured 12–15 pps arriving while the device's
  own sequence numbers said ~30 pps, i.e. 29% lost over the air. `--pps auto` then
  sizes the grid to what actually arrives (3 pps there, from 3.9 events/s), which is
  the honest answer — the missing samples cannot be scored either way — and no `--pps`
  value brings them back. Fix the link instead: the V5 firmware's default was subnet
  **broadcast**, which 802.11 sends without ACK, retry or rate adaptation; pointing
  `CONFIG_CSI_TARGET_IP` at the host took that probe from 29% lost at 28 pps to
  under 0.1% lost at the full 100 pps.
  Read `lost` as an upper bound: a datagram that overtakes its neighbour makes the
  next one look like a gap of its skip distance, and the late arrival is then booked
  as `out_of_order` rather than refunding it, so `lost` of a few frames with a
  matching `out_of_order` is reordering, not air loss.
* `已停流 Ns，窗口里是 v/w 格旧数据` — nothing has been admitted for longer than the
  stall timeout: **2 s, or three slots of the grid in force when the grid is slower**
  (`--pps 1` → 3 s). The window may be perfectly full; it describes a room state that is
  no longer reachable, so scoring it would present a past verdict as current. The grid
  term is not decoration: on a burst-fed link the tool sizes the grid to the arrival
  clusters, so a 1 pps grid is *silent* for a second between ordinary batches. The flat
  2 s crossed that line between every batch, which threw away the tick's verdict each time
  and alternated this refusal with the verdict line for the whole run. When the resting
  level behind that frozen verdict came from the room file, one more line names it — the
  level, how many ticks it was measured from, the grid and the hour, and the file it came
  from — because a stalled stream is the one moment a stored level stops being a convenience
  and becomes the answer itself. Nothing is printed for a restored level at start-up: the
  banner already says how many devices the file anchored, and repeating it per emitter
  before a single verdict exists only buries the lines that mean something.

The summary carries the same instruments once per source: `pps_in` (packets),
`pps_sample` (distinct stamps), `grid`, `retargets`, `ts_rep` and the `ts_gaps`
histogram, so a run that under-filled its window is diagnosable from its last line.

The notes around those numbers follow the same rule as the refusal line: one per cause,
not one per summary. `NOTE: 本机阈值仍为出厂值` returns when another calibration window
is discarded, `NOT SCORING` when a different rule applies, `WARNING: …` when the grid
retunes, and `主机判决已停更` once per batch of verdicts — it is keyed on how many
verdicts have been scored, so a link trickling frames without producing a new verdict
cannot re-arm it, which is what made that one line repeat every five seconds for hours.
A board whose link stays broken printed five identical blocks per 25 s before this.

The summary block obeys the same rule about itself, keyed on what the block *decides* —
the answer on screen, the bar under it, the grid and window it was measured on, and whether
the source is scoring at all. Counters are deliberately left out of that key: datagrams,
evaluations and verdicts all climb on a healthy link, so a key built from them moves on
every report and the block returns every `--summary-every` forever — which is exactly the
wall of near-identical blocks this replaced. That wall is now off by default
(`--summary-every 0`): what the block used to say that was news is already said by a verdict
line or by one refusal note, and the rest is instrumentation to ask for. What reaches the
screen instead:

| the room | the screen |
|---|---|
| CSI arriving, verdict unchanged | nothing new: the verdict line already on screen is still the true one |
| CSI arriving, verdict changed | one verdict line — `[ 43.1s] a4:cf:12:34:56:78 本机: 有人 运动 p=0.812 bar=0.611` |
| the tool cannot score | the block **once** — `NOT SCORING`, the grid, what the window still needs, and the promise `（以上说明只打这一次：判不了就完全静默，能判定或原因变了再报；CSV 与逐帧判定照常在写。）` — then silence |
| scoring resumes | the verdict line again: a tick that refuses to score clears the verdict on screen, so the first scored tick after a gap always prints even when it repeats the old words |

The verdict line is keyed on the words it is built from — 有人/无人, 运动/空闲, 低置信, and
the calibration countdown in eighths — because two ticks with the same words are the
sentence the operator already read, and four identical lines a second bury the change when
it finally comes.

One note is printed by the tick rather than by the block, because the block is the wrong
host for it: `WARNING: N pps 的栅格下窗口最短只能到 X s …` fires while the room **is**
answering, just on a window the grid had to stretch. A window is a frame count, so a slow
grid lengthens it — 1 pps needs 12 s before the features will score at all — and every
verdict then describes a room that left a while ago, which is also what stamps 低置信 onto
most of them. Nothing on the screen showed that; the summary block only fires when the room
cannot answer.

It is keyed on the *situation* — the grid in force and the window length it forced — and it
speaks only when that length is at least double the requested one **and** at least 3 s.
Both limits were earned: the first version keyed the note on the advice it printed, that
advice being a rounded copy of the live sample rate, and the rate breathes by a frame per
second, so the line returned twenty times a minute — the wall this whole change exists to
take down, rebuilt by the change itself. It also quoted that rate back as a flag to pass:
on a board delivering 57 packets/s in 6 clusters/s it recommended `--pps 55`, which would
have widened the window to 55 slots the link cannot fill, contradicting the summary's own
"this grid was chosen on purpose" in the same second. The note now prices the requested
window in **events per second** and names no grid of its own.

There is deliberately no heartbeat. An hour of silence from this program means an hour of
dead link, which is the truth; the CSV keeps recording every tick either way, and the
closing report of a `--duration` run is always the full block — that one is copied into
bug reports and compared against the CSV tail.
### Response time

The host verdict is a window verdict, so its floor is `--window-ms`: the features
describe a whole window and cannot answer sooner. Above that sits the hit-count
hysteresis, stated in time (`--hold-ms` / `--release-ms`, default **500**/750) and
converted to tick counts from `--eval-ms`, so raising the cadence no longer shortens the
confirmation window behind your back — which is what makes `--eval-ms 100` usable when the
room matters more than the stability:

```bash
cargo run --release -- --eval-ms 100 --hold-ms 600    # answers ~0.6 s after a step
```

Entry asks for **2** scored ticks rather than the reference's 4. The scored statistic is a 1 s
window median, so the debounce only adds delay on top of evidence that had integrated a second
by itself: replaying `captures/cal.csv` through this state machine (933/933 ticks reproduced)
put the first 运动 at +1.0 s with 4-in and **+0.5 s** with 2-in. The measured price is idle
misjudge area 3.0% → 7.7% on that single labelled walk, so the trade is one flag, not a
rebuild: `--hold-ms 1000`. Read both numbers as one-event, one-file estimates: that capture is
two runs appended into one file (its `t_s` restarts at the 106th data row, so `score_events.py
refuses it as it stands), and its threshold was pinned at 0.9866 by a startup calibration,
which makes its false-positive area a property of that operating point as much as of the
debounce. Re-measure on captures taken with the current build before treating 7.7% as a cost.

Release waits for a **lower bar** than entry under the reported-jitter fusion — the arm a
CSI-only stream never selects, so on today's wire the two bars are one — and under that
fusion the bar is anchored to the room rather than to the fitting capture:
`min(entry, max(floor, room + margin))`, where `floor` is
`sigmoid(JITTER_IDLE_Q95_LOGIT - JITTER_RELEASE_MARGIN_LOGITS)` — the empty-room level the
jitter weights were *fitted* on, one margin below, today the fixed probability 0.0476 — and
`room` is the level the scored statistic is seen at **while the verdict says idle** (an EWMA
over `REST_LEVEL_ALPHA`, needing `REST_MIN_IDLE_TICKS` consecutive at-rest ticks so the ticks
the entry debounce spends at the walking level cannot seed it). A pause inside a walk dips the
window median under the entry bar without reaching the room's rest level, which is why one
crossing used to be reported as several episodes. Two consequences are deliberate. A room that
never gets as quiet as the fitted floor — a fan, a pet, a link noisier than the capture the
weights were fitted on — releases at *its own* level instead of holding 运动 forever; and where
its level plus the margin would sit above the entry bar, the `min` collapses the two bars onto
each other, which is the upstream single-bar behaviour: it can split an episode, which an
operator can see, rather than latch, which they cannot. The ratio pair keeps the reference's
single bar, and `host_release` in the CSV records the bar in force per tick.

`enter_lag` is therefore dominated by the host side — one window plus its confirmation
counter — and that is the number to read, not the flicker of a single tick.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--listen <ip>` | `0.0.0.0` | bind address; the firmware sends to `CONFIG_CSI_TARGET_IP:5005` (unicast), or the subnet broadcast address when that option is empty |
| `--port <port>` | `5005` | UDP port |
| `--pps <n\|auto>` | `auto` | slot grid rate; `auto` starts at 20 pps and retunes once to the grid the measured arrival shape can keep full |
| `--window-ms <ms>` | `1000` | detector window |
| `--eval-ms <ms>` | `250` | report cadence |
| `--lag-slots <n>` | `1` | autocorrelation lag in slots |
| `--threshold <p>` | `0.66218` | operating point until startup calibration replaces it |
| `--hold-ms <ms>` | `500` | scored time above threshold before 运动 asserts (`1000` = the reference debounce) |
| `--release-ms <ms>` | `750` | scored time below the **release** bar before it releases; under the reported-jitter fusion (not fed by this wire) that bar is `min(entry, max(fitted floor 0.0476, room rest level + margin))`, so a room that never reaches the fitted floor releases at its own level instead of latching, and `host_release` records it per tick |
| `--on-hits/--off-hits <n>` | 由上面两项折算 | low-level form, hit counts; overrides the ms knobs |
| `--no-hampel` | off | disable the 5-sigma Hampel pre-filter |
| `--calibrate` | off | re-measure the presence resting level, collecting only a stretch where the motion verdict is quiet **and** the level itself did not rise, and store it in `--room-file` |
| `--presence-fused` | off | score presence the reference's way, `deviation + 0.5 × activity`, where `activity` averages the motion verdict; off means presence reads the room's level and nothing else |
| `--presence-only` | **on** | answer 有人/无人 and nothing else: no 运动/空闲, no `p= bar=`, no `链路差`, no `标定未完成`, and the motion threshold is never calibrated. Presence is unaffected — it never read the motion verdict — and the CSV keeps every column. This is the default; the flag only restates it |
| `--with-motion` | off | put the motion verdict back: the verdict word, its probability and release bar, the `链路差` flag, and the threshold's calibration loop. Naming a motion knob (`--threshold`, `--hold-ms`, `--release-ms`, `--on-hits`, `--off-hits`, `--presence-fused`) implies it; between the two flags the last one written wins |
| `--presence-enter <比例>` | `0.055` | presence entry band, as a fraction above the room's resting level (+5.5%); must exceed `--presence-exit` |
| `--presence-exit <比例>` | `0.025` | presence release band (+2.5%); a release line at or above the entry line is refused, since that is a comparator and not a hysteresis |
| `--presence-hold-ms <ms>` | 一个判定窗 | time above the entry band before 有人 asserts; unnamed is one window of the grid's own length (window 1 s → 1.0 s, 4 s → 4.0 s), never below the shipped 2 evaluations |
| `--presence-release-ms <ms>` | 三个判定窗 | time below the release band before 无人; three windows, so the verdict cannot change faster than the measurement behind it can. Naming either one restores the shipped reading for the other |
| `--room-file <path>` | `csi-room.ini` beside the executable (fallback `/var/lib/csi/csi-room.ini`) | where that level lives; the resolved absolute path is printed at start-up, and the directory holding it is created by the run that first measures a level, so a fresh machine needs no `mkdir`. Never the working directory (a service without `WorkingDirectory=` silently re-measured the room every boot). In a checkout "beside the executable" means `target/debug`, so `cargo clean` re-collects the room; a read-only program directory (squashfs root, OTA image) needs `--room-file <writable path>` and says so with `[warn]` while still answering. A missing file is created the first time a baseline freezes, and a loaded one skips `校准中` entirely |
| `--csv <path>` | — | append one row per evaluation tick |
| `--duration <sec>` | — | stop after N seconds and print the summary |
| `--collect` | off | measure the room's resting level, report it, exit. Waits `--warmup-s`, collects over `--collect-s`, implies `--calibrate`, sizes the freeze to nine tenths of the window, stores the window it measured without second-guessing whether the room was at rest, and exits `3` only when too few evaluations were scored to freeze a level. **Off by default** — an argument-free run is the monitor |
| `--warmup-s <sec>` | `0` | discard everything received during the first N seconds — no tick, no grid reading, no baseline — in either mode. In `--collect` mode the wait defaults to 10 s so the window holds ordinary seconds of the link instead of the moment it was asked to start |
| `--collect-s <sec>` | `30` (used with `--collect`) | how long the collection mode measures for; naming a window turns the mode on, `0` turns it off. `--room-file` then stores the q25 of the window named |
| `--list` | off | parse headers only: the first frame per peer, one line per late arrival, and a closing per-peer report — rate, seq gaps, distinct timestamps, the arrival-gap histogram on the host clock, the same histogram on the **device** clock, and the share of frames whose payload is byte-identical to the previous one |
| `--mac <aa:bb:...>` | — | track one source only |
| `--quiet` | off | suppress the verdict/refusal lines; summaries and CSV keep being written |
| `--verbose` | off | also print what the *link* is doing: the `[rate]` retune line, the trained-weights caveat, the presence debounce re-derived after a retune, and the stretched-window warning. All four describe the link rather than the room, so the bare run stays silent about them and prints only the answer; the grid, window and calibration still change exactly as they would have. Turn it on when the link is the question |
| `--summary-every <n>` | `0`（不打） | how often the room is checked for a health block. The bare run is edge-triggered only: one line when the answer moves while CSI arrives, the whole block once when the link stops being decidable, silence otherwise. `--summary-every 20` puts the health block back every 5 s while you are debugging a link |

Read `--help` for the long form of each note.

## Sampling rate

`--pps` defaults to `auto`. The grid is first built at 20 pps — what the demo
firmware actually sends, its CSI being driven by a router ping — and once at least
60 samples spread over at least 3 s have arrived, it is retuned **once**, from the
arrival *shape* rather than from the rate:

1. the inter-packet gap histogram is replayed onto a timeline, rescaled so that its
   length equals the measured span — bucket midpoints alone left a 4.95 s run 22%
   short, and that missing tail read as slots nothing could fill;
2. gaps of 50 ms or more are counted as boundaries between arrival *events*, and the
   candidate grid is capped at the event rate: a slot boundary falling inside the
   silence between two batches cannot be filled by any packet, so above the event
   rate the occupancy a tick is judged against is unreachable however good the link;
3. on that timeline every candidate grid is measured: how full each sliding
   `--window-ms` window gets, keeping the 10th percentile rather than the average,
   because the dips are what starve a verdict;
4. the fastest grid under the cap whose worst window still reaches 85% wins, and a
   window too short to hold the 8 valid samples each feature needs is lengthened
   along with it — computed from the **configured** length, not stretched off whatever the
   grid before it needed. One slow reading must not leave the rest of the run verdicting on
   2 s of history: the grid climbs back as soon as the room starts moving, and every extra
   second of window is a second added to entry and leave latency, which is what the field
   protocol is scored on.

The bound on that search is 100 pps, deliberately the rate the shipped weights were
fitted at: the search only walks *downwards*, so while the bound was 60 no `--pps auto`
run could reach the grid the fusion was trained on whatever the link did — and the tool
then warned on every summary about a mismatch its own constant made unavoidable. Under
the jitter fusion that warning would also be about weights no longer in use, so it is
printed only while the ratio pair is what produces the verdict.

The rate alone cannot make this decision, and on real hardware it made the wrong one
twice. The V5 board delivers ~25 samples/s as four stamps 12 ms apart every ~160 ms: a
24 pps grid measured that rate perfectly and still filled barely half its slots, because
the four collide in one slot, and the tool printed 不计分 indefinitely. Sized to the
shape alone the same stream chose 7 pps, scored every tick, and still averaged 90%
occupancy against a confidence bar of 11 of 12 slots — 47 of 63 steady-state ticks ran
低置信 over a shortfall the firmware cannot physically avoid. Sized to the ~6.4
events/s the board actually delivers, it lands on 6 pps with a 2 s window, fills all 12
slots, and scores every tick without the flag. A uniform stream still gets its own
rate — there are no event boundaries to cap it — which is what the
simulator runs in [Testing without hardware] check.

A retune throws the slot-counted window away, so repeats are rationed rather than
continuous: the first tuning reads the whole stream, and each later one reads only the
arrivals **since the previous tuning** — measured cumulatively, the rate would always
include the grid it is meant to correct and drift back to it. A repeat then has to be
sustained for 30 s, may only raise the grid (the one exception being a window *measured*
under the scoring floor, which only coarser slots can fill — see below), and the third one
is the last; pin a number (`--pps 16`) to keep the grid fixed across runs. The bound
exists because the V5 board
raises its own rate the moment somebody walks: a grid tuned in an empty room met 90 pps
and spent the rest of the run discarding 59% of the frames as `excess`, with no way to
notice under the old one-shot rule. The jitter threshold and the room's calibration
survive a retune (they are functions of wall-clock windows, not of slots); the ratio
pair, which is not, still restarts — the summary line says which of the two happened.

That choice is made once, from a replay of the gap histogram, and **a gap histogram
cannot see loss**. A link delivering 45 distinct samples/s fills a 45 pps grid to 100% in
the replay while the ring may be holding valid samples in only two slots out of three:
the real V5 capture measured 0.82 at the 10th percentile on its grid, 162 of 885 ticks
under the 85% confidence bar, and the `[rate]` line went on promising 100% with nothing
in the tool able to refute it. So every tick now records the ring's per-slot occupancy —
once the window is full, and whether or not that tick scored, since a window too empty to
score is exactly the evidence missing — and the summary reports it as
`occ=均值/最差`, cleared whenever the grid changes because occupancy belongs to the slot
width that produced it.

A measured worst under the 70% scoring floor is a third reason to retune and the only one
that can fire when the arrival shape certifies the current grid — but only after 3 s of
ticks under that floor, because one such tick is a hiccup any link produces. It is also
the only reason allowed to **lower** the grid, and it lowers it by exactly half. Making the
slots finer cannot fill them, and the failing grid is by construction the fastest one the
prediction approves — nudging one pps would pay a whole window and its calibration to
change nothing, whereas the measured step that recovered this link was 12 pps (worst 78%)
to 8 pps (92%). Half, and not the event-cadence cap the other rules use, because the tuning
window still describes mostly the regime being abandoned: on the first run of this rule a
mid-run slowdown settled the monitor on a **1 pps grid with a 12 s window** — two seconds
of quiet read as "0.1 arrival events per second, 520 samples each" — which is a verdict
every twelve seconds bought by a lull. The walk continues under `RETUNE_MAX` if the next
window, which will describe the new regime, still disagrees: 60 → 30 → 8 in that run.
Between 70% and 85% nothing moves: that band is 低置信, not an unscoreable window, and
trading a working window for a few points of occupancy is not a trade worth making. The
`[rate]` line now prints the abandoned grid's measured figures next to the new grid's
prediction, so a promise and a fact can be told apart on the spot.

The grid is not cosmetic. It decides what a window and a lag *mean*, and therefore
what the calibration is anchored to: the same 15 Hz stream calibrated to **0.63** on
a 16 pps grid and to **0.91** on a 20 pps one — a larger effect than most of what the
calibration itself is adjusting. A hand-pinned default also made two
runs of the same room non-comparable, which is why the rate is now measured instead
of assumed.

The trained weights stay a separate problem: they were fitted at 100 pps, where
lag = 1 slot is 10 ms. `grid=`, `retargets=` and `occ=` in the summary state what rate is
being measured, how many times the grid was retuned to it, and how full the window
actually got on that grid; the standing warning says when that is not 100. Read
运动/静止 rather than absolute probabilities until the weights are refitted at the
real rate.

## Testing without hardware

```bash
python3 tools/simulate_broadcaster.py --dst 127.0.0.1 --port 15009 \
    --pps 50 --duration 20 --move 6:12 &
cargo run -- --port 15009 --pps 50 --csv /tmp/run.csv --duration 20
cargo test        # wire format, detector, admission, CLI, pipeline
```

The same plumbing check runs against the other firmware's framing:

```bash
python3 tools/simulate_broadcaster.py --adr018 --node 1 --dst 127.0.0.1 \
    --port 15010 --pps 100 --duration 20 --move 6:12 &
cargo run -- --port 15010 --pps 100 --duration 20   # source shows a4:01:00:00:00:01
```

`--move` takes several comma separated ranges, so a run can hold the two-bouts-in-one-
calibration-window shape that contaminates startup calibration. The broadcaster sends CSI
frames only — no RESULT frame, no reported jitter — which is the wire the device gives
today.

A mid-run rate change is reproducible as well, which is the one arrival shift the grid
cannot be allowed to miss. `tools/run_at_offset.py` runs the broadcaster with its device
clock shifted, so a second process continues the first one's timestamps instead of
running them backwards:

```bash
cargo run -- --port 15011 --pps auto --duration 96 --csv /tmp/double.csv &
python3 tools/simulate_broadcaster.py --port 15011 --pps 45 --duration 42 --move 30:38
TS_OFFSET_S=42 python3 tools/run_at_offset.py --port 15011 --pps 90 \
    --duration 92 --move 60:70          # same source, twice the rate, clock continues
```

Expect three `[rate]` lines — 45, then 53, then 90 pps, because each tuning measures only
the arrivals after the one before — `excess` flat once the grid catches the stream, and
`thr=… [startup] cal=true` unchanged across the two repeat tunings.

The same pair of commands run in the other order reproduces the lull, which is the case
the *prediction* cannot see coming and the *measurement* can: 60 pps for 55 s sizes the
grid, then 8 pps leaves 7 slots in 8 empty and every tick refuses to score while the rate
rule alone would refuse to move (a repeat may only raise the grid).

```bash
cargo run -- --port 15012 --pps auto --duration 112 --csv /tmp/drop.csv &
python3 tools/simulate_broadcaster.py --port 15012 --pps 60 --duration 55
TS_OFFSET_S=55 python3 tools/run_at_offset.py --port 15012 --pps 8 --duration 55
```

Expect the second `[rate]` line to name the measurement rather than the shape
(`实测最差只填到 …%，低于判分线 70%`), to halve the grid (60 → 30, window still 1000 ms)
and not to over-correct, then a third line taking 8 pps with a 1.5 s window once the
tuning window describes the new regime — `occ=1.00/1.00` again afterwards. If the second
line lands anywhere near a 12 s window, the coarsening step has been made cleverer than
half again, which is the mistake this scenario exists to catch.

Check that rather than trusting it: the summary line has to end `fusion=ratios`, the only
fusion a CSI-only stream feeds, and the run has to show the retune rather than a pinned
grid. The hysteresis, the evidence hold and the calibration-contamination path are all
exercised by these runs through the ratio pair — the recorded evidence, not a reported
jitter value, is what decides them.

Two or more short bouts inside one calibration window is the shape that contaminates startup
calibration — each bout shorter than the run the burst trim removes, so the evidence holds
a still half and a moving half at once — which is what this reproduces:

```bash
python3 tools/simulate_broadcaster.py --adr018 --node 1 --dst 127.0.0.1 \
    --port 15011 --pps 100 --duration 42 --move 6:8.5,12:14.5,18:20.5 &
cargo run -- --port 15011 --pps 100 --duration 42   # 标定未完成(已丢弃 2 次污染窗, 窗内 38% 为运动)
```

The simulator emits CSI frames only — no RESULT frame, no reported jitter, no verdict
packet — because that is the wire the device gives today; a hardware-free run therefore
exercises exactly what the tool will be fed in the field.

The one failure the simulator used to be unable to reproduce is now in it: `--burst`
forwards N samples per batch and then goes quiet, keeping the sample rate and changing
only the arrival shape — the shape a rate-based grid cannot see. This is the V5 board's
own shape, ~24 samples/s as four stamps 10 ms apart every ~130 ms:

```bash
python3 tools/simulate_broadcaster.py --dst 127.0.0.1 --port 15023 \
    --pps 30 --burst 4 --burst-gap 10 --duration 20 --move 6:12 &
cargo run -- --port 15023 --pps auto --duration 18
```

`--pps auto` retunes there to ~7-8 pps with a ~1.7 s window and scores every tick after
the retune; `--pps 30` on the same stream fills barely half its window and prints
不计分 indefinitely, which is the bug this reproduces.

The simulator's "moving" phase re-randomises per-tone amplitudes every frame,
which is white-noise-like rather than human-like. The trained weights read
*smoothly wandering* turbulence as motion and white perturbation as clutter, so
a simulator run is a plumbing test (socket, parsing, admission, calibration,
rendering, CSV) and not a validation of detection accuracy. Only a walk in and
out of a real room validates that.

## Refitting the weights after a rate change

The fusion weights in `detect.rs` were trained on a 100 frames/s stream, and the
window and the lag are frame counts, so running at any other rate measures a slightly
different physical quantity. Two measured consequences on the V5 link:

* at 5–7 pps the trained features stop responding altogether — through motion the fused
  probability medians 0.01–0.06 where the same room at 60 pps medians 0.997, and no
  threshold recovers the events (best event-level F1 across the whole 0.05–0.9866
  sweep: 0.27);
* at 60 pps the tick-level AUC is 0.72 for `iqr_over_mean` but 0.55 for
  `lag_autocorrelation`: the autocorrelation feature, whose lag was fitted at 10 ms
  spacing, carries no signal there, and the operating point compensates by sitting at
  0.9866 — which is where it over-fires least, not where the two classes separate.

A rate change therefore means a refit, and the CSV makes that an offline job:
`detect.rs` fuses the two recorded features linearly (the recorded logits reproduce to
2e-5), so `tools/refit_weights.py` can score the current constants against the very
same rows, fit new ones by logistic regression, and sweep the operating point. The new
constants are only worth pasting if the `refit` column wins.

Labels are clock ranges, so the capture needs no typing while it runs: 60 s with the
room empty, 60 s of walking, 60 s of somebody sitting still.

```bash
cargo run -- --port 5006 --pps 60 --duration 180 --csv data/cal.csv
python3 tools/refit_weights.py data/cal.csv \
    --seg quiet=6:66 --seg walk=66:126 --seg sit=126:186 \
    --presence-seg empty=6:66 --presence-seg occupied=126:186
```

Labels come from the capture schedule: the device uploads CSI only, so there is no firmware
motion column left to draft ranges from and `tools/field_capture.sh` writes the ranges from
its own schedule (see *Taking the three captures*). The refit tool refuses to stay quiet
about a thin label set — below three labelled events it says the sweep cannot choose a
threshold.

## Scoring the verdict, not the tick

`refit_weights.py` answers where the bar should sit. It cannot see what a change to the
*state machine* does, and half of this detector's history is state-machine work: the two
quantities that matter there are **how many separate episodes** get reported and **how long
after the step** the verdict arrives. A missed crossing is one lost event no matter how many
ticks it spans, and the entry delay is what an operator feels. `tools/score_events.py`
measures both, and sweeps `--hold-ms/--release-ms` from a single capture by replaying the
recorded evidence through the shipped debounce:

```bash
python3 tools/score_events.py captures/walk1.csv captures/walk2.csv captures/walk3.csv \
    --seg quiet=0:60 --seg walk=60:90 --seg sit=90:150 --hold-ms 250,500,750,1000
echo $?   # 2 = fewer than --require-events labelled events: no operating point is decidable
```

A replay that silently disagrees with the binary is worse than no replay, so three things are
checked before any number prints: the release-bar constants are read out of `src/detect.rs`
rather than copied here, the replay is the same function `refit_weights.py` uses (entry,
band, release, and the 2-tick release floor), and the reconstructed per-tick verdict is
compared with the CSV's own `host_raw` column. Two refusals are deliberate:

* **`t_s` jumping back** means one file holds several runs appended together — `data/cal.csv`
  does, from its 106th data row — and one timeline across two boots scores nothing real.
  Split the file per run rather than passing `--allow-restart`.
* **a partially labelled capture** is not a labelled capture. Episodes outside every `--seg`
  range are reported as unjudged instead of charged to precision, and each label range is
  printed with the median probability against the median threshold that was in force there.
  That line is the difference between "the detector is bad" and "this capture's threshold was
  pinned at 0.9866 by a startup calibration, so nothing in it could ever fire" — which is
  exactly what the surviving walk in `data/cal.csv` turns out to be: probability median 0.28
  against a 0.987 bar. The capture predates the deferred-calibration fix and cannot validate an operating
  point; three captures taken with the current build are what that decision needs.

## Taking the three captures

Three labelled captures with the current build are what the operating point needs, and a
hand-run `--csv` capture is the thing that keeps failing to score. `tools/field_capture.sh`
drives the run instead: it announces each phase, waits, and writes the labels from its own
schedule, so nobody has to hold a stopwatch while walking.

```bash
tools/field_capture.sh --cycles 3 --walk 20 --still 30 -- --port 5005 --pps auto
# then paste the score_events.py line it prints
```

Four things it enforces, each one a capture that was thrown away first:

* **one run per file.** `--csv` *appends*, and `data/cal.csv` is two runs glued together, which
  `score_events.py` refuses. Every invocation picks a fresh timestamped name and never reuses
  one; passing `--csv`/`--duration` yourself is refused rather than silently overridden.
* **quiet phases long enough to calibrate.** Startup calibration is deferred and needs
  `CALIBRATION_BASE_SAMPLES` scored evaluations of *unbroken* stillness — 40 × 250 ms ≈ 10 s.
  A shorter quiet stretch does not calibrate slowly, it never calibrates: the window fills with
  motion, is discarded, and the whole capture runs on the shipped threshold. The script reads
  the constant out of `src/detect.rs` and refuses `--idle`/`--still` below it.
* **a still phase after every walk.** The person standing still in an occupied room is the
  measurement the release bar needs — whether the probability falls below `host_release` once
  movement stops is the one question the latch cannot survive not being asked.
* **a walk out and an empty room at the end**, so absence is labelled rather than assumed.

The sidecar `<csv>.labels` holds the schedule in seconds, and the printed command already
carries it as `--seg` ranges. Before analysing anything, check three fields of the monitor's
own summary: `fusion=ratios` (the only fusion this wire feeds), `cal=true`, and a
`threshold_source` that is not `shipped`.
Any of the three failing means the capture, not the detector, is what needs fixing.

## When the arrivals themselves are the measurement problem

`tools/delivery_profile.py` answers a question the monitor cannot ask from inside its own
slotting: did the frames *arrive* in a clump, and were they generated in that clump or held
and released into it. It binds the port (stop the monitor first), reads the device's
microsecond clock out of each header, and compares the two clocks across the largest burst:

```bash
systemctl stop csi-motion-monitor
python3 tools/delivery_profile.py --port 5005 --frames 3000
```

Three verdicts, one per shape of link. Even delivery says so and the hunt is elsewhere. A
burst whose device clock barely advances says the clock is too coarse to judge — stamp each
frame with `esp_timer_get_time()` and rerun. And a burst that spans seconds of device time
while arriving in milliseconds names the culprit: something between the radios buffered the
frames, which on a broadcast CSIU stream is station power save holding them to a DTIM beacon.

This exists because of a specific bench result. `--list` printed 50 frames inside one 0.0 s
sample while the long-run average read 96 pps, sequence numbers showed 5 948 sent against 4
500 received, and every presence collection reported a window median 13–19% above its own
q25. A per-second grid cannot be filled evenly by a link that delivers thousands of frames in
under a second and then stays silent, so the grid, the energy estimate and the baseline
quantile were all measuring arrival order rather than the room. No monitor-side constant fixes
that; the sender's delivery shape is the thing to measure first.

`--list` now answers the follow-up question by itself, because on this bench the separate probe
script was the step that kept getting skipped: it prints the gap histogram twice — host arrival
clock and device RX clock, same bucket edges — plus the share of frames whose payload is byte for
byte the previous frame's. A genuine resample carries the receiver's own noise in every tone, so
an exact repeat is one 802.11 frame heard twice: a MAC retransmission the sniffer counted as a
second measurement, stamped SIFS + ACK (microseconds) after the original. Copies cannot fill a
second slot, they only weight the slot they land in by the retry count, so occupancy stays low
*and* that slot's energy follows the link's retry state — an empty room whose baseline drifts with
the Wi-Fi weather. If instead the duplicates are near zero while the device histogram is full of
≥ 50 ms holes, nothing was duplicated and the receiver spent those milliseconds elsewhere: a
station that must also push its own CSIU datagrams to the monitor loses the sniffing context to
its own uplink. Lower the sender's rate or move the receiver nearer the AP, and the grid fills by
itself. Both need the port to themselves:

```sh
systemctl stop csi-motion-monitor
./csi-motion-monitor --list --duration 30
```

## What the firmware has to deliver first

Nothing in this directory can repair a link that delivers the room in bursts, so the two
ESP32 projects beside this one carry part of the contract. Three of its terms are configuration,
and they are the ones that were missing on the bench:

| Knob | Side | Why it is a measurement issue, not a network one |
|---|---|---|
| `CONFIG_CSI_UDP_TARGET_IP` (receiver → monitor) | `csi_recv` | A limited-broadcast datagram is not forwarded to the router's wired side, is rebroadcast at the lowest 802.11 basic rate (~3 ms for a 358 byte frame, so ~30 % of the channel at 100 Hz) and is acknowledged by nobody. Unicast to the monitor fixes all three at once. An empty value now aborts the boot rather than publishing into the void. |
| `CONFIG_CSI_SEND_TARGET_IP` (probe destination) | `csi_send` | The probe's destination decides whether the router acknowledges it. Sent to the subnet broadcast address it carries a broadcast address, so the sender → router hop had no MAC ACK and probe loss there was indistinguishable from CSI-path loss. Point it at the receiver, which now drains the port (`CONFIG_CSI_PROBE_SINK_PORT`, 5006) instead of answering each probe with an ICMP port-unreachable. |
| `CONFIG_ESP_WIFI_AMPDU_TX_ENABLED` **off**, with `RX_BA_WIN=16` and `DYNAMIC_TX_BUFFER_NUM=64` | `csi_recv` only | A-MPDU is the one driver feature that un-makes the grid on purpose: it holds several datagrams back to share one transmit opportunity, so the monitor gets 4–8 of them inside a millisecond and the slots between stay empty. The slot grid runs on the *arrival* clock, not on the RX stamp in the header, so the header timestamp cannot rescue it. Measured on the bench: destination = broadcast gave 1 gap under 1 ms in 130 and a full 20 pps grid (a BA session only exists for unicast, so nothing could aggregate); destination = the monitor's unicast address raised arrival to 69 pps but filled only 8/20 slots, and the baseline came out at `q95/q25 = 2.64`. Throughput was never the reason to want it — 69 pps of 298 B is 20 kB/s — so reliability is bought with the enlarged TX buffer and RX BA window instead, neither of which changes emission spacing. It stays off on the sender for the same reason. |

The receiver's periodic `stats:` line is what to read while tuning a room:
`udp_ok` is what the monitor should see, `probe_ok`/`probe_gap` what the sender actually
emitted as far as this board can witness, `queue_drop` and `bad_word_drop` are the losses
inside the board, `chan` is the channel every accepted frame came from, and `filter=DISABLED`
means the sniff filter was never armed — the failure that used to look like a dead radio.
A `router CHANNEL CHANGED` line is a measurement event: the room's baseline belongs to the old
channel and has to be recollected.

Two formerly-zero header bytes now travel with every frame, still version 1 and still 42 bytes,
so older monitors keep parsing them (`csiu.rs` exposes them as `rx_channel`, `rx_rate`,
`probe_seq8`, all zero meaning *not reported*):

| Bytes | Carries | What it decides here |
|---:|---|---|
| 10–11 | `(capture channel << 8) \| rx rate index` | Frames off the router's channel belong to another subcarrier grid and cannot be rejected downstream — the payload carries no channel — so the firmware gates them and reports the value it gated on. More than one rate value over a run means legacy-OFDM and HT frames are being averaged into one baseline. `--list` prints `ch= rate= probe=` on the first frame. |
| 29 | low 8 bits of the newest probe sequence | The emission rate, which arrival counters cannot produce. The grid and the occupancy bars are currently derived from what arrives, so a link that loses every third probe drags its own grid down and then never reaches the occupancy a collection requires. The value repeating means one probe produced two samples — a MAC retransmission, i.e. a duplicate rather than an extra sounding. |

The receiver's serial CSV header follows the same cleanup: the column that used to be
`first_word` is `bad_drop`, the cumulative count of frames discarded for an invalid first CSI
word. It can no longer be per-frame, because such frames are dropped before publication — the
per-frame value was always `0`, which read as "every sample is clean".

Bringing a room back in that order: set the two IPs, rebuild both
(`grep ESP_WIFI_AMPDU_TX build/config/sdkconfig.h` proves the config reached the binary — it must
read `/* CONFIG_ESP_WIFI_AMPDU_TX_ENABLED is not set */`, since `sdkconfig.defaults` is what a
clean build actually reads), then rule out the monitor's own NIC before blaming the air:
`ethtool -c <iface>` (adaptive-rx coalescing hands the socket a burst per interrupt) and, if the
monitor is on Wi-Fi, `iw dev <if> get power_save` (a sleeping station is fed its buffered
unicast at its listen interval, which is a burst by design — `iw dev <if> set power_save off`).
Then run `tools/delivery_profile.py`: a device-clock span far larger than the arrival span means
the frames were emitted spread out and *held* somewhere, which is what aggregation, coalescing or
station power save each look like. Only then `--collect`, and read the report's own
`q95/q25` before trusting the number it wrote: an occupancy under 85 % or a `q95/q25` above ~1.05
is the link talking, not the room, and a quiet room collected that way becomes a threshold that
claims presence with nobody in it.

## CSV

One row per evaluation tick: the host verdict, its probability,
logit, threshold and the threshold's source (`shipped` / `startup` / `settled`), both raw
features, window occupancy, calibration state, and the link counters (raw, admitted, stale, excess, invalid, layout errors, gap clears,
seq gaps, lost, effective PPS). The last eight columns record what the row was
judged *under*, because those change mid-run: the slot grid the window and lag were
counted in and how often it retuned (`grid_pps`, `retargets`), whether the tick
was flagged low-confidence (`host_low_conf`), and what the scored statistic was
built from (`jitter_slots` — reported-jitter samples inside the window, which is always 0
on this wire — against `jitter_confident`, the bar that count is judged by; plus
`evidence_held`, meaning the tick rode the last measured window because
this one carried none). `host_release` is the release bar in force on that tick, recorded
rather than left to be recomputed: since it is anchored to the level the room is seen at rest,
no offline tool can reconstruct it from the features. Without those columns, "the room was
still" and "the link delivered nothing" are the same row, and an empty `prob` says nothing
about *why* it is empty. `presence_base` is the level `host_presence_score` is a ratio of —
the presence entry bar 0.055 means "5.5% above this number", so the score is unreadable
without it — and it is empty until a level exists, exactly like the verdict beside it.
`presence_base_src` records where that level came from: `restored` from the room file, `measured`
by this run, or `provisional` — the shipped `PRESENCE_DEFAULT_BASE` standing in for a room nobody
has measured. No offline tool can tell a measured 0.05 from a shipped one, and the verdicts taken
on the two deserve different trust, so the distinction rides with every row.

`presence_energy` and `presence_rest_energy` carry the two **levels** the presence verdict was
computed from, because `host_presence_score` cannot: it is `energy/base − 1` clamped into 0..1,
so a capture cannot tell a tick 5% under the room's level from one 3× over it, and cannot tell
either from "below it". On the bench capture that flattened half the run's real range — 33% of
rows read `0.000` and 19% read `1.000`, which is exactly the interval where "the room went
quiet" and "the room doubled" look identical. `presence_energy` is the statistic the verdict
compared (the window's freshest quarter); `presence_rest_energy` is the whole window, the
statistic the stored resting level is frozen from. Both are empty while the baseline is still
collecting, like `presence_base` beside them.
Self-describing; offline analysis needs no other context.

## Known limits

* The presence band (`PRESENCE_ENTER` 0.055 / `PRESENCE_EXIT` 0.025) is the reference's own
  operating point and has **never been set from this link's data**. It was tolerable while the
  `0.5 × activity` term dominated the score; scored on the level alone it is the entire
  operating point, and it is a *relative* one — 5.5% above whatever the room's stored
  `presence_base` happens to be. Before 有人/无人 is trusted, take an empty-room capture and
  read `host_presence_score` against the band: an empty room whose q95 already sits near 0.055
  means presence cannot be judged on this link, and widening the band would only trade false
  有人 for missed 有人. `presence_base` rides in the CSV for exactly that comparison.

* `PRESENCE_DEFAULT_BASE` = 0.05 is a **placeholder, not a calibrated floor**, and a run's first
  24 scored verdicts are computed against it when nothing was measured and nothing was stored. It
  errs open: a room whose real floor is higher reads 有人 until the run measures that floor, because the
  other direction — a placeholder above the room's real floor — reads an occupied room as empty, and a
  presence detector exists to fail the first way, not the second. Nothing resting on it is trusted by the
  tool itself: those lines print 未标定, carry `presence_base_src = provisional` in the CSV, and are never
  written to the room file. Read 未标定 as "the tool is awake and the room is unknown", never as a
  measurement and never as evidence about whether somebody was in the room.

* The jitter **release bar's room anchor comes from verdict-idle ticks only**, which is what
  keeps a pause inside a walk from being read as the room's rest level — and what makes the
  anchor stale in the one case that matters: a room whose resting level *rises while occupied*
  (a door opened, a second person seated) is still released against the level learned before
  the crossing, so it releases early and one visit can be reported twice. The bias is
  deliberate — splitting is visible to an operator, a latched 运动 is not — and `REST_LEVEL_ALPHA`
  bounds how long it lasts: about 20 at-rest ticks (5 s at `--eval-ms 250`) to close two
  thirds of the distance to a new level. What a real occupied-and-still room actually measures
  is still unmeasured on the V5 board: read `prob` against `host_release` in the CSV after
  somebody stops moving. `prob` sitting at or above `host_release` there means the room rests
  inside what used to be the band, and the run should show `host_release` pinned equal to
  `threshold` — the single bar, not a latch.

* Startup calibration is **deferred, not timed**: the room does not have to be still when the
  tool boots, only at some point later. A calibration buffer whose q95 sits more than 2.5
  logits above its own median holds two populations; one whose q95 sits above
  `CALIBRATION_MAX_IDLE_LOGIT` (a window median jitter of 0.20) is at a walking level however
  self-consistent it looks. Either way the buffer is discarded and the next quiet stretch is
  measured, so the shipped bar stays in force meanwhile and the summary names which test the
  buffer failed: `标定未完成(已丢弃 N 次污染窗, 窗内 NN% 为运动)` for a level test,
  `标定未完成(已丢弃 N 窗: 窗内 NN% 的评估窗口未填满)` for a buffer whose samples mostly came
  from windows below the 85% confidence fill (sparse is not quiet — such a buffer reports the
  frames that happened to arrive, and one like this produced the ceiling bar below), or
  `标定未完成(已丢弃 N 窗: 拟出门限超出允许上限)` when the measured floor implies a bar above
  `CALIBRATION_MAX_THRESHOLD` — a refusal, not a value. Before a decision is even reachable (a
  run shorter than the sample budget) it says `标定未完成(尚未凑满一个判定窗)`, which blames
  nobody. The absolute ceiling is what catches the case a
  self-comparison cannot: somebody walking through the *whole* calibration window, which
  measured `thr=0.7553` before the ceiling existed — a bar needing a window median of 0.28
  against a walking median of 0.64, so the more it calibrated the more motion it missed. A room
  that never goes still keeps the fitting room's bar for the whole run: it still scores,
  against a bar measured elsewhere.

  Two bugs let a starved board through both tests at once. `startup_quantile` clamped its q95
  to `CALIBRATION_MOTION_LOGIT`, the very value the level test compares against, so
  `q95 > ceiling` could not fire for a clamped number; and the accept site clamped its
  threshold to `CALIBRATION_MAX_THRESHOLD` instead of refusing it, which is how that board
  adopted `thr=0.9866` — a hair under the ceiling, so only a saturated probability could ever
  report 运动 and nearly everything else read 低置信. Both clamps are now refusals.
* A *contiguous* run through calibration is trimmed rather than discarded (the upstream rule,
  which widens the window instead): one person crossing a room is evidence the window can
  outlast. That trim skips any removal leaving fewer than 28 samples, so on the first decision
  (exactly 40 collected) it cannot trim at all — measured live it accepted `thr=0.7054` while
  printing `burst_rejects=0`.
* Presence needs a shorter, separate window (24 ticks) and anchors on the quiet
  end of it, which still adopts an *occupied but perfectly still* room as empty —
  no energy-only detector can distinguish a still person from an empty room.
* Amplitudes only: no phase, no per-link baseline, so slow bulk displacement
  without amplitude change can be missed.
* **No second opinion.** The device uploads CSI only, so nothing in a run states whether the
  host agrees with the device's own FSM — that comparison, and the `fwpkt` decoder that fed
  it, are gone. Verification is the labelled-capture workflow instead:
  `tools/field_capture.sh` to take a capture whose phases are labelled by construction, then
  `tools/score_events.py` to score it.
* A payload layout that is not the 64-bin centred HT20 or 53-bin compact LLTF
  shape is reported once per source instead of being guessed at.
