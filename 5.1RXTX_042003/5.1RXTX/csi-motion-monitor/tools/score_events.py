#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Score the host detector at **event** level, and sweep the debounce offline.

    python3 tools/score_events.py captures/walk1.csv captures/walk2.csv captures/walk3.csv \
        --seg quiet=0:20 --seg walk=20:26 --seg sit=26:60

``refit_weights.py`` answers "where should the bar sit". This answers the two questions a
change to the *state machine* moves and a threshold search cannot see:

* **how many separate episodes** the detector reports, and do they pair with reality -- the
  false negatives that matter are whole missed crossings, not individual ticks;
* **how long after the step** the verdict arrives -- the number an operator feels.

Both are properties of the debounce, so the sweep replays the recorded per-tick evidence
through ``detect.rs``'s state machine at several ``--hold-ms/--release-ms`` pairs from a
single capture. That is only trustworthy while the replay *is* the shipped machine, so the
constants defining the release bar are read out of ``src/detect.rs`` instead of duplicated
here, the replay reproduces the entry/band/release branches including the firmware-floor
clamp, and the reconstructed ``raw_motion`` is checked against the CSV's own ``host_raw``
column before any number is printed. A replay that silently diverges is worse than none: it
draws a confident sensitivity curve for a machine that does not exist.

Ground truth is ``--seg`` ranges on the CSV's own ``t_s`` clock (same syntax and same
motion/still name sets as ``refit_weights.py``, and events are matched with *its* matcher so
the two tools cannot disagree). Nothing else can stand in for it: the device uploads CSI only,
so no firmware verdict reaches this host any more, and a capture with no label has nothing to
be scored against -- the tool says so and stops rather than inventing a reference.

Two guards exist because both failure modes were real in this project's own captures. A file
whose ``t_s`` jumps back is several runs concatenated into one name, and one timeline through
it mixes two boots, so the tool stops and says which row restarts. And a capture labelled in
parts is not labelled as a whole: episodes outside every ``--seg`` range are printed as
unjudged instead of charged to precision, and each label range is printed with the median
probability against the median threshold in force there -- because a walk labelled over a
stretch where the threshold sat at 0.99 scores zero for reasons no F1 can express.

The last block is a capture health check, because a sweep is meaningless on a capture that
barely scored: shares of refused, held and low-confidence ticks, and which rule owned the
threshold during the run.
"""

import argparse
import csv
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# Same directory on purpose: one replay of detect.rs's state machine, one matcher, one label
# vocabulary, so this tool and refit_weights.py cannot report two different numbers for one
# capture. `episodes` is the replay itself -- reimplementing it here is how the two drift.
from refit_weights import (  # noqa: E402
    MOTION_NEG,
    MOTION_POS,
    detect_constants,
    episodes,
    label_episodes,
    matched,
    parse_range,
)


def fnum(value):
    value = (value or "").strip()
    if not value:
        return None
    try:
        return float(value)
    except ValueError:
        return None


def flag(value):
    value = (value or "").strip()
    return None if value == "" else value == "1"


def load_rows(path):
    """Every tick, scored or not, with the columns the replay and the sweep need.

    A blank ``prob`` is a tick the tool refused to score, and those ticks must be kept as
    *gaps* rather than dropped: ``detect.rs`` returns before touching the debounce when it
    declines, so a skipped tick and an idle tick mean different things to the state machine.
    """
    rows = []
    with open(path, "r") as handle:
        reader = csv.DictReader(handle)
        columns = set(reader.fieldnames or [])
        for raw in reader:
            t = fnum(raw.get("t_s"))
            if t is None:
                continue
            rows.append(
                {
                    "t": t,
                    "prob": fnum(raw.get("prob")),
                    "threshold": fnum(raw.get("threshold")),
                    "raw": flag(raw.get("host_raw")),
                    "state": (raw.get("host_state") or "").strip(),
                    "fusion": (raw.get("fusion") or "").strip(),
                    "low_conf": flag(raw.get("host_low_conf")),
                    "held": flag(raw.get("evidence_held")),
                    "occupancy": fnum(raw.get("occupancy")),
                    "calibrated": flag(raw.get("calibrated")),
                    "thr_src": (raw.get("threshold_source") or "").strip(),
                    # The bar the run released against. Since that bar is anchored to the level
                    # the room is seen at rest, only the recording knows it: replay prefers this
                    # column and falls back to the fitted floor without it.
                    "release": fnum(raw.get("host_release")),
                }
            )
    missing = [name for name in ("prob", "threshold") if name not in columns]
    if missing:
        raise SystemExit(
            "%s 缺 %s 列 -- 不是本工具写的 CSV, 无法重放" % (path, ", ".join(missing))
        )
    # `t_s` is the elapsed seconds of one run. A file where it jumps back is several runs
    # concatenated (appending a second capture to the same name does exactly this), and one
    # timeline through it is not a run: the debounce would be replayed across a restart and
    # every label range would apply to two different clocks.
    restarts = [
        (index, previous["t"], row["t"])
        for index, (previous, row) in enumerate(zip(rows, rows[1:]), start=2)
        if row["t"] < previous["t"] - 1.0
    ]
    if restarts:
        detail = "; ".join(
            # Stated both ways because a header row is where off-by-one splits come from.
            "第 %d 个数据行(文件第 %d 行) %.2fs -> %.2fs" % (where, where + 1, was, now)
            for where, was, now in restarts[:5]
        )
        return rows, columns, detail
    return rows, columns, None


def measured_period_ms(rows, override):
    """The report cadence the CSV was written at, from its own tick spacing.

    The sweep converts ms of confirmation into tick counts, so using the *default* 250 ms on a
    capture taken at ``--eval-ms 100`` would sweep the wrong debounce entirely.
    """
    if override:
        return float(override)
    times = sorted(row["t"] for row in rows)
    if len(times) < 3:
        return 250.0
    gaps = [b - a for a, b in zip(times, times[1:]) if 0.005 < b - a < 5.0]
    if not gaps:
        return 250.0
    return max(10.0, round(statistics.median(gaps) * 1000.0 / 10.0) * 10.0)


def hits_for(ms, period_ms):
    """``main.rs``'s ``hits_for``: ms of confirmation stated in evaluations."""
    return max(1, int(math.ceil(ms / max(1.0, period_ms))))


def replay(rows, on_hits, off_hits, consts):
    """``refit_weights.episodes`` over the recorded ticks, at a chosen hit count.

    The entry bar comes from each tick's own ``threshold`` column (it moves during a run:
    shipped -> startup -> calibrated), which is what makes a hold/release sweep of *this
    capture* meaningful. The three-branch debounce itself lives in ``episodes`` -- shared with
    ``refit_weights.py`` so the two tools cannot score two different machines.
    """
    return episodes(rows, None, on_hits, off_hits, consts)


def lags(values):
    """Median/p90/range of a list of lags, in milliseconds."""
    if not values:
        return "n=0"
    ordered = sorted(values)
    median = ordered[len(ordered) // 2]
    p90 = ordered[min(len(ordered) - 1, int(round(0.9 * (len(ordered) - 1))))]
    return "n=%d 中位 %+.0fms p90 %+.0fms 范围 %+.0f..%+.0fms" % (
        len(ordered),
        1000.0 * median,
        1000.0 * p90,
        1000.0 * ordered[0],
        1000.0 * ordered[-1],
    )


def pair_lags(host, truth, tolerance):
    """Per matched pair ``(enter lag, leave lag)``; positive means the host answered later.

    Same greedy nearest match as ``refit_weights.matched``, re-derived here because that one
    returns counts only and the lag is what an operator actually feels. Lags are quantised by
    the tick period, so a value near zero means "within one tick", not "instantaneous".
    """
    used = set()
    enters = []
    leaves = []
    for span in host:
        best, best_gap = None, float("inf")
        for index, ref in enumerate(truth):
            if index in used:
                continue
            overlap = min(span[1], ref[1] + tolerance) - max(span[0], ref[0] - tolerance)
            gap = 0.0 if overlap > 0 else min(abs(span[0] - ref[1]), abs(ref[0] - span[1]))
            if gap < best_gap:
                best, best_gap = index, gap
        if best is not None and best_gap <= tolerance:
            used.add(best)
            enters.append(span[0] - truth[best][0])
            leaves.append(span[1] - truth[best][1])
    return enters, leaves


def state_episodes(rows):
    """What the tool itself reported, so the sweep has an `as-recorded` baseline row.

    A tick with a blank ``host_state`` carried no verdict at all -- the tool declined to score
    it -- so it neither opens nor closes an episode. Counting it as 静止 would turn every
    evidence gap in the recording into a false release, which is the defect this whole change
    is about, not a fact about the reported state.
    """
    spans = []
    start = None
    for row in rows:
        if row["state"] == "":
            continue
        moving = row["state"] not in ("静止", "空闲")
        if moving and start is None:
            start = row["t"]
        elif not moving and start is not None:
            spans.append((start, row["t"]))
            start = None
    if start is not None and rows:
        spans.append((start, rows[-1]["t"]))
    return spans


def areas(rows, ranges):
    """Tick-area of a miss and of a false alarm, when the capture is labelled.

    Event F1 says a crossing was missed; this says for how long the room was reported wrong,
    which is what a light or an alarm is judged on.
    """
    pos = [(start, end) for name, start, end in ranges if name in MOTION_POS]
    neg = [(start, end) for name, start, end in ranges if name in MOTION_NEG]
    if not pos and not neg:
        return None, None

    def inside(t, spans):
        return any(edge_a <= t <= edge_b for edge_a, edge_b in spans)

    miss = total_pos = false = total_neg = 0
    for row in rows:
        # A tick without a verdict counts as "the light stayed off": for an area metric that is
        # what the room experienced, which is the whole point of the hold-last-evidence fix.
        moving = row["state"] not in ("", "静止", "空闲")
        if inside(row["t"], pos):
            total_pos += 1
            miss += 0 if moving else 1
        if inside(row["t"], neg):
            total_neg += 1
            false += 1 if moving else 0
    missed = 100.0 * miss / total_pos if total_pos else None
    fa = 100.0 * false / total_neg if total_neg else None
    return missed, fa


def spans_of(ranges):
    """Label ranges as plain (start, end) pairs."""
    return [(start, end) for _, start, end in ranges]


def overlaps(span, spans):
    return any(min(span[1], end) - max(span[0], start) > 0.0 for start, end in spans)


def span_context(rows, ranges):
    """One line per label range: what the detector was actually looking at in it.

    An event-level F1 printed without this invites the wrong conclusion. A capture whose
    threshold was pinned near 0.99 by a startup calibration scores 0.1 on a labelled walk
    because *nothing* could ever fire in it, not because the debounce or the features are
    wrong -- and the median probability against the median threshold says that in one line.
    """
    for name, start, end in ranges:
        seg = [row for row in rows if start <= row["t"] <= end]
        scored = [row for row in seg if row["prob"] is not None]
        if not scored:
            print("    %-8s %6.0f-%-6.0fs 无已判 tick" % (name, start, end))
            continue

        def median(values):
            values = sorted(values)
            return values[len(values) // 2]

        sources = {}
        for row in scored:
            sources[row["thr_src"] or "?"] = sources.get(row["thr_src"] or "?", 0) + 1
        host = sum(1 for row in seg if row["state"] == "运动")
        print(
            "    %-8s %6.0f-%-6.0fs tick=%3d  prob中位=%.3f  阈值中位=%.3f(%s)  主机动=%.0f%%"
            % (
                name,
                start,
                end,
                len(seg),
                median([row["prob"] for row in scored]),
                median([row["threshold"] for row in scored]),
                ",".join("%s:%d" % item for item in sorted(sources.items())),
                100.0 * host / len(seg),
            )
        )


def check_replay(rows):
    """Recomputed ``raw_motion`` against the CSV's own, before any swept number is trusted."""
    both = [row for row in rows if row["prob"] is not None and row["raw"] is not None]
    if not both:
        return "无法自检(CSV 未记 host_raw 列, 早于该列的版本所采)"
    bad = [row for row in both if (row["prob"] > row["threshold"]) != row["raw"]]
    share = 100.0 * len(bad) / len(both)
    if share > 0.1:
        return "不一致 %.1f%% (%d/%d) —— 这份 CSV 与当前判决逻辑不同版, 扫描结果仅供参考" % (
            share,
            len(bad),
            len(both),
        )
    return "一致(%d 个 tick 的 host_raw 全部被复现)" % len(both)


def report_health(path, rows, period):
    """What this capture can and cannot support, printed before any score."""
    scored = [row for row in rows if row["prob"] is not None]
    print("\n--- %s" % path)
    print(
        "  tick=%d 可判=%d(%.0f%%) 证据保持=%d 低置信=%d  报告周期≈%.0fms"
        % (
            len(rows),
            len(scored),
            100.0 * len(scored) / max(1, len(rows)),
            sum(1 for row in rows if row["held"]),
            sum(1 for row in rows if row["low_conf"]),
            period,
        )
    )
    fusions = {}
    sources = {}
    for row in scored:
        fusions[row["fusion"] or "?"] = fusions.get(row["fusion"] or "?", 0) + 1
        sources[row["thr_src"] or "?"] = sources.get(row["thr_src"] or "?", 0) + 1
    print("  fusion=%s  阈值来源=%s  本次运行标定过=%s" % (
        fusions,
        sources,
        any(row["calibrated"] for row in scored),
    ))
    if len(scored) < 20:
        print("  !!! 可判 tick 过少, 这条采集不足以定操作点")
    return scored


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv_paths", nargs="+")
    parser.add_argument("--seg", action="append", default=[], metavar="NAME=A:B")
    parser.add_argument("--hold-ms", default="500", help="逗号分隔, 如 250,500,750,1000")
    parser.add_argument("--release-ms", default="750", help="逗号分隔")
    parser.add_argument("--eval-ms", type=float, default=None, help="默认从 CSV 的 tick 间隔量出")
    parser.add_argument("--tolerance", type=float, default=1.5, help="事件配对余量, 秒")
    parser.add_argument("--min-event", type=float, default=1.0, help="短于此的事件不计, 秒")
    parser.add_argument(
        "--require-events",
        type=int,
        default=3,
        help="参照事件少于此就退出码 2: 不足以定操作点",
    )
    parser.add_argument("--show-events", action="store_true", help="列出每段事件区间与离开延迟")
    parser.add_argument(
        "--allow-restart",
        action="store_true",
        help="允许 t_s 回绕的文件(多次运行拼在一起), 明知后果再用",
    )
    args = parser.parse_args()

    consts = detect_constants()
    if consts is None:
        sys.exit(
            "读不到 src/detect.rs 里的 JITTER_IDLE_Q95_LOGIT / JITTER_RELEASE_MARGIN_LOGITS / "
            "FW_HOST_HOLD_TICKS / window_ms: 重放必须与当前 detect.rs 一致, 不猜常数"
        )
    absolute_release = 1.0 / (1.0 + math.exp(-(consts["idle_anchor"] - consts["release_margin"])))
    print(
        "状态机: 释放门下限 = sigmoid(%.6f - %g) = %.5f(与门限取小; CSV 有 host_release 列时"
        "改用每 tick 记录值), 释放下限 %d tick"
        % (
            consts["idle_anchor"],
            consts["release_margin"],
            absolute_release,
            int(consts["fw_floor"]),
        )
    )

    holds = [float(item) for item in args.hold_ms.split(",") if item.strip()]
    releases = [float(item) for item in args.release_ms.split(",") if item.strip()]
    ranges = [parse_range(item) for item in args.seg]
    if not ranges:
        sys.exit(
            "没有任何 --seg 标注: 设备只上传 CSI, 主机侧没有第二个参照可配对 —— "
            "至少标一段 --seg walk=A:B"
        )

    pooled = {}
    truth_events = 0
    for path in args.csv_paths:
        rows, columns, restart = load_rows(path)
        if restart and not args.allow_restart:
            print("\n--- %s: t_s 回绕(%s)" % (path, restart))
            print("    一个文件里拼了多次运行: 一条时间轴穿过两次开机没有意义, 标注也会同时套在")
            print("    两个时钟上。拆成每个运行一个文件再传, 确认无妨才加 --allow-restart。")
            continue
        if not rows:
            print("\n--- %s: 没有可解析的行, 跳过" % path)
            continue
        period = measured_period_ms(rows, args.eval_ms)
        scored = report_health(path, rows, period)
        print("  重放自检: prob>threshold 与 host_raw %s" % check_replay(rows))
        # Which release bar the replay is using. Worth printing because the two differ
        # exactly in the rooms where the difference decides the verdict: a room resting
        # inside the band releases at its own level, and only the recording knows that.
        bars = sorted(
            row["release"] for row in rows if row.get("release") is not None
        )
        if bars:
            print(
                "  释放线: 重放用 CSV 记录值, 本次 %.5f..%.5f(拟合地板 %.5f; 顶到门限即无迟滞)"
                % (bars[0], bars[-1], absolute_release)
            )
        else:
            print(
                "  释放线: CSV 没有 host_release 列(该列之前的版本所采), 重放按拟合地板 %.5f"
                % absolute_release
            )

        truth = label_episodes(ranges, args.min_event)
        source = "标注 --seg"
        truth_events += len(truth)
        print("  参照事件=%d  来源=%s  配对余量=%.1fs" % (len(truth), source, args.tolerance))
        print("  标注区间里检测器看到的东西:")
        span_context(rows, ranges)
        if not truth:
            print("  !!! 标注里没有达到 --min-event 的运动段, 这条采集无法配对")
            continue

        configs = [("本 CSV 实跑记录", state_episodes(rows), None)]
        for hold in holds:
            for rel in releases:
                configs.append(
                    (
                        "hold %d / rel %d" % (hold, rel),
                        replay(rows, hits_for(hold, period), hits_for(rel, period), consts),
                        "%.0f/%.0f" % (hold, rel),
                    )
                )
        print(
            "  %-20s %-6s %-10s %-6s %-6s %-6s %s"
            % ("配置", "事件数", "TP/FP/FN", "P", "R", "F1", "进入延迟(host-参照)")
        )
        for label, host, key in configs:
            hits, misses = matched(host, truth, args.tolerance)
            # A capture labelled in parts is not labelled as a whole: an episode in the
            # unlabelled stretch is unjudged, not wrong, and counting it as a false alarm
            # would make precision a function of how much of the run nobody annotated.
            labelled = spans_of(ranges)
            fp_in = [span for span in misses if overlaps(span, labelled)]
            fp_out = len(misses) - len(fp_in)
            precision = hits / float(hits + len(fp_in)) if hits + len(fp_in) else 0.0
            recall = hits / float(len(truth)) if truth else 0.0
            f1 = 0.0 if precision + recall == 0 else 2 * precision * recall / (precision + recall)
            enters, leaves = pair_lags(host, truth, args.tolerance)
            note = "" if not fp_out else "  (另 %d 段落在未标注区间, 不计入 P)" % fp_out
            print(
                "  %-20s %-6d %-10s %-6.2f %-6.2f %-6.2f %s%s"
                % (
                    label,
                    len(host),
                    "%d/%d/%d" % (hits, len(fp_in), len(truth) - hits),
                    precision,
                    recall,
                    f1,
                    lags(enters),
                    note,
                )
            )
            if args.show_events:
                for span in host:
                    print("      host  %.1f-%.1fs" % span)
                for span in truth:
                    print("      参照  %.1f-%.1fs" % span)
                print("      离开延迟 %s" % lags(leaves))
            if key is not None:
                bucket = pooled.setdefault(key, {"tp": 0, "fp": 0, "fn": 0, "enters": []})
                bucket["tp"] += hits
                bucket["fp"] += len(fp_in)
                bucket["fn"] += len(truth) - hits
                bucket["enters"].extend(enters)
        missed, fa = areas(rows, ranges)
        if missed is not None or fa is not None:
            print(
                "  按时长的错误率(以本 CSV 实跑的判决): 走动中被判非运动 %s, 静止中被判运动 %s"
                % (
                    "未标注" if missed is None else "%.1f%%" % missed,
                    "未标注" if fa is None else "%.1f%%" % fa,
                )
            )
        if len(scored) < 20:
            print("  (这条采集太稀疏, 上面的数字只作链路诊断)")
    if not pooled:
        sys.exit("没有任何一条采集能与参照配对 —— 先按上面的健康检查修链路或补标注")
    print("\n=== 汇总(所有 CSV 的事件合并计分)")
    print("  %-16s %-12s %-6s %-6s %-6s %s" % ("hold/release", "TP/FP/FN", "P", "R", "F1", "进入延迟"))
    best = None
    for key in sorted(pooled, key=lambda item: float(item.split("/")[0])):
        got = pooled[key]
        tp, fp, fn = got["tp"], got["fp"], got["fn"]
        precision = tp / float(tp + fp) if tp + fp else 0.0
        recall = tp / float(tp + fn) if tp + fn else 0.0
        f1 = 0.0 if precision + recall == 0 else 2 * precision * recall / (precision + recall)
        print(
            "  %-16s %-12s %-6.2f %-6.2f %-6.2f %s"
            % (key, "%d/%d/%d" % (tp, fp, fn), precision, recall, f1, lags(got["enters"]))
        )
        if best is None or f1 > best[1]:
            best = (key, f1)
    print("  参照事件合计=%d" % truth_events)
    if best is not None:
        print(
            "  本数据上 F1 最高 = hold/release %s (F1 %.2f); 参照事件个位数时这只是抽样噪声, 别当结论"
            % best
        )
    if truth_events < args.require_events:
        print(
            "  !!! 参照事件只有 %d 个(<%d): 不足以选操作点或报 F1, 需要更多独立走动段"
            % (truth_events, args.require_events)
        )
        sys.exit(2)


if __name__ == "__main__":
    main()