#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Refit the host detector's fusion weights and operating point from a labelled run.

    python3 tools/refit_weights.py data/probe8.csv \
        --seg quiet=4:64 --seg walk=64:124 --seg sit=124:154 \
        --presence-seg empty=4:64 --presence-seg occupied=124:154

The input is this tool's own ``--csv`` output. That file carries the raw features, the
fused ``logit``, the ``threshold`` that was actually in force, the ``fusion`` that
produced it and ``host_presence_score``, and ``detect.rs`` fuses each feature linearly
-- verified against the recorded logits of real runs to 1e-5. So a refit is an ordinary
logistic regression: no firmware change, no re-run, and the current constants can be
scored on the same data for comparison.

The detector scores one feature pair on this wire: ``ratios``, the upstream ESPectre
pair (``autocorr`` + ``iqr_over_mean``). The other fusion ``detect.rs`` still carries
scores a reported ``waveform_jitter``, which a CSI-only stream never delivers, so no
capture can refit its constants and that option is gone.

Labels are ranges on the CSV's own ``t_s`` clock, so the capture needs no typing
while it runs: 60 s with nobody in the room, 60 s of walking, 60 s of somebody
sitting still, and the three ranges stated on the command line.

    --seg NAME=START:END          motion fit. ``walk``/``motion`` count as motion,
                                  ``quiet``/``idle`` as still. Other names are used
                                  only as guard bands (excluded from the fit).
    --presence-seg NAME=START:END presence fit. ``occupied`` vs ``empty``/``quiet``.

Everything printed at the end is a proposal: the event-level scores before and after
are computed on the labelled ranges, so the new constants are only worth pasting into
``src/detect.rs`` if the "after" column wins.
"""

import argparse
import csv
import math
import os
import re
import sys

try:
    import numpy as np
except ImportError:  # pragma: no cover
    sys.exit("numpy is required: python3 -m pip install numpy")

MOTION_POS = ("walk", "walking", "motion", "move")
# A person sitting or standing still is the *harder* motion negative: the room is
# occupied, the link is busy, and only the movement is missing. Airing the room out is
# the easier one, so both belong here and neither may be left unlabelled by accident.
MOTION_NEG = ("quiet", "idle", "empty", "sit", "sitting", "sitstill", "still", "stand")
PRESENCE_POS = ("occupied", "occupied_room", "person")
PRESENCE_NEG = ("empty", "quiet", "idle")

# The fusion a CSI-only capture can be refit for, and how its constants are named.
# `ratios` is the upstream ESPectre pair -- the pair every tick on this wire is scored
# under, because the reported-jitter fusion has nothing to read.
FEATURES = {
    "ratios": dict(
        pairs=(("autocorr", "autocorr"), ("iqr_over_mean", "iqr")),
        intercept="INTERCEPT",
        anchor="TRAIN_IDLE_Q95_LOGIT",
        default=0.662185,
        constants=dict(
            autocorr_center=0.3919344866784947,
            autocorr_scale=0.3798648330757351,
            autocorr_weight=5.083034533668216,
            iqr_center=0.24612139211074338,
            iqr_scale=0.20056599613462603,
            iqr_weight=4.997501915217463,
            intercept=1.0776769868761,
        ),
    ),
}


def parse_range(text):
    """``NAME=START:END`` -> (name, start, end) in seconds."""
    try:
        name, span = text.split("=", 1)
        start, end = span.split(":", 1)
        start, end = float(start), float(end)
    except ValueError:
        raise SystemExit("bad range %r, expected NAME=START:END" % text)
    if end <= start:
        raise SystemExit("range %r ends before it starts" % text)
    return name.strip().lower(), start, end


def load(path, feature):
    """Rows carrying every column the chosen fusion scores, as dicts of floats.

    A row is dropped when one of those columns is blank: `detect.rs` writes blanks for
    the ticks it refused to score, and fitting on a half-present feature is how a
    threshold ends up describing nothing at all. A missing *column* is a hard error
    rather than a silent fallback -- a CSV taken before the feature existed cannot be
    refit for it, and pretending otherwise would fit on zeros.
    """
    pairs = FEATURES[feature]["pairs"]
    rows = []
    with open(path, "r") as handle:
        for raw in csv.DictReader(handle):
            def num(key):
                value = (raw.get(key) or "").strip()
                if not value:
                    return None
                try:
                    return float(value)
                except ValueError:
                    return None

            missing = [column for column, _ in pairs if column not in raw]
            if missing:
                raise SystemExit(
                    "%s has no %s column, so it cannot be refit for the %s fusion"
                    % (path, ", ".join(missing), feature)
                )
            features = dict((column, num(column)) for column, _ in pairs)
            if any(value is None for value in features.values()):
                continue
            row = dict(
                t=num("t_s") or 0.0,
                autocorr=num("autocorr"),
                iqr=num("iqr_over_mean"),
                logit=num("logit"),
                prob=num("prob"),
                threshold=num("threshold"),
                occupancy=num("occupancy"),
                presence_score=num("host_presence_score"),
                # The release bar the run was actually living under, when the build recorded
                # one; `release_bar` falls back to the fitted constant without it.
                release=num("host_release"),
                fusion=(raw.get("fusion") or "").strip(),
                calibrated=(raw.get("calibrated") or "").strip() in ("1", "true"),
            )
            row.update(features)
            rows.append(row)
    if not rows:
        raise SystemExit("%s has no rows scoring the %s feature" % (path, feature))
    rows.sort(key=lambda row: row["t"])
    return rows


def inside(t, ranges):
    for _, start, end in ranges:
        if start <= t <= end:
            return True
    return False


def select(rows, ranges, names):
    """Rows whose clock falls inside a range named in `names`."""
    wanted = [item for item in ranges if item[0] in names]
    return [row for row in rows if inside(row["t"], wanted)]


def fit_logistic(pos, neg, pairs, ridge=1e-4):
    """Newton-IRLS on the standardised feature columns -> detect.rs-shaped constants.

    Standardising at the training mean/std is what lets the coefficients be handed
    back in the shape ``detect.rs`` already uses: the constants keep the form
    ``intercept + Σ weight · z_feature`` with each ``z`` measured against *this*
    capture, which is the whole point of the refit. One pair or two makes no
    difference to the solver, so the ratio fusion and the jitter fusion share it.
    """
    columns = [column for column, _ in pairs]
    matrix = np.asarray(
        [[row[column] for column in columns] for row in list(pos) + list(neg)], dtype=float
    )
    target = np.asarray([1.0] * len(pos) + [0.0] * len(neg), dtype=float)
    mean = matrix.mean(axis=0)
    std = matrix.std(axis=0)
    std[std < 1e-9] = 1.0
    design = np.column_stack([np.ones(len(matrix)), (matrix - mean) / std])
    weight = np.zeros(design.shape[1])
    for _ in range(80):
        eta = design.dot(weight)
        p = 1.0 / (1.0 + np.exp(-np.clip(eta, -30, 30)))
        hess = design.T.dot(design * p[:, None] * (1.0 - p)[:, None]) + ridge * np.eye(
            design.shape[1]
        )
        grad = design.T.dot(p - target) + ridge * weight
        try:
            step = np.linalg.solve(hess, -grad)
        except np.linalg.LinAlgError:
            break
        weight = weight + step
        if np.max(np.abs(step)) < 1e-9:
            break
    consts = {"intercept": float(weight[0])}
    for index, (_, prefix) in enumerate(pairs):
        consts[prefix + "_center"] = float(mean[index])
        consts[prefix + "_scale"] = float(std[index])
        consts[prefix + "_weight"] = float(weight[1 + index])
    return consts


def prob_of(row, consts, pairs):
    """The logit `detect.rs` would have produced for this row, and its probability."""
    logit = consts["intercept"]
    for column, prefix in pairs:
        z = (row[column] - consts[prefix + "_center"]) / consts[prefix + "_scale"]
        logit += consts[prefix + "_weight"] * z
    return 1.0 / (1.0 + math.exp(-logit)), logit


def detect_constants(path=None):
    """The constants that define the release bar, read out of ``src/detect.rs``.

    Shared with ``score_events.py``. Duplicating them in a script is how an offline sweep
    ends up scoring a machine that changed last week: the release bar's fitted floor is
    ``sigmoid(JITTER_IDLE_Q95_LOGIT - JITTER_RELEASE_MARGIN_LOGITS)`` — the room-anchored part
    of it comes from the capture's own ``host_release`` column — and both numbers have
    moved during this detector's life. Returning ``None`` rather than a fallback keeps a
    renamed constant from silently becoming a single-bar replay.
    """
    if path is None:
        path = os.path.normpath(
            os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, "src", "detect.rs")
        )
    try:
        with open(path, "r") as handle:
            src = handle.read()
    except IOError:
        return None
    wanted = {
        "idle_anchor": r"JITTER_IDLE_Q95_LOGIT:\s*f32\s*=\s*(-?[0-9.]+)",
        "release_margin": r"JITTER_RELEASE_MARGIN_LOGITS:\s*f32\s*=\s*(-?[0-9.]+)",
        "fw_floor": r"FW_HOST_HOLD_TICKS:\s*u32\s*=\s*(\d+)",
        "window_ms": r"window_ms:\s*(\d+),",
    }
    found = {}
    for name, pattern in wanted.items():
        hit = re.search(pattern, src)
        if not hit:
            return None
        found[name] = float(hit.group(1))
    return found


def release_bar(threshold, fusion, consts, recorded=None):
    """The bar a MOTION has to fall under to release, per ``detect.rs``.

    The recorded ``host_release`` wins when the capture has it: the bar is anchored to the
    level the room is *seen* at rest, which only the running detector knows, so a replay that
    assumed the fitted constant would score a different machine in any room that rests inside
    the band. It is still clamped to the entry bar, as it is live.

    Without that column, the fallback is the fitted constant -- the empty-room anchor minus one
    margin, never above the entry bar -- which is what every capture taken before the column
    existed was actually running against only if the room really got that quiet. Under the
    ratio fusion, or without constants, this is the entry bar: the upstream single bar.
    """
    if recorded is not None:
        return min(recorded, threshold)
    if not consts or (fusion or "") != "jitter":
        return threshold
    absolute = 1.0 / (1.0 + math.exp(-(consts["idle_anchor"] - consts["release_margin"])))
    return min(absolute, threshold)


def episodes(timeline, thr, on_hits, off_hits, consts=None):
    """Replay ``detect.rs``'s debounce: `on_hits` ticks above assert, `off_hits` release.

    Three branches, not two, because that is the shipped machine: above the entry bar counts
    towards entry, *inside the band* between the release bar and the entry bar only resets the
    entry streak, and below the release bar counts towards release. A two-branch replay splits
    one crossing into several episodes on a jitter link, which is the very behaviour the
    release margin exists to prevent -- so a refit scored that way proposes a threshold for a
    detector that no longer exists.

    ``thr=None`` takes the entry bar from each row's own ``threshold``, which is what a
    recorded run needs (its bar moved: shipped -> startup -> calibrated).
    """
    floor = int(consts["fw_floor"]) if consts else 0
    out = []
    enter = release = 0
    active = False
    start = 0.0
    for row in timeline:
        prob = row.get("prob")
        entry = thr if thr is not None else row.get("threshold")
        if prob is None or entry is None:
            continue  # a tick detect.rs refused to score never reached the debounce
        if prob > entry:
            enter += 1
            release = 0
            if enter >= on_hits and not active:
                active = True
                start = row["t"]
        elif prob > release_bar(
                entry, row.get("fusion"), consts, row.get("release")
            ):
            enter = 0
        else:
            release += 1
            enter = 0
            if release >= max(off_hits, floor) and active:
                active = False
                out.append((start, row["t"]))
    if active and timeline:
        out.append((start, timeline[-1]["t"]))
    return out


def label_episodes(ranges, min_duration):
    """Ground-truth motion spans: labelled ranges long enough to be a real event."""
    return [
        (start, end)
        for name, start, end in ranges
        if name in MOTION_POS and end - start >= min_duration
    ]


def matched(host, truth, tolerance):
    """Greedy nearest-match of host episodes to labelled ones, within `tolerance`."""
    used = set()
    hits = 0
    misses = []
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
            hits += 1
        else:
            misses.append(span)
    return hits, misses


def score(host, truth, tolerance):
    hits, misses = matched(host, truth, tolerance)
    precision = hits / float(len(host)) if host else 0.0
    recall = hits / float(len(truth)) if truth else 0.0
    f1 = 0.0 if precision + recall == 0 else 2 * precision * recall / (precision + recall)
    return precision, recall, f1, misses


def auc(scores, flags):
    pos = [value for value, flag in zip(scores, flags) if flag]
    neg = [value for value, flag in zip(scores, flags) if not flag]
    if not pos or not neg:
        return float("nan")
    wins = 0.0
    for high in pos:
        for low in neg:
            wins += 1.0 if high > low else 0.5 if high == low else 0.0
    return wins / (len(pos) * len(neg))
def detect_feature(path):
    """The fusion this CSV's own rows were scored under.

    The `fusion` column is what the tool recorded per tick, so the choice comes from
    the data instead of from a guess. A CSI-only capture can only ever hold `ratios`;
    a file predating the column is a ratio capture by definition.
    """
    seen = {}
    with open(path, "r") as handle:
        for raw in csv.DictReader(handle):
            value = (raw.get("fusion") or "").strip()
            if value in FEATURES:
                seen[value] = seen.get(value, 0) + 1
    return max(seen, key=seen.get) if seen else "ratios"


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv_path")
    parser.add_argument(
        "--feature",
        choices=["auto"] + sorted(FEATURES),
        default="auto",
        help="fusion to refit; only `ratios` is scored on a CSI-only capture",
    )
    parser.add_argument("--seg", action="append", default=[], metavar="NAME=A:B")
    parser.add_argument("--presence-seg", action="append", default=[], metavar="NAME=A:B")
    parser.add_argument("--on-hits", type=int, default=4)
    parser.add_argument("--off-hits", type=int, default=3)
    parser.add_argument("--tolerance", type=float, default=1.5, help="event match slack, s")
    parser.add_argument("--min-event", type=float, default=1.0, help="ignore shorter events, s")
    parser.add_argument(
        "--min-occupancy",
        type=float,
        default=0.85,
        help="drop ticks under this window occupancy (detect.rs's own confidence floor)",
    )
    parser.add_argument("--include-uncalibrated", action="store_true")
    args = parser.parse_args()

    ranges = [parse_range(item) for item in args.seg]
    presence_ranges = [parse_range(item) for item in args.presence_seg]
    feature = detect_feature(args.csv_path) if args.feature == "auto" else args.feature
    pairs = FEATURES[feature]["pairs"]
    shipped = FEATURES[feature]["constants"]
    rows = load(args.csv_path, feature)
    # Only ticks scored under the chosen fusion carry a comparable logit: a capture
    # whose detector ran on the ratios for the first seconds and on jitter afterwards
    # would otherwise have its sanity check trip on its own history.
    foreign = [row for row in rows if row["fusion"] and row["fusion"] != feature]
    rows = [row for row in rows if not row["fusion"] or row["fusion"] == feature]
    total = len(rows)
    print("fusion=%s  features=%s" % (feature, ", ".join(column for column, _ in pairs)))
    if foreign:
        print("  dropped %d tick(s) scored under another fusion" % len(foreign))
    if not args.include_uncalibrated:
        rows = [row for row in rows if row["calibrated"]]
    uncalibrated = total - len(rows)
    rows = [row for row in rows if (row["occupancy"] or 0.0) >= args.min_occupancy]
    truth = label_episodes(ranges, args.min_event)
    print("ticks=%d (of %d; uncalibrated -%d, low occupancy -%d)  labelled events=%d" % (
        len(rows), total, uncalibrated, total - uncalibrated - len(rows), len(truth)))
    if not ranges:
        sys.exit("need at least one --seg walk=A:B and one --seg quiet=A:B")
    pos = select(rows, ranges, MOTION_POS)
    neg = select(rows, ranges, MOTION_NEG)
    if not pos or not neg:
        sys.exit("--seg ranges must cover both a motion name and a quiet name")
    print("  motion ticks=%d  quiet ticks=%d" % (len(pos), len(neg)))

    # Both models are recomputed from the same feature columns, so the comparison is
    # between constants and not between two runs' link states.
    for row in rows:
        row["prob_current"], row["logit_current"] = prob_of(row, shipped, pairs)
    checked = [row for row in rows if row["logit"] is not None]
    if checked:
        residual = max(abs(row["logit"] - row["logit_current"]) for row in checked)
        print("sanity: current constants reproduce the recorded logit to %.1e" % residual)
        if residual > 1e-3:
            print("  ...too large -- the CSV or the constants changed shape, stop and check")
            sys.exit(2)

    fitted = fit_logistic(pos, neg, pairs)
    for row in rows:
        row["prob_new"], _ = prob_of(row, fitted, pairs)
    flags = [inside(row["t"], [r for r in ranges if r[0] in MOTION_POS]) for row in rows]
    print("tick AUC vs labels  current=%.3f  refit=%.3f" % (
        auc([row["prob_current"] for row in rows], flags),
        auc([row["prob_new"] for row in rows], flags)))
    print("single feature AUC  " + "  ".join(
        "%s=%.3f" % (column, auc([row[column] for row in rows], flags))
        for column, _ in pairs))
    spread = sorted(row["prob_new"] for row in rows)
    print("refit prob range      min=%.3f  median=%.3f  max=%.3f" % (
        spread[0], spread[len(spread) // 2], spread[-1]))
    if len(truth) < 3 or len(pos) < 20:
        print(
            "\nWARNING: %d labelled event(s), %d motion ticks. The event-level columns "
            "below are not enough to choose a threshold -- record a longer, labelled "
            "capture (60 s quiet + 60 s walking + 60 s sitting still) before pasting "
            "any of these constants." % (len(truth), len(pos))
        )

    # The event columns below are only comparable with the shipped detector if the replay
    # knows the release bar; without the constants it degrades to the upstream single bar,
    # which says so rather than printing a confident table for the wrong machine.
    consts = detect_constants()
    if consts is None:
        print("WARNING: 读不到 detect.rs 的释放门常数, 事件计分退化为单门限重放")
    print("\noperating point sweep, event level (tolerance %.1f s, %d labelled event(s))" % (
        args.tolerance, len(truth)))
    print("  thr        current P/R/F1 (n)      refit P/R/F1 (n)")
    best = None
    for thr in sorted(set([0.05, 0.15, 0.30, 0.50, 0.80, 0.90, 0.95, 0.98, 0.9866,
                           # the shipped operating point of this fusion, so the row
                           # the tool actually runs on today is in the table
                           FEATURES[feature]["default"]])):
        cells = []
        for key in ("prob_current", "prob_new"):
            timeline = [
                    dict(
                        t=row["t"],
                        prob=row[key],
                        fusion=row["fusion"],
                        release=row.get("release"),
                    )
                    for row in rows
                ]
            spans = episodes(timeline, thr, args.on_hits, args.off_hits, consts)
            precision, recall, f1, misses = score(spans, truth, args.tolerance)
            cells.append("%.2f/%.2f/%.2f (%d)" % (precision, recall, f1, len(spans)))
            if key == "prob_new" and (best is None or f1 > best[1]):
                best = (thr, f1, precision, recall, misses)
        print("  %-10s %-24s %s" % ("%.4f" % thr, cells[0], cells[1]))

    report(neg, fitted, best, presence_ranges, rows, feature)
def report(neg, fitted, best, presence_ranges, rows, feature):
    """Print the paste-ready const block and the presence operating point."""

    pairs = FEATURES[feature]["pairs"]

    def q95(values):
        values = sorted(values)
        return values[max(0, min(len(values) - 1, int(math.ceil(0.95 * len(values)) - 1)))]

    idle_prob = q95([prob_of(row, fitted, pairs)[0] for row in neg])
    anchor = math.log(idle_prob / (1.0 - idle_prob)) if 0.0 < idle_prob < 1.0 else float("nan")
    named = []
    for _, prefix in pairs:
        named += [
            (prefix.upper() + "_CENTER", prefix + "_center"),
            (prefix.upper() + "_SCALE", prefix + "_scale"),
            (prefix.upper() + "_WEIGHT", prefix + "_weight"),
        ]
    named.append((FEATURES[feature]["intercept"], "intercept"))
    print("\nrefit constants -- paste over the %s fusion block in src/detect.rs" % feature)
    for name, key in named:
        print("pub const %-16s: f32 = %r;" % (name, fitted[key]))
    print("pub const %s: f32 = %r;  # q95 of refit prob over the quiet range" % (
        FEATURES[feature]["anchor"], anchor))
    if best:
        print("pub const DEFAULT_THRESHOLD: f32 = %r;  # event F1 %.2f (P %.2f / R %.2f)" % (
            best[0], best[1], best[2], best[3]))
        if best[4]:
            print("  unmatched host events: %s" % ", ".join("%.1fs" % span[0] for span in best[4]))
    if presence_ranges:
        empty = sorted(v for v in (row["presence_score"] for row in select(rows, presence_ranges, PRESENCE_NEG)) if v is not None)
        busy = sorted(v for v in (row["presence_score"] for row in select(rows, presence_ranges, PRESENCE_POS)) if v is not None)
        if empty and busy:
            enter = q95(empty) * 1.3
            print("presence: 空房 q95=%.4f 有人中位=%.4f -> PRESENCE_ENTER=%.4f PRESENCE_EXIT=%.4f" % (
                enter / 1.3, busy[len(busy) // 2], enter, enter * 0.55))
        else:
            print("presence: --presence-seg 没有同时覆盖空房与有人，跳过")
    else:
        print("presence: 未给 --presence-seg，保持现有 PRESENCE_ENTER/EXIT")


if __name__ == "__main__":
    main()