#!/usr/bin/env python3
"""Measure *how* CSI arrives, not what it says.

The monitor slots frames onto a per-second grid and the presence baseline is a
quantile over that grid, so both assume arrivals are roughly evenly spread. On the
bench board they are not: `--list` showed 50 frames inside one 0.0 s sample window
while the long-run average was 96 pps, and `超量` in the thousands. This tool decides
where the clumping is created, which is the one thing the monitor's own output cannot
show.

Each CSIU header carries the device's own microsecond clock (`timestamp_us`, offset
16). Inside the biggest burst, that clock's span against the arrival clock's span
answers the question directly:

    ts span >> arrival span   the frames were generated spread out and *held* by the
                              link -- station power save buffering broadcast frames to
                              DTIM beacons, or NIC interrupt coalescing on the host.
    ts span ~= arrival span   the device really emitted them all at once -- CSI taken
                              on every received 802.11 frame, so the output rate
                              follows ambient traffic instead of a fixed clock.

Bind conflict: the monitor owns port 5005, so stop it first, or point both at
another port.

    systemctl stop csi-motion-monitor
    python3 tools/delivery_profile.py --port 5005 --frames 3000

Standard library only.
"""

import argparse
import socket
import struct
import sys
import time

CSIU_MAGIC = b"CSIU"
CSIU_SEQ_OFF = 12
CSIU_TS_OFF = 16
ADR018_MAGIC = b"\xc5\x11\x00\x01"
U32 = 1 << 32
MICRO = 1e6


def ts_delta(new, old):
    """Device clock difference across a u32 microsecond wrap."""
    delta = (new - old) % U32
    return delta - U32 if delta >= U32 // 2 else delta


def parse(buf):
    """Return (sequence, timestamp_us or None) for one datagram.

    ADR-018 carries neither a sequence number nor a device clock, so it is counted
    and skipped rather than mistaken for a silent CSIU sender.
    """
    if len(buf) >= 16 and buf[:4] == CSIU_MAGIC:
        seq = struct.unpack_from("<I", buf, CSIU_SEQ_OFF)[0]
        return seq, struct.unpack_from("<I", buf, CSIU_TS_OFF)[0]
    if len(buf) >= 4 and buf[:4] == ADR018_MAGIC:
        return None, None
    return None, None


def pct(sorted_values, fraction):
    if not sorted_values:
        return float("nan")
    index = min(len(sorted_values) - 1, int(fraction * len(sorted_values)))
    return sorted_values[index]


def clumps(samples, burst_us):
    """Runs of consecutive frames arriving within `burst_us` of each other."""
    runs, start = [], 0
    for i in range(1, len(samples)):
        if samples[i][0] - samples[i - 1][0] > burst_us:
            runs.append((start, i))
            start = i
    runs.append((start, len(samples)))
    return runs


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--frames", type=int, default=3000, help="stop after this many")
    ap.add_argument(
        "--burst-us",
        type=int,
        default=2000,
        help="gaps at most this long count as one burst",
    )
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", args.port))
    print(
        f"listening :{args.port}, sampling {args.frames} frames "
        "(stop the monitor first or it competes for the socket)",
        flush=True,
    )

    samples = []  # (arrival_us, sequence, device_us)
    other = 0
    wall0 = None
    while len(samples) < args.frames:
        buf, _ = sock.recvfrom(4096)
        now = time.monotonic()
        if wall0 is None:
            wall0 = now
        seq, device = parse(buf)
        if seq is None:
            other += 1
            continue
        samples.append(((now - wall0) * MICRO, seq, device))
        if len(samples) % 500 == 0:
            print(f"  {len(samples)} frames", flush=True)

    span = samples[-1][1] - samples[0][1] + 1
    lost = span - len(samples)
    seconds = (samples[-1][0] - samples[0][0]) / MICRO
    print(f"\nreceived {len(samples)} frames over {seconds:.1f} s ({len(samples) / seconds:.0f} pps)")
    print(f"device sequence span {span} -> missing {lost} ({100.0 * lost / span:.1f}%)")
    if other:
        print(f"{other} datagrams were not CSIU (ADR-018 or foreign traffic)")

    gaps = sorted(samples[i][0] - samples[i - 1][0] for i in range(1, len(samples)))
    print(
        "inter-arrival ms: "
        f"p50 {pct(gaps, 0.50) / 1000:.2f}  p90 {pct(gaps, 0.90) / 1000:.2f}  "
        f"p99 {pct(gaps, 0.99) / 1000:.2f}  max {gaps[-1] / 1000:.0f}"
    )
    inside = sum(1 for g in gaps if g <= args.burst_us)
    print(f"frames inside a burst (gap <= {args.burst_us} us): {100.0 * inside / len(gaps):.0f}%")

    runs = clumps(samples, args.burst_us)
    runs.sort(key=lambda r: r[1] - r[0], reverse=True)
    have_clock = samples[0][2] is not None
    print(f"{len(runs)} bursts; largest five:")
    for lo, hi in runs[:5]:
        count = hi - lo
        arrival_ms = (samples[hi - 1][0] - samples[lo][0]) / 1000.0
        rate = count / (arrival_ms / 1000.0) if arrival_ms > 0.5 else float("inf")
        note = ""
        if have_clock:
            device_ms = ts_delta(samples[hi - 1][2], samples[lo][2]) / 1000.0
            note = f" | device clock span {device_ms:.1f} ms"
        print(f"  {count:5d} frames in {arrival_ms:8.0f} ms  ({rate:7.0f} pps){note}")

    if not have_clock:
        print("\nverdict: this protocol carries no device clock, sender and path stay tied")
        return 0
    if inside / len(gaps) < 0.2:
        print("\nverdict: arrivals are spread evenly -- nothing is clumping on this link")
        return 0
    lo, hi = runs[0]
    device_ms = ts_delta(samples[hi - 1][2], samples[lo][2]) / 1000.0
    arrival_ms = max((samples[hi - 1][0] - samples[lo][0]) / 1000.0, 1e-6)
    ratio = device_ms / arrival_ms
    if device_ms < 2.0:
        print(
            f"\nverdict: the device clock advances only {device_ms:.1f} ms across "
            f"{hi - lo} frames, too coarse to say where the burst was made -- stamp the "
            "header with esp_timer_get_time() (microseconds, per frame) and rerun"
        )
        return 0
    if ratio > 5:
        verdict = (
            f"emitted across {device_ms:.0f} ms of device time yet arrived inside "
            f"{arrival_ms:.0f} ms ({ratio:.0f}x): something between the radios holds the "
            "frames and releases them at once -- station power save keeping broadcast "
            "frames until a DTIM beacon, or host-side receive coalescing"
        )
    else:
        verdict = (
            f"emitted across {device_ms:.0f} ms of device time and arrived inside "
            f"{arrival_ms:.0f} ms ({ratio:.1f}x): the device itself emits in bursts, so "
            "its CSI source is not driven by a fixed clock"
        )
    print(f"\nverdict: the largest burst was {verdict}")
    return 0


if __name__ == "__main__":
    sys.exit(main())