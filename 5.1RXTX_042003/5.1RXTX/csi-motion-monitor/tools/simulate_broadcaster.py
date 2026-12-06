#!/usr/bin/env python3
"""Reproduce the V5 `wifi_sensing_demo` CSIU broadcast on the local host.

Lets the monitor be exercised without an ESP32-S3: same 42-byte header, same int8
HT20 64-bin payload, and nothing else -- the device uploads CSI only, so no RESULT
frame, no feature snapshot and no verdict packet is sent, and the header fields the
firmware used to fill with its own state stay reserved zeros. Quiet periods share one
static multipath profile with only receiver noise, so lag-one autocorrelation stays
near +1; moving periods re-randomise the per-tone amplitudes every frame, which is
what a walking body does to a CSI stream.

    python3 tools/simulate_broadcaster.py --dst 127.0.0.1 --port 5009 \
        --pps 50 --duration 20 --move 6:12

Only the standard library is used.
"""

import argparse
import math
import random
import socket
import struct
import time

HEADER_LEN = 42
TYPE_RAW = 1
BINS = 64

# ADR-018 (the `csi_sensing_udp` firmware): 20-byte header, magic 0xC5110001.
ADR018_MAGIC = 0xC5110001
ADR018_HEADER_LEN = 20


def adr018_frame(node_id, seq, payload, rssi=-55, noise=-95):
    """One ADR-018 CSI frame, mirroring `csi_sensing_udp/main/app_main.c:160-228`.

    No source MAC, no device timestamp and no FSM snapshot exist on this
    protocol: the monitor derives a synthetic MAC from `node_id` and stamps the
    host arrival clock itself, so neither is simulated here.
    """
    head = bytearray(ADR018_HEADER_LEN)
    head[0:4] = struct.pack("<I", ADR018_MAGIC)
    head[4] = node_id & 0xFF
    head[5] = 1  # n_antennas
    head[6:8] = struct.pack("<H", len(payload) // 2)  # n_subcarriers
    head[8:12] = struct.pack("<I", 2437)  # freq_mhz (channel 6, HT20)
    head[12:16] = struct.pack("<I", seq & 0xFFFFFFFF)
    head[16] = rssi & 0xFF
    head[17] = noise & 0xFF
    head[18] = 0  # ppdu_type
    head[19] = 0  # flags: 20 MHz, nothing sanitized
    return bytes(head) + payload


def frame(kind, seq, ts_us, mac, payload):
    head = bytearray(HEADER_LEN)
    head[0:4] = b"CSIU"
    head[4] = 1  # version
    head[5] = kind
    head[6:8] = struct.pack("<H", HEADER_LEN)
    head[8:10] = struct.pack("<H", len(payload))
    head[12:16] = struct.pack("<I", seq & 0xFFFFFFFF)
    head[16:20] = struct.pack("<I", ts_us & 0xFFFFFFFF)
    head[20:26] = mac
    head[26] = 0  # csi_data_type_t: 0 = int8
    # 27/28 motion+presence and 30-38 jitter/wander are the fields the firmware used to
    # fill with its own measurement. It uploads CSI only, so they stay the reserved
    # zeros the bytearray already holds -- the monitor must not see a verdict here.
    head[38:40] = struct.pack("<H", len(payload))  # raw_len
    head[40:42] = struct.pack("<H", 104)  # valid_len, post-filter length
    return bytes(head) + payload


def csi_payload(rng, moving):
    """One int8 I/Q buffer: 64 bins, amplitude encoded on I with Q = 0.

    Guard tones (bins 0-3, 61-63) and DC (bin 32) stay exact nulls: the monitor
    reads those nulls to tell the centered and classic bin orders apart.
    """
    out = bytearray()
    for k in range(BINS):
        if k < 4 or k > 60 or k == 32:
            out += b"\x00\x00"
            continue
        amp = 45.0 + 22.0 * math.sin(k / 7.0) + 9.0 * math.cos(k / 2.3)
        if moving:
            amp += rng.uniform(-38.0, 38.0)
        amp += rng.uniform(-2.5, 2.5)
        out += struct.pack("<bb", int(max(1, min(127, amp))), 0)
    return bytes(out)


def parse_move(spec):
    """`6:8` -> [(6.0, 8.0)]; a bare `6` means "from 6 s to the end", and
    comma separated ranges repeat the pattern.

    Multiple ranges exist because a single contiguous one cannot express the shape that
    breaks startup calibration: motion in two or more bouts, each shorter than the window
    the burst trim removes, so the calibration evidence holds a still half and a moving
    half at once. That is the case the two-population guard catches, and without this it
    could only ever be reproduced on real hardware.
    """
    if not spec:
        return None
    spans = []
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        start, _, end = part.partition(":")
        spans.append((float(start), float(end) if end else float("inf")))
    return sorted(spans) or None


def in_move(spans, elapsed):
    return spans is not None and any(start <= elapsed < end for start, end in spans)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dst", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5009)
    ap.add_argument("--pps", type=float, default=50.0, help="CSI frames per second")
    ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--move", type=str, default="6:12", metavar="START[:END][,...]",
                    help="seconds of the run during which somebody is moving; several "
                         "comma separated ranges repeat the pattern (a calibration window "
                         "holding two separate short bouts is the shape that contaminates "
                         "startup calibration, and one range cannot express it)")
    ap.add_argument("--mac", default="a4:cf:12:34:56:78")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--drop", type=float, default=0.0, help="fraction of frames to drop")
    ap.add_argument("--reorder", type=float, default=0.0,
                    help="fraction of frames delivered out of order: the later sequence "
                         "number arrives first and its predecessor one packet behind. "
                         "This is the one arrival shape that turns a `seq - last` "
                         "continuity check into a 2^32-sized phantom loss.")
    ap.add_argument("--classic", action="store_true",
                    help="emit Espressif classic bin order (DC in bin 0) instead of centered")
    ap.add_argument("--adr018", action="store_true",
                    help="emit ADR-018 frames (the csi_sensing_udp firmware) instead of CSIU")
    ap.add_argument("--node", type=int, default=1, help="ADR-018 node id")
    ap.add_argument("--burst", type=int, default=1, metavar="N",
                    help="forward N samples per batch, then go quiet (the real link does "
                         "this: same sample rate, different arrival shape)")
    ap.add_argument("--burst-gap", type=float, default=10.0, metavar="MS",
                    help="millisecond spacing between samples inside one --burst batch")
    args = ap.parse_args()

    rng = random.Random(args.seed)
    mac = bytes(int(part, 16) for part in args.mac.split(":"))
    windows = parse_move(args.move)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period_us = int(round(1e6 / args.pps))
    # --burst keeps the *sample* rate and changes only the arrival shape, which is the
    # one variable that decides whether a slot grid can ever fill its window: the real
    # link forwards a few samples every ~120 ms rather than spreading them evenly, and
    # a grid tuned to the packet rate alone reads that as a 24 pps stream and starves.
    args.burst = max(1, args.burst)
    intra_us = int(round(args.burst_gap * 1_000))
    step_s = args.burst / args.pps

    started = time.monotonic()
    batch = 0
    sent = 0
    pending = None      # RAW frame held one iteration back for --reorder
    reordered = 0
    while True:
        elapsed = time.monotonic() - started
        if elapsed >= args.duration:
            break
        moving = in_move(windows, elapsed)
        ts_us = int(elapsed * 1e6)
        for offset in range(args.burst):
            seq = batch * args.burst + offset
            payload = csi_payload(rng, moving)
            if args.classic:
                payload = payload[64:] + payload[:64]
            if rng.random() >= args.drop:
                if args.adr018:
                    datagram = adr018_frame(args.node, seq, payload)
                else:
                    datagram = frame(
                        TYPE_RAW, seq, ts_us + offset * intra_us, mac, payload)
                # A frame is held back for one iteration so it can be replayed *after*
                # its successor: the host then sees the sequence number step backwards,
                # which is what UDP over a retrying unicast link really does.
                if pending is not None and rng.random() < args.reorder:
                    sock.sendto(datagram, (args.dst, args.port))
                    sock.sendto(pending, (args.dst, args.port))
                    pending = None
                    reordered += 1
                else:
                    if pending is not None:
                        sock.sendto(pending, (args.dst, args.port))
                    pending = datagram
                sent += 1
        batch += 1
        delay = started + batch * step_s - time.monotonic()
        if delay > 0:
            time.sleep(delay)

    if pending is not None:
        sock.sendto(pending, (args.dst, args.port))
        sent += 1

    print(f"sent {sent} RAW frames in {batch} batches of {args.burst} "
          f"({args.burst_gap:.0f} ms apart), {args.duration:.1f}s at {args.pps} samples/s")
    if args.reorder > 0.0:
        print(f"reordered {reordered} frames ({100.0 * reordered / max(1, sent):.1f}% "
              f"delivered behind their successor)")


if __name__ == "__main__":
    main()