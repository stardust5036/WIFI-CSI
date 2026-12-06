#!/usr/bin/env python3
"""Decide whether the receiver publishes the same frame several times.

The slot grid is built from the *device* clock (`timestamp_us`, the MAC RX
stamp taken before any delivery-side bundling), so a window that fills only
12 of 20 slots while 67 % of the datagrams are refused as same-slot excess
cannot be explained by the monitor's own Wi-Fi link. It means the receiver's
own timestamps are already clumped: many of them a few microseconds apart, and
long empty stretches between the clumps. A free-running sender emitting one
frame every 10 ms cannot produce that on its own.

The ordinary explanation is 802.11 retransmission: the sniffer reports *every*
reception, so a frame the sender repeated three times yields three CSI samples
whose channel estimate is byte for byte identical, spaced by SIFS + ACK. That
inflates the apparent sample rate, buries several samples in one slot and
leaves the neighbouring slots empty, and - the part that hurts the verdict -
makes each slot's mean depend on how many repetitions happened to land in it,
which is link state and not room state.

This tool answers it directly. A genuine resample of the room is never byte
identical: the receiver's noise is inside every tone. A retransmission is.

    systemctl stop csi-motion-monitor
    python3 tools/dup_probe.py --port 5005 --frames 2000

Exit code is 0 always; read the printed verdict. Standard library only.
"""

import argparse
import socket
import struct
import sys
from collections import Counter

CSIU_MAGIC = b"CSIU"
CSIU_HDR_LEN = 42
CSIU_SEQ_OFF = 12
CSIU_TS_OFF = 16
U32 = 1 << 32

# Buckets of device-clock gap, microseconds, mirroring the monitor's own
# ts_gaps histogram so the two outputs can be compared line for line.
BUCKETS = ((" <1ms", 0, 1000), (" 1-5ms", 1000, 5000), ("5-20ms", 5000, 20000),
           ("20-50ms", 20000, 50000), ("  >=50ms", 50000, 1 << 62))


def ts_delta(new, old):
    """Device clock difference across a u32 microsecond wrap."""
    delta = (new - old) % U32
    return delta - U32 if delta >= U32 // 2 else delta


def bucket(gap):
    for name, lo, hi in BUCKETS:
        if lo <= gap < hi:
            return name
    return BUCKETS[-1][0]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--frames", type=int, default=2000,
                    help="datagrams to sample before reporting")
    ap.add_argument("--slot-ms", type=int, default=50,
                    help="grid slot used for the same-slot share (default 50 = 20 pps)")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((args.host, args.port))

    total = 0
    other = 0
    same_payload = 0
    same_payload_clumped = 0     # identical AND within one slot of the previous
    by_gap = Counter()           # device-gap bucket -> frames
    dup_by_gap = Counter()
    slot_us = args.slot_ms * 1000
    last = {}                    # peer -> (seq, ts_us, arrival_ns, payload)
    slot_shared = 0
    seq_step_back = 0

    import time
    print(f"bound {args.host}:{args.port}, sampling {args.frames} datagrams ...")
    sys.stdout.flush()
    while total < args.frames:
        buf, peer = sock.recvfrom(2048)
        now = time.monotonic_ns()
        if len(buf) < CSIU_HDR_LEN or buf[:4] != CSIU_MAGIC:
            other += 1
            continue
        ts = struct.unpack_from("<I", buf, CSIU_TS_OFF)[0]
        seq = struct.unpack_from("<I", buf, CSIU_SEQ_OFF)[0]
        payload = bytes(buf[CSIU_HDR_LEN:])
        total += 1
        key = peer[0]
        prev = last.get(key)
        if prev is not None:
            _, pts, par, ppay = prev
            gap = ts_delta(ts, pts)
            by_gap[bucket(gap)] += 1
            if gap < 0:
                seq_step_back += 1
            # Slot index, absolute division: the monitor anchors its grid on the
            # first sample it sees, which only shifts both sides equally and so
            # cannot change whether two stamps share a slot (except across a
            # u32 wrap, once every ~71.6 min).
            same_slot = (ts // slot_us) == (pts // slot_us) if gap >= 0 else True
            if same_slot:
                slot_shared += 1
            if payload == ppay:
                same_payload += 1
                dup_by_gap[bucket(gap)] += 1
                if same_slot:
                    same_payload_clumped += 1
        last[key] = (seq, ts, now, payload)
        if total % 400 == 0:
            print(f"  ... {total}/{args.frames}, identical so far {same_payload}")
            sys.stdout.flush()
    sock.close()

    print()
    print(f"=== 采样 {total} 帧（另 {other} 个非 CSIU 数据报）===")
    print(f"  同一 50 ms 设备时隙内的帧占比   : {100.0 * slot_shared / max(total, 1):.1f} %")
    print(f"  与上一帧 256 字节完全相同的比例 : {100.0 * same_payload / max(total, 1):.1f} %"
          f"  ({same_payload} 帧)")
    print(f"  其中同时落在同一时隙内的        : {same_payload_clumped} 帧")
    print("  按设备时间隔分桶（总数 / 其中重复）:")
    for name, _, _ in BUCKETS:
        n = by_gap[name]
        d = dup_by_gap[name]
        if n:
            print(f"    {name} : {n:6d} / {d:6d}   ({100.0 * d / n:.0f} % 重复)")
    if seq_step_back:
        print(f"  设备时钟倒退 {seq_step_back} 次（换设备或时钟重启）")

    share = same_payload / max(total, 1)
    print()
    if share >= 0.15:
        print(f"结论: {share * 100:.0f} % 的帧与上一帧逐字节相同 —— 这些是同一帧的重复接收")
        print("      （MAC 重传被嗅探器当成新样本）。它们是同一次信道测量的副本：既不能")
        print("      填到新的时隙里，又把该时隙的均值按重复次数加权，判决于是跟着链路走。")
    elif share >= 0.03:
        print(f"结论: 重复占 {share * 100:.1f} %，量级不大；簇状的成因要从别处找")
        print("      （发端定时、或接收机在忙自己的收发而整段没在听）。")
    else:
        print("结论: 几乎没有逐字节重复 —— 重传副本不是原因，簇是真实存在的测量簇。")
    return 0


if __name__ == "__main__":
    sys.exit(main())