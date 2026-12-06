# WIFI-CSI — V5.1RXTX

A Wi-Fi CSI room monitor built from two ESP32 firmwares and one host-side
detector. The monitor uses the Rust standard library and receives the existing
CSIU v1 datagrams.

```
csi_send  ──UDP probe @100 Hz──▶  (the access point)  ◀──sniffed by──  csi_recv  ──CSIU/UDP──▶  csi-motion-monitor
 (ESP32-S3, STA)                                                     (ESP32-S3, STA + promiscuous)   (Rust, std only)
```

| Directory | What it is | Build |
|---|---|---|
| [`csi_send/`](csi_send/README.md) | Transmitter firmware. A plain station that joins the same Wi-Fi as the receiver and sends small UDP datagrams at 100 Hz; every frame it puts on the air produces a CSI report at the receiver. Prints its STA MAC on every boot. | `idf.py set-target esp32s3 && idf.py build flash` |
| [`csi_recv/`](csi_recv/README.md) | Receiver firmware. A plain station with promiscuous mode on: it filters the sender's uplink frames by `CONFIG_CSI_SENDER_MAC` and forwards their raw I/Q as `CSIU` UDP packets to the host. | same, flash this one **first** |
| [`csi-motion-monitor/`](csi-motion-monitor/README.md) | The host detector. Parses the CSI stream, and answers **有人 / 无人** from the room's own energy level measured against its stored resting level. `--collect` measures that level in an empty room; `--with-motion` adds the motion verdict the reference implementation leads with. | `cargo build --release` |

The router has to be forced to 2.4 GHz, a fixed channel and 20 MHz, and both
boards pinned to HT20, or the two stations keep reassociating and the CSI stream
stalls. Both firmwares and the monitor are documented in their own READMEs; the
monitor's README is the long one, and it records what has been measured on the
bench board rather than what the reference papers report.

## What is deliberately not here

`.gitignore` keeps out everything regenerable or room-specific: ESP-IDF `build/`
directories, cargo `target/`, `managed_components/` (pinned by
`dependencies.lock`), build logs, captured CSVs, and `csi-room.ini` — the last
one is this room's resting level, written by the board at the deployment site,
and a stale one is worse than none.

## Presence and movement direction

The monitor compares whole-window CSI against a saved empty-room distribution
and uses recent fresh evidence to confirm entry and release through gaps.
It reports approach and recede trends when enough of the link is measured.
See the [analysis, changes and field checks](CSI_分析与修改说明.md).

See the [link rate and reliability audit](CSI_安全与稳定性审计.md) for firmware
and service changes and for how to measure the delivered frame rate.
