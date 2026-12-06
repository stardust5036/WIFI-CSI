# CSI_SEND

This firmware makes the sending ESP32 a plain station that joins the same
public/local Wi-Fi network as `csi_recv` (configure `CSI Send Configuration` ->
`Wi-Fi SSID` / `password`). It no longer talks to a SoftAP hosted by the
receiver; the receiver simply sniffs this board's uplink frames, so the access
point only has to keep both stations on one channel.

After obtaining an IP address, it sends UDP probes at 100 Hz to the receiver's
IPv4 address on port 5006. An empty destination selects subnet broadcast.
Probes pause while the station has no IP, and missed transmission deadlines
are skipped.

On every boot it prints its own STA MAC, e.g.

```
csi_send: set this on csi_recv: CONFIG_CSI_SENDER_MAC="ab:cd:ef:01:23:45"
```

which is what `csi_recv` filters on. The station is pinned to HT20 so the CSI
payload length stays constant.

The previous Ping-based stimulus was dropped: `esp_ping` runs
`send -> blocking recv(timeout_ms = 1000 ms default) -> delay` serially, so a
single lost reply stalled the loop for a full second and the real rate
collapsed from 100 Hz to ~1 Hz.

Reconnection is handled by a separate `csi_link` task with a bounded backoff
(200 ms doubling up to 2 s) plus a 10 s watchdog; the disconnect callback only
raises a flag. Re-issuing `esp_wifi_connect()` straight from the event callback
produced a 20 ms reconnect storm that only deepened an AP-side stall.

Flash `csi_recv` first, then this firmware. Force the access point to 2.4 GHz,
a fixed channel and 20 MHz so neither station has to roam.
