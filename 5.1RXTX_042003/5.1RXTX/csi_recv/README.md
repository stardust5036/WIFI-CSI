# CSI_RECV

Receiver firmware. It is a **plain station** (no SoftAP any more) that joins the
same public/local Wi-Fi network as `csi_send` and sniffs the sender's frames.

- STA interface joins `CONFIG_CSI_PUBLIC_WIFI_SSID`;
- promiscuous (sniffer) mode is enabled so the CSI callback also sees frames
  that are not addressed to this board - i.e. the sender's uplink frames;
- CSI of frames from `CONFIG_CSI_SENDER_MAC` only is forwarded as `CSIU` UDP
  packets on `CONFIG_CSI_UDP_PORT`.

Why the sender MAC must be configured: with no SoftAP, nothing associates here
anymore, so the old `WIFI_EVENT_AP_STACONNECTED` source of that address is gone,
while the CSI callback still has to drop every other station on the channel. An
empty/invalid value deliberately keeps the CSI output disabled (loudly, at boot).

Filter by the **sender's STA MAC**, never by the router BSSID: the sender's
uplink frames are the direct sender -> receiver path, whereas the BSSID gives
the router -> receiver downlink, where the sensed subject is not in the path.

Both interfaces are pinned to HT20 (`esp_wifi_set_bandwidth`) so the subcarrier
count - and with it the CSI payload length - stays constant.

## Configuration (`idf.py menuconfig` -> `CSI Receive Configuration`)

- `Public Wi-Fi SSID` / `password`
- `MAC address of the CSI sender board` (`AA:BB:CC:DD:EE:FF`, printed by
  `csi_send` on every boot)
- `UDP destination IP` / `UDP destination port`

The router/access point should be forced to 2.4 GHz, a **fixed channel** and
**20 MHz** bandwidth; otherwise the two stations keep reassociating and the CSI
stream stalls.

The receiver logs `capture_hz` and `udp_hz` every five seconds. Raw UART
samples are off by default. Enable `CONFIG_CSI_SERIAL_RAW` for serial
diagnostics. `CONFIG_CSI_PROBE_SOURCE_IP` optionally restricts probe
diagnostics to the transmitter's IPv4 address.

`255.255.255.255` is a link-local broadcast: it is not forwarded by the router,
so a host on the wired side of it will not receive anything. Use that host's
address (unicast) instead.
