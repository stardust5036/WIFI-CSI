/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/* Get Start Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "nvs_flash.h"

#include "esp_mac.h"
#include "esp_idf_version.h"
#include "rom/ets_sys.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_csi_gain_ctrl.h"
#include "esp_event.h"
#include "esp_timer.h"

#include "lwip/inet.h"
#include "lwip/sockets.h"
/* Pure-STA sniffer topology: both boards join the public Wi-Fi network and
 * the receiver only listens, so there is no SoftAP identity any more. */
#define CONFIG_FORCE_GAIN                   0

#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
#define CSI_FORCE_LLTF                      0
#endif

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32C3 || CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
#define CONFIG_GAIN_CONTROL                 1
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif

static const char *TAG = "csi_recv";

#define WIFI_CONNECTED_BIT BIT0
#define STA_RECONNECT_BIT  BIT1
#define STA_GOT_IP_BIT     BIT2
static EventGroupHandle_t s_wifi_event_group;
static uint8_t s_send_sta_mac[6];
static int s_udp_socket = -1;
static struct sockaddr_in s_udp_destination;
static uint32_t s_udp_sequence = 0;

typedef struct __attribute__((packed)) {
    char magic[4];
    uint8_t version;
    uint8_t type;
    uint16_t header_len;
    uint16_t payload_len;
    /* Reused from "reserved" (which was always zero): high byte = the channel
     * this frame was captured on, low byte = rx_ctrl.rate (ESP-IDF bitrate
     * index). Wire version stays 1 and stays 42 bytes, so every existing PC
     * parser keeps working; 0/0 still means "firmware predates this field".
     * Parsed in csi-motion-monitor/src/csiu.rs as rx_channel / rx_rate. */
    uint16_t rx_info;
    uint32_t sequence;
    uint32_t timestamp_us;
    uint8_t source_mac[6];
    uint8_t data_type;
    uint8_t motion_active;
    uint8_t presence_active;
    /* Reused from "reserved_flags": low 8 bits of the newest probe sequence the
     * probe sink has delivered (0 while the sink is disabled). The IP copy of a
     * probe is delivered just after its CSI callback, so this can lag by one
     * probe - harmless, the monitor only uses it to detect gaps. */
    uint8_t probe_seq8;
    float jitter;
    float wander;
    uint16_t raw_len;
    uint16_t valid_len;
} csi_udp_header_t;

_Static_assert(sizeof(csi_udp_header_t) == 42, "CSIU wire header size changed");

/* Queue item copied out of the CSI RX callback. The callback runs in the
 * high-priority Wi-Fi task, so it only memcpy's into this fixed-size item
 * and pushes it to a FreeRTOS queue; all heavy work happens in the
 * low-priority consumer task. */
#define CSI_PAYLOAD_MAX         2048
#define CSI_QUEUE_DEPTH         16
#define CSI_CONSUMER_PRIO       4
#define CSI_CONSUMER_STACK      8192
#define CSI_STATS_PERIOD_US     5000000LL
#define CSI_MAX_QUEUE_AGE_US    250000LL

typedef struct {
    int64_t queued_us;
    uint16_t len;
    uint8_t mac[6];
    wifi_pkt_rx_ctrl_t rx_ctrl;
    int8_t payload[CSI_PAYLOAD_MAX];
} csi_item_t;

static QueueHandle_t s_csi_queue = NULL;
static uint32_t s_udp_sent_ok = 0;
static uint32_t s_udp_sent_fail = 0;
static uint32_t s_udp_aged = 0;
static uint32_t s_udp_offline = 0;
static _Atomic uint32_t s_csi_captured = 0;
static int s_udp_last_errno = 0;
static _Atomic uint32_t s_csi_queue_drops = 0;
static _Atomic uint32_t s_csi_dropped_invalid = 0;

/* Probe sink (see probe_sink_task): what csi_send actually delivered to this
 * station over IP, independent of what the CSI path sniffed. Comparing these
 * with udp_ok separates probe loss in the air from CSI loss inside the board. */
#define PROBE_MAGIC             "CSIS"
#define PROBE_HDR_LEN           16      /* magic4 + seq4 + ts4 + freq2 + len2 (packed) */
#if CONFIG_CSI_PROBE_SINK_PORT > 0
static int s_probe_socket = -1;
static uint32_t s_probe_source_ip;
#endif
static _Atomic uint32_t s_probe_ok = 0;
static _Atomic uint32_t s_probe_gaps = 0;
static _Atomic uint32_t s_probe_last = 0;
static _Atomic uint32_t s_probe_mismatch = 0;
/* Set once load_sender_mac() accepted CONFIG_CSI_SENDER_MAC: printed in every
 * stats line so "no CSI" is never mistaken for a dead radio. */
static bool s_filter_ready = false;

/* Targeted-reconnect state: after each GOT_IP we remember the public AP's
 * BSSID + channel. Subsequent esp_wifi_connect() calls pin that BSS so the
 * driver does a single-channel targeted scan instead of a full roam: a
 * full-channel scan takes the radio off the sender's frames for ~2 s and
 * blanks the CSI stream. */
static uint8_t s_router_bssid[6];
static _Atomic uint8_t s_router_channel = 0;
static portMUX_TYPE s_ap_lock = portMUX_INITIALIZER_UNLOCKED;
static _Atomic uint32_t s_sta_connect_fails = 0;

/* Only after this many consecutive failures do we drop the BSSID/channel pin and
 * let the driver full-scan for another BSS with the same SSID. The pin protects
 * the measurement: a full scan parks the radio off the sender's channel for ~2 s
 * (no CSI at all), and landing on a different mesh/repeater node would put this
 * station on another channel, where the channel gate in wifi_csi_rx_cb() -
 * correctly - discards every frame. Self-healing is kept, but rare. */
#define STA_PIN_RELEASE_FAILS   20

/* The CSI callback filters on s_send_sta_mac; in sniffer mode nothing
 * associates with us any more, so the sender's MAC has to be configured
 * (CONFIG_CSI_SENDER_MAC). Format "AA:BB:CC:DD:EE:FF", separators optional. */
static int hex_nibble(char digit)
{
    if (digit >= '0' && digit <= '9') {
        return digit - '0';
    }
    if (digit >= 'A' && digit <= 'F') {
        return digit - 'A' + 10;
    }
    if (digit >= 'a' && digit <= 'f') {
        return digit - 'a' + 10;
    }
    return -1;
}

static bool read_hex_byte(const char *hex, uint8_t *value)
{
    int high = hex_nibble(hex[0]);
    int low = hex_nibble(hex[1]);
    if (high < 0 || low < 0) {
        return false;
    }
    *value = (uint8_t)((high << 4) | low);
    return true;
}

static bool load_sender_mac(void)
{
    const char *mac = CONFIG_CSI_SENDER_MAC;
    size_t len = strlen(mac);
    bool separated = len == 17;
    if (len != 12 && !separated) {
        return false;
    }
    static const uint8_t zero_mac[6] = {0};
    for (size_t i = 0; i < 6; i++) {
        size_t index = i * (separated ? 3 : 2);
        if (!read_hex_byte(&mac[index], &s_send_sta_mac[i])
            || (separated && i < 5 && mac[index + 2] != ':')) {
            return false;
        }
    }
    return (s_send_sta_mac[0] & 1u) == 0
        && memcmp(s_send_sta_mac, zero_mac, sizeof(zero_mac)) != 0;
}

static void fill_sta_config(wifi_config_t *sta_config, bool pin_bssid)
{
    memset(sta_config, 0, sizeof(*sta_config));
    size_t ssid_len = strlen(CONFIG_CSI_PUBLIC_WIFI_SSID);
    size_t password_len = strlen(CONFIG_CSI_PUBLIC_WIFI_PASSWORD);
    if (ssid_len == 0 || ssid_len > sizeof(sta_config->sta.ssid)
        || password_len > sizeof(sta_config->sta.password)) {
        ESP_LOGE(TAG, "invalid CSI station SSID or password length");
        abort();
    }
    memcpy(sta_config->sta.ssid, CONFIG_CSI_PUBLIC_WIFI_SSID, ssid_len);
    memcpy(sta_config->sta.password, CONFIG_CSI_PUBLIC_WIFI_PASSWORD, password_len);
    if (pin_bssid) {
        portENTER_CRITICAL(&s_ap_lock);
        memcpy(sta_config->sta.bssid, s_router_bssid, sizeof(sta_config->sta.bssid));
        sta_config->sta.channel = s_router_channel;
        portEXIT_CRITICAL(&s_ap_lock);
        sta_config->sta.bssid_set = sta_config->sta.channel != 0;
    }
}

static void wifi_init()
{
    if (strlen(CONFIG_CSI_PUBLIC_WIFI_SSID) == 0) {
        ESP_LOGE(TAG, "CONFIG_CSI_PUBLIC_WIFI_SSID is empty! Set it in menuconfig (Component config -> CSI) or sdkconfig, then rebuild.");
        abort();
    }

    /* Same reasoning as the SSID: an unset monitor address used to fall back to
     * 255.255.255.255, which a wired monitor never sees. Refusing to boot turns
     * "the monitor hears nothing" into a boot log that says why. */
    if (strlen(CONFIG_CSI_UDP_TARGET_IP) == 0) {
        ESP_LOGE(TAG, "CONFIG_CSI_UDP_TARGET_IP is empty! Set it to the monitor host's "
                      "unicast IP (menuconfig -> Component config -> CSI -> UDP destination IP), "
                      "then rebuild.");
        abort();
    }

    if (!esp_netif_create_default_wifi_sta()) {
        ESP_LOGE(TAG, "cannot initialize the CSI station netif");
        abort();
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    wifi_config_t sta_config;
    fill_sta_config(&sta_config, false);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Pin the link to HT20 (station default is HT40, see docs/en/api-guides/
     * wifi.rst "Wi-Fi HT20/40"): the subcarrier count, and with it
     * info->len, then stays constant for the whole run so the PC-side parser
     * never has to guess the bandwidth of a frame. */
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "initial connect failed: %s", esp_err_to_name(err));
        xEventGroupSetBits(s_wifi_event_group, STA_RECONNECT_BIT);
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | STA_GOT_IP_BIT);
        s_sta_connect_fails++;
        xEventGroupSetBits(s_wifi_event_group, STA_RECONNECT_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_LOST_IP) {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | STA_GOT_IP_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        /* Learn public AP BSSID/channel for targeted reconnects. */
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            /* A channel change is a measurement event, not a detail: the CSI
             * subcarrier grid and every baseline built on it belong to the old
             * channel, and the channel gate below discards frames captured
             * elsewhere. Say it loudly so the room gets recalibrated. */
            if (s_router_channel != 0 && s_router_channel != ap_info.primary) {
                ESP_LOGE(TAG, "router CHANNEL CHANGED %" PRIu8 " -> %" PRIu8
                              ": the CSI baseline is invalid, recollect it.",
                         s_router_channel, ap_info.primary);
            }
            portENTER_CRITICAL(&s_ap_lock);
            memcpy(s_router_bssid, ap_info.bssid, sizeof(s_router_bssid));
            s_router_channel = ap_info.primary;
            portEXIT_CRITICAL(&s_ap_lock);
            /* Warning only: HT40 on the public AP changes the subcarrier
             * count of the frames we sniff; our own bandwidth request is
             * HT20, but the sender may still negotiate HT40. */
            ESP_LOGI(TAG, "public AP pinned: " MACSTR " ch%" PRIu8 " BW%s",
                     MAC2STR(s_router_bssid), s_router_channel,
                     ap_info.second == WIFI_SECOND_CHAN_NONE ? "HT20" : "HT40");
        }
        s_sta_connect_fails = 0;
        xEventGroupClearBits(s_wifi_event_group, STA_RECONNECT_BIT);
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT | STA_GOT_IP_BIT);
    }
}

/* Reconnects the STA with exponential backoff outside the event loop.
 * Consumes STA_RECONNECT_BIT (set by the disconnect handler) or
 * STA_GOT_IP_BIT (GOT_IP: reset backoff to 500ms). */
static void wifi_reconnect_task(void *arg)
{
    /* Router may temporarily blacklist this client after a reconnect storm
     * (silent AUTH_EXPIRE). Hammering at 5s keeps the defense alive; a calm
     * 30s targeted retry lets the block age out on its own. */
    const uint32_t backoff_max_ms = 30000;
    uint32_t backoff_ms = 500;

    while (1) {
        /* 10s watchdog as well: the very first esp_wifi_connect() can die
         * silently (AUTH_EXPIRE without STA_DISCONNECTED), which would
         * otherwise leave the STA offline forever. */
        EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                               STA_RECONNECT_BIT | STA_GOT_IP_BIT,
                                               pdTRUE, pdFALSE, pdMS_TO_TICKS(10000));
        if (bits & STA_GOT_IP_BIT) {
            backoff_ms = 500;
            continue;
        }
        bool want_reconnect = (bits & STA_RECONNECT_BIT) != 0;
        if (!want_reconnect) {
            /* Timeout path: only act if we are not even associated. */
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                continue;   /* associated, IP still pending - leave alone */
            }
            ESP_LOGW(TAG, "connect watchdog: STA down, forcing retry");
            s_sta_connect_fails++;
            want_reconnect = true;
        }
        if (!want_reconnect) {
            continue;
        }
        ESP_LOGW(TAG, "STA lost, retry in %" PRIu32 "ms", backoff_ms);
        vTaskDelay(pdMS_TO_TICKS(backoff_ms));
        if (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) {
            continue;
        }
        backoff_ms = backoff_ms * 2 > backoff_max_ms ? backoff_max_ms : backoff_ms * 2;

        /* Prefer the pinned BSSID+channel for as long as possible: a full scan blanks
         * the CSI stream for ~2 s and can land on another channel, where the
         * channel gate discards every frame. Fall back only after a long run of
         * failures (router really gone), then restart the pinned cycle. */
        bool pinned = (s_router_channel != 0) && (s_sta_connect_fails < STA_PIN_RELEASE_FAILS);
        if (!pinned && s_router_channel != 0) {
            s_sta_connect_fails = 0;
            ESP_LOGE(TAG, "fallback: full-scan reconnect (was ch%" PRIu8
                          "). CSI stops until the AP is back on that channel - "
                          "check for a second AP/repeater with the same SSID.",
                     s_router_channel);
        }
        wifi_config_t sta_config;
        fill_sta_config(&sta_config, pinned);
        esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &sta_config);
        if (err == ESP_OK) {
            err = esp_wifi_connect();
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "reconnect request failed: %s", esp_err_to_name(err));
        }
    }
}

/* ------------------------------------------------------------------------
 * Probe sink
 *
 * csi_send unicasts its "CSIS" probes to this station on
 * CONFIG_CSI_PROBE_SINK_PORT so that every probe frame is acknowledged by the
 * AP: a broadcast/multicast data frame gets no MAC ACK, so loss on the
 * sender -> router hop was both silent and uncorrectable, and it looked from
 * the PC exactly like loss in the CSI path. Draining the socket is also what
 * stops lwIP from answering every probe with an ICMP port-unreachable.
 *
 * The sink is a second, independent witness of the probe stream:
 *   probe_gap > 0            -> probes lost in the air / on the sender
 *   udp_ok << probe_ok       -> probes arrived, so CSI loss is inside this
 *                               board (queue_drop / bad_word_drop say which)
 * It runs at a lower priority than the CSI consumer and only ever reads 48
 * byte datagrams, so it cannot starve the CSI pipeline.
 * ------------------------------------------------------------------------ */
#if CONFIG_CSI_PROBE_SINK_PORT > 0
static void probe_sink_task(void *arg)
{
    uint8_t buf[PROBE_HDR_LEN + 32 + 1];
    uint32_t last_timestamp = 0;
    int64_t last_valid_us = 0;
    bool initialized = false;

    (void)arg;
    while (1) {
        struct sockaddr_in peer = {0};
        socklen_t peer_len = sizeof(peer);
        ssize_t got = recvfrom(s_probe_socket, buf, sizeof(buf), 0,
                               (struct sockaddr *)&peer, &peer_len);
        if (got < 0) {
            if (errno != EINTR) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            continue;
        }
        if (got != PROBE_HDR_LEN + 32 || peer_len < sizeof(peer) || peer.sin_family != AF_INET
            || (s_probe_source_ip != 0 && peer.sin_addr.s_addr != s_probe_source_ip)
            || memcmp(buf, PROBE_MAGIC, 4) != 0) {
            s_probe_mismatch++;
            continue;
        }

        uint16_t frequency;
        uint16_t payload_len;
        memcpy(&frequency, &buf[12], sizeof(frequency));
        memcpy(&payload_len, &buf[14], sizeof(payload_len));
        if (frequency == 0 || frequency > 1000 || payload_len != 32) {
            s_probe_mismatch++;
            continue;
        }

        uint32_t seq;
        uint32_t timestamp;
        memcpy(&seq, &buf[4], sizeof(seq));
        memcpy(&timestamp, &buf[8], sizeof(timestamp));
        int64_t now = esp_timer_get_time();
        uint32_t last = s_probe_last;
        int32_t delta = (int32_t)(seq - last);
        if (initialized && delta <= 0) {
            // Treat a low counter after a silent period as a fresh TX boot.
            if (seq >= 100 || delta == 0 || now - last_valid_us < 1000000LL
                || (int32_t)(timestamp - last_timestamp) >= 0) {
                s_probe_mismatch++;
                continue;
            }
            initialized = false;
        }
        if (initialized && delta > 1) {
            s_probe_gaps += (uint32_t)(delta - 1);
        }
        initialized = true;
        last_valid_us = now;
        last_timestamp = timestamp;
        s_probe_last = seq;
        s_probe_ok++;
    }
}
#endif

static esp_err_t probe_sink_start(void)
{
#if CONFIG_CSI_PROBE_SINK_PORT == 0
    ESP_LOGW(TAG, "probe sink disabled (CONFIG_CSI_PROBE_SINK_PORT=0): "
                  "probe loss stays invisible");
    return ESP_OK;
#else
    if (CONFIG_CSI_PROBE_SOURCE_IP[0] != '\0') {
        struct in_addr allowed;
        if (inet_pton(AF_INET, CONFIG_CSI_PROBE_SOURCE_IP, &allowed) != 1
            || allowed.s_addr == htonl(INADDR_ANY) || allowed.s_addr == htonl(INADDR_BROADCAST)) {
            ESP_LOGE(TAG, "invalid probe source IPv4 address");
            return ESP_ERR_INVALID_ARG;
        }
        s_probe_source_ip = allowed.s_addr;
    }
    s_probe_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_probe_socket < 0) {
        ESP_LOGE(TAG, "probe sink socket failed, errno=%d", errno);
        return ESP_FAIL;
    }

    struct sockaddr_in local;
    memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_port = htons(CONFIG_CSI_PROBE_SINK_PORT);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(s_probe_socket, (struct sockaddr *)&local, sizeof(local)) != 0) {
        int err = errno;
        close(s_probe_socket);
        s_probe_socket = -1;
        ESP_LOGE(TAG, "probe sink bind :%d failed, errno=%d",
                 CONFIG_CSI_PROBE_SINK_PORT, err);
        return ESP_FAIL;
    }

    if (xTaskCreate(probe_sink_task, "probe_rx", 3072, NULL, 3, NULL) != pdPASS) {
        close(s_probe_socket);
        s_probe_socket = -1;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "probe sink listening on :%d (csi_send must unicast here)",
             CONFIG_CSI_PROBE_SINK_PORT);
    return ESP_OK;
#endif
}

static esp_err_t csi_udp_init(void)
{
    s_udp_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_udp_socket < 0) {
        return ESP_FAIL;
    }

    if (strcmp(CONFIG_CSI_UDP_TARGET_IP, "255.255.255.255") == 0) {
        int broadcast = 1;
        if (setsockopt(s_udp_socket, SOL_SOCKET, SO_BROADCAST,
                       &broadcast, sizeof(broadcast)) != 0) {
            close(s_udp_socket);
            s_udp_socket = -1;
            return ESP_FAIL;
        }
        s_udp_destination.sin_addr.s_addr = htonl(INADDR_BROADCAST);
        ESP_LOGI(TAG, "UDP CSI broadcast started on public Wi-Fi: 255.255.255.255:%d",
                 CONFIG_CSI_UDP_PORT);
    } else {
        struct in_addr target_addr;
        if (inet_pton(AF_INET, CONFIG_CSI_UDP_TARGET_IP, &target_addr) != 1) {
            close(s_udp_socket);
            s_udp_socket = -1;
            ESP_LOGE(TAG, "Invalid UDP target IP: %s", CONFIG_CSI_UDP_TARGET_IP);
            return ESP_ERR_INVALID_ARG;
        }
        s_udp_destination.sin_addr = target_addr;

        /* Also allowed (and needed if someone points this at the subnet
         * broadcast address): without SO_BROADCAST lwIP refuses the datagram
         * with ERR_PERM, which would show up as udp_fail climbing and nothing
         * on the wire. Harmless for a genuine unicast target. */
        int broadcast = 1;
        if (setsockopt(s_udp_socket, SOL_SOCKET, SO_BROADCAST,
                       &broadcast, sizeof(broadcast)) != 0) {
            ESP_LOGW(TAG, "SO_BROADCAST rejected, errno=%d", errno);
        }

        /* Warn on any broadcast-style target: the router rebroadcasts it at the
         * lowest basic rate and no hop is acknowledged, which is the single
         * biggest loss/occupancy cost on this link. */
        esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        esp_netif_ip_info_t ip;
        esp_ip4_addr_t tgt4 = { .addr = target_addr.s_addr };
        if (sta && esp_netif_get_ip_info(sta, &ip) == ESP_OK) {
            uint32_t mask = ip4_addr_get_u32(&ip.netmask);
            uint32_t tgt = tgt4.addr;
            if (mask != 0 && (tgt & ~mask) == ~mask) {
                ESP_LOGW(TAG, "target " IPSTR " is this subnet's broadcast address: "
                              "unacknowledged and sent at the basic rate. "
                              "Prefer the monitor's unicast IP.",
                         IP2STR(&tgt4));
            }
        }
        ESP_LOGI(TAG, "UDP CSI unicast started on public Wi-Fi: %s:%d",
                 CONFIG_CSI_UDP_TARGET_IP, CONFIG_CSI_UDP_PORT);
    }

    s_udp_destination.sin_family = AF_INET;
    s_udp_destination.sin_port = htons(CONFIG_CSI_UDP_PORT);
    return ESP_OK;
}

static void csi_udp_send(const csi_item_t *item)
{
    if (!(xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT)) {
        s_udp_offline++;
        return;
    }
    if (esp_timer_get_time() - item->queued_us > CSI_MAX_QUEUE_AGE_US) {
        s_udp_aged++;
        return;
    }

    uint16_t raw_len = item->len;
    uint16_t payload_len = raw_len > CSI_PAYLOAD_MAX ? CSI_PAYLOAD_MAX : raw_len;

    static uint8_t packet[sizeof(csi_udp_header_t) + CSI_PAYLOAD_MAX];
    csi_udp_header_t *header = (csi_udp_header_t *)packet;
    memset(header, 0, sizeof(*header));
    memcpy(header->magic, "CSIU", 4);
    header->version = 1;
    header->type = 1;
    header->header_len = sizeof(*header);
    header->payload_len = payload_len;
    header->sequence = s_udp_sequence++;
    header->timestamp_us = item->rx_ctrl.timestamp;
    memcpy(header->source_mac, item->mac, sizeof(header->source_mac));
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
    header->data_type = 1;
#else
    header->data_type = 0;
#endif
    header->raw_len = raw_len;
    header->valid_len = payload_len;
    /* Diagnostics in the existing 42-byte CSIU header:
     *   rx_info    = capture channel << 8 | rx_ctrl.rate
     *   probe_seq8 = newest probe sequence the sink has delivered
     * The monitor needs the channel to reject off-channel captures (promiscuous
     * mode hears the sender on other channels during scans/roam) and the rate
     * to tell whether legacy and HT frames - which have different subcarrier
     * grids - are being mixed into one baseline. */
    header->rx_info = (uint16_t)(((uint16_t)item->rx_ctrl.channel << 8) |
                                 (uint16_t)item->rx_ctrl.rate);
    header->probe_seq8 = (uint8_t)(s_probe_last & 0xFFu);
    memcpy(packet + sizeof(*header), item->payload, payload_len);

    size_t packet_len = sizeof(*header) + payload_len;
    ssize_t sent = sendto(s_udp_socket, packet, packet_len, 0,
                      (const struct sockaddr *)&s_udp_destination,
                      sizeof(s_udp_destination));
    if (sent != (ssize_t)packet_len) {
        s_udp_sent_fail++;
        s_udp_last_errno = sent < 0 ? errno : EIO;
    } else {
        s_udp_sent_ok++;
    }
}

static void csi_print_stats(int64_t elapsed_us)
{
    static uint32_t previous_captured, previous_sent, previous_probes;
    uint32_t captured = s_csi_captured;
    uint32_t probes = s_probe_ok;
    double seconds = (double)elapsed_us / 1000000.0;
    double capture_hz = (double)(uint32_t)(captured - previous_captured) / seconds;
    double udp_hz = (double)(uint32_t)(s_udp_sent_ok - previous_sent) / seconds;
    double probe_hz = (double)(uint32_t)(probes - previous_probes) / seconds;
    previous_captured = captured;
    previous_sent = s_udp_sent_ok;
    previous_probes = probes;
    ESP_LOGI(TAG, "stats: capture_hz=%.1f udp_hz=%.1f probe_hz=%.1f udp_ok=%" PRIu32 " udp_fail=%" PRIu32
             " last_errno=%d queue_drop=%" PRIu32 " age_drop=%" PRIu32 " offline_drop=%" PRIu32
             " bad_word_drop=%" PRIu32 " probe_ok=%" PRIu32 " probe_gap=%" PRIu32
             " probe_last=%" PRIu32 " probe_ign=%" PRIu32 " chan=%" PRIu8 " fails=%" PRIu32 " filter=%s",
             capture_hz, udp_hz, probe_hz, s_udp_sent_ok, s_udp_sent_fail, s_udp_last_errno,
             s_csi_queue_drops, s_udp_aged, s_udp_offline, s_csi_dropped_invalid,
             probes, s_probe_gaps, s_probe_last, s_probe_mismatch,
             s_router_channel, s_sta_connect_fails, s_filter_ready ? "armed" : "DISABLED");
}

#if CONFIG_CSI_SERIAL_RAW
static void csi_print_csv(const csi_item_t *item, uint32_t rx_id, float compensate_gain,
                          uint8_t agc_gain, int8_t fft_gain)
{
    const wifi_pkt_rx_ctrl_t *rx_ctrl = &item->rx_ctrl;
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
    ets_printf("CSI_DATA,%d," MACSTR ",%d,%d,%d,%d,%d,%d,%d,%d,%d",
               rx_id, MAC2STR(item->mac), rx_ctrl->rssi, rx_ctrl->rate,
               rx_ctrl->noise_floor, fft_gain, agc_gain, rx_ctrl->channel,
               rx_ctrl->timestamp, rx_ctrl->sig_len, rx_ctrl->cur_bb_format);
#else
    ets_printf("CSI_DATA,%d," MACSTR ",%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
               rx_id, MAC2STR(item->mac), rx_ctrl->rssi, rx_ctrl->rate, rx_ctrl->sig_mode,
               rx_ctrl->mcs, rx_ctrl->cwb, rx_ctrl->smoothing, rx_ctrl->not_sounding,
               rx_ctrl->aggregation, rx_ctrl->stbc, rx_ctrl->fec_coding, rx_ctrl->sgi,
               rx_ctrl->noise_floor, rx_ctrl->ampdu_cnt, rx_ctrl->channel, rx_ctrl->secondary_channel,
               rx_ctrl->timestamp, rx_ctrl->ant, rx_ctrl->sig_len, rx_ctrl->sig_mode);
#endif
#if (CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61) && CSI_FORCE_LLTF
    int16_t csi = ((int16_t)(((((uint16_t)item->payload[1]) << 8) | item->payload[0]) << 4) >> 4);
    ets_printf(",%d,%d,\"[%d", (item->len - 2) / 2, (int)s_csi_dropped_invalid,
               (int16_t)(compensate_gain * csi));
    for (int i = 2; i < (item->len - 2); i += 2) {
        csi = ((int16_t)(((((uint16_t)item->payload[i + 1]) << 8) | item->payload[i]) << 4) >> 4);
        ets_printf(",%d", (int16_t)(compensate_gain * csi));
    }
#else
    ets_printf(",%d,%d,\"[%d", item->len, (int)s_csi_dropped_invalid,
               (int16_t)(compensate_gain * item->payload[0]));
    for (int i = 1; i < item->len; i++) {
        ets_printf(",%d", (int16_t)(compensate_gain * item->payload[i]));
    }
#endif
    ets_printf("]\"\n");
}

#endif

/* Send CSI before optional serial diagnostics, outside the CSI callback. */
static void csi_consumer_task(void *arg)
{
    csi_item_t item;
#if CONFIG_CSI_SERIAL_RAW || CONFIG_FORCE_GAIN
    uint32_t rx_count = 0;
#endif
    int64_t last_stats_us = esp_timer_get_time();

    while (1) {
        if (xQueueReceive(s_csi_queue, &item, pdMS_TO_TICKS(1000)) == pdTRUE) {
            csi_udp_send(&item);
#if CONFIG_CSI_SERIAL_RAW || CONFIG_FORCE_GAIN
            float compensate_gain = 1.0f;
            uint8_t agc_gain = 0;
            int8_t fft_gain = 0;
#if CONFIG_GAIN_CONTROL
            static uint8_t agc_gain_baseline = 0;
            static int8_t fft_gain_baseline = 0;
            esp_csi_gain_ctrl_get_rx_gain(&item.rx_ctrl, &agc_gain, &fft_gain);
            if (rx_count < 100) {
                esp_csi_gain_ctrl_record_rx_gain(agc_gain, fft_gain);
            } else if (rx_count == 100) {
                esp_csi_gain_ctrl_get_rx_gain_baseline(&agc_gain_baseline, &fft_gain_baseline);
#if CONFIG_FORCE_GAIN
                esp_csi_gain_ctrl_set_rx_force_gain(agc_gain_baseline, fft_gain_baseline);
                ESP_LOGD(TAG, "fft_force %d, agc_force %d", fft_gain_baseline, agc_gain_baseline);
#endif
            }
            esp_csi_gain_ctrl_get_gain_compensation(&compensate_gain, agc_gain, fft_gain);
#endif

#if CONFIG_CSI_SERIAL_RAW
            /* Sampled serial output: every 100th frame. */
            if ((rx_count % 100) == 0) {
                if (!rx_count) {
                    ESP_LOGI(TAG, "================ CSI RECV ================");
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
                    ets_printf("type,seq,mac,rssi,rate,noise_floor,fft_gain,agc_gain,channel,local_timestamp,sig_len,rx_format,len,bad_drop,data\n");
#else
                    ets_printf("type,id,mac,rssi,rate,sig_mode,mcs,bandwidth,smoothing,not_sounding,aggregation,stbc,fec_coding,sgi,noise_floor,ampdu_cnt,channel,secondary_channel,local_timestamp,ant,sig_len,rx_format,len,bad_drop,data\n");
#endif
                }
                csi_print_csv(&item, rx_count, compensate_gain, agc_gain, fft_gain);
            }
#endif
            rx_count++;
#endif
        }

        int64_t now = esp_timer_get_time();
        if (now - last_stats_us >= CSI_STATS_PERIOD_US) {
            csi_print_stats(now - last_stats_us);
            last_stats_us = now;
        }
    }
}

/* Runs in the high-priority Wi-Fi task: filter, memcpy -> queue, nothing else. */
static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    static const uint8_t zero_mac[6] = {0};

    if (!s_csi_queue || !info || !info->buf || info->len <= 0) {
        return;
    }
    /* Closed filter on purpose: an unset/invalid CONFIG_CSI_SENDER_MAC must not
     * turn into "publish every neighbouring station on the channel". */
    if (memcmp(s_send_sta_mac, zero_mac, sizeof(zero_mac)) == 0) {
        return;
    }
    if (memcmp(info->mac, s_send_sta_mac, sizeof(s_send_sta_mac)) != 0) {
        return;
    }
    /* Channel gating (restored): only frames captured while parked on the
     * router's primary channel are on-grid; drop off-channel captures that
     * promiscuous mode can pick up during targeted scans / roam. */
    uint8_t channel = s_router_channel;
    if (channel == 0 || info->rx_ctrl.channel != channel) {
        return;
    }
    /* Discard frames whose first CSI word is corrupted (flagged by HW);
     * counted so the drop stays visible in the periodic stats. */
    if (info->first_word_invalid) {
        s_csi_dropped_invalid++;
        return;
    }

    static csi_item_t item;
    item.queued_us = esp_timer_get_time();
    item.len = info->len > CSI_PAYLOAD_MAX ? CSI_PAYLOAD_MAX : (uint16_t)info->len;
    memcpy(item.mac, info->mac, sizeof(item.mac));
    memcpy(&item.rx_ctrl, &info->rx_ctrl, sizeof(item.rx_ctrl));
    memcpy(item.payload, info->buf, item.len);

    s_csi_captured++;
    if (xQueueSend(s_csi_queue, &item, 0) != pdTRUE) {
        s_csi_queue_drops++;
    }
}

static void wifi_csi_init()
{
    s_csi_queue = xQueueCreate(CSI_QUEUE_DEPTH, sizeof(csi_item_t));
    if (!s_csi_queue) {
        ESP_LOGE(TAG, "Failed to create CSI queue");
        abort();
    }
    BaseType_t task_ret = xTaskCreate(csi_consumer_task, "csi_proc", CSI_CONSUMER_STACK,
                                      NULL, CSI_CONSUMER_PRIO, NULL);
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create CSI consumer task");
        abort();
    }

    /* Promiscuous/sniffer mode is what makes CSI possible in pure-STA mode: a
     * station only receives frames sent by its own AP, so the sender board's
     * uplink frames would never reach the CSI callback otherwise. Those
     * uplink frames are exactly the path we want to sound (sender -> us), as
     * opposed to the router -> us downlink that a BSSID filter would give.
     * The MAC filter in wifi_csi_rx_cb() narrows it back to the sender. */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    /**< default config */
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
    wifi_csi_config_t csi_config = {
        .enable                   = true,
        .acquire_csi_legacy       = true,
        .acquire_csi_force_lltf   = CSI_FORCE_LLTF,
        .acquire_csi_ht20         = true,
        .acquire_csi_ht40         = true,
        .acquire_csi_vht          = false,
        .acquire_csi_su           = false,
        .acquire_csi_mu           = false,
        .acquire_csi_dcm          = false,
        .acquire_csi_beamformed   = false,
        .acquire_csi_he_stbc_mode = 2,
        .val_scale_cfg            = 0,
        .dump_ack_en              = false,
        .reserved                 = false
    };
#elif CONFIG_IDF_TARGET_ESP32C6
    wifi_csi_config_t csi_config = {
        .enable                 = true,
        .acquire_csi_legacy     = true,
        .acquire_csi_ht20       = true,
        .acquire_csi_ht40       = true,
        .acquire_csi_su         = true,
        .acquire_csi_mu         = true,
        .acquire_csi_dcm        = true,
        .acquire_csi_beamformed = true,
        .acquire_csi_he_stbc    = 2,
        .val_scale_cfg          = false,
        .dump_ack_en            = false,
        .reserved               = false
    };
#else
    wifi_csi_config_t csi_config = {
        .lltf_en           = true,
        .htltf_en          = true,
        .stbc_htltf2_en    = true,
        .ltf_merge_en      = true,
        .channel_filter_en = true,
        .manu_scale        = false,
        .shift             = false,
    };
#endif
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

void app_main()
{
    /**
     * @brief Initialize NVS
     */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_init());

    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(s_wifi_event_group ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                               wifi_event_handler, NULL));

    wifi_init();

    if (xTaskCreate(wifi_reconnect_task, "wifi_retry", 3072, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Wi-Fi reconnect task");
        abort();
    }

    /* Do NOT hard-block the CSI pipeline on public Wi-Fi: an initial
     * esp_wifi_connect() that dies in AUTH_EXPIRE never raises
     * STA_DISCONNECTED, so portMAX_DELAY here would leave the CSI queue,
     * consumer task and UDP socket uninitialized forever. Wait 30s for
     * optics, then start regardless; the reconnect task keeps retrying
     * and UDP flows as soon as GOT_IP arrives. */
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT,
                                           pdFALSE, pdFALSE, pdMS_TO_TICKS(30000));
    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "connected to public Wi-Fi SSID: %s",
                 CONFIG_CSI_PUBLIC_WIFI_SSID);
    } else {
        ESP_LOGW(TAG, "public Wi-Fi not up yet, CSI starts anyway (retry in background)");
    }
    ESP_ERROR_CHECK(csi_udp_init());

    /* Diagnostic witness for the probe stream. Failure here must not stop CSI:
     * the monitor still gets its samples, it just loses the ability to tell
     * "probe lost in the air" apart from "CSI dropped inside this board". */
    if (probe_sink_start() != ESP_OK) {
        ESP_LOGW(TAG, "probe sink not started - probe_gap counters stay at 0");
    }

    /* Sniffer topology: nothing associates with this board any more, so the
     * sender's address has to come from the build; the CSI callback drops
     * every other station on the channel. */
    if (!load_sender_mac()) {
        /* Abort rather than limp on: with the closed filter in wifi_csi_rx_cb()
         * a typo here means zero CSI, which reads as "the link is dead" on the
         * monitor side. A boot loop names the typo instead. */
        ESP_LOGE(TAG, "CONFIG_CSI_SENDER_MAC=\"%s\" is not AA:BB:CC:DD:EE:FF. "
                      "Set it to the sender's STA MAC (its boot log prints "
                      "\"mode : sta (aa:bb:cc:dd:ee:ff)\"), then rebuild.",
                 CONFIG_CSI_SENDER_MAC);
        abort();
    }
    s_filter_ready = true;
    ESP_LOGI(TAG, "CSI sniff filter: " MACSTR, MAC2STR(s_send_sta_mac));

    if (strcmp(CONFIG_CSI_UDP_TARGET_IP, "255.255.255.255") == 0) {
        ESP_LOGW(TAG, "UDP target is limited broadcast: a PC on the wired side of the "
                      "router will not receive it, the router rebroadcasts every frame at "
                      "the basic rate, and no hop is acknowledged. Set CONFIG_CSI_UDP_TARGET_IP "
                      "to the monitor's unicast IP.");
    }

    wifi_csi_init();
}
