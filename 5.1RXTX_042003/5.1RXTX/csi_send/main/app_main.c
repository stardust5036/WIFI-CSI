/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <errno.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

/* Network both boards join; the receiver sniffs this station's uplink
 * frames on the same channel (see csi_recv). */

#define CONFIG_SEND_FREQUENCY     100

/* CSI probe traffic: a plain UDP datagram is enough to make the receiver's
 * radio produce a CSI report for every one of these frames. */
#define CONFIG_SEND_PORT          5006
#define CONFIG_SEND_PAYLOAD_LEN   32

#if CONFIG_SEND_FREQUENCY < 1 || CONFIG_SEND_FREQUENCY > 1000
#error "CONFIG_SEND_FREQUENCY must be between 1 and 1000 Hz"
#endif

#define CSI_TX_TASK_PRIO          6
#define CSI_TX_TASK_STACK         3072
#define CSI_TX_STATS_PERIOD_US    5000000LL

#define CSI_LINK_TASK_PRIO        5
#define CSI_LINK_TASK_STACK       3072

#define WIFI_CONNECTED_BIT        BIT0
#define STA_RECONNECT_BIT         BIT1
#define LINK_UP_BIT               BIT2

/* Reconnect backoff: never call esp_wifi_connect() straight from the event
 * callback. During an AP-side flap the old code re-issued a connect every
 * ~20 ms (30+ times in 5 s), which only deepens the AP-side stall. */
#define CSI_LINK_BACKOFF_MIN_MS   200
#define CSI_LINK_BACKOFF_MAX_MS   2000

static const char *TAG = "csi_send";
static EventGroupHandle_t s_wifi_event_group;
static _Atomic uint32_t s_ip_generation;

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *disc = (wifi_event_sta_disconnected_t *)event_data;
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | LINK_UP_BIT);
        xEventGroupSetBits(s_wifi_event_group, STA_RECONNECT_BIT);
        ESP_LOGW(TAG, "Disconnected from CSI AP (reason %d), scheduling reconnect", disc->reason);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_LOST_IP) {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | LINK_UP_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        s_ip_generation++;
        xEventGroupClearBits(s_wifi_event_group, STA_RECONNECT_BIT);
        xEventGroupSetBits(s_wifi_event_group, LINK_UP_BIT);
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/* Reconnects the STA with bounded exponential backoff, outside the event loop.
 * Consumes STA_RECONNECT_BIT (link lost) and LINK_UP_BIT (link restored); a
 * 10 s timeout doubles as a watchdog for silently failed connect attempts. */
static void csi_link_task(void *arg)
{
    uint32_t backoff_ms = CSI_LINK_BACKOFF_MIN_MS;
    uint32_t attempts = 0;

    while (1) {
        EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                              STA_RECONNECT_BIT | LINK_UP_BIT,
                                              pdTRUE, pdFALSE, pdMS_TO_TICKS(10000));
        if (bits & LINK_UP_BIT) {
            if (attempts > 0) {
                ESP_LOGI(TAG, "link restored after %" PRIu32 " reconnect attempt(s)", attempts);
            }
            backoff_ms = CSI_LINK_BACKOFF_MIN_MS;
            attempts = 0;
            continue;
        }

        int want_connect = (bits & STA_RECONNECT_BIT) != 0;
        if (!want_connect) {
            /* 10 s watchdog expiry: only force a reconnect if not associated */
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                continue;
            }
            ESP_LOGW(TAG, "link watchdog: not associated, forcing reconnect");
            want_connect = 1;
        }

        vTaskDelay(pdMS_TO_TICKS(backoff_ms));
        if (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) {
            continue;
        }
        backoff_ms = backoff_ms * 2 > CSI_LINK_BACKOFF_MAX_MS ? CSI_LINK_BACKOFF_MAX_MS
                                                             : backoff_ms * 2;
        attempts++;
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "reconnect request failed: %s", esp_err_to_name(err));
        }
    }
}

static void wifi_init(void)
{
    if (strlen(CONFIG_CSI_WIFI_SSID) == 0) {
        ESP_LOGE(TAG, "CONFIG_CSI_WIFI_SSID is empty! Set it in menuconfig (CSI Send Configuration) or sdkconfig, then rebuild.");
        abort();
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    if (!esp_netif_create_default_wifi_sta()) {
        ESP_LOGE(TAG, "cannot initialize the CSI station netif");
        abort();
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    /* WIFI_EVENT / IP_EVENT bases only exist after esp_netif_init/esp_wifi_init,
     * so handlers must be registered here, before esp_wifi_start(). */
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                               wifi_event_handler, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    wifi_config_t wifi_config = {0};
    size_t ssid_len = strlen(CONFIG_CSI_WIFI_SSID);
    size_t password_len = strlen(CONFIG_CSI_WIFI_PASSWORD);
    if (ssid_len > sizeof(wifi_config.sta.ssid) || password_len > sizeof(wifi_config.sta.password)) {
        ESP_LOGE(TAG, "invalid CSI station SSID or password length");
        abort();
    }
    memcpy(wifi_config.sta.ssid, CONFIG_CSI_WIFI_SSID, ssid_len);
    memcpy(wifi_config.sta.password, CONFIG_CSI_WIFI_PASSWORD, password_len);

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Configure bandwidth before requesting association. Pinning HT20
     * keeps the subcarrier count - and therefore the receiver's CSI frame
     * length - constant, and halves the 2.4 GHz occupancy of the probe
     * stimulus. The router still wins if it insists on HT40. */
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "initial connect failed: %s", esp_err_to_name(err));
        xEventGroupSetBits(s_wifi_event_group, STA_RECONNECT_BIT);
    }
}

/* ------------------------------------------------------------------ *
 * CSI probe transmitter                                              *
 *                                                                    *
 * esp_ping cannot be used as a CSI stimulus: the ping session runs   *
 * send -> blocking recv(timeout_ms, default 1000 ms) -> delay        *
 * serially (lwip/apps/ping/ping_sock.c), so a single lost reply      *
 * stalls the whole loop for a full second and the real rate collapses *
 * from the nominal 100 Hz to ~1 Hz. Instead we free-run a UDP probe  *
 * on an absolute tick deadline; nothing waits for a round trip.      *
 * ------------------------------------------------------------------ */

typedef struct __attribute__((packed)) {
    char     magic[4];        /* "CSIS" */
    uint32_t seq;
    uint32_t timestamp_us;
    uint16_t freq_hz;
    uint16_t payload_len;
} csi_probe_t;

#define CSI_PROBE_LEN   (sizeof(csi_probe_t) + CONFIG_SEND_PAYLOAD_LEN)

static int                s_tx_sock = -1;
static struct sockaddr_in s_tx_dst;
static esp_ip4_addr_t     s_tx_dst_ip;
static uint32_t           s_tx_sent = 0;
static uint32_t           s_tx_fail = 0;
static int                s_tx_last_errno = 0;

static bool s_tx_unicast = false;
static esp_netif_t *s_sta_netif;

static uint32_t broadcast_destination(const esp_netif_ip_info_t *local)
{
    uint32_t ip = ip4_addr_get_u32(&local->ip);
    uint32_t mask = ip4_addr_get_u32(&local->netmask);
    return mask ? (ip | ~mask) : htonl(INADDR_BROADCAST);
}

static void csi_tx_task(void *arg)
{
    const TickType_t period = (TickType_t)((uintptr_t)arg);
    uint8_t buf[CSI_PROBE_LEN];
    csi_probe_t *probe = (csi_probe_t *)buf;

    memset(buf, 0, sizeof(buf));
    memcpy(probe->magic, "CSIS", sizeof(probe->magic));
    probe->freq_hz = CONFIG_SEND_FREQUENCY;
    probe->payload_len = CONFIG_SEND_PAYLOAD_LEN;

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t seq = 0;
    uint32_t sent_window = 0, fail_window = 0;
    int64_t last_stats_us = esp_timer_get_time();
    uint32_t ip_generation = UINT32_MAX;

    while (1) {
        EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT,
                                              pdFALSE, pdTRUE, pdMS_TO_TICKS(500));
        if (!(bits & WIFI_CONNECTED_BIT)) {
            last_wake = xTaskGetTickCount();
            continue;
        }
        uint32_t generation = s_ip_generation;
        if (!s_tx_unicast && generation != ip_generation) {
            esp_netif_ip_info_t local;
            if (esp_netif_get_ip_info(s_sta_netif, &local) != ESP_OK
                || ip4_addr_get_u32(&local.ip) == 0) {
                vTaskDelay(pdMS_TO_TICKS(100));
                last_wake = xTaskGetTickCount();
                continue;
            }
            s_tx_dst.sin_addr.s_addr = broadcast_destination(&local);
            ip_generation = generation;
        }

        probe->seq = ++seq;
        probe->timestamp_us = (uint32_t)esp_timer_get_time();

        ssize_t sent = sendto(s_tx_sock, buf, sizeof(buf), 0,
                              (const struct sockaddr *)&s_tx_dst, sizeof(s_tx_dst));
        if (sent != (ssize_t)sizeof(buf)) {
            /* Typical while the link is flapping: netif down / no route. */
            s_tx_fail++;
            fail_window++;
            s_tx_last_errno = sent < 0 ? errno : EIO;
        } else {
            s_tx_sent++;
            sent_window++;
        }

        int64_t now = esp_timer_get_time();
        if (now - last_stats_us >= CSI_TX_STATS_PERIOD_US) {
            double seconds = (double)(now - last_stats_us) / 1000000.0;
            ESP_LOGI(TAG, "tx stats: sent=%" PRIu32 " fail=%" PRIu32
                     " sent_hz=%.1f fail_hz=%.1f target=%d last_errno=%d",
                     s_tx_sent, s_tx_fail, (double)sent_window / seconds,
                     (double)fail_window / seconds,
                     CONFIG_SEND_FREQUENCY, s_tx_last_errno);
            last_stats_us = now;
            sent_window = 0;
            fail_window = 0;
        }

        TickType_t now_ticks = xTaskGetTickCount();
        if ((TickType_t)(now_ticks - last_wake) >= period) {
            // Do not transmit a burst of expired probe deadlines.
            last_wake = now_ticks;
        }
        vTaskDelayUntil(&last_wake, period);
    }
}

static esp_err_t csi_tx_start(const esp_netif_ip_info_t *local_ip)
{
    uint32_t dst_u = broadcast_destination(local_ip);
    if (CONFIG_CSI_SEND_TARGET_IP[0] != '\0') {
        struct in_addr target;
        if (inet_pton(AF_INET, CONFIG_CSI_SEND_TARGET_IP, &target) != 1
            || target.s_addr == htonl(INADDR_ANY) || target.s_addr == htonl(INADDR_BROADCAST)
            || (ntohl(target.s_addr) >> 28) == 0xe) {
            ESP_LOGE(TAG, "CSI probe target must be a unicast IPv4 address");
            return ESP_ERR_INVALID_ARG;
        }
        dst_u = target.s_addr;
        s_tx_unicast = true;
    }

    s_tx_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_tx_sock < 0) {
        ESP_LOGE(TAG, "Failed to create CSI probe socket, errno=%d", errno);
        return ESP_FAIL;
    }
    if (!s_tx_unicast) {
        int broadcast = 1;
        if (setsockopt(s_tx_sock, SOL_SOCKET, SO_BROADCAST,
                       &broadcast, sizeof(broadcast)) != 0) {
            ESP_LOGW(TAG, "SO_BROADCAST rejected, errno=%d", errno);
            close(s_tx_sock);
            s_tx_sock = -1;
            return ESP_FAIL;
        }
    }

    memset(&s_tx_dst, 0, sizeof(s_tx_dst));
    s_tx_dst.sin_family = AF_INET;
    s_tx_dst.sin_port = htons(CONFIG_SEND_PORT);
    s_tx_dst.sin_addr.s_addr = dst_u;
    s_tx_dst_ip.addr = dst_u;

    /* Absolute tick deadline: with CONFIG_FREERTOS_HZ=1000 the achievable
     * periods are 1000/n Hz, so report both nominal and quantised rate. */
    uint32_t period_ms = (1000 + CONFIG_SEND_FREQUENCY / 2) / CONFIG_SEND_FREQUENCY;
    if (period_ms == 0) {
        period_ms = 1;
    }
    TickType_t period = pdMS_TO_TICKS(period_ms);
    if (period == 0) {
        period = 1;
    }

    if (xTaskCreate(csi_tx_task, "csi_tx", CSI_TX_TASK_STACK,
                    (void *)((uintptr_t)period), CSI_TX_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create CSI probe task");
        close(s_tx_sock);
        s_tx_sock = -1;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "CSI probe -> " IPSTR ":%d (target %d Hz, grid %.1f Hz, %s)",
             IP2STR(&s_tx_dst_ip), CONFIG_SEND_PORT, CONFIG_SEND_FREQUENCY,
             (double)configTICK_RATE_HZ / period,
             s_tx_unicast ? "unicast" : "broadcast");
    return ESP_OK;
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(ret);

    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(s_wifi_event_group ? ESP_OK : ESP_ERR_NO_MEM);
    wifi_init();

    ESP_ERROR_CHECK(xTaskCreate(csi_link_task, "csi_link", CSI_LINK_TASK_STACK,
                                NULL, CSI_LINK_TASK_PRIO, NULL) == pdPASS ? ESP_OK
                                                                         : ESP_ERR_NO_MEM);

    s_sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    ESP_ERROR_CHECK(s_sta_netif ? ESP_OK : ESP_ERR_NOT_FOUND);
    esp_netif_ip_info_t local_ip;
    while (1) {
        xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT,
                            pdFALSE, pdTRUE, portMAX_DELAY);
        if (esp_netif_get_ip_info(s_sta_netif, &local_ip) == ESP_OK
            && ip4_addr_get_u32(&local_ip.ip) != 0) {
            esp_err_t err = csi_tx_start(&local_ip);
            if (err == ESP_OK) {
                break;
            }
            if (err == ESP_ERR_INVALID_ARG) {
                return;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGI(TAG, "================ CSI SEND ================");

    uint8_t own_mac[6] = {0};
    esp_read_mac(own_mac, ESP_MAC_WIFI_STA);

    ESP_LOGI(TAG, "Connected to %s, broadcasting CSI probes at %d Hz (ip " IPSTR
             " mask " IPSTR " gw " IPSTR ")",
             CONFIG_CSI_WIFI_SSID, CONFIG_SEND_FREQUENCY, IP2STR(&local_ip.ip),
             IP2STR(&local_ip.netmask), IP2STR(&local_ip.gw));
    ESP_LOGI(TAG, "set this on csi_recv: CONFIG_CSI_SENDER_MAC=\"%02X:%02X:%02X:%02X:%02X:%02X\"",
             own_mac[0], own_mac[1], own_mac[2], own_mac[3], own_mac[4], own_mac[5]);
    if (!s_tx_unicast) {
        ESP_LOGW(TAG, "broadcast probe delivery depends on AP forwarding. "
                      "Set CONFIG_CSI_SEND_TARGET_IP to the csi_recv board's IP "
                      "(see its \"probe sink listening on :5006\" line).");
    }
}
