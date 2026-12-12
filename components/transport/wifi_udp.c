#include "wifi_udp.h"
#include "data_pipeline.h"
#include "imu_packet.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/ringbuf.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"

static const char *TAG = "wifi_udp";

#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_IDLE_BIT       BIT1
#define UDP_MAX_BATCH       40

static EventGroupHandle_t s_wifi_ev = NULL;
static volatile bool s_wifi_connected = false;
static volatile bool s_stream_enabled = false;
static volatile bool s_initialized = false;
static volatile uint8_t s_cfg_gen = 0;
/* Set while we deliberately disconnect to change credentials; stops the
 * handler from firing an immediate reconnect mid-reconfiguration. */
static volatile bool s_reconfiguring = false;

static char s_ssid[32] = {0};
static char s_password[64] = {0};
static char s_target_ip[64] = {0};
static uint16_t s_target_port = 5005;
static uint16_t s_batch_frames = 20;
static bool s_wifi_started = false;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_wifi_connected = false;
        if (s_wifi_ev) {
            xEventGroupClearBits(s_wifi_ev, WIFI_CONNECTED_BIT);
            xEventGroupSetBits(s_wifi_ev, WIFI_IDLE_BIT);
        }
        if (s_reconfiguring) {
            /* We are mid credential change; do not reconnect here. */
            return;
        }
        ESP_LOGW(TAG, "Wi-Fi disconnected, reconnecting...");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_wifi_connected = true;
        if (s_wifi_ev) xEventGroupSetBits(s_wifi_ev, WIFI_CONNECTED_BIT);
    }
}

static void wifi_udp_task(void *arg)
{
    RingbufHandle_t rb = data_pipeline_get_wifi_rb();
    uint8_t *tx_buf = malloc((size_t)UDP_MAX_BATCH * sizeof(imu_frame_t));
    if (!tx_buf) {
        ESP_LOGE(TAG, "Failed to allocate UDP batch buffer");
        vTaskDelete(NULL);
        return;
    }

    int sock = -1;
    struct sockaddr_in dest = {0};
    uint8_t seen_gen = 0;
    size_t batch_bytes = 0;
    size_t acc_len = 0;

    while (1) {
        /* Pick up runtime config changes without a rebuild. */
        if (seen_gen != s_cfg_gen) {
            seen_gen = s_cfg_gen;
            batch_bytes = (size_t)s_batch_frames * sizeof(imu_frame_t);
            memset(&dest, 0, sizeof(dest));
            dest.sin_family = AF_INET;
            dest.sin_port = htons(s_target_port);
            inet_pton(AF_INET, s_target_ip, &dest.sin_addr);
            ESP_LOGI(TAG, "config -> %s:%u (batch=%u)",
                     s_target_ip, s_target_port, s_batch_frames);
        }

        if (!s_wifi_connected) {
            if (sock >= 0) {
                close(sock);
                sock = -1;
            }
            if (s_wifi_ev) {
                xEventGroupWaitBits(s_wifi_ev, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE,
                                    pdMS_TO_TICKS(500));
            } else {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            continue;
        }

        if (sock < 0) {
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
            if (sock < 0) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
        }

        size_t item_size = 0;
        size_t need = batch_bytes - acc_len;
        uint8_t *data = (uint8_t *)xRingbufferReceiveUpTo(rb, &item_size, pdMS_TO_TICKS(50), need);
        if (data && item_size > 0) {
            memcpy(tx_buf + acc_len, data, item_size);
            acc_len += item_size;
            vRingbufferReturnItem(rb, data);

            if (acc_len >= batch_bytes) {
                if (s_stream_enabled) {
                    sendto(sock, tx_buf, acc_len, 0, (struct sockaddr *)&dest, sizeof(dest));
                }
                acc_len = 0;
            }
        } else if (acc_len > 0 && s_stream_enabled) {
            /* Flush partial batch on timeout */
            sendto(sock, tx_buf, acc_len, 0, (struct sockaddr *)&dest, sizeof(dest));
            acc_len = 0;
        }
    }
}

esp_err_t wifi_udp_apply_config(const wifi_udp_config_t *cfg)
{
    if (!cfg || !cfg->ssid || !cfg->target_ip) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t port = cfg->target_port ? cfg->target_port : 5005;
    uint16_t batch = cfg->batch_frames ? cfg->batch_frames : 20;
    if (batch > UDP_MAX_BATCH) batch = UDP_MAX_BATCH;

    /* Detect credential changes BEFORE overwriting the stored values. Target
     * IP/port/batch are consumed by the TX task via s_cfg_gen and never touch
     * the Wi-Fi driver, so they can be pushed safely at any time. */
    const char *new_pass = cfg->password ? cfg->password : "";
    bool creds_changed = (strcmp(s_ssid, cfg->ssid) != 0) ||
                         (strcmp(s_password, new_pass) != 0);

    strncpy(s_ssid, cfg->ssid, sizeof(s_ssid) - 1);
    s_ssid[sizeof(s_ssid) - 1] = '\0';
    strncpy(s_password, new_pass, sizeof(s_password) - 1);
    s_password[sizeof(s_password) - 1] = '\0';
    strncpy(s_target_ip, cfg->target_ip, sizeof(s_target_ip) - 1);
    s_target_ip[sizeof(s_target_ip) - 1] = '\0';
    s_target_port = port;
    s_batch_frames = batch;
    s_cfg_gen++;

    if (!s_initialized) {
        s_wifi_ev = xEventGroupCreate();
        if (!s_wifi_ev) return ESP_ERR_NO_MEM;
        esp_netif_create_default_wifi_sta();

        wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t ret = esp_wifi_init(&wifi_cfg);
        if (ret != ESP_OK) return ret;

        ret = esp_event_handler_instance_register(
            WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
        if (ret != ESP_OK) return ret;
        ret = esp_event_handler_instance_register(
            IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);
        if (ret != ESP_OK) return ret;

        BaseType_t ok = xTaskCreatePinnedToCore(
            wifi_udp_task, "wifi_udp", 4096, NULL, 5, NULL, 0);
        if (ok != pdPASS) return ESP_ERR_NO_MEM;

        s_initialized = true;
    }

    if (!s_wifi_started) {
        /* First time: configure STA and start. esp_wifi_set_config is only
         * legal before/while idle, which is guaranteed on the first call. */
        wifi_config_t sta_cfg = {0};
        strncpy((char *)sta_cfg.sta.ssid, s_ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, s_password, sizeof(sta_cfg.sta.password) - 1);
        esp_err_t ret = esp_wifi_set_mode(WIFI_MODE_STA);
        if (ret != ESP_OK) return ret;
        ret = esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        if (ret != ESP_OK) return ret;
        ret = esp_wifi_start();
        if (ret != ESP_OK) return ret;
        s_wifi_started = true;
    } else if (creds_changed) {
        /* Credentials changed while Wi-Fi is already running: we MUST wait for
         * the driver to leave CONNECTING before calling set_config, otherwise
         * it returns ESP_ERR_WIFI_STATE (the exact error seen in the field). */
        s_reconfiguring = true;
        esp_wifi_disconnect();
        if (s_wifi_ev) {
            xEventGroupWaitBits(s_wifi_ev, WIFI_IDLE_BIT, pdTRUE, pdFALSE,
                                pdMS_TO_TICKS(2000));
        }
        wifi_config_t sta_cfg = {0};
        strncpy((char *)sta_cfg.sta.ssid, s_ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, s_password, sizeof(sta_cfg.sta.password) - 1);
        esp_err_t ret = esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        s_reconfiguring = false;
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "set_config after reconnect failed: %s", esp_err_to_name(ret));
            return ret;
        }
        esp_wifi_connect();
    }
    /* Else: only destination / batch changed. TX task already picked it up
     * through s_cfg_gen; no Wi-Fi driver call at all. */

    ESP_LOGI(TAG, "runtime config applied -> %s:%u (batch=%u, ssid=%s)",
             s_target_ip, s_target_port, s_batch_frames, s_ssid);
    return ESP_OK;
}

esp_err_t wifi_udp_init_and_start(const wifi_udp_config_t *cfg)
{
    esp_err_t ret = wifi_udp_apply_config(cfg);
    if (ret == ESP_OK) {
        s_stream_enabled = true;
        data_pipeline_set_wifi_stream(true);
    }
    return ret;
}

void wifi_udp_set_enable(bool enable)
{
    s_stream_enabled = enable;
    data_pipeline_set_wifi_stream(enable);
}

bool wifi_udp_is_connected(void)
{
    return s_wifi_connected;
}

void wifi_udp_get_config(wifi_udp_config_t *out)
{
    if (!out) return;
    out->ssid = s_ssid;
    out->password = s_password;
    out->target_ip = s_target_ip;
    out->target_port = s_target_port;
    out->batch_frames = s_batch_frames;
}
