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

static EventGroupHandle_t s_wifi_ev = NULL;
static volatile bool s_wifi_connected = false;
static volatile bool s_stream_enabled = false;
static char s_target_ip[64] = {0};
static uint16_t s_target_port = 5005;
static uint16_t s_batch_frames = 20;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_wifi_connected = false;
        xEventGroupClearBits(s_wifi_ev, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG, "Wi-Fi disconnected, reconnecting...");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_wifi_connected = true;
        xEventGroupSetBits(s_wifi_ev, WIFI_CONNECTED_BIT);
    }
}

static void wifi_udp_task(void *arg)
{
    RingbufHandle_t rb = data_pipeline_get_wifi_rb();
    const size_t batch_bytes = (size_t)s_batch_frames * sizeof(imu_frame_t);
    uint8_t *tx_buf = malloc(batch_bytes);
    if (!tx_buf) {
        ESP_LOGE(TAG, "Failed to allocate UDP batch buffer");
        vTaskDelete(NULL);
        return;
    }

    int sock = -1;
    struct sockaddr_in dest = {0};
    dest.sin_family = AF_INET;
    dest.sin_port = htons(s_target_port);
    inet_pton(AF_INET, s_target_ip, &dest.sin_addr);

    size_t acc_len = 0;

    ESP_LOGI(TAG, "Wi-Fi UDP task started on Core %d -> %s:%u (batch=%u frames)",
             xPortGetCoreID(), s_target_ip, s_target_port, s_batch_frames);

    while (1) {
        if (!s_wifi_connected) {
            if (sock >= 0) {
                close(sock);
                sock = -1;
            }
            xEventGroupWaitBits(s_wifi_ev, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(500));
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

esp_err_t wifi_udp_init_and_start(const wifi_udp_config_t *cfg)
{
    if (!cfg || !cfg->ssid || !cfg->target_ip) {
        return ESP_ERR_INVALID_ARG;
    }

    strncpy(s_target_ip, cfg->target_ip, sizeof(s_target_ip) - 1);
    s_target_port = cfg->target_port;
    s_batch_frames = cfg->batch_frames ? cfg->batch_frames : 20;

    s_wifi_ev = xEventGroupCreate();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t sta_cfg = {0};
    strncpy((char *)sta_cfg.sta.ssid, cfg->ssid, sizeof(sta_cfg.sta.ssid) - 1);
    if (cfg->password) {
        strncpy((char *)sta_cfg.sta.password, cfg->password, sizeof(sta_cfg.sta.password) - 1);
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    s_stream_enabled = true;
    data_pipeline_set_wifi_stream(true);

    BaseType_t ok = xTaskCreatePinnedToCore(
        wifi_udp_task, "wifi_udp", 4096, NULL, 5, NULL, 0);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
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
