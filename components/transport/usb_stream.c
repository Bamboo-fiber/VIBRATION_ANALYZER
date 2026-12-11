#include "usb_stream.h"
#include "data_pipeline.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "usb_stream";
static volatile bool s_enabled = false;

#define USB_CHUNK_BYTES  2048
#define USB_FLUSH_US     20000

static void usb_stream_task(void *arg)
{
    RingbufHandle_t rb = data_pipeline_get_usb_rb();
    uint8_t *acc = malloc(USB_CHUNK_BYTES);
    size_t acc_len = 0;
    int64_t last_flush_us = esp_timer_get_time();

    ESP_LOGI(TAG, "USB stream task started on Core %d", xPortGetCoreID());

    while (1) {
        size_t space = acc ? (USB_CHUNK_BYTES - acc_len) : 512;
        if (space == 0) {
            space = USB_CHUNK_BYTES;
        }
        size_t item_size = 0;
        uint8_t *data = (uint8_t *)xRingbufferReceiveUpTo(rb, &item_size, pdMS_TO_TICKS(20), space);
        if (data && item_size > 0) {
            if (s_enabled && acc && acc_len + item_size <= USB_CHUNK_BYTES) {
                memcpy(acc + acc_len, data, item_size);
                acc_len += item_size;
            } else if (s_enabled) {
                fwrite(data, 1, item_size, stdout);
                fflush(stdout);
            }
            vRingbufferReturnItem(rb, data);
        }

        int64_t now = esp_timer_get_time();
        if (acc && acc_len > 0 &&
            (acc_len >= USB_CHUNK_BYTES || (now - last_flush_us) >= USB_FLUSH_US)) {
            fwrite(acc, 1, acc_len, stdout);
            fflush(stdout);
            acc_len = 0;
            last_flush_us = now;
        }
    }
}

esp_err_t usb_stream_start(bool default_enable)
{
    s_enabled = default_enable;
    data_pipeline_set_usb_stream(default_enable);

    BaseType_t ok = xTaskCreatePinnedToCore(
        usb_stream_task, "usb_stream", 4096, NULL, 5, NULL, 0);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void usb_stream_set_enable(bool enable)
{
    s_enabled = enable;
    data_pipeline_set_usb_stream(enable);
}

bool usb_stream_is_enabled(void)
{
    return s_enabled;
}
