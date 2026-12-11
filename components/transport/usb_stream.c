#include "usb_stream.h"
#include "data_pipeline.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_log.h"

static const char *TAG = "usb_stream";
static volatile bool s_enabled = false;

#define USB_CHUNK_BYTES  2048

static void usb_stream_task(void *arg)
{
    RingbufHandle_t rb = data_pipeline_get_usb_rb();
    ESP_LOGI(TAG, "USB stream task started on Core %d", xPortGetCoreID());

    while (1) {
        size_t item_size = 0;
        /* Each ring item is already one compact packet (<= 2 KB). */
        uint8_t *data = (uint8_t *)xRingbufferReceiveUpTo(
            rb, &item_size, pdMS_TO_TICKS(20), USB_CHUNK_BYTES);
        if (data && item_size > 0) {
            if (s_enabled) {
                fwrite(data, 1, item_size, stdout);
                fflush(stdout);
            }
            vRingbufferReturnItem(rb, data);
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
