#include "data_pipeline.h"

#include <string.h>
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "data_pipeline";

#define RB_USB_SIZE      (128 * 1024) /* ~1.6 s of 12-byte samples at 6664 Hz */
#define RB_WIFI_SIZE     (32 * 512)    /* 512 frames */
#define RB_STORAGE_SIZE  (32 * 1024)   /* 1024 frames = 32 KB buffer for Flash writes */
#define FIFO_BATCH       128
#define USB_PKT_MAX      2048
#define USB_MAX_SAMPLES  ((USB_PKT_MAX - IMU_USB_HDR_SIZE) / IMU_USB_SAMPLE_BYTES)
#define USB_BATCH_US     20000

static lsm6ds_handle_t s_imu = NULL;
static volatile uint16_t s_odr_hz = 416;
static bool s_use_drdy = true;
static TaskHandle_t s_acq_task = NULL;
/* Set while the sensor is being reconfigured; the acquisition task parks until
 * it clears, so it never reads a sample that straddles two configurations. */
static volatile bool s_reconfig = false;

static RingbufHandle_t s_rb_usb = NULL;
static RingbufHandle_t s_rb_wifi = NULL;
static RingbufHandle_t s_rb_storage = NULL;

static volatile bool s_usb_en = false;
static volatile bool s_wifi_en = false;
static volatile bool s_storage_en = false;

static volatile uint32_t s_total_samples = 0;
static volatile uint32_t s_usb_drops = 0;
static volatile uint32_t s_wifi_drops = 0;
static volatile uint32_t s_storage_drops = 0;

static void IRAM_ATTR drdy_isr_cb(void *arg)
{
    BaseType_t hp_woken = pdFALSE;
    if (s_acq_task) {
        vTaskNotifyGiveFromISR(s_acq_task, &hp_woken);
        if (hp_woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

static uint16_t s_seq = 0;
static uint8_t s_usb_pkt[USB_PKT_MAX];
static uint16_t s_usb_count = 0;
static uint64_t s_usb_t0 = 0;
static uint32_t s_usb_period = 0;
static int64_t s_usb_arm_us = 0;
static lsm6ds_raw_data_t s_fifo_batch[FIFO_BATCH];

static void usb_flush(void)
{
    if (s_usb_count == 0 || !s_rb_usb) {
        s_usb_count = 0;
        return;
    }

    imu_usb_hdr_t hdr = {
        .magic = { IMU_USB_MAGIC_0, IMU_USB_MAGIC_1 },
        .count = s_usb_count,
        .t0_us = s_usb_t0,
        .period_us = s_usb_period,
    };
    memcpy(s_usb_pkt, &hdr, sizeof(hdr));
    size_t len = sizeof(hdr) + (size_t)s_usb_count * IMU_USB_SAMPLE_BYTES;
    if (xRingbufferSend(s_rb_usb, s_usb_pkt, len, 0) != pdTRUE) {
        s_usb_drops += s_usb_count;
    }
    s_usb_count = 0;
}

static void usb_push(const lsm6ds_raw_data_t *raw, uint64_t timestamp_us, uint32_t period_us)
{
    if (!s_usb_en || !s_rb_usb) {
        s_usb_count = 0;
        return;
    }
    if (s_usb_count == 0) {
        s_usb_t0 = timestamp_us;
        s_usb_period = period_us;
        s_usb_arm_us = esp_timer_get_time();
    }

    uint8_t *dst = s_usb_pkt + IMU_USB_HDR_SIZE + (size_t)s_usb_count * IMU_USB_SAMPLE_BYTES;
    memcpy(dst, raw->gyro, sizeof(raw->gyro));
    memcpy(dst + sizeof(raw->gyro), raw->accel, sizeof(raw->accel));
    s_usb_count++;

    int64_t now = esp_timer_get_time();
    if (s_usb_count >= USB_MAX_SAMPLES || (now - s_usb_arm_us) >= USB_BATCH_US) {
        usb_flush();
    }
}

static void publish_local_frame(const lsm6ds_raw_data_t *raw, uint64_t timestamp_us, bool drdy_mode)
{
    if (!(s_wifi_en && s_rb_wifi) && !(s_storage_en && s_rb_storage)) {
        return;
    }

    imu_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.magic[0] = IMU_FRAME_MAGIC_0;
    frame.magic[1] = IMU_FRAME_MAGIC_1;
    frame.seq = s_seq++;
    frame.timestamp_us = timestamp_us;
    memcpy(frame.gyro, raw->gyro, sizeof(frame.gyro));
    memcpy(frame.accel, raw->accel, sizeof(frame.accel));
    frame.flags = (drdy_mode ? IMU_FLAG_DRDY_MODE : 0) |
                  (s_storage_en ? IMU_FLAG_RECORDING : 0);
    frame.crc16 = imu_crc16_ccitt((const uint8_t *)&frame, offsetof(imu_frame_t, crc16));

    if (s_wifi_en && s_rb_wifi) {
        if (xRingbufferSend(s_rb_wifi, &frame, sizeof(frame), 0) != pdTRUE) {
            s_wifi_drops++;
        }
    }
    if (s_storage_en && s_rb_storage) {
        if (xRingbufferSend(s_rb_storage, &frame, sizeof(frame), 0) != pdTRUE) {
            s_storage_drops++;
        }
    }
}

static void publish_sample(const lsm6ds_raw_data_t *raw, uint64_t timestamp_us,
                           bool drdy_mode, uint32_t period_us)
{
    s_total_samples++;
    usb_push(raw, timestamp_us, period_us);
    publish_local_frame(raw, timestamp_us, drdy_mode);
}

static void imu_acq_task(void *arg)
{
    const bool use_fifo = !s_use_drdy && lsm6ds_fifo_is_enabled(s_imu);

    ESP_LOGI(TAG, "Acquisition task started on Core %d (mode=%s)",
             xPortGetCoreID(), s_use_drdy ? "DRDY_INT" : (use_fifo ? "FIFO_POLL" : "POLL"));

    while (1) {
        /* Reconfiguration in progress: drop whatever was half-assembled and
         * wait. The new ODR / range takes effect on the next iteration. */
        if (s_reconfig) {
            s_usb_count = 0;
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        /* ODR can change at runtime, so both values are re-read every loop. */
        const uint16_t odr_hz = s_odr_hz ? s_odr_hz : 416;
        const uint32_t period_us = 1000000u / odr_hz;
        TickType_t poll_ticks = pdMS_TO_TICKS(1000 / odr_hz);
        if (poll_ticks == 0) {
            poll_ticks = 1;
        }

        if (use_fifo) {
            int n = lsm6ds_fifo_read(s_imu, s_fifo_batch, FIFO_BATCH);
            if (n <= 0) {
                if (s_usb_count > 0 &&
                    (esp_timer_get_time() - s_usb_arm_us) >= USB_BATCH_US) {
                    usb_flush();
                }
                vTaskDelay(1);
                continue;
            }
            uint64_t now = (uint64_t)esp_timer_get_time();
            for (int i = 0; i < n; i++) {
                uint64_t age = (uint64_t)(n - 1 - i) * period_us;
                uint64_t ts = (now > age) ? (now - age) : 0;
                publish_sample(&s_fifo_batch[i], ts, false, period_us);
            }
            continue;
        }

        if (s_use_drdy) {
            /* Wait for DRDY interrupt, with timeout fallback so we never stall */
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        } else {
            vTaskDelay(poll_ticks);
        }

        lsm6ds_raw_data_t raw;
        if (lsm6ds_read_raw_6axis(s_imu, &raw) != ESP_OK) {
            continue;
        }
        publish_sample(&raw, (uint64_t)esp_timer_get_time(), s_use_drdy, period_us);
    }
}

esp_err_t data_pipeline_init(lsm6ds_handle_t imu, uint16_t odr_hz, bool use_drdy_int)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "imu handle is null");
    s_imu = imu;
    s_odr_hz = odr_hz;
    s_use_drdy = use_drdy_int;

    s_rb_usb = xRingbufferCreate(RB_USB_SIZE, RINGBUF_TYPE_BYTEBUF);
    s_rb_wifi = xRingbufferCreate(RB_WIFI_SIZE, RINGBUF_TYPE_BYTEBUF);
    s_rb_storage = xRingbufferCreate(RB_STORAGE_SIZE, RINGBUF_TYPE_BYTEBUF);

    ESP_RETURN_ON_FALSE(s_rb_usb && s_rb_wifi && s_rb_storage, ESP_ERR_NO_MEM,
                        TAG, "failed to create ringbuffers");
    return ESP_OK;
}

esp_err_t data_pipeline_start(void)
{
    BaseType_t ok = xTaskCreatePinnedToCore(
        imu_acq_task, "imu_acq", 4096, NULL, configMAX_PRIORITIES - 2, &s_acq_task, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "failed to create acq task");

    if (s_use_drdy) {
        ESP_RETURN_ON_ERROR(lsm6ds_register_drdy_isr(s_imu, drdy_isr_cb, NULL),
                            TAG, "failed to register DRDY ISR");
    }
    return ESP_OK;
}

void data_pipeline_set_usb_stream(bool enable)      { s_usb_en = enable; }
void data_pipeline_set_wifi_stream(bool enable)     { s_wifi_en = enable; }
void data_pipeline_set_storage_record(bool enable)  { s_storage_en = enable; }

RingbufHandle_t data_pipeline_get_usb_rb(void)      { return s_rb_usb; }
RingbufHandle_t data_pipeline_get_wifi_rb(void)     { return s_rb_wifi; }
RingbufHandle_t data_pipeline_get_storage_rb(void)  { return s_rb_storage; }

void data_pipeline_get_stats(data_pipeline_stats_t *out)
{
    if (!out) return;
    out->total_samples = s_total_samples;
    out->usb_drops = s_usb_drops;
    out->wifi_drops = s_wifi_drops;
    out->storage_drops = s_storage_drops;
    out->usb_stream_enabled = s_usb_en;
    out->wifi_stream_enabled = s_wifi_en;
    out->storage_enabled = s_storage_en;
}

esp_err_t data_pipeline_apply_config(uint16_t odr_hz, uint8_t accel_fs_g,
                                     uint16_t gyro_fs_dps)
{
    ESP_RETURN_ON_FALSE(s_imu, ESP_ERR_INVALID_STATE, TAG, "pipeline not initialised");

    /* Park the acquisition task so it cannot read a sample that straddles the
     * register rewrite. 10 ms is far longer than one FIFO drain. */
    s_reconfig = true;
    vTaskDelay(pdMS_TO_TICKS(10));

    esp_err_t ret = lsm6ds_apply_config(s_imu, odr_hz, accel_fs_g, gyro_fs_dps);
    if (ret == ESP_OK) {
        s_odr_hz = odr_hz;
        s_usb_count = 0;          /* never emit a packet mixing two configs */
        s_seq = 0;
    }

    s_reconfig = false;
    return ret;
}

void data_pipeline_get_config(uint16_t *odr_hz, uint8_t *accel_fs_g,
                              uint16_t *gyro_fs_dps)
{
    lsm6ds_get_config(s_imu, odr_hz, accel_fs_g, gyro_fs_dps);
}
