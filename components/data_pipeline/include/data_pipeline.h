#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "lsm6ds.h"
#include "imu_packet.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t total_samples;
    uint32_t usb_drops;
    uint32_t wifi_drops;
    uint32_t storage_drops;
    bool usb_stream_enabled;
    bool wifi_stream_enabled;
    bool storage_enabled;
} data_pipeline_stats_t;

esp_err_t data_pipeline_init(lsm6ds_handle_t imu, uint16_t odr_hz, bool use_drdy_int);
esp_err_t data_pipeline_start(void);

void data_pipeline_set_usb_stream(bool enable);
void data_pipeline_set_wifi_stream(bool enable);
void data_pipeline_set_storage_record(bool enable);

RingbufHandle_t data_pipeline_get_usb_rb(void);
RingbufHandle_t data_pipeline_get_wifi_rb(void);
RingbufHandle_t data_pipeline_get_storage_rb(void);

void data_pipeline_get_stats(data_pipeline_stats_t *out);

/* Runtime reconfiguration. Parks the acquisition task, rewrites the sensor
 * registers, then resumes. No rebuild and no reflash required. */
esp_err_t data_pipeline_apply_config(uint16_t odr_hz, uint8_t accel_fs_g,
                                     uint16_t gyro_fs_dps);

/* Read back the configuration currently active in the sensor. */
void data_pipeline_get_config(uint16_t *odr_hz, uint8_t *accel_fs_g,
                              uint16_t *gyro_fs_dps);

#ifdef __cplusplus
}
#endif
