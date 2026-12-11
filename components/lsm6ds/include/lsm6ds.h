#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LSM6DS_MODEL_DSO = 0,   /* WHO_AM_I = 0x6C */
    LSM6DS_MODEL_DS3,       /* WHO_AM_I = 0x69 */
    LSM6DS_MODEL_DSV,       /* WHO_AM_I = 0x70 */
} lsm6ds_model_t;

typedef struct {
    spi_host_device_t spi_host;
    int mosi_gpio;
    int miso_gpio;
    int sclk_gpio;
    int cs_gpio;
    int int1_gpio;          /* -1 to disable DRDY interrupt */
    int spi_clock_hz;       /* Up to 10 MHz */
    lsm6ds_model_t model;
    uint16_t odr_hz;        /* 104, 208, 416, 833, 1666, 3332, 6664 */
    uint8_t accel_fs_g;     /* 2, 4, 8, 16 */
    uint16_t gyro_fs_dps;   /* 250, 500, 1000, 2000 */
} lsm6ds_config_t;

typedef struct {
    int16_t gyro[3];        /* X, Y, Z raw 16-bit */
    int16_t accel[3];       /* X, Y, Z raw 16-bit */
} lsm6ds_raw_data_t;

typedef struct lsm6ds_dev_s *lsm6ds_handle_t;

typedef void (*lsm6ds_drdy_cb_t)(void *arg);

esp_err_t lsm6ds_init(const lsm6ds_config_t *cfg, lsm6ds_handle_t *out_handle);
esp_err_t lsm6ds_deinit(lsm6ds_handle_t handle);

esp_err_t lsm6ds_register_drdy_isr(lsm6ds_handle_t handle, lsm6ds_drdy_cb_t cb, void *arg);
esp_err_t lsm6ds_read_raw_6axis(lsm6ds_handle_t handle, lsm6ds_raw_data_t *out);
esp_err_t lsm6ds_read_who_am_i(lsm6ds_handle_t handle, uint8_t *who_am_i);

/* LSM6DSO tagged FIFO. Returns the number of gyro+accel pairs, or a negative esp_err_t. */
bool lsm6ds_fifo_is_enabled(lsm6ds_handle_t handle);
int lsm6ds_fifo_read(lsm6ds_handle_t handle, lsm6ds_raw_data_t *out, int max_out);

float lsm6ds_accel_lsb_to_g(lsm6ds_handle_t handle);
float lsm6ds_gyro_lsb_to_dps(lsm6ds_handle_t handle);

/* Runtime reconfiguration: rewrite ODR / full-scale registers in place, without
 * re-initialising the SPI bus or rebooting. The FIFO is flushed so no sample
 * taken with the old range reaches the host. Invalid values are rejected. */
esp_err_t lsm6ds_apply_config(lsm6ds_handle_t handle, uint16_t odr_hz,
                              uint8_t accel_fs_g, uint16_t gyro_fs_dps);

/* Read back what is currently configured. Any pointer may be NULL. */
void lsm6ds_get_config(lsm6ds_handle_t handle, uint16_t *odr_hz,
                       uint8_t *accel_fs_g, uint16_t *gyro_fs_dps);

#ifdef __cplusplus
}
#endif
