#include "lsm6ds.h"

#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "lsm6ds";

/* Common LSM6DS register addresses */
#define REG_FIFO_CTRL3      0x09  /* BDR_GY[3:0] | BDR_XL[3:0] */
#define REG_FIFO_CTRL4      0x0A  /* FIFO_MODE[2:0] */
#define REG_INT1_CTRL       0x0D
#define REG_WHO_AM_I        0x0F
#define REG_CTRL1_XL        0x10
#define REG_CTRL2_G         0x11
#define REG_CTRL3_C         0x12
#define REG_OUTX_L_G        0x22  /* 6 bytes gyro (0x22..0x27) + 6 bytes accel (0x28..0x2D) */
#define REG_FIFO_STATUS1    0x3A  /* DIFF_FIFO[7:0] */
#define REG_FIFO_STATUS2    0x3B  /* DIFF_FIFO[9:8] in bits [1:0] */
#define REG_FIFO_DATA_TAG   0x78  /* tag + 6 data bytes; address wraps to the next word */

#define FIFO_MODE_BYPASS        0x00
#define FIFO_MODE_CONTINUOUS    0x06
#define FIFO_TAG_GYRO           0x01
#define FIFO_TAG_XL             0x02
#define FIFO_WORD_BYTES         7
#define FIFO_BURST_WORDS        8   /* 56 bytes, under the SPI DMA limit */

#define SPI_READ_BIT        0x80

/* CTRL3_C bits */
#define CTRL3_C_SW_RESET    (1U << 0)
#define CTRL3_C_IF_INC      (1U << 2)
#define CTRL3_C_BDU         (1U << 6)

/* INT1_CTRL bits */
#define INT1_DRDY_XL        (1U << 0)
#define INT1_DRDY_G         (1U << 1)

struct lsm6ds_dev_s {
    spi_device_handle_t spi;
    spi_host_device_t spi_host;
    int int1_gpio;
    lsm6ds_model_t model;
    uint16_t odr_hz;
    uint8_t accel_fs_g;
    uint16_t gyro_fs_dps;
    lsm6ds_drdy_cb_t drdy_cb;
    void *drdy_arg;
    bool isr_installed;
    bool fifo_enabled;
    bool have_g;
    bool have_a;
    int16_t pend_g[3];
    int16_t pend_a[3];
};

static uint8_t expected_who_am_i(lsm6ds_model_t model)
{
    switch (model) {
    case LSM6DS_MODEL_DSO: return 0x6C;
    case LSM6DS_MODEL_DS3: return 0x69;
    case LSM6DS_MODEL_DSV: return 0x70;
    default:               return 0x6C;
    }
}

/* Returns the ODR[3:0] code, or -1 if the rate is not a datasheet step. */
static int encode_odr(uint16_t odr_hz)
{
    switch (odr_hz) {
    case 104:  return 0x04;
    case 208:  return 0x05;
    case 416:  return 0x06;
    case 833:  return 0x07;
    case 1666: return 0x08;
    case 3332: return 0x09; /* 3.33 kHz */
    case 6664: return 0x0A; /* 6.66 kHz */
    default:   return -1;
    }
}

static uint8_t encode_accel_fs(lsm6ds_model_t model, uint8_t fs_g)
{
    if (model == LSM6DS_MODEL_DS3) {
        /* LSM6DS3: 00=2g, 01=16g, 10=4g, 11=8g */
        switch (fs_g) {
        case 2:  return 0x00;
        case 4:  return 0x02;
        case 8:  return 0x03;
        case 16: return 0x01;
        default: return 0x03;
        }
    }
    /* LSM6DSO / LSM6DSV: 00=2g, 01=16g, 10=4g, 11=8g */
    switch (fs_g) {
    case 2:  return 0x00;
    case 4:  return 0x02;
    case 8:  return 0x03;
    case 16: return 0x01;
    default: return 0x03;
    }
}

static uint8_t encode_gyro_fs(uint16_t fs_dps)
{
    /* FS_G[1:0] at bits [3:2]: 00=250, 01=500, 10=1000, 11=2000 dps */
    switch (fs_dps) {
    case 250:  return 0x00;
    case 500:  return 0x01;
    case 1000: return 0x02;
    case 2000: return 0x03;
    default:   return 0x03;
    }
}

static esp_err_t lsm6ds_write_reg(lsm6ds_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7F), val };
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx,
    };
    return spi_device_polling_transmit(dev->spi, &t);
}

static esp_err_t lsm6ds_read_regs(lsm6ds_handle_t dev, uint8_t reg, uint8_t *buf, size_t len)
{
    if (len == 0 || len > 64) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t tx[65] = {0};
    uint8_t rx[65] = {0};
    tx[0] = reg | SPI_READ_BIT;

    spi_transaction_t t = {
        .length = (len + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    esp_err_t ret = spi_device_polling_transmit(dev->spi, &t);
    if (ret == ESP_OK) {
        memcpy(buf, &rx[1], len);
    }
    return ret;
}

static void IRAM_ATTR lsm6ds_int1_isr_handler(void *arg)
{
    lsm6ds_handle_t dev = (lsm6ds_handle_t)arg;
    if (dev->drdy_cb) {
        dev->drdy_cb(dev->drdy_arg);
    }
}

esp_err_t lsm6ds_init(const lsm6ds_config_t *cfg, lsm6ds_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(cfg && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid args");

    lsm6ds_handle_t dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "oom");

    dev->spi_host = cfg->spi_host;
    dev->int1_gpio = cfg->int1_gpio;
    dev->model = cfg->model;
    dev->odr_hz = cfg->odr_hz;
    dev->accel_fs_g = cfg->accel_fs_g;
    dev->gyro_fs_dps = cfg->gyro_fs_dps;

    spi_bus_config_t buscfg = {
        .mosi_io_num = cfg->mosi_gpio,
        .miso_io_num = cfg->miso_gpio,
        .sclk_io_num = cfg->sclk_gpio,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 128,
    };

    esp_err_t ret = spi_bus_initialize(cfg->spi_host, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(ret));
        free(dev);
        return ret;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = cfg->spi_clock_hz,
        .mode = 3, /* CPOL=1, CPHA=1 */
        .spics_io_num = cfg->cs_gpio,
        .queue_size = 2,
    };

    ret = spi_bus_add_device(cfg->spi_host, &devcfg, &dev->spi);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(ret));
        free(dev);
        return ret;
    }

    /* Verify WHO_AM_I */
    uint8_t who = 0;
    ret = lsm6ds_read_who_am_i(dev, &who);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WHO_AM_I read failed: %s", esp_err_to_name(ret));
        lsm6ds_deinit(dev);
        return ret;
    }

    uint8_t exp = expected_who_am_i(cfg->model);
    if (who != exp) {
        ESP_LOGW(TAG, "WHO_AM_I mismatch: got 0x%02X, expected 0x%02X (check wiring/model)", who, exp);
    } else {
        ESP_LOGI(TAG, "LSM6DS detected, WHO_AM_I = 0x%02X", who);
    }

    /* Software reset */
    ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_CTRL3_C, CTRL3_C_SW_RESET));
    vTaskDelay(pdMS_TO_TICKS(20));

    /* Enable BDU (Block Data Update) and IF_INC (auto-increment) */
    ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_CTRL3_C, CTRL3_C_BDU | CTRL3_C_IF_INC));

    /* Configure Accelerometer and Gyroscope ODR & FS */
    int odr_code = encode_odr(cfg->odr_hz);
    if (odr_code < 0) {
        ESP_LOGE(TAG, "unsupported ODR %u Hz", cfg->odr_hz);
        lsm6ds_deinit(dev);
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t xl_fs = encode_accel_fs(cfg->model, cfg->accel_fs_g);
    uint8_t g_fs = encode_gyro_fs(cfg->gyro_fs_dps);

    uint8_t ctrl1_xl = (uint8_t)((odr_code << 4) | (xl_fs << 2));
    uint8_t ctrl2_g  = (uint8_t)((odr_code << 4) | (g_fs << 2));

    ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_CTRL1_XL, ctrl1_xl));
    ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_CTRL2_G, ctrl2_g));

    /* LSM6DSO tagged FIFO: batch both sensors at the same ODR, no INT pin required. */
    if (cfg->model == LSM6DS_MODEL_DSO) {
        uint8_t bdr = (uint8_t)(((unsigned)odr_code << 4) | (unsigned)odr_code);
        ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_FIFO_CTRL4, FIFO_MODE_BYPASS));
        ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_FIFO_CTRL3, bdr));
        ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_FIFO_CTRL4, FIFO_MODE_CONTINUOUS));
        dev->fifo_enabled = true;
        ESP_LOGI(TAG, "FIFO continuous mode, BDR=%u Hz", cfg->odr_hz);
    }

    /* Route DRDY to INT1 if enabled */
    if (cfg->int1_gpio >= 0) {
        ESP_ERROR_CHECK(lsm6ds_write_reg(dev, REG_INT1_CTRL, INT1_DRDY_XL | INT1_DRDY_G));
    }

    ESP_LOGI(TAG, "Configured ODR=%u Hz, Accel=%ug, Gyro=%udps, INT1=%d",
             cfg->odr_hz, cfg->accel_fs_g, cfg->gyro_fs_dps, cfg->int1_gpio);

    *out_handle = dev;
    return ESP_OK;
}

esp_err_t lsm6ds_register_drdy_isr(lsm6ds_handle_t handle, lsm6ds_drdy_cb_t cb, void *arg)
{
    ESP_RETURN_ON_FALSE(handle && handle->int1_gpio >= 0, ESP_ERR_INVALID_ARG, TAG, "invalid int1");

    handle->drdy_cb = cb;
    handle->drdy_arg = arg;

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << handle->int1_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "gpio_config failed");

    esp_err_t ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(handle->int1_gpio, lsm6ds_int1_isr_handler, handle),
                        TAG, "gpio_isr_handler_add failed");
    handle->isr_installed = true;
    return ESP_OK;
}

esp_err_t lsm6ds_read_who_am_i(lsm6ds_handle_t handle, uint8_t *who_am_i)
{
    ESP_RETURN_ON_FALSE(handle && who_am_i, ESP_ERR_INVALID_ARG, TAG, "invalid args");
    return lsm6ds_read_regs(handle, REG_WHO_AM_I, who_am_i, 1);
}

esp_err_t lsm6ds_read_raw_6axis(lsm6ds_handle_t handle, lsm6ds_raw_data_t *out)
{
    ESP_RETURN_ON_FALSE(handle && out, ESP_ERR_INVALID_ARG, TAG, "invalid args");

    uint8_t raw[12];
    esp_err_t ret = lsm6ds_read_regs(handle, REG_OUTX_L_G, raw, sizeof(raw));
    if (ret != ESP_OK) {
        return ret;
    }

    out->gyro[0]  = (int16_t)((raw[1]  << 8) | raw[0]);
    out->gyro[1]  = (int16_t)((raw[3]  << 8) | raw[2]);
    out->gyro[2]  = (int16_t)((raw[5]  << 8) | raw[4]);
    out->accel[0] = (int16_t)((raw[7]  << 8) | raw[6]);
    out->accel[1] = (int16_t)((raw[9]  << 8) | raw[8]);
    out->accel[2] = (int16_t)((raw[11] << 8) | raw[10]);

    return ESP_OK;
}

static void store_xyz(int16_t dst[3], const uint8_t *p)
{
    dst[0] = (int16_t)((p[1] << 8) | p[0]);
    dst[1] = (int16_t)((p[3] << 8) | p[2]);
    dst[2] = (int16_t)((p[5] << 8) | p[4]);
}

bool lsm6ds_fifo_is_enabled(lsm6ds_handle_t handle)
{
    return handle && handle->fifo_enabled;
}

int lsm6ds_fifo_read(lsm6ds_handle_t handle, lsm6ds_raw_data_t *out, int max_out)
{
    if (!handle || !handle->fifo_enabled || !out || max_out <= 0) {
        return -ESP_ERR_INVALID_ARG;
    }

    int produced = 0;
    while (produced < max_out) {
        uint8_t st[2];
        if (lsm6ds_read_regs(handle, REG_FIFO_STATUS1, st, sizeof(st)) != ESP_OK) {
            return produced > 0 ? produced : -ESP_FAIL;
        }
        int level = (int)(((st[1] & 0x03) << 8) | st[0]);
        if (level <= 0) {
            break;
        }

        int words = level;
        int need = (max_out - produced) * 2 + 2;
        if (words > FIFO_BURST_WORDS) {
            words = FIFO_BURST_WORDS;
        }
        if (words > need) {
            words = need;
        }

        uint8_t buf[FIFO_BURST_WORDS * FIFO_WORD_BYTES];
        if (lsm6ds_read_regs(handle, REG_FIFO_DATA_TAG, buf, (size_t)words * FIFO_WORD_BYTES) != ESP_OK) {
            return produced > 0 ? produced : -ESP_FAIL;
        }

        for (int w = 0; w < words && produced < max_out; w++) {
            const uint8_t *word = buf + (w * FIFO_WORD_BYTES);
            uint8_t tag = (uint8_t)((word[0] >> 3) & 0x1F);
            if (tag == FIFO_TAG_GYRO) {
                store_xyz(handle->pend_g, word + 1);
                handle->have_g = true;
            } else if (tag == FIFO_TAG_XL) {
                store_xyz(handle->pend_a, word + 1);
                handle->have_a = true;
            }
            if (handle->have_g && handle->have_a) {
                memcpy(out[produced].gyro, handle->pend_g, sizeof(handle->pend_g));
                memcpy(out[produced].accel, handle->pend_a, sizeof(handle->pend_a));
                produced++;
                handle->have_g = false;
                handle->have_a = false;
            }
        }
    }
    return produced;
}

float lsm6ds_accel_lsb_to_g(lsm6ds_handle_t handle)
{
    if (!handle) return 0.0f;
    switch (handle->accel_fs_g) {
    case 2:  return 0.000061f;
    case 4:  return 0.000122f;
    case 8:  return 0.000244f;
    case 16: return 0.000488f;
    default: return 0.000244f;
    }
}

float lsm6ds_gyro_lsb_to_dps(lsm6ds_handle_t handle)
{
    if (!handle) return 0.0f;
    switch (handle->gyro_fs_dps) {
    case 250:  return 0.00875f;
    case 500:  return 0.01750f;
    case 1000: return 0.03500f;
    case 2000: return 0.07000f;
    default:   return 0.07000f;
    }
}

static bool accel_fs_is_valid(uint8_t fs_g)
{
    return fs_g == 2 || fs_g == 4 || fs_g == 8 || fs_g == 16;
}

static bool gyro_fs_is_valid(uint16_t fs_dps)
{
    return fs_dps == 250 || fs_dps == 500 || fs_dps == 1000 || fs_dps == 2000;
}

esp_err_t lsm6ds_apply_config(lsm6ds_handle_t handle, uint16_t odr_hz,
                              uint8_t accel_fs_g, uint16_t gyro_fs_dps)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "invalid handle");

    int odr_code = encode_odr(odr_hz);
    ESP_RETURN_ON_FALSE(odr_code >= 0, ESP_ERR_INVALID_ARG, TAG,
                        "unsupported ODR %u Hz", (unsigned)odr_hz);
    ESP_RETURN_ON_FALSE(accel_fs_is_valid(accel_fs_g), ESP_ERR_INVALID_ARG, TAG,
                        "unsupported accel FS %u g", (unsigned)accel_fs_g);
    ESP_RETURN_ON_FALSE(gyro_fs_is_valid(gyro_fs_dps), ESP_ERR_INVALID_ARG, TAG,
                        "unsupported gyro FS %u dps", (unsigned)gyro_fs_dps);

    /* Stop and flush the FIFO first: samples already queued were taken with the
     * old range, so the host would scale them with the new coefficients. */
    if (handle->fifo_enabled) {
        ESP_RETURN_ON_ERROR(lsm6ds_write_reg(handle, REG_FIFO_CTRL4, FIFO_MODE_BYPASS),
                            TAG, "fifo bypass failed");
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    uint8_t xl_fs = encode_accel_fs(handle->model, accel_fs_g);
    uint8_t g_fs  = encode_gyro_fs(gyro_fs_dps);
    uint8_t ctrl1_xl = (uint8_t)((odr_code << 4) | (xl_fs << 2));
    uint8_t ctrl2_g  = (uint8_t)((odr_code << 4) | (g_fs << 2));

    ESP_RETURN_ON_ERROR(lsm6ds_write_reg(handle, REG_CTRL1_XL, ctrl1_xl),
                        TAG, "CTRL1_XL write failed");
    ESP_RETURN_ON_ERROR(lsm6ds_write_reg(handle, REG_CTRL2_G, ctrl2_g),
                        TAG, "CTRL2_G write failed");

    if (handle->fifo_enabled) {
        uint8_t bdr = (uint8_t)(((unsigned)odr_code << 4) | (unsigned)odr_code);
        ESP_RETURN_ON_ERROR(lsm6ds_write_reg(handle, REG_FIFO_CTRL3, bdr),
                            TAG, "FIFO_CTRL3 write failed");
        ESP_RETURN_ON_ERROR(lsm6ds_write_reg(handle, REG_FIFO_CTRL4, FIFO_MODE_CONTINUOUS),
                            TAG, "fifo restart failed");
    }

    /* Drop a half-assembled gyro/accel pair left over from the old config. */
    handle->have_g = false;
    handle->have_a = false;
    handle->odr_hz = odr_hz;
    handle->accel_fs_g = accel_fs_g;
    handle->gyro_fs_dps = gyro_fs_dps;

    ESP_LOGI(TAG, "Runtime config applied: ODR=%u Hz, Accel=%ug, Gyro=%udps",
             (unsigned)odr_hz, (unsigned)accel_fs_g, (unsigned)gyro_fs_dps);
    return ESP_OK;
}

void lsm6ds_get_config(lsm6ds_handle_t handle, uint16_t *odr_hz,
                       uint8_t *accel_fs_g, uint16_t *gyro_fs_dps)
{
    if (!handle) {
        return;
    }
    if (odr_hz) {
        *odr_hz = handle->odr_hz;
    }
    if (accel_fs_g) {
        *accel_fs_g = handle->accel_fs_g;
    }
    if (gyro_fs_dps) {
        *gyro_fs_dps = handle->gyro_fs_dps;
    }
}

esp_err_t lsm6ds_deinit(lsm6ds_handle_t handle)
{
    if (!handle) return ESP_OK;
    if (handle->isr_installed && handle->int1_gpio >= 0) {
        gpio_isr_handler_remove(handle->int1_gpio);
    }
    if (handle->spi) {
        spi_bus_remove_device(handle->spi);
    }
    free(handle);
    return ESP_OK;
}
