#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"

#include "lsm6ds.h"
#include "data_pipeline.h"
#include "usb_stream.h"
#include "wifi_udp.h"
#include "flash_logger.h"

static const char *TAG = "main";

/* ------------------------------------------------------------------ *
 * Runtime configuration, persisted in NVS.
 *
 * ODR and full-scale used to be compile-time only, so every change meant a
 * rebuild + reflash and juggling the serial port between WSL and Windows.
 * They now live in NVS: the host edits them over the console and they survive
 * a power cycle. Kconfig values are only the factory defaults.
 * ------------------------------------------------------------------ */
#define CFG_NVS_NS   "imu_cfg"
#define CFG_KEY_ODR  "odr"
#define CFG_KEY_AFS  "accfs"
#define CFG_KEY_GFS  "gyrfs"

static uint16_t s_cfg_odr;
static uint8_t  s_cfg_afs;
static uint16_t s_cfg_gfs;

static void cfg_load_defaults(void)
{
    s_cfg_odr = CONFIG_IMU_ODR_HZ;
    s_cfg_afs = CONFIG_IMU_ACCEL_FS_G;
    s_cfg_gfs = CONFIG_IMU_GYRO_FS_DPS;
}

static void cfg_load_nvs(void)
{
    cfg_load_defaults();

    nvs_handle_t h;
    if (nvs_open(CFG_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no stored config, using Kconfig defaults");
        return;
    }

    uint16_t odr = 0, gfs = 0;
    uint8_t  afs = 0;
    if (nvs_get_u16(h, CFG_KEY_ODR, &odr) == ESP_OK) s_cfg_odr = odr;
    if (nvs_get_u8(h, CFG_KEY_AFS, &afs) == ESP_OK)  s_cfg_afs = afs;
    if (nvs_get_u16(h, CFG_KEY_GFS, &gfs) == ESP_OK) s_cfg_gfs = gfs;
    nvs_close(h);

    ESP_LOGI(TAG, "stored config: ODR=%u Hz, accel=%u g, gyro=%u dps",
             (unsigned)s_cfg_odr, (unsigned)s_cfg_afs, (unsigned)s_cfg_gfs);
}

static esp_err_t cfg_save_nvs(void)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CFG_NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_set_u16(h, CFG_KEY_ODR, s_cfg_odr);
    if (ret == ESP_OK) ret = nvs_set_u8(h, CFG_KEY_AFS, s_cfg_afs);
    if (ret == ESP_OK) ret = nvs_set_u16(h, CFG_KEY_GFS, s_cfg_gfs);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}

static void cfg_reset_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(CFG_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    cfg_load_defaults();
}

/* Single line, fixed key=value layout so the host can parse it out of the
 * binary stream without guessing. */
static void cfg_print(void)
{
    uint16_t odr = 0;
    uint8_t  afs = 0;
    uint16_t gfs = 0;
    data_pipeline_get_config(&odr, &afs, &gfs);
    printf("CFG odr=%u accfs=%u gyrfs=%u\r\n",
           (unsigned)odr, (unsigned)afs, (unsigned)gfs);
}

static bool cfg_apply(void)
{
    esp_err_t ret = data_pipeline_apply_config(s_cfg_odr, s_cfg_afs, s_cfg_gfs);
    if (ret != ESP_OK) {
        printf("ERR cfg apply failed: %s\r\n", esp_err_to_name(ret));
        return false;
    }
    return true;
}

static bool cfg_parse_u32(const char *tok, uint32_t max, uint32_t *out)
{
    if (!tok || *tok == '\0') {
        return false;
    }
    char *end = NULL;
    unsigned long v = strtoul(tok, &end, 10);
    if (end == tok || *end != '\0' || v > max) {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

/* args is everything after "cfg ". */
static void cfg_command(const char *args)
{
    while (*args == ' ') {
        args++;
    }

    if (*args == '\0') {
        cfg_print();
        return;
    }

    char key[16] = {0};
    int consumed = 0;
    if (sscanf(args, "%15s%n", key, &consumed) != 1) {
        printf("ERR cfg: bad syntax\r\n");
        return;
    }
    const char *rest = args + consumed;
    while (*rest == ' ') {
        rest++;
    }

    if (strcmp(key, "set") == 0) {
        /* cfg set <odr> <accfs> <gyrfs> -- change all three in one go */
        char a[16] = {0}, b[16] = {0}, c[16] = {0};
        if (sscanf(rest, "%15s %15s %15s", a, b, c) != 3) {
            printf("ERR cfg set: expected <odr> <accfs> <gyrfs>\r\n");
            return;
        }
        uint32_t odr = 0, afs = 0, gfs = 0;
        if (!cfg_parse_u32(a, 65535, &odr) || !cfg_parse_u32(b, 255, &afs) ||
            !cfg_parse_u32(c, 65535, &gfs)) {
            printf("ERR cfg set: values must be non-negative integers\r\n");
            return;
        }
        uint16_t keep_odr = s_cfg_odr, keep_gfs = s_cfg_gfs;
        uint8_t  keep_afs = s_cfg_afs;
        s_cfg_odr = (uint16_t)odr;
        s_cfg_afs = (uint8_t)afs;
        s_cfg_gfs = (uint16_t)gfs;
        if (!cfg_apply()) {
            /* Sensor rejected it (bad step): restore the previous values. */
            s_cfg_odr = keep_odr;
            s_cfg_afs = keep_afs;
            s_cfg_gfs = keep_gfs;
            return;
        }
    } else if (strcmp(key, "odr") == 0 || strcmp(key, "accfs") == 0 ||
               strcmp(key, "gyrfs") == 0) {
        uint32_t v = 0;
        if (!cfg_parse_u32(rest, 65535, &v)) {
            printf("ERR cfg %s: expected a non-negative integer\r\n", key);
            return;
        }
        uint16_t keep_odr = s_cfg_odr, keep_gfs = s_cfg_gfs;
        uint8_t  keep_afs = s_cfg_afs;
        if (strcmp(key, "odr") == 0) {
            s_cfg_odr = (uint16_t)v;
        } else if (strcmp(key, "accfs") == 0) {
            if (v > 255) {
                printf("ERR cfg accfs: out of range\r\n");
                return;
            }
            s_cfg_afs = (uint8_t)v;
        } else {
            s_cfg_gfs = (uint16_t)v;
        }
        if (!cfg_apply()) {
            s_cfg_odr = keep_odr;
            s_cfg_afs = keep_afs;
            s_cfg_gfs = keep_gfs;
            return;
        }
    } else if (strcmp(key, "save") == 0) {
        esp_err_t ret = cfg_save_nvs();
        printf(ret == ESP_OK ? "OK cfg saved\r\n" : "ERR cfg save: %s\r\n",
               esp_err_to_name(ret));
        return;
    } else if (strcmp(key, "reset") == 0) {
        cfg_reset_nvs();
        if (!cfg_apply()) {
            return;
        }
        printf("OK cfg reset to build defaults\r\n");
        cfg_print();
        return;
    } else {
        printf("ERR cfg: unknown key '%s'\r\n", key);
        return;
    }

    esp_err_t ret = cfg_save_nvs();
    if (ret != ESP_OK) {
        printf("ERR cfg save: %s\r\n", esp_err_to_name(ret));
    }
    printf("OK cfg applied\r\n");
    cfg_print();
}

static lsm6ds_model_t get_configured_imu_model(void)
{
#if defined(CONFIG_IMU_CHIP_LSM6DS3)
    return LSM6DS_MODEL_DS3;
#elif defined(CONFIG_IMU_CHIP_LSM6DSV)
    return LSM6DS_MODEL_DSV;
#else
    return LSM6DS_MODEL_DSO;
#endif
}

static void print_help(void)
{
    printf("\n=== ESP32-S3 IMU DAQ Console ===\n"
           "  start [filename]       Start local Flash recording\n"
           "  stop                   Stop local Flash recording\n"
           "  stream usb on|off      Toggle USB binary streaming\n"
           "  stream wifi on|off     Toggle Wi-Fi UDP streaming\n"
           "  cfg                    Show the live sensor configuration\n"
           "  cfg odr <hz>           Sample rate: 104/208/416/833/1666/3332/6664\n"
           "  cfg accfs <g>          Accel range: 2/4/8/16\n"
           "  cfg gyrfs <dps>        Gyro range: 250/500/1000/2000\n"
           "  cfg set <odr> <accfs> <gyrfs>   Set all three in one command\n"
           "  cfg reset              Restore the build-time defaults\n"
           "  ls                     List stored files\n"
           "  rm <filename>          Remove stored file\n"
           "  dump <filename>        Dump binary file to stdout\n"
           "  status                 Show pipeline statistics\n"
           "  help                   Show this help\n"
           "\n"
           "cfg changes take effect immediately and are stored in NVS,\n"
           "so no rebuild and no reflash is needed.\n\n");
}

static void handle_command(char *line)
{
    /* Strip trailing newline/CR */
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        line[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    if (strncmp(line, "start", 5) == 0) {
        const char *fname = (len > 6 && line[5] == ' ') ? &line[6] : NULL;
        flash_logger_start_recording(fname);
    } else if (strcmp(line, "stop") == 0) {
        flash_logger_stop_recording();
    } else if (strcmp(line, "stream usb on") == 0) {
        usb_stream_set_enable(true);
        printf("USB stream ON\n");
    } else if (strcmp(line, "stream usb off") == 0) {
        usb_stream_set_enable(false);
        printf("USB stream OFF\n");
    } else if (strcmp(line, "stream wifi on") == 0) {
        wifi_udp_set_enable(true);
        printf("Wi-Fi UDP stream ON\n");
    } else if (strcmp(line, "stream wifi off") == 0) {
        wifi_udp_set_enable(false);
        printf("Wi-Fi UDP stream OFF\n");
    } else if (strncmp(line, "cfg", 3) == 0 &&
               (len == 3 || line[3] == ' ')) {
        cfg_command(&line[3]);
    } else if (strcmp(line, "ls") == 0) {
        flash_logger_list_files();
    } else if (strncmp(line, "rm ", 3) == 0) {
        flash_logger_remove_file(&line[3]);
    } else if (strncmp(line, "dump ", 5) == 0) {
        flash_logger_dump_file(&line[5]);
    } else if (strcmp(line, "status") == 0) {
        data_pipeline_stats_t st;
        data_pipeline_get_stats(&st);
        printf("Samples=%lu | USB=%s(drop=%lu) | WiFi=%s(conn=%d,drop=%lu) | Rec=%s(drop=%lu)\n",
               (unsigned long)st.total_samples,
               st.usb_stream_enabled ? "ON" : "OFF", (unsigned long)st.usb_drops,
               st.wifi_stream_enabled ? "ON" : "OFF", wifi_udp_is_connected(), (unsigned long)st.wifi_drops,
               st.storage_enabled ? "ON" : "OFF", (unsigned long)st.storage_drops);
    } else if (strcmp(line, "help") == 0) {
        print_help();
    } else {
        printf("Unknown command: '%s' (type 'help')\n", line);
    }
}

static void cmd_console_task(void *arg)
{
    char line[128];
    print_help();
    while (1) {
        if (fgets(line, sizeof(line), stdin) != NULL) {
            handle_command(line);
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32-S3 6-Axis IMU DAQ");

    /* 1. NVS & Network base */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Stored config wins over the build-time defaults. */
    cfg_load_nvs();

    /* 2. LSM6DS SPI IMU init */
    lsm6ds_config_t imu_cfg = {
        .spi_host     = SPI2_HOST,
        .mosi_gpio    = CONFIG_IMU_SPI_MOSI_GPIO,
        .miso_gpio    = CONFIG_IMU_SPI_MISO_GPIO,
        .sclk_gpio    = CONFIG_IMU_SPI_SCLK_GPIO,
        .cs_gpio      = CONFIG_IMU_SPI_CS_GPIO,
        .int1_gpio    = CONFIG_IMU_INT1_GPIO,
        .spi_clock_hz = CONFIG_IMU_SPI_CLOCK_MHZ * 1000 * 1000,
        .model        = get_configured_imu_model(),
        .odr_hz       = s_cfg_odr,
        .accel_fs_g   = s_cfg_afs,
        .gyro_fs_dps  = s_cfg_gfs,
    };

    lsm6ds_handle_t imu = NULL;
    ESP_ERROR_CHECK(lsm6ds_init(&imu_cfg, &imu));

    /* 3. Data pipeline (Core 1) */
    bool use_drdy = (CONFIG_IMU_INT1_GPIO >= 0);
    ESP_ERROR_CHECK(data_pipeline_init(imu, s_cfg_odr, use_drdy));
    ESP_ERROR_CHECK(data_pipeline_start());

    /* 4. Local Flash LittleFS storage (Core 0) */
    ESP_ERROR_CHECK(flash_logger_init(CONFIG_IMU_STORAGE_MOUNT_POINT, CONFIG_IMU_STORAGE_FLUSH_BYTES));

    /* 5. Real-time USB stream (Core 0) */
#ifdef CONFIG_IMU_USB_STREAM_DEFAULT_ON
    ESP_ERROR_CHECK(usb_stream_start(true));
#else
    ESP_ERROR_CHECK(usb_stream_start(false));
#endif

    /* 6. Real-time Wi-Fi UDP stream (Core 0) */
#ifdef CONFIG_IMU_WIFI_ENABLE
    wifi_udp_config_t wifi_cfg = {
        .ssid         = CONFIG_IMU_WIFI_SSID,
        .password     = CONFIG_IMU_WIFI_PASSWORD,
        .target_ip    = CONFIG_IMU_UDP_TARGET_IP,
        .target_port  = CONFIG_IMU_UDP_TARGET_PORT,
        .batch_frames = CONFIG_IMU_UDP_BATCH_FRAMES,
    };
    ESP_ERROR_CHECK(wifi_udp_init_and_start(&wifi_cfg));
#endif

    /* 7. Console command task (Core 0) */
    xTaskCreatePinnedToCore(cmd_console_task, "cmd_console", 4096, NULL, 3, NULL, 0);
}
