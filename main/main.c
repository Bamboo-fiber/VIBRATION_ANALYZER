#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"

#include "lsm6ds.h"
#include "data_pipeline.h"
#include "usb_stream.h"
#include "wifi_udp.h"
#include "flash_logger.h"

static const char *TAG = "main";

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
           "  ls                     List stored files\n"
           "  rm <filename>          Remove stored file\n"
           "  dump <filename>        Dump binary file to stdout\n"
           "  status                 Show pipeline statistics\n"
           "  help                   Show this help\n\n");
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
        .odr_hz       = CONFIG_IMU_ODR_HZ,
        .accel_fs_g   = CONFIG_IMU_ACCEL_FS_G,
        .gyro_fs_dps  = CONFIG_IMU_GYRO_FS_DPS,
    };

    lsm6ds_handle_t imu = NULL;
    ESP_ERROR_CHECK(lsm6ds_init(&imu_cfg, &imu));

    /* 3. Data pipeline (Core 1) */
    bool use_drdy = (CONFIG_IMU_INT1_GPIO >= 0);
    ESP_ERROR_CHECK(data_pipeline_init(imu, CONFIG_IMU_ODR_HZ, use_drdy));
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
