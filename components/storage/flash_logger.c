#include "flash_logger.h"
#include "data_pipeline.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/ringbuf.h"
#include "esp_littlefs.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "flash_logger";

static char s_mount_point[32] = "/storage";
static size_t s_flush_bytes = 4096;
static SemaphoreHandle_t s_file_mux = NULL;
static FILE *s_fp = NULL;
static volatile bool s_recording = false;
static uint32_t s_written_bytes = 0;

static void flash_logger_task(void *arg)
{
    RingbufHandle_t rb = data_pipeline_get_storage_rb();
    uint8_t *buf = malloc(s_flush_bytes);
    if (!buf) {
        ESP_LOGE(TAG, "Failed to allocate write buffer (%u bytes)", (unsigned)s_flush_bytes);
        vTaskDelete(NULL);
        return;
    }

    size_t buffered = 0;
    ESP_LOGI(TAG, "Flash logger task started on Core %d (flush=%u B)",
             xPortGetCoreID(), (unsigned)s_flush_bytes);

    while (1) {
        size_t item_size = 0;
        size_t need = s_flush_bytes - buffered;
        uint8_t *data = (uint8_t *)xRingbufferReceiveUpTo(rb, &item_size, pdMS_TO_TICKS(100), need);
        if (data && item_size > 0) {
            memcpy(buf + buffered, data, item_size);
            buffered += item_size;
            vRingbufferReturnItem(rb, data);
        }

        bool should_flush = (buffered >= s_flush_bytes) || (!s_recording && buffered > 0);
        if (should_flush) {
            xSemaphoreTake(s_file_mux, portMAX_DELAY);
            if (s_fp) {
                size_t w = fwrite(buf, 1, buffered, s_fp);
                s_written_bytes += (uint32_t)w;
                if (!s_recording) {
                    fflush(s_fp);
                }
            }
            xSemaphoreGive(s_file_mux);
            buffered = 0;
        }
    }
}

esp_err_t flash_logger_init(const char *mount_point, size_t flush_threshold_bytes)
{
    if (mount_point && mount_point[0]) {
        strncpy(s_mount_point, mount_point, sizeof(s_mount_point) - 1);
    }
    if (flush_threshold_bytes >= 512) {
        s_flush_bytes = flush_threshold_bytes;
    }

    esp_vfs_littlefs_conf_t conf = {
        .base_path = s_mount_point,
        .partition_label = "storage",
        .format_if_mount_failed = true,
        .dont_mount = false,
    };

    esp_err_t ret = esp_vfs_littlefs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount LittleFS: %s", esp_err_to_name(ret));
        return ret;
    }

    size_t total = 0, used = 0;
    if (esp_littlefs_info(conf.partition_label, &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "LittleFS mounted at %s (total=%u KB, used=%u KB)",
                 s_mount_point, (unsigned)(total / 1024), (unsigned)(used / 1024));
    }

    s_file_mux = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_file_mux, ESP_ERR_NO_MEM, TAG, "mutex alloc failed");

    BaseType_t ok = xTaskCreatePinnedToCore(
        flash_logger_task, "flash_logger", 4096, NULL, 4, NULL, 0);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t flash_logger_start_recording(const char *filename)
{
    if (s_recording) {
        ESP_LOGW(TAG, "Already recording");
        return ESP_ERR_INVALID_STATE;
    }

    char path[96];
    if (filename && filename[0]) {
        snprintf(path, sizeof(path), "%s/%s", s_mount_point, filename);
    } else {
        uint64_t ts_s = (uint64_t)(esp_timer_get_time() / 1000000ULL);
        snprintf(path, sizeof(path), "%s/imu_%llu.bin", s_mount_point, (unsigned long long)ts_s);
    }

    xSemaphoreTake(s_file_mux, portMAX_DELAY);
    s_fp = fopen(path, "wb");
    s_written_bytes = 0;
    xSemaphoreGive(s_file_mux);

    if (!s_fp) {
        ESP_LOGE(TAG, "Failed to open %s for writing", path);
        return ESP_FAIL;
    }

    s_recording = true;
    data_pipeline_set_storage_record(true);
    ESP_LOGI(TAG, "Recording started -> %s", path);
    return ESP_OK;
}

esp_err_t flash_logger_stop_recording(void)
{
    if (!s_recording) {
        return ESP_OK;
    }

    data_pipeline_set_storage_record(false);
    s_recording = false;

    /* Give logger task a moment to drain ringbuffer */
    vTaskDelay(pdMS_TO_TICKS(150));

    xSemaphoreTake(s_file_mux, portMAX_DELAY);
    if (s_fp) {
        fflush(s_fp);
        fclose(s_fp);
        s_fp = NULL;
    }
    uint32_t total = s_written_bytes;
    xSemaphoreGive(s_file_mux);

    ESP_LOGI(TAG, "Recording stopped, wrote %u bytes", (unsigned)total);
    return ESP_OK;
}

bool flash_logger_is_recording(void)
{
    return s_recording;
}

esp_err_t flash_logger_list_files(void)
{
    DIR *dir = opendir(s_mount_point);
    if (!dir) {
        ESP_LOGE(TAG, "Failed to open dir %s", s_mount_point);
        return ESP_FAIL;
    }

    size_t total = 0, used = 0;
    esp_littlefs_info("storage", &total, &used);
    printf("Storage: %u / %u KB used\n", (unsigned)(used / 1024), (unsigned)(total / 1024));

    struct dirent *ent;
    char fullpath[128];
    struct stat st;
    while ((ent = readdir(dir)) != NULL) {
        snprintf(fullpath, sizeof(fullpath), "%s/%s", s_mount_point, ent->d_name);
        if (stat(fullpath, &st) == 0) {
            printf("  %-24s %8ld bytes\n", ent->d_name, (long)st.st_size);
        }
    }
    closedir(dir);
    return ESP_OK;
}

esp_err_t flash_logger_remove_file(const char *filename)
{
    if (!filename || !filename[0]) {
        return ESP_ERR_INVALID_ARG;
    }
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", s_mount_point, filename);
    if (unlink(path) != 0) {
        ESP_LOGE(TAG, "Failed to remove %s", path);
        return ESP_FAIL;
    }
    printf("Removed %s\n", path);
    return ESP_OK;
}

esp_err_t flash_logger_dump_file(const char *filename)
{
    if (!filename || !filename[0]) {
        return ESP_ERR_INVALID_ARG;
    }
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", s_mount_point, filename);
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open %s", path);
        return ESP_FAIL;
    }

    uint8_t buf[256];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), fp)) > 0) {
        fwrite(buf, 1, n, stdout);
    }
    fflush(stdout);
    fclose(fp);
    return ESP_OK;
}
