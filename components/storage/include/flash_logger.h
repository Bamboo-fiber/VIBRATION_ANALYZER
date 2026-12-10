#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t flash_logger_init(const char *mount_point, size_t flush_threshold_bytes);
esp_err_t flash_logger_start_recording(const char *filename);
esp_err_t flash_logger_stop_recording(void);
bool flash_logger_is_recording(void);

esp_err_t flash_logger_list_files(void);
esp_err_t flash_logger_remove_file(const char *filename);
esp_err_t flash_logger_dump_file(const char *filename);

#ifdef __cplusplus
}
#endif
