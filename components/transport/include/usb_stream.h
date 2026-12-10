#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_stream_start(bool default_enable);
void usb_stream_set_enable(bool enable);
bool usb_stream_is_enabled(void);

#ifdef __cplusplus
}
#endif
