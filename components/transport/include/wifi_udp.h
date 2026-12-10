#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *ssid;
    const char *password;
    const char *target_ip;
    uint16_t target_port;
    uint16_t batch_frames;
} wifi_udp_config_t;

esp_err_t wifi_udp_init_and_start(const wifi_udp_config_t *cfg);
void wifi_udp_set_enable(bool enable);
bool wifi_udp_is_connected(void);

#ifdef __cplusplus
}
#endif
