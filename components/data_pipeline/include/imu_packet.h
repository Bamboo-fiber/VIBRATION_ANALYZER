#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_FRAME_MAGIC_0   0xAA
#define IMU_FRAME_MAGIC_1   0x55

#define IMU_FLAG_DRDY_MODE  (1U << 0)
#define IMU_FLAG_RECORDING  (1U << 1)

/* 32-byte fixed-size little-endian IMU data frame */
typedef struct __attribute__((packed)) {
    uint8_t  magic[2];       /* 0xAA, 0x55 */
    uint16_t seq;            /* Rolling sequence number */
    uint64_t timestamp_us;   /* esp_timer_get_time() */
    int16_t  gyro[3];        /* X, Y, Z raw */
    int16_t  accel[3];       /* X, Y, Z raw */
    uint16_t flags;          /* Status flags */
    uint16_t crc16;          /* CRC16-CCITT over bytes [0..25] */
    uint32_t reserved;       /* Padding to 32 bytes */
} imu_frame_t;

_Static_assert(sizeof(imu_frame_t) == 32, "imu_frame_t must be 32 bytes");

static inline uint16_t imu_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif
