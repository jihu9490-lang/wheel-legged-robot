/**
 * @file    offline_detect.h
 * @brief   整机传感器与执行器看门狗超时检测模块。
 */

#ifndef USER_MODULES_OFFLINE_DETECT_H
#define USER_MODULES_OFFLINE_DETECT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DEV_IMU = 0,
    DEV_RC,
    DEV_WHEEL_L,
    DEV_WHEEL_R,
    DEV_HIP_L,
    DEV_HIP_R,
    DEV_COUNT
} detect_dev_id_t;

void detect_init(void);
void detect_feed(detect_dev_id_t id);
void detect_feed_tick(detect_dev_id_t id, uint32_t tick_ms);
uint8_t detect_is_online(detect_dev_id_t id, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* USER_MODULES_OFFLINE_DETECT_H */
