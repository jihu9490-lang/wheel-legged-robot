/**
 * @file    offline_detect.c
 * @brief   整机看门狗超时检测实现。
 */

#include "offline_detect.h"
#include "robot_params.h"
#include "main.h"

static uint32_t s_last_feed_ms[DEV_COUNT];
static uint8_t  s_seen_once[DEV_COUNT];

static uint32_t get_timeout_ms(detect_dev_id_t id)
{
    switch (id) {
    case DEV_IMU:
        return SAFETY_IMU_TIMEOUT_MS;
    case DEV_RC:
        return SAFETY_RC_TIMEOUT_MS;
    case DEV_WHEEL_L:
    case DEV_WHEEL_R:
    case DEV_HIP_L:
    case DEV_HIP_R:
        return SAFETY_MOTOR_TIMEOUT_MS;
    default:
        return 100U;
    }
}

void detect_init(void)
{
    for (uint8_t i = 0U; i < (uint8_t)DEV_COUNT; ++i) {
        s_last_feed_ms[i] = 0U;
        s_seen_once[i] = 0U;
    }
}

void detect_feed(detect_dev_id_t id)
{
    if ((uint8_t)id < (uint8_t)DEV_COUNT) {
        s_last_feed_ms[id] = HAL_GetTick();
        s_seen_once[id] = 1U;
    }
}

void detect_feed_tick(detect_dev_id_t id, uint32_t tick_ms)
{
    if (((uint8_t)id < (uint8_t)DEV_COUNT) && (tick_ms != 0U)) {
        s_last_feed_ms[id] = tick_ms;
        s_seen_once[id] = 1U;
    }
}

uint8_t detect_is_online(detect_dev_id_t id, uint32_t now_ms)
{
    if ((uint8_t)id >= (uint8_t)DEV_COUNT) {
        return 0U;
    }
    if (s_seen_once[id] == 0U) {
        return 0U;
    }
    uint32_t age = now_ms - s_last_feed_ms[id];
    return (age <= get_timeout_ms(id)) ? 1U : 0U;
}
