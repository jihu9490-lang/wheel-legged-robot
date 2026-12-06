/**
 * @file    bsp_fdcan.h
 * @brief   STM32H7 FDCAN1 / FDCAN2 经典 CAN 驱动封装。
 */

#ifndef USER_BSP_BSP_FDCAN_H
#define USER_BSP_BSP_FDCAN_H

#include "fdcan.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*fdcan_rx_cb_t)(uint32_t std_id, const uint8_t data[8]);

void bsp_fdcan_register_callbacks(fdcan_rx_cb_t can1_cb, fdcan_rx_cb_t can2_cb);
uint8_t bsp_fdcan_init(void);
uint8_t bsp_fdcan_send_std(FDCAN_HandleTypeDef *hfdcan, uint32_t std_id, const uint8_t data[8]);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_FDCAN_H */
