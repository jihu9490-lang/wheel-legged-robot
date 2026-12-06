/**
 * @file    bsp_rc.h
 * @brief   UART5 (PD2) 通用遥控接收机驱动（预留 DBUS / SBUS 多协议切换）。
 */

#ifndef USER_BSP_BSP_RC_H
#define USER_BSP_BSP_RC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RC_SW_UNKNOWN = 0,
    RC_SW_UP      = 1,
    RC_SW_DOWN    = 2,
    RC_SW_MID     = 3
} rc_switch_t;

typedef struct {
    float vx_norm;      /**< 归一化前后指令 [-1.0, 1.0] */
    float yaw_norm;     /**< 归一化转向指令 [-1.0, 1.0]，左转为正 */
    float leg_norm;     /**< 归一化腿长指令 [-1.0, 1.0]，伸腿为正 */
    rc_switch_t sw_l;   /**< 左拨杆（预留） */
    rc_switch_t sw_r;   /**< 右拨杆（主控解锁档位） */
    uint8_t valid;      /**< 1=帧校验有效，0=未收到或错帧 */
    uint32_t rx_tick_ms;/**< 最近一次收到有效帧的 HAL_GetTick 时间戳 */
} rc_input_t;

void bsp_rc_init(void);
void bsp_rc_get_input(rc_input_t *out);
uint32_t bsp_rc_get_last_rx_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* USER_BSP_BSP_RC_H */
