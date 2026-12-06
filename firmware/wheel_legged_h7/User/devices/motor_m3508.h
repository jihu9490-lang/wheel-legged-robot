/**
 * @file    motor_m3508.h
 * @brief   大疆 M3508 + C620 电调 FDCAN1 协议编解码与左右极性映射。
 */

#ifndef USER_DEVICES_MOTOR_M3508_H
#define USER_DEVICES_MOTOR_M3508_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WHEEL_LEFT  = 0,
    WHEEL_RIGHT = 1
} wheel_side_t;

typedef struct {
    uint16_t ecd;
    uint16_t last_ecd;
    uint16_t offset_ecd;
    int32_t  round_cnt;
    int16_t  raw_rpm;
    int16_t  current_raw;
    uint8_t  temp_c;
    uint8_t  inited;
    float    wheel_pos_rad;    /**< 经极性映射后的轮输出轴累计角 (rad，前进为正) */
    float    wheel_vel_rad_s;  /**< 经极性映射后的轮输出轴角速度 (rad/s，前进为正) */
    uint32_t rx_tick_ms;
} m3508_fb_t;

void motor_m3508_init(void);
void motor_m3508_rx_callback(uint32_t std_id, const uint8_t data[8]);
void motor_m3508_get_fb(wheel_side_t side, m3508_fb_t *out);
uint32_t motor_m3508_get_last_rx_ms(wheel_side_t side);
void motor_m3508_send_torque(float tau_wheel_L, float tau_wheel_R);
void motor_m3508_send_zero(void);

#ifdef __cplusplus
}
#endif

#endif /* USER_DEVICES_MOTOR_M3508_H */
