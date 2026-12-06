/**
 * @file    motor_dm4310.h
 * @brief   达妙 DM-J4310-2EC V1.2 FDCAN2 MIT 模式协议编解码与左右极性映射。
 */

#ifndef USER_DEVICES_MOTOR_DM4310_H
#define USER_DEVICES_MOTOR_DM4310_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HIP_LEFT  = 0,
    HIP_RIGHT = 1
} hip_side_t;

typedef struct {
    uint8_t  err_code;   /**< DM 状态码 (0=失能, 1=使能, >=8=过压/欠压/过流/MOS过温/线圈过温/丢信/过载) */
    uint8_t  t_mos;
    uint8_t  t_rotor;
    uint8_t  inited;
    float    q_raw;      /**< 原始反馈角度 (rad) */
    float    dq_raw;     /**< 原始反馈角速度 (rad/s) */
    float    tau_raw;    /**< 原始反馈力矩 (N*m) */
    float    q_signed;   /**< 经左右符号映射后的角度 (rad，伸腿为正) */
    float    dq_signed;  /**< 经左右符号映射后的角速度 (rad/s) */
    float    tau_signed; /**< 经左右符号映射后的力矩 (N*m) */
    uint32_t rx_tick_ms;
} dm4310_fb_t;

void motor_dm4310_init(void);
void motor_dm4310_rx_callback(uint32_t std_id, const uint8_t data[8]);
void motor_dm4310_get_fb(hip_side_t side, dm4310_fb_t *out);
uint32_t motor_dm4310_get_last_rx_ms(hip_side_t side);

void motor_dm4310_enable(hip_side_t side);
void motor_dm4310_disable(hip_side_t side);
void motor_dm4310_clear_err(hip_side_t side);
void motor_dm4310_disable_all(void);
void motor_dm4310_send_mit(hip_side_t side, float p_des, float v_des, float kp, float kd, float t_ff);

#ifdef __cplusplus
}
#endif

#endif /* USER_DEVICES_MOTOR_DM4310_H */
