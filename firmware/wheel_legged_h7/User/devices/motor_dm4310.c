/**
 * @file    motor_dm4310.c
 * @brief   达妙 DM-J4310 V1.2 MIT 模式协议编解码实现。
 */

#include "motor_dm4310.h"
#include "bsp_fdcan.h"
#include "robot_params.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static dm4310_fb_t s_hip_fb[2];

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float clamped = clamp_f(x, x_min, x_max);
    float max_int = (float)((1UL << bits) - 1UL);
    return (uint16_t)(((clamped - x_min) / span) * max_int + 0.5f);
}

static float uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float max_int = (float)((1UL << bits) - 1UL);
    return ((float)x_int * span / max_int) + x_min;
}

static uint32_t get_hip_tx_id(hip_side_t side)
{
    return (side == HIP_LEFT) ? DM4310_LEFT_TX_ID : DM4310_RIGHT_TX_ID;
}

static float get_hip_sign(hip_side_t side)
{
    return (side == HIP_LEFT) ? SIGN_HIP_L : SIGN_HIP_R;
}

static void send_dm_special_cmd(hip_side_t side, uint8_t cmd_byte)
{
    uint8_t frame[8] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, cmd_byte };
    (void)bsp_fdcan_send_std(&hfdcan2, get_hip_tx_id(side), frame);
}

void motor_dm4310_init(void)
{
    memset(s_hip_fb, 0, sizeof(s_hip_fb));
}

void motor_dm4310_rx_callback(uint32_t std_id, const uint8_t data[8])
{
    hip_side_t side;
    if (std_id == DM4310_LEFT_RX_ID) {
        side = HIP_LEFT;
    } else if (std_id == DM4310_RIGHT_RX_ID) {
        side = HIP_RIGHT;
    } else {
        return;
    }

    dm4310_fb_t *m = &s_hip_fb[side];
    uint16_t p_int = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    uint16_t v_int = (uint16_t)(((uint16_t)data[3] << 4) | ((uint16_t)data[4] >> 4));
    uint16_t t_int = (uint16_t)(((uint16_t)(data[4] & 0x0FU) << 8) | data[5]);

    m->err_code = (uint8_t)((data[0] >> 4) & 0x0FU);
    m->q_raw    = uint_to_float(p_int, -DM4310_P_MAX, DM4310_P_MAX, 16U);
    m->dq_raw   = uint_to_float(v_int, -DM4310_V_MAX, DM4310_V_MAX, 12U);
    m->tau_raw  = uint_to_float(t_int, -DM4310_T_MAX, DM4310_T_MAX, 12U);
    m->t_mos    = data[6];
    m->t_rotor  = data[7];

    float sign = get_hip_sign(side);
    m->q_signed   = sign * m->q_raw;
    m->dq_signed  = sign * m->dq_raw;
    m->tau_signed = sign * m->tau_raw;
    m->inited     = 1U;
    m->rx_tick_ms = HAL_GetTick();
}

void motor_dm4310_get_fb(hip_side_t side, dm4310_fb_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out = s_hip_fb[side];
    taskEXIT_CRITICAL();
}

uint32_t motor_dm4310_get_last_rx_ms(hip_side_t side)
{
    uint32_t tick;
    taskENTER_CRITICAL();
    tick = s_hip_fb[side].rx_tick_ms;
    taskEXIT_CRITICAL();
    return tick;
}

void motor_dm4310_enable(hip_side_t side)
{
    send_dm_special_cmd(side, 0xFCU);
}

void motor_dm4310_disable(hip_side_t side)
{
    send_dm_special_cmd(side, 0xFDU);
}

void motor_dm4310_clear_err(hip_side_t side)
{
    send_dm_special_cmd(side, 0xFBU);
}

void motor_dm4310_disable_all(void)
{
    send_dm_special_cmd(HIP_LEFT, 0xFDU);
    send_dm_special_cmd(HIP_RIGHT, 0xFDU);
}

void motor_dm4310_send_mit(hip_side_t side, float p_des, float v_des, float kp, float kd, float t_ff)
{
    float sign = get_hip_sign(side);
    float p_cmd = sign * p_des;
    float v_cmd = sign * v_des;
    float t_cmd = clamp_f(sign * clamp_f(t_ff, -JOINT_TAU_MAX, JOINT_TAU_MAX), -DM4310_T_MAX, DM4310_T_MAX);

    uint16_t p_int  = float_to_uint(p_cmd, -DM4310_P_MAX, DM4310_P_MAX, 16U);
    uint16_t v_int  = float_to_uint(v_cmd, -DM4310_V_MAX, DM4310_V_MAX, 12U);
    uint16_t kp_int = float_to_uint(kp, 0.0f, DM4310_KP_MAX, 12U);
    uint16_t kd_int = float_to_uint(kd, 0.0f, DM4310_KD_MAX, 12U);
    uint16_t t_int  = float_to_uint(t_cmd, -DM4310_T_MAX, DM4310_T_MAX, 12U);

    uint8_t frame[8];
    frame[0] = (uint8_t)(p_int >> 8);
    frame[1] = (uint8_t)(p_int & 0xFFU);
    frame[2] = (uint8_t)(v_int >> 4);
    frame[3] = (uint8_t)(((v_int & 0x0FU) << 4) | (kp_int >> 8));
    frame[4] = (uint8_t)(kp_int & 0xFFU);
    frame[5] = (uint8_t)(kd_int >> 4);
    frame[6] = (uint8_t)(((kd_int & 0x0FU) << 4) | (t_int >> 8));
    frame[7] = (uint8_t)(t_int & 0xFFU);

    (void)bsp_fdcan_send_std(&hfdcan2, get_hip_tx_id(side), frame);
}
