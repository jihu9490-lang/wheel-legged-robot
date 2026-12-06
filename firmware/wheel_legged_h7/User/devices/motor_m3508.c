/**
 * @file    motor_m3508.c
 * @brief   大疆 M3508 + C620 电调协议实现（含多圈计数、符号映射与电流限幅）。
 */

#include "motor_m3508.h"
#include "bsp_fdcan.h"
#include "robot_params.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static m3508_fb_t s_wheel_fb[2];

static float get_wheel_sign(wheel_side_t side)
{
    return (side == WHEEL_LEFT) ? SIGN_WHEEL_L : SIGN_WHEEL_R;
}

static int16_t torque_to_c620_cmd(float tau_signed, float sign)
{
    if (tau_signed > WHEEL_TAU_MAX) {
        tau_signed = WHEEL_TAU_MAX;
    } else if (tau_signed < -WHEEL_TAU_MAX) {
        tau_signed = -WHEEL_TAU_MAX;
    }

    float tau_raw = tau_signed * sign;
    float current_a = tau_raw / M3508_KT_WHEEL;
    if (current_a > C620_CURRENT_LIMIT_A) {
        current_a = C620_CURRENT_LIMIT_A;
    } else if (current_a < -C620_CURRENT_LIMIT_A) {
        current_a = -C620_CURRENT_LIMIT_A;
    }

    float cmd_f = current_a * ((float)C620_CMD_LIMIT / C620_CURRENT_LIMIT_A);
    if (cmd_f > (float)C620_CMD_LIMIT) {
        cmd_f = (float)C620_CMD_LIMIT;
    } else if (cmd_f < -(float)C620_CMD_LIMIT) {
        cmd_f = -(float)C620_CMD_LIMIT;
    }
    return (int16_t)cmd_f;
}

void motor_m3508_init(void)
{
    memset(s_wheel_fb, 0, sizeof(s_wheel_fb));
}

void motor_m3508_rx_callback(uint32_t std_id, const uint8_t data[8])
{
    wheel_side_t side;
    if (std_id == C620_LEFT_RX_ID) {
        side = WHEEL_LEFT;
    } else if (std_id == C620_RIGHT_RX_ID) {
        side = WHEEL_RIGHT;
    } else {
        return;
    }

    m3508_fb_t *m = &s_wheel_fb[side];
    uint16_t ecd = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    int16_t rpm  = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    int16_t cur  = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

    if (m->inited == 0U) {
        m->offset_ecd = ecd;
        m->last_ecd = ecd;
        m->round_cnt = 0;
        m->inited = 1U;
    } else {
        int32_t delta = (int32_t)ecd - (int32_t)m->last_ecd;
        if (delta > 4096) {
            m->round_cnt--;
        } else if (delta < -4096) {
            m->round_cnt++;
        }
        m->last_ecd = ecd;
    }

    m->ecd = ecd;
    m->raw_rpm = rpm;
    m->current_raw = cur;
    m->temp_c = data[6];

    float sign = get_wheel_sign(side);
    int32_t total_ecd = m->round_cnt * 8192 + (int32_t)ecd - (int32_t)m->offset_ecd;
    m->wheel_pos_rad = sign * ((float)total_ecd / 8192.0f) * (MATH_TWO_PI_F / M3508_GEAR_RATIO);
    m->wheel_vel_rad_s = sign * (((float)rpm * MATH_TWO_PI_F) / 60.0f) / M3508_GEAR_RATIO;
    m->rx_tick_ms = HAL_GetTick();
}

void motor_m3508_get_fb(wheel_side_t side, m3508_fb_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out = s_wheel_fb[side];
    taskEXIT_CRITICAL();
}

uint32_t motor_m3508_get_last_rx_ms(wheel_side_t side)
{
    uint32_t tick;
    taskENTER_CRITICAL();
    tick = s_wheel_fb[side].rx_tick_ms;
    taskEXIT_CRITICAL();
    return tick;
}

void motor_m3508_send_torque(float tau_wheel_L, float tau_wheel_R)
{
    int16_t cmd_L = torque_to_c620_cmd(tau_wheel_L, SIGN_WHEEL_L);
    int16_t cmd_R = torque_to_c620_cmd(tau_wheel_R, SIGN_WHEEL_R);

    uint8_t tx[8] = {0};
    tx[0] = (uint8_t)((uint16_t)cmd_L >> 8);
    tx[1] = (uint8_t)((uint16_t)cmd_L & 0xFFU);
    tx[2] = (uint8_t)((uint16_t)cmd_R >> 8);
    tx[3] = (uint8_t)((uint16_t)cmd_R & 0xFFU);

    (void)bsp_fdcan_send_std(&hfdcan1, C620_TX_ID, tx);
}

void motor_m3508_send_zero(void)
{
    static const uint8_t zeros[8] = {0U};
    (void)bsp_fdcan_send_std(&hfdcan1, C620_TX_ID, zeros);
}
