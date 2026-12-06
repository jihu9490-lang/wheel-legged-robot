/**
 * @file    safety_cmd_task.c
 * @brief   200 Hz 遥控指令平滑、看门狗巡检、倾倒与 6S 锂电欠压联锁保护任务。
 */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"

#include "bsp_rc.h"
#include "bsp_adc.h"
#include "motor_m3508.h"
#include "motor_dm4310.h"
#include "robot_params.h"
#include "offline_detect.h"
#include "robot_shared.h"
#include <math.h>

static float apply_deadband(float v, float db)
{
    if (fabsf(v) < db) {
        return 0.0f;
    }
    return v;
}

static float ramp_step(float cur, float target, float max_delta)
{
    float diff = target - cur;
    if (diff > max_delta) {
        return cur + max_delta;
    }
    if (diff < -max_delta) {
        return cur - max_delta;
    }
    return target;
}

void Safety_Cmd_Task_Entry(void *argument)
{
    (void)argument;

    detect_init();
    bsp_rc_init();
    bsp_adc_init();

    float v_ref_smooth    = 0.0f;
    float dyaw_ref_smooth = 0.0f;
    float H_ref_smooth    = LEG_H_DEFAULT;

    uint32_t tilt_hold_ms = 0U;
    uint32_t vbat_low_ms  = 0U;
    uint8_t  key_cnt      = 0U;
    uint8_t  key_pressed_latched = 0U;

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        uint32_t now_ms = HAL_GetTick();
        const float dt = 0.005f;

        /* 1. 将各路 RX 时间戳喂入看门狗 */
        detect_feed_tick(DEV_RC, bsp_rc_get_last_rx_ms());
        detect_feed_tick(DEV_WHEEL_L, motor_m3508_get_last_rx_ms(WHEEL_LEFT));
        detect_feed_tick(DEV_WHEEL_R, motor_m3508_get_last_rx_ms(WHEEL_RIGHT));
        detect_feed_tick(DEV_HIP_L, motor_dm4310_get_last_rx_ms(HIP_LEFT));
        detect_feed_tick(DEV_HIP_R, motor_dm4310_get_last_rx_ms(HIP_RIGHT));

        uint32_t faults = FAULT_NONE;
        if (detect_is_online(DEV_IMU, now_ms) == 0U) {
            faults |= FAULT_IMU_OFFLINE;
        }
        if ((ALLOW_BENCH_NO_RC_TEST == 0) && (detect_is_online(DEV_RC, now_ms) == 0U)) {
            faults |= FAULT_RC_OFFLINE;
        }
        if (detect_is_online(DEV_WHEEL_L, now_ms) == 0U) {
            faults |= FAULT_WHEEL_L_OFFLINE;
        }
        if (detect_is_online(DEV_WHEEL_R, now_ms) == 0U) {
            faults |= FAULT_WHEEL_R_OFFLINE;
        }
        if (detect_is_online(DEV_HIP_L, now_ms) == 0U) {
            faults |= FAULT_HIP_L_OFFLINE;
        }
        if (detect_is_online(DEV_HIP_R, now_ms) == 0U) {
            faults |= FAULT_HIP_R_OFFLINE;
        }

        /* 2. DM4310 硬件错误码检查 */
        dm4310_fb_t hL, hR;
        motor_dm4310_get_fb(HIP_LEFT, &hL);
        motor_dm4310_get_fb(HIP_RIGHT, &hR);
        if ((hL.err_code >= 0x08U) || (hR.err_code >= 0x08U)) {
            faults |= FAULT_DM4310_ERR;
        }

        /* 3. IMU 倾倒保护 */
        imu_snapshot_t imu;
        shared_read_imu(&imu);
        if ((imu.ready != 0U) &&
            ((fabsf(imu.pitch) > SAFETY_ESTOP_PITCH_RAD) || (fabsf(imu.roll) > SAFETY_ESTOP_ROLL_RAD))) {
            tilt_hold_ms += 5U;
            if (tilt_hold_ms >= SAFETY_TILT_HOLD_MS) {
                faults |= FAULT_TILT_ESTOP;
            }
        } else {
            tilt_hold_ms = 0U;
        }

        /* 4. 6S 电池欠压保护（上电前 2s 跳过避开 ADC 初始爬坡） */
        float vbat = bsp_adc_get_vbat();
        uint8_t vbat_warn = (vbat < SAFETY_VBAT_WARN_V) ? 1U : 0U;
        if ((now_ms > 2000U) && (vbat > 5.0f) && (vbat < SAFETY_VBAT_CUTOFF_V)) {
            vbat_low_ms += 5U;
            if (vbat_low_ms >= 1000U) {
                faults |= FAULT_VBAT_LOW;
            }
        } else {
            vbat_low_ms = 0U;
        }
        shared_write_vbat(vbat, vbat_warn);
        shared_write_fault(faults);

        /* 5. KEY (PA15) 低电平有效按键消抖 */
        uint8_t key_trigger = 0U;
        if (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) {
            if (key_cnt < 10U) {
                key_cnt++;
            }
            if ((key_cnt == 6U) && (key_pressed_latched == 0U)) {
                key_trigger = 1U;
                key_pressed_latched = 1U;
            }
        } else {
            key_cnt = 0U;
            key_pressed_latched = 0U;
        }

        /* 6. 遥控器协议映射与死区斜坡滤波 */
        rc_input_t rc;
        bsp_rc_get_input(&rc);

        float v_target    = 0.0f;
        float dyaw_target = 0.0f;
        float H_target    = LEG_H_DEFAULT;

        uint8_t rc_ok = (detect_is_online(DEV_RC, now_ms) != 0U) && (rc.valid != 0U);
        cmd_snapshot_t cmd = {0};

        if (rc_ok != 0U) {
            v_target    = apply_deadband(rc.vx_norm, 0.05f) * 1.5f;   /* 最大 1.5 m/s */
            dyaw_target = apply_deadband(rc.yaw_norm, 0.05f) * 2.5f;  /* 最大 2.5 rad/s */
            H_target    = LEG_H_DEFAULT + apply_deadband(rc.leg_norm, 0.08f) * 0.04f;

            if (rc.sw_r == RC_SW_MID) {
                cmd.want_armed = 1U;
            } else if (rc.sw_r == RC_SW_UP) {
                cmd.want_armed = 1U;
                cmd.want_jump  = 1U;
            } else {
                cmd.want_armed = 0U;
            }

            if ((rc.sw_r == RC_SW_DOWN) && ((rc.sw_l == RC_SW_UP) || (key_trigger != 0U))) {
                cmd.want_calib = 1U;
            }
            cmd.estop_req = 0U;
        } else {
            cmd.want_armed = 0U;
            cmd.want_calib = key_trigger;
            cmd.estop_req  = (ALLOW_BENCH_NO_RC_TEST == 0) ? 1U : 0U;
        }

        v_ref_smooth    = ramp_step(v_ref_smooth, v_target, 3.0f * dt);
        dyaw_ref_smooth = ramp_step(dyaw_ref_smooth, dyaw_target, 6.0f * dt);
        H_ref_smooth    = ramp_step(H_ref_smooth, H_target, 0.15f * dt);

        cmd.v_ref    = v_ref_smooth;
        cmd.dyaw_ref = dyaw_ref_smooth;
        cmd.H_ref    = H_ref_smooth;
        shared_write_cmd(&cmd);

        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5U));
    }
}
