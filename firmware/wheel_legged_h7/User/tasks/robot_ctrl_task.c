/**
 * @file    robot_ctrl_task.c
 * @brief   1 kHz 链式同步主控制环：整机状态机、四连杆 FK、解耦 VMC、LQR 与 CAN 下发。
 */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"

#include "bsp_dwt.h"
#include "bsp_fdcan.h"
#include "motor_m3508.h"
#include "motor_dm4310.h"
#include "robot_params.h"
#include "robot_shared.h"
#include "robot_fsm.h"

static void can1_rx_dispatch(uint32_t std_id, const uint8_t data[8])
{
    motor_m3508_rx_callback(std_id, data);
}

static void can2_rx_dispatch(uint32_t std_id, const uint8_t data[8])
{
    motor_dm4310_rx_callback(std_id, data);
}

void RobotCtrl_Task_Entry(void *argument)
{
    (void)argument;

    motor_m3508_init();
    motor_dm4310_init();
    bsp_fdcan_register_callbacks(can1_rx_dispatch, can2_rx_dispatch);
    (void)bsp_fdcan_init();

    robot_fsm_t fsm;
    robot_fsm_init(&fsm);

    /* 上电强制连续发送安全失能/零力矩帧 */
    for (uint8_t i = 0U; i < 5U; ++i) {
        motor_m3508_send_zero();
        motor_dm4310_disable_all();
        osDelay(2U);
    }

    uint8_t prev_hip_enable = 0U;
    uint8_t enable_burst_cnt = 0U;
    uint32_t last_cyc = bsp_dwt_get_cyc();

    for (;;) {
        uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3U));
        uint32_t t_start_us = bsp_dwt_get_us();
        uint32_t now_ms = HAL_GetTick();

        float dt = bsp_dwt_get_dt(&last_cyc);
        if ((dt < 0.0002f) || (dt > 0.02f)) {
            dt = 0.001f;
        }

        if (notified == 0UL) {
            /* INS 超过 3 ms 未通知（开机前 1500 ms 留给 BMI088 初始化重试）立即置超时并确保电机失能 */
            if (now_ms > 1500U) {
                shared_set_fault_bit(FAULT_CTRL_TIMEOUT);
            }
            motor_m3508_send_zero();
            motor_dm4310_disable_all();
            prev_hip_enable = 0U;
            continue;
        }

        imu_snapshot_t imu;
        cmd_snapshot_t cmd;
        m3508_fb_t wL, wR;
        dm4310_fb_t hL, hR;

        shared_read_imu(&imu);
        shared_read_cmd(&cmd);
        motor_m3508_get_fb(WHEEL_LEFT, &wL);
        motor_m3508_get_fb(WHEEL_RIGHT, &wR);
        motor_dm4310_get_fb(HIP_LEFT, &hL);
        motor_dm4310_get_fb(HIP_RIGHT, &hR);
        uint32_t faults = shared_read_fault();

        ctrl_output_t out;
        uint8_t hip_enable = 0U;
        robot_fsm_step(&fsm, now_ms, dt, &imu, &wL, &wR, &hL, &hR, &cmd, faults, &out, &hip_enable);

        if (hip_enable == 0U) {
            motor_m3508_send_zero();
            motor_dm4310_disable_all();
            prev_hip_enable = 0U;
            enable_burst_cnt = 0U;
        } else {
            if (prev_hip_enable == 0U) {
                enable_burst_cnt = 3U;
            }
            if (enable_burst_cnt > 0U) {
                motor_dm4310_enable(HIP_LEFT);
                motor_dm4310_enable(HIP_RIGHT);
                enable_burst_cnt--;
            } else {
                /* MIT 纯力矩模式：kp=0, kd=0.05 轻微阻尼防高频震颤 */
                motor_dm4310_send_mit(HIP_LEFT,  0.0f, 0.0f, 0.0f, 0.05f, out.tau_hip_L);
                motor_dm4310_send_mit(HIP_RIGHT, 0.0f, 0.0f, 0.0f, 0.05f, out.tau_hip_R);
            }
            motor_m3508_send_torque(out.tau_wheel_L, out.tau_wheel_R);
            prev_hip_enable = 1U;
        }

        float vbat = 24.0f;
        uint8_t vwarn = 0U;
        shared_read_vbat(&vbat, &vwarn);

        telem_snapshot_t ts;
        ts.pitch_deg    = imu.pitch * RAD_TO_DEG_F;
        ts.roll_deg     = imu.roll * RAD_TO_DEG_F;
        ts.yaw_deg      = imu.yaw * RAD_TO_DEG_F;
        ts.dx           = 0.5f * (wL.wheel_vel_rad_s + wR.wheel_vel_rad_s) * ROBOT_R_WHEEL;
        ts.H_L_mm       = out.H_L * 1000.0f;
        ts.H_R_mm       = out.H_R * 1000.0f;
        ts.tau_wL       = out.tau_wheel_L;
        ts.tau_wR       = out.tau_wheel_R;
        ts.tau_hL       = out.tau_hip_L;
        ts.tau_hR       = out.tau_hip_R;
        ts.theta1_L_deg = (hL.q_signed - fsm.theta1_offset_L) * RAD_TO_DEG_F;
        ts.theta1_R_deg = (hR.q_signed - fsm.theta1_offset_R) * RAD_TO_DEG_F;
        ts.vbat         = vbat;
        ts.fsm_state    = fsm.state;
        ts.fault_flags  = faults;
        ts.ctrl_dt_us   = bsp_dwt_get_us() - t_start_us;
        ts.calib_done   = fsm.calib_done;
        ts.just_calibrated_beep = 0U;
        ts.vbat_warn    = vwarn;
        shared_write_telem(&ts);
    }
}
