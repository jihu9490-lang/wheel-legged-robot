/**
 * @file    ins_task.c
 * @brief   1 kHz BMI088 采集、Mahony 姿态解算、恒温加热与链式唤醒控制环任务。
 */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"

#include "bsp_dwt.h"
#include "bsp_bmi088.h"
#include "mahony_ahrs.h"
#include "robot_params.h"
#include "offline_detect.h"
#include "robot_shared.h"
#include <math.h>

extern osThreadId_t RobotCtrl_TaskHandle;

static void apply_install_spin(const float in[3], float out[3])
{
    static const float spin[3][3] = BMI088_BOARD_SPIN_MATRIX;
    out[0] = spin[0][0] * in[0] + spin[0][1] * in[1] + spin[0][2] * in[2];
    out[1] = spin[1][0] * in[0] + spin[1][1] * in[1] + spin[1][2] * in[2];
    out[2] = spin[2][0] * in[0] + spin[2][1] * in[1] + spin[2][2] * in[2];
}

void INS_Task_Entry(void *argument)
{
    (void)argument;

    bsp_dwt_init(480000000UL);
    bsp_bmi088_heater_init();

    /* 初始化 BMI088（失败时重试至多 5 次，避免上电瞬态 SPI 未就绪） */
    uint8_t imu_ok = 0U;
    for (uint8_t retry = 0U; retry < 5U; ++retry) {
        if (bsp_bmi088_init() != 0U) {
            imu_ok = 1U;
            break;
        }
        osDelay(20U);
    }

    mahony_ahrs_t ahrs;
    mahony_init(&ahrs);

    float gyro_bias[3] = { 0.0f, 0.0f, 0.0f };
    double gyro_sum[3] = { 0.0, 0.0, 0.0 };
    double acc_sum[3]  = { 0.0, 0.0, 0.0 };
    const uint32_t cal_samples = 1500U;
    uint32_t cal_cnt = 0U;
    uint8_t cal_done = 0U;
    uint32_t loop_cnt = 0U;
    uint32_t imu_seq = 0U;

    uint32_t last_cyc = bsp_dwt_get_cyc();
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bmi088_raw_data_t raw;
        if (imu_ok != 0U) {
            bsp_bmi088_read(&raw);
        } else {
            raw.accel[0] = 0.0f;
            raw.accel[1] = 0.0f;
            raw.accel[2] = ROBOT_GRAVITY;
            raw.gyro[0] = 0.0f;
            raw.gyro[1] = 0.0f;
            raw.gyro[2] = 0.0f;
            raw.temp_c = 25.0f;
        }

        float acc[3];
        float gyro[3];
        apply_install_spin(raw.accel, acc);
        apply_install_spin(raw.gyro, gyro);

        float dt = bsp_dwt_get_dt(&last_cyc);
        if ((dt < 0.0002f) || (dt > 0.01f)) {
            dt = 0.001f;
        }

        if (cal_done == 0U) {
            gyro_sum[0] += (double)gyro[0];
            gyro_sum[1] += (double)gyro[1];
            gyro_sum[2] += (double)gyro[2];
            acc_sum[0]  += (double)acc[0];
            acc_sum[1]  += (double)acc[1];
            acc_sum[2]  += (double)acc[2];
            cal_cnt++;

            if (cal_cnt >= cal_samples) {
                gyro_bias[0] = (float)(gyro_sum[0] / (double)cal_cnt);
                gyro_bias[1] = (float)(gyro_sum[1] / (double)cal_cnt);
                gyro_bias[2] = (float)(gyro_sum[2] / (double)cal_cnt);

                float acc_avg[3] = {
                    (float)(acc_sum[0] / (double)cal_cnt),
                    (float)(acc_sum[1] / (double)cal_cnt),
                    (float)(acc_sum[2] / (double)cal_cnt)
                };
                mahony_reset_from_accel(&ahrs, acc_avg);
                cal_done = 1U;
            }
        } else {
            gyro[0] -= gyro_bias[0];
            gyro[1] -= gyro_bias[1];
            gyro[2] -= gyro_bias[2];
            mahony_update(&ahrs, gyro, acc, dt);
        }

        /* 100 Hz 分频调用 IMU 恒温控制（默认 IMU_HEATER_ENABLE_DEFAULT==0 关闭） */
        loop_cnt++;
        if ((loop_cnt % 10U) == 0U) {
            bsp_bmi088_heater_update(raw.temp_c, (uint8_t)IMU_HEATER_ENABLE_DEFAULT);
        }

        imu_snapshot_t snap;
        snap.pitch  = ahrs.pitch;
        snap.roll   = ahrs.roll;
        snap.yaw    = ahrs.yaw_unwrapped;
        snap.dpitch = gyro[1];
        snap.droll  = gyro[0];
        snap.dyaw   = gyro[2];
        snap.acc_z  = acc[2];
        snap.temp_c = raw.temp_c;
        snap.ready  = (imu_ok != 0U) ? cal_done : 0U;
        snap.seq    = ++imu_seq;
        shared_write_imu(&snap);

        if (imu_ok != 0U) {
            detect_feed(DEV_IMU);
        }

        if (RobotCtrl_TaskHandle != NULL) {
            (void)xTaskNotifyGive((TaskHandle_t)RobotCtrl_TaskHandle);
        }

        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1U));
    }
}
