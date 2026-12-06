/**
 * @file    telemetry_task.c
 * @brief   100 Hz VOFA+ JustFloat 16 通道实时录波任务（含 USB_DEVICE 初始化）。
 */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"

#include "bsp_vofa.h"
#include "robot_shared.h"

extern void MX_USB_DEVICE_Init(void);

void Telemetry_Task_Entry(void *argument)
{
    (void)argument;

    /* 关键：覆写弱函数后必须显式保留 CubeMX 生成的 USB CDC 初始化 */
    MX_USB_DEVICE_Init();
    bsp_vofa_init();

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        telem_snapshot_t ts;
        shared_read_telem(&ts);

        float ch[VOFA_CHANNEL_COUNT];
        ch[0]  = ts.pitch_deg;
        ch[1]  = ts.roll_deg;
        ch[2]  = ts.yaw_deg;
        ch[3]  = ts.dx;
        ch[4]  = ts.H_L_mm;
        ch[5]  = ts.H_R_mm;
        ch[6]  = ts.tau_wL;
        ch[7]  = ts.tau_wR;
        ch[8]  = ts.tau_hL;
        ch[9]  = ts.tau_hR;
        ch[10] = ts.theta1_L_deg;
        ch[11] = ts.theta1_R_deg;
        ch[12] = ts.vbat;
        ch[13] = (float)ts.fsm_state;
        ch[14] = (float)ts.fault_flags;
        ch[15] = (float)ts.ctrl_dt_us;

        bsp_vofa_send_justfloat(ch);

        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10U));
    }
}
