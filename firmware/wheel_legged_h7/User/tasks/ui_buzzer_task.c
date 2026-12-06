/**
 * @file    ui_buzzer_task.c
 * @brief   20 Hz 无源蜂鸣器状态音提示与 FreeRTOS 各任务堆栈水位监测任务。
 */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"

#include "bsp_buzzer.h"
#include "robot_shared.h"

extern osThreadId_t Telemetry_TaskHandle;
extern osThreadId_t INS_TaskHandle;
extern osThreadId_t RobotCtrl_TaskHandle;
extern osThreadId_t Safety_Cmd_TaskHandle;
extern osThreadId_t UI_Buzzer_TaskHandle;

static void play_boot_jingle(void)
{
    bsp_buzzer_set(1046U, 20U);
    osDelay(80U);
    bsp_buzzer_set(1318U, 20U);
    osDelay(80U);
    bsp_buzzer_set(1568U, 20U);
    osDelay(100U);
    bsp_buzzer_off();
}

void UI_Buzzer_Task_Entry(void *argument)
{
    (void)argument;

    bsp_buzzer_init();
    play_boot_jingle();

    uint32_t tick_cnt = 0U;
    uint8_t calib_beep_seq = 0U;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        telem_snapshot_t ts;
        shared_read_telem(&ts);

        if (shared_consume_calib_beep() != 0U) {
            calib_beep_seq = 6U; /* 持续约 300ms 的双短鸣 */
        }

        if (calib_beep_seq > 0U) {
            if ((calib_beep_seq == 6U) || (calib_beep_seq == 5U) ||
                (calib_beep_seq == 2U) || (calib_beep_seq == 1U)) {
                bsp_buzzer_set(2000U, 25U);
            } else {
                bsp_buzzer_off();
            }
            calib_beep_seq--;
        } else if ((ts.fault_flags & (FAULT_TILT_ESTOP | FAULT_DM4310_ERR | FAULT_VBAT_LOW |
                                      FAULT_CTRL_TIMEOUT | FAULT_STACK_OR_MALLOC)) != 0UL) {
            /* 严重故障/急停：间歇高音报警 */
            if ((tick_cnt % 10U) < 4U) {
                bsp_buzzer_set(2400U, 30U);
            } else {
                bsp_buzzer_off();
            }
        } else if (ts.vbat_warn != 0U) {
            /* 低电提醒：每 2 秒短滴一声 */
            if ((tick_cnt % 40U) < 2U) {
                bsp_buzzer_set(1600U, 20U);
            } else {
                bsp_buzzer_off();
            }
        } else {
            bsp_buzzer_off();
        }

        /* 每 1 秒统计各任务最小剩余栈空间（Words） */
        tick_cnt++;
        if ((tick_cnt % 20U) == 0U) {
            if (INS_TaskHandle != NULL) {
                shared_set_stack_hwm(0U, (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)INS_TaskHandle));
            }
            if (RobotCtrl_TaskHandle != NULL) {
                shared_set_stack_hwm(1U, (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)RobotCtrl_TaskHandle));
            }
            if (Safety_Cmd_TaskHandle != NULL) {
                shared_set_stack_hwm(2U, (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)Safety_Cmd_TaskHandle));
            }
            if (Telemetry_TaskHandle != NULL) {
                shared_set_stack_hwm(3U, (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)Telemetry_TaskHandle));
            }
            if (UI_Buzzer_TaskHandle != NULL) {
                shared_set_stack_hwm(4U, (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)UI_Buzzer_TaskHandle));
            }
        }

        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50U));
    }
}
