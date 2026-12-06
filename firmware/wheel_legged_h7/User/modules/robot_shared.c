/**
 * @file    robot_shared.c
 * @brief   FreeRTOS 任务间零阻塞原子快照共享与紧急停机实现。
 */

#include "robot_shared.h"
#include "motor_m3508.h"
#include "motor_dm4310.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static imu_snapshot_t   s_imu_snap;
static cmd_snapshot_t   s_cmd_snap;
static telem_snapshot_t s_telem_snap;
static uint32_t s_fault_flags = FAULT_NONE;
static uint32_t s_sticky_fault_bits = FAULT_NONE;
static float    s_vbat_v = 24.0f;
static uint8_t  s_vbat_warn = 0U;
static uint8_t  s_calib_beep_pending = 0U;
static uint32_t s_stack_hwm[5];

void shared_init(void)
{
    memset(&s_imu_snap, 0, sizeof(s_imu_snap));
    memset(&s_cmd_snap, 0, sizeof(s_cmd_snap));
    memset(&s_telem_snap, 0, sizeof(s_telem_snap));
    s_cmd_snap.H_ref = 0.20f;
    s_fault_flags = FAULT_NONE;
    s_sticky_fault_bits = FAULT_NONE;
    s_vbat_v = 24.0f;
    s_vbat_warn = 0U;
    s_calib_beep_pending = 0U;
    memset(s_stack_hwm, 0, sizeof(s_stack_hwm));
}

void shared_write_imu(const imu_snapshot_t *src)
{
    if (src == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    s_imu_snap = *src;
    taskEXIT_CRITICAL();
}

void shared_read_imu(imu_snapshot_t *dst)
{
    if (dst == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *dst = s_imu_snap;
    taskEXIT_CRITICAL();
}

void shared_write_cmd(const cmd_snapshot_t *src)
{
    if (src == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    s_cmd_snap = *src;
    taskEXIT_CRITICAL();
}

void shared_read_cmd(cmd_snapshot_t *dst)
{
    if (dst == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *dst = s_cmd_snap;
    taskEXIT_CRITICAL();
}

void shared_write_fault(uint32_t flags)
{
    taskENTER_CRITICAL();
    s_fault_flags = flags | s_sticky_fault_bits;
    taskEXIT_CRITICAL();
}

void shared_set_fault_bit(uint32_t bit)
{
    taskENTER_CRITICAL();
    s_sticky_fault_bits |= bit;
    s_fault_flags |= bit;
    taskEXIT_CRITICAL();
}

uint32_t shared_read_fault(void)
{
    uint32_t flags;
    taskENTER_CRITICAL();
    flags = s_fault_flags;
    taskEXIT_CRITICAL();
    return flags;
}

void shared_write_vbat(float vbat, uint8_t warn_flag)
{
    taskENTER_CRITICAL();
    s_vbat_v = vbat;
    s_vbat_warn = warn_flag;
    taskEXIT_CRITICAL();
}

void shared_read_vbat(float *vbat, uint8_t *warn_flag)
{
    taskENTER_CRITICAL();
    if (vbat != NULL) {
        *vbat = s_vbat_v;
    }
    if (warn_flag != NULL) {
        *warn_flag = s_vbat_warn;
    }
    taskEXIT_CRITICAL();
}

void shared_write_telem(const telem_snapshot_t *src)
{
    if (src == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    s_telem_snap = *src;
    taskEXIT_CRITICAL();
}

void shared_read_telem(telem_snapshot_t *dst)
{
    if (dst == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *dst = s_telem_snap;
    taskEXIT_CRITICAL();
}

void shared_set_calib_beep(void)
{
    taskENTER_CRITICAL();
    s_calib_beep_pending = 1U;
    taskEXIT_CRITICAL();
}

uint8_t shared_consume_calib_beep(void)
{
    uint8_t flag;
    taskENTER_CRITICAL();
    flag = s_calib_beep_pending;
    s_calib_beep_pending = 0U;
    taskEXIT_CRITICAL();
    return flag;
}

void shared_set_stack_hwm(uint8_t idx, uint32_t words)
{
    if (idx < 5U) {
        taskENTER_CRITICAL();
        s_stack_hwm[idx] = words;
        taskEXIT_CRITICAL();
    }
}

uint32_t shared_get_stack_hwm(uint8_t idx)
{
    uint32_t words = 0U;
    if (idx < 5U) {
        taskENTER_CRITICAL();
        words = s_stack_hwm[idx];
        taskEXIT_CRITICAL();
    }
    return words;
}

void robot_emergency_stop_now(void)
{
    motor_m3508_send_zero();
    motor_dm4310_disable_all();
}
