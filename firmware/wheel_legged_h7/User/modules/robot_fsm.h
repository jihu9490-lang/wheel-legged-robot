/**
 * @file    robot_fsm.h
 * @brief   整机安全运行状态机（失能 -> 30°标零 -> 软起身 -> 平衡巡航 -> 跳跃 -> 急停）。
 */

#ifndef USER_MODULES_ROBOT_FSM_H
#define USER_MODULES_ROBOT_FSM_H

#include "robot_shared.h"
#include "lqr_vmc.h"
#include "jump_fsm.h"
#include "motor_m3508.h"
#include "motor_dm4310.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    robot_fsm_state_t state;
    uint32_t state_enter_ms;
    uint8_t  calib_done;
    uint32_t calib_still_ms;
    float    theta1_offset_L;
    float    theta1_offset_R;
    float    x_ref;
    float    yaw_ref;
    float    H_standup_start;
    uint8_t  prev_jump_req;
    jump_fsm_t jump;
} robot_fsm_t;

void robot_fsm_init(robot_fsm_t *fsm);

void robot_fsm_step(robot_fsm_t *fsm,
                    uint32_t now_ms,
                    float dt,
                    const imu_snapshot_t *imu,
                    const m3508_fb_t *wL,
                    const m3508_fb_t *wR,
                    const dm4310_fb_t *hL,
                    const dm4310_fb_t *hR,
                    const cmd_snapshot_t *cmd,
                    uint32_t fault_flags,
                    ctrl_output_t *out,
                    uint8_t *hip_enable_out);

#ifdef __cplusplus
}
#endif

#endif /* USER_MODULES_ROBOT_FSM_H */
