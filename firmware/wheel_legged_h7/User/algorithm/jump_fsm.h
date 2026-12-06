/**
 * @file    jump_fsm.h
 * @brief   原地跳跃 5 阶段子状态机（对齐 scripts/04_jump_simulation.py）。
 */

#ifndef USER_ALGORITHM_JUMP_FSM_H
#define USER_ALGORITHM_JUMP_FSM_H

#include "lqr_vmc.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    JUMP_PHASE_IDLE   = 0,
    JUMP_PHASE_CROUCH = 1,
    JUMP_PHASE_LAUNCH = 2,
    JUMP_PHASE_FLIGHT = 3,
    JUMP_PHASE_LAND   = 4,
    JUMP_PHASE_DONE   = 5
} jump_phase_t;

typedef struct {
    jump_phase_t phase;
    uint32_t phase_start_ms;
    float x_land_lock;
    float H_land_start;
    uint8_t low_fn_cnt;
    uint8_t high_fn_cnt;
} jump_fsm_t;

void jump_fsm_start(jump_fsm_t *jf, uint32_t now_ms, float current_x);
jump_phase_t jump_fsm_step(jump_fsm_t *jf, uint32_t now_ms,
                           const robot_state_t *st,
                           float H_avg, float fn_total,
                           ctrl_cmd_t *cmd_out, vmc_gain_t *gain_out);

#ifdef __cplusplus
}
#endif

#endif /* USER_ALGORITHM_JUMP_FSM_H */
