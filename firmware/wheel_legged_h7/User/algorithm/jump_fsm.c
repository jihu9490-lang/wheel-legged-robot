/**
 * @file    jump_fsm.c
 * @brief   原地跳跃子状态机实现（下蹲蓄力 -> 爆发伸腿 -> 腾空收腿 -> 落地高阻尼缓冲）。
 */

#include "jump_fsm.h"
#include "robot_params.h"
#include <stddef.h>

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

void jump_fsm_start(jump_fsm_t *jf, uint32_t now_ms, float current_x)
{
    if (jf == NULL) {
        return;
    }
    jf->phase = JUMP_PHASE_CROUCH;
    jf->phase_start_ms = now_ms;
    jf->x_land_lock = current_x;
    jf->H_land_start = LEG_H_DEFAULT;
    jf->low_fn_cnt = 0U;
    jf->high_fn_cnt = 0U;
}

jump_phase_t jump_fsm_step(jump_fsm_t *jf, uint32_t now_ms,
                           const robot_state_t *st,
                           float H_avg, float fn_total,
                           ctrl_cmd_t *cmd_out, vmc_gain_t *gain_out)
{
    if ((jf == NULL) || (st == NULL) || (cmd_out == NULL) || (gain_out == NULL)) {
        return JUMP_PHASE_IDLE;
    }

    uint32_t elapsed = now_ms - jf->phase_start_ms;

    /* 默认正常站立增益与指令 */
    gain_out->kp_leg  = VMC_KP_LEG;
    gain_out->kd_leg  = VMC_KD_LEG;
    gain_out->kp_roll = VMC_KP_ROLL;
    gain_out->kd_roll = VMC_KD_ROLL;

    cmd_out->x_ref          = jf->x_land_lock;
    cmd_out->v_ref          = 0.0f;
    cmd_out->dyaw_ref       = 0.0f;
    cmd_out->roll_ref       = 0.0f;
    cmd_out->H_ref          = LEG_H_DEFAULT;
    cmd_out->f_ff_extra     = 0.0f;
    cmd_out->wheel_lqr_scale = 1.0f;
    cmd_out->grav_ff_enable = 1U;

    switch (jf->phase) {
    case JUMP_PHASE_CROUCH: {
        float s = clamp_f((float)elapsed / 700.0f, 0.0f, 1.0f);
        cmd_out->H_ref = LEG_H_DEFAULT + (0.158f - LEG_H_DEFAULT) * s;
        if (elapsed >= 700U) {
            jf->phase = JUMP_PHASE_LAUNCH;
            jf->phase_start_ms = now_ms;
            jf->low_fn_cnt = 0U;
        }
        break;
    }

    case JUMP_PHASE_LAUNCH: {
        gain_out->kp_leg = 1400.0f;
        gain_out->kd_leg = 20.0f;
        cmd_out->H_ref = 0.236f;
        cmd_out->f_ff_extra = 25.0f;

        if (fn_total < 4.0f) {
            if (jf->low_fn_cnt < 250U) {
                jf->low_fn_cnt++;
            }
        } else {
            jf->low_fn_cnt = 0U;
        }

        if ((H_avg > 0.230f) || (jf->low_fn_cnt >= 5U) || (elapsed >= 250U)) {
            jf->phase = JUMP_PHASE_FLIGHT;
            jf->phase_start_ms = now_ms;
            jf->high_fn_cnt = 0U;
        }
        break;
    }

    case JUMP_PHASE_FLIGHT: {
        gain_out->kp_leg = 900.0f;
        gain_out->kd_leg = 22.0f;
        cmd_out->H_ref = 0.168f;
        cmd_out->wheel_lqr_scale = 0.0f;
        cmd_out->grav_ff_enable = 0U;

        uint8_t acc_hit = (st->acc_z > (1.5f * ROBOT_GRAVITY)) ? 1U : 0U;
        if ((fn_total > 12.0f) || (acc_hit != 0U)) {
            if (jf->high_fn_cnt < 250U) {
                jf->high_fn_cnt++;
            }
        } else {
            jf->high_fn_cnt = 0U;
        }

        if (((elapsed > 80U) && ((acc_hit != 0U) || (jf->high_fn_cnt >= 2U))) || (elapsed >= 450U)) {
            jf->phase = JUMP_PHASE_LAND;
            jf->phase_start_ms = now_ms;
            jf->x_land_lock = st->x;
            jf->H_land_start = H_avg;
        }
        break;
    }

    case JUMP_PHASE_LAND: {
        float s = clamp_f((float)elapsed / 450.0f, 0.0f, 1.0f);
        gain_out->kp_leg = VMC_KP_LEG_LAND;
        gain_out->kd_leg = VMC_KD_LEG_LAND;
        cmd_out->x_ref = jf->x_land_lock;
        cmd_out->H_ref = jf->H_land_start + (LEG_H_DEFAULT - jf->H_land_start) * s;
        if (elapsed >= 450U) {
            jf->phase = JUMP_PHASE_DONE;
        }
        break;
    }

    case JUMP_PHASE_DONE:
    case JUMP_PHASE_IDLE:
    default:
        break;
    }

    return jf->phase;
}
