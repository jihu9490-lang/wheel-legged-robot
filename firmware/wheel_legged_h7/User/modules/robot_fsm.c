/**
 * @file    robot_fsm.c
 * @brief   整机安全运行状态机实现。
 */

#include "robot_fsm.h"
#include "four_bar_kinematics.h"
#include "robot_params.h"
#include <math.h>
#include <string.h>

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

static void fill_robot_state(const robot_fsm_t *fsm,
                             const imu_snapshot_t *imu,
                             const m3508_fb_t *wL,
                             const m3508_fb_t *wR,
                             const dm4310_fb_t *hL,
                             const dm4310_fb_t *hR,
                             robot_state_t *st)
{
    float xL = wL->wheel_pos_rad * ROBOT_R_WHEEL;
    float xR = wR->wheel_pos_rad * ROBOT_R_WHEEL;
    float vL = wL->wheel_vel_rad_s * ROBOT_R_WHEEL;
    float vR = wR->wheel_vel_rad_s * ROBOT_R_WHEEL;

    st->x         = 0.5f * (xL + xR);
    st->dx        = 0.5f * (vL + vR);
    st->pitch     = imu->pitch;
    st->dpitch    = imu->dpitch;
    st->yaw       = imu->yaw;
    st->dyaw      = imu->dyaw;
    st->roll      = imu->roll;
    st->droll     = imu->droll;
    st->theta1_L  = hL->q_signed - fsm->theta1_offset_L;
    st->dtheta1_L = hL->dq_signed;
    st->theta1_R  = hR->q_signed - fsm->theta1_offset_R;
    st->dtheta1_R = hR->dq_signed;
    st->acc_z     = imu->acc_z;
}

void robot_fsm_init(robot_fsm_t *fsm)
{
    if (fsm == NULL) {
        return;
    }
    memset(fsm, 0, sizeof(*fsm));
    fsm->state = FSM_INIT;
}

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
                    uint8_t *hip_enable_out)
{
    if ((fsm == NULL) || (imu == NULL) || (wL == NULL) || (wR == NULL) ||
        (hL == NULL) || (hR == NULL) || (cmd == NULL) || (out == NULL) || (hip_enable_out == NULL)) {
        return;
    }

    memset(out, 0, sizeof(*out));
    *hip_enable_out = 0U;

    robot_state_t st;
    fill_robot_state(fsm, imu, wL, wR, hL, hR, &st);

    four_bar_fk_t fkL;
    four_bar_fk_t fkR;
    (void)four_bar_fk(st.theta1_L, &fkL);
    (void)four_bar_fk(st.theta1_R, &fkR);
    out->H_L = fkL.H;
    out->H_R = fkR.H;
    float H_avg = 0.5f * (fkL.H + fkR.H);

    /* 最高优先级故障拦截 */
    uint8_t active_motion = ((fsm->state == FSM_SOFT_STANDUP) ||
                             (fsm->state == FSM_BALANCE_RUN) ||
                             (fsm->state == FSM_JUMP_SEQ)) ? 1U : 0U;

    if ((fault_flags != FAULT_NONE) && ((active_motion != 0U) ||
        ((fault_flags & (FAULT_VBAT_LOW | FAULT_STACK_OR_MALLOC | FAULT_DM4310_ERR)) != 0UL))) {
        fsm->state = FSM_FAULT_ESTOP;
        fsm->state_enter_ms = now_ms;
    }

    switch (fsm->state) {
    case FSM_INIT: {
        if (imu->ready != 0U) {
            fsm->state = FSM_SAFE_DISARMED;
            fsm->state_enter_ms = now_ms;
        }
        break;
    }

    case FSM_SAFE_DISARMED: {
        if ((cmd->want_calib != 0U) && (hL->inited != 0U) && (hR->inited != 0U)) {
            fsm->state = FSM_CALIB_ZERO;
            fsm->state_enter_ms = now_ms;
            fsm->calib_still_ms = 0U;
            break;
        }

        if ((cmd->want_armed != 0U) && (cmd->estop_req == 0U) && (fsm->calib_done != 0U) &&
            (imu->ready != 0U) && (fault_flags == FAULT_NONE) &&
            (fabsf(st.pitch) < (15.0f * DEG_TO_RAD_F))) {
            fsm->state = FSM_SOFT_STANDUP;
            fsm->state_enter_ms = now_ms;
            fsm->x_ref = st.x;
            fsm->yaw_ref = st.yaw;
            fsm->H_standup_start = H_avg;
        }
        break;
    }

    case FSM_CALIB_ZERO: {
        /* 失能下手动压腿到后方 30 deg 硬限位，静止保持 0.3s 自动完成标零 */
        if (cmd->want_armed != 0U) {
            fsm->state = FSM_SAFE_DISARMED;
            fsm->state_enter_ms = now_ms;
            break;
        }

        if ((fabsf(hL->dq_signed) < 0.05f) && (fabsf(hR->dq_signed) < 0.05f) &&
            (hL->inited != 0U) && (hR->inited != 0U)) {
            fsm->calib_still_ms += (uint32_t)(dt * 1000.0f + 0.5f);
            if (fsm->calib_still_ms >= 300U) {
                fsm->theta1_offset_L = hL->q_signed - FB_THETA1_ZERO_RAD;
                fsm->theta1_offset_R = hR->q_signed - FB_THETA1_ZERO_RAD;
                fsm->calib_done = 1U;
                shared_set_calib_beep();
                fsm->state = FSM_SAFE_DISARMED;
                fsm->state_enter_ms = now_ms;
            }
        } else {
            fsm->calib_still_ms = 0U;
        }
        break;
    }

    case FSM_SOFT_STANDUP: {
        if ((cmd->want_armed == 0U) || (cmd->estop_req != 0U)) {
            fsm->state = FSM_SAFE_DISARMED;
            fsm->state_enter_ms = now_ms;
            break;
        }
        *hip_enable_out = 1U;
        uint32_t el = now_ms - fsm->state_enter_ms;
        float s_h = clamp_f((float)el / 1500.0f, 0.0f, 1.0f);
        float s_w = clamp_f(((float)el - 400.0f) / 600.0f, 0.0f, 1.0f);

        ctrl_cmd_t c = {0};
        c.x_ref = fsm->x_ref;
        c.v_ref = 0.0f;
        c.yaw_ref = fsm->yaw_ref;
        c.dyaw_ref = 0.0f;
        c.H_ref = fsm->H_standup_start + (LEG_H_DEFAULT - fsm->H_standup_start) * s_h;
        c.roll_ref = 0.0f;
        c.wheel_lqr_scale = s_w;
        c.grav_ff_enable = 1U;

        lqr_vmc_compute(&st, &c, NULL, out);

        if (el >= 1500U) {
            fsm->state = FSM_BALANCE_RUN;
            fsm->state_enter_ms = now_ms;
            fsm->x_ref = st.x;
            fsm->yaw_ref = st.yaw;
        }
        break;
    }

    case FSM_BALANCE_RUN: {
        if ((cmd->want_armed == 0U) || (cmd->estop_req != 0U)) {
            fsm->state = FSM_SAFE_DISARMED;
            fsm->state_enter_ms = now_ms;
            break;
        }
        *hip_enable_out = 1U;

        /* 上升沿触发跳跃：仅在机身接近水平且低速时允许起跳 */
        if ((cmd->want_jump != 0U) && (fsm->prev_jump_req == 0U) &&
            (fabsf(st.pitch) < (6.0f * DEG_TO_RAD_F)) && (fabsf(st.dx) < 0.25f)) {
            jump_fsm_start(&fsm->jump, now_ms, st.x);
            fsm->state = FSM_JUMP_SEQ;
            fsm->state_enter_ms = now_ms;
            break;
        }

        if (fabsf(cmd->v_ref) > 1e-3f) {
            fsm->x_ref = st.x;
        }
        if (fabsf(cmd->dyaw_ref) > 1e-3f) {
            fsm->yaw_ref += cmd->dyaw_ref * dt;
        }

        ctrl_cmd_t c = {0};
        c.x_ref = fsm->x_ref;
        c.v_ref = cmd->v_ref;
        c.yaw_ref = fsm->yaw_ref;
        c.dyaw_ref = cmd->dyaw_ref;
        c.H_ref = clamp_f(cmd->H_ref, LEG_H_MIN, LEG_H_MAX);
        c.roll_ref = 0.0f;
        c.wheel_lqr_scale = 1.0f;
        c.grav_ff_enable = 1U;

        lqr_vmc_compute(&st, &c, NULL, out);
        break;
    }

    case FSM_JUMP_SEQ: {
        if ((cmd->want_armed == 0U) || (cmd->estop_req != 0U)) {
            fsm->state = FSM_SAFE_DISARMED;
            fsm->state_enter_ms = now_ms;
            break;
        }
        *hip_enable_out = 1U;

        ctrl_cmd_t c = {0};
        vmc_gain_t g = {0};
        c.yaw_ref = fsm->yaw_ref;

        /* 估算上一拍近似总垂向支持力用于判据 */
        float fn_est = (fabsf(out->J_L) > 0.02f ? 0.5f * ROBOT_M_BODY * ROBOT_GRAVITY : 0.0f);
        if ((hL->inited != 0U) && (hR->inited != 0U)) {
            float jl = four_bar_jacobian(clamp_f(st.theta1_L, FB_THETA1_CLAMP_MIN_RAD, FB_THETA1_CLAMP_MAX_RAD));
            float jr = four_bar_jacobian(clamp_f(st.theta1_R, FB_THETA1_CLAMP_MIN_RAD, FB_THETA1_CLAMP_MAX_RAD));
            if ((fabsf(jl) > 0.02f) && (fabsf(jr) > 0.02f)) {
                fn_est = (hL->tau_signed / jl) + (hR->tau_signed / jr) +
                         2.0f * ROBOT_M_WHEEL * (st.acc_z - ROBOT_GRAVITY);
            }
        }

        jump_phase_t jp = jump_fsm_step(&fsm->jump, now_ms, &st, H_avg, fn_est, &c, &g);
        lqr_vmc_compute(&st, &c, &g, out);

        if (jp == JUMP_PHASE_DONE) {
            fsm->x_ref = fsm->jump.x_land_lock;
            fsm->state = FSM_BALANCE_RUN;
            fsm->state_enter_ms = now_ms;
        }
        break;
    }

    case FSM_FAULT_ESTOP:
    default: {
        *hip_enable_out = 0U;
        if ((fault_flags == FAULT_NONE) && (cmd->want_armed == 0U) && (cmd->estop_req == 0U)) {
            fsm->state = FSM_SAFE_DISARMED;
            fsm->state_enter_ms = now_ms;
        }
        break;
    }
    }

    fsm->prev_jump_req = cmd->want_jump;
}
