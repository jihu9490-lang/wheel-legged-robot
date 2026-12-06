/**
 * @file    lqr_vmc.c
 * @brief   变腿长 3 次多项式 LQR 与解耦 VMC 主动悬挂联合控制器实现。
 */

#include "lqr_vmc.h"
#include "four_bar_kinematics.h"
#include "robot_params.h"
#include <math.h>
#include <stddef.h>

/* 阶段 4 SolidWorks V2 实测校准最终版 LQR 多项式系数（最大相对拟合误差 0.0033%） */
static const float LQR_POLY_COEFFS[6][4] = {
    {   0.000000f,   0.000000f,   0.000000f, -0.577350f }, /* k1: x */
    {  11.920486f,  -9.594369f,   2.693402f, -1.945108f }, /* k2: dx */
    { -36.255256f,  31.981801f, -16.741498f, -5.031601f }, /* k3: pitch */
    {   4.087064f,  -4.473356f,  -1.014438f, -0.887830f }, /* k4: dpitch */
    {   0.000000f,   0.000000f,   0.000000f,  1.154701f }, /* k5: yaw */
    {   0.000000f,   0.000000f,   0.000000f,  0.449227f }  /* k6: dyaw */
};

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

static float wrap_pi_f(float ang)
{
    float x = fmodf(ang + MATH_PI_F, MATH_TWO_PI_F);
    if (x < 0.0f) {
        x += MATH_TWO_PI_F;
    }
    return x - MATH_PI_F;
}

void lqr_eval_gains(float L_eff, float k_out[6])
{
    if (k_out == NULL) {
        return;
    }
    float L = clamp_f(L_eff, LQR_L_MIN, LQR_L_MAX);
    for (uint8_t j = 0U; j < 6U; ++j) {
        const float *c = LQR_POLY_COEFFS[j];
        k_out[j] = ((c[0] * L + c[1]) * L + c[2]) * L + c[3];
    }
}

void lqr_vmc_compute(const robot_state_t *st, const ctrl_cmd_t *cmd,
                     const vmc_gain_t *vg, ctrl_output_t *out)
{
    if ((st == NULL) || (cmd == NULL) || (out == NULL)) {
        return;
    }

    vmc_gain_t gain = {
        .kp_leg  = VMC_KP_LEG,
        .kd_leg  = VMC_KD_LEG,
        .kp_roll = VMC_KP_ROLL,
        .kd_roll = VMC_KD_ROLL
    };
    if (vg != NULL) {
        gain = *vg;
    }

    /* 1. 四连杆正运动学与垂向雅可比 */
    float th_L = clamp_f(st->theta1_L, FB_THETA1_CLAMP_MIN_RAD, FB_THETA1_CLAMP_MAX_RAD);
    float th_R = clamp_f(st->theta1_R, FB_THETA1_CLAMP_MIN_RAD, FB_THETA1_CLAMP_MAX_RAD);

    four_bar_fk_t fk_L;
    four_bar_fk_t fk_R;
    (void)four_bar_fk(th_L, &fk_L);
    (void)four_bar_fk(th_R, &fk_R);

    float H_L = fk_L.H;
    float H_R = fk_R.H;
    float J_L = four_bar_jacobian(th_L);
    float J_R = four_bar_jacobian(th_R);

    float dH_L = J_L * st->dtheta1_L;
    float dH_R = J_R * st->dtheta1_R;

    /* 2. 解耦 VMC 主动悬挂 + 重力前馈 + 软限位保护墙 */
    float H_avg  = 0.5f * (H_L + H_R);
    float dH_avg = 0.5f * (dH_L + dH_R);
    float f_grav_half = (cmd->grav_ff_enable != 0U) ? (0.5f * ROBOT_M_BODY * ROBOT_GRAVITY) : 0.0f;

    float F_avg  = f_grav_half + cmd->f_ff_extra + gain.kp_leg * (cmd->H_ref - H_avg) - gain.kd_leg * dH_avg;
    float F_roll = gain.kp_roll * (cmd->roll_ref - st->roll) - gain.kd_roll * st->droll;

    float F_L = F_avg + F_roll;
    float F_R = F_avg - F_roll;

    /* 软限位保护墙：仅保护靠近 30 deg / 65 deg 硬限位时产生排斥力矩，正常行程内为 0 */
    const float k_wall = 40.0f;
    float tau_wall_L = 0.0f;
    float tau_wall_R = 0.0f;
    if (th_L < FB_THETA1_SOFT_MIN_RAD) {
        tau_wall_L = k_wall * (FB_THETA1_SOFT_MIN_RAD - th_L);
    } else if (th_L > FB_THETA1_SOFT_MAX_RAD) {
        tau_wall_L = -k_wall * (th_L - FB_THETA1_SOFT_MAX_RAD);
    }
    if (th_R < FB_THETA1_SOFT_MIN_RAD) {
        tau_wall_R = k_wall * (FB_THETA1_SOFT_MIN_RAD - th_R);
    } else if (th_R > FB_THETA1_SOFT_MAX_RAD) {
        tau_wall_R = -k_wall * (th_R - FB_THETA1_SOFT_MAX_RAD);
    }

    float tau_hip_L = clamp_f(J_L * F_L + tau_wall_L, -JOINT_TAU_MAX, JOINT_TAU_MAX);
    float tau_hip_R = clamp_f(J_R * F_R + tau_wall_R, -JOINT_TAU_MAX, JOINT_TAU_MAX);

    /* 3. 变腿长多项式 LQR */
    float L_eff = H_avg + ROBOT_Z_COM_OFFSET;
    float k[6];
    lqr_eval_gains(L_eff, k);

    float lqr_scale = clamp_f(cmd->wheel_lqr_scale, 0.0f, 1.0f);
    float tau_wheel_L = 0.0f;
    float tau_wheel_R = 0.0f;

    if (lqr_scale > 1e-4f) {
        float e_x      = (fabsf(cmd->v_ref) > 1e-3f) ? 0.0f : (st->x - cmd->x_ref);
        float e_dx     = st->dx - cmd->v_ref;
        float e_pitch  = st->pitch;
        float e_dpitch = st->dpitch;
        float e_yaw    = wrap_pi_f(st->yaw - cmd->yaw_ref);
        float e_dyaw   = st->dyaw - cmd->dyaw_ref;

        float T_bal  = -(k[0] * e_x + k[1] * e_dx + k[2] * e_pitch + k[3] * e_dpitch);
        float T_diff = k[4] * e_yaw + k[5] * e_dyaw;

        tau_wheel_L = clamp_f(lqr_scale * (T_bal + T_diff), -WHEEL_TAU_MAX, WHEEL_TAU_MAX);
        tau_wheel_R = clamp_f(lqr_scale * (T_bal - T_diff), -WHEEL_TAU_MAX, WHEEL_TAU_MAX);
    } else {
        /* 腾空时按轮速轻阻尼刹停，防止轮子高速空转导致落地冲击 */
        tau_wheel_L = clamp_f(-0.08f * (st->dx / ROBOT_R_WHEEL), -0.4f, 0.4f);
        tau_wheel_R = tau_wheel_L;
    }

    /* 4. 支持力估计（用于跳跃腾空与触地判据） */
    float fn_L = 0.0f;
    float fn_R = 0.0f;
    float acc_up = (st->acc_z > 0.0f) ? st->acc_z : ROBOT_GRAVITY;
    if (fabsf(J_L) > 0.02f) {
        fn_L = (tau_hip_L / J_L) + ROBOT_M_WHEEL * (acc_up - ROBOT_GRAVITY);
    }
    if (fabsf(J_R) > 0.02f) {
        fn_R = (tau_hip_R / J_R) + ROBOT_M_WHEEL * (acc_up - ROBOT_GRAVITY);
    }

    out->tau_wheel_L = tau_wheel_L;
    out->tau_wheel_R = tau_wheel_R;
    out->tau_hip_L   = tau_hip_L;
    out->tau_hip_R   = tau_hip_R;
    out->H_L         = H_L;
    out->H_R         = H_R;
    out->L_eff       = L_eff;
    out->J_L         = J_L;
    out->J_R         = J_R;
    out->F_L         = F_L;
    out->F_R         = F_R;
    out->fn_L        = fn_L;
    out->fn_R        = fn_R;
}
