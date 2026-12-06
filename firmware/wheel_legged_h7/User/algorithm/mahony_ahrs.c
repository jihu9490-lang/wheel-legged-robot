/**
 * @file    mahony_ahrs.c
 * @brief   6 轴 Mahony 互补滤波姿态解算实现（含过载动态降权与连续航向展开）。
 */

#include "mahony_ahrs.h"
#include "robot_params.h"
#include <math.h>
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

static void euler_from_quat(const mahony_ahrs_t *ahrs, float *roll, float *pitch, float *yaw)
{
    float q0 = ahrs->q0;
    float q1 = ahrs->q1;
    float q2 = ahrs->q2;
    float q3 = ahrs->q3;

    *roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    *pitch = asinf(clamp_f(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f));
    *yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

void mahony_init(mahony_ahrs_t *ahrs)
{
    if (ahrs == NULL) {
        return;
    }
    ahrs->q0 = 1.0f;
    ahrs->q1 = 0.0f;
    ahrs->q2 = 0.0f;
    ahrs->q3 = 0.0f;
    ahrs->integral_fb[0] = 0.0f;
    ahrs->integral_fb[1] = 0.0f;
    ahrs->integral_fb[2] = 0.0f;
    ahrs->pitch = 0.0f;
    ahrs->roll = 0.0f;
    ahrs->yaw = 0.0f;
    ahrs->yaw_unwrapped = 0.0f;
    ahrs->last_yaw = 0.0f;
    ahrs->yaw_init = 0U;
}

void mahony_reset_from_accel(mahony_ahrs_t *ahrs, const float acc[3])
{
    if ((ahrs == NULL) || (acc == NULL)) {
        return;
    }
    mahony_init(ahrs);

    float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (norm < 1.0f) {
        return;
    }
    float ax = acc[0] / norm;
    float ay = acc[1] / norm;
    float az = acc[2] / norm;

    /* 静止时机体系测得比力 [ -sin(p), cos(p)*sin(r), cos(p)*cos(r) ] */
    float roll0  = atan2f(ay, az);
    float pitch0 = atan2f(-ax, sqrtf(ay * ay + az * az));

    float cr = cosf(0.5f * roll0);
    float sr = sinf(0.5f * roll0);
    float cp = cosf(0.5f * pitch0);
    float sp = sinf(0.5f * pitch0);

    ahrs->q0 = cr * cp;
    ahrs->q1 = sr * cp;
    ahrs->q2 = cr * sp;
    ahrs->q3 = -sr * sp;

    euler_from_quat(ahrs, &ahrs->roll, &ahrs->pitch, &ahrs->yaw);
    ahrs->last_yaw = ahrs->yaw;
    ahrs->yaw_unwrapped = ahrs->yaw;
    ahrs->yaw_init = 1U;
}

void mahony_update(mahony_ahrs_t *ahrs, const float gyro[3], const float acc[3], float dt)
{
    if ((ahrs == NULL) || (gyro == NULL) || (acc == NULL) || (dt <= 0.0f)) {
        return;
    }

    float gx = gyro[0];
    float gy = gyro[1];
    float gz = gyro[2];

    float ax = acc[0];
    float ay = acc[1];
    float az = acc[2];
    float norm_a = sqrtf(ax * ax + ay * ay + az * az);

    if (norm_a > 0.5f) {
        float inv_a = 1.0f / norm_a;
        ax *= inv_a;
        ay *= inv_a;
        az *= inv_a;

        /* 过载与冲击检测：偏离 1g 超过 25% 时动态降低加计权重，防止线加速度拉偏俯仰角 */
        float two_kp = 1.0f;    /* 2 * Kp (Kp = 0.50) */
        float two_ki = 0.004f;  /* 2 * Ki (Ki = 0.002) */
        if (fabsf(norm_a - ROBOT_GRAVITY) > (0.25f * ROBOT_GRAVITY)) {
            two_kp = 0.10f;
            two_ki = 0.0f;
        }

        float q0 = ahrs->q0;
        float q1 = ahrs->q1;
        float q2 = ahrs->q2;
        float q3 = ahrs->q3;

        /* 机体系预期重力方向（与 R_wb^T * [0, 0, 1]^T 对齐） */
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 叉乘误差 e = a_meas x v_est */
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        if (two_ki > 0.0f) {
            ahrs->integral_fb[0] += two_ki * ex * dt;
            ahrs->integral_fb[1] += two_ki * ey * dt;
            ahrs->integral_fb[2] += two_ki * ez * dt;
            gx += ahrs->integral_fb[0];
            gy += ahrs->integral_fb[1];
            gz += ahrs->integral_fb[2];
        }
        gx += two_kp * ex;
        gy += two_kp * ey;
        gz += two_kp * ez;
    }

    float half_dt = 0.5f * dt;
    float q0 = ahrs->q0;
    float q1 = ahrs->q1;
    float q2 = ahrs->q2;
    float q3 = ahrs->q3;

    float dq0 = (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    float dq1 = ( q0 * gx + q2 * gz - q3 * gy) * half_dt;
    float dq2 = ( q0 * gy - q1 * gz + q3 * gx) * half_dt;
    float dq3 = ( q0 * gz + q1 * gy - q2 * gx) * half_dt;

    q0 += dq0;
    q1 += dq1;
    q2 += dq2;
    q3 += dq3;

    float norm_q = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm_q > 1e-6f) {
        float inv_q = 1.0f / norm_q;
        ahrs->q0 = q0 * inv_q;
        ahrs->q1 = q1 * inv_q;
        ahrs->q2 = q2 * inv_q;
        ahrs->q3 = q3 * inv_q;
    }

    euler_from_quat(ahrs, &ahrs->roll, &ahrs->pitch, &ahrs->yaw);

    if (ahrs->yaw_init == 0U) {
        ahrs->last_yaw = ahrs->yaw;
        ahrs->yaw_unwrapped = ahrs->yaw;
        ahrs->yaw_init = 1U;
    } else {
        float dy = ahrs->yaw - ahrs->last_yaw;
        if (dy > MATH_PI_F) {
            dy -= MATH_TWO_PI_F;
        } else if (dy < -MATH_PI_F) {
            dy += MATH_TWO_PI_F;
        }
        ahrs->yaw_unwrapped += dy;
        ahrs->last_yaw = ahrs->yaw;
    }
}
