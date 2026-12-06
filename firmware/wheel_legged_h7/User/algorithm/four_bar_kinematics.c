/**
 * @file    four_bar_kinematics.c
 * @brief   四连杆腿部机构正运动学与垂向雅可比实现。
 */

#include "four_bar_kinematics.h"
#include "robot_params.h"
#include <math.h>
#include <stddef.h>

static float clamp_f(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

uint8_t four_bar_fk(float theta1_rad, four_bar_fk_t *out)
{
    if (out == NULL) {
        return 0U;
    }

    float th = clamp_f(theta1_rad, FB_THETA1_CLAMP_MIN_RAD, FB_THETA1_CLAMP_MAX_RAD);

    float bx = FB_L4 * cosf(FB_THETA2_RAD);
    float by = FB_L4 * sinf(FB_THETA2_RAD);

    float dx = FB_L2 * cosf(th);
    float dy = -FB_L2 * sinf(th);

    float l_bd = hypotf(bx - dx, by - dy);
    if ((l_bd <= (fabsf(FB_L3 - FB_L23) + 1e-6f)) || (l_bd >= (FB_L3 + FB_L23 - 1e-6f))) {
        out->valid = 0U;
        out->H = LEG_H_DEFAULT;
        out->x_C = 0.0f;
        out->phi_de = 0.0f;
        out->closure_err = 1.0f;
        return 0U;
    }

    float l_bd_sq = l_bd * l_bd;
    float cos_bde = clamp_f((l_bd_sq + (FB_L23 * FB_L23) - (FB_L3 * FB_L3)) / (2.0f * l_bd * FB_L23), -1.0f, 1.0f);
    float cos_adb = clamp_f((l_bd_sq + (FB_L2 * FB_L2) - (FB_L4 * FB_L4)) / (2.0f * l_bd * FB_L2), -1.0f, 1.0f);

    float angle_bde = acosf(cos_bde);
    float angle_adb = acosf(cos_adb);

    float phi_de = (MATH_PI_F - th) - angle_adb - angle_bde;
    float c_phi = cosf(phi_de);
    float s_phi = sinf(phi_de);

    float ex = dx + FB_L23 * c_phi;
    float ey = dy + FB_L23 * s_phi;
    float cx = dx - FB_L1 * c_phi;
    float cy = dy - FB_L1 * s_phi;

    out->H = -cy;
    out->x_C = cx;
    out->phi_de = phi_de;
    out->closure_err = fabsf(hypotf(ex - bx, ey - by) - FB_L3);
    out->valid = 1U;
    return 1U;
}

float four_bar_jacobian(float theta1_rad)
{
    const float eps = 1e-3f;
    float th = clamp_f(theta1_rad, FB_THETA1_CLAMP_MIN_RAD + eps, FB_THETA1_CLAMP_MAX_RAD - eps);
    four_bar_fk_t fk_plus;
    four_bar_fk_t fk_minus;

    if ((four_bar_fk(th + eps, &fk_plus) == 0U) || (four_bar_fk(th - eps, &fk_minus) == 0U)) {
        return 0.0f;
    }
    return (fk_plus.H - fk_minus.H) / (2.0f * eps);
}
