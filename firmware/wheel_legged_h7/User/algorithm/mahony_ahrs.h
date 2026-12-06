/**
 * @file    mahony_ahrs.h
 * @brief   6 轴 Mahony 互补滤波姿态解算器（右手系：+X前 +Y左 +Z上）。
 */

#ifndef USER_ALGORITHM_MAHONY_AHRS_H
#define USER_ALGORITHM_MAHONY_AHRS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float q0;
    float q1;
    float q2;
    float q3;
    float integral_fb[3];
    float pitch;          /**< 前倾为正 (rad) */
    float roll;           /**< 左高右低为正 (rad) */
    float yaw;            /**< 单圈航向角 [-pi, pi] (rad) */
    float yaw_unwrapped;  /**< 连续航向角 (rad)，左转为正 */
    float last_yaw;
    uint8_t yaw_init;
} mahony_ahrs_t;

void mahony_init(mahony_ahrs_t *ahrs);
void mahony_reset_from_accel(mahony_ahrs_t *ahrs, const float acc[3]);
void mahony_update(mahony_ahrs_t *ahrs, const float gyro[3], const float acc[3], float dt);

#ifdef __cplusplus
}
#endif

#endif /* USER_ALGORITHM_MAHONY_AHRS_H */
