/**
 * @file    lqr_vmc.h
 * @brief   变腿长 3 次多项式 LQR 与解耦 VMC 主动悬挂联合控制器接口。
 */

#ifndef USER_ALGORITHM_LQR_VMC_H
#define USER_ALGORITHM_LQR_VMC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;          /**< 前进累计位移 (m) */
    float dx;         /**< 前进线速度 (m/s) */
    float pitch;      /**< 俯仰角 (rad)，前倾为正 */
    float dpitch;     /**< 俯仰角速度 (rad/s) */
    float yaw;        /**< 连续航向角 (rad)，左转为正 */
    float dyaw;       /**< 航向角速度 (rad/s) */
    float roll;       /**< 横滚角 (rad)，左高右低为正 */
    float droll;      /**< 横滚角速度 (rad/s) */
    float theta1_L;   /**< 左髋关节角 (rad) */
    float dtheta1_L;  /**< 左髋关节角速度 (rad/s) */
    float theta1_R;   /**< 右髋关节角 (rad) */
    float dtheta1_R;  /**< 右髋关节角速度 (rad/s) */
    float acc_z;      /**< 机体系 Z 轴比力 (m/s^2)，用于跳跃触地判定 */
} robot_state_t;

typedef struct {
    float x_ref;            /**< 目标位移 (m)，巡航模式自动忽略 */
    float v_ref;            /**< 目标前进速度 (m/s) */
    float yaw_ref;          /**< 目标航向角 (rad) */
    float dyaw_ref;         /**< 目标航向角速度 (rad/s) */
    float H_ref;            /**< 目标等效腿长 (m) */
    float roll_ref;         /**< 目标横滚角 (rad) */
    float f_ff_extra;       /**< 额外垂向推力前馈 (N)，用于起跳爆发 */
    float wheel_lqr_scale;  /**< LQR 轮端力矩缩放系数 [0.0, 1.0]，0 表示腾空/软起闭环关闭 */
    uint8_t grav_ff_enable; /**< 1=开启 0.5*M*g 重力前馈，0=腾空收腿关闭 */
} ctrl_cmd_t;

typedef struct {
    float kp_leg;
    float kd_leg;
    float kp_roll;
    float kd_roll;
} vmc_gain_t;

typedef struct {
    float tau_wheel_L;
    float tau_wheel_R;
    float tau_hip_L;
    float tau_hip_R;
    float H_L;
    float H_R;
    float L_eff;
    float J_L;
    float J_R;
    float F_L;
    float F_R;
    float fn_L;  /**< 估算左轮地面对轮支撑力 (N) */
    float fn_R;  /**< 估算右轮地面对轮支撑力 (N) */
} ctrl_output_t;

/**
 * @brief  根据等效摆长 L_eff (m) 用 Horner 法计算 6 维 LQR 增益。
 * @param  L_eff 等效摆长 (m)
 * @param  k_out 输出 6 维增益数组
 */
void lqr_eval_gains(float L_eff, float k_out[6]);

/**
 * @brief  执行一次解耦 VMC + 变腿长 LQR 控制计算（1:1 对齐 Python 仿真真源）。
 * @param  st  机器人当前状态
 * @param  cmd 期望指令与软切换/前馈控制位
 * @param  vg  VMC 刚度阻尼参数（NULL 则使用默认参数）
 * @param  out 输出力矩与遥测信息
 */
void lqr_vmc_compute(const robot_state_t *st, const ctrl_cmd_t *cmd,
                     const vmc_gain_t *vg, ctrl_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* USER_ALGORITHM_LQR_VMC_H */
