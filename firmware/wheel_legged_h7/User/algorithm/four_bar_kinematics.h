/**
 * @file    four_bar_kinematics.h
 * @brief   四连杆腿部机构正运动学与垂向雅可比模块接口。
 */

#ifndef USER_ALGORITHM_FOUR_BAR_KINEMATICS_H
#define USER_ALGORITHM_FOUR_BAR_KINEMATICS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float H;           /**< 垂向等效腿长 H = -C_y (m) */
    float x_C;         /**< 轮心 C 相对髋轴 A 的纵向偏移 (m) */
    float phi_de;      /**< 杆 DE 与 +x 轴夹角 (rad) */
    float closure_err; /**< 闭环几何残差 (m) */
    uint8_t valid;     /**< 1=有效，0=超出几何行程 */
} four_bar_fk_t;

/**
 * @brief  计算四连杆正运动学（严格对齐 control/kinematics.py）。
 * @param  theta1_rad 主动臂 AD 相对 +x 轴向下摆动角 (rad)
 * @param  out        输出结构体指针
 * @retval 1=计算有效，0=输入指针空或超出四连杆行程
 */
uint8_t four_bar_fk(float theta1_rad, four_bar_fk_t *out);

/**
 * @brief  利用中心差分计算垂向腿长对髋关节角的雅可比 J = dH / dtheta1 (m/rad)。
 * @param  theta1_rad 主动臂角 (rad)
 * @retval J (m/rad)
 */
float four_bar_jacobian(float theta1_rad);

#ifdef __cplusplus
}
#endif

#endif /* USER_ALGORITHM_FOUR_BAR_KINEMATICS_H */
