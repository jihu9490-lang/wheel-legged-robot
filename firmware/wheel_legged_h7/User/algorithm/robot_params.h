/**
 * @file    robot_params.h
 * @brief   双足四连杆轮腿机器人物理参数、执行器约束与台架标定宏定义。
 *
 * 严格对齐阶段 4 校准真源：
 *   - control/robot_params.py
 *   - control/kinematics.py
 *   - control/lqr_vmc_controller.py
 */

#ifndef USER_ALGORITHM_ROBOT_PARAMS_H
#define USER_ALGORITHM_ROBOT_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. 实机台架一站式标定与开关宏（上车调试优先检查此区域）
 * ========================================================================== */

/* 左右对称安装电机极性符号映射（统一保证：前进为正、前倾Pitch>0、左转Yaw>0、左高Roll>0、伸腿theta1增大为正） */
#define SIGN_WHEEL_L                (+1.0f)
#define SIGN_WHEEL_R                (-1.0f)
#define SIGN_HIP_L                  (+1.0f)
#define SIGN_HIP_R                  (-1.0f)

/* 板载 BMI088 24V 恒温加热默认使能开关：首版必须置 0 关闭，确认姿态稳定后再按需开启 */
#define IMU_HEATER_ENABLE_DEFAULT   (0)

/* 电池分压比（上电后使用万用表实测并校准此值） */
#define VBAT_DIVIDER_RATIO          (11.0f)

/* 台架无遥控器测试开关：默认 0 严禁无遥控解锁；仅台架带保护挂绳测试时临时置 1 */
#define ALLOW_BENCH_NO_RC_TEST      (0)

/* VOFA+ 波形通道输出开关 */
#define VOFA_USE_USB_CDC            (1)
#define VOFA_USE_USART1             (1)

/* 遥控器协议预留宏：0=DBUS(DR16/DT7 18B), 1=SBUS(25B), 2=NONE */
#define RC_PROTO_DBUS               (0)
#define RC_PROTO_SBUS               (1)
#define RC_PROTO_NONE               (2)
#define RC_PROTOCOL_MODE            RC_PROTO_DBUS

/* 板载 BMI088 坐标系 -> 机体系(+X前, +Y左, +Z上) 安装旋转矩阵（默认单位阵，按实车装板方向调整） */
#define BMI088_BOARD_SPIN_MATRIX    \
    {                               \
        { 1.0f,  0.0f,  0.0f },     \
        { 0.0f,  1.0f,  0.0f },     \
        { 0.0f,  0.0f,  1.0f }      \
    }

/* ============================================================================
 * 2. 数学常量
 * ========================================================================== */
#define MATH_PI_F                   (3.14159265358979323846f)
#define MATH_TWO_PI_F               (6.28318530717958647692f)
#define DEG_TO_RAD_F                (0.01745329251994329577f)
#define RAD_TO_DEG_F                (57.2957795130823208768f)

/* ============================================================================
 * 3. 四连杆几何尺寸 (Ascento 比例, scale = 1.15, 单位: m / rad)
 * ========================================================================== */
#define FB_SCALE                    (1.15f)
#define FB_L1                       (0.138482425f)  /* C -> D 小腿主段 */
#define FB_L2                       (0.139934875f)  /* A -> D 主动臂 */
#define FB_L3                       (0.144521535f)  /* B -> E 辅助臂 */
#define FB_L4                       (0.067525470f)  /* A -> B 机架固定臂 */
#define FB_L23                      (0.034017575f)  /* D -> E 膝部延伸段 */

#define FB_THETA2_RAD               (0.785398163397f) /* 45.0 deg */
#define FB_THETA1_ZERO_RAD          (0.523598775598f) /* 30.0 deg 机械硬限位标零角 */
#define FB_THETA1_MIN_RAD           (0.593411945678f) /* 34.0 deg 工作下限 */
#define FB_THETA1_MAX_RAD           (1.064650843717f) /* 61.0 deg 工作上限 */
#define FB_THETA1_SOFT_MIN_RAD      (0.558505360638f) /* 32.0 deg 软限位保护下限 */
#define FB_THETA1_SOFT_MAX_RAD      (1.099557428756f) /* 63.0 deg 软限位保护上限 */
#define FB_THETA1_CLAMP_MIN_RAD     (0.436332312999f) /* 25.0 deg 正运动学安全钳位下限 */
#define FB_THETA1_CLAMP_MAX_RAD     (1.151917306316f) /* 66.0 deg 正运动学安全钳位上限 */

/* ============================================================================
 * 4. 整机动力学参数（SolidWorks V2 实测校准真值）
 * ========================================================================== */
#define ROBOT_M_BODY                (2.497f)        /* 上层机身质量 (kg) */
#define ROBOT_M_WHEEL               (0.732f)        /* 单侧末端总质量 (M3508 0.365 + 轮与联轴器 0.367 kg) */
#define ROBOT_R_WHEEL               (0.050f)        /* 驱动轮半径 (m) */
#define ROBOT_D_TRACK               (0.29975f)      /* 左右驱动轮中心距 (m) */
#define ROBOT_Z_COM_OFFSET          (-0.00206f)     /* 机身质心相对髋轴垂向偏置 (m) */
#define ROBOT_GRAVITY               (9.81f)         /* 重力加速度 (m/s^2) */

/* ============================================================================
 * 5. 执行器约束与 CAN ID 分配
 * ========================================================================== */
#define JOINT_TAU_MAX               (10.0f)         /* DM4310 髋关节软件力矩限幅 (N*m) */
#define WHEEL_TAU_MAX               (4.5f)          /* M3508 轮端软件力矩限幅 (N*m) */

#define M3508_GEAR_RATIO            (3591.0f / 187.0f) /* ~19.2032 */
#define M3508_KT_WHEEL              (0.30f)         /* 轮端等效转矩电流系数 N*m/A (按 4.5 N*m @ ~15A 校准，实机可微调) */
#define C620_CURRENT_LIMIT_A        (20.0f)
#define C620_CMD_LIMIT              (16384)
#define C620_TX_ID                  (0x200U)
#define C620_LEFT_RX_ID             (0x201U)
#define C620_RIGHT_RX_ID            (0x202U)

#define DM4310_P_MAX                (12.5f)         /* MIT 位置量程 (rad) */
#define DM4310_V_MAX                (30.0f)         /* MIT 速度量程 (rad/s) */
#define DM4310_T_MAX                (10.0f)         /* MIT 力矩量程 (N*m) */
#define DM4310_KP_MAX               (500.0f)
#define DM4310_KD_MAX               (5.0f)
#define DM4310_LEFT_TX_ID           (0x01U)
#define DM4310_LEFT_RX_ID           (0x11U)
#define DM4310_RIGHT_TX_ID          (0x02U)
#define DM4310_RIGHT_RX_ID          (0x12U)

/* ============================================================================
 * 6. VMC 与变腿长 LQR 默认控制参数
 * ========================================================================== */
#define VMC_KP_LEG                  (600.0f)
#define VMC_KD_LEG                  (45.0f)
#define VMC_KP_ROLL                 (260.0f)
#define VMC_KD_ROLL                 (24.0f)
#define VMC_KP_LEG_LAND             (650.0f)
#define VMC_KD_LEG_LAND             (68.0f)

#define LQR_L_MIN                   (0.15f)
#define LQR_L_MAX                   (0.25f)
#define LEG_H_DEFAULT               (0.20f)
#define LEG_H_MIN                   (0.16f)
#define LEG_H_MAX                   (0.24f)

/* ============================================================================
 * 7. 安全保护与看门狗阈值
 * ========================================================================== */
#define SAFETY_ESTOP_PITCH_RAD      (0.6981317008f) /* 40.0 deg */
#define SAFETY_ESTOP_ROLL_RAD       (0.6108652382f) /* 35.0 deg */
#define SAFETY_TILT_HOLD_MS         (10U)
#define SAFETY_RC_TIMEOUT_MS        (150U)
#define SAFETY_MOTOR_TIMEOUT_MS     (50U)
#define SAFETY_IMU_TIMEOUT_MS       (20U)
#define SAFETY_VBAT_WARN_V          (21.0f)
#define SAFETY_VBAT_CUTOFF_V        (19.8f)

#ifdef __cplusplus
}
#endif

#endif /* USER_ALGORITHM_ROBOT_PARAMS_H */
