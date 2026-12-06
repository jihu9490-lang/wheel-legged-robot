/**
 * @file    robot_shared.h
 * @brief   FreeRTOS 任务间零阻塞原子快照共享与紧急停机安全接口。
 */

#ifndef USER_MODULES_ROBOT_SHARED_H
#define USER_MODULES_ROBOT_SHARED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 故障位掩码定义 */
#define FAULT_NONE              (0x0000UL)
#define FAULT_IMU_OFFLINE       (1UL << 0)
#define FAULT_RC_OFFLINE        (1UL << 1)
#define FAULT_WHEEL_L_OFFLINE   (1UL << 2)
#define FAULT_WHEEL_R_OFFLINE   (1UL << 3)
#define FAULT_HIP_L_OFFLINE     (1UL << 4)
#define FAULT_HIP_R_OFFLINE     (1UL << 5)
#define FAULT_TILT_ESTOP        (1UL << 6)
#define FAULT_DM4310_ERR        (1UL << 7)
#define FAULT_VBAT_LOW          (1UL << 8)
#define FAULT_CTRL_TIMEOUT      (1UL << 9)
#define FAULT_STACK_OR_MALLOC   (1UL << 10)

typedef enum {
    FSM_INIT          = 0,
    FSM_SAFE_DISARMED = 1,
    FSM_CALIB_ZERO    = 2,
    FSM_SOFT_STANDUP  = 3,
    FSM_BALANCE_RUN   = 4,
    FSM_JUMP_SEQ      = 5,
    FSM_FAULT_ESTOP   = 6
} robot_fsm_state_t;

typedef struct {
    float pitch;
    float roll;
    float yaw;
    float dpitch;
    float droll;
    float dyaw;
    float acc_z;
    float temp_c;
    uint8_t ready;      /**< 1=静止零偏校准完成且姿态就绪 */
    uint32_t seq;
} imu_snapshot_t;

typedef struct {
    float v_ref;
    float dyaw_ref;
    float H_ref;
    uint8_t want_armed; /**< 1=遥控要求解锁，0=安全锁止 */
    uint8_t want_calib; /**< 1=触发 30 deg 标零 */
    uint8_t want_jump;  /**< 1=跳变触发跳跃 */
    uint8_t estop_req;  /**< 1=遥控主动急停或不可解锁 */
} cmd_snapshot_t;

typedef struct {
    float pitch_deg;
    float roll_deg;
    float yaw_deg;
    float dx;
    float H_L_mm;
    float H_R_mm;
    float tau_wL;
    float tau_wR;
    float tau_hL;
    float tau_hR;
    float theta1_L_deg;
    float theta1_R_deg;
    float vbat;
    robot_fsm_state_t fsm_state;
    uint32_t fault_flags;
    uint32_t ctrl_dt_us;
    uint8_t calib_done;
    uint8_t just_calibrated_beep;
    uint8_t vbat_warn;
} telem_snapshot_t;

void shared_init(void);

void shared_write_imu(const imu_snapshot_t *src);
void shared_read_imu(imu_snapshot_t *dst);

void shared_write_cmd(const cmd_snapshot_t *src);
void shared_read_cmd(cmd_snapshot_t *dst);

void shared_write_fault(uint32_t flags);
void shared_set_fault_bit(uint32_t bit);
uint32_t shared_read_fault(void);

void shared_write_vbat(float vbat, uint8_t warn_flag);
void shared_read_vbat(float *vbat, uint8_t *warn_flag);

void shared_write_telem(const telem_snapshot_t *src);
void shared_read_telem(telem_snapshot_t *dst);
void shared_set_calib_beep(void);
uint8_t shared_consume_calib_beep(void);

void shared_set_stack_hwm(uint8_t idx, uint32_t words);
uint32_t shared_get_stack_hwm(uint8_t idx);

/**
 * @brief  硬急停保护函数（向四颗电机立即发送零电流与失能帧），可在 Hook/Fault 中安全调用。
 */
void robot_emergency_stop_now(void);

#ifdef __cplusplus
}
#endif

#endif /* USER_MODULES_ROBOT_SHARED_H */
