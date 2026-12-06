# 下位机固件工程说明（STM32H723 / 达妙 CtrBoard-H7 / FreeRTOS）

本目录存放双足四连杆轮腿机器人的实机控制固件工程（CubeMX 6.19.0 + FreeRTOS CMSIS-RTOS v2 + Keil5 MDK-ARM AC6）。

## 1. 工程结构

```text
firmware/wheel_legged_h7/
├── wheel_legged_h7.ioc        # STM32CubeMX 工程（STM32H723VGT6, 480 MHz SYSCLK, 80 MHz FDCAN/SPI2）
├── Core/                      # CubeMX 生成层（仅在 freertos.c/spi.c/stm32h7xx_hal_msp.c 保留 USER CODE）
├── Drivers/                   # STM32H7xx HAL 驱动库
├── Middlewares/               # FreeRTOS V10.6.2 (CMSIS_RTOS_V2) + STM32 USB CDC
├── MDK-ARM/                   # Keil5 (Arm Compiler 6, IRAM1=0x24000000 AXI SRAM, Double FPU)
└── User/                      # 核心手写固件区（CubeMX 重生成不会被覆盖）
    ├── algorithm/             # 纯 C 数学与控制层（1:1 对齐阶段 4 Python 仿真真源）
    │   ├── robot_params.h     # 校准物理常数、四连杆几何、ID 与台架标定宏
    │   ├── four_bar_kinematics.c/.h
    │   ├── lqr_vmc.c/.h       # 变腿长 3 次多项式 LQR + 解耦 VMC 主动悬挂
    │   ├── mahony_ahrs.c/.h   # 6 轴互补滤波（含过载降权 + 连续 Yaw 展开）
    │   └── jump_fsm.c/.h      # 原地跳跃 5 阶段状态机
    ├── bsp/                   # 达妙 CtrBoard-H7 (DM-MC02) 板级驱动
    │   ├── bsp_dwt.c/.h       # 480 MHz DWT 微秒精密计时
    │   ├── bsp_fdcan.c/.h     # FDCAN1 (Offset=0) & FDCAN2 (Offset=256) 经典 1 Mbps
    │   ├── bsp_bmi088.c/.h    # SPI2 5 MHz BMI088 + TIM3_CH4 24V 温控保护
    │   ├── bsp_rc.c/.h        # UART5 (PD2) DMA+IDLE 通用遥控接收（DBUS/SBUS 预留）
    │   ├── bsp_adc.c/.h       # ADC1 (PA5) DMA 电池电压采样（已关高频 DMA 中断）
    │   ├── bsp_buzzer.c/.h    # TIM12_CH2 (PB15) 无源蜂鸣器
    │   └── bsp_vofa.c/.h      # VOFA+ JustFloat（USB CDC + USART1 无线数传）
    ├── devices/               # 电机协议与左右对称极性映射层
    │   ├── motor_m3508.c/.h   # FDCAN1: C620 ID 0x200 / 反馈 0x201(L), 0x202(R)
    │   └── motor_dm4310.c/.h  # FDCAN2: DM4310 V1.2 MIT 0x01/0x11(L), 0x02/0x12(R)
    ├── modules/               # 安全看门狗与整机状态机
    │   ├── offline_detect.c/.h
    │   ├── robot_shared.c/.h  # 无阻塞临界区快照与急停硬保护
    │   └── robot_fsm.c/.h
    └── tasks/                 # FreeRTOS 五任务实现
        ├── ins_task.c         # 1000 Hz (osPriorityRealtime)
        ├── robot_ctrl_task.c  # 1000 Hz 由 INS_Task 链式唤醒 (osPriorityHigh)
        ├── safety_cmd_task.c  #  200 Hz (osPriorityAboveNormal)
        ├── telemetry_task.c   #  100 Hz (osPriorityNormal)
        └── ui_buzzer_task.c   #   20 Hz (osPriorityLow)
```

---

## 2. VOFA+ JustFloat 16 通道波形表

同时通过 **Type-C USB 虚拟串口**（`USB_OTG_HS` Device FS CDC）与 **`USART1`（`PA9/PA10`, 921600 bps, 8N1）** 以 `100 Hz` 输出 JustFloat 帧：

| 通道 | 变量 | 单位 | 通道 | 变量 | 单位 |
| :---: | :--- | :---: | :---: | :--- | :---: |
| `ch[0]` | `pitch_deg` | ° | `ch[8]` | `tau_hL`（左髋力矩） | N·m |
| `ch[1]` | `roll_deg` | ° | `ch[9]` | `tau_hR`（右髋力矩） | N·m |
| `ch[2]` | `yaw_deg` | ° | `ch[10]` | `theta1_L_deg` | ° |
| `ch[3]` | `dx`（前进线速度） | m/s | `ch[11]` | `theta1_R_deg` | ° |
| `ch[4]` | `H_L_mm`（左腿长） | mm | `ch[12]` | `vbat`（电池电压） | V |
| `ch[5]` | `H_R_mm`（右腿长） | mm | `ch[13]` | `fsm_state`（0~6） | — |
| `ch[6]` | `tau_wL`（左轮力矩） | N·m | `ch[14]` | `fault_flags` | bitmask |
| `ch[7]` | `tau_wR`（右轮力矩） | N·m | `ch[15]` | `ctrl_dt_us`（单拍耗时） | μs |

---

## 3. 实机台架首测必做校准与安全流程

所有标定开关集中于 `User/algorithm/robot_params.h` 顶部：

1. **硬件极性与方向核对（架空轮子后进行）**：
   - 将机器人放在架子上（轮与腿悬空），接通 USB 打开 VOFA+：
   - **IMU 方向**：修改 `BMI088_BOARD_SPIN_MATRIX`，保证手扶机头**前倾 `pitch_deg > 0`、左高右低 `roll_deg > 0`、左转 `yaw_deg > 0`**。
   - **电压分压系数**：用万用表测 6S 电池实测电压，微调 `VBAT_DIVIDER_RATIO` 对齐 `ch[12]`。
   - **30° 机械标零与髋角方向**：保持失能态（右拨杆下档），手压双腿抵紧后方 **`30°` 硬限位**，按下板载按键 **`KEY (PA15)`** 保持 0.3 秒直至蜂鸣器双短鸣，然后向上扳腿观察 `ch[10]/ch[11]` 应从 `30°` 单调增大；反向则修改 `SIGN_HIP_L / SIGN_HIP_R`。
   - **轮毂反馈方向**：手向前推轮子，若两轮对应反馈同向正转，记录极性并配置 `SIGN_WHEEL_L / SIGN_WHEEL_R`。
2. **遥控器协议切换**：
   - 当前默认 `RC_PROTOCOL_MODE = RC_PROTO_DBUS`（`UART5` 100k 8E1）。若改用标准航模 SBUS 接收机，切为 `RC_PROTO_SBUS`；若使用反相信号硬件与否出现乱码，在 `Core/Src/usart.c` 中调整 `huart5.AdvancedInit.RxPinLevelInvert`。
3. **恒温加热开关**：
   - `IMU_HEATER_ENABLE_DEFAULT` 默认为 **`0`（关闭 24V 加热）**。在台架确认 IMU 读取与散热良好后，再按需改为 `1`。
4. **吊绳保护四步联调**：
   - ① 架空测总线在线与急停 → ② 吊绳保护下拨动右拨杆中档解锁软起身并原地站立 → ③ 地面低速前后巡航与转向 → ④ 平坦地面原地小跳并保存 VOFA+ 波形。

---

## 4. CubeMX 重新生成代码注意事项

若后续需要重新打开 `wheel_legged_h7.ioc` 生成代码，**生成后请在 Keil5 中复核以下两项**：
1. `Middlewares/FreeRTOS` 组内的 `port.c` 使用的是 `portable/GCC/ARM_CM4F/port.c`（兼容 Arm Compiler 6）；若 CubeMX 把它重置回 `RVDS/ARM_CM4F`，请换回 `GCC/ARM_CM4F`。
2. `Target -> IRAM1` 保持为 **`0x24000000`, `Size 0x50000`**（AXI SRAM），确保 `DMA1` 对全局缓冲区全覆盖。
