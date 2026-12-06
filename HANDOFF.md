# 双足四连杆轮腿式机器人毕业设计 —— 项目完整交接文档 (HANDOFF)

> **供任何新的云端或本地 AI 会话（Antigravity / Cloud Agent）直接阅读接手**。
> 读完本文件后，你无需向用户重复确认已经定稿的机械方案、电机选型、加工图纸、阶段 1～4 仿真与阶段 5 STM32H723 下位机固件架构；可直接推进**固件扩展、遥控协议完善、MuJoCo viewer 优化**及**阶段 6 毕业论文撰写**。

---

## 1. 项目定位与当前进度总览

- **项目名称**：四连杆双足轮腿式机器人毕业设计（直接加工最终整机，不做单独样机）
- **GitHub 私有仓库**：`https://github.com/jihu9490-lang/wheel-legged-robot`（主分支 `main`）
- **当前已完成里程碑**：
  - [x] **阶段 1**：总体方案设计、Ascento 四连杆参数优化（`scale=1.15`, $\theta_1 \in [34^\circ, 61^\circ]$）、可控性分析与 DM4310/M3508 扭矩校核
  - [x] **阶段 2**：MuJoCo 闭环物理仿真（LQR + 解耦 VMC 主动悬挂）、强冲击与减速带测试、线性 MPC 约束对比与原地跳跃越障仿真
  - [x] **阶段 3**：全套加工件 CAD（5mm 实心碳板 DXF + 5mm FR4 侧板 DXF + 3D 打印中框 STEP/STL + B1 6061 铝座/304 背板 STEP/DXF）、三轮结构深度评审、SolidWorks V2 **30°/45°/65° 三姿态全行程零干涉验证**与 **250 N 小腿有限元复核**
  - [x] **阶段 4**：将 SolidWorks V2 实测质量、质心与三维转动惯量回代至控制系统与 MJCF 仿真，全量重整定 LQR/MPC 增益调度，完成 `+203 g` 紧固件加压鲁棒性校验并输出 STM32 C 代码 `LQR_POLY_COEFFS[6][4]`
  - [x] **阶段 5（固件代码与编译/算法对拍已完成，待硬件到货后本地实机联调）**：完成达妙 `CtrBoard-H7 / DM-MC02`（`STM32H723VGT6`）CubeMX 6.19.0 工程与 FreeRTOS 5 任务、`User/` 下 21 个 C 模块编写；Keil5 AC6 全量编译 **`0 Error(s), 0 Warning(s)`**，C/Python 算法对拍完全对齐
- **云端 / 后续待开展任务**：
  - [ ] **实物加工（用户线下同步）**：拿 `cad/dxf/cnc_only/`、`cad/b1_housing/`、`cad/chassis/05_chassis_3d_print.stl` 下单 CNC/3D 打印与采购标准件
  - [ ] **阶段 5 进阶（云端可推进）**：确定遥控器具体型号（ELRS CRSF / DR16 DBUS / 航模 SBUS）并完善 `bsp_rc.c`、扩展 VOFA+ 在线调参接收解析、简化线性 MPC 切换开关与桌面 C 单元测试
  - [ ] **阶段 6（云端核心可推进）**：基于 `docs/01~05`、`docs/figures/01~16` 与 `firmware/wheel_legged_h7/User/` 架构整理毕业论文大纲、章节正文与实验对比模板；硬件到货后回本地按 [firmware/README.md](firmware/README.md) 第 3 节做 4 步实机联调与录波
  - [ ] **可选仿真体验修复（云端可推进）**：修复 `sim/run_sim.py` 与 `scripts/04_jump_simulation.py` 桌面 viewer 在 Windows 下每步 `time.sleep(0.001)` 导致的 15 倍慢动作及提前关窗 `ValueError`

---

## 2. 已最终定稿的硬件选型与机械加工架构

### 2.1 核心执行器、传感器与电源
| 组件 | 最终型号与核心规格 | 机械与控制关键接口 |
| :--- | :--- | :--- |
| **髋关节电机 (×2)** | 达妙 `DM-J4310-2EC V1.2 (24V)` | `Ø57 × 46.0 mm`，`325 g`，减速比 `10:1`，24V 额定 **`3.5 N·m @ 120 rpm`**，硬件峰值 `12.5 N·m`，**软件限幅 `10.0 N·m`**，CAN MIT 模式 `1 Mbps`；输出端比定子面凸出 `1.0 mm` |
| **轮毂电机 (×2)** | 大疆 `M3508 + C620`（**内伸布置**） | `Ø42 × 98 mm`，`365 g`，减速比 `3591/187 ≈ 19.2:1`，持续 **`3.0 N·m @ 469 rpm`**，峰值 `4.5 N·m`；前端 `4×M4 on PCD 35 mm`（螺孔限深 10 mm，须用矮头 `M4×12` 避让联轴器） |
| **驱动轮与联轴器 (×2)** | 新版 `Ø100.00 × 36.07 mm` 实心承重轮 + 高强铝 `10 mm` 抱紧联轴器 | 轮 `310 g` + 联轴器 `57 g` = **`367 g/侧`**；真实惯量 `I_wheel_tire = 0.000462141 kg·m²`，真实轮距 **`299.75 mm`** |
| **主控与电池** | 达妙 `CtrBoard-H7` (`DM-MC02`) + 亿纬 `6S 5000mAh 21700-50PL` | `STM32H723VGT6`，`56 × 40 mm`（`4×M2` 孔距 `36 × 36 mm`，板载 `BMI088` + 双路 FDCAN）；电池 `75 × 66 × 44 mm`，`480 g` |

### 2.2 加工件与铰点标准件定稿
- **腿部四连杆（5.0 mm T300 实心碳纤维板，严禁开减重槽）**：`01_thigh_L2_140mm`、`02_shank_CE_172.5mm`（C 孔已扩至 **`Ø26.5 mm`**）、`03_aux_link_L3_144.5mm`；6 处铰点 `Ø10.0 H7`。
- **侧板与中框**：`04_chassis_side_plate`（`5.0 mm` FR4 ×2，含双 M4 `30°/65°` 硬限位孔）+ `05_chassis_3d_print`（3D 打印左右敞开轻量化中框 + 4×`Ø8×180` 对锁柱，含 C620 出线缺口与后壁 `Ø5.0 mm` 穿线孔）。
- **B1 组件、衬套与垫盘**：`06_b1_housing_6061` + `07_b1_backing_plate_304` + `SF-1 0805 / SF-1F 0806` + `Ø8 f7` 轴肩螺栓；DM4310 垫盘定稿 **`Ø35 × 6.0 mm`**；CNC 下单包位于 `cad/dxf/cnc_only/`（5 个纯加工 R12 DXF）。

---

## 3. 已明确否决与废弃的旧方案（切勿回退）

1. ❌ **碳板开减重槽**（仅省 `49.4 g`，刚度降 `31%~39%`）。
2. ❌ **微型滚珠轴承（`F686ZZ/F688ZZ/698ZZ`）**（静载不足，极端铰点载荷 `928~1624 N` 下必压痕）。
3. ❌ **B2 单 M8 螺栓 + 隔套** 与 **FR4 内侧 M4 90° 沉头孔**。
4. ❌ **单片普通 `DIN 2093 M4` 小碟簧**（在 2250 N 预紧下直接压平失效）。
5. ❌ **`7.0 mm` DM4310 垫盘** 与 **`Ø23.0 mm` 小腿 C 孔**（V1 实测干涉，已修订为 `6.0 mm` 与 `Ø26.5 mm`）。
6. ❌ **SW 镜像 `M3508` 实体**、**3D 打印左右塑料侧壁**、**`01/03` 连杆同层共面**。

---

## 4. 阶段 4 校准参数表、STM32 增益与仿真基线

### 4.1 真实惯量与几何参数（`control/robot_params.py` & `User/algorithm/robot_params.h`）
| 参数名 | 校准后数值 | 物理含义与来源 |
| :--- | :---: | :--- |
| `M_body` | **`2.497 kg`** | SolidWorks V2 45° 上层机身实测 `2.49691 kg` |
| `m_wheel_motor` / `m_wheel_tire` | **`0.365` / `0.367 kg`** | M3508 定子（仅平动）+ 旋转轮/联轴器组件（`m_wheel = 0.732 kg`） |
| `I_wheel_tire_sw` / `rotor` | **`0.000462141` / `0.0018 kg·m²`** | SW 实测轮端惯量 + 19.2:1 折算转子惯量估算 |
| `r_wheel` / `D_track` | **`0.050 m`** / **`0.29975 m`** | Ø100 mm 轮半径 / SW V2 真实轮距 |
| `z_com_offset` | **`-0.00206 m`** | SW V2 机身质心相对髋轴垂向偏置 |
| `Jp` / `Jy` / `Jx` | **`0.01042` / `0.01768` / `0.01667 kg·m²`** | SW V2 `Lzz`（俯仰）/ `Lyy`（偏航）/ `Lxx`（横滚） |

### 4.2 最终版 STM32H7 变腿长 LQR 多项式增益数组（已内置 `User/algorithm/lqr_vmc.c`）
由 [scripts/02_lqr_design.py](scripts/02_lqr_design.py) 求解（$L_{\text{eff}} \in [0.15, 0.25]\text{ m}$，最大拟合相对误差 **`0.0033%`**）：
- `k1`: `{  0.000000f,   0.000000f,   0.000000f, -0.577350f }` (`x`)
- `k2`: `{ 11.920486f,  -9.594369f,   2.693402f, -1.945108f }` (`dx`)
- `k3`: `{-36.255256f,  31.981801f, -16.741498f, -5.031601f }` (`pitch`)
- `k4`: `{  4.087064f,  -4.473356f,  -1.014438f, -0.887830f }` (`dpitch`)
- `k5`: `{  0.000000f,   0.000000f,   0.000000f,  1.154701f }` (`yaw`)
- `k6`: `{  0.000000f,   0.000000f,   0.000000f,  0.449227f }` (`dyaw`)

### 4.3 阶段 4 仿真回归基线
- **SW V2 零干涉与 FEA**：自制件干涉 `0`；小腿 250 N 峰值 von Mises 应力 **`268.985 MPa`**（安全系数 **`1.784`**），最大合位移 `8.820 mm`。
- **16s MuJoCo 综合闭环**：稳态 `|Pitch|=0.032°`，`+12 N` 冲击 `6.370°`，3.2 cm 单侧减速带 `|Roll|=0.245°`（解耦 VMC 降幅 `86.4%`）；轮/髋峰值力矩 `0.747 / 3.105 N·m`。
- **原地跳跃与加压鲁棒**：轮底离地 **`78.80 mm`**；机身加压 `+203 g` 至 `2.70 kg` 不调参仍稳态 `0.033°`。

---

## 5. 阶段 5 STM32H723 固件交付基线（达妙 `CtrBoard-H7 / DM-MC02`）

### 5.1 硬件、时钟与关键引脚配置（`firmware/wheel_legged_h7/wheel_legged_h7.ioc`）
- **MCU 与核心选项**：`STM32H723VGT6`（LQFP100, `LDO + VOS0`），HSE **`24 MHz`**（LSE 关闭以释放 `PC14/PC15`），**`SYSCLK = 480 MHz`**、**`HCLK = 240 MHz`**、`APB1~4 = 120 MHz`、`Timer = 240 MHz`、`FDCAN / SPI2 = 80 MHz`、`USB = HSI48 (48 MHz)`、`ADC = per_ck / 4 (16 MHz)`、`HAL Timebase = TIM6`。
- **内存与缓存**：`CPU ICache = Enabled`、`CPU DCache = Disabled`（根除 DMA 缓存脏数据问题）；Keil5 **`IRAM1 = 0x24000000, Size = 0x50000` (320 KiB AXI SRAM)**（保证 `DMA1` 可访问全量全局缓冲区）；`PC2_C`（`stm32h7xx_hal_msp.c`）与 `PC3_C`（`gpio.c`）SYSCFG 模拟开关均已闭合。

| 功能模块 | 外设 | 物理引脚 | 关键配置参数 |
| :--- | :--- | :--- | :--- |
| **可控电源** | `GPIO_Output` | `PC14`, `PC13`, `PC15` | `POWER_24V_1`, `POWER_24V_2`, `POWER_5V` 初始 `High` |
| **轮毂电机 (×2)** | **`FDCAN1`** | `PD0 (RX)`, `PD1 (TX)` | Classic 1 Mbps (`Offset=0`), M3508+C620 (`TX 0x200`, `RX 0x201/0x202`) |
| **髋关节电机 (×2)** | **`FDCAN2`** | `PB5 (RX)`, `PB6 (TX)` | Classic 1 Mbps (**`Offset=256`**), DM-J4310 V1.2 MIT (`TX 0x01/0x02`, `RX 0x11/0x12`) |
| **板载 IMU** | **`SPI2` + `TIM3_CH4`** | `PB13/PC1/PC2_C`, `CS: PC0/PC3_C`, `PB1` | 5.0 MHz Mode 3 (±6g / ±2000 dps)；`TIM3_CH4` 1 kHz 默认 `Pulse=0`（保护关断 24V 加热） |
| **遥控接收（预留）** | **`UART5`** | `PD2 (RX)`, `PC12 (TX)` | `100000 bps 9E1` + `DMA1_Stream0 (Circular)` + IDLE 中断（支持 DBUS/SBUS 切换） |
| **双路 VOFA+** | `USB_OTG_HS` + `USART1` | `PA11/PA12` + `PA9/PA10` | USB CDC VCP + `921600 bps 8N1` DMA (`Stream1/2`)，100 Hz JustFloat 16 通道 |
| **电压 / 蜂鸣 / 按键** | `ADC1` / `TIM12_CH2` / `GPIO` | `PA5` / `PB15` / `PA15` | 16-bit DMA Circular（已禁 HT/TC/ADC 中断）/ 2 kHz PWM / 上拉输入 `KEY` |

### 5.2 FreeRTOS 5 任务分配（CMSIS-RTOS v2，`HEAP = 65536`）
1. **`INS_Task`**（`1000 Hz`, `osPriorityRealtime`, 1024 W）：BMI088 SPI2 读取 → 安装矩阵旋转 → 前 1500 拍静止零偏标定与重力对齐 → Mahony 滤波（含过载降权）→ 写入 `g_imu_snap` → **`xTaskNotifyGive(RobotCtrl_TaskHandle)`**。
2. **`RobotCtrl_Task`**（`1000 Hz`, `osPriorityHigh`, 1536 W）：由 `INS_Task` 链式唤醒（`3 ms` 超时兜底，开机前 `1500 ms` 豁免等待 BMI088 初始化）→ 整机状态机 `robot_fsm_step`（`INIT -> SAFE_DISARMED <-> CALIB_ZERO -> SOFT_STANDUP -> BALANCE_RUN <-> JUMP_SEQ` / `FAULT_ESTOP`）→ 同步下发 `FDCAN1/2`。
3. **`Safety_Cmd_Task`**（`200 Hz`, `osPriorityAboveNormal`, 512 W）：`UART5` 遥控平滑 + `PA15` 按键消抖 + 6 节点离线看门狗 + `|Pitch|>40° / |Roll|>35°` 倾倒与 `<19.8 V` 欠压联锁。
4. **`Telemetry_Task`**（`100 Hz`, `osPriorityNormal`, 1024 W）：**首行显式调用 `MX_USB_DEVICE_Init()`**，输出 16 通道 VOFA+ JustFloat。
5. **`UI_Buzzer_Task`**（`20 Hz`, `osPriorityLow`, 256 W）：开机音/标零双短鸣/急停低电报警 + 各任务堆栈水位采样。

### 5.3 `User/` 模块树（21 个 `.c` 文件 + 配套 `.h`）
- `User/algorithm/`：`robot_params.h`、`four_bar_kinematics.c/.h`、`lqr_vmc.c/.h`、`mahony_ahrs.c/.h`、`jump_fsm.c/.h`
- `User/bsp/`：`bsp_dwt.c/.h`、`bsp_fdcan.c/.h`、`bsp_bmi088.c/.h`、`bsp_rc.c/.h`、`bsp_adc.c/.h`、`bsp_buzzer.c/.h`、`bsp_vofa.c/.h`
- `User/devices/`：`motor_m3508.c/.h`、`motor_dm4310.c/.h`
- `User/modules/`：`offline_detect.c/.h`、`robot_shared.c/.h`、`robot_fsm.c/.h`
- `User/tasks/`：`ins_task.c`、`robot_ctrl_task.c`、`safety_cmd_task.c`、`telemetry_task.c`、`ui_buzzer_task.c`

### 5.4 编译与算法对拍实测结果 & 关键防坑记录
- **Keil5 编译**：`Arm Compiler 6.10.1` 全量重编译 **`0 Error(s), 0 Warning(s)`**；**`Code=89520, RO-data=1204, RW-data=296, ZI-data=82576`**（Flash ~8.7%，AXI SRAM ~25.3%）。
- **C vs Python 对拍**（`gcc -std=c11 -Wall -Wextra -Werror`）：`four_bar_fk` `dH <= 7.72e-8 m`，雅可比（步长 `1e-3f`）`dJ <= 4.93e-5 m/rad`，`LQR` 增益差 `4.80e-7`，悬停/巡航力矩差 `1.24e-4 N·m`，Mahony 前倾 `10°` 符号精度 `0.0000°`。
- **已修复防坑点**：
  1. `bsp_rc.c`：`UART5_RX` 为 `DMA_CIRCULAR`，已改用 `s_rc_last_pos` 环形增量拷贝，仅在出错回调重启 DMA；
  2. `bsp_adc.c`：已关闭 `DMA1_Stream3` HT/TC 与 `ADC_IRQn` 中断防 50 kHz 中断风暴；
  3. `bsp_vofa.c`：USB CDC 发送前已校验 `hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceHS.pClassData != NULL`；
  4. `robot_ctrl_task.c`：开机前 `1500 ms` 豁免 `FAULT_CTRL_TIMEOUT`，兼容 BMI088 最多 5 次初始化重试；
  5. **若在本地重跑 CubeMX**：须保留 `Middlewares/FreeRTOS` 下的 `GCC/ARM_CM4F/port.c`（兼容 AC6）以及 Keil `IRAM1=0x24000000`。

---

## 6. 未入 Git 本地资产 & 云端工作边界

以下目录/文件受 `.gitignore` 忽略或位于工作区外，**不在 GitHub 仓库中**：
1. `cad/step/`、`cad/sw_project/`（外购件官方 STEP 与 SolidWorks 原生装配，阶段 3/4 已闭环定稿）；
2. `firmware/*/MDK-ARM/wheel_legged_h7/`、`*.axf`、`*.o`、`*.hex`、`*.uvoptx`、`*.uvguix.*`、`*.log`（Keil 编译产物，可在本地一键重建）；
3. 用户早期参考旧步兵工程 `d:\desktop\ggg\Quanxiang_6_3(1)`（阶段 5 已完成架构与算法重写移植，云端已不再依赖该旧工程）。

**云端能做 vs 本地来做**：
- **云端可直接完成**：遥控协议最终适配（如 ELRS CRSF）、VOFA+ 调参解析、线性 MPC C 语言移植/桌面单测、MuJoCo viewer 同步修复、阶段 6 毕业论文正文与图表整理。
- **须回本地进行**：用 Keil5/ST-Link 烧录并按 [firmware/README.md](firmware/README.md) 第 3 节执行四步实机台架联调（先在 `robot_params.h` 核对 `BMI088_BOARD_SPIN_MATRIX`、`SIGN_WHEEL_L/R`、`SIGN_HIP_L/R` 与 `VBAT_DIVIDER_RATIO`）。

---

## 7. 协作与工程原则约束

1. **语言规范**：所有回复、代码注释、文档与计划一律使用**简体中文**（专有名词、路径、代码标识符与命令行保留英文）。
2. **绝对诚实与实跑验证**：未经实际运行/编译验证绝不虚报结果；严禁把未公开的 M3508 内部轴承估算当官方参数，或把理论 Archard 磨损估算当实际寿命保证。
3. **固件聚焦原则**：保持当前 `User/` 模块的清晰低耦合 C11 架构，避免无谓抽象。
