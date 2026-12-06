# 轮腿机器人毕业设计项目 (Wheeled-Legged Robot Thesis Project)

本项目用于**四连杆双足轮腿式机器人**毕业设计的总体方案设计、机构参数优化、动力学建模、MuJoCo 物理仿真、STM32H7 实机部署以及论文实验分析。

- **核心硬件配置**：2× 达妙 DM-J4310 V1.2（髋关节） + 2× 大疆 M3508/C620 + 新版 $\varnothing 100\text{ mm}$ 轮/高强铝联轴器 + 达妙 CtrBoard-H7 + 3D 打印中框 + CNC 5mm 实心碳板/FR4 侧板 + B1 铝座与全自润滑衬套
- **控制算法路线**：变腿长增益调度 LQR + 解耦 VMC 主动悬挂（保底），线性 MPC 约束控制与原地跳跃（进阶）

## 目录结构

```text
wheel-legged-robot/
├── control/
│   ├── README.md
│   ├── robot_params.py             # 整机物理尺寸、四连杆几何与电机约束统一配置
│   ├── kinematics.py               # 四连杆正运动学与垂向雅可比模块
│   ├── lqr_vmc_controller.py       # 变腿长 LQR + 解耦 VMC 主动悬挂控制器
│   └── mpc_controller.py           # 带力矩约束与终端代价的线性 MPC 控制器
├── sim/
│   ├── README.md
│   ├── generate_mjcf.py            # MJCF 四连杆闭环模型生成器（含电机包覆与质心配平）
│   ├── wheel_legged.xml            # 生成的 MuJoCo 物理模型（含单侧减速带）
│   └── run_sim.py                  # 16s 四阶段综合仿真与 3D 可视化入口
├── cad/
│   ├── README.md                   # SolidWorks CAD 与加工目录说明
│   ├── dxf/                        # 最终加工 R12 DXF 图纸 (01~04 + 07 背板 + cnc_only/)
│   ├── b1_housing/                 # B1 6061 铝座与 304 背板 .step 实体
│   └── chassis/                    # 3D 打印左右敞开轻量化中框 .step / .stl
├── firmware/
│   ├── README.md                   # STM32H7 固件说明、VOFA+ 16 通道与台架联调清单
│   └── wheel_legged_h7/            # CubeMX + FreeRTOS + Keil5 AC6 完整工程（含 User/ 控制源码）
├── scripts/
│   ├── README.md
│   ├── 01_four_bar_analysis.py     # 四连杆运动学、雅可比与 DM4310 扭矩校核
│   ├── 02_lqr_design.py            # 状态空间可控性分析、变腿长 LQR 拟合与三工况仿真
│   ├── 03_mpc_vs_lqr_mujoco.py     # MPC vs LQR 抗饱和 & 解耦悬挂对比实验
│   ├── 04_jump_simulation.py       # MuJoCo 原地跳跃越障闭环仿真
│   ├── 05_generate_cad_dxf.py      # 参数化生成 CNC 碳板/FR4 最终 DXF 蓝图包
│   ├── 06_generate_chassis_cad.py  # 参数化生成 3D 打印机身中框 STEP/STL
│   ├── 07_structural_and_load_analysis.py       # MuJoCo 多工况载荷提取与结构安全核验
│   ├── 08_bushing_and_b1_deep_verification.py   # 自润滑衬套 PV/偏心受力及含摩擦间隙仿真
│   └── 09_generate_b1_housing_cad.py            # 生成 B1 6061 铝座与 304 背板 STEP/DXF
├── docs/
│   ├── README.md
│   ├── 01_overall_design_plan.md   # 毕业设计总体技术方案、避坑清单与 SW 指南
│   ├── 02_solidworks_modeling_guide.md # SolidWorks 6 步实操手册与最终定稿 BOM
│   ├── 03_structural_verification_report.md # 第二轮结构评审定量交叉验证报告
│   ├── 04_bushing_and_b1_verification.md    # 衬套 PV、B1 铝座与含摩擦/间隙 MuJoCo 报告
│   ├── 05_stage4_inertia_calibration_report.md # SW V2 零干涉、250N FEA 与真实惯量回代报告
│   └── figures/                    # 自动生成的仿真与设计验证高清图表（含 SW 论文配图）
├── requirements.txt
├── HANDOFF.md                      # 项目完整交接文档（供本地/云端新会话接手阶段 5~6）
└── README.md
```

## 快速开始

### 1. 环境准备（项目内置 `.venv`）

本机已配置 Python 虚拟环境 `.venv`（含 `numpy`、`scipy`、`matplotlib`、`mujoco==3.2.3`）。如需在新环境复现：

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

### 2. 运行分析脚本与 MuJoCo 闭环仿真

```powershell
# 阶段 1：四连杆尺寸优化、DM-J4310 扭矩校核与 SolidWorks 参考尺寸输出
.\.venv\Scripts\python.exe scripts/01_four_bar_analysis.py

# 阶段 1：倒立摆状态空间分析、变腿长 LQR 多项式拟合与闭环三工况仿真
.\.venv\Scripts\python.exe scripts/02_lqr_design.py

# 阶段 2：MuJoCo 16s 综合闭环仿真（支持 headless / viewer）
.\.venv\Scripts\python.exe sim/run_sim.py --mode viewer

# 阶段 2 进阶：MPC vs LQR & 解耦主动悬挂对比实验
.\.venv\Scripts\python.exe scripts/03_mpc_vs_lqr_mujoco.py

# 阶段 2 进阶：MuJoCo 原地跳跃越障仿真（支持 headless / viewer）
.\.venv\Scripts\python.exe scripts/04_jump_simulation.py --mode viewer
```

## 研发进度清单

- [x] **阶段 1**：确定总体技术方案、四连杆构型参数（`scale=1.15`, $\theta_1 \in [34^\circ, 61^\circ]$）与 DM4310/M3508 扭矩校核
- [x] **阶段 1**：完成 6 维状态空间建模与变腿长 LQR 3 次多项式增益调度设计（拟合误差 `0.0034%`）
- [x] **阶段 2**：搭建 MuJoCo 四连杆闭环仿真环境，跑通 LQR + 解耦 VMC 平衡、变腿长、抗冲击与单侧过减速带（`|Roll| <= 0.30°`）
- [x] **阶段 2 进阶**：实现带约束线性 MPC 对比实验与原地跳跃仿真（离地间隙 `80.58 mm`，落地稳态 `0.026°`）
- [x] **阶段 3**：完成 SolidWorks 3D 建模（机身 3D 打印 + 5mm 实心碳板/FR4 + B1 铝座/背板）、全行程零干涉验证与 250 N 小腿有限元复核
- [x] **阶段 4**：完成 SolidWorks V2 真实质量/质心/惯量（`M_body=2.497 kg`, `Jp=0.01042 kg·m²`, `I_wheel_tire=0.000462 kg·m²`）回代、LQR/MPC 全量重整定（拟合误差 `0.0033%`，跳高 `78.80 mm`）与 `+203 g` 鲁棒性验证，输出最终 STM32 C 数组
- [x] **阶段 5（代码开发与编译验证）**：完成达妙 `CtrBoard-H7`（`STM32H723VGT6`）CubeMX + FreeRTOS 5 任务架构与 `User/` 21 个 C 模块编写，Keil5 AC6 `0 Error, 0 Warning`（`Code=89,520 B, RW+ZI=82,872 B`），C/Python 算法对拍误差 `<= 1.24e-4 N·m`（待硬件到货后实机联调）
- [ ] **阶段 6**：整理实验对比波形（LQR vs MPC）与毕业论文撰写
