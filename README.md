# 轮腿机器人毕业设计项目 (Wheeled-Legged Robot Thesis Project)

本项目用于**四连杆双足轮腿式机器人**毕业设计的总体方案设计、机构参数优化、动力学建模、MuJoCo 物理仿真、STM32H7 实机部署以及论文实验分析。

- **核心硬件配置**：2× 达妙 DM-J4310（髋关节） + 2× 大疆 M3508 / C620（轮毂驱动） + 达妙 STM32H7 开发板（板载 BMI088） + 3D 打印机身 + CNC 玻纤/碳板四连杆
- **控制算法路线**：变腿长增益调度 LQR + VMC 虚拟力控制（保底），线性 MPC 抗饱和对比与原地跳跃（进阶）

## 目录结构

```text
wheel-legged-robot/
├── control/
│   ├── README.md
│   ├── robot_params.py             # 整机物理尺寸、四连杆几何与电机约束统一配置
│   ├── kinematics.py               # 四连杆正运动学与垂向雅可比模块
│   └── lqr_vmc_controller.py       # 变腿长 LQR + VMC 主动悬挂联合控制器
├── sim/
│   ├── README.md
│   ├── generate_mjcf.py            # MJCF 四连杆闭环模型生成器（零初始约束误差）
│   ├── wheel_legged.xml            # 生成的 MuJoCo 物理模型（含单侧减速带）
│   └── run_sim.py                  # 16s 四阶段综合仿真与 3D 可视化入口
├── firmware/
│   └── README.md                   # STM32H7 + FreeRTOS 固件（阶段 5）
├── scripts/
│   ├── README.md
│   ├── 01_four_bar_analysis.py     # 四连杆运动学、雅可比与 DM4310 扭矩校核
│   └── 02_lqr_design.py            # 状态空间可控性分析、变腿长 LQR 拟合与三工况仿真
├── docs/
│   ├── README.md
│   ├── 01_overall_design_plan.md   # 毕业设计总体技术方案、避坑清单与 SW 指南
│   └── figures/                    # 自动生成的仿真与设计验证高清图表
├── requirements.txt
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

# 阶段 2：MuJoCo 闭环仿真（生成波形图）
.\.venv\Scripts\python.exe sim/run_sim.py --mode headless

# 阶段 2：启动 MuJoCo 3D 交互窗口观看机器人实机级动态仿真
.\.venv\Scripts\python.exe sim/run_sim.py --mode viewer
```

## 研发进度清单

- [x] **阶段 1**：确定总体技术方案、四连杆构型参数（`scale=1.15`, $\theta_1 \in [34^\circ, 61^\circ]$）与 DM4310/M3508 扭矩校核
- [x] **阶段 1**：完成 6 维状态空间建模与变腿长 LQR 3 次多项式增益调度设计（拟合误差 `0.0034%`）
- [x] **阶段 2**：搭建 MuJoCo 四连杆闭环仿真环境，跑通 LQR + VMC 原地平衡、变腿长、抗冲击与单侧过减速带主动悬挂
- [ ] **阶段 3**：完成 SolidWorks 3D 建模（机身 3D 打印 + 连杆 CNC 切割）与质量属性提取
- [ ] **阶段 4**：将 SolidWorks 真实惯量回代仿真并更新控制参数表
- [ ] **阶段 5**：移植 RM 全向轮步兵 FreeRTOS 框架至达妙 STM32H7，完成实机联调
- [ ] **阶段 6**：整理实验对比波形（LQR vs MPC）与毕业论文撰写
