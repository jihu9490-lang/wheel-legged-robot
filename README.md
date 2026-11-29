# 轮腿机器人毕业设计项目 (Wheeled-Legged Robot Thesis Project)

本项目用于轮腿机器人（Wheeled-Legged Robot）毕业设计的代码开发、动力学仿真、控制算法验证以及论文实验记录。

## 目录结构

```text
wheel-legged-robot/
├── control/        # 控制算法（LQR、MPC、VMC、WBC、RL 等）
├── sim/            # 动力学建模与仿真环境（URDF / MJCF、MuJoCo / PyBullet / Isaac 等）
├── firmware/       # 下位机固件与硬件驱动（CAN 通信、IMU 解算、电机控制等）
├── scripts/        # 数据处理、日志分析与实验绘图脚本
├── docs/           # 毕业设计文档（开题报告、文献调研、实验记录、论文草稿）
├── requirements.txt
└── README.md
```

## 快速开始

### 1. 环境准备

建议使用 Python 3.10+ 虚拟环境（`conda` 或 `venv`）：

```bash
python -m venv .venv
# Windows PowerShell
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

### 2. 开发计划（TODO）

- [ ] 确定轮腿机器人构型与动力学参数（轮毂电机、关节电机、连杆尺寸）
- [ ] 建立 URDF / MJCF 模型并在仿真环境中完成物理验证
- [ ] 实现基础平衡与腿长控制（如 LQR + VMC / MPC）
- [ ] 完成仿真实验（抗扰动、越障、跳跃/起立、地形适应）与数据记录
- [ ] （可选）下位机部署与实物联调
- [ ] 整理实验图表与毕业论文撰写
