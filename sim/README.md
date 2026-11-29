# 建模与仿真模块 (sim)

本目录包含基于 **MuJoCo 3.2+** 的双足四连杆轮腿机器人闭环物理仿真环境。

## 文件说明

- [generate_mjcf.py](generate_mjcf.py)：根据 `control/robot_params.py` 与四连杆几何参数自动生成零初始闭环误差的 MJCF 模型（含包覆 DM-J4310 电机本体的机身侧板结构与精确质心配平）。
- `wheel_legged.xml`：由脚本生成的 MuJoCo 仿真模型（含左右四连杆 `<equality><connect>` 闭环约束、M3508 驱动轮、DM-J4310 髋关节及左侧 `3.2 cm` 弧形减速带测试地形）。
- [run_sim.py](run_sim.py)：联合 `control/lqr_vmc_controller.py` 运行 16 秒四阶段综合测试（原地平衡 → 变腿长 → `+12 N` 抗外力冲击 → 巡航过单侧减速带解耦主动悬挂）。

## 运行方式

```powershell
# 1. 无头模式运行 16s 闭环仿真并生成波形图 (docs/figures/04_mujoco_closed_loop_sim.png)
.\.venv\Scripts\python.exe sim/run_sim.py --mode headless

# 2. 启动 MuJoCo 3D 交互渲染窗口实时观看综合运动
.\.venv\Scripts\python.exe sim/run_sim.py --mode viewer

# 3. 运行 MPC vs LQR 与解耦主动悬挂对比实验 (docs/figures/05_mpc_vs_lqr_comparison.png)
.\.venv\Scripts\python.exe scripts/03_mpc_vs_lqr_mujoco.py

# 4. 运行 MuJoCo 原地跳跃越障仿真（支持 --mode viewer 3D 观看）
.\.venv\Scripts\python.exe scripts/04_jump_simulation.py --mode viewer
```
