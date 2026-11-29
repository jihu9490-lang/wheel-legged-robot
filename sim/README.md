# 建模与仿真模块 (sim)

本目录包含基于 **MuJoCo 3.2+** 的双足四连杆轮腿机器人闭环物理仿真环境。

## 文件说明

- [generate_mjcf.py](generate_mjcf.py)：根据 `control/robot_params.py` 与四连杆几何参数自动生成零初始闭环误差的 MJCF 模型，并自动配平机身组合质心。
- `wheel_legged.xml`：由脚本生成的 MuJoCo 仿真模型（含左右四连杆 `<equality><connect>` 闭环约束、M3508 驱动轮、DM-J4310 髋关节及左侧 `3.2 cm` 弧形减速带测试地形）。
- [run_sim.py](run_sim.py)：联合 `control/lqr_vmc_controller.py` 运行 16 秒四阶段综合测试（原地平衡 → 变腿长 → `+12 N` 抗外力冲击 → 巡航过单侧减速带主动悬挂）。

## 运行方式

```powershell
# 1. 在无头模式下运行 16s 闭环仿真并生成高清波形图 (docs/figures/04_mujoco_closed_loop_sim.png)
.\.venv\Scripts\python.exe sim/run_sim.py --mode headless

# 2. 启动 MuJoCo 3D 交互渲染窗口实时观看机器人运动
.\.venv\Scripts\python.exe sim/run_sim.py --mode viewer
```
