"""MuJoCo 四连杆双足轮腿机器人闭环仿真与自动化验证脚本。

支持两种运行模式：
  - headless：快速无头仿真 16 秒四阶段综合工况，输出统计指标并保存实验波形图。
  - viewer：启动 MuJoCo 3D 交互渲染窗口，实时观看机器人动态平衡、变腿长、抗踢击与单侧过减速带。

用法：
  .\.venv\Scripts\python.exe sim/run_sim.py --mode headless
  .\.venv\Scripts\python.exe sim/run_sim.py --mode viewer
"""

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Dict, Tuple

import matplotlib.pyplot as plt
import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.lqr_vmc_controller import ControlCommand, RobotState, WheelLeggedController
from control.robot_params import DEFAULT_PARAMS
from sim.generate_mjcf import THETA1_INIT_DEG, build_mjcf


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def quat_to_euler_zyx(quat: np.ndarray) -> Tuple[float, float, float]:
    """将 MuJoCo 四元数 [w, x, y, z] 转换为 ZYX 内旋欧拉角 (roll, pitch, yaw)。"""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class SimEnvWrapper:
    """封装 MuJoCo 模型索引查找与状态读取。"""

    def __init__(self, model: mujoco.MjModel) -> None:
        self.model = model
        self.theta1_0 = math.radians(THETA1_INIT_DEG)

        self.base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.q_hip_L = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "hip_L")]
        self.q_hip_R = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "hip_R")]
        self.v_hip_L = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "hip_L")]
        self.v_hip_R = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "hip_R")]

        self.s_shank_L = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "e_shank_L")
        self.s_aux_L = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "e_aux_L")
        self.s_shank_R = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "e_shank_R")
        self.s_aux_R = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "e_aux_R")

        self.act_wL = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "wheel_L_motor")
        self.act_wR = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "wheel_R_motor")
        self.act_hL = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "hip_L_motor")
        self.act_hR = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "hip_R_motor")

    def read_state(self, data: mujoco.MjData) -> RobotState:
        """从 MuJoCo data 提取控制所需的实时状态。"""
        roll, pitch, yaw = quat_to_euler_zyx(data.qpos[3:7])

        # 世界系位置与线速度投影到当前航向方向
        x_w, y_w = float(data.qpos[0]), float(data.qpos[1])
        vx_w, vy_w = float(data.qvel[0]), float(data.qvel[1])
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        x_proj = x_w * cos_y + y_w * sin_y
        dx_proj = vx_w * cos_y + vy_w * sin_y

        # freejoint qvel[3:6] 为机身局部坐标系角速度
        droll = float(data.qvel[3])
        dpitch = float(data.qvel[4])
        dyaw = float(data.qvel[5])

        theta1_L = self.theta1_0 + float(data.qpos[self.q_hip_L])
        theta1_R = self.theta1_0 + float(data.qpos[self.q_hip_R])
        dtheta1_L = float(data.qvel[self.v_hip_L])
        dtheta1_R = float(data.qvel[self.v_hip_R])

        return RobotState(
            x=x_proj,
            dx=dx_proj,
            pitch=pitch,
            dpitch=dpitch,
            yaw=yaw,
            dyaw=dyaw,
            roll=roll,
            droll=droll,
            theta1_L=theta1_L,
            dtheta1_L=dtheta1_L,
            theta1_R=theta1_R,
            dtheta1_R=dtheta1_R,
        )

    def get_loop_error(self, data: mujoco.MjData) -> float:
        """返回左右腿闭环约束点最大欧氏分离误差 (m)。"""
        err_l = float(np.linalg.norm(data.site_xpos[self.s_shank_L] - data.site_xpos[self.s_aux_L]))
        err_r = float(np.linalg.norm(data.site_xpos[self.s_shank_R] - data.site_xpos[self.s_aux_R]))
        return max(err_l, err_r)


def build_command(t: float, state: RobotState, stop_state: Dict[str, float]) -> Tuple[ControlCommand, float]:
    """生成 16 秒四阶段综合测试指令与外力脉冲。

    阶段安排：
      0.0 ~ 3.0s  : 原地平衡站立 (H_ref = 0.20 m)
      3.0 ~ 7.0s  : 变腿长斜坡测试 (0.20 -> 0.165 -> 0.235 -> 0.20 m)
      7.0 ~ 10.0s : 抗外力冲击测试 (7.50~7.65s 施加 +12 N 前向冲击)
      10.0 ~ 14.5s: 0.55 m/s 巡航驶过左侧 x=1.6m 减速带（主动悬挂测试）
      14.5 ~ 16.0s: 平稳刹停并保持平衡
    """
    # 腿长参考轨迹
    if t < 3.0:
        H_ref = 0.20
    elif t < 4.0:
        H_ref = 0.20 - 0.035 * (t - 3.0)
    elif t < 5.5:
        H_ref = 0.165 + 0.070 * (t - 4.0) / 1.5
    elif t < 7.0:
        H_ref = 0.235 - 0.035 * (t - 5.5) / 1.5
    else:
        H_ref = 0.20

    # 外力扰动脉冲
    f_ext_x = 12.0 if (7.50 <= t <= 7.65) else 0.0

    # 前进速度与停稳位置指令
    if t < 10.0:
        x_ref, v_ref = 0.0, 0.0
    elif t < 14.5:
        x_ref, v_ref = 0.0, 0.55
    else:
        if stop_state["x_lock"] is None:
            stop_state["x_lock"] = state.x
        x_ref, v_ref = stop_state["x_lock"], 0.0

    cmd = ControlCommand(x_ref=x_ref, v_ref=v_ref, yaw_ref=0.0, dyaw_ref=0.0, H_ref=H_ref, roll_ref=0.0)
    return cmd, f_ext_x


def plot_sim_results(log: Dict[str, np.ndarray], out_path: Path) -> None:
    """绘制 6 子图 MuJoCo 闭环仿真综合验证波形。"""
    setup_matplotlib_cn()
    t = log["t"]
    fig, axes = plt.subplots(3, 2, figsize=(14, 11), dpi=150)
    fig.suptitle("MuJoCo 四连杆双足轮腿机器人闭环仿真验证（16s 四阶段综合测试）", fontsize=14, fontweight="bold")

    # 阶段背景标注辅助函数
    def mark_phases(ax):
        ax.axvline(3.0, color="gray", ls="--", lw=0.8, alpha=0.6)
        ax.axvline(7.0, color="gray", ls="--", lw=0.8, alpha=0.6)
        ax.axvline(10.0, color="gray", ls="--", lw=0.8, alpha=0.6)
        ax.axvspan(7.50, 7.65, color="red", alpha=0.12)
        ax.grid(True, linestyle=":", alpha=0.6)

    # a) 机体姿态角
    ax = axes[0, 0]
    ax.plot(t, log["pitch_deg"], "r-", lw=1.6, label="俯仰角 Pitch (deg)")
    ax.plot(t, log["roll_deg"], "b-", lw=1.4, label="横滚角 Roll (deg)")
    mark_phases(ax)
    ax.set_title("a) 机体姿态响应（红色阴影为 +12N 冲击）")
    ax.set_ylabel("角度 (deg)")
    ax.legend(fontsize=8, loc="upper right")

    # b) 前进位移与速度
    ax = axes[0, 1]
    ax.plot(t, log["x"], "g-", lw=1.6, label="前向位移 x (m)")
    ax.plot(t, log["dx"], "m--", lw=1.5, label="前向速度 dx (m/s)")
    mark_phases(ax)
    ax.set_title("b) 前进位移与速度跟踪")
    ax.set_ylabel("位移 (m) / 速度 (m/s)")
    ax.legend(fontsize=8, loc="upper left")

    # c) 左右腿长与目标腿长
    ax = axes[1, 0]
    ax.plot(t, log["H_ref"] * 1000.0, "k--", lw=1.3, label="期望腿长 H_ref")
    ax.plot(t, log["H_L"] * 1000.0, "b-", lw=1.5, label="左腿腿长 H_L")
    ax.plot(t, log["H_R"] * 1000.0, "c-.", lw=1.5, label="右腿腿长 H_R")
    mark_phases(ax)
    ax.set_title("c) 变腿长跟踪与单侧过减速带主动悬挂")
    ax.set_ylabel("腿长 (mm)")
    ax.legend(fontsize=8, loc="upper right")

    # d) 轮毂电机输出力矩
    ax = axes[1, 1]
    ax.plot(t, log["tau_wL"], "b-", lw=1.3, label="左轮力矩 T_L")
    ax.plot(t, log["tau_wR"], "r--", lw=1.3, label="右轮力矩 T_R")
    ax.axhline(DEFAULT_PARAMS.limits.wheel_tau_max, color="red", ls=":", lw=1.0)
    ax.axhline(-DEFAULT_PARAMS.limits.wheel_tau_max, color="red", ls=":", lw=1.0)
    mark_phases(ax)
    ax.set_title("d) M3508 轮毂电机输出力矩")
    ax.set_ylabel("力矩 (N·m)")
    ax.legend(fontsize=8, loc="upper right")

    # e) 髋关节电机输出力矩
    ax = axes[2, 0]
    ax.plot(t, log["tau_hL"], "b-", lw=1.3, label="左髋关节力矩")
    ax.plot(t, log["tau_hR"], "g--", lw=1.3, label="右髋关节力矩")
    ax.axhline(DEFAULT_PARAMS.limits.joint_tau_rated, color="orange", ls=":", lw=1.2, label="DM4310 额定 3.5 N·m")
    mark_phases(ax)
    ax.set_title("e) DM-J4310 髋关节输出力矩")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("力矩 (N·m)")
    ax.legend(fontsize=8, loc="upper right")

    # f) 四连杆闭环约束误差
    ax = axes[2, 1]
    ax.plot(t, log["loop_err"] * 1000.0, color="#6a3d9a", lw=1.4, label="最大闭环分离误差")
    mark_phases(ax)
    ax.set_title("f) MuJoCo 四连杆闭环约束精度")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("误差 (mm)")
    ax.legend(fontsize=8, loc="upper right")

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def run_simulation(mode: str = "headless", duration: float = 16.0) -> None:
    xml_path = PROJECT_ROOT / "sim" / "wheel_legged.xml"
    xml_path.write_text(build_mjcf(), encoding="utf-8")

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    env = SimEnvWrapper(model)
    ctrl = WheelLeggedController(DEFAULT_PARAMS)
    stop_state: Dict[str, float] = {"x_lock": None}

    init_err = env.get_loop_error(data)
    print(f"MuJoCo 模型加载成功，初始四连杆闭环误差 = {init_err:.3e} m")

    n_steps = int(round(duration / model.opt.timestep))
    sample_stride = 5  # 每 5ms 记录一次波形
    n_samples = n_steps // sample_stride

    log = {
        "t": np.zeros(n_samples),
        "pitch_deg": np.zeros(n_samples),
        "roll_deg": np.zeros(n_samples),
        "x": np.zeros(n_samples),
        "dx": np.zeros(n_samples),
        "H_ref": np.zeros(n_samples),
        "H_L": np.zeros(n_samples),
        "H_R": np.zeros(n_samples),
        "tau_wL": np.zeros(n_samples),
        "tau_wR": np.zeros(n_samples),
        "tau_hL": np.zeros(n_samples),
        "tau_hR": np.zeros(n_samples),
        "loop_err": np.zeros(n_samples),
    }

    def step_once(step_idx: int) -> None:
        t = data.time
        state = env.read_state(data)
        cmd, f_ext_x = build_command(t, state, stop_state)
        tau_wL, tau_wR, tau_hL, tau_hR, dbg = ctrl.compute(state, cmd)

        data.ctrl[env.act_wL] = tau_wL
        data.ctrl[env.act_wR] = tau_wR
        data.ctrl[env.act_hL] = tau_hL
        data.ctrl[env.act_hR] = tau_hR

        # 施加水平抗干扰推力测试脉冲
        data.xfrc_applied[env.base_id, :] = 0.0
        if abs(f_ext_x) > 0.0:
            data.xfrc_applied[env.base_id, 0] = f_ext_x

        if step_idx % sample_stride == 0 and (step_idx // sample_stride) < n_samples:
            k = step_idx // sample_stride
            log["t"][k] = t
            log["pitch_deg"][k] = math.degrees(state.pitch)
            log["roll_deg"][k] = math.degrees(state.roll)
            log["x"][k] = state.x
            log["dx"][k] = state.dx
            log["H_ref"][k] = cmd.H_ref
            log["H_L"][k] = dbg["H_L"]
            log["H_R"][k] = dbg["H_R"]
            log["tau_wL"][k] = tau_wL
            log["tau_wR"][k] = tau_wR
            log["tau_hL"][k] = tau_hL
            log["tau_hR"][k] = tau_hR
            log["loop_err"][k] = env.get_loop_error(data)

        mujoco.mj_step(model, data)

    if mode == "viewer":
        from mujoco import viewer as mj_viewer

        with mj_viewer.launch_passive(model, data) as viewer:
            for step_idx in range(n_steps):
                if not viewer.is_running():
                    break
                t0 = time.perf_counter()
                step_once(step_idx)
                if step_idx % 16 == 0:
                    viewer.sync()
                elapsed = time.perf_counter() - t0
                if elapsed < model.opt.timestep:
                    time.sleep(model.opt.timestep - elapsed)
    else:
        for step_idx in range(n_steps):
            step_once(step_idx)

    # 输出各阶段关键性能指标
    t_arr = log["t"]
    mask_steady = (t_arr >= 1.5) & (t_arr < 3.0)
    mask_kick = (t_arr >= 7.5) & (t_arr < 10.0)
    mask_bump = (t_arr >= 11.5) & (t_arr < 14.5)

    print("\n=== 16s 四阶段闭环仿真统计指标 ===")
    print(f"  全程最大闭环约束误差  : {np.max(log['loop_err']) * 1000:.4f} mm")
    print(f"  0~3s 稳态俯仰角峰值     : {np.max(np.abs(log['pitch_deg'][mask_steady])):.3f} deg")
    print(f"  7.5s +12N冲击最大倾角   : {np.max(np.abs(log['pitch_deg'][mask_kick])):.3f} deg")
    print(f"  9.5~10s 冲击后残余倾角  : {np.max(np.abs(log['pitch_deg'][(t_arr >= 9.5) & (t_arr < 10.0)])):.3f} deg")
    print(f"  过减速带最大 |Roll|     : {np.max(np.abs(log['roll_deg'][mask_bump])):.3f} deg")
    print(f"  过减速带最大左右腿长差  : {np.max(np.abs(log['H_L'][mask_bump] - log['H_R'][mask_bump])) * 1000:.2f} mm")
    print(f"  全程轮毂电机峰值力矩    : {max(np.max(np.abs(log['tau_wL'])), np.max(np.abs(log['tau_wR']))):.3f} N·m")
    print(f"  全程髋关节电机峰值力矩  : {max(np.max(np.abs(log['tau_hL'])), np.max(np.abs(log['tau_hR']))):.3f} N·m")
    print(f"  仿真末态 (x, dx, pitch) : ({log['x'][-1]:.3f} m, {log['dx'][-1]:.3f} m/s, {log['pitch_deg'][-1]:.3f} deg)")

    if mode == "headless":
        fig_path = PROJECT_ROOT / "docs" / "figures" / "04_mujoco_closed_loop_sim.png"
        plot_sim_results(log, fig_path)
        print(f"仿真波形图已保存至: {fig_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo 四连杆双足轮腿机器人闭环仿真")
    parser.add_argument("--mode", choices=["headless", "viewer"], default="headless", help="运行模式")
    args = parser.parse_args()
    run_simulation(mode=args.mode)


if __name__ == "__main__":
    main()
