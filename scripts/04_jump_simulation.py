"""MuJoCo 四连杆双足轮腿机器人原地跳跃仿真脚本。

状态机流程（6.0 s）：
  1. STAND  (0.0 ~ 1.2s) : 平稳站立 (H_ref = 0.20 m)
  2. CROUCH (1.2 ~ 2.0s) : 下蹲蓄力 (H_ref -> 0.158 m)
  3. LAUNCH (2.0s 起跳)  : 双髋关节爆发推力，同步快速伸腿至 0.236 m
  4. FLIGHT (腾空收腿)   : 关闭重力前馈与 LQR，空中收腿至 0.168 m 提高越障间隙
  5. LAND   (落地缓冲)   : 触地瞬间锁定落地位置，恢复高阻尼 VMC + LQR 吸收冲击并恢复直立

用法：
  .\.venv\Scripts\python.exe scripts/04_jump_simulation.py --mode headless
  .\.venv\Scripts\python.exe scripts/04_jump_simulation.py --mode viewer
"""

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Dict

import matplotlib.pyplot as plt
import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.kinematics import four_bar_fk, four_bar_jacobian
from control.lqr_vmc_controller import ControlCommand, WheelLeggedController
from control.robot_params import DEFAULT_PARAMS
from sim.generate_mjcf import build_mjcf
from sim.run_sim import SimEnvWrapper, setup_matplotlib_cn


def is_wheel_grounded(model: mujoco.MjModel, data: mujoco.MjData, geom_wL: int, geom_wR: int) -> bool:
    """判断左右驱动轮是否有任一侧正在接触地面。"""
    for i in range(data.ncon):
        c = data.contact[i]
        if c.geom1 in (geom_wL, geom_wR) or c.geom2 in (geom_wL, geom_wR):
            return True
    return False


def plot_jump_results(log: Dict[str, np.ndarray], out_path: Path) -> None:
    """绘制原地跳跃 4 子图验证波形。"""
    setup_matplotlib_cn()
    t = log["t"]
    fig, axes = plt.subplots(2, 2, figsize=(13, 9), dpi=150)
    fig.suptitle("MuJoCo 四连杆双足轮腿机器人原地跳跃闭环仿真", fontsize=14, fontweight="bold")

    # a) 轮底离地高度与机体质心高度
    ax = axes[0, 0]
    ax.plot(t, log["z_wheel_bottom"] * 1000.0, "b-", lw=1.8, label="轮底最低离地高度 (mm)")
    ax.plot(t, log["z_base"] * 1000.0, "g--", lw=1.5, label="髋关节中心高度 (mm)")
    ax.set_title("a) 跳跃高度与腾空离地间隙")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("高度 (mm)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    # b) 俯仰与横滚姿态
    ax = axes[0, 1]
    ax.plot(t, log["pitch_deg"], "r-", lw=1.6, label="俯仰角 Pitch (deg)")
    ax.plot(t, log["roll_deg"], "b-", lw=1.4, label="横滚角 Roll (deg)")
    ax.set_title("b) 起跳与落地缓冲姿态响应")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("角度 (deg)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    # c) 左右腿长变化
    ax = axes[1, 0]
    ax.plot(t, log["H_L"] * 1000.0, "b-", lw=1.6, label="左腿腿长 H_L (mm)")
    ax.plot(t, log["H_R"] * 1000.0, "c--", lw=1.6, label="右腿腿长 H_R (mm)")
    ax.set_title("c) 蓄力下蹲 → 伸腿起跳 → 空中收腿 → 落地缓冲")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("腿长 (mm)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    # d) 电机输出力矩
    ax = axes[1, 1]
    ax.plot(t, log["tau_hL"], "b-", lw=1.5, label="左髋关节力矩 (N·m)")
    ax.plot(t, log["tau_wL"], "r--", lw=1.4, label="左轮毂力矩 (N·m)")
    ax.axhline(DEFAULT_PARAMS.limits.joint_tau_max, color="orange", ls=":", lw=1.1, label="DM4310 软件限幅 10.0 N·m")
    ax.set_title("d) 跳跃全过程执行器输出力矩")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("力矩 (N·m)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def run_jump(mode: str = "headless", duration: float = 6.0) -> None:
    xml_str = build_mjcf(DEFAULT_PARAMS)
    model = mujoco.MjModel.from_xml_string(xml_str)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    env = SimEnvWrapper(model)
    ctrl = WheelLeggedController(DEFAULT_PARAMS)
    ctrl_land = WheelLeggedController(
        DEFAULT_PARAMS, kp_leg=650.0, kd_leg=68.0, kp_roll=260.0, kd_roll=24.0
    )
    fb = DEFAULT_PARAMS.four_bar
    lim = DEFAULT_PARAMS.limits

    geom_wL = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom_L")
    geom_wR = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom_R")
    body_wL = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "wheel_L")
    body_wR = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "wheel_R")
    v_wL = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "wheel_L")]
    v_wR = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "wheel_R")]

    n_steps = int(round(duration / model.opt.timestep))
    stride = 4
    n_samples = n_steps // stride

    log = {
        "t": np.zeros(n_samples),
        "z_wheel_bottom": np.zeros(n_samples),
        "z_base": np.zeros(n_samples),
        "pitch_deg": np.zeros(n_samples),
        "roll_deg": np.zeros(n_samples),
        "H_L": np.zeros(n_samples),
        "H_R": np.zeros(n_samples),
        "tau_hL": np.zeros(n_samples),
        "tau_wL": np.zeros(n_samples),
    }

    phase = "STAND"
    launch_start_t = 0.0
    flight_start_t = 0.0
    land_start_t = 0.0
    x_land_lock = 0.0
    H_land_start = 0.20

    def step_once(idx: int) -> None:
        nonlocal phase, launch_start_t, flight_start_t, land_start_t, x_land_lock, H_land_start
        t = data.time
        state = env.read_state(data)
        grounded = is_wheel_grounded(model, data, geom_wL, geom_wR)

        th_min = np.radians(fb.theta1_min_deg - 15.0)
        th_max = np.radians(fb.theta1_max_deg + 5.0)
        th_L = float(np.clip(state.theta1_L, th_min, th_max))
        th_R = float(np.clip(state.theta1_R, th_min, th_max))
        H_L = four_bar_fk(th_L, fb)["H"]
        H_R = four_bar_fk(th_R, fb)["H"]
        H_avg = 0.5 * (H_L + H_R)
        J_L = four_bar_jacobian(th_L, fb)
        J_R = four_bar_jacobian(th_R, fb)

        # 状态机切换
        if phase == "STAND" and t >= 1.2:
            phase = "CROUCH"
        elif phase == "CROUCH" and t >= 2.0:
            phase = "LAUNCH"
            launch_start_t = t
        elif phase == "LAUNCH" and (H_avg >= 0.236 or (t - launch_start_t) >= 0.16):
            phase = "FLIGHT"
            flight_start_t = t
        elif phase == "FLIGHT" and (t - flight_start_t) >= 0.10 and grounded:
            phase = "LAND"
            land_start_t = t
            x_land_lock = state.x
            H_land_start = H_avg

        # 按阶段计算控制输出
        if phase == "STAND":
            cmd = ControlCommand(x_ref=0.0, H_ref=0.20)
            twL, twR, thL, thR, _ = ctrl.compute(state, cmd)
        elif phase == "CROUCH":
            alpha = min(1.0, (t - 1.2) / 0.65)
            H_target = 0.20 - 0.042 * alpha
            cmd = ControlCommand(x_ref=0.0, H_ref=H_target)
            twL, twR, thL, thR, _ = ctrl.compute(state, cmd)
        elif phase == "LAUNCH":
            # 爆发蹬地起跳，保持轮毂 LQR 平衡抑制俯仰偏移
            cmd = ControlCommand(x_ref=0.0, H_ref=0.24)
            twL, twR, _, _, _ = ctrl.compute(state, cmd)
            tau_sync = 15.0 * (th_R - th_L)
            tau_roll = -30.0 * state.roll - 3.0 * state.droll
            thL = float(np.clip(8.2 + tau_sync + tau_roll, -lim.joint_tau_max, lim.joint_tau_max))
            thR = float(np.clip(8.2 - tau_sync - tau_roll, -lim.joint_tau_max, lim.joint_tau_max))
        elif phase == "FLIGHT":
            # 空中失重阶段：关闭重力前馈与 LQR，仅收腿与双腿同步
            dH_L = J_L * state.dtheta1_L
            dH_R = J_R * state.dtheta1_R
            H_tuck = 0.168
            F_L = 450.0 * (H_tuck - H_L) - 25.0 * dH_L
            F_R = 450.0 * (H_tuck - H_R) - 25.0 * dH_R
            tau_sync = 12.0 * (th_R - th_L)
            thL = float(np.clip(J_L * F_L + tau_sync, -lim.joint_tau_max, lim.joint_tau_max))
            thR = float(np.clip(J_R * F_R - tau_sync, -lim.joint_tau_max, lim.joint_tau_max))
            twL = float(np.clip(-0.08 * data.qvel[v_wL], -0.5, 0.5))
            twR = float(np.clip(-0.08 * data.qvel[v_wR], -0.5, 0.5))
        else:  # LAND
            alpha = min(1.0, (t - land_start_t) / 0.5)
            H_target = H_land_start + (0.20 - H_land_start) * alpha
            cmd = ControlCommand(x_ref=x_land_lock, H_ref=H_target)
            twL, twR, thL, thR, _ = ctrl_land.compute(state, cmd)

        data.ctrl[env.act_wL] = twL
        data.ctrl[env.act_wR] = twR
        data.ctrl[env.act_hL] = thL
        data.ctrl[env.act_hR] = thR

        if idx % stride == 0 and (idx // stride) < n_samples:
            k = idx // stride
            z_wb = min(float(data.xpos[body_wL, 2]), float(data.xpos[body_wR, 2])) - DEFAULT_PARAMS.r_wheel
            log["t"][k] = t
            log["z_wheel_bottom"][k] = max(0.0, z_wb)
            log["z_base"][k] = float(data.qpos[2])
            log["pitch_deg"][k] = math.degrees(state.pitch)
            log["roll_deg"][k] = math.degrees(state.roll)
            log["H_L"][k] = H_L
            log["H_R"][k] = H_R
            log["tau_hL"][k] = thL
            log["tau_wL"][k] = twL

        mujoco.mj_step(model, data)

    if mode == "viewer":
        from mujoco import viewer as mj_viewer

        with mj_viewer.launch_passive(model, data) as viewer:
            for idx in range(n_steps):
                if not viewer.is_running():
                    break
                t0 = time.perf_counter()
                step_once(idx)
                if idx % 16 == 0:
                    viewer.sync()
                elapsed = time.perf_counter() - t0
                if elapsed < model.opt.timestep:
                    time.sleep(model.opt.timestep - elapsed)
    else:
        for idx in range(n_steps):
            step_once(idx)

    max_clearance_mm = float(np.max(log["z_wheel_bottom"]) * 1000.0)
    max_pitch = float(np.max(np.abs(log["pitch_deg"])))
    end_pitch = float(np.max(np.abs(log["pitch_deg"][log["t"] >= 5.0])))
    print("\n=== MuJoCo 原地跳跃仿真指标 ===")
    print(f"  轮底最大离地净高度 : {max_clearance_mm:.2f} mm")
    print(f"  全程最大 |Pitch|   : {max_pitch:.3f} deg")
    print(f"  落地后稳态 |Pitch| : {end_pitch:.3f} deg (t >= 5.0s)")

    if mode == "headless":
        fig_path = PROJECT_ROOT / "docs" / "figures" / "06_mujoco_jump_sim.png"
        plot_jump_results(log, fig_path)
        print(f"跳跃波形图已保存至: {fig_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo 原地跳跃仿真")
    parser.add_argument("--mode", choices=["headless", "viewer"], default="headless")
    args = parser.parse_args()
    run_jump(mode=args.mode)


if __name__ == "__main__":
    main()
