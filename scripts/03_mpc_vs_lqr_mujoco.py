"""MuJoCo 闭环对比实验脚本：
  实验 A：强力冲击与限幅约束下 线性 MPC vs 增益调度 LQR 抗饱和对比
  实验 B：单侧过 3.2cm 减速带 解耦主动悬挂 vs 独立腿长 VMC 横滚抑制对比
"""

import math
import sys
from pathlib import Path
from typing import Dict

import matplotlib.pyplot as plt
import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.lqr_vmc_controller import ControlCommand, WheelLeggedController
from control.mpc_controller import LinearMPCController
from control.robot_params import DEFAULT_PARAMS, ActuatorLimits, RobotParams
from sim.generate_mjcf import build_mjcf
from sim.run_sim import SimEnvWrapper, setup_matplotlib_cn


def run_kick_comparison(use_mpc: bool, tau_limit: float = 1.5, force_n: float = 20.0) -> Dict[str, np.ndarray]:
    """实验 A：给定轮毂限幅 tau_limit，在 t ∈ [1.0, 1.18] s 施加水平推力冲击。"""
    lim_custom = ActuatorLimits(
        joint_tau_rated=DEFAULT_PARAMS.limits.joint_tau_rated,
        joint_tau_max=DEFAULT_PARAMS.limits.joint_tau_max,
        wheel_tau_rated=tau_limit,
        wheel_tau_max=tau_limit,
    )
    params_custom = RobotParams(limits=lim_custom)
    xml_str = build_mjcf(params_custom)
    model = mujoco.MjModel.from_xml_string(xml_str)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    env = SimEnvWrapper(model)

    if use_mpc:
        ctrl = LinearMPCController(
            params_custom,
            wheel_tau_max=tau_limit,
            q_diag=(40.0, 80.0, 1500.0, 40.0),
            r_weight=1.0,  # 4*1.0*T^2 == 2*2.0*T^2，与 LQR R=(2,2) 严格等价
        )
    else:
        ctrl = WheelLeggedController(
            params_custom,
            Q_diag=(40.0, 80.0, 1500.0, 40.0, 40.0, 5.0),
            R_diag=(2.0, 2.0),
        )

    duration = 4.5
    n_steps = int(round(duration / model.opt.timestep))
    stride = 5
    n_samples = n_steps // stride

    log = {
        "t": np.zeros(n_samples),
        "pitch_deg": np.zeros(n_samples),
        "x": np.zeros(n_samples),
        "tau_w": np.zeros(n_samples),
    }
    cmd = ControlCommand(H_ref=0.20)

    for idx in range(n_steps):
        t = data.time
        state = env.read_state(data)
        if use_mpc:
            twL, twR, thL, thR, _ = ctrl.compute(state, cmd, t_now=t)
        else:
            twL, twR, thL, thR, _ = ctrl.compute(state, cmd)

        data.ctrl[env.act_wL] = twL
        data.ctrl[env.act_wR] = twR
        data.ctrl[env.act_hL] = thL
        data.ctrl[env.act_hR] = thR

        data.xfrc_applied[env.base_id, :] = 0.0
        if 1.0 <= t <= 1.18:
            data.xfrc_applied[env.base_id, 0] = force_n

        if idx % stride == 0 and (idx // stride) < n_samples:
            k = idx // stride
            log["t"][k] = t
            log["pitch_deg"][k] = math.degrees(state.pitch)
            log["x"][k] = state.x
            log["tau_w"][k] = 0.5 * (twL + twR)

        mujoco.mj_step(model, data)

    return log


def run_bump_comparison(decoupled: bool) -> Dict[str, np.ndarray]:
    """实验 B：0.55 m/s 驶过左侧 3.2 cm 减速带，对比独立腿长与解耦悬挂。"""
    xml_str = build_mjcf(DEFAULT_PARAMS)
    model = mujoco.MjModel.from_xml_string(xml_str)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    env = SimEnvWrapper(model)

    if decoupled:
        ctrl = WheelLeggedController(DEFAULT_PARAMS, kp_roll=260.0, kd_roll=24.0, decoupled_suspension=True)
    else:
        ctrl = WheelLeggedController(DEFAULT_PARAMS, kp_roll=180.0, kd_roll=15.0, decoupled_suspension=False)

    duration = 5.5
    n_steps = int(round(duration / model.opt.timestep))
    stride = 5
    n_samples = n_steps // stride

    log = {
        "t": np.zeros(n_samples),
        "x": np.zeros(n_samples),
        "roll_deg": np.zeros(n_samples),
        "H_diff_mm": np.zeros(n_samples),
    }

    for idx in range(n_steps):
        t = data.time
        state = env.read_state(data)
        v_ref = 0.55 if (0.5 <= t <= 4.8) else 0.0
        cmd = ControlCommand(x_ref=0.0, v_ref=v_ref, H_ref=0.20)
        twL, twR, thL, thR, dbg = ctrl.compute(state, cmd)

        data.ctrl[env.act_wL] = twL
        data.ctrl[env.act_wR] = twR
        data.ctrl[env.act_hL] = thL
        data.ctrl[env.act_hR] = thR

        if idx % stride == 0 and (idx // stride) < n_samples:
            k = idx // stride
            log["t"][k] = t
            log["x"][k] = state.x
            log["roll_deg"][k] = math.degrees(state.roll)
            log["H_diff_mm"][k] = (dbg["H_L"] - dbg["H_R"]) * 1000.0

        mujoco.mj_step(model, data)

    return log


def main() -> None:
    setup_matplotlib_cn()
    tau_lim = 0.65
    force_n = 26.0

    print(f"=== 实验 A：强力冲击与力矩受限 (T_max={tau_lim} N·m, +{force_n:.0f}N 冲击) ===")
    log_lqr = run_kick_comparison(use_mpc=False, tau_limit=tau_lim, force_n=force_n)
    log_mpc = run_kick_comparison(use_mpc=True, tau_limit=tau_lim, force_n=force_n)

    for label, log in [("LQR", log_lqr), ("MPC", log_mpc)]:
        max_pitch = float(np.max(np.abs(log["pitch_deg"])))
        max_x = float(np.max(np.abs(log["x"])))
        end_pitch = float(np.max(np.abs(log["pitch_deg"][log["t"] >= 3.5])))
        print(
            f"  {label}: 峰值俯仰角 = {max_pitch:.3f} deg, 最大偏移 = {max_x:.3f} m, "
            f"t>=3.5s 残余倾角 = {end_pitch:.3f} deg"
        )

    print("\n=== 实验 B：单侧过 3.2cm 减速带悬挂策略对比 ===")
    log_indep = run_bump_comparison(decoupled=False)
    log_decoupled = run_bump_comparison(decoupled=True)

    for label, log in [("独立腿长 VMC", log_indep), ("解耦平均腿长 VMC", log_decoupled)]:
        max_roll = float(np.max(np.abs(log["roll_deg"])))
        max_hdiff = float(np.max(np.abs(log["H_diff_mm"])))
        print(f"  {label}: 最大 |Roll| = {max_roll:.3f} deg, 最大左右腿长差 = {max_hdiff:.2f} mm")

    # 绘图保存
    fig, axes = plt.subplots(2, 2, figsize=(13, 9), dpi=150)
    fig.suptitle("MuJoCo 闭环对比实验：MPC vs LQR 抗饱和 & 解耦主动悬挂", fontsize=14, fontweight="bold")

    # a) 俯仰角对比
    ax = axes[0, 0]
    ax.plot(log_lqr["t"], log_lqr["pitch_deg"], "b--", lw=1.6, label="LQR 控制器")
    ax.plot(log_mpc["t"], log_mpc["pitch_deg"], "r-", lw=1.8, label="线性 MPC 控制器")
    ax.axvspan(1.0, 1.18, color="gray", alpha=0.18, label=f"+{force_n:.0f}N 冲击窗口")
    ax.set_title(f"a) +{force_n:.0f}N 冲击俯仰角对比 (限幅 ±{tau_lim} N·m)")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("俯仰角 Pitch (deg)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    # b) 轮毂力矩与位移对比
    ax = axes[0, 1]
    ax.plot(log_lqr["t"], log_lqr["tau_w"], "b--", lw=1.4, label="LQR 单轮力矩")
    ax.plot(log_mpc["t"], log_mpc["tau_w"], "r-", lw=1.6, label="MPC 单轮力矩")
    ax.axhline(tau_lim, color="black", ls=":", lw=1.1, label=f"饱和界 ±{tau_lim} N·m")
    ax.axhline(-tau_lim, color="black", ls=":", lw=1.1)
    ax.set_title("b) 强力干扰下轮毂力矩饱和特性")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("单轮力矩 (N·m)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    # c) 过减速带横滚角对比
    ax = axes[1, 0]
    ax.plot(log_indep["t"], log_indep["roll_deg"], "b--", lw=1.6, label="独立腿长 VMC")
    ax.plot(log_decoupled["t"], log_decoupled["roll_deg"], "g-", lw=1.8, label="解耦主动悬挂 VMC")
    ax.set_title("c) 单侧过 3.2cm 减速带横滚角对比")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("横滚角 Roll (deg)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    # d) 过减速带左右腿长差对比
    ax = axes[1, 1]
    ax.plot(log_indep["t"], log_indep["H_diff_mm"], "b--", lw=1.6, label="独立腿长 VMC")
    ax.plot(log_decoupled["t"], log_decoupled["H_diff_mm"], "g-", lw=1.8, label="解耦主动悬挂 VMC")
    ax.set_title("d) 左右腿自适应伸缩差值 (H_L - H_R)")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("腿长差 (mm)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(fontsize=8)

    plt.tight_layout()
    out_path = PROJECT_ROOT / "docs" / "figures" / "05_mpc_vs_lqr_comparison.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    print(f"\n对比图已保存至: {out_path}")


if __name__ == "__main__":
    main()
