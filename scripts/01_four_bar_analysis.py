"""四连杆腿部机构运动学、雅可比与 DM-J4310 扭矩校核脚本。

功能：
1. 实现四连杆精确正向运动学 (FK)，验证闭环几何残差 |E - B| - L3 < 1e-9 m。
2. 计算工作空间极限角、数值雅可比 J(theta1) = dH/dtheta1、水平偏移 delta_x_C。
3. 基于虚功原理评估 DM-J4310 单侧静态支撑扭矩与 2.5g 爆发跳跃峰值扭矩。
4. 对比不同缩放系数 (1.15, 1.25, 1.35)，输出 SolidWorks 建模圆整尺寸表与验证曲线。
"""

import math
import os
import sys
from pathlib import Path
from typing import Dict, Tuple

import matplotlib.pyplot as plt
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.robot_params import DEFAULT_PARAMS, FourBarParams, RobotParams


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def compute_angle_limits(fb: FourBarParams) -> Tuple[float, float]:
    """根据三角形 BDE 存在条件计算四连杆的理论几何极限角 (deg)。"""
    # L_BD 必须满足 |L3 - L23| < L_BD < L3 + L23
    l_bd_min = abs(fb.L3 - fb.L23)
    l_bd_max = fb.L3 + fb.L23

    def bd_to_theta1_deg(l_bd: float) -> float:
        cos_bad = (fb.L2 ** 2 + fb.L4 ** 2 - l_bd ** 2) / (2.0 * fb.L2 * fb.L4)
        cos_bad = np.clip(cos_bad, -1.0, 1.0)
        bad_rad = math.acos(cos_bad)
        return math.degrees(bad_rad - fb.theta2_rad)

    return bd_to_theta1_deg(l_bd_min), bd_to_theta1_deg(l_bd_max)


def four_bar_fk(theta1_rad: float, fb: FourBarParams) -> Dict[str, np.ndarray]:
    """计算四连杆机构在给定主动臂转角 theta1 (rad) 下的各点坐标与腿长。

    Returns:
        包含 A, B, D, E, C 坐标、腿长 H=-y_C、水平偏移 x_C 与闭环残差 closure_err 的字典。
    """
    ax, ay = 0.0, 0.0
    bx = fb.L4 * math.cos(fb.theta2_rad)
    by = fb.L4 * math.sin(fb.theta2_rad)

    dx = fb.L2 * math.cos(theta1_rad)
    dy = -fb.L2 * math.sin(theta1_rad)

    l_bd = math.hypot(bx - dx, by - dy)
    if l_bd <= abs(fb.L3 - fb.L23) + 1e-9 or l_bd >= fb.L3 + fb.L23 - 1e-9:
        raise ValueError(
            f"theta1={math.degrees(theta1_rad):.2f} deg 超出四连杆有效行程 "
            f"(L_BD={l_bd*1000:.2f} mm)。"
        )

    cos_bde = np.clip(
        (l_bd ** 2 + fb.L23 ** 2 - fb.L3 ** 2) / (2.0 * l_bd * fb.L23), -1.0, 1.0
    )
    cos_adb = np.clip(
        (l_bd ** 2 + fb.L2 ** 2 - fb.L4 ** 2) / (2.0 * l_bd * fb.L2), -1.0, 1.0
    )
    angle_bde = math.acos(cos_bde)
    angle_adb = math.acos(cos_adb)

    # 向量 D->E 方向角（由 D->A 角度 pi - theta1 顺时针旋转 angle_adb + angle_bde）
    phi_de = (math.pi - theta1_rad) - angle_adb - angle_bde

    ex = dx + fb.L23 * math.cos(phi_de)
    ey = dy + fb.L23 * math.sin(phi_de)
    cx = dx - fb.L1 * math.cos(phi_de)
    cy = dy - fb.L1 * math.sin(phi_de)

    # 闭环几何校验：|E - B| 应严格等于 L3
    closure_err = abs(math.hypot(ex - bx, ey - by) - fb.L3)

    return {
        "A": np.array([ax, ay]),
        "B": np.array([bx, by]),
        "D": np.array([dx, dy]),
        "E": np.array([ex, ey]),
        "C": np.array([cx, cy]),
        "H": -cy,
        "x_C": cx,
        "phi_de": phi_de,
        "closure_err": closure_err,
    }


def compute_jacobian_and_torque(
    theta1_rad: float, params: RobotParams, eps: float = 1e-5
) -> Tuple[float, float, float]:
    """利用中心差分计算垂向腿长雅可比 J = dH/dtheta1 及单腿所需关节力矩。"""
    fk_plus = four_bar_fk(theta1_rad + eps, params.four_bar)
    fk_minus = four_bar_fk(theta1_rad - eps, params.four_bar)
    jac = (fk_plus["H"] - fk_minus["H"]) / (2.0 * eps)

    # 静态支撑单腿受力 F_leg = M_body * g / 2；起跳爆发按 2.5g 冲击估算
    f_static = 0.5 * params.M_body * params.g
    f_jump = 2.5 * f_static
    tau_static = abs(jac) * f_static
    tau_jump = abs(jac) * f_jump
    return jac, tau_static, tau_jump


def sweep_scale(scale: float, base_params: RobotParams) -> Dict[str, float]:
    """评估指定缩放系数下的工作行程、水平直线度及力矩需求。"""
    fb = FourBarParams(
        scale=scale,
        theta1_min_deg=base_params.four_bar.theta1_min_deg,
        theta1_max_deg=base_params.four_bar.theta1_max_deg,
    )
    sub_params = RobotParams(
        M_body=base_params.M_body,
        m_wheel_motor=base_params.m_wheel_motor,
        m_wheel_tire=base_params.m_wheel_tire,
        m_wheel_rotor_reflected_I=base_params.m_wheel_rotor_reflected_I,
        r_wheel=base_params.r_wheel,
        D_track=base_params.D_track,
        z_com_offset=base_params.z_com_offset,
        Jp=base_params.Jp,
        Jy=base_params.Jy,
        Jx=base_params.Jx,
        g=base_params.g,
        four_bar=fb,
        limits=base_params.limits,
    )
    angles_deg = np.linspace(fb.theta1_min_deg, fb.theta1_max_deg, 120)
    hs, xcs, taus_st, taus_jp, errs = [], [], [], [], []
    for deg in angles_deg:
        rad = math.radians(deg)
        res = four_bar_fk(rad, fb)
        _, t_st, t_jp = compute_jacobian_and_torque(rad, sub_params)
        hs.append(res["H"])
        xcs.append(res["x_C"])
        taus_st.append(t_st)
        taus_jp.append(t_jp)
        errs.append(res["closure_err"])

    hs = np.array(hs)
    xcs = np.array(xcs)
    return {
        "scale": scale,
        "L4_mm": fb.L4 * 1000.0,
        "H_min_mm": float(hs.min() * 1000.0),
        "H_max_mm": float(hs.max() * 1000.0),
        "stroke_mm": float((hs.max() - hs.min()) * 1000.0),
        "dx_max_mm": float((xcs.max() - xcs.min()) * 1000.0),
        "tau_static_max": float(max(taus_st)),
        "tau_jump_max": float(max(taus_jp)),
        "max_closure_err": float(max(errs)),
    }


def plot_analysis(params: RobotParams, out_path: Path) -> None:
    """绘制四连杆机构简图、腿长曲线、雅可比曲线与扭矩校核四联图。"""
    setup_matplotlib_cn()
    fb = params.four_bar
    angles_deg = np.linspace(fb.theta1_min_deg, fb.theta1_max_deg, 200)
    hs, xcs, jacs, tau_st, tau_jp = [], [], [], [], []

    for deg in angles_deg:
        rad = math.radians(deg)
        fk = four_bar_fk(rad, fb)
        j, t_s, t_j = compute_jacobian_and_torque(rad, params)
        hs.append(fk["H"] * 1000.0)
        xcs.append(fk["x_C"] * 1000.0)
        jacs.append(j)
        tau_st.append(t_s)
        tau_jp.append(t_j)

    fig, axes = plt.subplots(2, 2, figsize=(13, 10), dpi=150)
    fig.suptitle(
        f"四连杆腿部机构运动学与 DM-J4310 扭矩校核 (scale={fb.scale})",
        fontsize=14,
        fontweight="bold",
    )

    # 子图 1：低 / 中 / 高三种姿态简图与 C 点轨迹
    ax1 = axes[0, 0]
    pose_degs = [fb.theta1_min_deg, 0.5 * (fb.theta1_min_deg + fb.theta1_max_deg), fb.theta1_max_deg]
    colors = ["#2b8cbe", "#2ca25f", "#d95f0e"]
    labels = ["低姿态", "中姿态", "高姿态"]
    for deg, color, label in zip(pose_degs, colors, labels):
        fk = four_bar_fk(math.radians(deg), fb)
        A, B, D, E, C = fk["A"] * 1000, fk["B"] * 1000, fk["D"] * 1000, fk["E"] * 1000, fk["C"] * 1000
        ax1.plot([A[0], B[0]], [A[1], B[1]], color="black", lw=2.5)
        ax1.plot([A[0], D[0]], [A[1], D[1]], color=color, lw=2.2, label=f"{label} ({deg:.0f}°)")
        ax1.plot([B[0], E[0]], [B[1], E[1]], color=color, lw=1.8, ls="--")
        ax1.plot([C[0], E[0]], [C[1], E[1]], color=color, lw=2.2)
        ax1.scatter([A[0], B[0], D[0], E[0], C[0]], [A[1], B[1], D[1], E[1], C[1]], color=color, s=25)
    ax1.plot(xcs, -np.array(hs), "r-", lw=1.5, alpha=0.8, label="轮心 C 轨迹")
    ax1.set_title("a) 三种典型姿态与轮心 C 运动轨迹")
    ax1.set_xlabel("x (mm)")
    ax1.set_ylabel("y (mm)")
    ax1.axis("equal")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper right", fontsize=8)

    # 子图 2：腿长 H 与水平偏移 x_C
    ax2 = axes[0, 1]
    l1 = ax2.plot(angles_deg, hs, "b-", lw=2, label="垂直腿长 H (mm)")
    ax2.set_title("b) 关节转角 — 腿长与水平偏移特性")
    ax2.set_xlabel("主动臂关节角 theta1 (deg)")
    ax2.set_ylabel("垂直腿长 H (mm)", color="b")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2_r = ax2.twinx()
    l2 = ax2_r.plot(angles_deg, xcs, "m--", lw=2, label="轮心水平偏移 x_C (mm)")
    ax2_r.set_ylabel("轮心水平偏移 x_C (mm)", color="m")
    lines = l1 + l2
    ax2.legend(lines, [ln.get_label() for ln in lines], loc="upper left", fontsize=8)

    # 子图 3：垂向雅可比 J(theta1)
    ax3 = axes[1, 0]
    ax3.plot(angles_deg, jacs, color="#1b9e77", lw=2)
    ax3.set_title("c) 垂向运动学雅可比 J = dH / dtheta1")
    ax3.set_xlabel("主动臂关节角 theta1 (deg)")
    ax3.set_ylabel("雅可比 J (m/rad)")
    ax3.grid(True, linestyle=":", alpha=0.6)

    # 子图 4：关节电机扭矩校核
    ax4 = axes[1, 1]
    ax4.plot(angles_deg, tau_st, "b-", lw=2, label="单腿静态支撑扭矩 (1.0g)")
    ax4.plot(angles_deg, tau_jp, "g-", lw=2, label="起跳爆发需求扭矩 (2.5g)")
    ax4.axhline(params.limits.joint_tau_rated, color="orange", ls="--", lw=1.8, label="DM4310 额定扭矩 (3.0 N·m)")
    ax4.axhline(params.limits.joint_tau_max, color="red", ls="-.", lw=1.8, label="DM4310 峰值扭矩 (9.0 N·m)")
    ax4.set_title("d) DM-J4310 关节电机扭矩校核")
    ax4.set_xlabel("主动臂关节角 theta1 (deg)")
    ax4.set_ylabel("单侧关节力矩 (N·m)")
    ax4.grid(True, linestyle=":", alpha=0.6)
    ax4.legend(loc="upper left", fontsize=8)

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    params = DEFAULT_PARAMS
    fb = params.four_bar

    print("=== 1. 四连杆理论极限角与闭环校验 ===")
    lim_min, lim_max = compute_angle_limits(fb)
    print(f"理论奇异极限区间: [{lim_min:.2f} deg, {lim_max:.2f} deg]")
    print(f"工程安全工作区间: [{fb.theta1_min_deg:.2f} deg, {fb.theta1_max_deg:.2f} deg]")

    print(f"\n=== 2. 缩放系数对比表 (1.10 / 1.15 / 1.20 / 1.25, [{fb.theta1_min_deg:.0f}°, {fb.theta1_max_deg:.0f}°]) ===")
    header = (
        f"{'Scale':>6} | {'L4(mm)':>7} | {'H_min(mm)':>9} | {'H_max(mm)':>9} | "
        f"{'行程(mm)':>8} | {'dx_max(mm)':>10} | {'静态max(Nm)':>11} | {'2.5g峰值(Nm)':>12} | {'闭环残差(m)':>12}"
    )
    print(header)
    print("-" * len(header))
    for s in (1.10, 1.15, 1.20, 1.25):
        r = sweep_scale(s, params)
        print(
            f"{r['scale']:>6.2f} | {r['L4_mm']:>7.2f} | {r['H_min_mm']:>9.2f} | {r['H_max_mm']:>9.2f} | "
            f"{r['stroke_mm']:>8.2f} | {r['dx_max_mm']:>10.2f} | {r['tau_static_max']:>11.3f} | "
            f"{r['tau_jump_max']:>12.3f} | {r['max_closure_err']:>12.3e}"
        )

    print(f"\n=== 3. SolidWorks 建模推荐尺寸表 (scale={fb.scale:.2f}, 圆整至 0.5 mm) ===")
    raw_mm = {
        "L1 (轮心C-内部铰点D)": fb.L1 * 1000.0,
        "L2 (主动臂AD)": fb.L2 * 1000.0,
        "L3 (辅助臂BE)": fb.L3 * 1000.0,
        "L4 (固定臂AB)": fb.L4 * 1000.0,
        "L23 (延伸段DE)": fb.L23 * 1000.0,
        "小腿总长 CE (L1+L23)": (fb.L1 + fb.L23) * 1000.0,
    }
    rounded_mm = {k: round(v * 2.0) / 2.0 for k, v in raw_mm.items()}
    for k in raw_mm:
        print(f"  {k:<24}: 理论 {raw_mm[k]:7.2f} mm -> 推荐加工 {rounded_mm[k]:6.1f} mm")

    # 验证圆整后尺寸的水平直线度
    fb_round = FourBarParams(
        scale=1.0,
        l1_base=rounded_mm["L1 (轮心C-内部铰点D)"] / 1000.0,
        l2_base=rounded_mm["L2 (主动臂AD)"] / 1000.0,
        l3_base=rounded_mm["L3 (辅助臂BE)"] / 1000.0,
        l4_base=rounded_mm["L4 (固定臂AB)"] / 1000.0,
        l23_base=rounded_mm["L23 (延伸段DE)"] / 1000.0,
        theta2_deg=fb.theta2_deg,
        theta1_min_deg=fb.theta1_min_deg,
        theta1_max_deg=fb.theta1_max_deg,
    )
    xcs_round = [four_bar_fk(math.radians(d), fb_round)["x_C"] * 1000.0 for d in np.linspace(fb.theta1_min_deg, fb.theta1_max_deg, 100)]
    hs_round = [four_bar_fk(math.radians(d), fb_round)["H"] * 1000.0 for d in np.linspace(fb.theta1_min_deg, fb.theta1_max_deg, 100)]
    print(
        f"  圆整后校验: H = {min(hs_round):.2f} ~ {max(hs_round):.2f} mm, "
        f"水平偏移峰峰值 dx_max = {max(xcs_round) - min(xcs_round):.2f} mm"
    )

    fig_path = PROJECT_ROOT / "docs" / "figures" / "01_four_bar_analysis.png"
    plot_analysis(params, fig_path)
    print(f"\n分析图表已保存至: {fig_path}")


if __name__ == "__main__":
    main()
