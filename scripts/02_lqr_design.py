"""双轮倒立摆状态空间建模、变腿长 LQR 多项式增益调度与闭环仿真脚本。

功能：
1. 建立不同腿长 L 下的 6 维连续状态空间模型 Z = [x, dx, theta_p, dtheta_p, phi, dphi]^T。
2. 在中间腿长 L=0.20 m 下校核可控性与开闭环特征值。
3. 在 L in [0.14, 0.28] m 范围求解 LQR 反馈矩阵 K(L)，并进行 3 次多项式拟合（输出 C 数组格式）。
4. 仿真 3 个典型工况（带 M3508 峰值力矩饱和 [-4.5, 4.5] N·m）：
   - 初始俯仰角 15 deg 自平衡恢复
   - 目标前进速度 1.5 m/s 跟踪
   - 目标航向角 30 deg 转向跟踪
"""

import math
import sys
from pathlib import Path
from typing import Tuple

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_are

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.robot_params import DEFAULT_PARAMS, RobotParams


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def build_state_space(L: float, params: RobotParams) -> Tuple[np.ndarray, np.ndarray]:
    """根据指定摆长（等效质心高度 L）构建线性化 6 维状态空间方程 dZ = A Z + B U。"""
    M = params.M_body
    m = params.m_wheel
    r = params.r_wheel
    I = params.I_wheel
    Jp = params.Jp
    Jy = params.Jy
    D = params.D_track
    g = params.g

    sigma = 2.0 * Jp * m + Jp * M + (2.0 * I * (M * L ** 2 + Jp)) / (r ** 2) + 2.0 * (L ** 2) * M * m

    A23 = -(M ** 2 * L ** 2 * g) / sigma
    A43 = (M * L * g * (M + 2.0 * m + (2.0 * I) / (r ** 2))) / sigma

    B21 = (M * L ** 2 + M * r * L + Jp) / (sigma * r)
    B41 = -(M + 2.0 * m + (M * L) / r + (2.0 * I) / (r ** 2)) / sigma
    B61 = 1.0 / (r * (m * D + (I * D) / (r ** 2) + (2.0 * Jy) / D))

    A = np.array(
        [
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, A23, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, A43, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ],
        dtype=float,
    )

    B = np.array(
        [
            [0.0, 0.0],
            [B21, B21],
            [0.0, 0.0],
            [B41, B41],
            [0.0, 0.0],
            [B61, -B61],
        ],
        dtype=float,
    )
    return A, B


def check_controllability(A: np.ndarray, B: np.ndarray) -> int:
    """构造可控性矩阵 Co = [B, AB, ..., A^(n-1)B] 并返回矩阵秩。"""
    n = A.shape[0]
    blocks = []
    cur = B.copy()
    for _ in range(n):
        blocks.append(cur)
        cur = A @ cur
    Co = np.hstack(blocks)
    return int(np.linalg.matrix_rank(Co))


def compute_lqr_gain(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    """求解连续时间代数 Riccati 方程得到状态反馈矩阵 K。"""
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)
    return K


def fit_gain_polynomials(
    L_samples: np.ndarray, Q: np.ndarray, R: np.ndarray, params: RobotParams, degree: int = 3
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """对不同腿长下的 6 个独立 LQR 增益进行多项式拟合。

    说明：由左右轮对称性可知：
      K[0, 0:4] == K[1, 0:4]（位移、速度、俯仰角、俯仰角速度）
      K[0, 4:6] == -K[1, 4:6]（航向角、航向角速度）
    """
    K_table = np.zeros((len(L_samples), 6))
    for i, L in enumerate(L_samples):
        A, B = build_state_space(float(L), params)
        K = compute_lqr_gain(A, B, Q, R)
        K_table[i, :] = K[0, :]

    coeffs = np.zeros((6, degree + 1))
    K_fit = np.zeros_like(K_table)
    for j in range(6):
        c = np.polyfit(L_samples, K_table[:, j], degree)
        coeffs[j, :] = c
        K_fit[:, j] = np.polyval(c, L_samples)

    rel_err = np.max(np.abs(K_fit - K_table) / np.maximum(np.abs(K_table), 1e-6))
    return K_table, K_fit, coeffs, float(rel_err)


def eval_scheduled_K(L: float, coeffs: np.ndarray) -> np.ndarray:
    """由拟合多项式系数计算指定腿长 L 的 2x6 反馈矩阵 K。"""
    k_row = np.array([np.polyval(coeffs[j], L) for j in range(6)], dtype=float)
    K = np.vstack([k_row, k_row])
    K[1, 4] = -k_row[4]
    K[1, 5] = -k_row[5]
    return K


def simulate_case(
    A: np.ndarray,
    B: np.ndarray,
    K: np.ndarray,
    z0: np.ndarray,
    z_ref_fn,
    tau_limit: float,
    t_end: float = 5.0,
    dt: float = 0.005,
):
    """闭环数值仿真（含执行器力矩饱和）。"""

    def ode(t, z):
        z_ref = z_ref_fn(t, z)
        u = -K @ (z - z_ref)
        u = np.clip(u, -tau_limit, tau_limit)
        return A @ z + B @ u

    t_eval = np.arange(0.0, t_end + 1e-9, dt)
    sol = solve_ivp(ode, (0.0, t_end), z0, t_eval=t_eval, method="RK45", max_step=dt)

    u_hist = np.zeros((len(sol.t), 2))
    for i, t in enumerate(sol.t):
        z_ref = z_ref_fn(t, sol.y[:, i])
        u = -K @ (sol.y[:, i] - z_ref)
        u_hist[i, :] = np.clip(u, -tau_limit, tau_limit)
    return sol.t, sol.y, u_hist


def plot_gain_scheduling(
    L_samples: np.ndarray, K_table: np.ndarray, K_fit: np.ndarray, out_path: Path
) -> None:
    """绘制变腿长 LQR 增益及多项式拟合曲线。"""
    setup_matplotlib_cn()
    names = [
        "k1 (位移 x)",
        "k2 (速度 dx)",
        "k3 (俯仰角 theta_p)",
        "k4 (俯仰角速度 dtheta_p)",
        "k5 (航向角 phi)",
        "k6 (航向角速度 dphi)",
    ]
    fig, axes = plt.subplots(2, 3, figsize=(14, 8), dpi=150)
    fig.suptitle("变腿长 LQR 增益调度与 3 次多项式拟合", fontsize=14, fontweight="bold")
    for j, ax in enumerate(axes.flat):
        ax.plot(L_samples * 1000.0, K_table[:, j], "o", markersize=4, label="Riccati 精确解")
        ax.plot(L_samples * 1000.0, K_fit[:, j], "-", lw=1.8, label="3次多项式拟合")
        if np.ptp(K_table[:, j]) < 1e-6:
            val = float(np.mean(K_table[:, j]))
            ax.set_ylim(val - 0.1, val + 0.1)
        ax.set_title(names[j])
        ax.set_xlabel("等效摆长 L (mm)")
        ax.set_ylabel("增益系数")
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(fontsize=8)
    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_simulations(cases, out_path: Path, tau_limit: float) -> None:
    """绘制 3 组闭环控制工况仿真结果。"""
    setup_matplotlib_cn()
    fig, axes = plt.subplots(3, 3, figsize=(15, 11), dpi=150)
    fig.suptitle(
        f"LQR 闭环控制三工况仿真 (L=0.20 m, M3508 饱和限幅 ±{tau_limit:.1f} N·m)",
        fontsize=14,
        fontweight="bold",
    )

    for row, (title, t, y, u) in enumerate(cases):
        # 第 1 列：位移/航向与速度
        ax_pos = axes[row, 0]
        ax_pos.plot(t, y[0, :], label="位移 x (m)")
        ax_pos.plot(t, y[1, :], label="速度 dx (m/s)")
        ax_pos.plot(t, np.degrees(y[4, :]), "--", label="航向角 phi (deg)")
        ax_pos.set_title(f"{title} - 位移/速度/航向")
        ax_pos.set_xlabel("时间 (s)")
        ax_pos.grid(True, linestyle=":", alpha=0.6)
        ax_pos.legend(fontsize=8)

        # 第 2 列：俯仰倾角与角速度
        ax_att = axes[row, 1]
        ax_att.plot(t, np.degrees(y[2, :]), "r-", label="俯仰角 theta_p (deg)")
        ax_att.plot(t, y[3, :], "b--", label="俯仰角速度 (rad/s)")
        ax_att.set_title(f"{title} - 机体姿态响应")
        ax_att.set_xlabel("时间 (s)")
        ax_att.grid(True, linestyle=":", alpha=0.6)
        ax_att.legend(fontsize=8)

        # 第 3 列：左右轮输出力矩
        ax_u = axes[row, 2]
        ax_u.plot(t, u[:, 0], label="左轮力矩 TL (N·m)")
        ax_u.plot(t, u[:, 1], "--", label="右轮力矩 TR (N·m)")
        ax_u.axhline(tau_limit, color="red", ls=":", lw=1.2)
        ax_u.axhline(-tau_limit, color="red", ls=":", lw=1.2)
        ax_u.set_title(f"{title} - 轮毂输出力矩")
        ax_u.set_xlabel("时间 (s)")
        ax_u.set_ylabel("力矩 (N·m)")
        ax_u.grid(True, linestyle=":", alpha=0.6)
        ax_u.legend(fontsize=8)

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    params = DEFAULT_PARAMS
    L_mid = 0.20

    # Q/R 权重矩阵：兼顾平衡收敛速度与 M3508 4.5 N·m 饱和约束
    Q = np.diag([10.0, 50.0, 500.0, 20.0, 40.0, 5.0])
    R = np.diag([15.0, 15.0])

    A_mid, B_mid = build_state_space(L_mid, params)
    rank_co = check_controllability(A_mid, B_mid)
    K_mid = compute_lqr_gain(A_mid, B_mid, Q, R)

    eig_open = np.linalg.eigvals(A_mid)
    eig_closed = np.linalg.eigvals(A_mid - B_mid @ K_mid)

    print(f"=== 1. 中间腿长 L={L_mid:.2f} m 状态空间与可控性分析 ===")
    np.set_printoptions(precision=4, suppress=True)
    print("A 矩阵:\n", A_mid)
    print("B 矩阵:\n", B_mid)
    print(f"可控性矩阵秩 rank(Co) = {rank_co} / 6")
    print("开环特征值:", np.round(eig_open, 4))
    print("闭环特征值:", np.round(eig_closed, 4))
    print("K(L=0.20) 矩阵:\n", K_mid)

    # 2. 变腿长多项式拟合
    L_samples = np.linspace(0.15, 0.25, 15)
    K_table, K_fit, coeffs, max_rel_err = fit_gain_polynomials(L_samples, Q, R, params, degree=3)
    print(f"\n=== 2. 变腿长 LQR 多项式拟合 (L in [0.15, 0.25] m, degree=3) ===")
    print(f"最大拟合相对误差: {max_rel_err * 100:.4f}%")
    print("可直接复制到 STM32 C 代码的 3 次多项式系数 (k_j(L) = c0*L^3 + c1*L^2 + c2*L + c3):")
    print("const float LQR_POLY_COEFFS[6][4] = {")
    for j in range(6):
        c = coeffs[j]
        print(f"    {{{c[0]:12.6f}f, {c[1]:12.6f}f, {c[2]:12.6f}f, {c[3]:12.6f}f}}, // k{j+1}")
    print("};")

    # 3. 闭环三工况仿真
    K_sched = eval_scheduled_K(L_mid, coeffs)
    tau_limit = params.limits.wheel_tau_max

    # 工况 1：初始俯仰倾角 15 deg 恢复
    z0_1 = np.array([0.0, 0.0, math.radians(15.0), 0.0, 0.0, 0.0])
    t1, y1, u1 = simulate_case(A_mid, B_mid, K_sched, z0_1, lambda t, z: np.zeros(6), tau_limit, t_end=4.0)

    # 工况 2：目标前进速度 1.5 m/s 跟踪（标准巡航模式：位移参考跟随当前位移，仅跟踪速度）
    v_target = 1.5
    z0_2 = np.zeros(6)
    t2, y2, u2 = simulate_case(
        A_mid,
        B_mid,
        K_sched,
        z0_2,
        lambda t, z: np.array([z[0], v_target, 0.0, 0.0, 0.0, 0.0]),
        tau_limit,
        t_end=4.0,
    )

    # 工况 3：目标转向角 30 deg 跟踪
    phi_target = math.radians(30.0)
    z0_3 = np.zeros(6)
    t3, y3, u3 = simulate_case(
        A_mid,
        B_mid,
        K_sched,
        z0_3,
        lambda t, z: np.array([0.0, 0.0, 0.0, 0.0, phi_target, 0.0]),
        tau_limit,
        t_end=4.0,
    )

    print("\n=== 3. 闭环三工况仿真指标汇总 ===")
    for name, y, u in [
        ("工况1 (初始15°恢复)", y1, u1),
        ("工况2 (1.5m/s速度跟踪)", y2, u2),
        ("工况3 (30°转向跟踪)", y3, u3),
    ]:
        print(
            f"  {name}: 峰值轮力矩 = {np.max(np.abs(u)):.3f} N·m, "
            f"末态倾角 = {math.degrees(y[2, -1]):.3f} deg, "
            f"末态速度 = {y[1, -1]:.3f} m/s, 末态航向 = {math.degrees(y[4, -1]):.3f} deg"
        )

    fig_gain = PROJECT_ROOT / "docs" / "figures" / "02_lqr_gain_scheduling.png"
    fig_sim = PROJECT_ROOT / "docs" / "figures" / "03_lqr_simulation.png"
    plot_gain_scheduling(L_samples, K_table, K_fit, fig_gain)
    plot_simulations(
        [
            ("工况1: 初始15°自平衡", t1, y1, u1),
            ("工况2: 1.5 m/s 速度跟踪", t2, y2, u2),
            ("工况3: 30° 原地转向", t3, y3, u3),
        ],
        fig_sim,
        tau_limit,
    )
    print(f"\n图表已保存至:\n  {fig_gain}\n  {fig_sim}")


if __name__ == "__main__":
    main()
