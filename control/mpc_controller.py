"""轻量级线性模型预测控制（Linear MPC）模块。

设计面向 STM32H7 嵌入式部署与 MuJoCo 对比验证：
  - 将平衡子系统解耦为 4 维单输入模型 X = [x, dx, theta_p, dtheta_p]^T，输入为合力矩 T_P = T_L + T_R
  - 使用增广矩阵零阶保持精确离散化，并以无限视界 LQR Riccati 解作为终端代价矩阵 P_term
  - 采用纯 NumPy 热启动投影高斯-赛德尔（Projected Gauss-Seidel）QP 求解器显式处理力矩饱和约束
  - 转向复用航向差速控制，腿部复用解耦 VMC 主动悬挂
"""

from typing import Dict, Tuple

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from control.kinematics import four_bar_fk, four_bar_jacobian
from control.lqr_vmc_controller import ControlCommand, RobotState
from control.robot_params import DEFAULT_PARAMS, RobotParams


class LinearMPCController:
    """带硬约束与终端代价的线性 MPC + 解耦 VMC 联合控制器。"""

    def __init__(
        self,
        params: RobotParams = DEFAULT_PARAMS,
        dt_mpc: float = 0.01,
        horizon: int = 20,
        q_diag: Tuple[float, ...] = (15.0, 60.0, 600.0, 25.0),
        r_weight: float = 8.0,
        wheel_tau_max: float = None,
        kp_leg: float = 600.0,
        kd_leg: float = 45.0,
        kp_roll: float = 260.0,
        kd_roll: float = 24.0,
        yaw_kp: float = 1.15,
        yaw_kd: float = 0.46,
        qp_iters: int = 30,
    ) -> None:
        self.params = params
        self.dt_mpc = dt_mpc
        self.N = horizon
        self.Q = np.diag(q_diag)
        self.R_scalar = float(r_weight)
        self.wheel_tau_max = (
            float(wheel_tau_max) if wheel_tau_max is not None else params.limits.wheel_tau_max
        )
        self.kp_leg = kp_leg
        self.kd_leg = kd_leg
        self.kp_roll = kp_roll
        self.kd_roll = kd_roll
        self.yaw_kp = yaw_kp
        self.yaw_kd = yaw_kd
        self.qp_iters = qp_iters

        # 预计算 3 档常用腿长 (0.16, 0.20, 0.24 m) 的离散预测与 QP 矩阵
        self.L_bins = (0.16, 0.20, 0.24)
        self.mpc_tables = {L: self._build_mpc_matrices(L) for L in self.L_bins}

        self._u_warm = np.zeros(self.N, dtype=float)
        self._last_tp = 0.0
        self._last_mpc_time = -1.0

    def _build_balance_continuous(self, L: float) -> Tuple[np.ndarray, np.ndarray]:
        """构建 4 维平衡子系统连续状态空间矩阵 (A_c, B_c)，输入为合力矩 T_P = T_L + T_R。"""
        p = self.params
        M, m, r, I = p.M_body, p.m_wheel, p.r_wheel, p.I_wheel
        Jp, g = p.Jp, p.g

        sigma = (
            2.0 * Jp * m
            + Jp * M
            + (2.0 * I * (M * L ** 2 + Jp)) / (r ** 2)
            + 2.0 * (L ** 2) * M * m
        )
        A23 = -(M ** 2 * L ** 2 * g) / sigma
        A43 = (M * L * g * (M + 2.0 * m + (2.0 * I) / (r ** 2))) / sigma
        B21 = (M * L ** 2 + M * r * L + Jp) / (sigma * r)
        B41 = -(M + 2.0 * m + (M * L) / r + (2.0 * I) / (r ** 2)) / sigma

        Ac = np.array(
            [
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, A23, 0.0],
                [0.0, 0.0, 0.0, 1.0],
                [0.0, 0.0, A43, 0.0],
            ],
            dtype=float,
        )
        Bc = np.array([[0.0], [B21], [0.0], [B41]], dtype=float)
        return Ac, Bc

    def _build_mpc_matrices(self, L: float) -> Dict[str, np.ndarray]:
        """离散化并构造未来 N 步预测矩阵 Phi, Gamma 与二次规划 Hessian 矩阵。"""
        Ac, Bc = self._build_balance_continuous(L)
        aug = np.zeros((5, 5), dtype=float)
        aug[:4, :4] = Ac * self.dt_mpc
        aug[:4, 4:5] = Bc * self.dt_mpc
        exp_aug = expm(aug)
        Ad = exp_aug[:4, :4]
        Bd = exp_aug[:4, 4:5]

        # 离散代数 Riccati 方程求终端代价矩阵 P_term，保障有限视界闭环稳定性
        P_term = solve_discrete_are(Ad, Bd, self.Q, np.array([[self.R_scalar]]))

        N = self.N
        Phi = np.zeros((4 * N, 4), dtype=float)
        Gamma = np.zeros((4 * N, N), dtype=float)

        A_pow = np.eye(4, dtype=float)
        for row in range(N):
            A_pow = Ad @ A_pow
            Phi[4 * row : 4 * (row + 1), :] = A_pow
            for col in range(row + 1):
                # (Ad^(row-col)) @ Bd
                mat = np.linalg.matrix_power(Ad, row - col) @ Bd
                Gamma[4 * row : 4 * (row + 1), col : col + 1] = mat

        Q_bar = np.zeros((4 * N, 4 * N), dtype=float)
        for k in range(N - 1):
            Q_bar[4 * k : 4 * (k + 1), 4 * k : 4 * (k + 1)] = self.Q
        Q_bar[4 * (N - 1) : 4 * N, 4 * (N - 1) : 4 * N] = P_term

        R_bar = self.R_scalar * np.eye(N, dtype=float)
        H_qp = 2.0 * (Gamma.T @ Q_bar @ Gamma + R_bar)
        H_qp = 0.5 * (H_qp + H_qp.T)  # 确保严格对称
        G_x = 2.0 * (Gamma.T @ Q_bar)  # 预乘状态偏差向量

        return {
            "Ad": Ad,
            "Bd": Bd,
            "Phi": Phi,
            "G_x": G_x,
            "H_qp": H_qp,
            "H_diag": np.diag(H_qp).copy(),
        }

    def _solve_box_qp(self, H: np.ndarray, H_diag: np.ndarray, g: np.ndarray, u_lim: float) -> float:
        """热启动投影高斯-赛德尔（坐标下降）求解箱式约束 QP，返回当前步最优总力矩。"""
        U = np.empty_like(self._u_warm)
        U[:-1] = self._u_warm[1:]
        U[-1] = self._u_warm[-1]
        U = np.clip(U, -u_lim, u_lim)

        N = self.N
        for _ in range(self.qp_iters):
            for i in range(N):
                # grad_i excluding i-th diagonal contribution
                r_i = g[i] + float(np.dot(H[i], U)) - H_diag[i] * U[i]
                u_new = -r_i / H_diag[i]
                if u_new > u_lim:
                    u_new = u_lim
                elif u_new < -u_lim:
                    u_new = -u_lim
                U[i] = u_new

        self._u_warm = U
        return float(U[0])

    def reset(self) -> None:
        self._u_warm.fill(0.0)
        self._last_tp = 0.0
        self._last_mpc_time = -1.0

    def compute(
        self, state: RobotState, cmd: ControlCommand, t_now: float = 0.0
    ) -> Tuple[float, float, float, float, Dict[str, float]]:
        """计算左右轮毂与左右髋关节控制力矩。"""
        fb = self.params.four_bar
        lim = self.params.limits

        # 1. 腿部解耦 VMC 主动悬挂
        th_min = np.radians(fb.theta1_min_deg - 15.0)
        th_max = np.radians(fb.theta1_max_deg + 5.0)
        th_L = float(np.clip(state.theta1_L, th_min, th_max))
        th_R = float(np.clip(state.theta1_R, th_min, th_max))

        fk_L = four_bar_fk(th_L, fb)
        fk_R = four_bar_fk(th_R, fb)
        H_L, H_R = fk_L["H"], fk_R["H"]
        J_L = four_bar_jacobian(th_L, fb)
        J_R = four_bar_jacobian(th_R, fb)
        dH_L = J_L * state.dtheta1_L
        dH_R = J_R * state.dtheta1_R

        f_grav_half = 0.5 * self.params.M_body * self.params.g
        H_avg = 0.5 * (H_L + H_R)
        dH_avg = 0.5 * (dH_L + dH_R)
        F_avg = f_grav_half + self.kp_leg * (cmd.H_ref - H_avg) - self.kd_leg * dH_avg
        F_roll = self.kp_roll * (cmd.roll_ref - state.roll) - self.kd_roll * state.droll
        tau_hip_L = float(np.clip(J_L * (F_avg + F_roll), -lim.joint_tau_max, lim.joint_tau_max))
        tau_hip_R = float(np.clip(J_R * (F_avg - F_roll), -lim.joint_tau_max, lim.joint_tau_max))

        # 2. 按控制周期 dt_mpc 更新 QP 求解（零阶保持输出，计入 SW 质心垂向偏置）
        L_eff = H_avg + self.params.z_com_offset
        if self._last_mpc_time < 0.0 or (t_now - self._last_mpc_time) >= self.dt_mpc - 1e-6:
            self._last_mpc_time = t_now
            L_bin = min(self.L_bins, key=lambda b: abs(b - L_eff))
            tbl = self.mpc_tables[L_bin]

            x0 = np.array([state.x, state.dx, state.pitch, state.dpitch], dtype=float)
            X_ref_all = np.zeros(4 * self.N, dtype=float)
            is_cruise = abs(cmd.v_ref) > 1e-3
            for k in range(self.N):
                x_k_ref = (state.x + (k + 1) * self.dt_mpc * cmd.v_ref) if is_cruise else cmd.x_ref
                X_ref_all[4 * k : 4 * (k + 1)] = [x_k_ref, cmd.v_ref, 0.0, 0.0]

            err_all = tbl["Phi"] @ x0 - X_ref_all
            g_qp = tbl["G_x"] @ err_all
            self._last_tp = self._solve_box_qp(
                tbl["H_qp"], tbl["H_diag"], g_qp, 2.0 * self.wheel_tau_max
            )

        T_bal = 0.5 * self._last_tp

        # 3. 航向差速控制
        e_yaw = (state.yaw - cmd.yaw_ref + np.pi) % (2.0 * np.pi) - np.pi
        e_dyaw = state.dyaw - cmd.dyaw_ref
        T_diff = self.yaw_kp * e_yaw + self.yaw_kd * e_dyaw

        tau_wheel_L = float(np.clip(T_bal + T_diff, -self.wheel_tau_max, self.wheel_tau_max))
        tau_wheel_R = float(np.clip(T_bal - T_diff, -self.wheel_tau_max, self.wheel_tau_max))

        debug = {
            "H_L": H_L,
            "H_R": H_R,
            "L_eff": L_eff,
            "T_P": self._last_tp,
            "T_diff": T_diff,
        }
        return tau_wheel_L, tau_wheel_R, tau_hip_L, tau_hip_R, debug
