"""变腿长 LQR + VMC 联合控制器模块。

面向 MuJoCo 闭环仿真及后续 STM32H7 C 语言移植的统一控制核心：
  - 轮部控制：变腿长 3 次多项式增益调度 LQR（平衡 + 速度跟踪 + 航向控制）
  - 腿部控制：VMC 虚拟弹簧阻尼 + 机身重力前馈 + Roll 轴水平主动悬挂
"""

from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np
from scipy.linalg import solve_continuous_are

from control.kinematics import four_bar_fk, four_bar_jacobian
from control.robot_params import DEFAULT_PARAMS, RobotParams


@dataclass
class RobotState:
    """机器人实时状态观测量（SI 单位制，MuJoCo 世界右手系：+X前 +Y左 +Z上）。"""

    x: float           # 沿前进方向累计位移 (m)
    dx: float          # 前进线速度 (m/s)
    pitch: float       # 俯仰角 theta_p (rad)，前倾为正
    dpitch: float      # 俯仰角速度 (rad/s)
    yaw: float         # 航向角 phi (rad)，左转为正
    dyaw: float        # 航向角速度 (rad/s)
    roll: float        # 横滚角 beta (rad)，左高右低为正
    droll: float       # 横滚角速度 (rad/s)
    theta1_L: float    # 左髋关节角 (rad)
    dtheta1_L: float   # 左髋关节角速度 (rad/s)
    theta1_R: float    # 右髋关节角 (rad)
    dtheta1_R: float   # 右髋关节角速度 (rad/s)


@dataclass
class ControlCommand:
    """上层运动期望指令。"""

    x_ref: float = 0.0        # 目标位移 (m)，巡航模式下自动忽略
    v_ref: float = 0.0        # 目标前进速度 (m/s)
    yaw_ref: float = 0.0      # 目标航向角 (rad)
    dyaw_ref: float = 0.0     # 目标航向角速度 (rad/s)
    H_ref: float = 0.20       # 目标等效腿长 (m)
    roll_ref: float = 0.0     # 目标横滚角 (rad)


class WheelLeggedController:
    """变腿长 LQR + VMC 联合控制器。"""

    def __init__(
        self,
        params: RobotParams = DEFAULT_PARAMS,
        Q_diag: Tuple[float, ...] = (10.0, 50.0, 500.0, 20.0, 40.0, 5.0),
        R_diag: Tuple[float, ...] = (15.0, 15.0),
        kp_leg: float = 600.0,
        kd_leg: float = 45.0,
        kp_roll: float = 260.0,
        kd_roll: float = 24.0,
        decoupled_suspension: bool = True,
    ) -> None:
        self.params = params
        self.Q = np.diag(Q_diag)
        self.R = np.diag(R_diag)

        self.kp_leg = kp_leg
        self.kd_leg = kd_leg
        self.kp_roll = kp_roll
        self.kd_roll = kd_roll
        self.decoupled_suspension = decoupled_suspension

        self.L_min = 0.15
        self.L_max = 0.25
        self.poly_coeffs = self._fit_lqr_polynomials()

    def _build_state_space(self, L: float) -> Tuple[np.ndarray, np.ndarray]:
        p = self.params
        M, m, r, I = p.M_body, p.m_wheel, p.r_wheel, p.I_wheel
        Jp, Jy, D, g = p.Jp, p.Jy, p.D_track, p.g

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

    def _fit_lqr_polynomials(self, degree: int = 3) -> np.ndarray:
        L_samples = np.linspace(self.L_min, self.L_max, 15)
        K_table = np.zeros((len(L_samples), 6))
        for i, L in enumerate(L_samples):
            A, B = self._build_state_space(float(L))
            P = solve_continuous_are(A, B, self.Q, self.R)
            K = np.linalg.solve(self.R, B.T @ P)
            K_table[i, :] = K[0, :]
        coeffs = np.zeros((6, degree + 1))
        for j in range(6):
            coeffs[j, :] = np.polyfit(L_samples, K_table[:, j], degree)
        return coeffs

    def eval_lqr_gains(self, L_eff: float) -> np.ndarray:
        """根据等效腿长 L_eff (m) 计算 6 个独立 LQR 状态反馈增益。"""
        L_clamped = float(np.clip(L_eff, self.L_min, self.L_max))
        return np.array([np.polyval(self.poly_coeffs[j], L_clamped) for j in range(6)], dtype=float)

    def compute(
        self, state: RobotState, cmd: ControlCommand
    ) -> Tuple[float, float, float, float, Dict[str, float]]:
        """计算左右轮毂与左右髋关节控制力矩。

        Returns:
            (tau_wheel_L, tau_wheel_R, tau_hip_L, tau_hip_R, debug_info)
        """
        fb = self.params.four_bar
        lim = self.params.limits

        # 1. 四连杆正运动学与雅可比（关节角钳位至几何安全区内防止越界报错）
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

        # 2. 腿部 VMC 控制（弹簧阻尼 + 机身重力前馈 + Roll 水平保持）
        f_grav_half = 0.5 * self.params.M_body * self.params.g
        if self.decoupled_suspension:
            # 平均腿长与 Roll 轴解耦控制：高度环只约束双腿平均高度，不阻碍单侧吸振
            H_avg = 0.5 * (H_L + H_R)
            dH_avg = 0.5 * (dH_L + dH_R)
            F_avg = f_grav_half + self.kp_leg * (cmd.H_ref - H_avg) - self.kd_leg * dH_avg
            F0_L = F_avg
            F0_R = F_avg
        else:
            F0_L = f_grav_half + self.kp_leg * (cmd.H_ref - H_L) - self.kd_leg * dH_L
            F0_R = f_grav_half + self.kp_leg * (cmd.H_ref - H_R) - self.kd_leg * dH_R

        # Roll > 0 表示左高右低，需左腿减小推力、右腿增大推力
        F_roll = self.kp_roll * (cmd.roll_ref - state.roll) - self.kd_roll * state.droll
        F_L = F0_L + F_roll
        F_R = F0_R - F_roll

        tau_hip_L = float(np.clip(J_L * F_L, -lim.joint_tau_max, lim.joint_tau_max))
        tau_hip_R = float(np.clip(J_R * F_R, -lim.joint_tau_max, lim.joint_tau_max))

        # 3. 轮部变腿长 LQR 控制（等效倒立摆摆长计入 SW 实测质心垂向偏置）
        L_eff = 0.5 * (H_L + H_R) + self.params.z_com_offset
        k = self.eval_lqr_gains(L_eff)

        # 巡航模式（有非零目标速度时）不对绝对位移施加刚性拉回
        e_x = 0.0 if abs(cmd.v_ref) > 1e-3 else (state.x - cmd.x_ref)
        e_dx = state.dx - cmd.v_ref
        e_pitch = state.pitch
        e_dpitch = state.dpitch

        # 航向误差折算到 [-pi, pi]
        e_yaw = (state.yaw - cmd.yaw_ref + np.pi) % (2.0 * np.pi) - np.pi
        e_dyaw = state.dyaw - cmd.dyaw_ref

        T_bal = -(k[0] * e_x + k[1] * e_dx + k[2] * e_pitch + k[3] * e_dpitch)
        T_diff = k[4] * e_yaw + k[5] * e_dyaw

        tau_wheel_L = float(np.clip(T_bal + T_diff, -lim.wheel_tau_max, lim.wheel_tau_max))
        tau_wheel_R = float(np.clip(T_bal - T_diff, -lim.wheel_tau_max, lim.wheel_tau_max))

        debug = {
            "H_L": H_L,
            "H_R": H_R,
            "L_eff": L_eff,
            "F_L": F_L,
            "F_R": F_R,
            "T_bal": T_bal,
            "T_diff": T_diff,
        }
        return tau_wheel_L, tau_wheel_R, tau_hip_L, tau_hip_R, debug
