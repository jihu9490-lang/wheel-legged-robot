"""四连杆腿部机构运动学与雅可比计算模块。

供阶段 1 脚本、MuJoCo 闭环仿真及后续 C 代码生成共同调用。
"""

import math
from typing import Dict

import numpy as np

from control.robot_params import FourBarParams


def four_bar_fk(theta1_rad: float, fb: FourBarParams) -> Dict[str, np.ndarray]:
    """计算四连杆机构在给定主动臂转角 theta1 (rad) 下的各节点位置与腿长。

    坐标系（左侧视图，机头朝向 +x，垂直向上为 +y）：
      - A = (0, 0) 为髋关节驱动电机轴
      - B = (L4*cos(theta2), L4*sin(theta2)) 为机体侧辅助固定铰点
      - D = (L2*cos(theta1), -L2*sin(theta1)) 为主动臂末端
      - E 为辅助臂 BE 与小腿延长段 DE 的公共铰点
      - C 为小腿末端驱动轮中心，垂直腿长 H = -C[1]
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
            f"(L_BD={l_bd * 1000:.2f} mm)。"
        )

    cos_bde = np.clip(
        (l_bd ** 2 + fb.L23 ** 2 - fb.L3 ** 2) / (2.0 * l_bd * fb.L23), -1.0, 1.0
    )
    cos_adb = np.clip(
        (l_bd ** 2 + fb.L2 ** 2 - fb.L4 ** 2) / (2.0 * l_bd * fb.L2), -1.0, 1.0
    )
    angle_bde = math.acos(cos_bde)
    angle_adb = math.acos(cos_adb)

    phi_de = (math.pi - theta1_rad) - angle_adb - angle_bde

    ex = dx + fb.L23 * math.cos(phi_de)
    ey = dy + fb.L23 * math.sin(phi_de)
    cx = dx - fb.L1 * math.cos(phi_de)
    cy = dy - fb.L1 * math.sin(phi_de)

    closure_err = abs(math.hypot(ex - bx, ey - by) - fb.L3)

    return {
        "A": np.array([ax, ay], dtype=float),
        "B": np.array([bx, by], dtype=float),
        "D": np.array([dx, dy], dtype=float),
        "E": np.array([ex, ey], dtype=float),
        "C": np.array([cx, cy], dtype=float),
        "H": float(-cy),
        "x_C": float(cx),
        "phi_de": float(phi_de),
        "closure_err": float(closure_err),
    }


def four_bar_jacobian(theta1_rad: float, fb: FourBarParams, eps: float = 1e-5) -> float:
    """利用中心差分计算垂向腿长对髋关节角度的雅可比 J = dH / dtheta1 (m/rad)。"""
    fk_plus = four_bar_fk(theta1_rad + eps, fb)
    fk_minus = four_bar_fk(theta1_rad - eps, fb)
    return (fk_plus["H"] - fk_minus["H"]) / (2.0 * eps)
