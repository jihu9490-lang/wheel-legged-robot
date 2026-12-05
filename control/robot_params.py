"""轮腿机器人统一物理与几何参数配置模块。

该文件集中管理四连杆几何尺寸、整机质量/惯量预估值以及执行器约束，
供运动学分析、LQR/MPC 控制器设计与 MuJoCo 仿真共同调用。
待 SolidWorks 装配体完成后，可直接将“评估 -> 质量属性”的真实值回填至此文件。
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FourBarParams:
    """四连杆腿部机构几何参数（参考 ETH Ascento 比例并按需缩放）。

    坐标系定义（以左侧视图、机头朝右为例，A 点髋关节电机轴为原点）：
      - +x 轴：水平向右（机头前方）
      - +y 轴：垂直向上
      - 固定臂 AB 相对 +x 轴夹角为 theta2（默认 45 deg）
      - 主动臂 AD 相对 +x 轴向下摆动角为 theta1（即 D = (L2*cos(theta1), -L2*sin(theta1))）
    """

    scale: float = 1.15
    # Ascento 基准比例（单位：m）
    l1_base: float = 0.1204195
    l2_base: float = 0.1216825
    l3_base: float = 0.1256709
    l4_base: float = 0.0587178
    l23_base: float = 0.0295805

    theta2_deg: float = 45.0
    theta1_min_deg: float = 34.0
    theta1_max_deg: float = 61.0

    @property
    def L1(self) -> float:
        """轮心 C 到内部铰点 D 的长度 (m)。"""
        return self.l1_base * self.scale

    @property
    def L2(self) -> float:
        """主动臂 AD 长度 (m)。"""
        return self.l2_base * self.scale

    @property
    def L3(self) -> float:
        """辅助臂 BE 长度 (m)。"""
        return self.l3_base * self.scale

    @property
    def L4(self) -> float:
        """固定臂 AB（髋关节电机轴到辅助关节轴）长度 (m)。"""
        return self.l4_base * self.scale

    @property
    def L23(self) -> float:
        """内部铰点 D 到膝关节 E 的延伸段长度 (m)。"""
        return self.l23_base * self.scale

    @property
    def theta2_rad(self) -> float:
        """固定臂 AB 与 +x 轴夹角 (rad)。"""
        return math.radians(self.theta2_deg)


@dataclass(frozen=True)
class ActuatorLimits:
    """关节与轮毂电机物理约束参数。"""

    # 达妙 DM-J4310-2EC V1.2 (24V, 10:1 行星减速，外径 Ø57 × 46 mm，约 325 g)
    joint_tau_rated: float = 3.5    # 额定持续力矩 (N·m)
    # 硬件峰值 12.5 N·m (20A@24V)；软件控制限幅暂设 10.0 N·m 兼顾过流保护(9.8A)与连杆安全
    joint_tau_max: float = 10.0     # 控制峰值力矩限幅 (N·m)

    # 大疆 M3508 + C620 电调 (19.2:1 行星减速，外径 Ø42 × 98 mm，365 g)
    # 实测指标：24V 额定持续转矩 3.0 N·m @ 469 rpm，空载 482 rpm，峰值 4.5 N·m (20A)
    wheel_tau_rated: float = 3.0    # 轮端持续力矩 (N·m)
    wheel_tau_max: float = 4.5      # 轮端峰值力矩 (N·m)
    m3508_kt_motor: float = 0.3 / 19.2  # 电机本体力矩常数近似值 (N·m/A，仅供参考)
    m3508_gear_ratio: float = 3591.0 / 187.0  # 官方精确减速比 ≈ 19.2032
    c620_current_limit_a: float = 20.0
    c620_cmd_limit: int = 16384


@dataclass(frozen=True)
class RobotParams:
    """整机动力学参数（阶段 4 SolidWorks V2 零干涉终装实测校准真值）。"""

    # 质量参数 (kg)
    # 上层机身（SW V2 45° 总装实测 2.49691 kg，含 6 片碳板连杆/中框/FR4/电池/2×DM4310/主控/电调/B1/铝柱）
    M_body: float = 2.497
    # 轮端拆分：不旋转的 M3508 电机定子本体 (0.365kg) 与实际旋转的新版 Ø100mm 轮+高强铝联轴器 (0.310+0.057kg)
    m_wheel_motor: float = 0.365
    m_wheel_tire: float = 0.367
    # SW V2 单套旋转轮组件 (Wheel_100mm + Coupler_10mm) 绕轮轴真实转动惯量 (kg·m^2)
    I_wheel_tire_sw: float = 0.000462141
    # M3508 内部高转速转子经 19.2:1 减速箱折算至轮轴的等效转动惯量估算 (kg·m^2)
    m_wheel_rotor_reflected_I: float = 0.0018

    # 几何尺寸 (m)
    r_wheel: float = 0.050      # 新版高负载实心橡胶轮半径（实测 Ø100.00 × 36.07 mm）
    D_track: float = 0.29975    # SW V2 实测左右驱动轮真实中心距 (299.75369 mm)
    z_com_offset: float = -0.00206  # SW V2 实测机身质心相对髋关节轴垂向偏置 (-2.06 mm)

    # 转动惯量 SW V2 实测校准真值 (kg·m^2，已对齐机械坐标系：SW Lzz->Jp 俯仰, Lyy->Jy 偏航, Lxx->Jx 横滚)
    Jp: float = 0.01042         # 机身绕俯仰轴 (Pitch / SW Lzz = 0.010423696) 转动惯量
    Jy: float = 0.01768         # 机身绕航向轴 (Yaw / SW Lyy = 0.017684707，双轮平行轴项由动力学方程自动叠加)
    Jx: float = 0.01667         # 机身绕横滚轴 (Roll / SW Lxx = 0.016669704) 转动惯量

    # 重力加速度 (m/s^2)
    g: float = 9.81

    # 子参数对象
    four_bar: FourBarParams = FourBarParams()
    limits: ActuatorLimits = ActuatorLimits()

    @property
    def m_wheel(self) -> float:
        """单侧驱动轮与末端总平动质量 (kg，含 M3508 定子 + 轮毂轮胎 + 联轴器)。"""
        return self.m_wheel_motor + self.m_wheel_tire

    @property
    def I_wheel(self) -> float:
        """单侧驱动轮实际等效旋转惯量 (kg·m^2，SW 实测旋转件惯量 I_wheel_tire_sw + 折算转子惯量)。"""
        return self.I_wheel_tire_sw + self.m_wheel_rotor_reflected_I

    @property
    def total_mass(self) -> float:
        """整机总质量 (kg)。"""
        return self.M_body + 2.0 * self.m_wheel


DEFAULT_PARAMS = RobotParams()
