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

    # 达妙 DM-J4310 (10:1 行星减速)
    joint_tau_rated: float = 3.0    # 额定持续力矩 (N·m)
    joint_tau_max: float = 9.0      # 峰值爆发力矩 (N·m)

    # 大疆 M3508 + C620 电调 (19:1 行星减速)
    # 注：C620 电流指令 [-16384, 16384] 对应相电流 [-20A, 20A]，
    # 电机侧转矩常数约 0.3 N·m/A，输出轴侧受减速比 19:1 及传动效率影响。
    wheel_tau_rated: float = 3.0    # 轮端持续力矩 (N·m)
    wheel_tau_max: float = 4.5      # 轮端峰值力矩 (N·m)
    m3508_kt_motor: float = 0.3 / 19.2  # 电机本体力矩常数近似值 (N·m/A，仅供参考)
    m3508_gear_ratio: float = 3591.0 / 187.0  # 官方精确减速比 ≈ 19.2032
    c620_current_limit_a: float = 20.0
    c620_cmd_limit: int = 16384


@dataclass(frozen=True)
class RobotParams:
    """整机动力学参数（当前为基于物料清单的合理预估值）。"""

    # 质量参数 (kg)
    # 上层机身（3D打印外壳 + 6S电池 + 达妙开发板 + 2*DM4310 + 大部分连杆等效）
    M_body: float = 2.60
    # 单侧驱动轮及末端（M3508 0.365kg + 轮毂轮胎 0.25kg + 法兰紧固件 0.085kg）
    m_wheel: float = 0.70

    # 几何尺寸 (m)
    r_wheel: float = 0.065   # 驱动轮半径（直径 130mm 实心橡胶轮）
    D_track: float = 0.280   # 左右驱动轮中心距（适配 M3508 内伸布置）

    # 转动惯量预估 (kg·m^2)
    Jp: float = 0.025        # 机体绕俯仰轴 (Pitch) 转动惯量
    Jy: float = 0.035        # 整机绕航向轴 (Yaw) 转动惯量
    Jx: float = 0.030        # 机体绕横滚轴 (Roll) 转动惯量

    # 重力加速度 (m/s^2)
    g: float = 9.81

    # 子参数对象
    four_bar: FourBarParams = FourBarParams()
    limits: ActuatorLimits = ActuatorLimits()

    @property
    def I_wheel(self) -> float:
        """单侧驱动轮绕轮轴转动惯量 (kg·m^2)，按均质圆盘近似 0.5*m*r^2。"""
        return 0.5 * self.m_wheel * (self.r_wheel ** 2)

    @property
    def total_mass(self) -> float:
        """整机总质量 (kg)。"""
        return self.M_body + 2.0 * self.m_wheel


DEFAULT_PARAMS = RobotParams()
