"""MuJoCo 四连杆双足轮腿机器人 MJCF 模型生成器。

根据 control/robot_params.py 与 control/kinematics.py 在初始工作角
theta1_init_deg = 48.0 deg 下精确计算各铰点坐标，生成零初始闭环误差的
sim/wheel_legged.xml 文件。
"""

import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.kinematics import four_bar_fk
from control.robot_params import DEFAULT_PARAMS, RobotParams

THETA1_INIT_DEG = 48.0


def build_mjcf(params: RobotParams = DEFAULT_PARAMS, theta1_init_deg: float = THETA1_INIT_DEG) -> str:
    """生成带闭环约束与单侧减速带测试地形的 MJCF XML 字符串。"""
    fb = params.four_bar
    lim = params.limits
    fk0 = four_bar_fk(math.radians(theta1_init_deg), fb)

    Bx, Bz = float(fk0["B"][0]), float(fk0["B"][1])
    Dx, Dz = float(fk0["D"][0]), float(fk0["D"][1])
    Ex, Ez = float(fk0["E"][0]), float(fk0["E"][1])
    Cx, Cz = float(fk0["C"][0]), float(fk0["C"][1])
    H0 = float(fk0["H"])

    # 相对向量（用于子刚体局部坐标）
    de_x, de_z = Ex - Dx, Ez - Dz
    dc_x, dc_z = Cx - Dx, Cz - Dz
    be_x, be_z = Ex - Bx, Ez - Bz

    # 质量分配：base_link + 2*(thigh + shank + aux) == M_body
    m_thigh = 0.04
    m_shank = 0.05
    m_aux = 0.03
    m_base = params.M_body - 2.0 * (m_thigh + m_shank + m_aux)

    # 精确配平 base_link 质心 X/Z 坐标，使整机组合质心严格对准轮心 Cx 正上方及 SW 实测 z_com_offset
    x_com_thigh = 0.5 * Dx
    x_com_shank = Dx + 0.5 * (de_x + dc_x)
    x_com_aux = Bx + 0.5 * be_x
    x_base_com = (
        params.M_body * Cx
        - 2.0 * (m_thigh * x_com_thigh + m_shank * x_com_shank + m_aux * x_com_aux)
    ) / m_base

    z_com_thigh = 0.5 * Dz
    z_com_shank = Dz + 0.5 * (de_z + dc_z)
    z_com_aux = Bz + 0.5 * be_z
    z_base_com = (
        params.M_body * params.z_com_offset
        - 2.0 * (m_thigh * z_com_thigh + m_shank * z_com_shank + m_aux * z_com_aux)
    ) / m_base

    # 轮距与连杆平面位置
    y_wheel = 0.5 * params.D_track      # 0.140 m
    y_leg = y_wheel - 0.025             # 0.115 m
    dy_wheel = y_wheel - y_leg          # 0.025 m

    # 初始底座 Z 高度（轮底刚好接触地面 z=0）
    z_base_init = H0 + params.r_wheel + 0.0005

    # 单侧弧形减速带参数：半径 0.80 m 圆柱横向埋入地下，露出顶部 0.032 m
    bump_r = 0.80
    bump_h = 0.032
    bump_z = -(bump_r - bump_h)

    def leg_bodies(side: str, sign: float) -> str:
        yl = sign * y_leg
        yw_off = sign * dy_wheel
        y_motor_vis = sign * (y_leg - 0.025)
        y_side_plate = sign * (y_leg - 0.010)
        y_flange = sign * (y_leg - 0.005)
        y_m3508_vis = sign * (dy_wheel - 0.042)
        rgba_leg = "0.22 0.55 0.85 1" if side == "L" else "0.85 0.45 0.20 1"
        return f"""
      <!-- ==================== {side} 侧四连杆腿部 ==================== -->
      <!-- 机身侧板（完全包覆 DM-J4310 电机本体并连接辅助关节 B）与输出轴法兰 -->
      <geom name="side_plate_{side}" type="box" pos="0.012 {y_side_plate:.6f} 0.016" size="0.088 0.004 0.052"
            contype="0" conaffinity="0" rgba="0.18 0.20 0.24 1"/>
      <geom name="dm4310_vis_{side}" type="cylinder" pos="0 {y_motor_vis:.6f} 0" euler="1.5707963 0 0"
            size="0.031 0.016" contype="0" conaffinity="0" rgba="0.12 0.12 0.15 1"/>
      <geom name="dm4310_flange_{side}" type="cylinder" pos="0 {y_flange:.6f} 0" euler="1.5707963 0 0"
            size="0.016 0.006" contype="0" conaffinity="0" rgba="0.72 0.74 0.78 1"/>
      <geom name="aux_pivot_{side}" type="cylinder" pos="{Bx:.6f} {y_flange:.6f} {Bz:.6f}" euler="1.5707963 0 0"
            size="0.011 0.006" contype="0" conaffinity="0" rgba="0.72 0.74 0.78 1"/>

      <body name="thigh_{side}" pos="0 {yl:.6f} 0">
        <joint name="hip_{side}" type="hinge" axis="0 1 0" damping="0.05" range="-0.60 0.60"/>
        <inertial pos="{0.5 * Dx:.6f} 0 {0.5 * Dz:.6f}" mass="{m_thigh:.4f}" diaginertia="1.2e-4 1.2e-4 1.2e-4"/>
        <geom name="thigh_geom_{side}" type="capsule" fromto="0 0 0 {Dx:.6f} 0 {Dz:.6f}"
              size="0.009" contype="0" conaffinity="0" rgba="{rgba_leg}"/>

        <body name="shank_{side}" pos="{Dx:.6f} 0 {Dz:.6f}">
          <joint name="knee_{side}" type="hinge" axis="0 1 0" damping="0.05"/>
          <inertial pos="{0.5 * (de_x + dc_x):.6f} 0 {0.5 * (de_z + dc_z):.6f}" mass="{m_shank:.4f}"
                    diaginertia="2.0e-4 2.0e-4 2.0e-4"/>
          <geom name="shank_geom_{side}" type="capsule"
                fromto="{dc_x:.6f} 0 {dc_z:.6f} {de_x:.6f} 0 {de_z:.6f}"
                size="0.009" contype="0" conaffinity="0" rgba="{rgba_leg}"/>
          <geom name="m3508_vis_{side}" type="cylinder"
                pos="{dc_x:.6f} {y_m3508_vis:.6f} {dc_z:.6f}" euler="1.5707963 0 0"
                size="0.028 0.032" contype="0" conaffinity="0" rgba="0.25 0.25 0.28 1"/>
          <site name="e_shank_{side}" pos="{de_x:.6f} 0 {de_z:.6f}" size="0.007" rgba="0.1 0.9 0.1 1"/>

          <body name="wheel_{side}" pos="{dc_x:.6f} {yw_off:.6f} {dc_z:.6f}">
            <joint name="wheel_{side}" type="hinge" axis="0 1 0" damping="0.01"/>
            <inertial pos="0 0 0" mass="{params.m_wheel:.4f}"
                      diaginertia="{0.6 * params.I_wheel:.6f} {params.I_wheel:.6f} {0.6 * params.I_wheel:.6f}"/>
            <geom name="wheel_geom_{side}" type="cylinder" euler="1.5707963 0 0"
                  size="{params.r_wheel:.6f} 0.018" contype="1" conaffinity="1"
                  friction="1.2 0.005 0.0001" rgba="0.16 0.16 0.18 1"/>
            <geom name="wheel_spoke1_{side}" type="box" size="{0.76 * params.r_wheel:.4f} 0.020 0.005"
                  contype="0" conaffinity="0" rgba="0.90 0.78 0.20 1"/>
            <geom name="wheel_spoke2_{side}" type="box" size="0.005 0.020 {0.76 * params.r_wheel:.4f}"
                  contype="0" conaffinity="0" rgba="0.90 0.78 0.20 1"/>
          </body>
        </body>
      </body>

      <body name="aux_{side}" pos="{Bx:.6f} {yl:.6f} {Bz:.6f}">
        <joint name="aux_{side}" type="hinge" axis="0 1 0" damping="0.05"/>
        <inertial pos="{0.5 * be_x:.6f} 0 {0.5 * be_z:.6f}" mass="{m_aux:.4f}" diaginertia="1.0e-4 1.0e-4 1.0e-4"/>
        <geom name="aux_geom_{side}" type="capsule" fromto="0 0 0 {be_x:.6f} 0 {be_z:.6f}"
              size="0.008" contype="0" conaffinity="0" rgba="0.65 0.65 0.70 1"/>
        <site name="e_aux_{side}" pos="{be_x:.6f} 0 {be_z:.6f}" size="0.007" rgba="0.9 0.1 0.1 1"/>
      </body>"""

    xml = f"""<mujoco model="wheel_legged_robot">
  <compiler angle="radian" coordinate="local" inertiafromgeom="false"/>
  <option timestep="0.001" gravity="0 0 -{params.g:.2f}" integrator="RK4"/>

  <visual>
    <global offwidth="1280" offheight="720"/>
    <rgba haze="0.15 0.25 0.35 1"/>
  </visual>

  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.86 0.88 0.90" rgb2="0.72 0.75 0.78"
             width="512" height="512"/>
    <material name="grid_mat" texture="grid" texrepeat="15 15" texuniform="true" reflectance="0.1"/>
  </asset>

  <worldbody>
    <light pos="0 -1.5 3.0" dir="0 0.4 -1" diffuse="0.9 0.9 0.9" specular="0.3 0.3 0.3"/>
    <geom name="floor" type="plane" size="15 15 0.1" material="grid_mat"
          contype="1" conaffinity="1" friction="1.2 0.005 0.0001"/>

    <!-- 单侧弧形减速带（仅放置在左轮前进轨迹 x=1.6m, y=+0.15m，高 3.2cm） -->
    <geom name="left_speed_bump" type="cylinder" pos="1.60 0.15 {bump_z:.6f}" euler="1.5707963 0 0"
          size="{bump_r:.4f} 0.10" contype="1" conaffinity="1" friction="1.2 0.005 0.0001"
          rgba="0.90 0.35 0.15 1"/>

    <body name="base_link" pos="0 0 {z_base_init:.6f}">
      <freejoint name="root"/>
      <inertial pos="{x_base_com:.6f} 0 {z_base_com:.6f}" mass="{m_base:.4f}"
                diaginertia="{params.Jx:.5f} {params.Jp:.5f} {params.Jy:.5f}"/>
      <!-- 3D 打印机身外壳（下包覆结构，完全容纳 DM4310 与辅助关节支座）与电池/主控装饰 -->
      <geom name="chassis_box" type="box" pos="0.012 0 0.016" size="0.088 0.101 0.052"
            contype="2" conaffinity="1" rgba="0.24 0.27 0.32 0.94"/>
      <geom name="battery_box" type="box" pos="0.068 0 0.018" size="0.030 0.065 0.025"
            contype="0" conaffinity="0" rgba="0.12 0.12 0.14 1"/>
      <geom name="dm_board" type="box" pos="0.008 0 0.072" size="0.042 0.032 0.004"
            contype="0" conaffinity="0" rgba="0.10 0.45 0.85 1"/>
      <site name="imu_site" pos="0 0 0.072" size="0.008" rgba="0 1 0 1"/>
{leg_bodies("L", 1.0)}
{leg_bodies("R", -1.0)}
    </body>
  </worldbody>

  <equality>
    <connect name="loop_L" site1="e_shank_L" site2="e_aux_L" solref="0.002 1" solimp="0.95 0.99 0.001"/>
    <connect name="loop_R" site1="e_shank_R" site2="e_aux_R" solref="0.002 1" solimp="0.95 0.99 0.001"/>
  </equality>

  <actuator>
    <motor name="wheel_L_motor" joint="wheel_L" gear="1" ctrllimited="true"
           ctrlrange="-{lim.wheel_tau_max:.2f} {lim.wheel_tau_max:.2f}"/>
    <motor name="wheel_R_motor" joint="wheel_R" gear="1" ctrllimited="true"
           ctrlrange="-{lim.wheel_tau_max:.2f} {lim.wheel_tau_max:.2f}"/>
    <motor name="hip_L_motor" joint="hip_L" gear="1" ctrllimited="true"
           ctrlrange="-{lim.joint_tau_max:.2f} {lim.joint_tau_max:.2f}"/>
    <motor name="hip_R_motor" joint="hip_R" gear="1" ctrllimited="true"
           ctrlrange="-{lim.joint_tau_max:.2f} {lim.joint_tau_max:.2f}"/>
  </actuator>
</mujoco>
"""
    return xml


def main() -> None:
    out_path = PROJECT_ROOT / "sim" / "wheel_legged.xml"
    xml_str = build_mjcf()
    out_path.write_text(xml_str, encoding="utf-8")
    print(f"MJCF 模型已生成: {out_path} (theta1_init = {THETA1_INIT_DEG} deg)")


if __name__ == "__main__":
    main()
