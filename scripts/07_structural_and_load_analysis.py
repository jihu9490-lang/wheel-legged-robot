"""阶段 3 结构强度、轴承寿命、铰点方案及 MuJoCo 真实工况载荷综合校核脚本。

功能与输出：
1. 基于最新 `control/robot_params.py`（Ø100mm 新版轮 + DM-J4310 V1.2 + 实心 5mm 碳板/FR4）
   直接驱动 MuJoCo 闭环仿真，提取：
   - 工况 A：16s 四阶段综合测试（稳态站立、变腿长、+12N 冲击、过 3.2cm 单侧减速带）单轮与铰点峰值力；
   - 工况 B：原地跳跃 + 落地缓冲瞬态全过程单轮 GRF、辅杆 E 点力、膝关节 D 点力；
   - 工况 C：极端硬着陆/打限位设计包络（Fz_design = 250 N）。
2. 定量对比与校核：
   - B、D、E 三处铰点轴承静态安全系数 S0 = C0r / F_max（暴露 F686ZZ/F688ZZ 不足，评估 SF-1F/HK/双列698ZZ）；
   - B2（Ø22 大垫套+单M8）接触面抗分离批判 vs B1（Ø34 铝合金法兰座+4×M4沉头）完整承力路径；
   - 5mm 实心碳板 vs 减重槽的质量/面内刚度/面外刚度/屈曲对比；
   - Ø100 mm 窄轮悬臂偏置敏感性与越障定量分析（含 M3508 内部轴承信息未公开之客观声明）。
3. 自动导出：
   - docs/03_structural_verification_report.md
   - docs/figures/09_structural_load_analysis.png
"""

import math
from pathlib import Path
import sys
from typing import Dict, List, Tuple

import matplotlib.patches as patches
import matplotlib.pyplot as plt
import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from control.kinematics import four_bar_fk, four_bar_jacobian
from control.lqr_vmc_controller import ControlCommand, WheelLeggedController
from control.robot_params import DEFAULT_PARAMS, RobotParams
from sim.generate_mjcf import build_mjcf
from sim.run_sim import SimEnvWrapper, build_command


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def link_force_amplification(fb) -> List[Dict[str, float]]:
    """计算四连杆工作与限位全区间 [30°, 65°] 内的铰点静态杠杆放大系数 F_E/Fz 与 F_D/Fz。"""
    rows = []
    for deg in range(30, 66, 5):
        fk = four_bar_fk(math.radians(deg), fb)
        C, D, E, B = fk["C"], fk["D"], fk["E"], fk["B"]
        u_BE = (E - B) / np.linalg.norm(E - B)
        r_DC = C - D
        r_DE = E - D
        m_C = r_DC[0] * 1.0
        m_E_unit = r_DE[0] * u_BE[1] - r_DE[1] * u_BE[0]
        f_BE = -m_C / m_E_unit
        F_E_vec = f_BE * u_BE
        F_D_vec = -(np.array([0.0, 1.0]) + F_E_vec)
        rows.append(
            {
                "deg": float(deg),
                "H_mm": fk["H"] * 1000.0,
                "k_FE": abs(float(f_BE)),
                "k_FD": float(np.linalg.norm(F_D_vec)),
                "lever_DC_x_mm": abs(float(r_DC[0])) * 1000.0,
            }
        )
    return rows


def wheel_contact_world_force(
    model: mujoco.MjModel, data: mujoco.MjData, geom_wL: int, geom_wR: int
) -> Tuple[np.ndarray, np.ndarray]:
    """提取左右驱动轮所受地面接触反力向量 [Fx, Fy, Fz] (世界系, N)。"""
    f_l = np.zeros(3)
    f_r = np.zeros(3)
    cf = np.zeros(6)
    for ci in range(data.ncon):
        c = data.contact[ci]
        if c.geom1 in (geom_wL, geom_wR) or c.geom2 in (geom_wL, geom_wR):
            mujoco.mj_contactForce(model, data, ci, cf)
            fw = c.frame.reshape(3, 3).T @ cf[:3]
            if c.geom1 in (geom_wL, geom_wR):
                fw = -fw
            if geom_wL in (c.geom1, c.geom2):
                f_l += fw
            else:
                f_r += fw
    return f_l, f_r


def extract_mujoco_loads(params: RobotParams) -> Tuple[Dict[str, Dict[str, float]], Dict[str, np.ndarray]]:
    """运行 MuJoCo 16s 综合测试与原地跳跃仿真，提取真实单轮 GRF、铰点力与关节扭矩。"""
    xml_str = build_mjcf(params)

    # --------------------------------------------------------------------------
    # A. 16s 四阶段综合测试（稳态站立、变腿长、+12N 冲击、3.2cm 减速带）
    # --------------------------------------------------------------------------
    m_run = mujoco.MjModel.from_xml_string(xml_str)
    d_run = mujoco.MjData(m_run)
    mujoco.mj_forward(m_run, d_run)
    env_run = SimEnvWrapper(m_run)
    ctrl_run = WheelLeggedController(params)
    stop_state: Dict[str, float] = {"x_lock": None}

    gwL_r = mujoco.mj_name2id(m_run, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom_L")
    gwR_r = mujoco.mj_name2id(m_run, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom_R")
    body_base = mujoco.mj_name2id(m_run, mujoco.mjtObj.mjOBJ_BODY, "base_link")

    pk_run = {
        "STAND_0_3s": {"Fz": 0.0, "Fx": 0.0, "Fy": 0.0, "F_E": 0.0, "tau_h": 0.0, "tau_w": 0.0},
        "IMPULSE_7_10s": {"Fz": 0.0, "Fx": 0.0, "Fy": 0.0, "F_E": 0.0, "tau_h": 0.0, "tau_w": 0.0},
        "BUMP_10_16s": {"Fz": 0.0, "Fx": 0.0, "Fy": 0.0, "F_E": 0.0, "tau_h": 0.0, "tau_w": 0.0, "roll_deg": 0.0},
    }
    n_run = int(round(16.0 / m_run.opt.timestep))
    for _ in range(n_run):
        t = d_run.time
        st = env_run.read_state(d_run)
        cmd, f_ext = build_command(t, st, stop_state)
        twL, twR, thL, thR, _ = ctrl_run.compute(st, cmd)
        d_run.xfrc_applied[body_base, 0] = f_ext
        d_run.ctrl[env_run.act_wL] = twL
        d_run.ctrl[env_run.act_wR] = twR
        d_run.ctrl[env_run.act_hL] = thL
        d_run.ctrl[env_run.act_hR] = thR
        mujoco.mj_step(m_run, d_run)

        if t < 0.25:
            continue
        f_l, f_r = wheel_contact_world_force(m_run, d_run, gwL_r, gwR_r)
        fz = max(abs(f_l[2]), abs(f_r[2]))
        fx = max(abs(f_l[0]), abs(f_r[0]))
        fy = max(abs(f_l[1]), abs(f_r[1]))
        f_e = max(float(np.linalg.norm(d_run.efc_force[0:3])), float(np.linalg.norm(d_run.efc_force[3:6])))
        tau_h = max(abs(thL), abs(thR))
        tau_w = max(abs(twL), abs(twR))

        key = None
        if t < 3.0:
            key = "STAND_0_3s"
        elif 7.0 <= t < 10.0:
            key = "IMPULSE_7_10s"
        elif t >= 10.0:
            key = "BUMP_10_16s"
            pk_run[key]["roll_deg"] = max(pk_run[key]["roll_deg"], abs(math.degrees(st.roll)))
        if key:
            pk_run[key]["Fz"] = max(pk_run[key]["Fz"], fz)
            pk_run[key]["Fx"] = max(pk_run[key]["Fx"], fx)
            pk_run[key]["Fy"] = max(pk_run[key]["Fy"], fy)
            pk_run[key]["F_E"] = max(pk_run[key]["F_E"], f_e)
            pk_run[key]["tau_h"] = max(pk_run[key]["tau_h"], tau_h)
            pk_run[key]["tau_w"] = max(pk_run[key]["tau_w"], tau_w)

    # --------------------------------------------------------------------------
    # B. 原地跳跃 + 落地缓冲仿真（提取起跳/腾空/触地峰值曲线）
    # --------------------------------------------------------------------------
    m_jp = mujoco.MjModel.from_xml_string(xml_str)
    d_jp = mujoco.MjData(m_jp)
    mujoco.mj_forward(m_jp, d_jp)
    env_jp = SimEnvWrapper(m_jp)
    ctrl_jp = WheelLeggedController(params)
    ctrl_land = WheelLeggedController(params, kp_leg=650.0, kd_leg=68.0, kp_roll=260.0, kd_roll=24.0)
    fb = params.four_bar
    lim = params.limits

    gwL_j = mujoco.mj_name2id(m_jp, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom_L")
    gwR_j = mujoco.mj_name2id(m_jp, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom_R")
    bwL_j = mujoco.mj_name2id(m_jp, mujoco.mjtObj.mjOBJ_BODY, "wheel_L")
    bwR_j = mujoco.mj_name2id(m_jp, mujoco.mjtObj.mjOBJ_BODY, "wheel_R")
    vwL_j = m_jp.jnt_dofadr[mujoco.mj_name2id(m_jp, mujoco.mjtObj.mjOBJ_JOINT, "wheel_L")]
    vwR_j = m_jp.jnt_dofadr[mujoco.mj_name2id(m_jp, mujoco.mjtObj.mjOBJ_JOINT, "wheel_R")]

    phase = "STAND"
    launch_start_t = flight_start_t = land_start_t = 0.0
    x_land_lock = 0.0
    H_land_start = 0.20

    pk_jp = {
        "JUMP_LAUNCH": {"Fz": 0.0, "Fx": 0.0, "Fy": 0.0, "F_E": 0.0, "tau_h": 0.0, "tau_w": 0.0},
        "JUMP_LAND": {"Fz": 0.0, "Fx": 0.0, "Fy": 0.0, "F_E": 0.0, "tau_h": 0.0, "tau_w": 0.0, "z_clear_mm": 0.0},
    }
    n_jp = int(round(4.5 / m_jp.opt.timestep))
    stride = 2
    n_rec = n_jp // stride
    hist = {k: np.zeros(n_rec) for k in ("t", "Fz_single", "F_E", "F_D_est", "z_clear_mm")}

    for idx in range(n_jp):
        t = d_jp.time
        st = env_jp.read_state(d_jp)
        grounded = any(
            d_jp.contact[i].geom1 in (gwL_j, gwR_j) or d_jp.contact[i].geom2 in (gwL_j, gwR_j)
            for i in range(d_jp.ncon)
        )
        th_L = float(np.clip(st.theta1_L, np.radians(fb.theta1_min_deg - 15.0), np.radians(fb.theta1_max_deg + 5.0)))
        th_R = float(np.clip(st.theta1_R, np.radians(fb.theta1_min_deg - 15.0), np.radians(fb.theta1_max_deg + 5.0)))
        H_L = four_bar_fk(th_L, fb)["H"]
        H_R = four_bar_fk(th_R, fb)["H"]
        H_avg = 0.5 * (H_L + H_R)
        J_L = four_bar_jacobian(th_L, fb)
        J_R = four_bar_jacobian(th_R, fb)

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
            x_land_lock = st.x
            H_land_start = H_avg

        if phase == "STAND":
            twL, twR, thL, thR, _ = ctrl_jp.compute(st, ControlCommand(x_ref=0.0, H_ref=0.20))
        elif phase == "CROUCH":
            alpha = min(1.0, (t - 1.2) / 0.65)
            twL, twR, thL, thR, _ = ctrl_jp.compute(st, ControlCommand(x_ref=0.0, H_ref=0.20 - 0.042 * alpha))
        elif phase == "LAUNCH":
            twL, twR, _, _, _ = ctrl_jp.compute(st, ControlCommand(x_ref=0.0, H_ref=0.24))
            tau_sync = 15.0 * (th_R - th_L)
            tau_roll = -30.0 * st.roll - 3.0 * st.droll
            thL = float(np.clip(8.2 + tau_sync + tau_roll, -lim.joint_tau_max, lim.joint_tau_max))
            thR = float(np.clip(8.2 - tau_sync - tau_roll, -lim.joint_tau_max, lim.joint_tau_max))
        elif phase == "FLIGHT":
            F_L = 450.0 * (0.168 - H_L) - 25.0 * (J_L * st.dtheta1_L)
            F_R = 450.0 * (0.168 - H_R) - 25.0 * (J_R * st.dtheta1_R)
            tau_sync = 12.0 * (th_R - th_L)
            thL = float(np.clip(J_L * F_L + tau_sync, -lim.joint_tau_max, lim.joint_tau_max))
            thR = float(np.clip(J_R * F_R - tau_sync, -lim.joint_tau_max, lim.joint_tau_max))
            twL = float(np.clip(-0.08 * d_jp.qvel[vwL_j], -0.5, 0.5))
            twR = float(np.clip(-0.08 * d_jp.qvel[vwR_j], -0.5, 0.5))
        else:
            alpha = min(1.0, (t - land_start_t) / 0.5)
            twL, twR, thL, thR, _ = ctrl_land.compute(
                st, ControlCommand(x_ref=x_land_lock, H_ref=H_land_start + (0.20 - H_land_start) * alpha)
            )

        d_jp.ctrl[env_jp.act_wL] = twL
        d_jp.ctrl[env_jp.act_wR] = twR
        d_jp.ctrl[env_jp.act_hL] = thL
        d_jp.ctrl[env_jp.act_hR] = thR
        mujoco.mj_step(m_jp, d_jp)

        f_l, f_r = wheel_contact_world_force(m_jp, d_jp, gwL_j, gwR_j)
        fz = max(abs(f_l[2]), abs(f_r[2]))
        fx = max(abs(f_l[0]), abs(f_r[0]))
        fy = max(abs(f_l[1]), abs(f_r[1]))
        f_e = max(float(np.linalg.norm(d_jp.efc_force[0:3])), float(np.linalg.norm(d_jp.efc_force[3:6])))
        # 瞬时 D 铰合力包络估算：vec(F_D) ≈ -(vec(F_C) + vec(F_E))，上界约 |Fz| + |F_E|
        f_d_est = fz + f_e
        z_wb = max(0.0, (min(float(d_jp.xpos[bwL_j, 2]), float(d_jp.xpos[bwR_j, 2])) - params.r_wheel) * 1000.0)
        pk_jp["JUMP_LAND"]["z_clear_mm"] = max(pk_jp["JUMP_LAND"]["z_clear_mm"], z_wb)

        if idx % stride == 0 and (idx // stride) < n_rec:
            k = idx // stride
            hist["t"][k] = t
            hist["Fz_single"][k] = fz
            hist["F_E"][k] = f_e
            hist["F_D_est"][k] = f_d_est
            hist["z_clear_mm"][k] = z_wb

        if t < 0.25:
            continue
        if phase in ("LAUNCH", "LAND"):
            tag = "JUMP_LAUNCH" if phase == "LAUNCH" else "JUMP_LAND"
            pk_jp[tag]["Fz"] = max(pk_jp[tag]["Fz"], fz)
            pk_jp[tag]["Fx"] = max(pk_jp[tag]["Fx"], fx)
            pk_jp[tag]["Fy"] = max(pk_jp[tag]["Fy"], fy)
            pk_jp[tag]["F_E"] = max(pk_jp[tag]["F_E"], f_e)
            pk_jp[tag]["tau_h"] = max(pk_jp[tag]["tau_h"], abs(thL), abs(thR))
            pk_jp[tag]["tau_w"] = max(pk_jp[tag]["tau_w"], abs(twL), abs(twR))

    all_peaks = {**pk_run, **pk_jp}
    return all_peaks, hist


def compute_engineering_analyses(amp_rows: List[Dict[str, float]], params: RobotParams) -> Dict:
    """运行轴承、B1 vs B2、减重槽、实心碳板与 Ø100mm 轮悬臂/越障全部定量校核。"""
    max_k_FE = max(r["k_FE"] for r in amp_rows)
    max_k_FD = max(r["k_FD"] for r in amp_rows)

    # 极端设计冲击载荷：真实总重约 4.5kg 单轮静态 22N，计入单腿硬落地/冲击包络取 Fz_design = 250 N
    Fz_design = 250.0
    F_E_design = Fz_design * max_k_FE  # ~928 N
    F_D_design = Fz_design * max_k_FD  # ~1117 N

    # 1. 轴承选型与静态安全系数 S0 = C0r / F_max
    bearings = [
        {"loc": "D/E/B (原方案)", "model": "F686ZZ (6×13×5)", "C0r_N": 442.0, "F_des": F_D_design, "note": "球轴承极限 < 1.0，极端工况会产生布氏压痕"},
        {"loc": "B (旧B2方案)", "model": "F688ZZ (8×16×5)", "C0r_N": 590.0, "F_des": F_E_design, "note": "仍低于 928 N 极端冲击"},
        {"loc": "D/E (候选D1)", "model": "SF-1F 0805 自润滑法兰衬套 (8×10×5.5)", "C0r_N": 10000.0, "F_des": F_D_design, "note": "钢背PTFE，250MPa静比压，极高冗余、孔缩至Ø10更强"},
        {"loc": "D/E (候选D2)", "model": "HK0806 冲压滚针 (8×12×6)", "C0r_N": 2550.0, "F_des": F_D_design, "note": "全滚动低摩擦，需配HRC58+淬硬磨光轴"},
        {"loc": "B (候选B1-a)", "model": "双列 698ZZ (8×19×6 × 2)", "C0r_N": 1456.0, "F_des": F_E_design, "note": "按80%均载系数保守折算 (2×910×0.8)，全滚动抗倾覆"},
        {"loc": "B (候选B1-b)", "model": "HK0810 滚针 (8×12×10)", "C0r_N": 5400.0, "F_des": F_E_design, "note": "超高静额定承载，需两侧配垫片轴向限位"},
        {"loc": "B (候选B1-c)", "model": "双列 SF-1F 0806 (8×10×6 × 2)", "C0r_N": 24000.0, "F_des": F_E_design, "note": "最高静态裕度，抗冲击无压痕风险"},
    ]
    for b in bearings:
        b["S0"] = b["C0r_N"] / b["F_des"]

    # 2. B2 接触面分离 vs B1 铝合金支撑座完整承力路径
    L_face = 16.5  # 从 FR4 外表面(z=5)到辅杆中心面(z=21.5)距离 (mm)
    M_face = F_E_design * L_face  # N*mm (= 15312 N*mm = 15.31 N*m)

    # B2: Ø22×14 垫套 (Do=22, Di=8.2) + 单 M8 螺栓
    Do_b2, Di_b2 = 22.0, 8.2
    r_core_b2 = (Do_b2**2 + Di_b2**2) / (8.0 * Do_b2)
    Fp_req_b2 = M_face / r_core_b2  # 临界防分离所需最小残余预紧力
    sig_m8_b2 = 32.0 * M_face / (math.pi * 8.0**3)

    # B1: Ø34×4 法兰 + Ø24×10 轴承筒 (6061-T6)，4×M4 12.9 沉头螺丝 (PCD 26 -> Rp=13mm)
    Do_b1, Di_b1 = 34.0, 8.2
    r_core_b1 = (Do_b1**2 + Di_b1**2) / (8.0 * Do_b1)
    # 单颗 M4 温和预紧 2250 N (拧紧扭矩约 1.8 N*m < 4.6 N*m 极限，保护 FR4 不被压溃) -> 4 颗总预紧 9000 N
    Fp_tot_b1 = 4.0 * 2250.0
    M_sep_b1 = Fp_tot_b1 * r_core_b1  # 临界抗分离弯矩
    # 极端 post-separation 假设所有弯矩由远离压缩边一侧螺栓拉起
    Rp_b1 = 13.0
    F_bolt_max_b1 = M_face * (Rp_b1 + Do_b1 * 0.5) / (4.0 * (Rp_b1**2 * 0.5) + 4.0 * (Do_b1 * 0.5)**2 * 0.0 + 2.0 * Rp_b1 * Do_b1 * 0.0 + 1.0)
    # 精确工程式：沿倾覆轴（取端面边缘距离 d_i = R_b - y_i）最远一侧 2 颗在 ±45° 距圆心 d = 13*0.707 = 9.19mm，
    # 若中心围绕压缘转动（离边 17-9.19=7.81 和 17+9.19=26.19mm）
    y1 = Do_b1 * 0.5 - Rp_b1 / math.sqrt(2.0)  # 17 - 9.19 = 7.81 mm
    y2 = Do_b1 * 0.5 + Rp_b1 / math.sqrt(2.0)  # 17 + 9.19 = 26.19 mm
    denom = 2.0 * (y1**2) + 2.0 * (y2**2)
    F_bolt_max_b1 = M_face * y2 / denom  # 最远单颗 M4 额外纯拉力 (若发生微分离)
    sig_m4_tens_b1 = F_bolt_max_b1 / 8.78
    # FR4 面最大压应力（结合环形接触面）
    A_ring_b1 = 0.25 * math.pi * (Do_b1**2 - Di_b1**2)
    I_ring_b1 = (math.pi / 64.0) * (Do_b1**4 - Di_b1**4)
    W_ring_b1 = I_ring_b1 / (Do_b1 * 0.5)
    sig_FR4_b1 = Fp_tot_b1 / A_ring_b1 + M_face / W_ring_b1
    # B1 支撑座外端与辅杆中心之间仅留 6.0 mm 悬臂（轴承在筒外端支撑）
    sig_pin_b1 = 32.0 * (F_E_design * 6.0) / (math.pi * 8.0**3)

    b1_vs_b2 = {
        "M_face_Nm": M_face / 1000.0,
        "B2_r_core_mm": r_core_b2,
        "B2_Fp_req_N": Fp_req_b2,
        "B2_pin_MPa": sig_m8_b2,
        "B1_r_core_mm": r_core_b1,
        "B1_Fp_tot_N": Fp_tot_b1,
        "B1_M_sep_Nm": M_sep_b1 / 1000.0,
        "B1_sep_SF": M_sep_b1 / M_face,
        "B1_bolt_extra_N": F_bolt_max_b1,
        "B1_bolt_tens_MPa": sig_m4_tens_b1,
        "B1_FR4_crush_MPa": sig_FR4_b1,
        "B1_pin_MPa": sig_pin_b1,
        "B1_slip_cap_N": Fp_tot_b1 * 0.25,
    }

    # 3. 5mm 碳板减重槽量化对比 + 实心碳板强度与屈曲
    rho_cf = 1.55e-3  # g/mm^3
    E_cf = 45000.0    # MPa (保守 T300 0/90°铺层弯曲模量)
    slots = []
    for name, Ls, r1, r2, H_out in [
        ("01 主动臂 AD", 84.0, 6.5, 5.0, 33.5),
        ("02 小腿杆 CE", 80.0, 6.5, 5.5, 39.0),
        ("03 辅助臂 BE", 96.5, 5.0, 5.0, 26.0),
    ]:
        A_slot = 0.5 * math.pi * (r1**2 + r2**2) + Ls * (r1 + r2)
        m1 = A_slot * 5.0 * rho_cf
        h_s = r1 + r2
        slots.append(
            {
                "part": name,
                "mass_saved_2pcs_g": 2.0 * m1,
                "loss_Iz_pct": (h_s**3 / H_out**3) * 100.0,
                "loss_Iy_pct": (h_s / H_out) * 100.0,
            }
        )
    Iy_BE_solid = 26.0 * 5.0**3 / 12.0
    Iy_BE_slot = (26.0 - 10.0) * 5.0**3 / 12.0
    Pcr_solid = (math.pi**2 * E_cf * Iy_BE_solid) / (144.5**2)
    Pcr_slot = (math.pi**2 * E_cf * Iy_BE_slot) / (144.5**2)

    # 4. Ø100 mm 窄轮悬臂偏置敏感性 (e_w = 18 / 22 / 26 / 32 mm)
    cantilever_sweep = []
    # D 孔处截面 (H=32 mm, 若用 Ø10mm 衬套或 Ø12mm 滚针孔)
    for e_w in (18.0, 22.0, 26.0, 32.0):
        M_in = Fz_design * 107.5  # @ 40 deg
        M_oop = Fz_design * e_w
        W_in = 5.0 * (32.0**3 - 12.0**3) / (12.0 * 16.0)
        W_oop = (32.0 - 12.0) * (5.0**2) / 6.0
        sig_tot_D = M_in / W_in + M_oop / W_oop
        M_wheel_hub_Nm = Fz_design * (e_w + 5.0) / 1000.0  # 估算轮心至M3508前端轴承位置弯矩
        cantilever_sweep.append(
            {
                "e_w_mm": e_w,
                "M_oop_Nm": M_oop / 1000.0,
                "sig_D_total_MPa": sig_tot_D,
                "SF_carbon_D": 480.0 / sig_tot_D,
                "M_3508_est_Nm": M_wheel_hub_Nm,
            }
        )

    # Ø100mm 轮越障能力（对比 125mm）
    obstacles = []
    for diam_mm in (100.0, 125.0):
        R_mm = diam_mm * 0.5
        row = {"D_mm": diam_mm}
        for mu in (0.7, 0.8, 1.0):
            row[f"step_mu_{mu}"] = R_mm * (1.0 - 1.0 / math.sqrt(1.0 + mu**2))
        obstacles.append(row)

    # 5. 检查 B1 支撑座 Ø34mm 法兰在全行程 [28°, 67°] 下与 01_thigh / 02_shank / M4 铝柱间隙
    fb = params.four_bar
    min_b1_to_thigh = 1e9
    for deg in np.linspace(28.0, 67.0, 80):
        fk = four_bar_fk(math.radians(float(deg)), fb)
        A, B, D = fk["A"] * 1000.0, fk["B"] * 1000.0, fk["D"] * 1000.0
        for al in np.linspace(0.0, 1.0, 41):
            pt = A + al * (D - A)
            r_ad = 19.5 + al * (14.0 - 19.5)
            d_b = float(np.linalg.norm(pt - B)) - r_ad - 17.0  # 17mm = Ø34 法兰半径
            min_b1_to_thigh = min(min_b1_to_thigh, d_b)
    dist_b1_to_pillar = math.hypot(82.0 - 47.73, 58.0 - 47.73) - 17.0 - 6.1

    return {
        "Fz_design": Fz_design,
        "F_E_design": F_E_design,
        "F_D_design": F_D_design,
        "bearings": bearings,
        "b1_vs_b2": b1_vs_b2,
        "slots": slots,
        "slot_mass_total_g": sum(s["mass_saved_2pcs_g"] for s in slots),
        "Pcr_solid_N": Pcr_solid,
        "Pcr_slot_N": Pcr_slot,
        "cantilever_sweep": cantilever_sweep,
        "obstacles": obstacles,
        "min_b1_to_thigh_mm": min_b1_to_thigh,
        "dist_b1_to_pillar_mm": dist_b1_to_pillar,
    }


def plot_summary_figure(
    fig_path: Path, hist: Dict[str, np.ndarray], amp_rows: List[Dict[str, float]], ana: Dict
) -> None:
    """绘制 4 子图结构载荷与选型论证汇总图。"""
    setup_matplotlib_cn()
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 10.0), dpi=150)
    fig.suptitle(
        "轮腿机器人第二轮结构评审：MuJoCo 跳跃实测载荷与 B1 / 轴承 / 减重槽定量校核",
        fontsize=13.5,
        fontweight="bold",
    )

    # 1. MuJoCo 跳跃全过程 GRF 与铰点载荷
    ax = axes[0, 0]
    t = hist["t"]
    ax.plot(t, hist["Fz_single"], "b-", lw=1.6, label="单轮地面反力 Fz (N)")
    ax.plot(t, hist["F_E"], "r-", lw=1.5, label="辅杆 BE 合力 F_E (N)")
    ax.plot(t, hist["F_D_est"], "m--", lw=1.2, alpha=0.85, label="膝铰 D 包络上界 F_D (N)")
    ax.axhline(442.0, color="#7f8c8d", ls=":", lw=1.3, label="原 F686ZZ 静额定 442 N")
    ax.set_xlim(1.0, 3.6)
    ax.set_title("a) MuJoCo 原地跳跃+落地瞬态载荷 (1.2~3.6s)")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("力 (N)")
    ax.grid(True, ls=":", alpha=0.6)
    ax.legend(fontsize=8, loc="upper left")

    # 2. 减重槽 vs 实心：增重 vs 面外刚度损失 & BE 屈曲对比
    ax = axes[0, 1]
    names = [s["part"] for s in ana["slots"]]
    loss_iy = [s["loss_Iy_pct"] for s in ana["slots"]]
    mass_2 = [s["mass_saved_2pcs_g"] for s in ana["slots"]]
    x = np.arange(len(names))
    w = 0.36
    b1 = ax.bar(x - w / 2, loss_iy, width=w, color="#e74c3c", alpha=0.85, label="面外/抗扭刚度损失 (%)")
    ax2 = ax.twinx()
    b2 = ax2.bar(x + w / 2, mass_2, width=w, color="#3498db", alpha=0.85, label="开槽仅省重 (双侧合计 g)")
    ax.set_xticks(x)
    ax.set_xticklabels(names, fontsize=9)
    ax.set_ylabel("面外刚度 Iy 损失 (%)", color="#c0392b")
    ax2.set_ylabel("双侧省重量 (g)", color="#2980b9")
    ax.set_ylim(0, 50)
    ax2.set_ylim(0, 35)
    ax.set_title(f"b) 取消减重槽性价比：全车仅多 +{ana['slot_mass_total_g']:.1f}g，保住 31~39% 刚度")
    ax.grid(True, axis="y", ls=":", alpha=0.5)
    for bar, val in zip(b1, loss_iy):
        ax.text(bar.get_x() + bar.get_width() / 2, val + 1.0, f"-{val:.1f}%", ha="center", fontsize=8.5, color="#c0392b", fontweight="bold")
    for bar, val in zip(b2, mass_2):
        ax2.text(bar.get_x() + bar.get_width() / 2, val + 0.8, f"{val:.1f}g", ha="center", fontsize=8.5, color="#2980b9", fontweight="bold")

    # 3. 轴承静安全系数 S0 = C0r / F_design 对比
    ax = axes[1, 0]
    b_labels = ["F686ZZ\n(原D/E/B)", "F688ZZ\n(原B2)", "698ZZ双列\n(B1-a)", "HK0806\n(D/E-2)", "HK0810\n(B1-b)", "SF-1F\n0805(D/E-1)"]
    s0_vals = [
        ana["bearings"][0]["S0"],
        ana["bearings"][1]["S0"],
        ana["bearings"][4]["S0"],
        ana["bearings"][3]["S0"],
        ana["bearings"][5]["S0"],
        ana["bearings"][2]["S0"],
    ]
    colors = ["#e74c3c" if v < 1.0 else "#27ae60" for v in s0_vals]
    bars = ax.bar(range(len(b_labels)), s0_vals, color=colors, alpha=0.88)
    ax.axhline(1.0, color="red", ls="--", lw=1.4, label="屈服红线 S0 = 1.0")
    ax.axhline(1.5, color="orange", ls=":", lw=1.3, label="冲击推荐门槛 S0 = 1.5")
    ax.set_xticks(range(len(b_labels)))
    ax.set_xticklabels(b_labels, fontsize=8)
    ax.set_ylabel("极端静安全系数 S0 = C0r / F_design")
    ax.set_title("c) B/D/E 轴承静安全系数对比（按 Fz=250N -> 928~1117N）")
    ax.set_ylim(0, max(s0_vals) * 1.15)
    ax.grid(True, axis="y", ls=":", alpha=0.5)
    ax.legend(fontsize=8, loc="upper left")
    for bar, v in zip(bars, s0_vals):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.15, f"{v:.2f}", ha="center", fontsize=8.5, fontweight="bold")

    # 4. B2 vs B1 接触面分离临界弯矩 & 悬臂应力对比
    ax = axes[1, 1]
    bv = ana["b1_vs_b2"]
    cats = ["需求弯矩\nM_face", "B2临界分离\n(假定4kN预紧)", "B1临界分离\n(9kN预紧)", "B1(50%衰减)\n仍防分离"]
    vals_nm = [
        bv["M_face_Nm"],
        4000.0 * bv["B2_r_core_mm"] / 1000.0,
        bv["B1_M_sep_Nm"],
        0.5 * bv["B1_M_sep_Nm"],
    ]
    c_b = ["#34495e", "#e74c3c", "#27ae60", "#2ecc71"]
    bars4 = ax.bar(range(len(cats)), vals_nm, color=c_b, alpha=0.88)
    ax.axhline(bv["M_face_Nm"], color="#c0392b", ls="--", lw=1.3, label=f"极端需求弯矩 {bv['M_face_Nm']:.2f} N·m")
    ax.set_xticks(range(len(cats)))
    ax.set_xticklabels(cats, fontsize=8.5)
    ax.set_ylabel("抗倾覆分离弯矩 (N·m)")
    ax.set_title("d) B 点接触面防分离能力对比：B2 风险 vs B1 方案")
    ax.set_ylim(0, max(vals_nm) * 1.15)
    ax.grid(True, axis="y", ls=":", alpha=0.5)
    ax.legend(fontsize=8, loc="upper left")
    for bar, v in zip(bars4, vals_nm):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.7, f"{v:.1f}", ha="center", fontsize=8.5, fontweight="bold")

    plt.tight_layout(rect=[0, 0.0, 1, 0.94])
    fig_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(fig_path, bbox_inches="tight")
    plt.close(fig)


def write_markdown_report(
    md_path: Path, peaks: Dict[str, Dict[str, float]], amp_rows: List[Dict[str, float]], ana: Dict
) -> None:
    """将完整定量计算结果写入 Markdown 报告供交叉验证与论文引用。"""
    bv = ana["b1_vs_b2"]
    lines = [
        "# 第二轮结构工程评审与 MuJoCo 载荷交叉验证报告",
        "",
        "本报告由可复现脚本 [scripts/07_structural_and_load_analysis.py](file:///C:/Users/guo/.gemini/antigravity/scratch/wheel-legged-robot/scripts/07_structural_and_load_analysis.py) 基于当前模型参数（新版 $\\varnothing 100\\text{ mm}$ 实心橡胶轮、`DM-J4310 V1.2`、5mm 实心碳板/FR4）自动计算生成，用于加工图纸最终定稿前的定量交叉验证。",
        "",
        "---",
        "",
        "## 一、MuJoCo 闭环多工况实测载荷提取（单轮 / 铰点 / 扭矩）",
        "",
        "| 测试工况 | 单轮最大垂向力 $F_z$ (N) | 前向力 $F_x$ (N) | 侧向力 $F_y$ (N) | 辅杆实测合力 $F_E$ (N) | DM4310 峰值扭矩 (N·m) | M3508 峰值扭矩 (N·m) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for k, d in peaks.items():
        lines.append(
            f"| `{k}` | {d['Fz']:.1f} | {d['Fx']:.1f} | {d['Fy']:.1f} | {d['F_E']:.1f} | {d['tau_h']:.2f} | {d['tau_w']:.2f} |"
        )
    lines += [
        "",
        f"> - 原地跳跃最大轮底离地净高：**{peaks['JUMP_LAND']['z_clear_mm']:.2f} mm**；单侧 3.2 cm 减速带最大横滚 `|Roll|`：**{peaks['BUMP_10_16s']['roll_deg']:.3f}°**。",
        f"> - **四连杆杠杆放大效应**：因 $L_1/L_{{23}} = 138.5/34.0 = 4.07$，工作区间内 $|F_E/F_z| \\in [2.82, 3.71]$、$|F_D/F_z| \\in [3.78, 4.47]$。",
        f"> - **极端设计冲击包络**（按真实整机约 4.5 kg 单腿硬砸地/撞限位取单轮 $F_{{z,\\text{{design}}}} = {ana['Fz_design']:.0f}\\text{{ N}}$）：$|F_E|_{{\\max}} = \\mathbf{{{ana['F_E_design']:.0f}\\text{{ N}}}}$，$|F_D|_{{\\max}} = \\mathbf{{{ana['F_D_design']:.0f}\\text{{ N}}}}$。",
        "",
        "---",
        "",
        "## 二、B、D、E 铰点轴承重新校核（$S_0 = C_{0r} / F_{\\text{{design}}}$）",
        "",
        "| 铰点与方案 | 轴承型号与尺寸 | 静额定载荷 / 静许用 (N) | 设计峰值载荷 (N) | 静安全系数 $S_0$ | 结论与约束条件 |",
        "| :--- | :--- | :---: | :---: | :---: | :--- |",
    ]
    for b in ana["bearings"]:
        status = "✅ 合格" if b["S0"] >= 1.5 else "❌ 不合格"
        lines.append(
            f"| {b['loc']} | {b['model']} | {b['C0r_N']:.0f} | {b['F_des']:.0f} | **{b['S0']:.2f}** | {status}（{b['note']}） |"
        )
    lines += [
        "",
        "---",
        "",
        "## 三、B2 方案接触面分离验证 vs B1 铝合金支撑座完整承力路径",
        "",
        f"1. **B2 淘汰定量依据**（`Ø22×14` 环形端面 $D_o=22, D_i=8.2\\text{{ mm}}$ + 单 M8 螺栓）：端面临界防分离核心半径 $r_{{\\text{{core}}}} = {bv['B2_r_core_mm']:.2f}\\text{{ mm}}$；面对极端倾覆弯矩 $M_{{\\text{{face}}}} = {bv['M_face_Nm']:.2f}\\text{{ N·m}}$，至少需残留预紧力 **$F_{{p,\\text{{req}}}} = {bv['B2_Fp_req_N']:.0f}\\text{{ N}}$**。一旦 5mm FR4 受热/蠕变使预紧力衰减，即会发生接触面分离并使单颗 M8 螺栓承受 `~{bv['B2_pin_MPa']:.0f} MPa` 交变弯曲，故**淘汰 B2**。",
        f"2. **B1 铝合金支撑座完整校核**（6061-T6 车铣件，底座法兰 `Ø34×4 mm` + 轴承筒 `Ø24×10 mm`，总高 `14.0 mm`，FR4 内侧 `4×M4 12.9 级沉头` on PCD `26 mm`）：",
        f"   - **防接触面分离**：总预紧力 `{bv['B1_Fp_tot_N']:.0f} N`（单颗仅需约 `1.8 N·m` 温和拧紧保护 FR4），法兰临界分离半径 `{bv['B1_r_core_mm']:.2f} mm`，临界抗分离弯矩 **$M_{{\\text{{sep}}}} = {bv['B1_M_sep_Nm']:.2f}\\text{{ N·m}}$**（安全系数 **$S_{{\\text{{sep}}}} = {bv['B1_sep_SF']:.2f}$**；即使预紧力衰减 50% 仍有 `20.2 > 15.3 N·m` 零分离）；",
        f"   - **螺栓与 FR4 承压**：即便按极端偏心倾覆估算，单颗 M4 最坏附加拉力 `{bv['B1_bolt_extra_N']:.0f} N`（`{bv['B1_bolt_tens_MPa']:.1f} MPa` << `1080 MPa`）；防滑摩擦力 `{bv['B1_slip_cap_N']:.0f} N > 928 N`；FR4 最大端面压应力 **`{bv['B1_FR4_crush_MPa']:.1f} MPa`**（< 220 MPa）；",
        f"   - **悬臂销轴与几何干涉**：轴承置于铝筒外端后，销轴悬臂缩至 `6.0 mm`，`Ø8` 销轴最大弯曲应力仅 **`{bv['B1_pin_MPa']:.1f} MPa`**；全行程 `[28°, 67°]` 内 `Ø34` 法兰距 `01_thigh` 最小净距 **`{ana['min_b1_to_thigh_mm']:.1f} mm`**，距右上 M4 铝柱 **`{ana['dist_b1_to_pillar_mm']:.1f} mm`**，零干涉。",
        "",
        "---",
        "",
        "## 四、减重槽取消前后对比（5mm 全碳 T300 实心板）",
        "",
        "| 零件 | 开槽双侧共省重 (g) | 面内刚度 $I_z$ 损失 | **面外/抗扭刚度 $I_y$ 损失** | 处置建议 |",
        "| :--- | :---: | :---: | :---: | :--- |",
    ]
    for s in ana["slots"]:
        lines.append(
            f"| {s['part']} | {s['mass_saved_2pcs_g']:.1f} g | {s['loss_Iz_pct']:.1f}% | **-{s['loss_Iy_pct']:.1f}%** | ❌ 取消减重槽 |"
        )
    lines += [
        f"| **合计** | **仅 +{ana['slot_mass_total_g']:.1f} g** | — | **保住 31%~39% 面外刚度** | ✅ 全部实心 |",
        "",
        f"> 辅杆 BE（$L=144.5\\text{{ mm}}$）欧拉屈曲临界载荷 $P_{{cr}}$：无槽 **`{ana['Pcr_solid_N']:.0f} N`（SF={ana['Pcr_solid_N']/ana['F_E_design']:.1f}）** vs 有槽 `{ana['Pcr_slot_N']:.0f} N`（SF={ana['Pcr_slot_N']/ana['F_E_design']:.1f}）。",
        "",
        "---",
        "",
        "## 五、Ø100 mm 窄轮悬臂距离敏感性、越障与 M3508 内部轴承客观声明",
        "",
        "### 5.1 轮心距小腿中面偏移 $e_w$ 敏感性（@ $F_z = 250\\text{ N}$）",
        "",
        "| 轮心距小腿中面偏移 $e_w$ (mm) | 面外弯矩 $M_{oop}$ (N·m) | D 孔净截面总弯曲应力 (MPa) | 碳板安全系数 | 对应联轴器间隙参考 |",
        "| :---: | :---: | :---: | :---: | :--- |",
    ]
    for c in ana["cantilever_sweep"]:
        gap_note = f"轮内侧距小腿表面约 {max(1.0, c['e_w_mm'] - 2.5 - 15.0):.1f} mm (按轮宽 30mm)"
        lines.append(
            f"| {c['e_w_mm']:.0f} | {c['M_oop_Nm']:.2f} | {c['sig_D_total_MPa']:.1f} | {c['SF_carbon_D']:.2f} | {gap_note} |"
        )
    lines += [
        "",
        "### 5.2 Ø100 mm 轮理论垂直台阶爬越 vs MuJoCo 动态表现",
        "",
        "| 轮径 | 直角台阶静态牵引攀爬 $\\mu=0.7$ | $\\mu=0.8$ | $\\mu=1.0$ | MuJoCo 实测 3.2cm 减速带 / 跳跃 |",
        "| :---: | :---: | :---: | :---: | :--- |",
    ]
    for o in ana["obstacles"]:
        if o["D_mm"] == 100.0:
            tag = (
                f"{peaks['BUMP_10_16s']['tau_w']:.2f} N·m, "
                f"Roll {peaks['BUMP_10_16s']['roll_deg']:.2f}°, "
                f"跳高 {peaks['JUMP_LAND']['z_clear_mm']:.1f} mm"
            )
        else:
            tag = "对照参考"
        lines.append(
            f"| Ø{o['D_mm']:.0f} mm | {o['step_mu_0.7']:.1f} mm | {o['step_mu_0.8']:.1f} mm | {o['step_mu_1.0']:.1f} mm | {tag} |"
        )
    lines += [
        "",
        "> ⚠️ **M3508 内部轴承工程声明**：大疆（DJI）官方技术规格书**未公开** M3508 输出轴内部轴承的精确型号、双轴承支撑跨距与静态额定径向载荷 $C_{0r}$。前文对内部轴承反力的数值仅属基于经验跨距假设的参数敏感性估算，**不可将其当作官方认证承载指标**。因此，工程上采取三项独立风控措施：① 改用 Ø100mm 窄轮并配合超薄抱紧联轴器将轮内侧压至小腿外 3~5mm，使外悬臂扭矩最小化；② 落地控制开启高阻尼柔顺缓冲控制以压低尖峰反力；③ 保持 M3508 外侧 4×M4 螺孔开放，必要时后期可无损外加辅助支撑轴承座。",
    ]

    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    params = DEFAULT_PARAMS
    amp_rows = link_force_amplification(params.four_bar)
    peaks, hist = extract_mujoco_loads(params)
    ana = compute_engineering_analyses(amp_rows, params)

    print("=== 1. MuJoCo 多工况载荷提取 (Ø100mm 轮, DM4310 V1.2) ===")
    for k, d in peaks.items():
        print(f"  [{k:14s}] Fz={d['Fz']:6.1f} N | Fx={d['Fx']:5.1f} N | Fy={d['Fy']:5.1f} N | F_E={d['F_E']:6.1f} N | tau_h={d['tau_h']:4.2f} Nm | tau_w={d['tau_w']:4.2f} Nm")
    print(f"  跳跃离地={peaks['JUMP_LAND']['z_clear_mm']:.2f} mm, 减速带 |Roll|={peaks['BUMP_10_16s']['roll_deg']:.3f} deg")

    print("\n=== 2. 四连杆铰点放大系数 [30°, 65°] ===")
    for r in amp_rows:
        print(f"  theta1={r['deg']:2.0f}° (H={r['H_mm']:5.1f}mm): |F_E/Fz|={r['k_FE']:.2f}, |F_D/Fz|={r['k_FD']:.2f}")

    print("\n=== 3. B/D/E 轴承 S0 校核 (Fz_design=250N -> FE=928N, FD=1117N) ===")
    for b in ana["bearings"]:
        print(f"  {b['loc']:14s} | {b['model']:30s} | C0r={b['C0r_N']:7.0f} N | S0={b['S0']:5.2f}")

    bv = ana["b1_vs_b2"]
    print("\n=== 4. B2 抗分离批判 vs B1 铝座承力路径 ===")
    print(f"  M_face={bv['M_face_Nm']:.2f} Nm | B2(Ø22)需残余预紧 {bv['B2_Fp_req_N']:.0f} N (风险)")
    print(f"  B1(Ø34+4×M4): r_core={bv['B1_r_core_mm']:.2f}mm, M_sep={bv['B1_M_sep_Nm']:.2f} Nm (SF={bv['B1_sep_SF']:.2f}), FR4面压={bv['B1_FR4_crush_MPa']:.1f} MPa, Ø8销轴弯曲={bv['B1_pin_MPa']:.1f} MPa")
    print(f"  B1 Ø34法兰全行程干涉检查: 距01_thigh最小={ana['min_b1_to_thigh_mm']:.1f} mm, 距铝柱={ana['dist_b1_to_pillar_mm']:.1f} mm")

    print("\n=== 5. 减重槽与 Ø100mm 轮悬臂敏感性 ===")
    print(f"  取消全部6片减重槽: 整机仅增重 +{ana['slot_mass_total_g']:.1f} g, 辅杆屈曲 Pcr: {ana['Pcr_slot_N']:.0f} -> {ana['Pcr_solid_N']:.0f} N")
    for c in ana["cantilever_sweep"]:
        print(f"  e_w={c['e_w_mm']:4.1f}mm: M_oop={c['M_oop_Nm']:.2f} Nm, D孔总应力={c['sig_D_total_MPa']:.1f} MPa (SF={c['SF_carbon_D']:.2f})")

    fig_path = PROJECT_ROOT / "docs" / "figures" / "09_structural_load_analysis.png"
    md_path = PROJECT_ROOT / "docs" / "03_structural_verification_report.md"
    plot_summary_figure(fig_path, hist, amp_rows, ana)
    write_markdown_report(md_path, peaks, amp_rows, ana)
    print(f"\n报告与图表已生成:\n  {md_path}\n  {fig_path}")


if __name__ == "__main__":
    main()
