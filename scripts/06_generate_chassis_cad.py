"""阶段 3 参数化 3D 打印机身箱体 CAD (.step / .stl) 与工程校验图生成器（左右敞开轻量化中框版）。

坐标系严格对齐 `cad/dxf/04_chassis_side_plate.dxf`（单位：mm）：
- X 轴（前后，+X 向前，-X 向后）：[-85.0, +95.0]，总长 180.0 mm
- Y 轴（上下，+Y 向上，-Y 向下）：[-40.0, +72.0]，总高 112.0 mm
- Z 轴（左右，关于 Z=0 对称）：   [-90.0, +90.0]，总宽 180.0 mm（左右直接由 5mm FR4 玻纤板封口）

核心设计特点：
1. 左右两侧彻底敞开：不重复画 4mm 塑料侧壁，直接依靠两块 5mm FR4 侧板与 4 根贯通 M4 铝柱对锁成刚性箱体，大幅减重且 DM-J4310 与 B 点螺母天然零遮挡；
2. 4 根 Ø8.2mm 铝柱导向管全宽贯通（[-90, +90]），精准匹配 Ø8mm 外径铝柱/铝管（配 M4×195mm 长螺杆或双段铝柱），并与底板、前后壁及顶部防滚横梁融为一体；
3. 下层中央电池仓（净宽 70×净长 78mm，适配亿纬 6S 5000mAh 75×66×44mm），前后抽拉窗高 47.5mm（位于下铝柱上方，上提 18.5mm 即可从窗口顺滑抽出，日常被 18mm 下门槛锁紧）；
4. 纵向电池承重隔板带理线与减重拱窗，兼作上层平台无悬空支撑；
5. 上层平台含 CtrBoard-H7 的 4×M2 凸台（36×36mm 孔距）与左右双 C620 卡槽（净宽 51mm > 47.6mm）。
"""

from pathlib import Path
import struct
from typing import Dict, List, Tuple

import gmsh
import matplotlib.patches as patches
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]

# ==============================================================================
# 核心结构与外购件几何参数（单位：mm）
# ==============================================================================
X_MIN, X_MAX = -85.0, 95.0     # 长度 180.0 mm
Y_MIN, Y_MAX = -40.0, 72.0     # 高度 112.0 mm
Z_HALF = 90.0                  # 总宽 180.0 mm ([-90, +90])
CORNER_R = 12.0                # 与 04_chassis_side_plate.dxf 一致的四角圆角

WALL_FB = 4.0                  # 前后壁厚
FLOOR_THICK = 5.0              # 底板厚
DECK_Y0, DECK_Y1 = 32.0, 36.0  # 上层电子平台 Y 区间（距 DM4310 顶部 +28.5 留 3.5 mm 间隙）

# 4 根贯通 M4 铝合金对锁柱坐标（严格对齐 04_chassis_side_plate.dxf）
PILLARS_XY: List[Tuple[float, float]] = [
    (-72.0, -26.0),
    (-72.0, 58.0),
    (82.0, -26.0),
    (82.0, 58.0),
]
PILLAR_HOLE_R = 4.1   # Ø8.2 mm 通孔（精准匹配 Ø8 mm 外径铝柱/铝管）
PILLAR_BOSS_R = 8.5   # 导向柱外半径

# 关节铰点参数（外围尺寸用于间隙断言与图纸校验）
DM4310_OUTER_R = 28.5          # Ø57.0 mm
DM4310_DEPTH_Z = 46.0          # DM-J4310 V1.2 官方高 46.0mm，由 FR4 内面 (|Z|=90) 向内伸入 -> 后端在 |Z|=44.0
B_XY = (47.7297, 47.7297)      # 辅助关节 B=(67.5*cos45°, 67.5*sin45°)
B_SOCKET_R = 7.0               # 套筒/螺母外包络半径

# 电池仓（适配亿纬 6S 5000mAh: 75 × 66 × 44 mm）
BAT_LEN, BAT_WID, BAT_H = 75.0, 66.0, 44.0
BAT_INNER_HALF_Z = 35.0        # 净宽 70.0 mm (> 66 mm)
BAT_WALL_THICK = 4.0           # 纵向隔板位于 |Z| ∈ [35.0, 39.0]
BAT_X0, BAT_X1 = -45.0, 33.0   # 前后挡坎内距 78.0 mm (> 75 mm)
BAT_WIN_Z_HALF = 34.0          # 前后电池抽拉窗半宽 (总宽 68.0 mm > 66 mm)
BAT_WIN_Y0, BAT_WIN_Y1 = -16.5, 31.0  # 抽拉窗高 47.5 mm (> 44 mm)，且底边高于下铝柱管顶 -17.5

# 达妙 CtrBoard-H7 主控（56 × 40 mm，4×M2 孔距 36 × 36 mm）
MCU_HOLES_XZ: List[Tuple[float, float]] = [
    (-10.2, -18.0),
    (-10.2, 18.0),
    (25.8, -18.0),
    (25.8, 18.0),
]

# 大疆 C620 电调（53.8 × 47.6 × 37.4 mm）
C620_X0, C620_X1 = -58.0, -4.2   # 长 53.8 mm（距后上铝柱外缘 -63.5 留 5.5 mm）
C620_WID_Z = 47.6
C620_H_Y = 37.4


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def verify_clearances() -> Dict[str, float]:
    """数值核算并断言 7 项核心三维间隙全部 > 0 mm，确保零干涉与可拆装性。"""
    clearances = {
        "1. DM4310 顶至上层平台底 (mm)": DECK_Y0 - DM4310_OUTER_R,
        "2. DM4310 底至箱体底板顶 (mm)": (-DM4310_OUTER_R) - (Y_MIN + FLOOR_THICK),
        "3. DM4310 后端至电池限位框/加强筋外壁 (mm)": (Z_HALF - DM4310_DEPTH_Z) - (BAT_INNER_HALF_Z + BAT_WALL_THICK),
        "4a. 电池仓与抽拉通道净宽余量 (mm)": 2.0 * BAT_INNER_HALF_Z - BAT_WID,
        "4b. 电池仓净长余量 (mm)": (BAT_X1 - BAT_X0) - BAT_LEN,
        "5a. 电池抽拉窗净高余量 (mm)": (BAT_WIN_Y1 - BAT_WIN_Y0) - BAT_H,
        "5b. 电池抽拉窗下沿至下铝柱管顶 (mm)": BAT_WIN_Y0 - (-26.0 + PILLAR_BOSS_R),
        "6. B 点套筒下沿至上层平台顶 (mm)": (B_XY[1] - B_SOCKET_R) - DECK_Y1,
        "7a. C620 侧槽净宽余量 (mm)": (Z_HALF - (BAT_INNER_HALF_Z + BAT_WALL_THICK)) - C620_WID_Z,
        "7b. C620 后缘至后上铝柱外缘 (mm)": C620_X0 - (-72.0 + PILLAR_BOSS_R),
        "8a. B1 内侧背板避让槽至 C620 前缘 (mm)": 28.0 - C620_X1,
        "8b. B1 304背板(Ø34)与避让槽内沿余量 (mm)": (Z_HALF - 80.0) - 7.0,
    }
    print("=== 7 项关键三维装配间隙校验 ===")
    for name, val in clearances.items():
        print(f"  {name}: {val:.2f} mm")
        if val <= 0.0:
            raise AssertionError(f"干涉警告！{name} = {val:.2f} mm <= 0")
    return clearances


def make_rounded_rect_prism(
    xmin: float, xmax: float, ymin: float, ymax: float, zmin: float, zmax: float, r: float
) -> List[Tuple[int, int]]:
    """沿 Z 轴拉伸生成 XY 面倒圆角的棱柱体（零拓扑隐患）。"""
    occ = gmsh.model.occ
    p1 = occ.addPoint(xmin + r, ymin, zmin)
    p2 = occ.addPoint(xmax - r, ymin, zmin)
    p3 = occ.addPoint(xmax, ymin + r, zmin)
    p4 = occ.addPoint(xmax, ymax - r, zmin)
    p5 = occ.addPoint(xmax - r, ymax, zmin)
    p6 = occ.addPoint(xmin + r, ymax, zmin)
    p7 = occ.addPoint(xmin, ymax - r, zmin)
    p8 = occ.addPoint(xmin, ymin + r, zmin)

    c_bl = occ.addPoint(xmin + r, ymin + r, zmin)
    c_br = occ.addPoint(xmax - r, ymin + r, zmin)
    c_tr = occ.addPoint(xmax - r, ymax - r, zmin)
    c_tl = occ.addPoint(xmin + r, ymax - r, zmin)

    edges = [
        occ.addLine(p1, p2),
        occ.addCircleArc(p2, c_br, p3),
        occ.addLine(p3, p4),
        occ.addCircleArc(p4, c_tr, p5),
        occ.addLine(p5, p6),
        occ.addCircleArc(p6, c_tl, p7),
        occ.addLine(p7, p8),
        occ.addCircleArc(p8, c_bl, p1),
    ]
    wire = occ.addCurveLoop(edges)
    surf = occ.addPlaneSurface([wire])
    ext = occ.extrude([(2, surf)], 0.0, 0.0, zmax - zmin)
    return [item for item in ext if item[0] == 3]


def add_box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> Tuple[int, int]:
    """创建轴对齐长方体并返回 dimTag (3, tag)。"""
    tag = gmsh.model.occ.addBox(x0, y0, z0, x1 - x0, y1 - y0, z1 - z0)
    return (3, tag)


def add_cyl_z(cx: float, cy: float, z0: float, z1: float, r: float) -> Tuple[int, int]:
    """创建沿 Z 轴方向的圆柱体。"""
    tag = gmsh.model.occ.addCylinder(cx, cy, z0, 0.0, 0.0, z1 - z0, r)
    return (3, tag)


def add_cyl_y(cx: float, cz: float, y0: float, y1: float, r: float) -> Tuple[int, int]:
    """创建沿 Y 轴方向的圆柱体。"""
    tag = gmsh.model.occ.addCylinder(cx, y0, cz, 0.0, y1 - y0, 0.0, r)
    return (3, tag)


def build_chassis_brep(step_path: Path, stl_path: Path) -> Tuple[float, np.ndarray]:
    """利用 OpenCASCADE 构建单一连通、左右敞开的 3D 打印机身中框并导出 STEP/STL。"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 1)
    gmsh.model.add("wheel_legged_chassis_open_frame")
    occ = gmsh.model.occ

    # --------------------------------------------------------------------------
    # 1. 外框底板 + 前后端壁 + 前后顶部防滚横梁（左右 Z ∈ [-90, +90] 完全敞开！）
    # --------------------------------------------------------------------------
    body = make_rounded_rect_prism(X_MIN, X_MAX, Y_MIN, Y_MAX, -Z_HALF, Z_HALF, CORNER_R)

    # 挖空主内腔且左右两侧切穿（Z 超过 ±Z_HALF），彻底删除多余的 4mm 塑料侧壁
    cavities = [
        add_box(-66.0, 76.0, Y_MIN + FLOOR_THICK, Y_MAX + 5.0, -(Z_HALF + 2.0), Z_HALF + 2.0),
        add_box(X_MIN + WALL_FB, X_MAX - WALL_FB, Y_MIN + FLOOR_THICK, 66.0, -(Z_HALF + 2.0), Z_HALF + 2.0),
    ]
    body, _ = occ.cut(body, cavities)

    # --------------------------------------------------------------------------
    # 2. 合并内部承力骨架与分层安装平台
    # --------------------------------------------------------------------------
    additions: List[Tuple[int, int]] = []

    # 2.1 4 根贯通 M4 铝柱导向管 + 与底板/端壁无缝衔接支座（无 0.5mm 细缝）
    for px, py in PILLARS_XY:
        additions.append(add_cyl_z(px, py, -Z_HALF, Z_HALF, PILLAR_BOSS_R))
    # 下柱支座向下延伸至底板、向外延伸至前后壁
    additions.append(add_box(X_MIN + WALL_FB - 0.5, -72.0 + PILLAR_BOSS_R, Y_MIN + FLOOR_THICK - 0.5, -26.0, -Z_HALF, Z_HALF))
    additions.append(add_box(82.0 - PILLAR_BOSS_R, X_MAX - WALL_FB + 0.5, Y_MIN + FLOOR_THICK - 0.5, -26.0, -Z_HALF, Z_HALF))
    # 上柱外侧与前后壁衔接加强肋（保持严格在 R12 外圆角之内）
    additions.append(add_box(X_MIN + WALL_FB - 0.5, -72.0, 58.0 - PILLAR_BOSS_R, 66.5, -Z_HALF, Z_HALF))
    additions.append(add_box(82.0, X_MAX - WALL_FB + 0.5, 58.0 - PILLAR_BOSS_R, 66.5, -Z_HALF, Z_HALF))

    # 2.2 底部 12mm 低矮电池左右限位卡框 + 上层平台底部 8mm 纵向加强筋（彻底打通下层空间）
    for sign in (-1.0, 1.0):
        z_in = sign * BAT_INNER_HALF_Z
        z_out = sign * (BAT_INNER_HALF_Z + BAT_WALL_THICK)
        z_lo, z_hi = min(z_in, z_out), max(z_in, z_out)
        # 底部 12mm 低限位挡边（与前后挡坎围成闭合电池底座，防止电池侧滑撞电机）
        additions.append(
            add_box(BAT_X0 - 4.0, BAT_X1 + 4.0, Y_MIN + FLOOR_THICK - 0.5, Y_MIN + FLOOR_THICK + 12.0, z_lo, z_hi)
        )
        # 上层平台底面 8mm 高纵向加强筋（大幅提高抗弯刚度且保持 |Z|>=35 不阻挡电池上提抽拉）
        additions.append(
            add_box(X_MIN + WALL_FB - 0.5, X_MAX - WALL_FB + 0.5, DECK_Y0 - 8.0, DECK_Y0 + 0.5, z_lo, z_hi)
        )

    # 2.3 电池前后防窜动挡坎（高 10mm，净长 78mm > 75mm，中间留 24mm 线束槽）
    for bx0, bx1 in [(BAT_X0 - 4.0, BAT_X0), (BAT_X1, BAT_X1 + 4.0)]:
        additions.append(add_box(bx0, bx1, Y_MIN + FLOOR_THICK - 0.5, Y_MIN + FLOOR_THICK + 10.0, -BAT_INNER_HALF_Z - 0.5, -12.0))
        additions.append(add_box(bx0, bx1, Y_MIN + FLOOR_THICK - 0.5, Y_MIN + FLOOR_THICK + 10.0, 12.0, BAT_INNER_HALF_Z + 0.5))

    # 2.4 上层电子设备平台（全宽 Z ∈ [-90, +90] 抵紧两侧 5mm FR4 板内面）
    additions.append(
        add_box(X_MIN + WALL_FB - 0.5, X_MAX - WALL_FB + 0.5, DECK_Y0, DECK_Y1, -Z_HALF, Z_HALF)
    )

    # 2.5 达妙 CtrBoard-H7 主控 4 颗 M2 安装凸台（外径收窄至 Ø4.8mm，高 5.0mm，顶面 Y=+41.0 mm 避让背面器件）
    for hx, hz in MCU_HOLES_XZ:
        additions.append(add_cyl_y(hx, hz, DECK_Y1 - 0.5, DECK_Y1 + 5.0, 2.4))

    # 2.6 左右 2× 大疆 C620 电调定位挡边（X ∈ [-58.0, -4.2]，中心 |Z| ∈ [52.0, 75.0] 留 23mm 全通出线缺口避让相线）
    for sign in (-1.0, 1.0):
        for z_a, z_b in ((43.0, 52.0), (75.0, 84.0)):
            z0, z1 = sign * z_a, sign * z_b
            z_lo, z1_hi = min(z0, z1), max(z0, z1)
            additions.append(add_box(C620_X0 - 3.5, C620_X0, DECK_Y1 - 0.5, DECK_Y1 + 5.0, z_lo, z1_hi))
            additions.append(add_box(C620_X1, C620_X1 + 3.5, DECK_Y1 - 0.5, DECK_Y1 + 5.0, z_lo, z1_hi))

    body, _ = occ.fuse(body, additions)

    # --------------------------------------------------------------------------
    # 3. 切除安装孔、电池抽拉大窗、隔板理线窗与平台散热/走线孔
    # --------------------------------------------------------------------------
    cuts: List[Tuple[int, int]] = []

    # 3.1 4 根贯通 M4 铝柱/铝管孔（Ø8.2 mm，全宽贯通）
    for px, py in PILLARS_XY:
        cuts.append(add_cyl_z(px, py, -(Z_HALF + 2.0), Z_HALF + 2.0, PILLAR_HOLE_R))

    # 3.2 主控板 4 颗 M2 通孔（Ø2.2 mm）
    for hx, hz in MCU_HOLES_XZ:
        cuts.append(add_cyl_y(hx, hz, DECK_Y0 - 2.0, DECK_Y1 + 7.0, 1.1))

    # 3.3 前后壁电池抽拉/散热大窗（Z ∈ [-34, +34], Y ∈ [-16.5, +31.0]，下沿高于下铝柱管 -17.5mm）
    cuts.append(add_box(X_MIN - 2.0, X_MIN + WALL_FB + 2.0, BAT_WIN_Y0, BAT_WIN_Y1, -BAT_WIN_Z_HALF, BAT_WIN_Z_HALF))
    cuts.append(add_box(X_MAX - WALL_FB - 2.0, X_MAX + 2.0, BAT_WIN_Y0, BAT_WIN_Y1, -BAT_WIN_Z_HALF, BAT_WIN_Z_HALF))

    # 3.4 底板电池魔术贴绑带双通道槽（原整高隔板已拆，下层全面打通）
    for bx0, bx1 in [(-28.0, -14.0), (4.0, 18.0)]:
        for sign in (-1.0, 1.0):
            z0, z1 = sign * 29.0, sign * 34.0
            cuts.append(add_box(bx0, bx1, Y_MIN - 2.0, Y_MIN + FLOOR_THICK + 2.0, min(z0, z1), max(z0, z1)))

    # 3.6 上层平台走线与散热开窗
    cuts.append(add_box(-74.0, -48.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, -24.0, 24.0))
    cuts.append(add_box(42.0, 70.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, -24.0, 24.0))
    for sign in (-1.0, 1.0):
        z0, z1 = sign * 25.0, sign * 33.0
        cuts.append(add_box(-18.0, 18.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, min(z0, z1), max(z0, z1)))

    # 3.7 C620 电调尼龙扎带孔（每侧 4 个 6 × 3 mm 通孔）
    for sign in (-1.0, 1.0):
        for cx in (-44.0, -16.0):
            for cz_off in (42.0, 83.0):
                cz = sign * cz_off
                cuts.append(add_box(cx - 3.0, cx + 3.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, cz - 1.5, cz + 1.5))

    # 3.8 B1 铝合金支撑座内侧 2mm 304 背板 + M4圆柱头/M6螺母避让浅槽（X∈[28,67], |Z|∈[80,92]）
    for sign in (-1.0, 1.0):
        z0 = sign * 80.0
        z1 = sign * (Z_HALF + 2.0)
        cuts.append(add_box(28.0, 67.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, min(z0, z1), max(z0, z1)))

    # 3.9 C620 长线束穿过后壁的两处 Ø5.0 mm 穿线孔（Y=40.8 mm, Z=±63.5 mm，给 Ø4.0 mm 线缆留 0.5 mm 径向间隙）
    for sign in (-1.0, 1.0):
        cuts.append((3, occ.addCylinder(X_MIN - 2.0, 40.8, sign * 63.5, WALL_FB + 4.0, 0.0, 0.0, 2.5)))

    body, _ = occ.cut(body, cuts)
    occ.synchronize()

    # --------------------------------------------------------------------------
    # 4. 检查单一连通实体、体积、包围盒并导出 STEP / STL
    # --------------------------------------------------------------------------
    vols = gmsh.model.getEntities(3)
    if len(vols) != 1:
        raise RuntimeError(f"期望生成 1 个单一连通实体，实际得到 {len(vols)} 个：{vols}")

    xmin, ymin, zmin, xmax, ymax, zmax = occ.getBoundingBox(3, vols[0][1])
    vol_mm3 = occ.getMass(3, vols[0][1])
    print(
        f"机身中框实体数: {len(vols)} | "
        f"包围盒: X=[{xmin:.2f}, {xmax:.2f}], Y=[{ymin:.2f}, {ymax:.2f}], Z=[{zmin:.2f}, {zmax:.2f}] mm"
    )
    print(f"实体几何体积: {vol_mm3 / 1000.0:.2f} cm^3")
    print(
        f"预估 3D 打印质量 (PETG 1.27 g/cm^3): "
        f"100%实心 ≈ {vol_mm3 * 1.27e-3:.1f} g | 30%~40%填充打印 ≈ {vol_mm3 * 1.27e-3 * 0.60:.1f} g"
    )

    step_path.parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(str(step_path))
    print(f"已导出 SolidWorks STEP 实体: {step_path}")

    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 0.8)
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 28.0)
    gmsh.option.setNumber("Mesh.CharacteristicLengthFromCurvature", 18)
    gmsh.model.mesh.generate(2)
    gmsh.write(str(stl_path))
    print(f"已导出 3D 打印 STL 网格: {stl_path}")

    tris = load_stl_triangles(stl_path)
    gmsh.finalize()
    return vol_mm3, tris


def load_stl_triangles(stl_path: Path) -> np.ndarray:
    """读取 STL 文件（自动兼容二进制与 ASCII），返回 shape=(N, 3, 3) 三角面坐标。"""
    data = stl_path.read_bytes()
    if len(data) >= 84:
        n_tri = struct.unpack("<I", data[80:84])[0]
        if 84 + n_tri * 50 == len(data):
            tris = np.empty((n_tri, 3, 3), dtype=np.float32)
            offset = 84
            for i in range(n_tri):
                vals = struct.unpack_from("<12fH", data, offset)
                tris[i, 0] = vals[3:6]
                tris[i, 1] = vals[6:9]
                tris[i, 2] = vals[9:12]
                offset += 50
            return tris
    verts = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    arr = np.array(verts, dtype=np.float32)
    return arr.reshape(-1, 3, 3)


def render_engineering_preview(fig_path: Path, vol_mm3: float, tris: np.ndarray) -> None:
    """绘制 4 合 1 工程间隙校验与 3D 模型渲染图。"""
    setup_matplotlib_cn()
    fig = plt.figure(figsize=(15, 10.5), dpi=150)
    est_g = vol_mm3 * 1.27e-3 * 0.60
    fig.suptitle(
        "左右敞开式 3D 打印机身中框：工程间隙校验与实体预览（单位：mm）\n"
        f"外包络 180 × 112 × 180 mm | 几何体积 {vol_mm3 / 1000.0:.1f} cm³ | 预估打印重 ≈ {est_g:.0f} g",
        fontsize=13,
        fontweight="bold",
    )

    # 1. 俯视图 (X-Z)
    ax1 = fig.add_subplot(2, 2, 1)
    ax1.add_patch(patches.Rectangle((X_MIN, -Z_HALF), 180.0, 180.0, fc="#ecf0f1", ec="#2c3e50", lw=1.8, label="中框全宽 (180×180)"))
    ax1.add_patch(patches.Rectangle((-45.0, -33.0), BAT_LEN, BAT_WID, fc="#f39c12", alpha=0.22, ec="#d35400", ls="--", lw=1.3, label="下层 6S 5000mAh 电池"))
    for sign, lbl in [(-1, "DM4310 V1.2 (厚46.0mm)"), (1, None)]:
        z0 = -90.0 if sign < 0 else 44.0
        ax1.add_patch(patches.Rectangle((-28.5, z0), 57.0, 46.0, fc="#3498db", alpha=0.20, ec="#2980b9", ls="--", lw=1.3, label=lbl))
    for wx0, wx1, wz0, wz1 in [(-74, -48, -24, 24), (42, 70, -24, 24), (-18, 18, -33, -25), (-18, 18, 25, 33)]:
        ax1.add_patch(patches.Rectangle((wx0, wz0), wx1 - wx0, wz1 - wz0, fc="white", ec="#7f8c8d", lw=1.0))
    ax1.add_patch(patches.Rectangle((-28.0, -20.0), 56.0, 40.0, fc="#27ae60", alpha=0.35, ec="#1e8449", lw=1.8, label="达妙 CtrBoard-H7 (56×40)"))
    for hx, hz in MCU_HOLES_XZ:
        ax1.add_patch(patches.Circle((hx, hz), 1.6, fc="red", ec="black", lw=0.6))
    for sign, lbl in [(-1, "2×大疆 C620 (53.8×47.6)"), (1, None)]:
        z0 = -88.3 if sign < 0 else 40.7
        ax1.add_patch(patches.Rectangle((C620_X0, z0), 53.8, C620_WID_Z, fc="#e74c3c", alpha=0.28, ec="#c0392b", lw=1.6, label=lbl))
    ax1.axvline(0.0, color="#7f8c8d", ls=":", lw=1.0)
    ax1.axhline(0.0, color="#7f8c8d", ls=":", lw=1.0)
    ax1.set_xlim(-98, 108)
    ax1.set_ylim(-102, 102)
    ax1.set_aspect("equal")
    ax1.set_title("1) 俯视图 (X-Z)：上层主控 / 双 C620 与走线窗", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("X 前后方向 (+X向前, mm)")
    ax1.set_ylabel("Z 左右方向 (mm)")
    ax1.legend(loc="upper right", fontsize=7.4, framealpha=0.92)
    ax1.grid(True, ls=":", alpha=0.5)

    # 2. 侧视图 (X-Y)
    ax2 = fig.add_subplot(2, 2, 2)
    ax2.add_patch(
        patches.FancyBboxPatch(
            (X_MIN + CORNER_R, Y_MIN + CORNER_R), 180.0 - 2 * CORNER_R, 112.0 - 2 * CORNER_R,
            boxstyle=f"round,pad={CORNER_R},rounding_size={CORNER_R}",
            fc="#f8f9f9", ec="#2c3e50", lw=1.8, label="中框/FR4侧板外轮廓"
        )
    )
    ax2.add_patch(patches.Rectangle((X_MIN, Y_MIN), 180.0, 5.0, fc="#95a5a6", alpha=0.7))
    ax2.add_patch(patches.Rectangle((X_MIN + 4, DECK_Y0), 172.0, 4.0, fc="#7f8c8d", alpha=0.8, label="上层平台 Y=[32,36]"))
    # 标出前壁电池抽拉窗口投影高度区间 [-16.5, +31.0]
    ax2.axhspan(BAT_WIN_Y0, BAT_WIN_Y1, xmin=0.07, xmax=0.93, color="#f1c40f", alpha=0.08)
    ax2.axhline(BAT_WIN_Y0, color="#d35400", ls=":", lw=1.0, label="前/后壁抽拉窗底边 (-16.5)")
    # 电池、主控、C620、DM4310、B点、铝柱
    ax2.add_patch(patches.Rectangle((-43.5, -35.0), BAT_LEN, BAT_H, fc="#f39c12", alpha=0.28, ec="#d35400", ls="--", lw=1.5, label="6S 电池 (75×44)"))
    ax2.add_patch(patches.Rectangle((-28.0, 41.0), 56.0, 14.0, fc="#27ae60", alpha=0.35, ec="#1e8449", lw=1.4, label="CtrBoard-H7 顶高"))
    ax2.add_patch(patches.Rectangle((C620_X0, 36.0), 53.8, C620_H_Y, fc="#e74c3c", alpha=0.25, ec="#c0392b", lw=1.4, label="C620 侧面 (53.8×37.4)"))
    ax2.add_patch(patches.Circle((0.0, 0.0), DM4310_OUTER_R, fc="#3498db", alpha=0.35, ec="#2980b9", lw=1.6, label="DM-J4310 (Ø57, 无塑料挡板)"))
    ax2.add_patch(patches.Circle(B_XY, B_SOCKET_R, fc="#9b59b6", alpha=0.30, ec="#8e44ad", lw=1.3, label="B点螺母/套筒 (R7, 无干涉)"))
    for px, py in PILLARS_XY:
        ax2.add_patch(patches.Circle((px, py), PILLAR_BOSS_R, fc="#bdc3c7", ec="#7f8c8d", lw=0.8))
        ax2.add_patch(patches.Circle((px, py), PILLAR_HOLE_R, fc="white", ec="black", lw=1.3))
    ax2.set_xlim(-98, 108)
    ax2.set_ylim(-50, 85)
    ax2.set_aspect("equal")
    ax2.set_title("2) 侧视图 (X-Y)：左右敞开区与电机/B点/抽拉窗校验", fontsize=10.5, fontweight="bold")
    ax2.set_xlabel("X 前后方向 (+X向前, mm)")
    ax2.set_ylabel("Y 高度方向 (+Y向上, mm)")
    ax2.legend(loc="upper right", fontsize=7.0, framealpha=0.92)
    ax2.grid(True, ls=":", alpha=0.5)

    # 3. 横剖视图 (Z-Y @ X=0)
    ax3 = fig.add_subplot(2, 2, 3)
    for sign, lbl in [(-1, "5mm FR4 玻纤侧板（直接充当左右壁）"), (1, None)]:
        z0 = -95.0 if sign < 0 else 90.0
        ax3.add_patch(patches.Rectangle((z0, Y_MIN), 5.0, 112.0, fc="#34495e", alpha=0.65, ec="black", label=lbl))
    # 无左右塑料侧壁与整高隔板：底板 + 12mm低限位框 + 全宽上层平台 + 8mm加强筋
    ax3.add_patch(patches.Rectangle((-90.0, Y_MIN), 180.0, 5.0, fc="#bdc3c7", ec="#2c3e50", lw=1.2))
    for z0 in (-39.0, 35.0):
        ax3.add_patch(patches.Rectangle((z0, -35.0), 4.0, 12.0, fc="#95a5a6", ec="#2c3e50", lw=1.2))
        ax3.add_patch(patches.Rectangle((z0, DECK_Y0 - 8.0), 4.0, 8.0, fc="#95a5a6", ec="#2c3e50", lw=1.2))
    ax3.add_patch(patches.Rectangle((-90.0, DECK_Y0), 180.0, 4.0, fc="#bdc3c7", ec="#2c3e50", lw=1.2, label="3D打印中框截面 (带12mm卡框+8mm加强筋)"))
    for sign, lbl in [(-1, "DM4310 V1.2 (厚46.0mm)"), (1, None)]:
        z0 = -90.0 if sign < 0 else 44.0
        ax3.add_patch(patches.Rectangle((z0, -28.5), 46.0, 57.0, fc="#3498db", alpha=0.40, ec="#2980b9", lw=1.5, label=lbl))
    ax3.add_patch(patches.Rectangle((-33.0, -35.0), BAT_WID, BAT_H, fc="#f39c12", alpha=0.40, ec="#d35400", lw=1.5, label="6S 电池 (宽66mm)"))
    ax3.add_patch(patches.Rectangle((-20.0, 41.0), 40.0, 14.0, fc="#27ae60", alpha=0.45, ec="#1e8449", lw=1.5, label="CtrBoard-H7"))
    for sign in (-1, 1):
        z0 = -88.3 if sign < 0 else 40.7
        ax3.add_patch(patches.Rectangle((z0, 36.0), C620_WID_Z, C620_H_Y, fc="#e74c3c", alpha=0.30, ec="#c0392b", lw=1.4))
    ax3.annotate("余5.0mm", xy=(-41.5, 0), xytext=(-58, -32),
                 arrowprops=dict(arrowstyle="->", color="blue"), fontsize=8.5, color="blue", fontweight="bold")
    ax3.annotate("3.5mm净空", xy=(62, 30.2), xytext=(48, 12),
                 arrowprops=dict(arrowstyle="->", color="blue"), fontsize=8.5, color="blue", fontweight="bold")
    ax3.set_xlim(-105, 105)
    ax3.set_ylim(-50, 88)
    ax3.set_aspect("equal")
    ax3.set_title("3) 横剖视图 (Z-Y @ X=0)：FR4侧板+敞开中框配合校验", fontsize=10.5, fontweight="bold")
    ax3.set_xlabel("Z 左右方向 (mm)")
    ax3.set_ylabel("Y 高度方向 (mm)")
    ax3.legend(loc="upper right", fontsize=7.0, framealpha=0.92)
    ax3.grid(True, ls=":", alpha=0.5)

    # 4. STL 实体 3D 渲染预览
    ax4 = fig.add_subplot(2, 2, 4, projection="3d")
    v1 = tris[:, 1] - tris[:, 0]
    v2 = tris[:, 2] - tris[:, 0]
    normals = np.cross(v1, v2)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = normals / np.maximum(norms, 1e-8)
    light = np.array([0.45, 0.75, 0.48], dtype=np.float32)
    light /= np.linalg.norm(light)
    shade = np.clip(0.45 + 0.55 * (normals @ light), 0.25, 1.0)
    base_rgb = np.array([0.36, 0.61, 0.92], dtype=np.float32)
    facecolors = np.column_stack([shade[:, None] * base_rgb, np.full((len(tris), 1), 0.96, dtype=np.float32)])

    poly = Poly3DCollection(tris, facecolors=facecolors, linewidths=0.08, edgecolor="#2c3e50")
    ax4.add_collection3d(poly)
    ax4.set_xlim(-95, 105)
    ax4.set_ylim(-50, 82)
    ax4.set_zlim(-100, 100)
    ax4.set_box_aspect([180, 112, 180])
    ax4.view_init(elev=24, azim=-42, vertical_axis="y")
    ax4.set_title(f"4) 导出 STL 实体 3D 预览 (总三角面 {len(tris)})", fontsize=10.5, fontweight="bold")
    ax4.set_xlabel("X (mm)")
    ax4.set_ylabel("Y (mm)")
    ax4.set_zlabel("Z (mm)")

    plt.tight_layout(rect=[0, 0.0, 1, 0.93])
    fig_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(fig_path, bbox_inches="tight")
    plt.close(fig)
    print(f"工程间隙校验与 3D 预览图已保存至: {fig_path}")


def main() -> None:
    verify_clearances()
    step_path = PROJECT_ROOT / "cad" / "chassis" / "05_chassis_3d_print.step"
    stl_path = PROJECT_ROOT / "cad" / "chassis" / "05_chassis_3d_print.stl"
    fig_path = PROJECT_ROOT / "docs" / "figures" / "08_chassis_3d_print.png"

    vol_mm3, tris = build_chassis_brep(step_path, stl_path)
    render_engineering_preview(fig_path, vol_mm3, tris)


if __name__ == "__main__":
    main()
