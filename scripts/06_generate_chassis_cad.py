"""阶段 3 参数化 3D 打印机身箱体 CAD (.step / .stl) 与工程校验图生成器。

坐标系严格对齐 `cad/dxf/04_chassis_side_plate.dxf`（单位：mm）：
- X 轴（前后，+X 向前，-X 向后）：[-85.0, +95.0]，总长 180.0 mm
- Y 轴（上下，+Y 向上，-Y 向下）：[-40.0, +72.0]，总高 112.0 mm
- Z 轴（左右，关于 Z=0 对称）：   [-90.0, +90.0]，总宽 180.0 mm（严丝合缝夹在两块 5mm FR4 侧板间）

输出文件：
- cad/chassis/05_chassis_3d_print.step  （B-Rep 实体，直接拖入 SolidWorks 与 04 侧板装配）
- cad/chassis/05_chassis_3d_print.stl   （水密三角网格，直接切片 3D 打印）
- docs/figures/08_chassis_3d_print.png  （四视图工程间隙校验与 3D 网格渲染预览图）
"""

from pathlib import Path
import struct
from typing import List, Tuple

import gmsh
import matplotlib.patches as patches
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]

# ==============================================================================
# 核心结构与外购件几何参数（单位：mm）
# ==============================================================================
X_MIN, X_MAX = -85.0, 95.0     # 长度 180 mm
Y_MIN, Y_MAX = -40.0, 72.0     # 高度 112 mm
Z_HALF = 90.0                  # 总宽 180 mm ([-90, +90])
CORNER_R = 12.0                # 与 04_chassis_side_plate.dxf 一致的四角圆角

WALL_SIDE = 4.0                # 左右侧壁厚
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
PILLAR_HOLE_R = 4.2   # Ø8.4 mm 通孔（兼容外径 6/7/8 mm 铝柱）
PILLAR_BOSS_R = 9.2   # 机身加强导向柱外半径

# 关节铰点与避让参数
DM4310_CLEAR_R = 30.0          # DM4310 外径 57mm (R=28.5)，留 1.5mm 径向余量
DM4310_INWARD_Z = 49.0         # 电机内伸 45.5mm，切到 |Z|=41.0 留 3.5mm 轴向余量
B_XY = (47.7297, 47.7297)      # 辅助关节 B=(67.5*cos45°, 67.5*sin45°)
B_CLEAR_R = 13.5               # B 点螺母/套筒操作避让半径
B_CLEAR_DEPTH = 18.0           # 从两侧壁向内切深 18 mm

# 电池仓（适配亿纬 6S 5000mAh: 75 × 66 × 44 mm）
BAT_INNER_HALF_Z = 35.0        # 净宽 70.0 mm (> 66 mm)
BAT_WALL_THICK = 4.0           # 纵向隔板位于 |Z| ∈ [35, 39]
BAT_X0, BAT_X1 = -45.0, 33.0   # 电池前后挡坎间净长 78.0 mm (> 75 mm)

# 达妙 CtrBoard-H7 主控（56 × 40 mm，4×M2 孔距 36 × 36 mm）
MCU_X_CENTER = 0.0
MCU_HOLES_XZ: List[Tuple[float, float]] = [
    (-10.2, -18.0),
    (-10.2, 18.0),
    (25.8, -18.0),
    (25.8, 18.0),
]


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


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
    """利用 OpenCASCADE 构建单一连通的 3D 打印机身箱体并导出 STEP/STL。"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 1)
    gmsh.model.add("wheel_legged_chassis")
    occ = gmsh.model.occ

    # --------------------------------------------------------------------------
    # 1. 外包络主体（与 04 侧板完全一致的圆角矩形轮廓，宽 180 mm）
    # --------------------------------------------------------------------------
    body = make_rounded_rect_prism(X_MIN, X_MAX, Y_MIN, Y_MAX, -Z_HALF, Z_HALF, CORNER_R)

    # 挖空内部空间，同时保留底板(5mm)、前后侧壁(4mm)与前后顶部防滚横梁(Y=[66,72])
    cavities = [
        # 中央贯穿至顶面的开放腔（前后各留 19mm 顶梁）
        add_box(-66.0, 76.0, Y_MIN + FLOOR_THICK, Y_MAX + 5.0, -(Z_HALF - WALL_SIDE), Z_HALF - WALL_SIDE),
        # 前后顶梁下方的全内腔（Y=[35..66]，与中央腔体相交）
        add_box(X_MIN + WALL_FB, X_MAX - WALL_FB, Y_MIN + FLOOR_THICK, 66.0, -(Z_HALF - WALL_SIDE), Z_HALF - WALL_SIDE),
    ]
    body, _ = occ.cut(body, cavities)

    # --------------------------------------------------------------------------
    # 2. 合并内部骨架（铝柱导向管 + 电池纵向承重墙/挡坎 + 上层平台 + 主控柱 + C620挡边）
    # --------------------------------------------------------------------------
    additions: List[Tuple[int, int]] = []

    # 2.1 4 根贯通 M4 铝柱实心加强外柱（略低于 ±90 端面保持侧视干净齐平）
    for px, py in PILLARS_XY:
        additions.append(add_cyl_z(px, py, -Z_HALF, Z_HALF, PILLAR_BOSS_R))

    # 2.2 电池仓左右纵向承重隔板（同时作为上层平台的无悬空支撑墙！）
    for sign in (-1.0, 1.0):
        z_in = sign * BAT_INNER_HALF_Z
        z_out = sign * (BAT_INNER_HALF_Z + BAT_WALL_THICK)
        additions.append(
            add_box(X_MIN + WALL_FB - 0.5, X_MAX - WALL_FB + 0.5, Y_MIN + FLOOR_THICK - 0.5, DECK_Y0 + 0.5, min(z_in, z_out), max(z_in, z_out))
        )

    # 2.3 电池前后防窜动挡坎（高 12mm，中间留 24mm 线束缺口）
    for bx0, bx1 in [(BAT_X0 - 4.0, BAT_X0), (BAT_X1, BAT_X1 + 4.0)]:
        additions.append(add_box(bx0, bx1, Y_MIN + FLOOR_THICK - 0.5, Y_MIN + FLOOR_THICK + 12.0, -BAT_INNER_HALF_Z - 0.5, -12.0))
        additions.append(add_box(bx0, bx1, Y_MIN + FLOOR_THICK - 0.5, Y_MIN + FLOOR_THICK + 12.0, 12.0, BAT_INNER_HALF_Z + 0.5))

    # 2.4 上层电子设备平台（Y ∈ [32.0, 36.0]，横向满跨至侧壁）
    additions.append(
        add_box(X_MIN + WALL_FB - 0.5, X_MAX - WALL_FB + 0.5, DECK_Y0, DECK_Y1, -(Z_HALF - WALL_SIDE + 0.5), Z_HALF - WALL_SIDE + 0.5)
    )

    # 2.5 达妙 CtrBoard-H7 主控 4 颗 M2 安装凸台（顶面 Y=+40.0 mm）
    for hx, hz in MCU_HOLES_XZ:
        additions.append(add_cyl_y(hx, hz, DECK_Y1 - 0.5, DECK_Y1 + 4.0, 3.2))

    # 2.6 左右 2× 大疆 C620 电调定位挡边（平放槽：X ∈ [-59.0, -1.0], |Z| ∈ [36.5, 85.5]）
    for sign in (-1.0, 1.0):
        z0 = sign * 42.0
        z1 = sign * 79.0
        z_lo, z_hi = min(z0, z1), max(z0, z1)
        # 后/前 5mm 高防滑挡边
        additions.append(add_box(-62.5, -59.0, DECK_Y1 - 0.5, DECK_Y1 + 5.0, z_lo, z_hi))
        additions.append(add_box(-1.0, 2.5, DECK_Y1 - 0.5, DECK_Y1 + 5.0, z_lo, z_hi))

    body, _ = occ.fuse(body, additions)

    # --------------------------------------------------------------------------
    # 3. 统一切除干涉避让区、安装通孔与走线散热窗口
    # --------------------------------------------------------------------------
    cuts: List[Tuple[int, int]] = []

    # 3.1 左右 DM-J4310 关节电机舱避让（切到 |Z| = 41.0 mm，留出电池隔板外侧空间）
    cuts.append(add_cyl_z(0.0, 0.0, -(Z_HALF + 2.0), -(Z_HALF - DM4310_INWARD_Z), DM4310_CLEAR_R))
    cuts.append(add_cyl_z(0.0, 0.0, Z_HALF - DM4310_INWARD_Z, Z_HALF + 2.0, DM4310_CLEAR_R))

    # 3.2 左右辅助臂 B 点防松螺母/套筒操作避让
    cuts.append(add_cyl_z(B_XY[0], B_XY[1], -(Z_HALF + 2.0), -(Z_HALF - B_CLEAR_DEPTH), B_CLEAR_R))
    cuts.append(add_cyl_z(B_XY[0], B_XY[1], Z_HALF - B_CLEAR_DEPTH, Z_HALF + 2.0, B_CLEAR_R))

    # 3.3 4 根贯通 M4 铝合金柱安装通孔（Ø8.4 mm）
    for px, py in PILLARS_XY:
        cuts.append(add_cyl_z(px, py, -(Z_HALF + 2.0), Z_HALF + 2.0, PILLAR_HOLE_R))

    # 3.4 主控板 4 颗 M2 通孔（Ø2.2 mm）
    for hx, hz in MCU_HOLES_XZ:
        cuts.append(add_cyl_y(hx, hz, DECK_Y0 - 2.0, DECK_Y1 + 6.0, 1.1))

    # 3.5 前后壁中央电池抽拉/散热大窗（Z ∈ [-33, +33], Y ∈ [-31, +24]）
    cuts.append(add_box(X_MIN - 2.0, X_MIN + WALL_FB + 2.0, -31.0, 24.0, -33.0, 33.0))
    cuts.append(add_box(X_MAX - WALL_FB - 2.0, X_MAX + 2.0, -31.0, 24.0, -33.0, 33.0))

    # 3.6 底板电池魔术贴绑带双通道穿孔（绕电池+底板捆绑）
    for bx0, bx1 in [(-28.0, -14.0), (4.0, 18.0)]:
        for sign in (-1.0, 1.0):
            z0, z1 = sign * 29.0, sign * 34.0
            cuts.append(add_box(bx0, bx1, Y_MIN - 2.0, Y_MIN + FLOOR_THICK + 2.0, min(z0, z1), max(z0, z1)))

    # 3.7 上层平台走线与散热窗（避免与主控凸台冲突）
    # 后区电池XT60出线与散热大窗
    cuts.append(add_box(-74.0, -48.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, -24.0, 24.0))
    # 前区辅助设备走线与减重窗（兼顾未来加装视觉/雷达）
    cuts.append(add_box(42.0, 70.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, -24.0, 24.0))
    # 两侧 DM4310 CAN 线垂直穿出槽（位于主控板两侧 Z ∈ ±[25, 33]）
    for sign in (-1.0, 1.0):
        z0, z1 = sign * 25.0, sign * 33.0
        cuts.append(add_box(-18.0, 18.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, min(z0, z1), max(z0, z1)))

    # 3.8 C620 电调尼龙扎带孔（每侧 4 个 6 × 3 mm 通孔，沿平台两侧布置）
    for sign in (-1.0, 1.0):
        for cx in (-44.0, -16.0):
            for cz_off in (42.0, 80.0):
                cz = sign * cz_off
                cuts.append(add_box(cx - 3.0, cx + 3.0, DECK_Y0 - 2.0, DECK_Y1 + 2.0, cz - 1.5, cz + 1.5))

    # 3.9 左右侧壁后方轻量化与理线窗（X ∈ [-62, -36], Y ∈ [-16, +26]）
    for sign in (-1.0, 1.0):
        z0 = sign * (Z_HALF - WALL_SIDE - 2.0)
        z1 = sign * (Z_HALF + 2.0)
        cuts.append(add_box(-62.0, -36.0, -16.0, 26.0, min(z0, z1), max(z0, z1)))

    body, _ = occ.cut(body, cuts)
    occ.synchronize()

    # --------------------------------------------------------------------------
    # 4. 检查单一实体、计算体积/包围盒并导出 STEP + STL
    # --------------------------------------------------------------------------
    vols = gmsh.model.getEntities(3)
    if len(vols) != 1:
        raise RuntimeError(f"期望生成 1 个单一连通实体，实际得到 {len(vols)} 个：{vols}")

    xmin, ymin, zmin, xmax, ymax, zmax = occ.getBoundingBox(3, vols[0][1])
    vol_mm3 = occ.getMass(3, vols[0][1])  # OCC 在无密度赋值时 getMass 返回体积 (mm^3)
    print(
        f"机身箱体实体数: {len(vols)} | "
        f"包围盒: X=[{xmin:.2f}, {xmax:.2f}], Y=[{ymin:.2f}, {ymax:.2f}], Z=[{zmin:.2f}, {zmax:.2f}] mm"
    )
    print(f"实体几何体积: {vol_mm3 / 1000.0:.2f} cm^3")
    print(
        f"预估 3D 打印质量 (PETG 1.27 g/cm^3): "
        f"100%实心 ≈ {vol_mm3 * 1.27e-3:.1f} g | 40%壁+填充 ≈ {vol_mm3 * 1.27e-3 * 0.62:.1f} g"
    )

    step_path.parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(str(step_path))
    print(f"已导出 SolidWorks STEP 实体: {step_path}")

    # 生成表面网格并导出水密 STL（平面大网格减少冗余三角面，圆弧自动加密保持精度）
    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 0.8)
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 28.0)
    gmsh.option.setNumber("Mesh.CharacteristicLengthFromCurvature", 18)
    gmsh.model.mesh.generate(2)
    gmsh.write(str(stl_path))
    print(f"已导出 3D 打印 STL 网格: {stl_path}")

    # 从导出的二进制/ASCII STL 读取三角面用于工程预览渲染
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
    # ASCII fallback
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
    fig.suptitle(
        "3D 打印机身箱体工程布局与硬件零干涉校验（单位：mm）\n"
        f"外包络 180 × 112 × 180 mm | 几何体积 {vol_mm3 / 1000.0:.1f} cm³ | 预估打印重 ≈ {vol_mm3 * 1.27e-3 * 0.62:.0f} g",
        fontsize=13,
        fontweight="bold",
    )

    # --------------------------------------------------------------------------
    # 1. 俯视图 (X-Z, 上层电子平台)
    # --------------------------------------------------------------------------
    ax1 = fig.add_subplot(2, 2, 1)
    ax1.add_patch(patches.Rectangle((X_MIN, -Z_HALF), 180.0, 180.0, fc="#ecf0f1", ec="#2c3e50", lw=1.8, label="机身外框 (180×180)"))
    # 纵向隔板与下层电池投影
    ax1.add_patch(patches.Rectangle((-45.0, -33.0), 75.0, 66.0, fc="#f39c12", alpha=0.22, ec="#d35400", ls="--", lw=1.3, label="下层 6S 5000mAh 电池投影"))
    # 左右 DM-J4310 投影
    for sign, lbl in [(-1, "DM4310 电机投影 (内伸 45.5mm)"), (1, None)]:
        z0 = -90.0 if sign < 0 else 44.5
        ax1.add_patch(patches.Rectangle((-28.5, z0), 57.0, 45.5, fc="#3498db", alpha=0.20, ec="#2980b9", ls="--", lw=1.3, label=lbl))
    # 上层开窗投影
    for wx0, wx1, wz0, wz1 in [(-74, -48, -24, 24), (42, 70, -24, 24), (-18, 18, -33, -25), (-18, 18, 25, 33)]:
        ax1.add_patch(patches.Rectangle((wx0, wz0), wx1 - wx0, wz1 - wz0, fc="white", ec="#7f8c8d", lw=1.0))
    # 主控板 CtrBoard-H7
    ax1.add_patch(patches.Rectangle((-28.0, -20.0), 56.0, 40.0, fc="#27ae60", alpha=0.35, ec="#1e8449", lw=1.8, label="达妙 CtrBoard-H7 (56×40)"))
    for hx, hz in MCU_HOLES_XZ:
        ax1.add_patch(patches.Circle((hx, hz), 1.6, fc="red", ec="black", lw=0.6))
    # 左右 C620 电调
    for sign, lbl in [(-1, "2×大疆 C620 (53.8×47.6)"), (1, None)]:
        z0 = -85.0 if sign < 0 else 37.4
        ax1.add_patch(patches.Rectangle((-57.5, z0), 53.8, 47.6, fc="#e74c3c", alpha=0.28, ec="#c0392b", lw=1.6, label=lbl))
    ax1.axvline(0.0, color="#7f8c8d", ls=":", lw=1.0)
    ax1.axhline(0.0, color="#7f8c8d", ls=":", lw=1.0)
    ax1.set_xlim(-98, 108)
    ax1.set_ylim(-102, 102)
    ax1.set_aspect("equal")
    ax1.set_title("1) 俯视图 (X-Z)：上层主控 / 双 C620 与走线开窗", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("X 前后方向 (+X向前, mm)")
    ax1.set_ylabel("Z 左右方向 (mm)")
    ax1.legend(loc="upper right", fontsize=7.5, framealpha=0.92)
    ax1.grid(True, ls=":", alpha=0.5)

    # --------------------------------------------------------------------------
    # 2. 侧视图 (X-Y, 叠加侧板与内部电机/电池截面)
    # --------------------------------------------------------------------------
    ax2 = fig.add_subplot(2, 2, 2)
    ax2.add_patch(
        patches.FancyBboxPatch(
            (X_MIN + CORNER_R, Y_MIN + CORNER_R), 180.0 - 2 * CORNER_R, 112.0 - 2 * CORNER_R,
            boxstyle=f"round,pad={CORNER_R},rounding_size={CORNER_R}",
            fc="#ecf0f1", ec="#2c3e50", lw=1.8, label="机身/FR4侧板轮廓"
        )
    )
    ax2.add_patch(patches.Rectangle((X_MIN, Y_MIN), 180.0, 5.0, fc="#95a5a6", alpha=0.6))
    ax2.add_patch(patches.Rectangle((X_MIN + 4, DECK_Y0), 172.0, 4.0, fc="#7f8c8d", alpha=0.8, label="上层平台 Y=[32,36]"))
    # 电池侧面
    ax2.add_patch(patches.Rectangle((-43.5, -35.0), 75.0, 44.0, fc="#f39c12", alpha=0.30, ec="#d35400", ls="--", lw=1.5, label="6S 电池侧面 (75×44)"))
    # 主控板与 C620 侧面高度
    ax2.add_patch(patches.Rectangle((-28.0, 40.0), 56.0, 14.0, fc="#27ae60", alpha=0.35, ec="#1e8449", lw=1.4, label="CtrBoard-H7 顶高"))
    ax2.add_patch(patches.Rectangle((-57.5, 36.0), 53.8, 37.4, fc="#e74c3c", alpha=0.25, ec="#c0392b", lw=1.4, label="C620 侧面 (53.8×37.4)"))
    # DM4310 & B 点 & 铝柱
    ax2.add_patch(patches.Circle((0.0, 0.0), 28.5, fc="#3498db", alpha=0.35, ec="#2980b9", lw=1.6, label="DM-J4310 (Ø57)"))
    ax2.add_patch(patches.Circle((0.0, 0.0), DM4310_CLEAR_R, fill=False, ec="#2980b9", ls="--", lw=1.1))
    ax2.add_patch(patches.Circle(B_XY, B_CLEAR_R, fc="#9b59b6", alpha=0.25, ec="#8e44ad", lw=1.3, label="B点避让 (R=13.5)"))
    for px, py in PILLARS_XY:
        ax2.add_patch(patches.Circle((px, py), PILLAR_HOLE_R, fc="white", ec="black", lw=1.3))
    ax2.set_xlim(-98, 108)
    ax2.set_ylim(-50, 85)
    ax2.set_aspect("equal")
    ax2.set_title("2) 侧视图 (X-Y)：上下分层与电机/B点避让校验", fontsize=10.5, fontweight="bold")
    ax2.set_xlabel("X 前后方向 (+X向前, mm)")
    ax2.set_ylabel("Y 高度方向 (+Y向上, mm)")
    ax2.legend(loc="upper right", fontsize=7.2, framealpha=0.92)
    ax2.grid(True, ls=":", alpha=0.5)

    # --------------------------------------------------------------------------
    # 3. 横剖视图 (Z-Y @ X=0 轮轴截面，核对 180mm 内宽间隙)
    # --------------------------------------------------------------------------
    ax3 = fig.add_subplot(2, 2, 3)
    # 侧板外框
    for sign, lbl in [(-1, "5mm FR4 侧板"), (1, None)]:
        z0 = -95.0 if sign < 0 else 90.0
        ax3.add_patch(patches.Rectangle((z0, Y_MIN), 5.0, 112.0, fc="#34495e", alpha=0.5, ec="black", label=lbl))
    # 3D 打印机身底板、侧壁、隔板、上层平台截面
    ax3.add_patch(patches.Rectangle((-90.0, Y_MIN), 180.0, 5.0, fc="#bdc3c7", ec="#2c3e50", lw=1.2))
    ax3.add_patch(patches.Rectangle((-90.0, Y_MIN), 4.0, 112.0, fc="#bdc3c7", ec="#2c3e50", lw=1.2))
    ax3.add_patch(patches.Rectangle((86.0, Y_MIN), 4.0, 112.0, fc="#bdc3c7", ec="#2c3e50", lw=1.2))
    for z0 in (-39.0, 35.0):
        ax3.add_patch(patches.Rectangle((z0, -35.0), 4.0, 67.0, fc="#95a5a6", ec="#2c3e50", lw=1.2))
    ax3.add_patch(patches.Rectangle((-86.0, DECK_Y0), 172.0, 4.0, fc="#bdc3c7", ec="#2c3e50", lw=1.2, label="3D打印箱体截面"))
    # DM4310 内伸截面
    for sign, lbl in [(-1, "DM4310 (长45.5mm)"), (1, None)]:
        z0 = -90.0 if sign < 0 else 44.5
        ax3.add_patch(patches.Rectangle((z0, -28.5), 45.5, 57.0, fc="#3498db", alpha=0.40, ec="#2980b9", lw=1.5, label=lbl))
    # 中央电池、上层主控与双 C620
    ax3.add_patch(patches.Rectangle((-33.0, -35.0), 66.0, 44.0, fc="#f39c12", alpha=0.40, ec="#d35400", lw=1.5, label="6S 电池 (宽66mm)"))
    ax3.add_patch(patches.Rectangle((-20.0, 40.0), 40.0, 14.0, fc="#27ae60", alpha=0.45, ec="#1e8449", lw=1.5, label="CtrBoard-H7"))
    for sign in (-1, 1):
        z0 = -85.0 if sign < 0 else 37.4
        ax3.add_patch(patches.Rectangle((z0, 36.0), 47.6, 37.4, fc="#e74c3c", alpha=0.30, ec="#c0392b", lw=1.4))
    # 标注关键间隙
    ax3.annotate("余5.5mm", xy=(-41.7, 0), xytext=(-58, -32),
                 arrowprops=dict(arrowstyle="->", color="blue"), fontsize=8.5, color="blue", fontweight="bold")
    ax3.annotate("3.5mm净空", xy=(62, 30.2), xytext=(48, 12),
                 arrowprops=dict(arrowstyle="->", color="blue"), fontsize=8.5, color="blue", fontweight="bold")
    ax3.set_xlim(-105, 105)
    ax3.set_ylim(-50, 88)
    ax3.set_aspect("equal")
    ax3.set_title("3) 横剖视图 (Z-Y @ X=0)：180mm 内宽零干涉校验", fontsize=10.5, fontweight="bold")
    ax3.set_xlabel("Z 左右方向 (mm)")
    ax3.set_ylabel("Y 高度方向 (mm)")
    ax3.legend(loc="upper right", fontsize=7.2, framealpha=0.92)
    ax3.grid(True, ls=":", alpha=0.5)

    # --------------------------------------------------------------------------
    # 4. 导出 STL 真实 3D 网格渲染预览（完整表面 + 简单面法向明暗着色）
    # --------------------------------------------------------------------------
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
    facecolors = np.column_stack([shade[:, None] * base_rgb, np.full((len(tris), 1), 0.95, dtype=np.float32)])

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
    step_path = PROJECT_ROOT / "cad" / "chassis" / "05_chassis_3d_print.step"
    stl_path = PROJECT_ROOT / "cad" / "chassis" / "05_chassis_3d_print.stl"
    fig_path = PROJECT_ROOT / "docs" / "figures" / "08_chassis_3d_print.png"

    vol_mm3, tris = build_chassis_brep(step_path, stl_path)
    render_engineering_preview(fig_path, vol_mm3, tris)


if __name__ == "__main__":
    main()
