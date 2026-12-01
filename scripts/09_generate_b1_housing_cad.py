"""阶段 3 最终定稿 B1 铝合金支撑座与 304 不锈钢内侧背板参数化 CAD 生成器。

输出文件：
- cad/b1_housing/06_b1_housing_6061.step       6061-T6 铝合金支撑座 × 2（CNC 车铣）
- cad/b1_housing/07_b1_backing_plate_304.step  304 不锈钢 2.0mm 背板 × 2（激光切割）
- cad/dxf/07_b1_backing_plate_304.dxf          304 不锈钢背板 2D R12 DXF 切割图
- docs/figures/12_b1_housing_cad.png           工程加工详图与 3D 实体预览
"""

import math
from pathlib import Path
from typing import Dict, List, Tuple

import gmsh
import matplotlib.patches as patches
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]

# 核心加工尺寸（单位：mm）
FLANGE_OD = 34.0
FLANGE_H = 9.0       # 加厚底座法兰：保障 M4 有效螺纹啮合深 9.0 mm (2.25d)
BOSS_OD = 24.0
BOSS_H = 4.0         # 顶筒高 4.0 mm -> 铝座总高精确 13.0 mm（加外衬套 1.0mm 法兰 = 14.0mm 错层）
BUSH_BORE_D = 10.0   # 中心贯通 Ø10.0 H7 (+0/+0.015 mm) 压装 SF-1 0805 + SF-1F 0806
BOLT_PCD = 26.0
TAP_DRILL_D = 3.3    # M4×0.7 底孔 Ø3.3 mm（CNC 攻全深 M4 螺纹）

BACKING_THICK = 2.0  # 304 不锈钢背板厚 2.0 mm
BACKING_PIN_D = 8.2  # 中心 Ø8.2 mm 穿 Ø8 f7 销轴
BACKING_M4_D = 4.2   # 4×Ø4.2 mm M4 过孔


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def write_backing_dxf(dxf_path: Path) -> None:
    """导出 304 不锈钢背板标准 ASCII R12 DXF（单位：mm）。"""
    lines = [
        "0", "SECTION", "2", "HEADER",
        "9", "$ACADVER", "1", "AC1009",
        "9", "$MEASUREMENT", "70", "1",
        "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES",
    ]

    def add_circ(cx: float, cy: float, r: float, layer: str) -> None:
        lines.extend(["0", "CIRCLE", "8", layer, "10", f"{cx:.4f}", "20", f"{cy:.4f}", "30", "0.0", "40", f"{r:.4f}"])

    add_circ(0.0, 0.0, FLANGE_OD * 0.5, "OUTLINE")
    add_circ(0.0, 0.0, BACKING_PIN_D * 0.5, "HOLES")
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        add_circ((BOLT_PCD * 0.5) * math.cos(rad), (BOLT_PCD * 0.5) * math.sin(rad), BACKING_M4_D * 0.5, "HOLES")

    lines.extend(["0", "ENDSEC", "0", "EOF"])
    dxf_path.parent.mkdir(parents=True, exist_ok=True)
    dxf_path.write_text("\n".join(lines) + "\n", encoding="ascii")


def build_b1_housing_step(step_path: Path) -> Tuple[float, np.ndarray]:
    """用 OpenCASCADE 生成 B1 6061-T6 铝合金支撑座单一实体并导出 STEP 与渲染三角面。"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("b1_housing_6061")
    occ = gmsh.model.occ

    c_base = occ.addCylinder(0.0, 0.0, 0.0, 0.0, 0.0, FLANGE_H, FLANGE_OD * 0.5)
    c_boss = occ.addCylinder(0.0, 0.0, FLANGE_H - 0.5, 0.0, 0.0, BOSS_H + 0.5, BOSS_OD * 0.5)
    body, _ = occ.fuse([(3, c_base)], [(3, c_boss)])

    cuts: List[Tuple[int, int]] = []
    # 中心贯通 Ø10 H7 衬套孔
    cuts.append((3, occ.addCylinder(0.0, 0.0, -1.0, 0.0, 0.0, FLANGE_H + BOSS_H + 2.0, BUSH_BORE_D * 0.5)))
    # 4×M4 底孔 Ø3.3 mm 贯通 9mm 法兰
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        hx = (BOLT_PCD * 0.5) * math.cos(rad)
        hy = (BOLT_PCD * 0.5) * math.sin(rad)
        cuts.append((3, occ.addCylinder(hx, hy, -1.0, 0.0, 0.0, FLANGE_H + 2.0, TAP_DRILL_D * 0.5)))

    body, _ = occ.cut(body, cuts)
    occ.synchronize()

    vols = gmsh.model.getEntities(3)
    if len(vols) != 1:
        raise RuntimeError(f"06_b1_housing_6061 期望 1 个实体，实际 {len(vols)}")
    vol_mm3 = occ.getMass(3, vols[0][1])

    step_path.parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(str(step_path))

    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 0.5)
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 2.0)
    gmsh.option.setNumber("Mesh.CharacteristicLengthFromCurvature", 24)
    gmsh.model.mesh.generate(2)
    tris = extract_gmsh_tris()
    gmsh.finalize()
    return vol_mm3, tris


def build_backing_plate_step(step_path: Path) -> Tuple[float, np.ndarray]:
    """用 OpenCASCADE 生成 2.0mm 304 不锈钢背板单一实体并导出 STEP 与渲染三角面。"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("b1_backing_plate_304")
    occ = gmsh.model.occ

    c_plate = occ.addCylinder(0.0, 0.0, 0.0, 0.0, 0.0, BACKING_THICK, FLANGE_OD * 0.5)
    cuts: List[Tuple[int, int]] = [
        (3, occ.addCylinder(0.0, 0.0, -1.0, 0.0, 0.0, BACKING_THICK + 2.0, BACKING_PIN_D * 0.5))
    ]
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        hx = (BOLT_PCD * 0.5) * math.cos(rad)
        hy = (BOLT_PCD * 0.5) * math.sin(rad)
        cuts.append((3, occ.addCylinder(hx, hy, -1.0, 0.0, 0.0, BACKING_THICK + 2.0, BACKING_M4_D * 0.5)))

    body, _ = occ.cut([(3, c_plate)], cuts)
    occ.synchronize()

    vols = gmsh.model.getEntities(3)
    if len(vols) != 1:
        raise RuntimeError(f"07_b1_backing_plate_304 期望 1 个实体，实际 {len(vols)}")
    vol_mm3 = occ.getMass(3, vols[0][1])

    step_path.parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(str(step_path))

    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 0.5)
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 2.0)
    gmsh.option.setNumber("Mesh.CharacteristicLengthFromCurvature", 24)
    gmsh.model.mesh.generate(2)
    tris = extract_gmsh_tris()
    gmsh.finalize()
    return vol_mm3, tris


def extract_gmsh_tris() -> np.ndarray:
    """从当前已划分 2D 网格的 gmsh 模型中提取三维三角面顶点数组 (N, 3, 3)。"""
    ntags, coords, _ = gmsh.model.mesh.getNodes()
    coord_map = {int(tag): coords[3 * i : 3 * i + 3] for i, tag in enumerate(ntags)}
    elem_types, _, elem_nodes = gmsh.model.mesh.getElements(2)
    tri_list = []
    for et, nodes in zip(elem_types, elem_nodes):
        if et == 2:  # 3-node triangle
            arr = nodes.reshape(-1, 3)
            for n1, n2, n3 in arr:
                tri_list.append([coord_map[int(n1)], coord_map[int(n2)], coord_map[int(n3)]])
    return np.array(tri_list, dtype=np.float32)


def render_preview(
    fig_path: Path, vol_h: float, tris_h: np.ndarray, vol_b: float, tris_b: np.ndarray
) -> None:
    """绘制 B1 支撑座 + 304 背板工程尺寸图与 3D 实体预览。"""
    setup_matplotlib_cn()
    fig = plt.figure(figsize=(14, 9.5), dpi=150)
    m_h = vol_h * 2.70e-3
    m_b = vol_b * 7.93e-3
    fig.suptitle(
        "最终定稿 B1 支撑组件：6061-T6 铝合金支撑座 + 304 不锈钢 2.0mm 背板（各 × 2 件）\n"
        f"6061 铝座单重 ≈ {m_h:.1f} g | 304 背板单重 ≈ {m_b:.1f} g | M4 有效啮合深 9.0 mm (2.25d)",
        fontsize=12.5,
        fontweight="bold",
    )

    # 1. B1 铝座主视（孔位与 PCD）
    ax1 = fig.add_subplot(2, 2, 1)
    ax1.add_patch(patches.Circle((0, 0), FLANGE_OD * 0.5, fc="#5d9cec", alpha=0.25, ec="#1f4e79", lw=1.8, label="Ø34.0 × 9.0 底法兰"))
    ax1.add_patch(patches.Circle((0, 0), BOSS_OD * 0.5, fc="#5d9cec", alpha=0.45, ec="#1f4e79", lw=1.5, label="Ø24.0 × 4.0 顶筒"))
    ax1.add_patch(patches.Circle((0, 0), BUSH_BORE_D * 0.5, fc="white", ec="#c0392b", lw=1.6, label="Ø10.0 H7 贯通衬套孔"))
    ax1.add_patch(patches.Circle((0, 0), BOLT_PCD * 0.5, fill=False, ec="#7f8c8d", ls="--", lw=1.1, label="PCD Ø26.0"))
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        ax1.add_patch(patches.Circle((13.0 * math.cos(rad), 13.0 * math.sin(rad)), 2.0, fc="white", ec="#c0392b", lw=1.4))
    ax1.set_xlim(-22, 22)
    ax1.set_ylim(-22, 22)
    ax1.set_aspect("equal")
    ax1.set_title("1) 06_b1_housing_6061 正视图（4×M4 攻丝底孔 Ø3.3）", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("X (mm)")
    ax1.set_ylabel("Y (mm)")
    ax1.legend(loc="upper right", fontsize=7.5)
    ax1.grid(True, ls=":", alpha=0.5)

    # 2. B1 铝座 3D 渲染
    ax2 = fig.add_subplot(2, 2, 2, projection="3d")
    v1 = tris_h[:, 1] - tris_h[:, 0]
    v2 = tris_h[:, 2] - tris_h[:, 0]
    nrm = np.cross(v1, v2)
    nrm = nrm / np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-8)
    light = np.array([0.4, 0.5, 0.77], dtype=np.float32)
    shade = np.clip(0.45 + 0.55 * (nrm @ light), 0.25, 1.0)
    fc = np.column_stack([shade[:, None] * np.array([0.36, 0.61, 0.92]), np.ones((len(tris_h), 1))])
    ax2.add_collection3d(Poly3DCollection(tris_h, facecolors=fc, linewidths=0.06, edgecolor="#2c3e50"))
    ax2.set_xlim(-20, 20)
    ax2.set_ylim(-20, 20)
    ax2.set_zlim(-2, 16)
    ax2.set_box_aspect([40, 40, 18])
    ax2.set_title("2) 06_b1_housing_6061 3D 实体预览 (总高 13.0 mm)", fontsize=10.5, fontweight="bold")

    # 3. 304 背板 DXF 尺寸图
    ax3 = fig.add_subplot(2, 2, 3)
    ax3.add_patch(patches.Circle((0, 0), FLANGE_OD * 0.5, fc="#95a5a6", alpha=0.35, ec="#2c3e50", lw=1.8, label="Ø34.0 × 2.0 mm 304不锈钢"))
    ax3.add_patch(patches.Circle((0, 0), BACKING_PIN_D * 0.5, fc="white", ec="#c0392b", lw=1.6, label="Ø8.2 mm 销轴穿孔"))
    ax3.add_patch(patches.Circle((0, 0), BOLT_PCD * 0.5, fill=False, ec="#7f8c8d", ls="--", lw=1.1))
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        ax3.add_patch(patches.Circle((13.0 * math.cos(rad), 13.0 * math.sin(rad)), BACKING_M4_D * 0.5, fc="white", ec="#c0392b", lw=1.4))
    ax3.set_xlim(-22, 22)
    ax3.set_ylim(-22, 22)
    ax3.set_aspect("equal")
    ax3.set_title("3) 07_b1_backing_plate_304 切割图（4×Ø4.2 直通孔）", fontsize=10.5, fontweight="bold")
    ax3.set_xlabel("X (mm)")
    ax3.set_ylabel("Y (mm)")
    ax3.legend(loc="upper right", fontsize=7.5)
    ax3.grid(True, ls=":", alpha=0.5)

    # 4. 304 背板 3D 渲染
    ax4 = fig.add_subplot(2, 2, 4, projection="3d")
    v1b = tris_b[:, 1] - tris_b[:, 0]
    v2b = tris_b[:, 2] - tris_b[:, 0]
    nrmb = np.cross(v1b, v2b)
    nrmb = nrmb / np.maximum(np.linalg.norm(nrmb, axis=1, keepdims=True), 1e-8)
    shadeb = np.clip(0.45 + 0.55 * (nrmb @ light), 0.25, 1.0)
    fcb = np.column_stack([shadeb[:, None] * np.array([0.65, 0.68, 0.72]), np.ones((len(tris_b), 1))])
    ax4.add_collection3d(Poly3DCollection(tris_b, facecolors=fcb, linewidths=0.06, edgecolor="#2c3e50"))
    ax4.set_xlim(-20, 20)
    ax4.set_ylim(-20, 20)
    ax4.set_zlim(-5, 7)
    ax4.set_box_aspect([40, 40, 12])
    ax4.set_title("4) 07_b1_backing_plate_304 3D 实体预览 (厚 2.0 mm)", fontsize=10.5, fontweight="bold")

    plt.tight_layout(rect=[0, 0.0, 1, 0.93])
    fig_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(fig_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    housing_step = PROJECT_ROOT / "cad" / "b1_housing" / "06_b1_housing_6061.step"
    backing_step = PROJECT_ROOT / "cad" / "b1_housing" / "07_b1_backing_plate_304.step"
    backing_dxf = PROJECT_ROOT / "cad" / "dxf" / "07_b1_backing_plate_304.dxf"
    fig_path = PROJECT_ROOT / "docs" / "figures" / "12_b1_housing_cad.png"

    vol_h, tris_h = build_b1_housing_step(housing_step)
    vol_b, tris_b = build_backing_plate_step(backing_step)
    write_backing_dxf(backing_dxf)
    render_preview(fig_path, vol_h, tris_h, vol_b, tris_b)

    print(f"B1 6061 铝座实体体积: {vol_h/1000:.2f} cm^3 (单重 ≈ {vol_h*2.70e-3:.1f} g) -> {housing_step}")
    print(f"304 不锈钢背板体积: {vol_b/1000:.2f} cm^3 (单重 ≈ {vol_b*7.93e-3:.1f} g) -> {backing_step}")
    print(f"304 背板 DXF 切割图 -> {backing_dxf}")
    print(f"预览图 -> {fig_path}")


if __name__ == "__main__":
    main()
