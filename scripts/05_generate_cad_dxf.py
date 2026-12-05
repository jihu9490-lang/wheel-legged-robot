"""阶段 3 参数化 CAD 蓝图与 DXF R12 生成器。

功能：
1. 生成 SolidWorks 2022~2024 及 CNC 切割厂 100% 兼容的标准 ASCII R12 DXF 草图：
   - cad/dxf/01_thigh_L2_140mm.dxf      主动臂 AD (L2 = 140.0 mm)
   - cad/dxf/02_shank_CE_172.5mm.dxf   小腿杆 CE (L1 = 138.5 mm, L23 = 34.0 mm)
   - cad/dxf/03_aux_link_L3_144.5mm.dxf 辅助臂 BE (L3 = 144.5 mm)
   - cad/dxf/04_chassis_side_plate.dxf  机身下包覆侧板 (含 A/B 铰点与立柱孔)
2. 同步输出带毫米尺寸标注的 4 合 1 蓝图预览图 docs/figures/07_cad_blueprints.png。
"""

import math
from pathlib import Path
import shutil
from typing import Dict, List, Tuple

import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def setup_matplotlib_cn() -> None:
    """配置 matplotlib 中文字体，避免乱码与负号方块。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


class DxfR12Writer:
    """轻量级 ASCII R12 DXF 几何写入器（单位：mm）。"""

    def __init__(self) -> None:
        self.entities: List[Dict] = []

    def add_line(self, x1: float, y1: float, x2: float, y2: float, layer: str = "OUTLINE") -> None:
        self.entities.append(
            {"type": "LINE", "layer": layer, "x1": x1, "y1": y1, "x2": x2, "y2": y2}
        )

    def add_circle(self, cx: float, cy: float, r: float, layer: str = "HOLES") -> None:
        self.entities.append({"type": "CIRCLE", "layer": layer, "cx": cx, "cy": cy, "r": r})

    def add_arc(
        self, cx: float, cy: float, r: float, start_deg: float, end_deg: float, layer: str = "OUTLINE"
    ) -> None:
        self.entities.append(
            {
                "type": "ARC",
                "layer": layer,
                "cx": cx,
                "cy": cy,
                "r": r,
                "start_deg": start_deg % 360.0,
                "end_deg": end_deg % 360.0,
            }
        )

    def add_tapered_capsule(
        self, x1: float, y1: float, r1: float, x2: float, y2: float, r2: float, layer: str = "OUTLINE"
    ) -> None:
        """添加任意两圆的外公切闭合跑道轮廓（严格切点连续，无缝隙）。"""
        dx, dy = x2 - x1, y2 - y1
        d = math.hypot(dx, dy)
        if d <= abs(r1 - r2) + 1e-6:
            raise ValueError("圆心距过小，无法构造外公切跑道轮廓。")
        alpha = math.atan2(dy, dx)
        beta = math.acos(np.clip((r1 - r2) / d, -1.0, 1.0))

        ang_top = alpha + beta
        ang_bot = alpha - beta

        t1_top = (x1 + r1 * math.cos(ang_top), y1 + r1 * math.sin(ang_top))
        t2_top = (x2 + r2 * math.cos(ang_top), y2 + r2 * math.sin(ang_top))
        t1_bot = (x1 + r1 * math.cos(ang_bot), y1 + r1 * math.sin(ang_bot))
        t2_bot = (x2 + r2 * math.cos(ang_bot), y2 + r2 * math.sin(ang_bot))

        self.add_line(*t1_top, *t2_top, layer=layer)
        self.add_line(*t2_bot, *t1_bot, layer=layer)
        self.add_arc(x1, y1, r1, math.degrees(ang_top), math.degrees(ang_bot), layer=layer)
        self.add_arc(x2, y2, r2, math.degrees(ang_bot), math.degrees(ang_top), layer=layer)

    def add_rounded_rect(
        self, xmin: float, xmax: float, ymin: float, ymax: float, r: float, layer: str = "OUTLINE"
    ) -> None:
        """添加闭合倒圆角矩形外轮廓。"""
        # 四条直线边
        self.add_line(xmin + r, ymin, xmax - r, ymin, layer=layer)
        self.add_line(xmax, ymin + r, xmax, ymax - r, layer=layer)
        self.add_line(xmax - r, ymax, xmin + r, ymax, layer=layer)
        self.add_line(xmin, ymax - r, xmin, ymin + r, layer=layer)
        # 四个圆角（逆时针）
        self.add_arc(xmax - r, ymin + r, r, 270.0, 360.0, layer=layer)
        self.add_arc(xmax - r, ymax - r, r, 0.0, 90.0, layer=layer)
        self.add_arc(xmin + r, ymax - r, r, 90.0, 180.0, layer=layer)
        self.add_arc(xmin + r, ymin + r, r, 180.0, 270.0, layer=layer)

    def save(self, path: Path, include_reference: bool = True) -> None:
        lines = [
            "0", "SECTION",
            "2", "HEADER",
            "9", "$ACADVER",
            "1", "AC1009",
            "9", "$MEASUREMENT",
            "70", "1",
            "0", "ENDSEC",
            "0", "SECTION",
            "2", "ENTITIES",
        ]
        for ent in self.entities:
            if not include_reference and ent["layer"] == "REFERENCE":
                continue
            t = ent["type"]
            if t == "LINE":
                lines += [
                    "0", "LINE", "8", ent["layer"],
                    "10", f"{ent['x1']:.4f}", "20", f"{ent['y1']:.4f}", "30", "0.0",
                    "11", f"{ent['x2']:.4f}", "21", f"{ent['y2']:.4f}", "31", "0.0",
                ]
            elif t == "CIRCLE":
                lines += [
                    "0", "CIRCLE", "8", ent["layer"],
                    "10", f"{ent['cx']:.4f}", "20", f"{ent['cy']:.4f}", "30", "0.0",
                    "40", f"{ent['r']:.4f}",
                ]
            elif t == "ARC":
                lines += [
                    "0", "ARC", "8", ent["layer"],
                    "10", f"{ent['cx']:.4f}", "20", f"{ent['cy']:.4f}", "30", "0.0",
                    "40", f"{ent['r']:.4f}",
                    "50", f"{ent['start_deg']:.4f}",
                    "51", f"{ent['end_deg']:.4f}",
                ]
        lines += ["0", "ENDSEC", "0", "EOF"]
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(lines) + "\n", encoding="ascii")


def build_thigh_dxf() -> DxfR12Writer:
    """1. 主动臂 AD (L2 = 140.0 mm，5mm 全碳 T300 实心无槽，D 端 Ø10 H7 衬套孔)。"""
    d = DxfR12Writer()
    L2 = 140.0
    # 外轮廓：A端半径 19.5mm（容纳 PCD 27.0mm 输出法兰），D端半径 14mm
    d.add_tapered_capsule(0.0, 0.0, 19.5, L2, 0.0, 14.0, layer="OUTLINE")
    # A 端：DM-J4310-2EC V1.2 输出法兰中心孔 Ø16.0mm + 6×M3 过孔 Ø3.2mm (PCD 27.0mm)
    d.add_circle(0.0, 0.0, 8.0, layer="HOLES")
    d.add_circle(0.0, 0.0, 17.5, layer="REFERENCE")  # 输出法兰外径 Ø35.0mm 参考
    pcd_r = 13.5
    for deg in (0.0, 60.0, 120.0, 180.0, 240.0, 300.0):
        rad = math.radians(deg)
        d.add_circle(pcd_r * math.cos(rad), pcd_r * math.sin(rad), 1.6, layer="HOLES")
    # D 端：统一 Ø10.0 mm (CNC 按 H7: +0/+0.015 mm) 压装 SF-1 0805 钢背自润滑衬套
    d.add_circle(L2, 0.0, 5.0, layer="HOLES")
    return d


def build_shank_dxf() -> DxfR12Writer:
    """2. 小腿杆 CE (L1 = 138.5 mm, L23 = 34.0 mm, 总长 172.5 mm，实心无槽，D/E 端 Ø10 H7)。"""
    d = DxfR12Writer()
    L1, L_total = 138.5, 172.5
    # 外轮廓：C端半径 23mm（匹配 M3508 Ø42.0mm 端面），E端半径 14mm
    d.add_tapered_capsule(0.0, 0.0, 23.0, L_total, 0.0, 14.0, layer="OUTLINE")
    # C 端：M3508 止口避让孔 Ø26.5mm（避让实测 Ø26.0×1.5mm 台阶）+ 4×M4 过孔 Ø4.2mm (PCD 35.0mm) + 参考外形 Ø42mm
    d.add_circle(0.0, 0.0, 13.25, layer="HOLES")
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        d.add_circle(17.5 * math.cos(rad), 17.5 * math.sin(rad), 2.1, layer="HOLES")
    d.add_circle(0.0, 0.0, 21.0, layer="REFERENCE")
    # D 点与 E 点：统一 Ø10.0 mm (CNC 按 H7: +0/+0.015 mm) 衬套孔
    d.add_circle(L1, 0.0, 5.0, layer="HOLES")
    d.add_circle(L_total, 0.0, 5.0, layer="HOLES")
    return d


def build_aux_link_dxf() -> DxfR12Writer:
    """3. 辅助臂 BE (L3 = 144.5 mm，实心无槽，两端统一 Ø10 H7 衬套孔，外圆半径 13.0 mm)。"""
    d = DxfR12Writer()
    L3 = 144.5
    d.add_tapered_capsule(0.0, 0.0, 13.0, L3, 0.0, 13.0, layer="OUTLINE")
    # B 端 (0,0) 与 E 端 (144.5,0) 均统一 Ø10.0 mm (H7)
    d.add_circle(0.0, 0.0, 5.0, layer="HOLES")
    d.add_circle(L3, 0.0, 5.0, layer="HOLES")
    return d


def build_side_plate_dxf() -> DxfR12Writer:
    """4. 机身下包覆侧板（5mm 黑色 FR4 玻纤板，含 B1 铝座 4×M4 直通孔群与双 M4 机械限位孔）。"""
    d = DxfR12Writer()
    d.add_rounded_rect(-85.0, 95.0, -40.0, 72.0, r=12.0, layer="OUTLINE")
    # 髋关节 A=(0,0)：DM-J4310-2EC V1.2 输出法兰避让孔 Ø37.0mm + 6×M3 固定孔 Ø3.2mm (PCD 50.0mm)
    d.add_circle(0.0, 0.0, 18.5, layer="HOLES")
    for deg in (30.0, 90.0, 150.0, 210.0, 270.0, 330.0):
        rad = math.radians(deg)
        d.add_circle(25.0 * math.cos(rad), 25.0 * math.sin(rad), 1.6, layer="HOLES")
    d.add_circle(0.0, 0.0, 28.5, layer="REFERENCE")  # 电机外径 Ø57.0mm 参考
    # 辅助关节 B=(47.73, 47.73)：B1 支撑座直通安装孔群（严禁沉头！）
    bx = 67.5 * math.cos(math.radians(45.0))
    by = 67.5 * math.sin(math.radians(45.0))
    d.add_circle(bx, by, 4.1, layer="HOLES")  # 中心 Ø8.2 mm 销轴穿孔
    for deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(deg)
        d.add_circle(bx + 13.0 * math.cos(rad), by + 13.0 * math.sin(rad), 2.1, layer="HOLES")  # 4×M4 直通孔 on PCD 26mm
    d.add_circle(bx, by, 17.0, layer="REFERENCE")  # B1 Ø34.0mm 底座法兰与 304 背板参考圆
    # 双 M4 机械硬限位孔 (Ø4.2 mm，配 M4×12 沉头+Ø8硅胶套)：蹲姿 30° 归零 (59.05,-9.48) & 伸腿 65° (-9.44,-32.99)
    for lx, ly in [(59.05, -9.48), (-9.44, -32.99)]:
        d.add_circle(lx, ly, 2.1, layer="HOLES")
        d.add_circle(lx, ly, 4.0, layer="REFERENCE")  # Ø8.0 mm 硅胶缓冲套参考圆
    # 4 个机身 M4 铝合金管/立柱固定孔 (Ø4.2mm)
    for px, py in [(-72.0, -26.0), (-72.0, 58.0), (82.0, -26.0), (82.0, 58.0)]:
        d.add_circle(px, py, 2.1, layer="HOLES")
    return d


def render_dxf_to_axis(ax, writer: DxfR12Writer, title: str, subtitle: str) -> None:
    """将 DxfR12Writer 的几何实体精准渲染到 matplotlib 坐标轴上。"""
    color_map = {"OUTLINE": "#1f4e79", "HOLES": "#c0392b", "REFERENCE": "#7f8c8d"}
    ls_map = {"OUTLINE": "-", "HOLES": "-", "REFERENCE": "--"}
    lw_map = {"OUTLINE": 1.8, "HOLES": 1.3, "REFERENCE": 1.0}

    for ent in writer.entities:
        layer = ent["layer"]
        c, ls, lw = color_map[layer], ls_map[layer], lw_map[layer]
        t = ent["type"]
        if t == "LINE":
            ax.plot([ent["x1"], ent["x2"]], [ent["y1"], ent["y2"]], color=c, ls=ls, lw=lw)
        elif t == "CIRCLE":
            circ = patches.Circle(
                (ent["cx"], ent["cy"]), ent["r"], fill=False, edgecolor=c, linestyle=ls, linewidth=lw
            )
            ax.add_patch(circ)
        elif t == "ARC":
            s_deg = ent["start_deg"]
            e_deg = ent["end_deg"]
            if e_deg <= s_deg:
                e_deg += 360.0
            thetas = np.radians(np.linspace(s_deg, e_deg, 64))
            xs = ent["cx"] + ent["r"] * np.cos(thetas)
            ys = ent["cy"] + ent["r"] * np.sin(thetas)
            ax.plot(xs, ys, color=c, ls=ls, lw=lw)

    ax.set_title(f"{title}\n{subtitle}", fontsize=10.5, fontweight="bold")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, linestyle=":", alpha=0.55)


def main() -> None:
    setup_matplotlib_cn()
    dxf_dir = PROJECT_ROOT / "cad" / "dxf"

    parts = [
        (
            "01_thigh_L2_140mm.dxf",
            build_thigh_dxf(),
            "1) 主动臂 AD (L2 = 140.0 mm)",
            "5mm 全碳T300实心无槽 × 2片 | DM4310法兰 6×M3 | D端 Ø10 H7",
        ),
        (
            "02_shank_CE_172.5mm.dxf",
            build_shank_dxf(),
            "2) 小腿杆 CE (L1 = 138.5, L23 = 34.0 mm)",
            "5mm 全碳T300实心无槽 × 2片 | M3508 4×M4 | D/E端 Ø10 H7",
        ),
        (
            "03_aux_link_L3_144.5mm.dxf",
            build_aux_link_dxf(),
            "3) 辅助臂 BE (L3 = 144.5 mm)",
            "5mm 全碳T300实心无槽 × 2片 | 两端统一 Ø10 H7 (SF-1/SF-1F)",
        ),
        (
            "04_chassis_side_plate.dxf",
            build_side_plate_dxf(),
            "4) 机身下包覆侧板 (L4 = 67.5 mm, 45°)",
            "5mm 黑色FR4玻纤板 × 2片 | B1座4×M4直通+Ø8.2 | 双M4限位孔",
        ),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(14, 9.5), dpi=150)
    fig.suptitle(
        "轮腿机器人阶段 3 SolidWorks / CNC 加工 DXF 蓝图总览（单位：mm）",
        fontsize=14,
        fontweight="bold",
    )

    cnc_dir = dxf_dir / "cnc_only"
    cnc_dir.mkdir(parents=True, exist_ok=True)
    for ax, (fname, writer, title, sub) in zip(axes.flat, parts):
        out_dxf = dxf_dir / fname
        writer.save(out_dxf, include_reference=True)
        out_cnc = cnc_dir / fname
        writer.save(out_cnc, include_reference=False)
        render_dxf_to_axis(ax, writer, title, sub)
        print(f"已生成 DXF: {out_dxf} & 纯加工版 {out_cnc} (实体数: {len(writer.entities)})")

    backing_dxf = dxf_dir / "07_b1_backing_plate_304.dxf"
    if backing_dxf.exists():
        shutil.copy2(backing_dxf, cnc_dir / backing_dxf.name)
        print(f"已同步背板切割 DXF 至纯加工目录: {cnc_dir / backing_dxf.name}")

    # 蓝图图例标注
    legend_handles = [
        patches.Patch(color="#1f4e79", label="OUTLINE (外轮廓)"),
        patches.Patch(color="#c0392b", label="HOLES (孔位，碳板铰点统一按 Ø10 H7)"),
        patches.Patch(color="#7f8c8d", label="REFERENCE (电机/B1法兰/限位套参考)"),
    ]
    fig.legend(handles=legend_handles, loc="lower center", ncol=3, fontsize=10, frameon=True)
    plt.tight_layout(rect=[0, 0.04, 1, 0.96])

    fig_path = PROJECT_ROOT / "docs" / "figures" / "07_cad_blueprints.png"
    fig_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(fig_path, bbox_inches="tight")
    plt.close(fig)
    print(f"蓝图预览图已保存至: {fig_path}")


if __name__ == "__main__":
    main()
