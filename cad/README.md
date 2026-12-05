# CAD 机械设计与加工文件目录 (cad)

本目录用于管理轮腿机器人阶段 3 的三维建模与加工图纸：

- `dxf/`：最终定稿 2D 切割图（标准 ASCII R12 DXF，单位 mm）：
  - `01~03`（5mm 全碳 T300 实心无槽 + 统一 `Ø10 H7` 衬套孔，小腿 C 端中心避让孔 `Ø26.5 mm`）
  - `04_chassis_side_plate.dxf`（5mm 黑色 FR4 玻纤板 + B1 4×M4 直通孔群 + 双 M4 限位孔）
  - `07_b1_backing_plate_304.dxf`（2.0mm 304 不锈钢背板）
  - **`dxf/cnc_only/`（直接发给 CNC / 激光切工厂下单）**：自动剔除 `REFERENCE` 参考图层后的纯加工轮廓与孔位 DXF 打包目录，防止商家误切参考圆。
- `b1_housing/`：由 [scripts/09_generate_b1_housing_cad.py](../scripts/09_generate_b1_housing_cad.py) 生成的 B1 铝合金支撑座（`06_b1_housing_6061.step`）与 304 背板（`07_b1_backing_plate_304.step`）。
- `chassis/`：由 [scripts/06_generate_chassis_cad.py](../scripts/06_generate_chassis_cad.py) 自动生成的 3D 打印左右敞开轻量化中框（已带 B1 背板避让浅槽）：
  - `05_chassis_3d_print.step`：B-Rep 实体，直接拖入 SolidWorks 与 `04_chassis_side_plate` 装配；
  - `05_chassis_3d_print.stl`：水密三角网格，可直接导入 Bambu Studio / Cura 等切片软件打印。
- `step/`（本地自行放入）：存放下载的官方外购件 `.STEP` 模型（M3508/C620、DM-J4310、CtrBoard-H7、新版 100mm 承重轮、10mm 抱紧铝联轴器等）。
- `sw_project/`（本地自行保存）：存放 SolidWorks 零件 `.SLDPRT` 与装配体 `.SLDASM` 文件。

一键生成/更新全部最终定稿 CAD 图纸与预览图：

```powershell
.\.venv\Scripts\python.exe scripts/05_generate_cad_dxf.py
.\.venv\Scripts\python.exe scripts/09_generate_b1_housing_cad.py
.\.venv\Scripts\python.exe scripts/06_generate_chassis_cad.py
```
