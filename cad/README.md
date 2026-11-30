# CAD 机械设计与加工文件目录 (cad)

本目录用于管理轮腿机器人阶段 3 的三维建模与加工图纸：

- `dxf/`：由 [scripts/05_generate_cad_dxf.py](../scripts/05_generate_cad_dxf.py) 自动生成的高精度 2D 草图（标准 R12 DXF，单位 mm），可直接导入 SolidWorks 拉伸成零件，或直接外发 CNC 切割。
- `chassis/`：由 [scripts/06_generate_chassis_cad.py](../scripts/06_generate_chassis_cad.py) 自动生成的 3D 打印上层机身箱体：
  - `05_chassis_3d_print.step`：B-Rep 实体，直接拖入 SolidWorks 与 `04_chassis_side_plate` 装配；
  - `05_chassis_3d_print.stl`：水密三角网格，可直接导入 Bambu Studio / Cura 等切片软件打印。
- `step/`（本地自行放入）：存放下载的官方外购件 `.STEP` 模型（大疆 M3508/C620、达妙 DM-J4310、达妙 DM-MC02 主控板等）。
- `sw_project/`（本地自行保存）：存放 SolidWorks 零件 `.SLDPRT` 与装配体 `.SLDASM` 文件（注意大体积二进制 CAD 文件建议按需加入 `.gitignore` 或仅保留核心版本）。

生成/更新 DXF 草图、机身 STEP/STL 与蓝图预览：

```powershell
.\.venv\Scripts\python.exe scripts/05_generate_cad_dxf.py
.\.venv\Scripts\python.exe scripts/06_generate_chassis_cad.py
```
