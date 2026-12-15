# Gemini 336 wrist fixture

该资产由用户提供的 `Gemini 336 wrist fixture-v1.STL` 原样复制而来，SHA-256 为 `074989f24831b31f4952935dc45245309266657f1be9078b61e45e474a47203d`。STL 不携带单位；按 SolidWorks 常见毫米导出方式解释，包围盒尺寸为 X=75 mm、Y≈121.831 mm、Z≈41.016 mm。

`gemini336_wrist_fixture.xml` 是 MotrixSim 入口，按毫米转米缩放 0.001。兼容网格位于 `motrixsim/` 子目录；它只替换原始二进制 STL 的 80 字节 `solid` 文件头，三角形网格数据完全相同。原始 STL 保留不变。运行 `.venv/bin/python scripts/prepare_fixture_meshes.py` 可重建兼容副本。

用户确认该夹具由其自行设计构建并用于本项目，不依赖第三方模型许可证。

该 fixture 为 3D 打印光固化白色树脂件。MotrixSim 使用白色非金属、高粗糙度材质呈现。

动力学近似采用用户给定质量 50 g。质心和惯性由闭合 STL 三角网格的有向体积积分得到，并将质量均匀分配到网格实体体积；几何计算包含真实凹凸和空腔，不使用包围盒长方体近似。相对 XML 根坐标的质心为 `[0.00458728, 0.03745430, 0.01411455]` m；惯性张量以根坐标轴表达并取质心为参考，具体算法、网格体积和矩阵见[fixture 网格质量属性计算记录](../../../../results/gemini336-physical-properties/2026-11-18/fixture-inertias.md)。质量来自用户给定值，质心与惯性是均匀网格质量假设下的几何计算，不是实测参数。

## 安装基准坐标

安装面位于 STL 原坐标 XY 平面，四个 UR 安装孔中心为 `(12.322, 12.322, 0)`、`(47.678, 12.322, 0)`、`(12.322, 47.678, 0)`、`(47.678, 47.678, 0)` mm，孔阵列中心为 `(30, 30, 0)` mm。资产 XML 将 fixture link 原点固定在该孔阵列中心，视觉与碰撞网格通过 geom 平移 `[-30,-30,0] mm` 对齐；原始 STL 不变。

UR10e 挂接配置已由用户确认：fixture `Z=7 mm` 平面与 UR10e `flange` 表面贴合；fixture `-Z` 对齐 flange `+Z`，fixture `+Y` 对齐 flange `-Y`（绕 flange X 轴旋转 180°）。fixture 孔阵列中心原点相对 flange 原点沿 flange `+Z` 平移 `7 mm`。用户已在 MotrixSim 预览中确认安装位置无干涉。UR10e MJCF 未建模 flange 安装孔，仿真碰撞几何不表示法兰孔洞。

Gemini 336 第二实例安装在倾斜板另一侧的 45 mm 孔对上。相机背部孔中心与 fixture 孔中心配准，光轴相对 flange `+Z` 的点积约为 `0.9397`；用户已确认相机姿态、孔位及接触面贴合。测量与位姿见 [UR10e 末端安装说明](../../../../wiki/design/ur-simulation.md#gemini-336-腕部安装)。
