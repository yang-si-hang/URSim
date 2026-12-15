# UR3e Gemini 336 base fixture

该资产由用户提供的 `gemini 336 base fixture-v1.STL` 原样复制而来。原始 STL 的 SHA-256 为 `8f6487da3902f791367b32249015d158665b61a929123ae1d0d55bea2c2e9993`；仓库副本校验值相同。

## 尺寸与坐标

STL 不携带单位。按 SolidWorks 常见毫米导出方式解释，网格包围盒为 X=63 mm、Y=54 mm、Z=63 mm。模型本体位于正坐标范围；面积较大的平整安装面位于局部 Y=0，外法线指向 -Y。

## UR3e 法兰装配

STL 顶点坐标原点 `(0, 0, 0)` 位于包围盒角点；四个孔中心在 X/Z 平面关于 `(31.5, 31.5) mm` 对称。安装面坐标系以四孔中心 `(31.5, 0, 31.5) mm` 为原点，+X 沿 STL +X、+Y 沿 STL +Z、+Z 沿 STL -Y。UR3e 官方 URDF 的 ROS `flange` 坐标系较特殊：其物理安装面法线沿 flange +X；预览用接口坐标系表达为 +Z 沿 flange +X。依用户指定，fixture 与 flange 接口原点重合、Y 同向、Z 反向。当前场景用 RPY `[0, 0, -90°]` 和平移 `[0, +31.5, -31.5] mm` 将孔阵列中心放到 flange 原点，并将 fixture 安装面外法线 `-Y` 映射到 flange `-X`。用户已在 MotrixSim 中确认孔位对齐和实体贴合。

运行 `scripts/view_ur_workcell_preview.py --show-fixture-frames` 可比较法兰面与 fixture 安装面坐标系；添加 `--show-raw-stl-frame` 可同时查看 STL 原始顶点轴。螺栓/螺纹约束未建模。

## STL 原点与预览坐标轴

用户 STL 和 `motrixsim/` 兼容副本的顶点坐标均保持原样，XML 中 `<mesh scale="0.001 0.001 0.001">` 将毫米缩放为米。STL 没有显式命名的 CAD 坐标原点；当前网格顶点范围为 X/Z `0…63 mm`、Y `0…54 mm`，所以原始顶点原点 `(0,0,0)` 落在包围盒角点。安装基准不是这个角点，而是四孔中心 `(31.5,0,31.5) mm`。

`--show-fixture-frames` 不改 STL 顶点，而是在预览脚本中临时创建带 RGB 胶囊轴和黄色球原点的 MJCF 坐标标记，通过 MSD `World.attach()` 附到 UR3e `flange` 与 fixture 根 link。fixture 标记在其根 link 坐标内平移到四孔中心，并旋转成安装面坐标（X=STL +X、Y=STL +Z、Z=STL -Y）。UR3e 标记则由 URDF flange frame 旋转到接口坐标（+Z 沿 flange +X）。两标记随用户配置的装配变换显示。加 `--show-raw-stl-frame` 会在 `(0,0,0)` 额外挂原始 STL 轴，以橙/紫/青色显示并用粉色标原点。

视觉材质为白色光固化树脂：白色略暖色 `rgba=[0.96,0.96,0.93,1]`、非金属、粗糙度 0.72。XML 定义基础颜色，预览脚本设置 MotrixSim 的 PBR 参数。

`ur3e_gemini336_base_mount.xml` 按毫米转米的比例缩放 0.001，并引用 `motrixsim/` 中的兼容副本。MotrixSim 0.10.0 会把原始 STL 的 `solid` 头误判为 ASCII STL；兼容副本只替换 80 字节文件头，三角形计数和网格数据逐字节保持不变。原始用户文件保留且不修改。运行 `.venv/bin/python scripts/prepare_fixture_meshes.py` 可重建兼容副本。

用户确认该夹具由其自行设计构建并用于本项目，不依赖第三方模型许可证。实际法兰孔位和机械贴合已由用户目视确认。

动力学近似采用用户给定质量 20 g。质心和惯性由闭合 STL 三角网格的有向体积积分得到，并将质量均匀分配到网格实体体积；几何计算包含真实凹凸和空腔，不使用包围盒长方体近似。质心为 `[0.03150000, 0.01312748, 0.03175845]` m；惯性张量以 STL 坐标轴表达并取质心为参考，具体算法、网格体积和矩阵见[fixture 网格质量属性计算记录](../../../../results/gemini336-physical-properties/2026-11-18/fixture-inertias.md)。质量来自用户给定值，质心与惯性是均匀网格质量假设下的几何计算，不是实测参数。
