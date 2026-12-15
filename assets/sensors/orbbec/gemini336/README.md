# Orbbec Gemini 336

此目录保存 Gemini 336（非 L）官方模型源文件和 MotrixSim 可加载的派生 URDF。原始模型与网格未修改；派生文件只展开 Xacro 并将网格 URI 改为本地相对路径。

## 文件

- `source/urdf/gemini_335_336.urdf.xacro`：Orbbec 官方描述，适用于 Gemini 335/336。
- `source/meshes/gemini335_336/`：上游原始网格，按源目录结构保留。
- `meshes/`：与源文件 SHA-256 一致的网格副本，供派生 URDF 使用。
- `gemini336.urdf`：Xacro 展开后的派生描述，网格路径指向本目录下 `meshes/`。
- `LICENSE`：Orbbec 上游仓库 Apache License 2.0 完整文本。

## 近似刚体质量属性

派生 `gemini336.urdf` 的 `camera_link` 使用整机质量 0.099 kg；数值来自 Orbbec 官方 Gemini 336 产品规格。质心与惯性张量不是官方提供或确认的参数：它们按 `meshes/camera_link.STL` 外壳封闭网格计算几何体积质心和均匀实体惯性，并将 0.099 kg 整机质量均匀分配到该外壳体积。该简化忽略内部组件质量分布，供当前仿真负载建模使用，不代表设备内部真实质心/惯量，也不修改官方 Xacro 与网格。计算方法、坐标变换和结果见 [`results/gemini336-physical-properties/2026-11-18/`](../../../../results/gemini336-physical-properties/2026-11-18/)。

## 来源与转换

- 上游：[`orbbec/OrbbecSDK_ROS1`](https://github.com/orbbec/OrbbecSDK_ROS1)，提交 `3be4b7f0c2eed8c2537d8980442e47f70e2a9931`。
- 上游描述：[`gemini_335_336.urdf.xacro`](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/urdf/gemini_335_336.urdf.xacro)。
- 转换工具：Xacro 2.1.1。先运行 `xacro source/urdf/gemini_335_336.urdf.xacro -o gemini336.urdf`，再将 `package://orbbec_camera/meshes/gemini335_336/` 替换为 `meshes/`。没有编辑或重建网格。
- MotrixSim 验证：0.10.0 下 `motrixsim.load_model("assets/sensors/orbbec/gemini336/gemini336.urdf")`、`SceneData` 创建及 `forward_kinematic` 均成功。
- 验证日志和 SHA-256 清单：[`results/gemini336-import/2026-11-16/`](../../../../results/gemini336-import/2026-11-16/)。

## UR3e 末端装配

工作单元场景将 `camera_link` 固定连接到 UR3e Gemini 336 base fixture。夹具两个小孔是沿 STL +Z 方向的通孔，孔轴线在 XY 平面的位置约为 `(9,48.5)` mm 与 `(54,48.5)` mm；夹具安装板占据 Z=`29…31.5` mm，朝 +Z 的安装面位于 Z=`31.5` mm。相机后孔在 `camera_link` 坐标约为 `(-25.77,-47.5,0)` mm 与 `(-25.77,-2.5,0)` mm。`scene.yaml` 中的相机位姿是相对于夹具根坐标系 `gemini336_base_fixture` 的 `camera_link` 根坐标位姿：平移 `[0.0565, 0.0485, 0.05727]` m、RPY `[-90°, -90°, 0°]`。该变换使两对孔轴线重合、相机 +X 朝离开夹具；相机后表面位于 fixture Z=`31.5` mm，与安装面接触。孔中心对齐误差约为 `4e-8` m。

平移从安装面上的孔心中点求得：夹具目标点 `p_f=[0.0315,0.0485,0.0315]` m；相机后孔中点 `p_c=[-0.02577,-0.025,0]` m。给定 RPY 的旋转矩阵为 `R=[[0,1,0],[0,0,1],[1,0,0]]`，于是 `t=p_f-R p_c=[0.0565,0.0485,0.05727]` m。此前误用夹具孔道厚度中点 Z=`30.25` mm 作为安装面，导致相机插入夹具 1.25 mm；现改用真实表面 Z=`31.5` mm。

MotrixSim 预览将相机主壳体显示为黑色哑光塑料（非金属、高粗糙度）。工作单元预览保留根 `camera_link` 壳体；从内存模型中移除所有 URDF 子 link 的视觉和碰撞网格。子 link 中的 `camera_left_ir_frame` 红褐色代理网格会呈现为夹具上的红色螺栓，因此不加入预览。原始 URDF、网格和 fixture STL 均未修改。

为刚性装配，预览会在内存中清除 `camera_link` 的 URDF 根自由关节。URDF 子 link 的传感器 frame 网格不用于展示相机外壳；它们会被排除，以免在夹具上显示成额外螺栓。源 URDF 与原始网格都没有改写。清洁预览命令：`.venv/bin/python scripts/view_ur_workcell_preview.py`。仅需查看坐标轴时再添加 `--show-fixture-frames`。

## 第二台相机：UR10e wrist fixture

工作单元还加载此 URDF 的第二个独立实例，并固定在 UR10e Gemini 336 wrist fixture 的斜板反面。安装变换将 `camera_link` 后部 45 mm 孔对映射到 fixture 的同距孔对；相机 +X 光轴相对 UR10e flange +Z 的点积为 0.9397。实测/拟合坐标和挂接变换见[UR10e 末端安装说明](../../../../wiki/design/ur-simulation.md#gemini-336-腕部安装)。
