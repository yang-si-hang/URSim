# Orbbec Gemini 305

此目录保存 Gemini 305 官方模型源文件和 MotrixSim 可加载的派生 URDF。上游 Xacro 与 STL 均保持原样；派生描述只展开 Xacro 并将网格 URI 改为本地相对路径。

## 文件

- `source/urdf/gemini_305.urdf.xacro`：Orbbec 官方模型描述。
- `source/meshes/gemini305/`：上游目录中的 7 个原始 STL。
- `meshes/`：7 个源网格的副本，派生 URDF 实际引用其中 5 个。
- `gemini305.urdf`：展开后的派生 URDF。
- `LICENSE`：Orbbec 上游仓库 Apache License 2.0 完整文本。

## 来源与转换

- 上游：[`orbbec/OrbbecSDK_ROS1`](https://github.com/orbbec/OrbbecSDK_ROS1)，提交 `3be4b7f0c2eed8c2537d8980442e47f70e2a9931`。
- 上游描述：[`gemini_305.urdf.xacro`](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/urdf/gemini_305.urdf.xacro)。
- 转换工具：Xacro 2.1.1。运行 `xacro source/urdf/gemini_305.urdf.xacro -o gemini305.urdf`，再将 `package://orbbec_camera/meshes/gemini305/` 替换为 `meshes/`。未编辑或重建 STL。
- MotrixSim 验证：0.10.0 下 `motrixsim.load_model("assets/sensors/orbbec/gemini305/gemini305.urdf")`、`SceneData` 创建及 `forward_kinematic` 均成功。
- 验证记录：[`outputs/gemini305-import/2026-11-16/`](../../../../outputs/gemini305-import/2026-11-16/)。
