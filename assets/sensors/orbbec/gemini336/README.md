# Orbbec Gemini 336

此目录保存 Gemini 336（非 L）官方模型源文件和 MotrixSim 可加载的派生 URDF。原始模型与网格未修改；派生文件只展开 Xacro 并将网格 URI 改为本地相对路径。

## 文件

- `source/urdf/gemini_335_336.urdf.xacro`：Orbbec 官方描述，适用于 Gemini 335/336。
- `source/meshes/gemini335_336/`：上游原始网格，按源目录结构保留。
- `meshes/`：与源文件 SHA-256 一致的网格副本，供派生 URDF 使用。
- `gemini336.urdf`：Xacro 展开后的派生描述，网格路径指向本目录下 `meshes/`。
- `LICENSE`：Orbbec 上游仓库 Apache License 2.0 完整文本。

## 来源与转换

- 上游：[`orbbec/OrbbecSDK_ROS1`](https://github.com/orbbec/OrbbecSDK_ROS1)，提交 `3be4b7f0c2eed8c2537d8980442e47f70e2a9931`。
- 上游描述：[`gemini_335_336.urdf.xacro`](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/urdf/gemini_335_336.urdf.xacro)。
- 转换工具：Xacro 2.1.1。先运行 `xacro source/urdf/gemini_335_336.urdf.xacro -o gemini336.urdf`，再将 `package://orbbec_camera/meshes/gemini335_336/` 替换为 `meshes/`。没有编辑或重建网格。
- MotrixSim 验证：0.10.0 下 `motrixsim.load_model("assets/sensors/orbbec/gemini336/gemini336.urdf")`、`SceneData` 创建及 `forward_kinematic` 均成功。
- 验证日志和 SHA-256 清单：[`outputs/gemini336-import/2026-11-16/`](../../../../outputs/gemini336-import/2026-11-16/)。
