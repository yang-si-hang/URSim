# Gemini 相机资产调研

本文核对 Orbbec Gemini 305 与 Gemini 336 的官方模型候选、网格依赖、许可和 MotrixSim 0.10.0 加载边界。两款相机的官方源文件均已保留、派生 URDF 已生成，且 MotrixSim 0.10.0 加载与前向运动学验证通过。

## 核验结论

| 设备               | 官方描述文件                     | 网格目录                           | 设备匹配                                                                                | 当前状态                             |
| ------------------ | -------------------------------- | ---------------------------------- | --------------------------------------------------------------------------------------- | ------------------------------------ |
| Gemini 336（非 L） | `urdf/gemini_335_336.urdf.xacro` | `meshes/gemini335_336/`，10 个 STL | Orbbec URDF 支持表将共用描述明确映射到 Gemini 335 与 Gemini 336；L 版使用另一份描述文件 | 派生 URDF 已生成，MotrixSim 验证通过 |
| Gemini 305         | `urdf/gemini_305.urdf.xacro`     | `meshes/gemini305/`，7 个 STL      | Orbbec URDF 支持表明确映射到 Gemini 305                                                 | 派生 URDF 已生成，MotrixSim 验证通过 |

核验时 `v2-main` HEAD 为 [`3be4b7f0c2eed8c2537d8980442e47f70e2a9931`](https://github.com/orbbec/OrbbecSDK_ROS1/commit/3be4b7f0c2eed8c2537d8980442e47f70e2a9931)，`main` HEAD 为 [`fb43982e3dffdb165d2e2c20b6623cd35aeff259`](https://github.com/orbbec/OrbbecSDK_ROS1/commit/fb43982e3dffdb165d2e2c20b6623cd35aeff259)。两分支的 336 Xacro 都是 `gemini_335_336.urdf.xacro`，10 个 STL 文件名、大小和 Git blob SHA 全部相同；Xacro 仅有一处实质差异：`camera_link` 的 collision origin 在 `main` 为 `0 0 0`，在 `v2-main` 为 `-0.01587 -0.025 -0.0125`，与该 link visual origin 一致。默认 `main` 没有 Gemini 305 描述，而 `v2-main` 有 `gemini_305.urdf.xacro` 和其网格。两款资产均采用 `v2-main` 固定提交。Gemini 305 的网格目录含 `RGB_L.STL`、`RGB_R.STL`、`USB.STL`、`base_link.STL`、`camera_bottom_screw.STL`、`camera_rear_screw_L.STL`、`camera_rear_screw_R.STL`；336 网格清单见表后说明。

两份文件均声明 `xacro:property` `mesh_path`，使用 `${mesh_path}` 构造 STL 路径。网格依赖按上表所属目录引用，没有发现需从仓库外取用的模型网格。MotrixSim 0.10.0 的官方模型构建文档明确列出 MJCF、URDF、USD 的文件加载；文档没有列出 Xacro。对两份 Xacro 使用 Xacro 2.1.1 展开，再将 URDF 的 `package://` 网格前缀替换为资产目录内的相对 `meshes/` 路径；源网格逐字节保留。Gemini 305 的上游目录含 7 个 STL，描述文件实际引用其中 5 个，保留并核验了全部 7 个。两台相机的派生 URDF 均在 MotrixSim 0.10.0 成功加载、创建 `SceneData` 并完成前向运动学。

## main 与 v2-main 的 Gemini 336 差异

核对的 `main` HEAD 是 [`fb43982e3dffdb165d2e2c20b6623cd35aeff259`](https://github.com/orbbec/OrbbecSDK_ROS1/commit/fb43982e3dffdb165d2e2c20b6623cd35aeff259)，`v2-main` HEAD 是 [`3be4b7f0c2eed8c2537d8980442e47f70e2a9931`](https://github.com/orbbec/OrbbecSDK_ROS1/commit/3be4b7f0c2eed8c2537d8980442e47f70e2a9931)。两边都有 `gemini_335_336.urdf.xacro`，且 10 个网格的名字、大小和 Git blob SHA 完全相同。Xacro 仅有一处差异：`camera_link` 的 collision origin 在 `main` 为 `0 0 0`，在 `v2-main` 为 `-0.01587 -0.025 -0.0125`，与 visual origin 相同。本仓库固定使用已核验的 `v2-main` 提交。

## 许可

`OrbbecSDK_ROS1` 的 `v2-main/LICENSE` 为 Apache License 2.0，授予复制与分发权限。上游目录内没有发现针对这两份模型或对应网格的单独许可文件。两款相机目录均保留完整 `LICENSE` 文本和固定上游提交标识。

## 后续处理

Gemini 336 与 Gemini 305 源资产和派生 URDF 分别保存在型号目录中。转换命令、运行日志及 SHA-256 清单见 [`outputs/gemini336-import/2026-11-16/`](../../outputs/gemini336-import/2026-11-16/) 和 [`outputs/gemini305-import/2026-11-16/`](../../outputs/gemini305-import/2026-11-16/)。

## 官方依据

- [Orbbec ROS Wrapper 文档：设备与 URDF 支持表](https://orbbec.github.io/OrbbecSDK_ROS1/en/source/camera_devices/1_overview/introduction.html)：列明 Gemini 305 与 `gemini_305.urdf.xacro`、Gemini 336 与 `gemini_335_336.urdf.xacro` 的对应关系，并区分 L 系列。
- [Gemini 305 Xacro（已核验提交）](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/urdf/gemini_305.urdf.xacro)：定义 `${mesh_path}` 并引用 `meshes/gemini305/`。
- [Gemini 305 模型说明（v2-main）](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/urdf/gemini_305.urdf.xacro)：包含 305 描述；该文件默认 `main` 分支没有。
- [Gemini 335/336 Xacro（已核验提交）](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/urdf/gemini_335_336.urdf.xacro)：定义 `${mesh_path}` 并引用 `meshes/gemini335_336/`。
- [Orbbec ROS Wrapper 许可证（已核验提交）](https://github.com/orbbec/OrbbecSDK_ROS1/blob/3be4b7f0c2eed8c2537d8980442e47f70e2a9931/LICENSE)：Apache License 2.0。
- [MotrixSim 0.10.0 程序化模型构建文档](https://motrixsim.readthedocs.io/en/v0.10.0/user_guide/main_function/model_building.html)：记载 `msd.from_file` 对 MJCF、URDF、USD 资产的加载支持。
