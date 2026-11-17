# 机器人、夹爪与相机资产导入计划

本计划把实验室 UR 工作单元所需设备模型导入 URSim，并逐项确认资产许可、原始文件完整性及 Motrixsim 0.10.0 加载能力。上游资产和网格保持原样；运行时不接受上游描述格式时，可生成派生描述并记录转换过程，保留源文件。

## 范围

- 两台 UR10e：共享一个型号资产，由场景引用两次。
- 一台 UR3e。
- Robotiq 2F-85 夹爪。
- Orbbec Gemini 336 与 Gemini 305 相机。
- 不迁入算法实现，不在此计划中对齐算法接口。

## 实施步骤

### 1. 固定运行时并核实加载边界

- [x] 将 `pyproject.toml` 的 Motrixsim 版本固定为 `0.10.0`，同步根目录 `.venv`。
- [x] 对 Motrixsim 0.10.0 的官方文档和本地包接口进行核实，记录支持格式和加载入口。
- [ ] 先使用现有 UR10e MJCF 做最小加载验证，确认资产文件无需转换即可加载。
- [ ] 若 MJCF 不受支持或需修改资产才能加载，暂停该类资产导入，并更新设计决策；不得在本计划内自行转换。

### 2. 补齐 UR 系列机器人资产

- [x] UR10e：采用本地 MuJoCo Menagerie `universal_robots_ur10e` 原始目录，包含 MJCF、网格和 BSD-3-Clause 许可。
- [ ] 对照源目录核验 UR10e 文件完整性与一致性；确认 Motrixsim 0.10.0 加载结果。
- [x] UR3e：从 Universal Robots 官方描述仓库固定提交取得 UR3e Xacro、配置、引用网格和许可证；核对完整性及资源引用。
- [x] UR3e：展开官方 Xacro 为 MotrixSim 可加载的派生描述，保留源文件和网格；记录展开参数和本地资源路径处理方式。
- [x] UR3e：在 MotrixSim 0.10.0 下加载派生模型，创建 `SceneData` 并运行前向运动学；记录结果和 SHA-256 清单。

### 3. 导入 Robotiq 2F-85

- [x] 导入本地 MuJoCo Menagerie `robotiq_2f85` 原始目录，保留 BSD-2-Clause 许可、MJCF、网格、图片与说明文件。
- [ ] 对照源目录核验文件完整性与一致性。
- [ ] 在 Motrixsim 0.10.0 下验证独立加载；验证通过后再确定其与 UR 末端法兰的场景组合方式。连接适配不得修改原始夹爪资产。

### 4. 补齐 Gemini 相机资产

- [x] Gemini 336 候选：核对 Orbbec 官方 `OrbbecSDK_ROS1` 仓库 `v2-main/urdf/gemini_335_336.urdf.xacro` 及所引用网格；官方 URDF 支持表明确该文件对应非 L 版 Gemini 336。
- [x] Gemini 305 候选：在官方 `v2-main` 分支核对 `urdf/gemini_305.urdf.xacro` 及所引用网格；默认 `main` 分支没有该型号文件。
- [x] 核实官方仓库 `v2-main/LICENSE` 为 Apache-2.0，并确认模型以 `package://orbbec_camera/meshes/...` 引用同仓库网格；导入时须随资产保留完整许可证文本。
- [x] 可展开官方 Xacro 为派生 URDF；保留原始 Xacro、上游 STL 和许可证，不修改网格。
- [x] Gemini 336：从固定的 Orbbec 上游提交复制原始 Xacro、网格与许可证，记录文件清单及校验值。
- [x] Gemini 336：使用 Xacro 工具展开描述，按上游 `package://` 网格路径调整为可复现的本地相对资源路径；不编辑模型数据或网格。
- [x] Gemini 336：使用 MotrixSim 0.10.0 加载派生 URDF，创建 `SceneData` 并运行前向运动学；保存可复现命令及验证结果。
- [x] Gemini 305：从同一固定上游提交复制原始 Xacro、7 个网格与许可证，记录文件清单及校验值。
- [x] Gemini 305：展开 Xacro 并修正为本地相对网格路径，不编辑模型数据或网格。
- [x] Gemini 305：使用 MotrixSim 0.10.0 加载派生 URDF，创建 `SceneData` 并运行前向运动学，保存可复现命令及结果。

相机候选核验过程及网格清单见[Gemini 相机资产调研](../research/gemini-camera-assets.md)。

### 5. 场景引用与收尾

- [x] 编写资产命令手册，包含 MotrixSim 0.10.0 可视化、转换、加载/运动学检查、日志及哈希核验命令。
- [x] 用户手动检查 UR10e、UR3e、Robotiq 2F-85、Gemini 336 和 Gemini 305 的模型外观、尺度及网格完整性；用户确认资产无问题。
- [ ] 根据手动检查反馈讨论工作单元组装方式；只使用维护者确认的设备位姿和安装关系。
- [ ] 只在机器人与传感器资产加载验证通过后，建立 `assets/scenes/ur_workcell/` 的设备引用。
- [ ] 两台 UR10e 引用同一 UR10e 资产实例文件；UR3e、夹爪和相机分别引用自己的共享资产目录。
- [ ] 设备位姿、相机参数与末端安装关系仅使用维护者确认的数据；未确认值留作场景阻塞项。
- [x] 更新资产 README、根目录 `README.md`、`INDEX.md`、本计划及设计文档中的状态。
- [ ] 全部目标模型的原始资产、许可及必要的已批准派生描述齐全，并可在 Motrixsim 0.10.0 加载后，删除本计划并更新 `wiki/plan/index.md`。

场景组装阶段转由[UR 工作单元场景构建计划](ur-workcell-scene.md)跟踪。

## 已确认来源与约束

- UR10e、Robotiq 2F-85：本机 MuJoCo Menagerie 中已有原始 MJCF 目录；模型目录自带 BSD 许可。
- UR3e：采用 Universal Robots 官方 ROS2 描述仓库 `rolling` 提交 `0eb1a861f7772fceb38510d90fa2f98ec668070c` 的 UR3e Xacro、配置和网格，保留 BSD-3-Clause 许可证；派生 URDF 已通过 MotrixSim 0.10.0 加载及前向运动学验证。
- Gemini 336/305：官方 `OrbbecSDK_ROS1` 的 `v2-main` 分支提供 Xacro 与网格，仓库许可证为 Apache-2.0。两款相机均已生成派生 URDF，并通过 MotrixSim 0.10.0 模型加载及前向运动学验证。
- 当前 `.venv` 已安装 Motrixsim 0.10.0；336 与 305 的加载记录分别见对应 `outputs/<task>/<date>/` 目录。
