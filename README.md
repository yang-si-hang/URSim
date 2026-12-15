# URSim

URSim 用于搭建实验室 UR 设备对应的仿真场景，为其他项目中的算法提供验证环境。算法代码暂不迁入本仓库，也暂不在本仓库中对齐算法接口。目标设备包括两台 UR10e、一台 UR3e、Orbbec Gemini 336/305 相机及 Robotiq 2F-85 夹爪；仿真运行时固定为 Motrixsim 0.10.0。

## 目录结构

`outputs/` 和 `results/` 是本地运行与归档目录。文档中指向这两个目录的链接需要对应的本地文件，克隆仓库后不会自动获得这些产物。

- `assets/robots/ur/`：UR10e 与 UR3e 机器人资产。
- `assets/robots/grippers/`：末端夹爪资产。
- `assets/sensors/`：相机等传感器共享资产。
- `assets/scenes/`：场景组合。
- `assets/objects/`、`assets/common/`：可复用环境物体和共享资源。
- `check/`：项目统一质量检查入口。
- `tasks/`：场景任务配置，不存储重复模型。
- `scripts/`、`tests/`：场景操作入口与结构检查。
- `wiki/`：设计与实施计划。

## 资产状态

Menagerie 的 UR10e 与 Robotiq 2F-85 原样资产已导入；UR3e 与 Gemini 336/305 的官方源资产和派生 URDF 均已导入。当前 UR 工作单元正式场景包含一台 UR10e、一台 UR3e、各自圆盘夹具、UR10e 末端 Robotiq 2F-85，以及安装在 UR3e 末端夹具上的 Gemini 336；另在 UR3e `tool0` 上添加了按 2026-11-20 手眼结果配置的 640 × 480 虚拟相机。第二台 UR10e 与 Gemini 305 尚未放入该场景。用户已确认光学平台孔阵列和材质外观、机器人及圆盘夹具位置、UR3e 圆盘安装方式，以及 Gemini 336 末端夹具和相机的孔位/贴合关系。两台机器人的控制器 base XY 与 yaw 已确认：UR10e −90°、UR3e +90°；UR10e 法兰上的 Robotiq 安装方向、孔位和贴合已确认。base 高度按台面上表面 0.8 m 加圆盘厚度 0.02 m 推导为约 0.82 m 世界高度，是当前接受安装模型的参数，不是独立实测值。用户可运行 `scripts/edit_robot_poses.py` 以顶视图编辑器调整预览摆位，再启动 MotrixSim 三维预览。

速度命令限幅和 MotrixSim 物理速度约束边界见[UR 控制设计](wiki/design/ur-control.md)；UR10e 与 Robotiq 资产源目录比对记录见[资产审核记录](results/asset-source-audit/2026-11-18/README.md)。完整入口见[项目文档索引](INDEX.md)。
