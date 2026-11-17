# URSim

URSim 用于搭建实验室 UR 设备对应的仿真场景，为其他项目中的算法提供验证环境。算法代码暂不迁入本仓库，也暂不在本仓库中对齐算法接口。目标设备包括两台 UR10e、一台 UR3e、Orbbec Gemini 336/305 相机及 Robotiq 2F-85 夹爪；仿真运行时固定为 Motrixsim 0.10.0。

## 目录结构

- `assets/robots/ur/`：UR10e 与 UR3e 机器人资产。
- `assets/robots/grippers/`：末端夹爪资产。
- `assets/sensors/`：相机等传感器共享资产。
- `assets/scenes/`：场景组合。
- `assets/objects/`、`assets/common/`：可复用环境物体和共享资源。
- `tasks/`：场景任务配置，不存储重复模型。
- `scripts/`、`tests/`：场景操作入口与结构检查。
- `wiki/`：设计与实施计划。

## 资产状态

Menagerie 的 UR10e 与 Robotiq 2F-85 原样资产已导入；UR3e 与 Gemini 336/305 的官方源资产和派生 URDF 均已导入。用户已检查单体资产并确认无问题。当前场景暂不导入 Gemini 相机，包含一台 UR10e、一台 UR3e、各自圆盘夹具和法兰直连的 Robotiq 2F-85。光学平台已生成含 58 × 38 个 M6 通孔的可视网格，顶面为抛光金属外观，四周、底部和孔壁为黑色哑光涂层；圆盘夹具和 UR10e 预览使用阳极氧化铝材质，UR3e 保留原始蓝、灰、黑配色。两台机器人 XY 位置及初始关节角已确认，基座朝向和夹具实际紧固细节仍待确认。用户可运行 `scripts/edit_robot_poses.py` 以顶视图编辑器调整预览摆位，再启动 MotrixSim 三维预览。

详细进度见 [资产导入计划](wiki/plan/import-robot-camera-assets.md) 和 [项目文档索引](INDEX.md)。
