# UR10e

本目录模型来自本机仓库 `mujoco_menagerie/universal_robots_ur10e`，包含该目录的 MJCF、网格资源、图片、变更记录及 BSD-3-Clause 许可。项目 MJCF 保留上游网格和主体惯性；另增加 `flange`/`tool0` 空 frame，并将未知的关节粘性阻尼和摩擦损失设为 0。此零值是当前仿真假设，不代表真机实测为零。

上游说明：简化的 Universal Robots UR10e MJCF 描述，源自 ROS-Industrial 公开 URDF；上游要求 MuJoCo 2.3.3 或更高版本。上游网格未修改；项目 MJCF 局部调整见本说明和变更记录。

模型入口：`scene.xml`（包含地面和场景环境），`ur10e.xml`（机器人模型）。场景脚本从 `ur10e.xml` 加载机器人，再与夹爪及场景对象组合；MotrixSim 0.10.0 单体加载和工作单元组合均已验证。组合验证结果见 [工作单元场景验收](../../../../wiki/design/ur-simulation.md#工作单元场景验收)。

工作单元默认保留 MJCF 的位置伺服 actuator。选择力矩模式时，场景构建器只在内存中将六个 UR 位置 actuator 替换为 motor actuator；资产文件不因控制模式而改写。motor 的控制范围与力矩范围按项目 [`joint_effort_limits.yaml`](../joint_effort_limits.yaml) 配置。
