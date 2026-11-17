# UR10e

本目录模型来自本机仓库 `mujoco_menagerie/universal_robots_ur10e`，包含该目录的 MJCF、网格资源、图片、变更记录及 BSD-3-Clause 许可。资产按原样保存；场景预览中的材质覆盖不写回此目录。

上游说明：简化的 Universal Robots UR10e MJCF 描述，源自 ROS-Industrial 公开 URDF；上游要求 MuJoCo 2.3.3 或更高版本。原始资产目录整体复制，未修改网格或模型文件。

模型入口：`scene.xml`（包含地面和场景环境），`ur10e.xml`（机器人模型）。场景脚本从 `ur10e.xml` 加载机器人，再与夹爪及场景对象组合；MotrixSim 0.10.0 单体加载和工作单元组合均已验证。组合预览日志见 `outputs/ur-workcell-scene/2026-11-16/pose-editor-preview.log`。
