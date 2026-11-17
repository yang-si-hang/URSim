# UR 工作单元场景

此目录保存 UR 工作单元场景参数和场景专属配置。场景应引用 `assets/robots/ur/`、`assets/robots/grippers/`、`assets/sensors/` 中的共享资产，不复制上游机器人、夹爪或相机文件。

[scene.yaml](scene.yaml) 是 URSim 自有的高层场景参数清单，记录平台规格、UR10e/UR3e 圆盘夹具及场景实体。机器人 XY 摆位已经确认，基座朝向仍待确认；当前完整正式位姿保持未定。UR10e 和 UR3e 初始关节角已按用户提供值配置。夹具暂按无孔外形建模，UR3e 圆盘厚度暂按 20 mm。圆盘夹具和 UR10e 预览采用阳极氧化铝外观；UR3e 保留原资产的蓝、灰、黑配色。用户可通过 [`robot_poses.yaml`](robot_poses.yaml) 和顶视图编辑器修改预览位姿。此文件不是 MotrixSim 原生场景文件；`scripts/view_ur_workcell_preview.py` 通过 MSD `World.attach()` 组合平台、夹具、机器人和夹爪。预览日志位于 `outputs/ur-workcell-scene/2026-11-16/pose-editor-preview.log`。实施步骤见[UR 工作单元场景构建计划](../../../wiki/plan/ur-workcell-scene.md)。
[scripts/control_ur10e.py](../../../scripts/control_ur10e.py) 提供 UR10e 六关节位置目标及 Robotiq 2F-85 的 0–255 开合命令入口。
