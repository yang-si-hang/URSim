# 项目脚本

此目录保存场景预览、机器人控制、位姿编辑和资产生成入口。完整项目命令及操作说明见[项目命令与运行说明](visualize-assets.md)。

- [view_ur_workcell_preview.py](view_ur_workcell_preview.py)：从场景清单组装工作单元并打开临时布局预览。
- [control_ur10e.py](control_ur10e.py)：设置 UR10e 六关节位置目标及 Robotiq 2F-85 0–255 开合位置目标。
- [edit_robot_poses.py](edit_robot_poses.py)：编辑机器人预览位置和朝向。
- [generate_optical_table_mesh.py](generate_optical_table_mesh.py)：按场景参数生成带孔光学平台网格。
