# Turn light switch

摘要：此任务目录保存 light switch 任务特有的场景参数，并引用共享 socket 模型。

`scene.yaml` 是 URSim 自有参数清单，不是 MotrixSim 原生场景文件。`scene_manifest.py` 按基础场景加任务实体增量解析清单，`validate_scene.py` 校验组合并输出有效实体及配置来源摘要；预览入口使用同一解析器。校验会检查任务/基础坐标系及单位一致、开关绝对位置范围留在工作台边界内、`JNT_socket_switch` 隶属 `B_socket_switch`，以及关节初始/目标角为有限数值。任务复用 `../../assets/scenes/ur_workcell/scene.yaml` 中已组装的工作单元，并引用 `../../assets/objects/socket/socket.xml`。位姿以 optical_table 坐标系表示，原点为台面上表面中心。`preview_pose_in_world` 是名义位姿，当前为 `[0.05, 0.45, 0.043]` m、yaw `0`，不代表实验室实测。`pose_randomization.enabled` 控制是否随机化；开启时，位置从 optical_table 坐标系下的绝对范围采样，当前 X `[-0.553814259, -0.003814259]` m、Y `[0.316682360, 0.466679654]` m、Z `[0.043, 0.043]` m，yaw `[-10°, 30°]`；关闭时直接使用名义位姿。Z、roll 和 pitch 固定。已确认摇臂初始角 `0.066323 rad` 对应开关断开；闭合目标角 `-0.066323 rad` 已由维护者目视检查后接受并写入 `target_joint_position_rad`。socket 模型没有电气通断逻辑，闭合语义依据维护者确认。运行和检查命令见[commands.md](commands.md)。

[`recording.yaml`](recording.yaml) 提供该任务的 MCAP 录制配置，仿真步长固定为 0.002 秒（500 Hz），robot state、action 和两台 RGB 相机频率为 10 Hz。相机选择独立于 `robots` 的状态通道选择；分辨率、内参和畸变参数由基础工作单元场景清单提供。该文件是 10 秒冒烟配置，正式任务运行前应核对时长和 action 关键帧。

本次 UR10e +X 0.15 m 轨迹配置位于 [`recording_cartesian_x_015.yaml`](recording_cartesian_x_015.yaml)，启用 UR3e 与 UR10e Gemini 336 虚拟相机，robot state、action 和图像均为 10 Hz；对应 episode 见 `outputs/turn_light_switch/2026-11-25/6e031956ad7546ac90b2aab806552ccb.mcap`。

运动指令独立保存在 [`motion_cartesian_x_015.yaml`](motion_cartesian_x_015.yaml)，录制配置通过 `motion_file` 引用。录制配置只管理场景、时长、通道频率、相机与 torque 记录开关。
