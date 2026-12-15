# 仿真任务

此目录保存任务特有配置。任务引用 `assets/` 中的机器人、场景和物体，不复制共享模型资产。

- [Turn light switch](turn_light_switch/README.md)：light switch 任务场景清单、组合校验、有效场景摘要和查看命令。
- [Turn light switch MCAP 配置](turn_light_switch/recording.yaml)：500 Hz 仿真、10 Hz robot state/action/RGB 冒烟录制配置；执行任务录制前核对时长和 action 关键帧。
- [Turn light switch UR10e +X 0.15 m 双相机录制配置](turn_light_switch/recording_cartesian_x_015.yaml)：录制参数；运动关键帧见同目录 `motion_cartesian_x_015.yaml`。
- [Turn light switch 半速笛卡尔轨迹录制配置](turn_light_switch/recording_cartesian_half_speed.yaml)：UR10e +Z 0.1 m 测试，笛卡尔速度/加速度减半，100 Hz action/state 与双相机 RGB。
- [Turn light switch 在线计算力矩录制配置](turn_light_switch/recording_inverse_dynamics_test.yaml)：UR10e 500 Hz 关节轨迹与在线计算力矩测试，记录力矩分解并采集双相机 RGB。
- [数据集录制配置模板](recording.template.yaml)：复制到任务目录后填写机器人状态/action 目标选择、固定为 0.002 s 的机械臂仿真步长、采样频率和要启用的相机；相机选择独立于机器人状态选择。
