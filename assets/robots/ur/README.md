# UR 机器人资产

机器人模型按型号归档；单个模型目录随附其原始说明及许可。

- [关节速度限制](joint_velocity_limits.yaml)：UR3e 控制器位置目标变化率限制；不代表 MotrixSim 物理关节速度硬限制。
- [关节力矩限制](joint_effort_limits.yaml)：UR10e、UR3e 项目仿真控制限幅，依据官方 ROS 2 robot description 的 joint `max_effort`。
- [关节力矩 PD 增益](joint_torque_gains.yaml)：UR10e、UR3e 的力矩级 PD 对照增益及在线计算力矩反馈增益配置。

- [UR10e](ur10e/README.md)：MuJoCo Menagerie MJCF 资产，场景可引用两次对应实验室两台设备。
- [UR3e](ur3e/README.md)：Universal Robots 官方 URDF/Xacro、网格和 MotrixSim 派生 URDF。
- [末端夹爪](../grippers/README.md)：Robotiq 2F-85。
