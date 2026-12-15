# 项目脚本

此目录保存场景预览、机器人控制、位姿编辑和资产生成入口。完整项目命令及操作说明见[项目命令与运行说明](visualize-assets.md)。

- [view_ur_workcell_preview.py](view_ur_workcell_preview.py)：从场景清单正式位姿组装工作单元；默认使用 `base_pose_on_table`，仅显式传入 `--preview-poses` 才加载 `robot_poses.yaml`。查看器的播放回调会锁住载入姿态，预览只用于静态检查。
- 工作单元预览包含按夹具孔位装配的 Gemini 336 模型，并在 UR3e `tool0` 和 UR10e 末端 `flange` 上分别添加 640 × 480 手眼标定虚拟相机。虚拟相机以各自标定父帧使用 `FixedLocal`，并将 Gemini 光学坐标（+Z 前）转换为 Motrix 相机坐标（-Z 前）。从仓库根目录运行 `.venv/bin/python scripts/view_ur_workcell_preview.py --capture-ur3e-camera outputs/ur3e-gemini336-camera/2026-11-20` 或 `--capture-ur10e-camera outputs/ur10e-gemini336-camera/2026-11-20` 捕获对应相机图像；输出目录必须位于仓库 `outputs/` 下。脚本分别保存 `gemini336_camera_raw_overscan.png` 和 Brown–Conrady 处理后的 `gemini336_camera_distorted.png`，畸变参数从场景清单读取。`--camera-look-at-table` 是仅用于 UR3e 诊断捕获的临时朝向覆盖，不更改场景中的标定外参。
- 手动检查末端相机坐标系：`.venv/bin/python scripts/view_ur_workcell_preview.py --show-fixture-frames`。会显示 UR10e 实体相机光学帧（粉/青/黄轴）和标定帧 C（橙/青/红轴），以及末端 fixture 帧；红、绿、蓝分别为 XYZ，球标记原点。UR3e fixture 的接口检查仍可用同一选项。加 `--show-raw-stl-frame` 可同时显示 STL 顶点坐标系（橙/紫/青轴，粉色原点）。
- [prepare_fixture_meshes.py](prepare_fixture_meshes.py)：为 MotrixSim 生成三个用户 STL 的兼容副本；只规范文件头，原始 STL 和三角形数据保持不变。
- [control_ur10e.py](control_ur10e.py)：提供 UR10e/UR3e 关节位置目标入口和底层力矩接口。CLI 按 0.002 s 步长驱动 motor actuator。两台机械臂默认使用 `assets/robots/ur/joint_torque_gains.yaml` 中配置的在线计算力矩反馈增益。默认选中 UR10e，可用 `--robot ur3e` 选择 UR3e。未选中的一臂跟踪场景初始姿态。Robotiq 2F-85 命令仍控制 UR10e 夹爪。控制器不硬裁剪实际关节速度。
- [ur_controller.py](ur_controller.py)：正式运行控制的唯一公共门面。`URController.step()` 接收关节或笛卡尔位置参考；启用导纳时先修正笛卡尔参考，再经 DLS IK、在线计算力矩、effort 限幅和 motor actuator 写入。导纳不生成并行力矩路径。
- [validate_ur10e_critical_damping_load_fast.py](validate_ur10e_critical_damping_load_fast.py)：在仅含 UR10e 的无碰撞隔离环境中测试 0/0.5/1.0 kg tool0 合成负载和六轴 90% 官方速度目标快速轨迹；结果保存至 `outputs/ur-torque-control/<date>/`。
- [evaluate_ur10e_torque_dynamics.py](evaluate_ur10e_torque_dynamics.py)：在仅包含 UR10e 和地面的隔离场景中，按每关节最高速度比例执行单关节五次轨迹，记录力矩、实际速度、实际加速度、跟踪误差和接触数。结果保存至仓库 `outputs/ur-torque-control/<date>/`。
- [evaluate_ur3e_gain_sensitivity.py](evaluate_ur3e_gain_sensitivity.py)：基于 UR3e 当前 YAML 增益，独立或成对缩放 Kp/Kd，比较小目标响应的末态误差、速度、峰值力矩和饱和。结果保存至仓库 `outputs/ur-torque-control/<date>/`。
- [evaluate_ur3e_critical_damping_gains.py](evaluate_ur3e_critical_damping_gains.py)：在零位无碰撞 UR3e 场景中，按关节空间惯量和 ζ=1 计算 Kp/Kd，并测试阶跃响应。结果保存至 `outputs/ur-torque-control/<date>/`。
- [validate_ur3e_critical_damping_gains.py](validate_ur3e_critical_damping_gains.py)：验证按零位关节空间惯量和 ζ=1 计算的 UR3e Kp/Kd，覆盖单轴、多轴和非零初始姿态的小目标响应；结果保存至仓库 outputs 目录。
- [validate_ur3e_critical_damped_operating_range.py](validate_ur3e_critical_damped_operating_range.py)：继续验证 UR3e 惯量比例临界阻尼候选，覆盖多速度/幅值轨迹、六轴同步、工作单元接触和合成 tool0 负载变化；结果保存至仓库 outputs 目录。
- [validate_ur3e_kp300_fast_payload.py](validate_ur3e_kp300_fast_payload.py)：把 UR3e 惯量比例临界阻尼候选的最大 Kp 提至 300 Nm/rad，仅复测快速轨迹与 0.5/1.0 kg 合成负载，并与 Kp_max=200 基线比较；结果保存至仓库 outputs 目录。
- [validate_ur3e_kp500_fast_payload.py](validate_ur3e_kp500_fast_payload.py)：把 UR3e 惯量比例临界阻尼候选的最大 Kp 提至 500 Nm/rad，仅复测快速轨迹与 0.5/1.0 kg 合成负载，并与 Kp_max=300 基线比较；结果保存至仓库 outputs 目录。
- [validate_ur_torque_remaining.py](validate_ur_torque_remaining.py)：检查 UR3e 的 1/2/4 ms 步长与 20 s 运行、零反馈行为、UR10e 六轴正向目标映射及工作单元现有接触下的 500 Hz 响应；结果保存至仓库 outputs 目录。
- [validate_ur3e_extended_motion_contact.py](validate_ur3e_extended_motion_contact.py)：在三个姿态测试 UR3e ±0.5/±1.0 rad 目标，在隔离合成球场景和当前工作单元测试接触进入、保持、退出及重复轨迹响应；结果保存至 `outputs/ur-torque-control/<date>/`。
- [validate_ur3e_long_hold_payload_range.py](validate_ur3e_long_hold_payload_range.py)：表征 UR3e ±1.5 rad 大范围轨迹、折叠/替代姿态下合成负载的 20 s 保持，以及大范围轨迹限幅后的目标回落与恢复；结果保存至 `outputs/ur-torque-control/<date>/`。
- [validate_ur_torque_long_workcell.py](validate_ur_torque_long_workcell.py)：将完整工作单元现有 500 Hz UR3e 小目标往返测试延长到 60 s，记录状态误差、接触/wrench 和带测量开销的本机运行因子。
- [validate_ur_final_gains_cycle.py](validate_ur_final_gains_cycle.py)：以当前 YAML 默认增益和 2 ms 步长，分别验证 UR10e/UR3e 20 s 六轴正弦位置参考响应及 1 s 回零稳定性。
- [audit_ur_dynamics_model.py](audit_ur_dynamics_model.py)：审计静态预览位置模型与 torque workcell 的 MotrixSim 构建、自由度、质量/质心、执行器范围、碰撞体和默认物理参数，并检查重力补偿 PD 的 UR10e 小目标响应。
- [validate_robotiq_position_dynamics.py](validate_robotiq_position_dynamics.py)：在独立无外部负载的 2F-85 模型中执行 0→255→0 位置阶跃，记录 tendon 位置误差、速度、超调、到位时间及 pad 原点间距；结果写入 `outputs/robotiq-position-dynamics/<date>/`。
- [record_dataset.py](record_dataset.py)：正式数据集录制的公共 API，要求显式 YAML 配置并在启动仿真前校验；以 0.002 s 步长执行在线计算力矩，将 action、robot state 和 RGB 写入 MCAP，并在 metadata 保存实际配置快照。诊断录制也通过此模块的 MCAP session API 写入；任务脚本不直接操作 writer。
- [inverse_dynamics.py](inverse_dynamics.py)：用编译空间惯量和双 RNEA 求解 UR10e、UR3e 在线力矩，质量矩阵用于惯量诊断。
- [compute_inverse_dynamics_trajectory.py](compute_inverse_dynamics_trajectory.py)：为 500 Hz 关节轨迹计算期望逆动力学力矩并保存 JSON/CSV 到 outputs/。
- [plan_cartesian_trajectory.py](plan_cartesian_trajectory.py)：将 UR10e 基坐标系直线笛卡尔移动用 DLS IK 转为关节参考轨迹。
- [edit_robot_poses.py](edit_robot_poses.py)：编辑机器人预览位置和朝向。
- [edit_switch_randomization.py](edit_switch_randomization.py)：在工作台俯视图中拖动并保存 light switch 世界 XY 位置随机化范围。
- [generate_optical_table_mesh.py](generate_optical_table_mesh.py)：按场景参数生成带孔光学平台网格。
