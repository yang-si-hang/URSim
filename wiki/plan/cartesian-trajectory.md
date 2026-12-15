# 笛卡尔轨迹规划器实施计划

摘要：实现与 URScript `movel` 语义匹配的 UR10e 直线笛卡尔轨迹规划入口。

- [x] 固化 RTDE/URScript 与仿真接口的设计契约。
- [x] 增加基坐标系直线位姿采样、DLS IK 连续求解和诊断输出。
- [x] 将规划结果按 100 Hz action 关键帧写入 turn_light_switch 录制配置。
- [x] 录制并检查 0.1 m +Z 轨迹 MCAP 的通道、消息数和时间戳顺序。
- [x] 生成连续 IK 轨迹的关节期望速度，并在每个物理步传入 PD 控制器。
- [x] 将期望速度参考写入 action 消息，重录测试并比较 TCP 跟踪误差。
- [x] 接入完整逆动力学前馈，并比较同一条参考轨迹下的纯 PD 与前馈跟踪。
- [x] 保证时长量化到物理步时轨迹位置连续，并重生成逆动力学输入轨迹。
- [x] 从编译模型空间惯量为 UR10e 及其固定末端负载构建姿态相关质量矩阵。
- [x] 实现关节参考轨迹 500 Hz 时间参数化并计算 `q_des/qd_des/qdd_des`。
- [x] 使用 RNEA 求解离线 `tau_ff`，验证 500 Hz UR10e 轨迹的 JSON/CSV 导出。
- [x] 将前馈、PD 反馈及限幅结果分项记录，并接入笛卡尔测试录制。
- [x] 检查质量矩阵对称正定、静止重力力矩、力矩限幅和减速轨迹跟踪，保存曲线与 MCAP 对比。
- [ ] 扩展到夹爪关节运动耦合、接触力补偿、不同末端负载和多速度轨迹的建模/验证。

## 当前状态

规划器输出可选 500 Hz 的 UR10e 基坐标系关节 `q/qd/qdd` 参考；录制器在每个 500 Hz 物理步接收当前参考。当前录制器按实测状态使用双 RNEA 计算前馈与反馈，记录请求力矩、施加力矩和限幅标志。本节早期中心差分和 PD 指标为历史对照。当前离线 RNEA 导出见[切换验证记录](../../results/rnea-evaluation/2026-11-30/results.md#正式切换验证)。完整代码见 `scripts/inverse_dynamics.py` 和 `scripts/compute_inverse_dynamics_trajectory.py`。

以 `0.1 m` +Z、`v=0.125 m/s`、`a=0.6 m/s²` 轨迹对照，使用相同的 500 Hz 参考轨迹时，纯 PD 的 TCP Z RMSE 为 `1.437 mm`、峰值超调 `3.373 mm`；加入完整逆动力学前馈后 RMSE 为 `0.106 mm`、峰值超调 `0.178 mm`。1000 个控制步中无力矩饱和。质量矩阵在起始姿态对称误差为 0，最小特征值为 `0.0854 kg·m²`。指标和通道计数见 `results/cartesian-trajectory/2026-11-24/inverse-dynamics-validation.json`。模型包含编译资产中的 UR10e 与固定工具负载空间惯量和 armature；夹爪内部运动、接触反力、摩擦和电机效应不在模型内。结果是仿真模型对照，不代表真机力矩或性能。未进行可视化碰撞验收；离散仿真执行不是 UR 控制器内部 `movel` 的完全等价实现。

## 跟踪残差诊断

- [x] 按原配置复现 2 ms 基线并检查与原 MCAP 在共同时间戳的状态一致性。
- [x] 从参考状态做单步对照，记录位置和速度残差。
- [x] 固定参考位置和速度替换前馈加速度，并用相同参考与固定前馈时间序列比较 2、1、0.5 ms。

诊断结果见 [UR10e 轨迹跟踪残差诊断](../../results/cartesian-trajectory/2026-11-25/tracking-diagnostics.md)，逐步数据和运行日志位于 `results/cartesian-trajectory/2026-11-25/`。

## 在线计算力矩对照

- [x] 用相同的 2 ms 轨迹、场景和力矩限幅重放离线基线、在线补偿加力矩 PD 和在线计算力矩，记录逐步状态、力矩和 TCP Z 指标。

结果和复现方法见 [UR10e 在线计算力矩闭环对照](../../results/cartesian-trajectory/2026-11-25/computed-torque/results.md)，逐步数据位于 `results/cartesian-trajectory/2026-11-25/computed-torque/`。

- [x] 以六轴统一 3 Hz 临界阻尼增益复跑在线计算力矩，并与逐轴换算组比较。

- [x] 接入 UR10e 默认在线计算力矩并用正式录制器复现 3 Hz 实验。

正式录制器的 1,000 个步进力矩与 3 Hz 实验 CSV 的最大绝对差约为 5e−9 Nm，全程无饱和。验证 MCAP 位于 `outputs/turn_light_switch/2026-11-25/118c6f521e8846828e862f6b6fc88c3e.mcap`，录制器和 CLI 验证日志位于 `results/cartesian-trajectory/2026-11-25/computed-torque/`。
