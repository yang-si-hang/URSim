# Robotiq 2F-85 位置伺服验证计划

摘要：记录 2F-85 位置 actuator 接入状态、独立空载阶跃验证和完整工作单元动态检查。当前命令已接入 UR10e 仿真入口；独立模型的开合响应已测，完整工作单元下夹爪与挂载物的组合响应仍待检查。

## TODO

- [x] 检查 `control_ur10e.py` 的 UR10e 关节位置目标控制保留夹爪位置 actuator，并在仿真开始前写入开合命令。
- [x] 检查 `record_dataset.py` 在 action 步更新夹爪命令，之后沿用当前物理仿真步推进 actuator。
- [x] 增加独立夹爪 0→255→0 空载阶跃评估脚本，记录 tendon 位置、驱动关节速度和 pad 原点间距。
- [x] 在 2 ms 步长、每命令 5 s 条件下运行测试，并将报告与逐步数据保存到 `outputs/robotiq-position-dynamics/2026-11-24/`。
- [ ] 在完整 UR 工作单元 torque 场景中执行相同的开合阶跃；记录夹爪末态误差、响应速度、接触数及夹爪/fixture/camera 的接触情况。
- [ ] 将完整工作单元的阶跃结果追加到对应 `outputs/robotiq-position-dynamics/<date>/` 报告，并确认需要参数调整或维持当前模型。

## 当前状态

UR10e 位置目标路径会以 motor actuator 控制机械臂，但工作单元构建保留 Robotiq 的 Menagerie 位置 actuator。`--gripper-command` 在 UR 仿真步开始前设置；数据集录制器在配置的 action 步更新同一 actuator 命令。夹爪位置 servo 由每次 `mx.step` 计算动力学，不是运动学写姿态。

独立模型空载测试使用原始 2F-85 资产、无外部工件，0→255→0 各保持 5 s。测试的时间序列和已知误差见[空载阶跃测试记录](../../outputs/robotiq-position-dynamics/2026-11-24/robotiq-position-step-response.md)。目前尚无完整工作单元中的专门夹爪响应/接触测试；当前 plan 保留该项作为下一阶段核验。
