# UR10e 正式 base 迁移验证

摘要：验证在线控制、离线路径规划与开灯任务共用正式 UR 控制器 base，并在 MotrixSim IK 调用边界转换到 world。迁移前问题见 [IK 坐标系核查](ur10e-ik-frame-audit.md)。

## 复现

```bash
uv run --no-sync python -m check.ik_frame_audit
check/check_quality.sh
uv run --no-sync python -m scripts.plan_cartesian_trajectory --delta 0.01 0 0 --output outputs/ik-formal-base/2026-12-01/planner-after.json
uv run --no-sync python -m tasks.turn_light_switch.env_server --smoke --output outputs/ik-formal-base/2026-12-01/switch-after.json
uv run --no-sync python -m scripts.validate_ur_contact_wrench --output outputs/ik-formal-base/2026-12-01/contact-wrench.yaml
```

## 观测结果

- 正式 UR10e base 的 world 位姿原点为 `[0.4875, -0.2875, 0.82] m`，yaw 为 −90°。对规划器输入 base +10 mm X，复算输出关节关键帧的 FK 得到 world 位移 `[0.00016, -9.99997, 0] mm`，完整目标朝向通过矩阵误差检查。新轨迹的笛卡尔字段使用 `ursim.cartesian_trajectory.v2`。历史 `ursim.motion.v1` 仍按原关节关键帧回放。
- 开灯接近预置加载成功，完整按压目标的离线关节解通过 FK 验证，末端位置误差约 0.14 µm。沿远离开关的法线发出 5 mm 的短程动作，返回 `reached`，末端位置误差约 3.88 mm，符合任务当前到达阈值。完整按压 smoke 在迁移前后都返回 `interrupted`，换算到统一 world 后，两次结束位置相差约 13 µm。详见 [按压目标规划](../../results/ik-formal-base/2026-12-01/switch-plan.json) 和 [独立 FK 与任务对照](../../results/ik-formal-base/2026-12-01/independent-verification.json)。
- 法兰接触载荷验证通过。受控接触样本在正式 base 中触发下一次导纳更新。见 [接触验证记录](../../results/ik-formal-base/2026-12-01/contact-wrench.yaml)。
- 严格 IK 检查返回 0，已作为统一质量入口的默认检查。最终独立验收通过统一质量检查及全部 67 项测试。[严格检查输出](../../results/ik-formal-base/2026-12-01/strict-audit.log) · [完整测试输出](../../results/ik-formal-base/2026-12-01/pytest-main.log)

## 按压 smoke 中断复查

保留原 smoke 的接近预置和 TCP 朝向。通过内部录制调用读取动作原始结果，并记录指垫接触对。公开动作结果筛掉了内部 `error` 字段，原 smoke 数据只显示 `interrupted`。

- 开启开关碰撞，固定按压 20 mm。右指垫在 2.066 s 接触摇臂，在 3.508 s 接触固定外壳 `C_socket_main_001`，两对接触持续到动作结束。轨迹完成后继续等待 10 s，TCP 仍差 12.34 mm，超出 5 mm 到位阈值，触发位置错误。记录中 UR10e 力矩未饱和。摇臂结束角为 −0.24710 rad，闭合目标为 −0.066323 rad。
- 仅在本次内存场景关闭开关碰撞，沿用同一 20 mm 目标，TCP 返回 `reached`，最终误差 3.89 mm。这个对照只验证 TCP 到位，摇臂保持初始角。
- 用目标闭合摇臂平面计算的进给约为 2.62 mm。开启碰撞后使用该进给，未观察到固定外壳接触，TCP 位置误差 4.77 mm，姿态误差 0.0287 rad 超出 0.01 rad 阈值，仍中断。摇臂结束角为 −0.15996 rad。两次有碰撞的实验均出现超过该模型名义闭合限位的角度。

上述两种按压条件的试验数据已清理，保留了接触、到位误差和终态角度结论。
