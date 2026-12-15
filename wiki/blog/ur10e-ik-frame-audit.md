# UR10e IK 坐标系核查

摘要：记录迁移前的生产 IK 调用，区分 UR 控制器 base、运行时模型的 `ur10e_base` link 和 MotrixSim world。迁移后的检查与结果见 [正式 UR base 迁移验证](ur10e-ik-formal-base.md)。

## 核查结果

| 路径                                                                      | 目标来源与求解器输入                                                                                    | 结论                                                                                    |
| ------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------- |
| [在线笛卡尔和导纳控制](../../scripts/ur_controller.py)                    | 传入场景声明的 base 位姿时，在 base 生成参考和修正，再将位置和朝向一起转换到 world                      | 显式配置覆盖正式 base；缺省调用兼容历史 world 语义                                      |
| [离线笛卡尔规划](../../scripts/plan_cartesian_trajectory.py)              | 从 world 读 TCP，直接叠加输入位移并插值朝向，用 world 解算                                              | 轨迹标签为 `base`，目标和输出位姿实际使用 world                                         |
| [开灯任务接近预置与轨迹入口](../../tasks/turn_light_switch/env_server.py) | 预置将运行时 link 下的目标转 world 后调用 IK；在线轨迹也先转 world，再把 world 位移和朝向传给共用规划器 | 任务定义和转换内部一致；任务的 base 取运行时 `ur10e_base`，与正式 UR base 相差 180° yaw |

只用于 FK、雅可比或惯量查询的 `IkChain` 构造归入链查询。三个生产求解点使用 MotrixSim world 目标。

## 工作单元复现

正式 UR10e 控制器 base 的世界 yaw 为 −90°，运行时 link 的世界 yaw 为 +90°。对 `plan_move()` 输入 10 mm 的 +X 位移，输出 `frame="base"` 而 world 目标沿 +X 移动；正式 UR base 的 +X 应映射到 world −Y。执行最终关节解的 FK 后，TCP 与实际 world 目标的误差约为 0.2 µm。完整数值见 [工作单元探针](../../results/ik-frame-audit/2026-12-01/workcell-probe.yaml)。

## 迁移前的复现命令

```bash
uv run --no-sync python -m check.ik_frame_audit
uv run --no-sync python -m check.ik_frame_audit --baseline
check/check_quality.sh
```

迁移前，严格模式对三项已知偏差返回退出码 1，详见 [严格检查输出](../../results/ik-frame-audit/2026-12-01/strict-audit.log)。统一质量入口运行基线模式和回归测试。基线模式报告这三项偏差，并要求新增、移除或变更的求解路径重新审核。源码检查覆盖登记的调用形式，旋转和平移基座下的运行时测试辨别正常、遗漏和重复位姿变换。

最终独立复跑通过统一质量检查和 27 项相关测试，其中 5 项为本次 IK 检查回归。
