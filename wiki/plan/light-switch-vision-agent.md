# Light switch 视觉模型实施计划

摘要：按[视觉模型任务设计](../design/light-switch-vision-agent.md)建立仿真人工基线、接入任务提示并验收视觉闭环。

## 法兰位姿到位判定

- [x] 接入 2 mm 和 0.03 rad 的统一到位判定，验证位置、姿态及组合超差，确认 `not_reached` 后可发起受检回撤。重放上一轮两个目标，第二步实测误差为 3.68 mm 和 0.0135 rad，返回 `not_reached`，随后的回撤返回 `reached`。RPent 产物位于 `outputs/ur_light_switch/2026-12-02/pose-tolerance-acceptance/readback.json`。

## 观测内力觉样本

- [x] 在 reset 和 observe 中发布公开缓存力觉，复用读取契约并验证状态与诊断隔离。力觉定向测试 9 项通过。跨仓库回读见 RPent 的 `outputs/ur_light_switch/2026-12-02/wrench-observation-acceptance/readback.json`。

## TCP 位置超差后继续观测

- [x] 在公开回执及诊断录制中保留 `not_reached` 和实测误差，保持正常运动准入。
- [x] 验证超差后同一 episode 可观测、可接收新动作，硬中断继续按现有停止语义处理。[跨项目复放回执](../../../RPent/outputs/ur_light_switch/2026-12-01/tcp-sam3-improvements/coordinator-replay.json)。

## 运动准入迁移

按设计文档中的仿真运动准入约束移除依赖场景真值的执行门槛，同时保留实际仿真接触物理和独立摇臂结果判定。

- [ ] 移除固定预备位、接触锚点、接触边界、按压行程和碰撞查询对动作拒绝/中断的影响。保留位姿有效性、IK、关节限位、episode 状态和取消处理。
- [ ] 将接触对象和路径几何保留为诊断数据。阶段标记不约束动作顺序。
- [ ] 确认接触并释放后 Env 独立报告摇臂结果：达到目标角为 `true`，否则为 `false`；证据不足时保持 `null`。评估后仍可继续运动，不要求指定撤离路径或预备位。
- [ ] 用仿真单元/组件测试及独立 HTTP episode 覆盖越过旧预备位、在不同接近点按压、自然释放、无效位姿、不可达 IK 及停止中断。记录动作回执和任务判定，产物保存在 `outputs/ur_light_switch/<date>/`。

### 当前验收状态

- 2026-12-03，开灯 Env 的双路相机外参由共享四元数转换生成。实际复位后双路旋转矩阵最大正交误差为 `4.44e-16`。用第二轮发生拒绝时的四元数与模型指令离线重放，RPent 的原有刚体校验通过。此次验收覆盖观测和变换校验。历史样本在归一化前的旋转矩阵非对角正交误差为 `1.05e-6`，归一化后降至 `2.91e-16`。

- 2026-11-28，RPent DeepSeek 视觉 Agent 在固定场景 seed 0 运行，MCAP 目标 5 Hz、实测 5.0007 Hz。回读验证 3,005 组双路 RGB、相机标定与机器人状态同步，零缺样。五次移动到位，模型 600 秒超时，未调用 `finish`，Env 停在 `approach`，开启判定为 `null`。[MCAP 回读](../../results/ur_light_switch/2026-11-28/deepseek-seed0-5hz/coordinator-validation.json)。 原始录制已清理，回读摘要仍可查阅。

固定场景已完成一次接近、按压、撤离和回位，撤离及回位后 Env 均判定开启。用户确认接受本次人工基线结果。当前清单关闭位姿随机化，改变 seed 仍使用同一个名义开关位姿。

### 开关与夹爪视觉/碰撞几何核验

- [x] **制定逐对象检查。** 依据[UR 仿真场景与资产设计](../design/ur-simulation.md#视觉与碰撞几何核验)，分别检查开关和 Robotiq 2F-85；每个对象都核对几何覆盖并单独做接触探测。
- [x] **检查开关。** 对照 socket 外壳、摇臂视觉网格和碰撞几何的位姿/尺寸；在隔离场景检查摇臂正面上部接触，记录接触对象和位置。
- [x] **检查夹爪。** 分别核对闭合指垫及其他 2F-85 链接的视觉/碰撞表示；在隔离场景命中两侧指垫接触面并记录结果。
- [x] **记录与处置。** 方法、逐对象结论、包络差异、复现命令和验证限制见[几何核验报告](../../outputs/ur_light_switch/2026-11-27/collision-visual-audit.md)及其 JSON 明细。当前只记录发现，不改动已冻结的 socket 资产或上游夹爪资产。

### 关闭开关碰撞的接近段录制

- [x] **构建诊断场景。** 检查 `pose_randomization.enabled: false`；仅将任务 socket 实例全部碰撞几何设为 non-collidable，确认机器人及工作台碰撞仍启用。
- [x] **录制预接触到接触段。** 固定 seed 0；先由正式 Env 到达 50 mm 预接触位姿，再移动至零法向距离的接触平面。不执行按压/撤离；记录目标位姿、逐步关节参考与状态、双路 RGB。
- [x] **检查机器人碰撞事件。** 每物理步批量查询 UR10e/UR3e 所有碰撞对，记录起点已有接触、后续接触开始/结束及几何/link 名。4 对碰撞从段起点持续到终点，段内没有新增/结束对；其中包括 UR10e 肩部与台面碰撞包络的持续接触。
- [x] **归档本次结果。** MCAP、场景与掩码摘要、事件统计、复现命令和运行日志见[预接触到接触段记录](../../outputs/ur_light_switch/2026-11-27/precontact-to-contact-no-switch-collision/README.md)；同步更新了设计、计划和 `INDEX.md`。

### 开关碰撞开启时的 TCP 误差诊断与修正

- [x] **复现并定位先行外壳接触。** 修正前首个开关接触为右 `pad1`—`C_socket_main_000`，最终 TCP 位置误差 32.16 mm。录制入口已支持 `--switch-collisions enabled|disabled`。
- [x] **修正并冻结外壳碰撞。** 前壳四个碰撞盒的 Y 向位置和厚度已与视觉外壳对齐。说明与校验清单见 [socket README](../../assets/objects/socket/README.md)。

### 固化开关资产、夹爪接触点与摇杆行程保护

- [x] **冻结 socket 文件集。** 为已修正的 `assets/objects/socket/` 建立受版本控制的 SHA-256 文件清单，覆盖说明、元数据、XML 与全部网格；只读校验已接入任务场景加载和 `check/check_quality.sh`。socket 内容和文件集完整性测试已通过。只读权限仅作辅助防误改措施。
- [x] **固化 flange 接触参考点。** 当前运行时与 viewer 读取场景清单中同一坐标。参考点采用左右 `pad1` 两对近重合角点的平均值，定义见[场景设计](../design/ur-simulation.md#light-switch-接触点与摇杆行程保护)。
- [x] **Viewer 显示用户指定的近重合角点中心。** 闭合夹爪时计算图示 `right_pad1`/`left_pad1` 上、下两组近重合角点对的中点之中点，作为洋红色 marker；同时显示左右 `pad1`、`pad2` 的全部 32 个碰撞盒角点，角点半径 `0.5 mm`。日志打印 TCP 相对坐标，marker 均为非碰撞体。MotrixSim viewer 窗口已重新打开并同步场景，未运行接触仿真。
- [x] **质量门禁及归档。** socket 校验清单已接入场景加载及质量入口，完整性测试已通过。完整 MCAP、校验结果和复现命令已归档并列入 `INDEX.md`。

### 后续验收

- [x] **接入脚本回位路径。** `script_baseline.py` 在撤离后判定开启时调用 Env 内部回位入口，记录回位到位结果和回位后的独立判定。
- [x] **URSim 人工基线。** 用户确认接受 seed 0 的完整轨迹及撤离、回位后的开启判定。结果见下方完整轨迹记录。
- [x] **URSim 工具反馈。** `env.reset`/`env.observe` 发布闭合夹爪接触参考点；`env.move_to` 保留原始错误并在有实际证据时附加 IK、路径边界或碰撞原因码。端点约束与整段路径预检保持区分。复验记录见 `results/ur_light_switch/2026-11-27/ursim-tool-feedback/result.yaml`。
- [ ] **RPent 仿真提示接入。** 沿用 RPent 已注册的四项工具，按设计核对并补齐 sim profile 的系统提示与任务提示，保留用户任务指令入口。核对动作后观测刷新和内部字段隔离。
- [ ] **离线及仿真接口验收。** 使用 RPent 现有 UR 工具与脚本 planner 测试覆盖初始观测、动作反馈、运动后观测和结束记录。复用 URSim 的正式 Env 验证首个可达 seed 和拒绝路径。
- [ ] **视觉模型验收。** 逐项记录人工基线 seed、启用随机化后位姿确有变化的另一可达 seed，以及证据不足场景的模型结果及 Env 判定。记录失败阶段和证据缺口。
- [ ] **归档。** 将 URSim 与 RPent 的验证证据保存到各自的 `outputs/ur_light_switch/<date>/`，在项目 wiki 引用结果。全部完成后删除本计划并同步索引。

### URSim 普通反馈隔离和模型运行 MCAP 后端

- [x] **设计与 RPC 契约。** 仅通过服务器端 `--recording-dir` 开启录制入口；实现 `start_recording(hz)`、`record_event(recording_id,event)`、`finish_recording(recording_id)` 的白名单参数、受控 basename 和幂等收尾。
- [x] **采样与评估通道。** 在单个 MCAP 中覆盖 reset 首帧、等待、运动和收尾的双路 RGB、实测状态及源时间戳；运动复用 `on_step`，诊断独立写入评估通道，普通 `move_to` 只返回公开字段。
- [x] **回读验收。** 用 loopback HTTP 验证未知录制 ID、诊断隔离、事件白名单、两种采样频率、运动期间采样、缺样统计和 MCAP 回读；结论归入 [录制与终态验收摘要](../design/light-switch-vision-agent.md#录制与终态验收摘要)，该批原始录制已清理。

2026-11-28 的模型录制联调覆盖到位、预检拒绝和超时。5 Hz 运动用例零缺样，20 Hz 拒绝用例实测 7.74 Hz。2026-11-30 的证据不足复测未下发运动，以 `finish(uncertain)` 收尾。两组原始录制已清理，保留 [RPent 采样摘要](../../../RPent/outputs/ur_light_switch/2026-11-28/model-mcap-integration/coordinator-validation.json) 和 [现行用例结论](../../../RPent/wiki/design/ur-light-switch-agent.md#任务配置与验证)。

### 闭合表面求交终点的一次完整轨迹

- [x] **核算几何终点。** 从夹爪碰撞盒复算 flange 接触参考，再用闭合摇杆表面与原进给轴求交，得出 2.618 mm 的名义进给量。[离线计算](../../outputs/ur_light_switch/2026-11-27/flange-press-endpoint/endpoint.json)。

- [x] **更新按压目标与姿态验收。** 脚本以目标摇杆角度下的闭合表面与原直线进给轴交点生成按压 flange 目标。contact 阶段姿态容差改为 0.1 rad，其他阶段仍为 0.01 rad。
- [x] **执行一次完整轨迹并录制。** seed 0 的预接触、按压、撤离和回位均到位，Env 在撤离后及回位后判定开启。按压阶段摇杆角度达到 −0.204835 rad，低于声明下限 −0.066323 rad；该次没有检测到开关接触对，该结果已由用户确认接受。双臂状态和双路 RGB 以 20 Hz 写入并完成 MCAP 回读校验。详见[轨迹报告](../../results/ur_light_switch/2026-11-27/flange-press-endpoint-20hz/README.md)。

## 工具侧接触载荷验收

- [x] 默认工作单元起始状态执行一次 UR10e 保持步。读数为有效零载荷，仿真时间为 0.002 s。重复读取、复位清除样本和旧 episode 拒绝均通过。[单步记录](../../outputs/ur_light_switch/2026-12-01/contact-wrench-tool/ursim-headless-check.yaml)。

2026-12-05，私有环境在实例启动时构建场景和两路相机载体。回归覆盖相机位姿更新、候选预览隔离以及第二次配准发布复用同一模型。私有环境与 UR 位置控制测试共 11 项通过。[RPent 归档观测回放](../../../RPent/outputs/ur_light_switch/2026-12-05/private-scene-reuse/timing-summary.json)
