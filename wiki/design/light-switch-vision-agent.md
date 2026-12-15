# Light switch 视觉模型任务设计

摘要：以正式复位后的双路 RGB 和实测 TCP 为输入，让视觉模型控制 UR10e 完成开关的接近、按压与撤离。模型依据画面报告结果，URSim 独立判定任务是否成功。

## 任务边界

沿用[工作单元与开关场景](ur-simulation.md#light-switch-任务的复位状态)。两台机器人从固定实测基线复位，UR3e 承载 overview 相机，UR10e 执行操作。夹爪由任务运行时设为闭合。摇臂初始断开。当前清单关闭开关位姿随机化，复位使用名义位姿。启用随机化后，seed 仅控制开关根位姿。正式测试使用 `workcell`；`switch_approach` 用于隔离接触问题。

URSim 负责观测、轨迹可达性检查、执行和独立结果判定。RPent 负责注册模型工具、构造 Prompt、调度调用和记录模型结论。仿真任务提示在 RPent 的 sim profile 接入，真机 profile 保持现有任务入口。

运动准入只使用目标位姿有效性、轨迹 IK 与关节范围、episode 生命周期及停止状态。场景真值推导的预备位、接触锚点、接触平面穿越、接触部件、按压行程和碰撞对不拒绝或中断运动，仅作为仿真诊断与离线评估数据。它们不属于模型可见接口，也不要求真机后端提供。

仿真仍按物理接触推进摇臂。动作回执返回实测运动结果，随后观测读取即时任务状态。状态读取无需额外推进仿真。评估诊断另行记录该步摇臂角度、开关释放、是否曾接触及首次接触对象。RPent 收到模型的有效 `finish` 后调用仿真专用的 `env.finalize_episode(expected_episode_id)`。Env 在 0.5 s 稳定等待中持续闭环保持当前机械臂关节目标，并在窗口结束后固定终态快照。仅当摇臂达到目标角且 UR10e 已与开关释放时返回 `environment_success=true`；终态时仍接触或角度未达目标则返回 `false`。重复终态请求返回同一快照，后续运动拒绝执行，reset 开始新 episode。等待不会自动撤离。阶段字段用于记录，不作为运动许可条件。

## 模型工具

| 工具                                             | 输入和输出                                                                                                                   | 在任务中的用法                                                                                    |
| ------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| `view_env_state()`                               | 当前已记录的两幅 640×480 RGB、实测 TCP、关节状态、帧和动作摘要                                                               | 开始和每次运动后调用。overview 用于定位开关和观察周边，wrist 用于核对按压区、指垫与外壳。         |
| `view_camera_meta()`                             | 每路图像的尺寸、时间戳、内参、相机光学系到 UR10e base 的变换和标定 ID                                                        | 从像素建立相机射线。核对标定与当前观测对应；三维目标需要足够的双视角对应或其他可见尺度依据。      |
| `move_to(x, y, z, qx, qy, qz, qw)`               | UR10e base 下的绝对 TCP 位姿，位置用米，四元数为归一化 xyzw。返回 `reached`、`rejected` 或 `interrupted`，以及可用的运动反馈 | 每次只发送一个目标。URSim 校验轨迹、episode 和停止状态。                                          |
| [`read_contact_wrench()`](#ursim-工具侧接触载荷) | 当前 episode 最近完成的物理步载荷                                                                                            | 优先查看观测附带样本，需要单独读取缓存时调用。                                                    |
| `finish(status, summary)`                        | 状态为 `success`、`failure` 或 `uncertain`，摘要记录视觉证据或停止原因                                                       | 结束模型尝试并记录结论。RPent 收到该结果后请求 Env 固定终态判定；URSim 的判定与模型结论分别记录。 |

模型接收图像、标定、机器人状态、缓存载荷和公开动作反馈。开关精确位姿、接触平面、摇臂角度、脚本目标、Env 成功值、夹爪字段及 episode 控制留在运行时与评估链路。若双视角不足以定位，先用人工基线定位可见性或标定问题，再评估是否需要增加基于图像的定位能力。

### URSim 工具反馈

`env.reset` 和 `env.observe` 的 observation 可在顶层提供 `contact_point_tcp_m`。该字段是长度为 3 的有限数值数组，单位为米，坐标系为 UR10e `flange`（任务工具称 TCP）；它只公开闭合夹爪的接触参考点，不公开开关位姿或接触平面。

`env.move_to` 在拒绝或中断时始终保留原始 `error` 文本，并可附加白名单 `reason_code`：`ik_unreachable` 表示笛卡尔 planner 在实际 IK 求解点失败，`path_crosses_contact_boundary` 表示整段轨迹预检穿越接触边界，`collision_detected` 表示预检或执行阶段发现禁用外的碰撞。端点阶段约束（例如目标越过边界、阶段顺序错误或最终 TCP 误差超限）不归入路径原因码；没有明确证据时省略 `reason_code`，由调用方使用原始错误作通用反馈。`motion_started` 与 `status` 仍按实际执行状态返回。

普通 RPC 的 `env.move_to` 回执只允许 `success`、`status`、`motion_started` 和可取得的 `tcp_pose`。原始错误与原因码不进入该回执、观测或模型可见记录；启用录制时，URSim 将它们写入独立的结构化评估通道，以 `episode_id`、动作序号和目标位姿关联。内部基线 API 可继续读取完整结果。

### TCP 未到位

轨迹正常结束且实测法兰 TCP 有效时，位置误差大于 2 mm 或姿态误差大于 0.03 rad 均返回 `not_reached`。回执含 `success=false`、`motion_started=true`、实测 `tcp_pose`、`position_error_m` 和 `orientation_error_rad`。保持 episode 可观测并接受正常预检的新目标，回撤由调用方决定。取消、执行异常和无效实测位姿沿用中断路径。开灯判定独立检查摇臂角度和释放状态。

### 模型运行 MCAP 录制

服务器仅在 loopback 进程以 `--recording-dir <controlled-directory>` 启动时注册录制 RPC；默认服务不提供这些方法。一个服务同时只允许一个录制。`env.start_recording(hz)` 接受有限正数 Hz（不高于仿真物理步频），在受控目录直接创建 basename 为 `model-<recording_id>.mcap` 的文件并返回 `recording_id`、`basename`、`requested_hz`。调用方应在首个 `env.reset` 前启动，reset 后首帧强制采样。

`env.record_event(recording_id, event)` 只接收 `{kind,timestamp_ns,data}`，事件种类和字段白名单与 RPent 契约一致：`model_request_started`/`model_request_finished` 使用 `conversation_id`、`request_index`、`model_provider`、`model_name`、`status` 和可选 `error_class`；`tool_request` 接受任意非空 `tool_name`，所有工具都可省略 `args`，只有 `move_to` 可提供严格的 `{x,y,z,qx,qy,qz,qw}` 七字段有限数值映射；`tool_result` 使用 `episode_id`、`action_index`、`tool_name`、可选 `status`、`success`、`motion_started`、`tcp_pose`；`finish` 使用 `episode_id`、`agent_assessment`；`runtime_stop` 使用 `reason`；`env_terminal_state` 使用 `episode_id`、`environment_success`（bool/null）和 `phase`。不得携带原始请求、prompt、认证头、错误文本或路径。`timestamp_ns` 使用调用方和 URSim 同机的 `time.monotonic_ns()` 时间轴；源帧时间戳和仿真时钟域在周期采样消息中独立保留。

周期采样写入一个 MCAP：双路 RGB、UR10e 实测状态及源时间戳，覆盖 reset 后首帧、模型等待、运动和收尾。Env 保留任务侧录制 RPC、采样调度及观测采集；所有 MCAP session 均通过 [公共 episode writer API](ur-simulation.md#仿真数据集录制) 创建和写入。运动期间由 Env 的 `on_step` 内部采样路径完成，录制线程不竞争普通 Env 锁，也不并发调用 renderer；非运动期间由受控采样器在锁内取一致快照。事件、诊断和周期采样通过同一录制锁串行写入。采样器按 `time.monotonic_ns()` 的单一 host deadline 和单一 Hz 调度，记录 `sample_count`、`scheduled_sample_count`、`requested_hz`、`actual_hz`、`missing_sample_count`、`motion_sample_count`、`idle_sample_count` 和 `event_count`；慢于目标时按 deadline 槽量化缺样，端点强制采样不产生缺样，仿真时钟仍作为独立源字段保留。`env.finish_recording(recording_id)` 保留已有的 `env_terminal_state`，仅在缺失时追加服务端权威快照；同录制重复终态事件去重，未发生首个 reset 时使用 `phase=uninitialized` 且 `environment_success=null`，重复调用返回同一统计回执，未知 ID 拒绝。

录制封装时读取摇臂关节实测角度，单位为弧度。MCAP 元数据和 `env.finish_recording` 回执的 `authoritative_terminal_state.switch_angle_rad` 保存这个最终角度，尚未 reset 时为 `null`。评估通过录制产物读取该数值，模型继续用双路图像和工具反馈判断开关状态。

### 录制与终态验收摘要

摇臂角度检查中，reset 前角度为空，复位后为 0.066323 rad、阶段为 `approach`，开启判定仍为空。录制 RPC 验收覆盖未知录制 ID、白名单、普通反馈隔离、幂等收尾、初始化失败终态和终态去重。统一单调时钟下，5 Hz 样本实测 5.10 Hz，15 组且零缺样；请求 20 Hz 的样本实测 10.49 Hz，168 组并记录 150 个跳过的 50 ms 采样槽。实际验收按回读统计核对。

局部分割联调重放中，三段动作先后返回两次 `reached` 和一次 `not_reached`，位置超差约 20.45 mm。随后同一 episode 回撤返回 `reached`。录制回读为 324 组、约 5 Hz、零缺样，Env 终态仍为 `approach` 且开启判定为空。[RPent 重放摘要](../../../RPent/outputs/ur_light_switch/2026-12-01/tcp-sam3-improvements/coordinator-replay.json)

## Prompt

**系统提示**

> Inspect overview, wrist, and the measured TCP with `view_env_state` before the first move and after each reached move. Use `view_camera_meta` when you need to relate image features to the UR10e base. Send one absolute TCP target at a time with `move_to`. Use metres and a normalized xyzw quaternion. If the Env rejects or interrupts a move, end the attempt and report why. Use `finish` to record your assessment and its evidence.

**仿真任务提示**

> Turn on the rocker switch on the workbench. Use overview to identify the switch and nearby obstacles, then use wrist to check the exposed face and the upper half of the rocker. Approach from the exposed face. Verify that the tool is aligned with the upper half of the rocker and clear of the housing. Press with a short motion, then withdraw opposite the pressing direction. After withdrawal, compare the initial and final images. Report success when the rocker is visibly in the on position and remains there after release. If you cannot identify the pressing area, estimate a supported 3D target, or confirm the final state, report uncertainty and say which evidence is missing.

## 人工基线轨迹

人工基线使用脚本执行。给定正式复位的 seed，读取仿真中的开关根位姿作为特权输入，用实测复位 TCP 作为初始位姿 `T_start`。模型观测和 Prompt 不接收这些脚本目标。

1. **生成目标。** 以正式复位时的摇杆正面参考平面和外法线为准，沿用实测复位 flange 朝向，从平面参考点向外偏置 50 mm 生成 `T_pre`，将原进给轴与目标摇杆角下的闭合表面求交，生成 `T_press`。两个点均通过[闭合夹爪接触参考](ur-simulation.md#light-switch-接触点与摇杆行程保护)换算为 flange 目标。末端收敛循环与运动回执使用相同的到位容差，见 [TCP 未到位](#tcp-未到位)。单独诊断接触阶段时使用零偏置的 `T_contact`。
2. **执行到撤离。** 依次执行 `T_start → T_pre → T_press → T_pre`，任一步失败即停止。撤离到位后脚本显式执行闭环稳定等待，再根据实测摇杆角与目标角的偏差判定开启，容差为 `0.008 rad`。
3. **回位并复核。** 只有撤离后 Env 判定开启，基线脚本才调用 Env 的内部回位路径，从 `T_pre` 回到 `T_start`。回位沿用轨迹预检并保留 `complete` 阶段，随后再次执行闭环稳定等待并按回位后的实测摇杆角读取 Env 判定。撤离后开启、回位动作到位及回位后仍开启三项均通过，才判定人工基线完成。

人工基线保存从复位到回位的完整 MCAP episode，按仿真时钟以 20 Hz 同步录制双臂状态和双路 RGB，记录各阶段目标与动作结果。基线报告保存实测 TCP、图像与标定、可观测的接触信息及 Env 判定。

## 执行与验收

1. **建立人工基线。** 选一个双路画面可辨认且路径可达的正式 seed。记录复位后的图像、标定和 TCP，按本节人工基线轨迹执行接近、按压、撤离和回位。核对撤离和回位后 Env 均判定成功，记录摇杆角度及可观测的首次接触对象。
2. **验证模型工具闭环。** 先用脚本 planner 检查复位后的首次观测、运动后的观测更新、动作反馈、结束记录和内部字段隔离。使用拒绝或中断用例确认错误反馈可区分，并检查 Prompt 指示结束该次尝试。
3. **验证视觉任务。** 在人工基线 seed 上运行视觉模型，检查它能否用图像独立选出目标并完成任务。使用显式启用随机化的场景选取另一个可达 seed，核对实际开关位姿确有变化，再检查模型能否重新定位。在证据不足的场景检查模型能否说明缺口并报告不确定。保留每次失败原始记录。
4. **归档结果。** 记录场景配置、seed、模型、Prompt、图像、各步目标与反馈、模型结论和 Env 独立判定。仿真证据保存到 URSim 的 `outputs/ur_light_switch/<date>/`，模型运行记录保存到 RPent 的同名相对目录。区分工具闭环通过与原生任务成功。

## URSim 工具侧接触载荷

`env.reset` 与 `env.observe` 在同一次观测中携带 `contact_wrench`。该字段取 Env 锁内缓存的最近已完成物理步，采用下述只读工具的公开样本格式。复位后尚未采样时返回 `unavailable`，内部诊断只通过诊断读取路径提供。观测不额外步进，也不扫描动作期间的历史载荷。

声明 `capabilities.read_contact_wrench=true` 时注册同名无参数只读模型工具。RPC `env.read_contact_wrench(expected_episode_id=...)` 核对当前 episode。成功读数包含 `status="ok"`、`sim_time_s`、`frame="tcp"`、`force_n` 和 `torque_nm`，分量按 TCP 的 XYZ 轴表达，单位为 N 和 N·m，力矩参考点为 UR10e flange（任务 TCP）。读取缓存中的最近物理步，无步进、运动或图像采集。复位清除样本，首步前返回 `{"status":"unavailable"}`，无效读数返回 `{"status":"invalid"}`。有效零载荷保留零向量。接触读数辅助视觉判断，开关状态仍由视觉证据和 Env 各自判定。

任务 Env 在物理步返回后立即复用 [UR10e 法兰虚拟接触力传感器](ur-control.md#工具侧虚拟接触力传感器) 取样，保留该步的仿真时间。工具接触机器人上游或工具内外接触同时发生时，采样成功即返回六维读数。诊断调用可向同一 RPC 传入 `include_diagnostics=true`，混合接触样本会额外返回 `torque_may_have_residual=true`。RPent 模型工具使用默认参数和原有返回字段。

## 私有场景复用

候选预览和配准发布复用该私有实例的场景与渲染器。场景支持更新开关位姿、拨片角、两台机械臂关节和观测相机。预览使用临时状态，保留已发布版本。发布成功后更新版本。可移动的相机载体按请求更新外参。相机以 640×480 渲染，再按请求内参和尺寸重采样。渲染和几何查询校验场景版本。
