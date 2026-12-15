# Turn light switch commands

摘要：从仓库根目录查看 light switch 资产，并检查任务场景清单。

## 录制 turn_light_switch 数据集

[`recording.yaml`](recording.yaml) 将物理步长固定为 0.002 秒（500 Hz），robot state、action 和两台标定 RGB 相机设为 10 Hz。该文件是 10 秒冒烟配置；正式任务录制前核对 `simulation.duration_s` 和 action 关键帧：

```sh
.venv/bin/python -m scripts.record_dataset --config tasks/turn_light_switch/recording.yaml
```

每个 action 关键帧在 action 更新步之间保持；录制器每 0.1 秒向 UR10e 重发当前关节/夹爪目标。当前模板中的起始命令只保持 UR10e 初始姿态，不会操作开关。场景默认位姿为 `[0.18, -0.05, 0.843]` m、yaw `-π/2`；这是已接受的模拟默认值，不代表实验室实测。位置随机化范围可通过下方俯视编辑器设置为世界 XY 偏移，Z、roll 和 pitch 固定；朝向范围限定为相对默认 yaw 的世界 Z 轴偏移 `[-10°, 30°]`。分布和种子仍待定义，当前不执行采样。初始摇臂角 `0.066323 rad` 已确认对应开关断开状态，闭合目标角为 `-0.066323 rad`。

通过俯视编辑器设置开关位置随机化范围。拖动矩形调整世界 XY 范围，或在数值框中精调偏移边界；Z 不随机化。保存后写入 `scene.yaml`，编辑器不会执行避碰检查。

```sh
.venv/bin/python -m scripts.edit_switch_randomization
```

## 录制 UR10e +X 0.15 m 轨迹

录制参数与运动关键帧分别保存在 `recording_cartesian_x_015.yaml` 和 `motion_cartesian_x_015.yaml`。配置引用运动文件，录制 UR10e 状态、action 及两路 Gemini 336 RGB，采样均为 10 Hz：

```sh
.venv/bin/python -m scripts.record_dataset --config tasks/turn_light_switch/recording_cartesian_x_015.yaml
```

配置默认不写入 torque 分解通道；仅在确需诊断时设置 `record_torque: true`。

## 查看完整任务场景

加载光学平台、两台已配置的机器人及 UR10e 夹爪，并加入任务开关：

```sh
.venv/bin/python -m tasks.turn_light_switch.view_scene
```

当前位姿是已接受的模拟默认值，供场景迭代和后续随机化使用；它不代表实验室实测摆位。随机化范围记录在 `scene.yaml`；采样分布和种子待定义前不执行采样。

可用 `--switch-joint-position-rad` 预览指定的摇臂角，不会修改 `scene.yaml`。加上 `--switch-only` 只显示 socket 资产；在 MotrixSim 视口中可再放大观察。下面三条命令分别查看闭合目标角、零角度和已确认的断开初始状态。每次关闭查看器后再运行下一条：

```sh
.venv/bin/python -m tasks.turn_light_switch.view_scene --switch-only --switch-joint-position-rad -0.066323
.venv/bin/python -m tasks.turn_light_switch.view_scene --switch-only --switch-joint-position-rad 0
.venv/bin/python -m tasks.turn_light_switch.view_scene --switch-only --switch-joint-position-rad 0.066323
```

模型没有电气触点/通断状态，因此角度预览只能供维护者目视判断；不能据此自动认定哪个角度是闭合状态。

在完整工作单元中显示闭合夹爪下，`right_pad1`/`left_pad1` 最接近的两对角点的中心，以及左右 `pad1`、`pad2` 碰撞盒的全部 32 个角点（含共用角点）。中心为洋红色，右 pad 角点为蓝色，左 pad 角点为橙色；两对最近的左右角点为亮绿色，TCP 的 +X、+Y、+Z 轴分别为红、绿、蓝色；普通角点球半径 `0.5 mm`，标记均不参与碰撞。该选项会将 viewer 中的夹爪置为任务闭合状态，并在日志打印 marker 相对 TCP 的坐标：

```sh
.venv/bin/python -m tasks.turn_light_switch.view_scene --show-gripper-contact-point
```

该选项不能与 `--switch-only` 同时使用，因为点位需要 UR10e、TCP 和 Robotiq 夹爪的完整装配场景。

## 单独查看开关资产

使用 MotrixSim 0.10.0 交互式查看器打开共享的 socket/light switch 模型：

```sh
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/objects/socket/socket.xml
```

此命令只查看开关资产模型，不会加载工作单元。

## 检查任务场景清单

```sh
.venv/bin/python -m tasks.turn_light_switch.validate_scene
```

`scene.yaml` 是 URSim 自有的任务参数清单，不是 MotrixSim 原生场景文件。校验会解析基础工作单元和任务增量，检查必需基础实体、实体 ID、任务字段、坐标系与单位、共享资产路径、socket 摇臂刚体/关节层级及关节角数值；同时打印有效实体清单和来源摘要。

需要留存本次组合结果时，将摘要写入仓库产物目录：

```sh
.venv/bin/python -m tasks.turn_light_switch.validate_scene \
  --report outputs/ur_light_switch/$(date +%F)/effective-scene.json
```

## 核验固定的 socket 资产版本

以下命令核对修正后固定版本的描述文件、元数据和 OBJ 网格是否发生变化：

```sh
uv run --no-sync python -m check.verify_socket_asset
```

该哈希清单是完整性基线；它不替代源资产的许可证或分发授权。
