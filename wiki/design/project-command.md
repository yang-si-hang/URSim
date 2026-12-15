# 项目命令与运行说明

摘要：本文汇总 URSim 的环境检查、格式与测试、机器人/夹爪控制、场景预览、资产查看转换和完整性核验命令。除明确指定其他工作目录的命令外，均从仓库根目录执行。仿真或检查的直接产物保存在 `outputs/<task>/<date>/`。长期归档见[结果组织设计](results-organization.md)。

## MCAP 数据集录制

复制 [`tasks/recording.template.yaml`](../../tasks/recording.template.yaml) 到任务目录，显式填写 schema、任务/场景、`robots`、仿真时长、state/action 频率、action 关键帧或 `motion_file`，以及 `cameras` 中每路图像频率。物理步长固定为 `0.002 s`；时长和各启用通道的采样频率不得省略。`robots` 选择状态通道并限定 action 目标；`cameras` 独立选择图像流，相机分辨率与标定参数由场景清单读取。录制器逐物理步按 [UR 控制设计](ur-control.md) 执行控制，action 目标在关键帧之间保持；UR10e action 含夹爪命令，UR3e action 只含关节目标。夹爪继续使用原位置 actuator。turn_light_switch 示例见 [`tasks/turn_light_switch/recording.yaml`](../../tasks/turn_light_switch/recording.yaml)，state、action 和两台 RGB 相机都配置为 10 Hz。

运行录制器：

```sh
.venv/bin/python -m scripts.record_dataset --config tasks/<task>/recording.yaml
```

每次运行写入 `outputs/<task>/<date>/<episode_id>.mcap`，metadata 保存实际生效的规范化录制配置和来源摘要。Action 消息只表示机器人控制接口实际接受的命令；robot state 与图像按仿真时钟独立采样。action 关键帧可选择 UR10e 或 UR3e；UR10e 可同时包含夹爪命令，UR3e 只接受关节目标。录制器对工作单元内两台机械臂逐步运行在线计算力矩用于控制，但默认不将 torque 写入 MCAP。仅在需要 torque 诊断数据时设置 `record_torque: true`。旧录制配置需要删除 `joint_feedforward_torque_nm`，保留关节位置、速度及加速度参考。正式及诊断 MCAP 均通过 `scripts.record_dataset` 的公共写入 API；任务脚本不得直接创建 MCAP writer。

## 环境

项目使用 MotrixSim 0.10.0。检查主要依赖版本：

```sh
.venv/bin/python -c 'import importlib.metadata as m; print("motrixsim", m.version("motrixsim")); print("motrixsim-core", m.version("motrixsim-core")); print("xacro", m.version("xacro"))'
```

开发依赖未安装时使用项目锁定依赖同步环境：

```sh
uv sync --group dev
```

## 格式、静态检查和测试

按项目规则执行 Python 格式化、lint 和测试：

```sh
uv run --no-sync ruff format .
check/check_quality.sh
uv run --no-sync pytest
```

从仓库根目录运行 `check/check_quality.sh`。脚本依次运行 Ruff、坐标系与架构检查、资产验证和定向测试，包括四元数转换回归。任一检查失败即停止。Ruff 排除产物目录 `outputs/`。

控制测试使用真实 MotrixSim 工作单元模型，检查机械臂六轴目标和夹爪位置命令的映射、范围拒绝及运动响应。运行并保存日志：

```sh
RESULT_DIR="outputs/ur-position-control/$(date +%F)"
mkdir -p "$RESULT_DIR"
set -o pipefail
uv run --no-sync pytest 2>&1 | tee "$RESULT_DIR/pytest.log"
```

本仓库没有 `package.json` 定义 npm 格式脚本；Python 格式化和 lint 使用上面的 `uv` 命令。

## UR 机械臂位置目标控制

位置目标入口默认选择 UR10e，也可用 `--robot ur3e` 选择 UR3e。入口接收六个关节目标，使用在线计算力矩、motor actuator 和 0.002 s（500 Hz）步长。力矩限值来自 `joint_effort_limits.yaml`。

```sh
.venv/bin/python -m scripts.control_ur10e \
  --robot ur3e \
  --joint-target-rad 0 -1.5708 1.5708 -1.5708 -1.5708 0
```

省略 `--joint-target-rad` 时使用所选机器人的场景初始姿态；另一台使用在线计算力矩保持初始姿态。`--gripper-command` 始终控制 UR10e 上的 Robotiq 2F-85，默认全开。省略 `--duration-s` 时先仿真 2 s，再显示末态。查看器默认暂停；点击播放也会锁住末态。

控制器内部的 `set_joint_torques()` 接口接收六维 Nm 力矩；CLI 不提供原始力矩输入，只接收关节位置目标。控制方程、增益来源和适用边界见[UR 控制设计](ur-control.md)。

## 场景预览和位姿编辑

打开正式工作单元场景。默认位姿来自 `scene.yaml` 中的 `base_pose_on_table`：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py
```

预览默认暂停；若在查看器中启动播放，预览回调仍会恢复载入姿态并禁用重力与接触求解，因此该入口只用于静态检查，不用于动态控制验证。

预览 `turn_light_switch` 任务场景。命令先组装 UR 工作单元，再附加 socket 开关模型，并将摇臂置于任务清单记录的初始角：

```sh
.venv/bin/python -m tasks.turn_light_switch.view_scene
```

任务预览同样锁定载入姿态；需要运行物理动力学时使用控制入口或数据集录制器。

当前开关位姿 `[0.18, -0.05, 0.843]` m、yaw `-π/2` 是已接受的模拟默认值，不代表实验室实测位置；位置范围可在任务俯视编辑器中设置为相对默认位置的世界 X/Y 偏移。Z、roll 和 pitch 固定；朝向仅允许相对默认 yaw 的世界 Z 轴偏移 `[-10°, 30°]`。任务复位使用传入 seed 对开关位置和 yaw 均匀采样；双机器人关节状态和相机外参保持基础场景基线。摇臂初始角 `0.066323` rad 对应已确认的开关断开状态，闭合目标角 `target_joint_position_rad` 为 `-0.066323` rad。清单组合检查和有效实体来源摘要：

```sh
.venv/bin/python -m tasks.turn_light_switch.validate_scene
```

### 运行固定开关位姿人工基线

在任务清单关闭 `pose_randomization.enabled` 时运行脚本基线。该脚本读取仿真中的开关位置构造特权接触目标，供人工轨迹验收使用，不传给视觉模型。

```sh
.venv/bin/python -m tasks.turn_light_switch.script_baseline   --seed 0   --output outputs/ur_light_switch/<date>/script-baseline.json
```

报告记录实际开关根位姿、摇臂刚体位姿、每步目标和实测 TCP、Env 状态、首次接触几何（若观测到）及对应双路图像。按压未到位时流程停止，不继续撤离或回位。

### 检查真机基线与任务复位

UR10e、UR3e 的正式初始关节角来自场景清单 `assets/scenes/ur_workcell/scene.yaml`，基于 2026-11-26 08:41 UTC 的只读 RTDE 快照。需要针对另一份快照运行复位检查时，可以显式传入快照 JSON。检查会构建首次、相同 seed 和不同 seed 的场景，核对双机状态、相机外参、开关位姿变化，并在首次观测前初始化闭合夹爪姿态：

```sh
.venv/bin/python -m tasks.turn_light_switch.env_server \
  --reset-check \
  --robot-state-snapshot ../Tel-ur/outputs/ur_light_switch/2026-11-26/dual_robot_snapshot.json \
  --output results/ur_light_switch/2026-11-26/dual-robot-reset-check.json
```

启动仿真 Env RPC 服务时，同样可以指定快照：

```sh
.venv/bin/python -m tasks.turn_light_switch.env_server \
  --robot-state-snapshot ../Tel-ur/outputs/ur_light_switch/2026-11-26/dual_robot_snapshot.json \
  --host 127.0.0.1 --port 6100
```

快照必须标记为只读 RTDE，包含 UR10e、UR3e 的六轴关节位置，并遵循场景清单的关节顺序。复位检查确认场景关节读回与快照一致。TCP 对照还受活动 TCP 定义、场景模型和工具偏置影响，本检查不作为相机手眼标定精度结论。

指定摇臂角查看候选闭合姿态时，可附加 `--switch-joint-position-rad <角度>`，角度必须在资产行程 `[-0.066323, 0.066323]` rad 内；再加 `--switch-only` 可只显示开关模型，便于在查看器视口中放大观察，例如：

```sh
.venv/bin/python -m tasks.turn_light_switch.view_scene --switch-only --switch-joint-position-rad -0.066323
```

socket 模型没有电气触点或通断传感器，仿真只呈现机械角度；闭合状态需由维护者目视检查后确认。

运行开关随机化位置编辑器，在工作台俯视图中拖动矩形选择世界 XY 位置范围，或使用数值框精调；保存后直接更新任务清单。Z、roll 和 pitch 不随机化，编辑器不执行机器人避碰检查：

```sh
.venv/bin/python -m scripts.edit_switch_randomization
```

使用顶视图编辑器保存的试摆位姿打开场景：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py --preview-poses
```

启动顶视图编辑器，调整并保存 `robot_poses.yaml` 中的预览位置和朝向。编辑器启动 MotrixSim 时会自动使用 `--preview-poses`：

```sh
.venv/bin/python scripts/edit_robot_poses.py
```

生成光学平台的带孔网格：

```sh
.venv/bin/python scripts/generate_optical_table_mesh.py
```

`robot_poses.yaml` 仅保存试摆值，不会修改正式安装位姿。已确认的控制器 base 位姿及模型根帧变换见 [`scene.yaml`](../../assets/scenes/ur_workcell/scene.yaml)。

## 单独查看共享资产

每次运行一条命令，关闭当前查看器窗口后再查看下一个模型：

```sh
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/ur/ur10e/ur10e.xml
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/ur/ur3e/ur3e.urdf
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/grippers/robotiq_2f85/2f85.xml
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/sensors/orbbec/gemini336/gemini336.urdf
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/sensors/orbbec/gemini305/gemini305.urdf
```

查看 Menagerie 随 UR10e 资产提供的独立场景：

```sh
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/ur/ur10e/scene.xml
```

检查模型外形、网格、坐标方向和碰撞几何。单体查看不能用于推断工作单元的正式摆位。

## 展开 Xacro 派生模型

从仓库根目录运行下列命令可重新生成 UR3e 派生描述。使用 `--output` 可指定单独的验证输出。

```sh
.venv/bin/python -m scripts.convert_ur3e
```

Gemini 336：

```sh
.venv/bin/xacro assets/sensors/orbbec/gemini336/source/urdf/gemini_335_336.urdf.xacro -o assets/sensors/orbbec/gemini336/gemini336.urdf
sed -i 's#package://orbbec_camera/meshes/gemini335_336/#meshes/#g' assets/sensors/orbbec/gemini336/gemini336.urdf
```

Gemini 305：

```sh
.venv/bin/xacro assets/sensors/orbbec/gemini305/source/urdf/gemini_305.urdf.xacro -o assets/sensors/orbbec/gemini305/gemini305.urdf
sed -i 's#package://orbbec_camera/meshes/gemini305/#meshes/#g' assets/sensors/orbbec/gemini305/gemini305.urdf
```

Xacro 展开只生成可加载的派生描述并修正本地网格 URI；保留上游 Xacro、网格和许可证原样。

轨迹绘图需要当前 Python 环境安装 Matplotlib。下列命令读取历史 MCAP，图片默认写入当天的轨迹产物目录。用 `--mcap` 更换录制，用 `--output` 指定图片路径。

```sh
.venv/bin/python -m scripts.plot_joint_tracking
.venv/bin/python -m scripts.plot_inverse_dynamics_torque
```

复算 Gemini 336 相机与夹具惯量时，从仓库根目录运行 `.venv/bin/python -m scripts.calc_gemini336_shell_inertia` 和 `.venv/bin/python -m scripts.calc_gemini336_fixture_inertias`。

## 批量加载与运动学检查

此检查逐个加载 UR10e、UR3e、夹爪及两台相机，构造 `SceneData` 并计算正向运动学。输出目录按日期创建；任一模型失败时命令返回非零状态：

```sh
RESULT_DIR="outputs/asset-debug/$(date +%F)"
mkdir -p "$RESULT_DIR"
set -o pipefail
.venv/bin/python - <<'PY' 2>&1 | tee "$RESULT_DIR/load-and-kinematics.log"
import sys

import motrixsim as mx

models = {
    "ur10e": "assets/robots/ur/ur10e/ur10e.xml",
    "ur3e": "assets/robots/ur/ur3e/ur3e.urdf",
    "robotiq_2f85": "assets/robots/grippers/robotiq_2f85/2f85.xml",
    "gemini336": "assets/sensors/orbbec/gemini336/gemini336.urdf",
    "gemini305": "assets/sensors/orbbec/gemini305/gemini305.urdf",
}

failed = []
for name, path in models.items():
    try:
        model = mx.load_model(path)
        data = mx.SceneData(model)
        mx.forward_kinematic(model, data)
        print(f"PASS {name}: load, SceneData, forward kinematics")
    except Exception as exc:
        failed.append(name)
        print(f"FAIL {name}: {type(exc).__name__}: {exc}")

if failed:
    sys.exit(f"Asset checks failed: {', '.join(failed)}")
PY
```

UR3e URDF 解析可能提示速度限位不支持；不要据此认为这些速度限制已经生效。

## 哈希完整性检查

核对导入时保存的源文件和模型摘要：

```sh
sha256sum -c results/ur3e-import/2026-11-16/SHA256SUMS
sha256sum -c results/gemini305-import/2026-11-16/SHA256SUMS
sha256sum -c results/gemini336-import/2026-11-16/SHA256SUMS
```

这些文件记录导入时的资产校验值。如果上游资产有意更新，应使用新日期记录更新后的清单，不要覆盖旧记录。
