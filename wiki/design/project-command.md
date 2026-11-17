# 项目命令与运行说明

本文汇总 URSim 的环境检查、格式与测试、机器人/夹爪控制、场景预览、资产查看转换和完整性核验命令。除明确指定其他工作目录的命令外，均从仓库根目录执行。仿真或检查生成的日志、报告应保存在 `outputs/<task>/<date>/`。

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
uv run --no-sync ruff check . --fix
uv run --no-sync pytest
```

控制测试使用真实 MotrixSim 工作单元模型，检查机械臂六轴目标和夹爪位置命令的映射、范围拒绝及运动响应。运行并保存日志：

```sh
RESULT_DIR="outputs/ur-position-control/$(date +%F)"
mkdir -p "$RESULT_DIR"
set -o pipefail
uv run --no-sync pytest 2>&1 | tee "$RESULT_DIR/pytest.log"
```

本仓库没有 `package.json` 定义 npm 格式脚本；Python 格式化和 lint 使用上面的 `uv` 命令。

## UR10e 与 Robotiq 2F-85 位置控制

输入六个 UR10e 目标关节角（rad）和一个夹爪位置字节。夹爪 `0` 表示全开，`255` 表示全闭。该入口在物理运行中驱动模型的位置 actuator：

```sh
.venv/bin/python -m scripts.control_ur10e \
  --joint-target-rad 0 -1.5708 1.5708 -1.5708 -1.5708 0 \
  --gripper-command 255
```

省略 `--joint-target-rad` 时使用场景记录的 UR10e 初始关节角；省略 `--gripper-command` 时夹爪全开。命令越出 actuator 控制范围时会报错。独立调用函数和参数语义见[位置控制设计](../wiki/design/ur-control.md)。

## 场景预览和位姿编辑

打开组合了光学平台、安装圆盘、UR10e、UR3e 和 Robotiq 2F-85 的临时工作单元预览：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py
```

启动顶视图编辑器，调整并保存机器人预览位置和朝向：

```sh
.venv/bin/python scripts/edit_robot_poses.py
```

生成光学平台的带孔网格：

```sh
.venv/bin/python scripts/generate_optical_table_mesh.py
```

预览中的临时朝向和坐标不代表实验室实测数据。场景实体、单位和待确认值见 [`assets/scenes/ur_workcell/scene.yaml`](../assets/scenes/ur_workcell/scene.yaml)。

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

UR3e 的完整转换脚本保存在该资产导入记录中：

```sh
.venv/bin/python outputs/ur3e-import/2026-11-16/convert_ur3e.py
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
sha256sum -c outputs/ur3e-import/2026-11-16/SHA256SUMS
sha256sum -c outputs/gemini305-import/2026-11-16/SHA256SUMS
sha256sum -c outputs/gemini336-import/2026-11-16/SHA256SUMS
```

这些文件记录导入时的资产校验值。如果上游资产有意更新，应使用新日期记录更新后的清单，不要覆盖旧记录。
