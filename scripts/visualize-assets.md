# 资产查看、调试与验证命令

本手册记录 MotrixSim 0.10.0 的单体资产查看、场景预览、摆位调整和网格生成命令。从仓库根目录运行。

## 环境

```sh
.venv/bin/python -c 'import importlib.metadata as m; print("motrixsim", m.version("motrixsim"))'
```

## 单体资产查看

每次打开一个查看器；关闭当前窗口后再运行下一条命令。

```sh
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/ur/ur10e/ur10e.xml
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/ur/ur3e/ur3e.urdf
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/robots/grippers/robotiq_2f85/2f85.xml
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/sensors/orbbec/gemini336/gemini336.urdf
.venv/bin/python -m motrixsim.interactive_viewer --file=assets/sensors/orbbec/gemini305/gemini305.urdf
```

## 资产加载与运动学检查

```sh
CHECK_DIR="outputs/asset-debug/$(date +%F)"
mkdir -p "$CHECK_DIR"
set -o pipefail
.venv/bin/python - <<'PY' 2>&1 | tee "$CHECK_DIR/load-and-kinematics.log"
import motrixsim as mx

models = {
    "ur10e": "assets/robots/ur/ur10e/ur10e.xml",
    "ur3e": "assets/robots/ur/ur3e/ur3e.urdf",
    "robotiq_2f85": "assets/robots/grippers/robotiq_2f85/2f85.xml",
    "gemini336": "assets/sensors/orbbec/gemini336/gemini336.urdf",
    "gemini305": "assets/sensors/orbbec/gemini305/gemini305.urdf",
}
for name, path in models.items():
    model = mx.load_model(path)
    data = mx.SceneData(model)
    mx.forward_kinematic(model, data)
    print(f"PASS {name}: load, SceneData, forward kinematics")
PY
```

UR3e 的速度限制和部分 MJCF 参数会产生 MotrixSim 暂不支持的警告；这些字段不会因此生效。

## 光学平台网格

重新生成上表面与黑色涂层部分的 58 × 38 个 M6 通孔网格：

```sh
.venv/bin/python scripts/generate_optical_table_mesh.py
```

## UR 工作单元预览

按 `scene.yaml`、`robot_poses.yaml` 组合平台、UR10e、UR3e、圆盘夹具和 Robotiq 2F-85：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py
```

当前确认的基座 XY 为 UR10e `[0.4875, -0.2875] m`、UR3e `[-0.625, -0.35] m`。UR10e 对齐孔中心；UR3e 圆盘中心在四个相邻孔的中心位置。初始关节角使用场景清单中的用户确认值；基座朝向仍是临时预览值。

日志位于 `outputs/ur-workcell-scene/2026-11-16/`，包括场景预览、夹具预览和资产引用审核记录。预览位姿不代表实测值。

## 编辑预览摆位

```sh
.venv/bin/python scripts/edit_robot_poses.py
```

在浏览器顶视图中拖动圆盘编辑 XY，选择机器人后可调整 Yaw。保存的位姿写入 `assets/scenes/ur_workcell/robot_poses.yaml`；可从编辑器按钮启动 MotrixSim 三维预览。重复启动查看器前先关闭旧窗口。

## 核验导入资产

```sh
sha256sum -c outputs/ur3e-import/2026-11-16/SHA256SUMS
sha256sum -c outputs/gemini305-import/2026-11-16/SHA256SUMS
sha256sum -c outputs/gemini336-import/2026-11-16/SHA256SUMS
```
