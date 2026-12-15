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

默认按 `scene.yaml` 的正式 base 位姿组合平台、UR10e、UR3e、圆盘夹具和 Robotiq 2F-85：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py
```

检查 UR3e 法兰与 Gemini 336 base fixture 的局部坐标系时，运行：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py --show-fixture-frames
```

红、绿、蓝分别表示 X、Y、Z，黄色球标记坐标原点。较短的一组三轴位于 UR3e 法兰接口坐标系原点，较长的一组三轴位于 fixture 四孔中心，使用安装面坐标：+X 沿 STL +X、+Y 沿 STL +Z、+Z 沿 STL -Y（离开安装面）。原始 STL 顶点坐标原点在包围盒角点，不适合作为安装检查基准。当前挂接关系已由用户确认。显式预览位姿可通过 `--preview-poses` 查看；正式场景以 `base_pose_on_table` 为位姿来源。
UR3e 的 ROS `flange` 链接坐标系中 +X 是物理法兰面的法线，+Z 是面内方向；预览显示的是单独构造的法兰接口坐标系，其 +Z 沿 `flange` +X。按当前装配关系，fixture 和 flange 接口原点重合、Y 同向、Z 反向（因此 X 也反向）。若要同时看 STL 文件的原始顶点坐标轴（原点位于网格包围盒角点），运行：

```sh
.venv/bin/python scripts/view_ur_workcell_preview.py --show-fixture-frames --show-raw-stl-frame
```

原始 STL 轴用橙/紫/青色，原点为粉色；接口轴仍用红/绿/蓝色，原点为黄色。

当前变换按用户指定关系计算：hole-pattern center `[31.5, 0, 31.5] mm` 对到 flange 接口原点，fixture +Y 对齐 flange 接口 +Y，fixture +Z 与 flange 接口 +Z 反向。变换记录在 `assets/scenes/ur_workcell/scene.yaml` 的 `mount_pose_on_parent` 中。

工作单元场景还包括 Gemini 336 相机。预览按 `camera_link` 网格中后部两孔中心与 fixture 两个小孔中心计算相对位姿，并固定连接相机到夹具。运行前面的工作单元预览命令即可查看相机和末端夹具的整体装配；孔位中心和挂接变换见 [UR10e 末端安装说明](../wiki/design/ur-simulation.md#gemini-336-腕部安装)。

当前确认的 controller base 位姿和初始关节角记录在 `scene.yaml`。模型根位姿由 controller base 位姿及各机器人声明的固定帧变换计算。

UR3e flange 上已挂接 Gemini 336 base fixture；Gemini 336 wrist fixture 和 Gemini 305 fixture 也各有独立 MotrixSim XML 入口，暂未装配进场景。MotrixSim 0.10.0 会把这些原始二进制 STL 的 `solid` 文件头误判为 ASCII。XML 引用 `motrixsim/` 下的派生副本，该副本仅替换 80 字节文件头，三角形数据与原始 STL 完全相同；源文件保持原样。需要重建时运行：

```sh
.venv/bin/python scripts/prepare_fixture_meshes.py
```

当前控制器 base XY/yaw 已确认并记录在 `scene.yaml`；`robot_poses.yaml` 保存显式预览模式使用的模型根覆盖值；UR3e 需考虑 URDF `base_link→base` 的固定 π yaw。viewer 默认消费正式 `base_pose_on_table`，并按资产帧变换计算模型根位姿；只有显式传入 `--preview-poses` 才读取 `robot_poses.yaml`。

## 编辑预览摆位

```sh
.venv/bin/python scripts/edit_robot_poses.py
```

在浏览器顶视图中拖动圆盘编辑 XY，选择机器人后可调整 Yaw。保存的位姿写入 `assets/scenes/ur_workcell/robot_poses.yaml`；可从编辑器按钮启动 MotrixSim 三维预览。重复启动查看器前先关闭旧窗口。

## 核验导入资产

```sh
sha256sum -c results/ur3e-import/2026-11-16/SHA256SUMS
sha256sum -c results/gemini305-import/2026-11-16/SHA256SUMS
sha256sum -c results/gemini336-import/2026-11-16/SHA256SUMS
```
