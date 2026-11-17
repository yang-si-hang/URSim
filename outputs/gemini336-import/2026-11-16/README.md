# Gemini 336 导入与验证记录

## 来源

- 上游仓库：`orbbec/OrbbecSDK_ROS1`
- 固定提交：`3be4b7f0c2eed8c2537d8980442e47f70e2a9931`
- 原始描述：`urdf/gemini_335_336.urdf.xacro`
- 网格：`meshes/gemini335_336/` 下 10 个 STL
- 许可证：上游 `LICENSE`，Apache License 2.0

## 转换

在仓库根目录使用 Xacro 2.1.1：

```sh
.venv/bin/xacro assets/sensors/orbbec/gemini336/source/urdf/gemini_335_336.urdf.xacro -o assets/sensors/orbbec/gemini336/gemini336.urdf
sed -i 's#package://orbbec_camera/meshes/gemini335_336/#meshes/#g' assets/sensors/orbbec/gemini336/gemini336.urdf
```

展开只生成 URDF 描述；路径替换将 ROS 包 URI 指向相邻的本地 `meshes/` 目录。未修改 STL。源文件、派生 URDF 和完整许可证副本均保存在 `assets/sensors/orbbec/gemini336/`。

## MotrixSim 0.10.0 验证

运行环境为仓库 `.venv`，MotrixSim 与 motrixsim-core 均为 0.10.0。加载命令：

```sh
.venv/bin/python - <<'PY'
import motrixsim as mx

model = mx.load_model("assets/sensors/orbbec/gemini336/gemini336.urdf")
data = mx.SceneData(model)
mx.forward_kinematic(model, data)
print("Gemini 336 URDF loaded; SceneData and forward kinematics succeeded")
PY
```

结果：`load_model`、`SceneData` 创建及 `forward_kinematic` 全部成功。解析派生 URDF 得到 10 个网格引用，所有路径均存在；逐一比较 SHA-256 后，10 个本地网格与上游 STL 完全一致。具体运行输出见 `motrixsim-load.log`，哈希清单见 `SHA256SUMS`（在仓库根目录执行 `sha256sum -c outputs/gemini336-import/2026-11-16/SHA256SUMS` 可复核）。

## 限制

本次验证覆盖描述加载和前向运动学，不验证相机成像传感器、图形渲染或实验室安装位姿。该资产是维护者批准生成的派生 URDF；来源 Xacro 和网格仍保持原样。
