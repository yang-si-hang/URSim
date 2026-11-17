# Gemini 305 导入与验证记录

## 来源

- 上游仓库：`orbbec/OrbbecSDK_ROS1`
- 固定提交：`3be4b7f0c2eed8c2537d8980442e47f70e2a9931`
- 原始描述：`urdf/gemini_305.urdf.xacro`
- 网格：`meshes/gemini305/` 下 7 个 STL；URDF 引用其中 5 个
- 许可证：上游 `LICENSE`，Apache License 2.0

## 转换

在仓库根目录使用 Xacro 2.1.1：

```sh
.venv/bin/xacro assets/sensors/orbbec/gemini305/source/urdf/gemini_305.urdf.xacro -o assets/sensors/orbbec/gemini305/gemini305.urdf
sed -i 's#package://orbbec_camera/meshes/gemini305/#meshes/#g' assets/sensors/orbbec/gemini305/gemini305.urdf
```

展开只生成 URDF 描述；路径替换将 ROS 包 URI 指向同目录的本地 `meshes/`。未编辑 STL。源文件、派生 URDF 和许可证副本均保存在 `assets/sensors/orbbec/gemini305/`。

## MotrixSim 0.10.0 验证

```sh
.venv/bin/python - <<'PY'
import motrixsim as mx

model = mx.load_model("assets/sensors/orbbec/gemini305/gemini305.urdf")
data = mx.SceneData(model)
mx.forward_kinematic(model, data)
print("Gemini 305 URDF loaded; SceneData and forward kinematics succeeded")
PY
```

结果：模型加载、`SceneData` 创建及前向运动学全部成功。解析派生 URDF 得到 5 个网格引用，路径均存在；7 个本地 STL 均与上游文件 SHA-256 一致。运行输出见 `motrixsim-load.log`，哈希清单见 `SHA256SUMS`；在仓库根目录可运行 `sha256sum -c outputs/gemini305-import/2026-11-16/SHA256SUMS` 复核。

本次验证覆盖描述加载和前向运动学，不验证相机成像传感器、图形渲染或实验室安装位姿。
