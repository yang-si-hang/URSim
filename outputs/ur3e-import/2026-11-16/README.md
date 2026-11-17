# UR3e 导入与验证记录

## 来源

- 上游仓库：`UniversalRobots/Universal_Robots_ROS2_Description`
- 固定分支与提交：`rolling`，`0eb1a861f7772fceb38510d90fa2f98ec668070c`
- 模型入口：`urdf/ur.urdf.xacro`，参数 `ur_type:=ur3e`
- 配置：`config/ur3e/`
- 网格：7 个 visual DAE 和 7 个 collision STL
- 许可：仓库 `LICENSE` 中的 BSD-3-Clause。`package.xml` 对 UR20 网格单独列出的条款不适用于本次 UR3e 网格。

## 转换

保留上游 Xacro、配置、网格和许可证。`convert_ur3e.py` 将 Xacro 副本里的 `$(find ur_description)` 和视觉参数包路径替换为本地暂存包目录，再用 Xacro 2.1.1 展开官方入口。派生 URDF 将绝对 `file://` 网格 URI 改为指向保留源网格的相对路径；没有编辑或重建网格。

在仓库根目录运行：

```sh
.venv/bin/python outputs/ur3e-import/2026-11-16/convert_ur3e.py
```

## MotrixSim 0.10.0 验证

```sh
.venv/bin/python - <<'PY'
import motrixsim as mx

model = mx.load_model("assets/robots/ur/ur3e/ur3e.urdf")
data = mx.SceneData(model)
mx.forward_kinematic(model, data)
print("UR3e URDF loaded; SceneData and forward kinematics succeeded")
PY
```

模型加载、`SceneData` 创建及前向运动学均成功。解析派生 URDF 得到 14 个网格引用，路径全部存在；模型和源文件的 SHA-256 清单见 `SHA256SUMS`，可在仓库根目录运行 `sha256sum -c outputs/ur3e-import/2026-11-16/SHA256SUMS` 复核。运行输出见 `motrixsim-load.log`。

MotrixSim 0.10.0 对 URDF 的六个关节各报告一次 `joint velocity limit is not supported yet`。因此验证确认模型可加载及运动学可运行，但 URDF 的速度限位没有由该加载器支持；场景控制器不得假定这些限位已生效。
