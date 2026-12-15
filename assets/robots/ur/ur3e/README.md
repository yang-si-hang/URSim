# Universal Robots UR3e

此目录保留 Universal Robots 官方 ROS 2 描述源文件、配置、UR3e 网格和许可证，以及为 MotrixSim 生成的派生 URDF。源网格和 Xacro 均未修改。

## 文件

- `source/urdf/`：官方 URDF/Xacro 描述及其宏依赖。
- `source/config/ur3e/`：官方关节限制、运动学、物理和视觉参数。
- `source/meshes/ur3e/`：官方 UR3e visual DAE 与 collision STL 网格。
- `ur3e.urdf`：展开后的 MotrixSim 派生模型，网格引用指向 `source/meshes/ur3e/`。
- `LICENSE`：上游 BSD-3-Clause 许可文本。

## 来源与转换

- 上游：[`UniversalRobots/Universal_Robots_ROS2_Description`](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)，提交 `0eb1a861f7772fceb38510d90fa2f98ec668070c`。
- 模型入口：`source/urdf/ur.urdf.xacro`，参数 `ur_type:=ur3e`。
- 转换工具：Xacro 2.1.1；先将 `$(find ...)` 指向本地保留的官方包路径，再展开；生成的绝对资源路径改为相对路径。转换脚本及命令记录见 [`results/ur3e-import/2026-11-16/`](../../../../results/ur3e-import/2026-11-16/)。
- MotrixSim 验证：0.10.0 下加载、创建 `SceneData` 和 `forward_kinematic` 均成功。

UR3e URDF 本身不包含项目力矩 actuator。选择工作单元力矩模式时，场景构建器在内存 MSD 模型中为六个关节添加 motor actuator，范围来自 [`joint_effort_limits.yaml`](../joint_effort_limits.yaml)；派生 URDF 和上游资产保持不变。
