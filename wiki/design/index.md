# 设计文档

摘要：URSim 的设计文档入口，汇总仓库分层、UR 资产要求、工作单元场景、任务场景及数据集录制约定。

- [Light switch 视觉模型任务设计](light-switch-vision-agent.md)：记录工具边界、Prompt、人工基线和视觉闭环验收标准。
- [UR 仿真场景、资产组织与数据集录制方案](ur-simulation.md)：定义工作单元与任务场景、共享资产约束、SHA 固定的机器人相机手眼外参及 MCAP 录制契约。
- [UR 工作单元关节与夹爪控制](ur-control.md)：定义 UR 在线计算力矩运行控制、旧 PD baseline 边界、各机器人增益来源、命令限幅和 Robotiq 2F-85 开合语义。
- [UR 笛卡尔轨迹规划](cartesian-trajectory.md)：定义 movel 对齐的轨迹接口，以及基于编译惯量的逆动力学前馈模型与边界。
- [项目命令与运行说明](project-command.md)：汇总环境检查、格式与测试、机器人/夹爪控制、场景预览及资产处理命令。
- [运行产物与长期结果](results-organization.md)：定义根目录 results、运行产物和可复用工具的归属。
