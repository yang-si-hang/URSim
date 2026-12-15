当需要了解项目背景（设计、方案、目录职责等）时，必须先查阅 `wiki/` 下的文档，再进行后续操作。

## Project Overview

URSim 用于搭建实验室 UR 设备对应的仿真场景，为在其他项目中运行的算法提供验证环境。算法代码暂不迁入本仓库，也暂不在本仓库中对齐算法接口。

目标设备为两台 UR10e、一台 UR3e、Gemini 336 与 Gemini 305 相机，以及 Robotiq 2F-85 末端夹爪。仿真运行时固定为 Motrixsim 0.10.0。场景与资产设计边界见 [`wiki/design/ur-simulation.md`](wiki/design/ur-simulation.md)。

## Directory Structure

- `assets/robots/ur/`：UR 机器人模型及其分发许可说明。
- `assets/scenes/`：可复用的场景组合；`ur_workcell/` 预留给首个 UR 工作单元。
- `assets/objects/`：可复用的工件、夹具和环境物体资产。
- `assets/common/`：多个机器人或场景共用的材质、纹理等资源。
- `check/`：统一质量入口及可复用的静态/资产完整性检查，与项目功能脚本分开存放。
- `tasks/`：任务特有配置，可引用共享资产，不复制模型。
- `scripts/`：场景运行和资产转换等项目命令入口。
- `tests/`：场景配置、资产引用及加载约束的检查。
- `results/`：审阅后需要长期引用的验证结果与证据索引。
- `wiki/design/`：设计约定与技术决策。
- `wiki/plan/`：实施计划。

## Task Conventions

- 新增功能按 `design -> plan -> coding` 流程执行，具体规则见下方 Workflow。
- 场景、任务应引用 `assets/` 中的共享机器人和物体资产，避免重复存放模型。
- 未确认的 Motrixsim 配置和真机参数不得凭猜测填写；记录为待确认事项。
- 资产可分发，但不允许修改；项目文档不要求记录资产来源。引入资产时应保留或核对其许可条款，确保与该约束一致。

## Verification Proportionality and Termination

- Match verification depth to task scope and risk.
- Define explicit acceptance criteria before implementation.
- Prefer minimum sufficient verification.
- Avoid redundant tests and unnecessary agent delegation.
- Justify additional tests by concrete unresolved risks.
- Stop once the acceptance criteria are satisfied.
- Report out-of-scope uncertainties without blocking delivery.
- Provide actionable, evidence-based conclusions.
- Preserve mandatory safety checks.

## Code Rules

See [CODE_RULES.md](CODE_RULES.md)  for typing, design discipline, test code, and pre-commit rules（与 motrix-gen 的规则同源，本仓库同样强制执行）。

## Workflow

新增 feature 时遵循 `design -> plan -> coding`：

- 先在 `wiki/design/` 沉淀设计；如果已有相关主题文档，更新原文档。
- 再在 `wiki/plan/` 维护带 TODO list 的实现计划。
- 按 plan 编码；计划完整落地后删除对应 plan 文档。
- 项目所有文档都必须在仓库根目录的 [`INDEX.md`](INDEX.md) 中列出相对路径链接和简要说明，以便快速定位；新增、移动或删除文档时，同步更新索引。
  Wiki 文档维护遵循以上设计、计划、索引与产物路径约定；各主题的具体设计和实施状态记录在对应的 `wiki/design/`、`wiki/plan/` 与 `wiki/blog/` 文档中。

## 产物路径

- 运行实验、评估器、仿真和模型调用生成的产物必须写入仓库内的 `outputs/<task>/<date>/`，并在对应 blog/plan 记录中使用该相对路径。
- 审阅后需要长期引用的结果归档到 `results/<task>/<date>/`，保留原始运行路径及证据链接。
- 不要把正式产物、报告、图像、审计记录或验证日志写入 `/tmp`、用户 home 或其他系统临时目录。系统临时目录只允许保存进程运行时的短生命周期文件， 任务完成后应将需要保留的内容复制到项目 `outputs/`。
- 产物中不得写入 API key、token 或其他凭据；命令可以从项目外的受控凭据文件 读取密钥，但日志和文档只记录配置名、模型名和 endpoint。

## Code Style & Quality

- 代码格式化：`npm run format`（`ruff format` + `prettier`）。
- 新增源文件时，按项目规范使用 `npm run add-header` 添加 License Header。
- 代码质量检查：`check/check_quality.sh`。
- 测试：使用 `uv run --no-sync pytest`，根据变更范围和风险选择必要的测试。
- 提交前完成格式化、质量检查及相关测试，不得绕过强制检查。
- 遵循最小充分验证原则，满足验收标准后停止验证。
