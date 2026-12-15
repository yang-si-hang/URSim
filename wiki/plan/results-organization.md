# 长期结果与代码入口整理

摘要：按 [运行产物与长期结果设计](../design/results-organization.md) 实施根目录 `results/`，迁移 5 个可复用脚本，并在移动跨仓库证据前取得逐项处置决定。

## 当前工作树

首批五项结果和五个脚本已迁移。两份场景内参仍在原路径。Terra 判定分歧和 seed 80 探索的原始录制按已确认的范围清理，RPent 保留回读摘要。下表记录首批审查时的原路径。脚本验证产物位于 `outputs/results-organization/2026-12-05/`。

## 实施清单

- [ ] 定稿首批结果。确认下表 14 项处置，建立旧路径、新路径和引用方的映射。其余候选从 [产物盘点](../research/outputs-inventory.md) 逐批补充。
- [ ] 建立 `results/` 目录和入口说明，同步根索引、项目命令文档及 `AGENTS.md` 的产物路径约定，明确运行时输出和长期归档的落点。
- [ ] 迁移 UR3e 转换工具、两份轨迹绘图工具、两份 Gemini 336 惯量计算工具。更新导入记录、命令示例及根索引，清理对应字节码缓存。
- [ ] 归档两份原始内参，生成专用场景内参配置，更新场景引用与 SHA-256、URSim 质量检查和 RPent 配置锁。验收要求为两台相机的已确认数值不变、正式配置哈希与原始结果链接均可核对。
- [ ] 迁移获确认的小型证据，更新 URSim 与 RPent 的 Wiki、命令、配置及回读路径。保留仍被引用的录制，核对结果页链接到原始文件。
- [ ] 验证新增路径和引用均可解析，旧路径无待更新消费者。用现有配置核对 UR3e 派生 URDF 与网格加载，用历史 MCAP 样例验证绘图，用已有惯量报告对照复算。运行格式化、质量入口和相关定向测试。迁移的历史证据用 SHA-256 或结构化内容对照核验。
- [ ] 验收后删除本计划并同步 Wiki 和根目录索引。

## RPent Wiki 引用待确认

前五项已移至 `results/ur_light_switch/` 下的对应相对路径。表中的大小为审查时的原始录制大小，结果与采样信息依据 RPent 回读。表中路径位于 `outputs/ur_light_switch/`，完整路径和引用来源见 [产物盘点](../research/outputs-inventory.md#现存文件的显式路径引用)。

| 原路径                                                                                                                      | 引用用途                                                         | 建议供确认                                                                                                                                            |
| --------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| `2026-11-26/dual-robot-reset-check.json`                                                                                    | 双机历史关节快照复位、场景随机化和相机稳定性对照                 | 迁入 results，保留 Tel-ur 快照来源。                                                                                                                  |
| `2026-11-27/flange-press-endpoint-20hz/README.md`                                                                           | 20 Hz 正式脚本基线，撤离和回位确认开启，记录瞬时越程和缺少接触对 | 迁入结果页，配置、MCAP 和复现脚本继续通过明确路径引用。                                                                                               |
| `2026-11-27/ursim-tool-feedback/result.yaml`                                                                                | 工具反馈验收，自由空间到位与跨接触面路径拒绝                     | 迁入 results，保留定点回放证据链接。                                                                                                                  |
| `2026-11-27/ursim-verification/result.yaml`                                                                                 | URSim/RPent HTTP 交接，自由空间、阻塞路径和随机场景复验          | 迁入 results，核对其相对证据链接。                                                                                                                    |
| `2026-11-28/deepseek-seed0-5hz/coordinator-validation.json`                                                                 | DeepSeek 固定场景超时，3005 组同步样本和 5 Hz 回读               | 迁入 results，保留原录制路径。                                                                                                                        |
| `2026-12-02/terra-medium-memory-sam3-5hz/server/model-2c62cb6d7c284003baa3a40647625418.mcap`（421 MiB）                     | Terra 文本记忆运行，模型报成功但 Env 判失败                      | 经确认删除录制，保留 [RPent 回读](../../../RPent/outputs/ur_light_switch/2026-12-02/terra-medium-memory-sam3-5hz/readback.json)。                     |
| `2026-12-03/sol-medium-random-explore-sam3-5hz-124510/randomized-scene.yaml`                                                | seed 31 随机位姿探索的精确场景清单                               | 保留原清单，与录制及 RPent 回读绑定。                                                                                                                 |
| `2026-12-03/sol-medium-random-explore-sam3-5hz-124510/server/model-952dff57083b451e86f6a1b17f319326.mcap`（370 MiB）        | seed 31 探索成功并写入后续使用的记忆                             | 保留原录制，作为记忆来源和随机场景基准。                                                                                                              |
| `2026-12-03/sol-medium-random-memory-eval-sam3-5hz-131741/server/model-b1bbb7c92c2844f3a039e7ccd4ee88a0.mcap`（465 MiB）    | seed 66 只读使用 seed 31 语料，Env 确认开启                      | 保留原录制，作为独立评测证据。                                                                                                                        |
| `2026-12-03/sol-medium-random-memory-explore-sam3-5hz-135340/server/model-3569ab109bb2447c9a2e2ccbe7bc3ae1.mcap`（831 MiB） | seed 80 同轮记忆读写，Env 确认开启                               | 经确认删除录制，保留 [RPent 回读](../../../RPent/outputs/ur_light_switch/2026-12-03/sol-medium-random-memory-explore-sam3-5hz-135340/readback.json)。 |
| `2026-12-03/sol-medium-rotated-view-sam3-5hz-011313/server/model-72bbcf10aafe4954b58ebaf691c77357.mcap`（1021 MiB）         | Sol 同配置首次运行 SDK 超时，零移动，完整封装                    | 经确认删除录制，保留 [RPent 回读](../../../RPent/outputs/ur_light_switch/2026-12-03/sol-medium-rotated-view-sam3-5hz-011313/readback.json)。          |
| `2026-12-03/sol-medium-rotated-view-sam3-5hz-095145/server/model-6b9c4980bede484fac153a21db34fe10.mcap`（344 MiB）          | Sol 同配置复跑成功，Env 确认开启                                 | 保留原录制，作为固定场景成功基准及 LeRobot 派生数据集的数据来源。                                                                                     |
| `2026-12-03/terra-medium-rotated-view-sam3-5hz/server/model-fea5767a2cd9482db5cf12c77be49548.mcap`（445 MiB）               | Terra 偏航取证，进程以 143 退出，事后封装，Env 判失败            | 经确认删除录制，保留 [RPent 回读](../../../RPent/outputs/ur_light_switch/2026-12-03/terra-medium-rotated-view-sam3-5hz/readback.json)。               |
| `2026-12-03/terra-medium-top-side-sam3-5hz/server/model-1f0a9d7a082b4d47a45d7ca61f622e67.mcap`（770 MiB）                   | Terra 顶侧视角取证，用尽运动预算，模型不确定且 Env 判失败        | 经确认删除录制，保留 [RPent 回读](../../../RPent/outputs/ur_light_switch/2026-12-03/terra-medium-top-side-sam3-5hz/readback.json)。                   |
