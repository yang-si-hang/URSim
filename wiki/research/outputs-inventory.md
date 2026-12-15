# outputs 产物清理盘点

摘要：按 `outputs/<task>/<date>/` 盘点当前产物目录，概述用途、仓库内引用和清理前应保留的依据。本清单是清理决策辅助，不代表产物已过期；涉及标定、审计、基准或 MCAP 的记录在确认复现价值前不建议删除。

引用状态按 `INDEX.md`、`wiki/`、`README.md`、`tasks/`、`scripts/` 和 `tests/` 中是否出现该目录路径判断；目录内 README、results 等自述文件也单独提示。引用情况只反映当前仓库文本引用，不等于运行时无引用。

| 产物目录                                 | 文件数 | 日期                                                                                                       | 用途（按目录名及内容推断）                                       | 仓库引用/清理提示                                                     |
| ---------------------------------------- | -----: | ---------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------- | --------------------------------------------------------------------- |
| `asset-source-audit/`                    |      2 | 2026-11-18                                                                                                 | asset source audit 相关实验、检查或运行记录。                    | 有仓库文本引用（INDEX.md, README.md）；先确认引用目标和保留需求。     |
| `cartesian-trajectory/`                  |     41 | 2026-11-24, 2026-11-25                                                                                     | cartesian trajectory 相关实验、检查或运行记录。                  | 有仓库文本引用（INDEX.md, wiki）；先确认引用目标和保留需求。          |
| `gemini305-import/`                      |      6 | 2026-11-16                                                                                                 | gemini305 import 相关实验、检查或运行记录。                      | 有仓库文本引用（INDEX.md, wiki, scripts）；先确认引用目标和保留需求。 |
| `gemini336-import/`                      |     14 | 2026-11-16                                                                                                 | gemini336 import 相关实验、检查或运行记录。                      | 有仓库文本引用（INDEX.md, wiki, scripts）；先确认引用目标和保留需求。 |
| `gemini336-physical-properties/`         |      8 | 2026-11-18                                                                                                 | gemini336 physical properties 相关实验、检查或运行记录。         | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `gemini336-wrist-fixture/`               |      8 | 2026-11-18                                                                                                 | gemini336 wrist fixture 相关实验、检查或运行记录。               | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `ik-formal-base/`                        |     17 | 2026-12-01                                                                                                 | ik formal base 相关实验、检查或运行记录。                        | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `ik-frame-audit/`                        |      4 | 2026-12-01                                                                                                 | ik frame audit 相关实验、检查或运行记录。                        | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `quaternion-conversion/`                 |      6 | 2026-12-03                                                                                                 | quaternion conversion 相关实验、检查或运行记录。                 | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `recording-architecture/`                |      3 | 2026-11-27                                                                                                 | recording architecture 相关实验、检查或运行记录。                | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `rnea-evaluation/`                       |      5 | 2026-11-30                                                                                                 | rnea evaluation 相关实验、检查或运行记录。                       | 有仓库文本引用（INDEX.md, wiki）；先确认引用目标和保留需求。          |
| `robotiq-position-dynamics/`             |      2 | 2026-11-24                                                                                                 | robotiq position dynamics 相关实验、检查或运行记录。             | 有仓库文本引用（INDEX.md, wiki, scripts）；先确认引用目标和保留需求。 |
| `turn-light-switch/`                     |     33 | 2026-11-18, 2026-11-20, 2026-11-21, 2026-11-26                                                             | turn light switch 相关实验、检查或运行记录。                     | 有仓库文本引用（INDEX.md, wiki, tasks）；先确认引用目标和保留需求。   |
| `turn_light_switch/`                     |     40 | 2026-11-21, 2026-11-24, 2026-11-25, 2026-11-27                                                             | turn light switch 相关实验、检查或运行记录。                     | 有仓库文本引用（INDEX.md, wiki, tasks）；先确认引用目标和保留需求。   |
| `ur-contact-wrench/`                     |      5 | 2026-12-01                                                                                                 | ur contact wrench 相关实验、检查或运行记录。                     | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `ur-fk-pose-visualization/`              |      5 | 2026-11-20                                                                                                 | ur fk pose visualization 相关实验、检查或运行记录。              | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `ur-light-switch-smoke/`                 |      4 | 2026-12-01                                                                                                 | ur light switch smoke 相关实验、检查或运行记录。                 | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `ur-model-audit/`                        |      8 | 2026-11-24                                                                                                 | ur model audit 相关实验、检查或运行记录。                        | 有仓库文本引用（INDEX.md, scripts）；先确认引用目标和保留需求。       |
| `ur-position-control/`                   |      3 | 2026-11-17, 2026-11-24                                                                                     | ur position control 相关实验、检查或运行记录。                   | 有仓库文本引用（INDEX.md, wiki）；先确认引用目标和保留需求。          |
| `ur-torque-control/`                     |     62 | 2026-11-22, 2026-11-23, 2026-11-24                                                                         | ur torque control 相关实验、检查或运行记录。                     | 有仓库文本引用（INDEX.md, wiki, scripts）；先确认引用目标和保留需求。 |
| `ur-workcell-scene/`                     |     20 | 2026-11-16, 2026-11-17, 2026-11-18, 2026-11-20                                                             | ur workcell scene 相关实验、检查或运行记录。                     | 有仓库文本引用（INDEX.md, wiki, scripts）；先确认引用目标和保留需求。 |
| `ur10e-fk-reproduction/`                 |      3 | 2026-11-20                                                                                                 | ur10e fk reproduction 相关实验、检查或运行记录。                 | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `ur10e-gemini336-camera/`                |      3 | 2026-11-20                                                                                                 | ur10e gemini336 camera 相关实验、检查或运行记录。                | 有仓库文本引用（INDEX.md, scripts）；先确认引用目标和保留需求。       |
| `ur10e-gemini336-extrinsic-calibration/` |      4 | 2026-11-20                                                                                                 | ur10e gemini336 extrinsic calibration 相关实验、检查或运行记录。 | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `ur10e_x_motion/`                        |      3 | 2026-11-25                                                                                                 | ur10e x motion 相关实验、检查或运行记录。                        | 未见外部文本引用；检查目录内说明后再决定是否可删。                    |
| `ur3e-computed-torque/`                  |      7 | 2026-11-25                                                                                                 | ur3e computed torque 相关实验、检查或运行记录。                  | 有仓库文本引用（INDEX.md, wiki）；先确认引用目标和保留需求。          |
| `ur3e-fk-reproduction/`                  |      3 | 2026-11-20                                                                                                 | ur3e fk reproduction 相关实验、检查或运行记录。                  | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `ur3e-gemini336-camera/`                 |      2 | 2026-11-20                                                                                                 | ur3e gemini336 camera 相关实验、检查或运行记录。                 | 有仓库文本引用（scripts）；先确认引用目标和保留需求。                 |
| `ur3e-gemini336-camera-aimed-at-table/`  |      2 | 2026-11-20                                                                                                 | ur3e gemini336 camera aimed at table 相关实验、检查或运行记录。  | 未见外部文本引用；检查目录内说明后再决定是否可删。                    |
| `ur3e-gemini336-extrinsic-calibration/`  |      3 | 2026-11-20                                                                                                 | ur3e gemini336 extrinsic calibration 相关实验、检查或运行记录。  | 有仓库文本引用（INDEX.md）；先确认引用目标和保留需求。                |
| `ur3e-import/`                           |     21 | 2026-11-16                                                                                                 | ur3e import 相关实验、检查或运行记录。                           | 有仓库文本引用（INDEX.md, wiki, scripts）；先确认引用目标和保留需求。 |
| `ur_closed_loop_step/`                   |     22 | 2026-12-02                                                                                                 | ur closed loop step 相关实验、检查或运行记录。                   | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `ur_contact_wrench/`                     |      9 | 2026-12-03                                                                                                 | ur contact wrench 相关实验、检查或运行记录。                     | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |
| `ur_light_switch/`                       |    192 | 2026-11-25, 2026-11-26, 2026-11-27, 2026-11-28, 2026-11-29, 2026-11-30, 2026-12-01, 2026-12-02, 2026-12-03 | ur light switch 相关实验、检查或运行记录。                       | 有仓库文本引用（INDEX.md, wiki, tasks）；先确认引用目标和保留需求。   |
| `ur_workcell_binding/`                   |     21 | 2026-12-02                                                                                                 | ur workcell binding 相关实验、检查或运行记录。                   | 有仓库文本引用（wiki）；先确认引用目标和保留需求。                    |

## 内容复核与清理候选

初次扫描覆盖 `outputs/` 下 591 个文件（含隐藏文件），共约 22.47 GiB。对同大小文件计算 SHA-256，对三份 `.mcap.partial` 逐条检查 MCAP 记录边界，并在 URSim 与可读的 RPent 文档和相关运行记录中核对候选引用。以下路径均相对于 `outputs/`。

### 已清理

| 候选路径                                                                |  字节数 | 依据与保留位置                                                                                                                                  |
| ----------------------------------------------------------------------- | ------: | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur_light_switch/2026-12-03/sol-medium-random-explore-sam3-5hz-124316/` |   1,209 | 仅有一份场景 YAML 和空的 `server/`，无运行结果。场景字节与同日成功运行 `sol-medium-random-explore-sam3-5hz-124510/randomized-scene.yaml` 相同。 |
| `cartesian-trajectory/2026-11-25/original-2ms.csv`                      | 688,813 | 与同日 `computed-torque/offline.csv` 字节相同，已检索范围内未发现对候选路径的引用。                                                             |

表中 4 项已清理。另已更新对应 README，再删除场景校验日志副本和 viewer 审计 JSON 副本，并清理 Python 字节码缓存。本批共删除 7 个文件，文件大小合计 794,810 字节。

经确认清理 Sol SDK 超时录制、Codex 未封装录制、Terra 顶侧视角录制及 Terra 退出码 143 录制，共 4 项、2,967,003,795 字节。三份正式录制的 RPent 回读入口见实施计划。

### 保留依据

- 重新核对发现 `recording-image-cdr.log` 和 `recording-image-cdr-aligned.log` 的时间戳等内容不同，两份运行日志均保留。

- `ur10e_x_motion/2026-11-25/` 内的轨迹 JSON 与 `turn_light_switch/2026-11-25/trajectory_x_015.json` 相同，但录制配置与完整 MCAP 提供了独立的运行记录，保留整组便于复放。
- `ur3e-gemini336-camera-aimed-at-table/2026-11-20/` 内有朝向桌面的原始 overscan 和畸变图，两份图像都未找到字节相同的副本，可用于核对该相机视角。
- UR3e 导入 staging 与 Gemini 336 网格中的字节重复文件，以及不同 episode 下的同内容场景、预检文件，仍承担相对路径或单次运行复现用途。
- 其余已封装的 MCAP 通过首尾标记检查。这项检查不涵盖录制内容完整性或复现价值，保留已有实验记录。

## 代码文件与跨目录引用

### 可执行源码

本节清单含 6 个 Python 脚本和 1 个 Shell 脚本。Xacro、URDF 和 XML 是模型描述。路径相对于 `outputs/`。

- `cartesian-trajectory/2026-11-25/compare_computed_torque.py`
- `cartesian-trajectory/2026-11-25/diagnose_tracking.py`
- `quaternion-conversion/2026-12-03/verify-historical-pose.sh`
- `ur_light_switch/2026-11-27/flange-press-endpoint-20hz/reproduce.py`
- `ur_light_switch/2026-11-27/flange-press-endpoint-20hz/verify.py`
- `ur_light_switch/2026-11-27/ursim-verification/probe.py`
- `ur_light_switch/2026-11-28/deepseek-seed0-5hz/coordinator_readback.py`

### 现存文件的显式路径引用

以下 46 个文件在 URSim 产物目录以外的文本或 RPent Wiki 中有显式路径。范围包括文档、场景配置、命令示例和脚本默认输出。目录链接、变量拼接路径、产物内部链接及 RPent 运行目录未计入。路径相对于 `outputs/`，括号内列出引用来源。

- `robotiq-position-dynamics/2026-11-24/robotiq-position-step-response.csv`（`INDEX.md`）
- `robotiq-position-dynamics/2026-11-24/robotiq-position-step-response.md`（`INDEX.md`、`wiki/design/ur-control.md`、`wiki/plan/robotiq-position-dynamics.md`）
- `turn_light_switch/2026-11-24/23ab339357844f6397c360d9091f0d65.mcap`（`INDEX.md`）
- `turn_light_switch/2026-11-24/27102722e6484998bba40221a2cce820.mcap`（`INDEX.md`）
- `turn_light_switch/2026-11-24/3dd7ea29b1994544a348e483e713743f.mcap`（`INDEX.md`）
- `turn_light_switch/2026-11-24/4ee778a3b00e4d27bc53412f24dcfe27.mcap`（`INDEX.md`）
- `turn_light_switch/2026-11-24/README.md`（`INDEX.md`）
- `turn_light_switch/2026-11-24/d7f30d3daf67403b8459a313ee1268c1.mcap`（`INDEX.md`）
- `turn_light_switch/2026-11-24/recording-verification.json`（`INDEX.md`）
- `turn_light_switch/2026-11-24/velocity-reference-comparison.json`（`INDEX.md`）
- `turn_light_switch/2026-11-25/118c6f521e8846828e862f6b6fc88c3e.mcap`（`wiki/plan/cartesian-trajectory.md`）
- `turn_light_switch/2026-11-25/6e031956ad7546ac90b2aab806552ccb.mcap`（`INDEX.md`、`tasks/turn_light_switch/README.md`）
- `turn_light_switch/2026-11-27/5b8335cb1fa6451c8e0055d09dd9f896.mcap`（`INDEX.md`）
- `ur-light-switch-smoke/2026-12-01/geometric-depth.json`（`wiki/blog/ur10e-ik-formal-base.md`）
- `ur-light-switch-smoke/2026-12-01/press-interruption.json`（`wiki/blog/ur10e-ik-formal-base.md`）
- `ur-model-audit/2026-11-24/actuators.csv`（`INDEX.md`）
- `ur-model-audit/2026-11-24/compiled-links.csv`（`INDEX.md`）
- `ur-model-audit/2026-11-24/joints.csv`（`INDEX.md`）
- `ur-model-audit/2026-11-24/position-mode-motion.csv`（`INDEX.md`）
- `ur-model-audit/2026-11-24/runtime-position-controller-motion.csv`（`INDEX.md`）
- `ur-model-audit/2026-11-24/source-inertials.csv`（`INDEX.md`）
- `ur-model-audit/2026-11-24/ur-dynamics-model-audit.md`（`INDEX.md`）
- `ur-model-audit/2026-11-24/ur-dynamics-model-audit.txt`（`INDEX.md`）
- `ur_contact_wrench/2026-12-03/acceptance.json`（`wiki/plan/unified-ur-controller.md`）
- `ur_light_switch/2026-11-27/collision-visual-audit.json`（`INDEX.md`）
- `ur_light_switch/2026-11-27/collision-visual-audit.log`（`INDEX.md`）
- `ur_light_switch/2026-11-27/collision-visual-audit.md`（`INDEX.md`、`wiki/design/ur-simulation.md`、`wiki/plan/light-switch-vision-agent.md`）
- `ur_light_switch/2026-11-27/contact-point-viewer/README.md`（`INDEX.md`）
- `ur_light_switch/2026-11-27/contact-point-viewer/launch.log`（`INDEX.md`）
- `ur_light_switch/2026-11-27/contact-point-viewer/tcp-axes-viewer.log`（`INDEX.md`）
- `ur_light_switch/2026-11-27/contact-point-viewer/viewer.log`（`INDEX.md`）
- `ur_light_switch/2026-11-27/flange-press-endpoint/endpoint.json`（`wiki/plan/light-switch-vision-agent.md`）
- `ur_light_switch/2026-11-27/precontact-to-contact-no-switch-collision/README.md`（`INDEX.md`、`wiki/plan/light-switch-vision-agent.md`）
- `ur_light_switch/2026-11-27/precontact-to-contact-no-switch-collision/precontact-to-contact-summary.json`（`INDEX.md`）
- `ur_light_switch/2026-11-27/precontact-to-contact-no-switch-collision/precontact-to-contact.mcap`（`INDEX.md`）
- `ur_light_switch/2026-11-27/precontact-to-contact-no-switch-collision/run.log`（`INDEX.md`）
- `ur_light_switch/2026-11-27/recording-api-verification/mcap-check.json`（`INDEX.md`）
- `ur_light_switch/2026-11-27/recording-api-verification/precontact-to-contact-summary.json`（`INDEX.md`）
- `ur_light_switch/2026-11-27/recording-api-verification/precontact-to-contact.mcap`（`INDEX.md`）
- `ur_light_switch/2026-11-27/recording-api-verification/run.log`（`INDEX.md`）
- `ur_light_switch/2026-11-27/socket-collision-fix.sha256`（`assets/objects/socket/README.md`）
- `ur_light_switch/2026-12-01/contact-wrench-tool/ursim-headless-check.yaml`（`wiki/plan/light-switch-vision-agent.md`）
- `ur_light_switch/2026-12-03/sol-medium-random-explore-sam3-5hz-124510/randomized-scene.yaml`（`../RPent/wiki/plan/ur-light-switch-agent.md`）
- `ur_light_switch/2026-12-03/sol-medium-random-explore-sam3-5hz-124510/server/model-952dff57083b451e86f6a1b17f319326.mcap`（`../RPent/wiki/plan/ur-light-switch-agent.md`）
- `ur_light_switch/2026-12-03/sol-medium-random-memory-eval-sam3-5hz-131741/server/model-b1bbb7c92c2844f3a039e7ccd4ee88a0.mcap`（`../RPent/wiki/plan/ur-light-switch-agent.md`）
- `ur_light_switch/2026-12-03/sol-medium-rotated-view-sam3-5hz-095145/server/model-6b9c4980bede484fac153a21db34fe10.mcap`（`../RPent/wiki/plan/ur-light-switch-agent.md`）

### 迁移设计与计划

五个可复用脚本已迁入 `scripts/`，五项长期结果见[结果索引](../../results/README.md)。Terra 判定分歧与 seed 80 探索的录制经确认清理，回读摘要的链接见实施计划。

采用仓库根目录的 `results/`。目录职责、脚本归属及引用要求见 [运行产物与长期结果](../design/results-organization.md)，首批迁移和 RPent Wiki 引用的逐项处置见 [长期结果与代码入口整理](../plan/results-organization.md)。

## 已清理的大体积录制

本批清理前 `outputs/` 含 579 个文件，文件大小合计约 18.48 GiB。下表按原始大小列出六项已确认并删除的录制，共约 6.10 GiB。六项均有 RPent 回读，均记录了超时、无 `finish` 和 Env 开启判定为空。已核对回读的录制文件名和采样数。RPent 保留了回读和相关请求测量，并标记了原录制处置。

| 相对于 `outputs/` 的路径                                                                                           |  MiB | 清理依据                                                                               | RPent 回读                                                                                                             |
| ------------------------------------------------------------------------------------------------------------------ | ---: | -------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `ur_light_switch/2026-12-01/terra-low-fast-matched-view-5hz/server/model-168fcb4c76474b30a16943e0073a4f12.mcap`    | 1047 | 按压前超时，未执行匹配位姿的撤离对照。若只需结论，可清理。                             | [回读](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-low-fast-matched-view-5hz/coordinator-readback.json)    |
| `ur_light_switch/2026-12-02/codex-low-on-demand-images/server/model-f7c6683931be4d90859c98c664010d41.mcap`         | 1044 | 两次移动后超时，主要用于按需取图与请求负载对照。保留回读和 RPent 请求记录后可清理。    | [回读](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-low-on-demand-images/coordinator-readback.json)         |
| `ur_light_switch/2026-12-02/codex-low-on-demand-images-repeat/server/model-5771364c302e47858c8c7da8e8cd6d6e.mcap`  | 1044 | 同配置重跑仍超时。保留回读和 `request-metrics.json`，即可查证长等待未复现和摇臂终态。  | [回读](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-low-on-demand-images-repeat/coordinator-readback.json)  |
| `ur_light_switch/2026-12-02/codex-low-dual-image-baseline/server/model-70665fdfef2f4213b1a81672ccca3a93.mcap`      | 1041 | 双路图像的对照基线，未完成开灯。若只需请求测量和结果对照，可清理；仍需逐帧比较时保留。 | [回读](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-low-dual-image-baseline/coordinator-readback.json)      |
| `ur_light_switch/2026-12-01/terra-low-fast-25moves-35turns-5hz/server/model-667b08fef61744f7ae718af96f6558e7.mcap` | 1038 | 首次响应流断开后超时。保留同设置重试原录制和首次回读后，可清理首次录制。               | [回读](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-low-fast-25moves-35turns-5hz/coordinator-readback.json) |
| `ur_light_switch/2026-12-01/terra-medium-new-prompt-sam3-5hz/server/model-906ce60997dd473a96f2eab7c45252d9.mcap`   | 1031 | 按压试探超差，超时前未回撤。若无需复盘 6.0 mm 超差及接触画面，可清理。                 | [回读](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-medium-new-prompt-sam3-5hz/coordinator-readback.json)   |

DeepSeek 5 Hz 集成验证、正式接触位姿验收、seed 31／66 成功基线和 LeRobot 源 MCAP 优先保留。

## 本批已清理的大体积录制

本批清理前 `outputs/` 含 575 个文件，合计约 12.38 GiB。以下按原始大小排序。引用核对范围为 URSim 代码与文档、RPent Wiki、可读的运行摘要与转录元数据。九项均已按确认删除，回读、请求测量、首次尝试日志及转录中的历史录制 ID 已保留。

| 相对于 `outputs/` 的路径                                                                                                           | MiB | 处置   | 清理依据                                                                                                                        | RPent 引用                                                                                                                                                                                                              |
| ---------------------------------------------------------------------------------------------------------------------------------- | --: | ------ | ------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur_light_switch/2026-12-02/codex-terra-low-pose-tolerance-sam3-5hz/server/model-435ee96ac6e848c5bdeaa3ce94ae88ee.mcap`            | 987 | 已清理 | 模型报成功，Env 判失败；终态角和两次超差已在回读中。保留同配置重试以及正式位姿容差验收。                                        | [计划 L43](../../../RPent/wiki/plan/ur-light-switch-agent.md#L43) · [readback.json](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-terra-low-pose-tolerance-sam3-5hz/readback.json)                            |
| `ur_light_switch/2026-12-01/terra-low-fast-sam3-5hz/server/model-8071c376989a42229731e6b38dda2d54.mcap`                            | 667 | 已清理 | 六次观测移动均到位，遮挡下以 uncertain 收尾，Env 判定为空，1,934 组观测的回读已存。                                             | [计划 L279](../../../RPent/wiki/plan/ur-light-switch-agent.md#L279) · [coordinator-readback.json](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-low-fast-sam3-5hz/coordinator-readback.json)                  |
| `ur_light_switch/2026-12-02/codex-low-default-on-demand-images/server/model-c781dea07df443b1a311dcd60731101c.mcap`                 | 643 | 已清理 | 35 轮上限，无 finish，Env 判定为空。保留请求测量和准备请求回放结果；只有需要逐帧 RGB 时才需留原件。                             | [计划 L263](../../../RPent/wiki/plan/ur-light-switch-agent.md#L263) · [coordinator-readback.json](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-low-default-on-demand-images/coordinator-readback.json)       |
| `ur_light_switch/2026-12-02/codex-terra-low-contact-sam3-5hz/server/model-3de039b9cc93424681b59e22e2816aef.mcap`                   | 590 | 已清理 | 14 次移动、13 次到位，未调用 SAM3，uncertain 收尾。保留单独的接触位姿正式验收录制。                                             | [计划 L67](../../../RPent/wiki/plan/ur-light-switch-agent.md#L67) · [readback.json](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-terra-low-contact-sam3-5hz/readback.json)                                   |
| `ur_light_switch/2026-12-01/terra-medium-sam3-5hz/server/model-985d3ed9318947cf911ef3e39087a9a9.mcap`                              | 527 | 已清理 | 五次移动后因深度和对齐证据不足停止，Env 判定为空。删除时把 Wiki 的服务器目录链接收敛到回读，同时标记 result.yaml 中的历史路径。 | [计划 L287](../../../RPent/wiki/plan/ur-light-switch-agent.md#L287) · [readback.json](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-medium-sam3-5hz/readback.json)                                            |
| `ur_light_switch/2026-12-02/codex-terra-low-replan-prompt-sam3-5hz/server/model-61aca37cac05453a81309f85bd5b9358.mcap`             | 457 | 已清理 | low 档报成功但 Env 判失败，回读记录 17 次运动和最终摇臂角；保留 medium 档成功对照。                                             | [计划 L22](../../../RPent/wiki/plan/ur-light-switch-agent.md#L22) · [readback.json](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-terra-low-replan-prompt-sam3-5hz/readback.json)                             |
| `ur_light_switch/2026-12-01/terra-low-fast-25moves-35turns-5hz-retry/server/model-43a9ac90c6b64012bacf236d4991703e.mcap`           | 419 | 已清理 | 同配置首轮已删除，这是重试的原始录制。两次接近超差均有数值回读。若需要保留该配置的最后一份原始回放，继续留存。                  | [计划 L273](../../../RPent/wiki/plan/ur-light-switch-agent.md#L273) · [coordinator-readback.json](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-low-fast-25moves-35turns-5hz-retry/coordinator-readback.json) |
| `ur_light_switch/2026-12-01/terra-low-fast-evidence-prompt-5hz/server/model-31a0d135ce3040bca13c55034dd43c33.mcap`                 | 331 | 已清理 | 探索 Prompt 的中间迭代，七次移动后 uncertain，Env 判定为空。回读保留换视角、超差和采样数据。                                    | [计划 L275](../../../RPent/wiki/plan/ur-light-switch-agent.md#L275) · [coordinator-readback.json](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-low-fast-evidence-prompt-5hz/coordinator-readback.json)       |
| `ur_light_switch/2026-12-03/sol-medium-random-explore-sam3-5hz-124327/server/.model-75f3398b0c494b3dad192b046b426789.mcap.partial` | 119 | 已清理 | 只有未封装录制。Wiki 引用首次尝试日志，成功复跑与 seed 31 场景清单均应保留。                                                    | [计划 L151](../../../RPent/wiki/plan/ur-light-switch-agent.md#L151) · [cli.log](../../../RPent/outputs/ur_light_switch/2026-12-03/sol-medium-random-explore-sam3-5hz-124327/cli.log)                                    |

九项文件大小合计 4,968,680,866 字节，约 4.63 GiB。

本轮保留 DeepSeek 5 Hz 集成回读的原录制、正式接触位姿验收、Sol seed 31／66 成功证据、固定场景 LeRobot 源录制，以及 Terra medium 重规划成功对照。

## 本批录制与 DeepSeek 清理

九项已确认清理。另依据 DeepSeek 模型调用范围删除 RNEA None 档原始录制和四个 DeepSeek 运行文件。URSim 本批清理文件大小合计 3,637,601,003 字节，约 3.39 GiB。保留录制回读、实验配置及复算脚本。

| 相对于 `outputs/` 的路径                                                                                                      | MiB | 处置   | 清理依据及引用更新                                                                                                                  | 来源                                                                                                                                                                                                        |
| ----------------------------------------------------------------------------------------------------------------------------- | --: | ------ | ----------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur_light_switch/2026-11-28/deepseek-seed0-5hz/model-90a9909ee13945cca89f516d11f61ad2.mcap`                                   | 990 | 已清理 | 600 秒超时，但原件用于复核双路 RGB 与状态同步。保留 URSim 回读及 RPent coordinator-result.yaml，移除 results/README.md 的原件链接。 | [RPent 计划 L300](../../../RPent/wiki/plan/ur-light-switch-agent.md#L300) · [保留证据](../../results/ur_light_switch/2026-11-28/deepseek-seed0-5hz/coordinator-validation.json)                             |
| `ur_light_switch/2026-12-03/sol-medium-seed66-on-demand-sam3-5hz-180941/server/model-b4dc186aa86347029cb72082680a2c0b.mcap`   | 691 | 已清理 | 属于开灯成功的双路回执对照。保留 timing-and-views.json、readback.json 及后续单路成功录制。                                          | [RPent 计划 L249](../../../RPent/wiki/plan/ur-light-switch-agent.md#L249) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-12-03/sol-medium-seed66-on-demand-sam3-5hz-180941/timing-and-views.json) |
| `ur_light_switch/2026-11-30/segmentation-depth-exploration/run/model-62faa2fe8f444098a3e654cc60ca64ca.mcap`                   | 316 | 已清理 | 分割与深度探索，第四次按压试探中断。保留 7.3 mm 偏差和 916 组观测回读，以及 coordinator-events.json。                               | [RPent 计划 L283](../../../RPent/wiki/plan/ur-light-switch-agent.md#L283) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-11-30/segmentation-depth-exploration/coordinator-readback.json)          |
| `ur_light_switch/2026-12-02/codex-terra-low-pose-tolerance-sam3-5hz-rerun/server/model-20182b0de9174ca09b67d7ab1044cb41.mcap` | 297 | 已清理 | 两次位置超差后回撤，模型不确定，Env 判失败。保留动作结果和正式位姿容差验收。                                                        | [RPent 计划 L45](../../../RPent/wiki/plan/ur-light-switch-agent.md#L45) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-terra-low-pose-tolerance-sam3-5hz-rerun/readback.json)         |
| `ur_light_switch/2026-12-02/terra-medium-on-reference-sam3-5hz/server/model-45d652ab9f8f45c396317e58a3fe0233.mcap`            | 272 | 已清理 | 模型误报成功，Env 判失败。保留回读及独立语料中的开启参考腕图和来源说明。                                                            | [RPent 计划 L186](../../../RPent/wiki/plan/ur-light-switch-agent.md#L186) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-12-02/terra-medium-on-reference-sam3-5hz/readback.json)                  |
| `ur_light_switch/2026-11-30/rnea-low-none-5hz/model-5c35fabe02aa4b12b55ae43728c5f576.mcap`                                    | 268 | 已清理 | Low 档第三次移动因位姿偏差中断。保留 Low/None 回读与结果清单，更新 RPent 指向 URSim 录制目录的链接，None 档原始 MCAP 也已清理。     | [RPent 计划 L295](../../../RPent/wiki/plan/ur-light-switch-agent.md#L295) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-11-30/rnea-low-none-5hz/low-mcap-verification.json)                      |
| `ur_light_switch/2026-12-02/codex-terra-first-turn-schema/server/model-8d913a3003b34217b3700f5941a1c822.mcap`                 | 229 | 已清理 | 首轮工具 Schema 验收依据是请求工具清单。保留 SAM3 开关对照及同目录约 1.4 MiB 的短录制。                                             | [RPent 计划 L84](../../../RPent/wiki/plan/ur-light-switch-agent.md#L84) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-terra-first-turn-schema/terra-first-request-tools.json)        |
| `ur_light_switch/2026-12-01/terra-low-fast-observation-prompt-5hz/server/model-d3bb75dd4e1d44d2820b8cee499d5ddb.mcap`         | 169 | 已清理 | 两次观测移动后因遮挡以不确定收尾。回读保留 494 组同步观测和动作结果。                                                               | [RPent 计划 L277](../../../RPent/wiki/plan/ur-light-switch-agent.md#L277) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-12-01/terra-low-fast-observation-prompt-5hz/coordinator-readback.json)   |
| `ur_light_switch/2026-12-02/codex-terra-low-wrench-sam3-5hz/server/model-b2c58e642ec44edaaa9f46bb3b6c8fc5.mcap`               | 157 | 已清理 | 记录夹爪接触摇臂且尚未释放的异常。保留力觉和动作回读；原始接触画面已清理。                                                          | [RPent 计划 L53](../../../RPent/wiki/plan/ur-light-switch-agent.md#L53) · [保留证据](../../../RPent/outputs/ur_light_switch/2026-12-02/codex-terra-low-wrench-sam3-5hz/readback.json)                       |
| `ur_light_switch/2026-11-30/rnea-low-none-5hz/model-65477ea630764e41bf14022dfbb789f0.mcap`                                    |  79 | 已清理 | RNEA None 档也使用 DeepSeek。保留独立采样和终态验证。                                                                               | [None 档回读](../../../RPent/outputs/ur_light_switch/2026-11-30/rnea-low-none-5hz/none-mcap-verification.json)                                                                                              |

## 按子目录用途整理

已核对 36 个一级目录。按用途确定保留和清理单位，跨目录引用按原用途保留。已删除 48 个清理后遗留的空运行、服务和缓存目录。Gemini 336 的三个 CAD 解包文件逐字节与原 ZIP 一致，已删除解包目录，释放 21,543,895 字节，保留校验过的 ZIP 和复算说明。

| 用途                     | 一级目录                                                                                                                                                                                                                                                                              | 处理建议                                                                                                                                       |
| ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| 开灯实验与数据集         | `ur_light_switch/`、`turn_light_switch/`、`turn-light-switch/`、`ur10e_x_motion/`                                                                                                                                                                                                     | 按运行保留成功、正式录制及可复现输入。其余按实验用途整理。三个开灯目录分别包含视觉 Agent、录制及轨迹批次、早期场景与人工检查，合并前核对引用。 |
| 录制接口与控制器验收     | `recording-architecture/`、`ur_closed_loop_step/`、`ur_workcell_binding/`、`ur-light-switch-smoke/`                                                                                                                                                                                   | 归档验收摘要及复现所需输入。步进和初始化绑定是不同改动，各自的 before/after 机器人消息一致不代表两组可互换。                                   |
| 资产导入及来源           | `asset-source-audit/`、`gemini305-import/`、`gemini336-import/`、`ur3e-import/`、`gemini336-physical-properties/`、`gemini336-wrist-fixture/`                                                                                                                                         | 保留导入记录、哈希清单、历史模型和上游 CAD 包。可清理已验证的资产副本，整组移除前处理历史模型的相对资源路径。                                  |
| 正式场景、相机与实机对照 | `ur-workcell-scene/`、`ur10e-gemini336-camera/`、`ur3e-gemini336-camera/`、`ur3e-gemini336-camera-aimed-at-table/`、`ur10e-gemini336-extrinsic-calibration/`、`ur3e-gemini336-extrinsic-calibration/`、`ur10e-fk-reproduction/`、`ur3e-fk-reproduction/`、`ur-fk-pose-visualization/` | 场景内参仍有正式配置引用，应先迁入场景标定资产。保留真机 FK 比对结果、关节快照和标定证据；查看器启动日志可按组精简。                           |
| 轨迹、动力学与力觉       | `cartesian-trajectory/`、`ur-torque-control/`、`ur-position-control/`、`ur-model-audit/`、`ur3e-computed-torque/`、`rnea-evaluation/`、`robotiq-position-dynamics/`、`ur-contact-wrench/`、`ur_contact_wrench/`                                                                       | 保留实验结论、输入、机器可读指标及代表性轨迹。两组力觉分别是接触载荷验证和实现迁移逐步对照。批量 CSV 与过程日志按报告和脚本依赖清理。          |
| 坐标变换与回归           | `ik-frame-audit/`、`ik-formal-base/`、`quaternion-conversion/`                                                                                                                                                                                                                        | 保留迁移前后可比较结果、历史重放脚本和输入；普通测试输出可在文档收敛后简化。                                                                   |
| 清理与工具迁移记录       | `results-organization/`                                                                                                                                                                                                                                                               | 保留任务和清理验证记录。三类可重建示例产物为派生 URDF、绘图 PNG、惯量复算文本。                                                                |

### 开灯运行子目录

| 子目录组                                                                                                                             | 内容和处理建议                                                                                                                                                  |
| ------------------------------------------------------------------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur_light_switch/2026-11-27/ursim-model-mcap/`、`2026-11-28/model-mcap-integration/`、`2026-11-27/recording-api-verification/`       | MCAP API、事件白名单、采样频率和正式／诊断模式的验收。先保留各约定的代表样本和结果摘要，再考虑去掉重叠用例。 [URSim 验收](../plan/light-switch-vision-agent.md) |
| `ur_light_switch/2026-12-03/sol-medium-*`、`2026-12-02/codex-terra-medium-replan-prompt-sam3-5hz/`                                   | 成功闭环、跨场景记忆及历史基准。保留有效复放输入、关键原录制和 LeRobot 来源。 [RPent 验收](../../../RPent/wiki/plan/ur-light-switch-agent.md)                   |
| `ur_light_switch/2026-12-02/contact-pose-acceptance/`、`2026-12-01/tcp-sam3-improvements/`、`2026-11-27/flange-press-endpoint-20hz/` | 接触点、超差回撤及 20 Hz 人工基线。保留验收组和前后对照，后续将可长期引用的结论纳入结果索引。 [结果索引](../../results/README.md)                               |

### 资产导入、标定与 FK 清理

- 删除 13 份与正式资产一致的 Gemini 导入副本，以及 16 份 UR3e 暂存 Xacro 和 1 份与正式模型相同的展开 URDF。保留三组导入说明、验证日志和校验清单。Gemini 336 清单的历史 URDF 条目指向保留的历史文件，正式 URDF 目前已有后续修改。
- 保留两台相机的历史手眼结果和正式场景仍引用的两份内参。清理已无用途的 `.gitkeep`。场景清单受 RPent 配置哈希锁定，本轮维持原路径和数值。
- 两组真机 FK 对照和一组关节姿态预览迁入 [结果索引](../../results/README.md)，保留七份报告及结构化数据，删除四份加载或查看器日志。

### Sol low 测试完整归档

三组 Sol low 测试的录制、回读、场景配置、运行记录、轨迹和 LeRobot 派生数据统一归档至 URSim 的 [结果目录](../../results/ur_light_switch/2026-12-03/README.md)。原 RPent 运行路径记录在结果页，RPent Wiki 的回读、运行命令和录制入口均指向归档位置。

## 资产与正逆运动学的后续清理清单

以下均为待处置项。正式场景和资产位于 `assets/`，FK 真机对照已经归档到 `results/`。本轮检查通过 IK 边界和相机外参检查、12 项 IK／四元数回归测试，以及三份导入校验清单。

| 目录（相对于 `outputs/`）                                                                    | 可清理内容                                                                                                                  | 引用及保留依据                                                                                                                                                                                                                                                         |
| -------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `asset-source-audit/2026-11-18/`                                                             | `menagerie-asset-compare.log`，报告已记录两组文件数量和逐文件比较结论。                                                     | 移除 审计说明 中的日志链接。保留说明作为资产核对记录。                                                                                                                                                                                                                 |
| `gemini305-import/2026-11-16/`、`ur3e-import/2026-11-16/`                                    | 两份 `motrixsim-load.log`。导入说明已记录加载结果与限制，UR3e 转换入口位于代码区。                                          | 更新各目录 README。保留正在被 [项目命令](../design/project-command.md) 和 [资产检查命令](../../scripts/visualize-assets.md) 使用的 `SHA256SUMS`。                                                                                                                      |
| `gemini336-import/2026-11-16/`                                                               | `motrixsim-load.log`。历史 `gemini336.urdf` 可与导入说明及 SHA 清单一起归档。                                               | [Gemini 336 资产说明](../../assets/sensors/orbbec/gemini336/README.md) 引用导入目录；校验清单中的历史 URDF 哈希与当前正式 URDF 不同。若决定丢弃历史版本，先处理校验条目及说明。                                                                                        |
| `gemini336-wrist-fixture/2026-11-18/`                                                        | 三份预览日志、夹具试装日志和 `fixture-coordinate-preview.xml`。                                                             | 保留几何与安装说明。网格检查图有 [根索引](../../INDEX.md) 引用，可在确认不需要人工检查证据后清理。正式 fixture 位于 `assets/objects/fixtures/`。                                                                                                                       |
| `ur-workcell-scene/`                                                                         | 早期 `*-preview.log`、`formal-scene-viewer.log` 与可重新渲染的 `motrix-preview.png`。审计启动日志也可在引用改到报告后清理。 | [根索引](../../INDEX.md)、[场景说明](../../assets/scenes/ur_workcell/README.md) 和 [预览命令](../../scripts/visualize-assets.md) 引用该目录。保留 `scene-configuration-audit.json` 和两份审计说明，或将其迁入 `results/`。                                             |
| `ur3e-gemini336-camera/`、`ur3e-gemini336-camera-aimed-at-table/`、`ur10e-gemini336-camera/` | 三组各两张的旧 overscan／畸变预览图，合计约 2 MiB。前两组只有图像，可成组清理；UR10e 保留 README。                          | 保留 [预览命令](../../scripts/README.md) 和 UR10e 帧差说明。当前场景可重拍，同一历史视角或像素内容仍以原图为准。                                                                                                                                                       |
| `gemini336-physical-properties/2026-11-18/`                                                  | 约 5.60 MiB 的官方 CAD ZIP 可单独处置。惯量复算输入使用正式 STL。                                                           | ZIP 是历史几何核查的原件，质量属性说明 记录其内容和哈希。若只保留惯量结果，可清理 ZIP 并标注原包已移除；两份计算说明保留。                                                                                                                                             |
| 两个 `*-gemini336-extrinsic-calibration/2026-11-20/`                                         | 历史 `results/handeye_result.yaml` 可归档，暂不整组清理。                                                                   | 历史外参与当前 [标定资产](../../assets/scenes/ur_workcell/calibration/) 字节不同。两份 `camera_intrinsics.yaml` 仍由锁定的 [场景清单](../../assets/scenes/ur_workcell/scene.yaml) 引用，需先迁移并更新场景锁。                                                         |
| `ik-frame-audit/2026-12-01/`                                                                 | 可整体移出 `outputs/`。普通执行记录可精简，历史证据归档。                                                                   | 保留迁移前的 `workcell-probe.yaml` 和三项旧偏差的严格检查记录。更新 [IK 审计博客](../blog/ur10e-ik-frame-audit.md) 的两个证据链接。当前检查无法复算旧实现的输出。                                                                                                      |
| `ik-formal-base/2026-12-01/`                                                                 | 普通加载与运行日志、质量门禁与 pytest 日志，以及可按复现命令重建的 `planner-after.json`。                                   | 保留迁移前后 smoke 原始对照、`independent-verification.json`、`switch-plan.json` 和 `contact-wrench.yaml`。更新 [迁移博客](../blog/ur10e-ik-formal-base.md) 及结果 YAML 的日志链接。                                                                                   |
| `quaternion-conversion/2026-12-03/`                                                          | `historical-optical-rotation.json` 可直接清理，由本目录 Shell 脚本重新生成。                                                | 保留历史重放脚本和 [视觉 Agent 计划](../plan/light-switch-vision-agent.md) 引用的两份验收摘要，或先将验收数值纳入结果再清理原日志。                                                                                                                                    |
| `ur-light-switch-smoke/2026-12-01/`                                                          | `geometric-depth.log` 和 `probe.log` 可精简。                                                                               | [迁移博客](../blog/ur10e-ik-formal-base.md) 引用两个 JSON，记录固定外壳接触与按压中断对照，保留这两份数据。                                                                                                                                                            |
| `ur-model-audit/`、`cartesian-trajectory/`                                                   | 现行模型可重新导出的表和可由仍存 MCAP 重绘的图优先精简。                                                                    | [根索引](../../INDEX.md)、[轨迹计划](../plan/cartesian-trajectory.md) 和 [轨迹录制说明](../../outputs/turn_light_switch/2026-11-24/README.md) 引用若干报告、图像和历史关节关键帧。保留迁移前动态响应、逐步跟踪对照及两份历史复现脚本；整组清理前核对其输入录制和配置。 |

`outputs/` 已无独立 FK 对照目录。[真机 FK 结果索引](../../results/README.md) 保留两组对照及姿态快照。

### 相机内参归档和预览清理

- 两份原始多 profile 内参已迁入 [结果索引](../../results/README.md)。正式配置放在场景的 `calibration/`，场景内参 SHA-256 和 RPent 设备配置锁同步更新。
- 已删除 UR3e 相机、UR3e 朝向桌面和 UR10e 相机三个历史预览目录，六张图合计 2,183,307 字节。UR10e 帧差对照与重拍命令已迁入 results。
- 三份资产导入 `SHA256SUMS` 供人工运行 `sha256sum -c`，命令见 [项目命令](../design/project-command.md) 和 [资产检查](../../scripts/visualize-assets.md)。场景加载、运行时和统一质量检查均无调用。它们与 RPent 配置锁独立。

## 可按整目录清理的下一批候选

以下为核对后的目录级候选，本轮未删除文件。体积为文件大小之和。

| 相对于 `outputs/` 的目录                                              |    大小 | 删除前保留的证据与引用                                                                                                                                   |
| --------------------------------------------------------------------- | ------: | -------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `asset-source-audit/`                                                 |   783 B | 仅有审计说明和比较日志。保留两组资产逐文件一致的结论到长期文档后，可整目录删，并更新 [项目 README](../../README.md) 和 [根索引](../../INDEX.md) 的入口。 |
| `ur_light_switch/2026-12-03/terra-medium-rotated-view-sam3-5hz/`      | 8.2 KiB | 只剩 Env 日志。RPent 已保留回读和恢复报告。确认不再需要原始服务日志即可整组删除。 [RPent 记录](../../../RPent/wiki/plan/ur-light-switch-agent.md#L177)   |
| `ur_light_switch/2026-12-03/terra-medium-top-side-sam3-5hz/`          | 7.0 KiB | 只剩 Env 日志，原始录制已清理。保留 RPent 回读即可。 [RPent 记录](../../../RPent/wiki/plan/ur-light-switch-agent.md#L175)                                |
| `ur_light_switch/2026-12-03/sol-medium-rotated-view-sam3-5hz-011313/` |  空目录 | 原录制已清理，Wiki 仍可查 RPent 的超时回读，空目录可直接移除。 [RPent 记录](../../../RPent/wiki/plan/ur-light-switch-agent.md#L178)                      |

三组 `*-import/` 可以在导入说明、校验清单及 Gemini 336 历史 URDF 移入 `results/` 后从 outputs 整组移除。现有手工校验命令、资产 README 和项目索引需同步改链。保留 `sol-medium-random-explore-sam3-5hz-124327/` 等仍含随机化配置和预检的目录，直到明确是否需要同配置回放；保留 LeRobot 结果内部的空图像目录结构。

### Prompt 对照与录制兼容性清理

经确认删除 `ur_light_switch/2026-11-30/feedback-exploration/` 和 `ur_light_switch/2026-11-30/codex-capture-compat/` 两个 URSim 目录中的六份原始录制，文件大小合计 439,568,120 字节。RPent 的对应回读也清理，Wiki 保留实验结论。Schema 3 回放结果及复现脚本仍保留在 RPent。

## 按 RPent 精简后的引用重新清点（2026-12-06）

新 [RPent 设计](../../../RPent/wiki/design/ur-light-switch-agent.md) 的 37 个 outputs/results 链接均可解析。新 [RPent 计划](../../../RPent/wiki/plan/ur-light-switch-agent.md) 将逐项归档列为剩余工作，并引用本盘点。两份新文档唯一直接链接到 URSim outputs 的文件是 seed 31 随机场景清单。其他原始录制多经 RPent 回读、结果报告或 URSim results 间接关联。上文指向精简前 RPent 计划的行号属于历史清理记录。本轮未移动或删除文件。

### 先归档的代表性证据

| URSim 运行组（开灯产物）                                                 | 新设计中的用途与保留方式                                                                                                                                  |
| ------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 固定成功 `095145`、随机探索 `124510`                                     | 分别是设计中的固定场景和 seed 31 探索成功样本。固定样本的 LeRobot 清单指向原 MCAP，随机样本的场景 YAML 被直接引用。录制、场景、回读与派生数据按批次归档。 |
| seed 66 只读评测 `131741`、单路取图 `181610`                             | 分别验证只读记忆用于取证，以及单路取图优化。两组回读均有现行设计引用，保留各自成功录制。                                                                  |
| `contact-pose-acceptance/`、`codex-terra-medium-replan-prompt-sam3-5hz/` | 分别支撑接触位姿验收和 Terra Low／Medium 部分翻转对照。保存正式验收及 Medium 成功证据；Low 原录制已清理，保留失败回读。                                   |
| `flange-press-endpoint-20hz/`                                            | 人工基线报告已在 results，仍引用原 MCAP、同步校验和复现脚本。归档剩余证据前核对这些链接。                                                                 |
| `model-mcap-integration/`、`tcp-sam3-improvements/`、两份 `sigterm-*`    | 现行设计仍引用采样联调、局部分割和中断收尾。按录制 ID 对齐回读，保留每项验收的代表样本。                                                                  |

### 三组历史录制整目录清理

- `ur_light_switch/2026-11-28/model-mcap-integration/`：移除 6 份 MCAP。到位、预检拒绝、超时和实测频率结论保留在 [RPent 设计](../../../RPent/wiki/design/ur-light-switch-agent.md#模型运行-mcap-录制)。
- `ur_light_switch/2026-11-30/terra-medium-sam3-5hz-retest/`：移除 1 份复测 MCAP。零移动、不确定收尾结论保留在 [视觉 Agent 计划](../plan/light-switch-vision-agent.md)；保留首次运行的代表结果。
- `turn_light_switch/2026-11-21/`：移除 20 个文件，包括 3 份 MCAP、截图和采集日志。10 秒采集和 RosView 验收结论保留在 [URSim 设计](../design/ur-simulation.md#完成标准)。

共清理 27 个文件，文件大小合计 418,194,400 字节。

## 历史录制清理记录

### 用户确认后完成的整目录清理（2026-12-06）

- 删除 `tcp-sam3-improvements/recorded-replay/model-d9f6c5fda1de4b1180f6f2f8504ff898.mcap`（92,401,593 字节）。保留另一份 324 组重放、超差后回撤摘要。
- 删除 `ursim-model-mcap/model-25dbf3f051fe401596e0ef23dae00a42.mcap`（90,205,693 字节）。保留统一 monotonic 调度的 5 Hz 和 20 Hz 代表样本与验收摘要；根索引中的旧直接链接已移除。
- 删除 `2026-11-30/terra-medium-sam3-5hz/`（77,720,132 字节）。RPent 首次「证据不足」结果仍可访问，`coordinator-mcap.json` 保留统计并标记 `mcap_retained: false`。
- 删除 `sol-medium-rotated-view-sam3-5hz-011313/` 空目录、`terra-medium-top-side-sam3-5hz/` 日志（7,193 字节）与 `terra-medium-rotated-view-sam3-5hz/` 日志（8,354 字节）。历史回读仍位于 RPent。

本批共删除 5 个文件，合计 260,342,965 字节（248.28 MiB），并移除 4 个目录。

## 导入归档完成后的清理顺序

三组导入记录及资产来源审计已完整迁入 [结果索引](../../results/README.md)。保留说明、历史 Gemini 336 URDF、比对日志和哈希清单，项目命令与资产说明已指向 results。正式 UR3e 文件里的旧 staging 路径是生成注释。

下一批可优先审阅 `outputs/ik-frame-audit/` 和 `outputs/ik-formal-base/`：把迁移前探针、严格检查结果及前后验证摘要迁入 results，保存能够核对旧实现的记录，再清理可重建的过程日志。之后可审阅 `gemini336-physical-properties/` 的 CAD ZIP（约 5.60 MiB）。该 ZIP 是历史几何核查来源，惯量复算使用正式 STL。若删除原包，保留其哈希、来源和惯量说明。成功录制和正式验收组仍按上文的 episode 对齐方案处理。

### Gemini 336 与 IK 归档结果

- 删除 Gemini 336 原始 CAD ZIP（5,873,395 字节）。保留来源、哈希、外壳与夹具惯量计算说明于 [结果索引](../../results/README.md)，正式 STL 和 URDF 留在资产目录。
- 两组 IK 审计和正式 base 迁移证据整体移入 results，保留迁移前探针、旧严格检查、前后对照和日志。博客的现存证据链接指向归档，复跑命令的写入路径仍使用 outputs。

## IK 与资产归档后的整目录筛查

经用户确认，表中九个目录已清理，`ur10e_x_motion/` 仍保留。优先处理已有可独立查阅结论、没有正式运行输入的目录。

| 相对于 outputs 的目录                                                   |      文件大小 | 可以整组删除的条件                                                                                                                                                                                                                                                                                      |
| ----------------------------------------------------------------------- | ------------: | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur-position-control/`                                                  |       1,161 B | README 的结论为 3 项检查通过，另有两份 pytest 日志。将结论写入控制说明，去掉 [根索引](../../INDEX.md) 的旧结果链接后可整组清理。项目命令中的同名路径是未来运行写入目标。                                                                                                                                |
| `ur_light_switch/2026-12-02/explore-memory-smoke/`、`eval-memory-read/` | 合计 24,685 B | 各只剩一份 Env 日志。现行 RPent 设计已有记忆读写和只读评测的代表结果，未找到这两份日志的现行文档引用，可整组清理。 [RPent 记忆设计](../../../RPent/wiki/design/ur-light-switch-agent.md#ursim-单次探索记忆)                                                                                             |
| `ur_light_switch/2026-11-27/ursim-tool-feedback/`                       |       1,877 B | outputs 只剩任务交接 Markdown。最终结果已经在 [results](../../results/ur_light_switch/2026-11-27/ursim-tool-feedback/result.yaml)，现行文档引用结果。可删除旧任务目录。                                                                                                                                 |
| `ur_light_switch/2026-12-01/final-rocker-angle/`                        |      1.04 MiB | 短录制和 JSON 记录 reset 前角度为空，reset 后为 0.066323 rad、阶段为 approach。终态字段契约已在设计中；将本次实测值写入摘要后即可整组清理。 [RPent 录制设计](../../../RPent/wiki/design/ur-light-switch-agent.md#模型运行-mcap-录制)                                                                    |
| `recording-architecture/`                                               |       4,429 B | 仅有正式/诊断录制摘要、channel 校验 JSON 和执行日志。可把 8／13／12 个 channel 的验证结论及各源录制用途写入设计，更新根索引后整组清理。其链接的正式、诊断原始录制位于其他目录，需另行决定。                                                                                                             |
| `turn-light-switch/`（连字符）                                          |      1.98 MiB | 是资产旧快照和早期人工预览。旧 socket 哈希清单的 XML 项与当前正式文件不符，其余 9 项相符；当前正式冻结资产检查 11 项通过。整组清理前将手工校验命令改用正式清单，保留用户确认的摇臂闭合角及场景组合结论。 [任务命令](../../tasks/turn_light_switch/commands.md) · [场景设计](../design/ur-simulation.md) |
| `ur10e_x_motion/`                                                       |     395.6 KiB | 轨迹 JSON 与 `turn_light_switch/2026-11-25/trajectory_x_015.json` 相同。该目录的 MCAP 和录制配置来自独立运行；接受丢失这份重放后可整组清理。                                                                                                                                                            |
| `ur_light_switch/2026-11-27/ursim-model-mcap/`                          |      73.8 MiB | 如只需白名单、反馈隔离和采样结论，可把 `result.yaml` 的指标写入 Wiki 或归档，再移除目录和根索引中的原件链接。5／20 Hz 样本测试的是不同情况，整体删除会失去该验收的原始回放。 [视觉 Agent 计划](../plan/light-switch-vision-agent.md)                                                                    |
| `ur_light_switch/2026-12-01/tcp-sam3-improvements/`                     |     104.9 MiB | 已删除早期重复试跑。剩余 MCAP 对应当前设计的局部分割与超差后回撤联调。若只查结论，可先核对 RPent 的 `coordinator-replay.json` 及工具摘要，再删除整组并标记原件状态。 [RPent 局部分割联调](../../../RPent/wiki/design/ur-light-switch-agent.md#sam3-分割服务)                                            |

其余一级目录按以下方式处置：

- `turn_light_switch/`、`cartesian-trajectory/`、`ur3e-computed-torque/`、`rnea-evaluation/`、`ur-torque-control/`、`ur-model-audit/`：有历史关键帧、逐步动力学数据及绘图或复现依赖，应先核对可重建输入并归档代表对照。现代代码通过测试只能证明当前行为。
- `gemini336-wrist-fixture/`、`ur-workcell-scene/`、两组 `*-gemini336-extrinsic-calibration/`：可精简截图和日志，保留几何装配、场景审计和历史手眼结果；正式内参已迁离 outputs。
- `quaternion-conversion/`、`ur-light-switch-smoke/`：先保存历史重放脚本与原输入、两种按压条件对照的 JSON，再精简日志。
- `ur_closed_loop_step/`、`ur_workcell_binding/`、`ur_contact_wrench/`、`ur-contact-wrench/`、`robotiq-position-dynamics/`：分别含前后对照、控制器验证或未完成的整机验证计划，保留关键结果。
- `results-organization/`：保留删除与跨仓库迁移证据，三类独立工具验收中间件（绘图、惯量文本、派生 URDF）可按记录重建。
- `ur_light_switch/` 的其余目录：成功录制、正式接触点验收、人工基线、SIGTERM 及视频派生来源继续保留或按 episode 归档。

### 九个已有结论的目录清理

已删除用户确认的九个目录，59 个文件共 190,587,732 字节。录制验收、早期 socket 场景语义与位置控制结论已分别纳入 [视觉录制验收](../design/light-switch-vision-agent.md#录制与终态验收摘要)、[公共录制接口验收](../design/ur-simulation.md#公共录制接口的阶段验收) 和 [位置命令验收](../design/ur-control.md#位置命令早期验收)。RPent 的局部分割联调回读保留，标记原录制已清理。socket 哈希清单仅更新 README 文档摘要，原模型、网格和其校验值不变。

## 剩余一级目录复核

本表仅列 `outputs/` 的 20 个一级目录。大小按文件内容计算。当前没有空的一级目录，本轮未删除文件。

| 一级目录                                 |      大小 | 整目录处置与引用                                                                                                                                                                                                                                          |
| ---------------------------------------- | --------: | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur_light_switch/`                       |  3.01 GiB | 保留或归档。包含现行视觉成功基线、正式接触验收、录制导出源和已归档报告的原始证据。引用来自 [URSim 计划](../plan/light-switch-vision-agent.md)、[结果索引](../../results/README.md) 和 [RPent 设计](../../../RPent/wiki/design/ur-light-switch-agent.md)。 |
| `turn_light_switch/`                     | 79.23 MiB | 保留或归档。原始轨迹录制和统一 API 样本仍被 [索引](../../INDEX.md)、[绘图命令](../design/project-command.md) 及轨迹计划使用。                                                                                                                             |
| `cartesian-trajectory/`                  | 18.78 MiB | 保留或归档。含历史关键帧、逐步诊断和复现脚本，现有计划仍引用。 [轨迹计划](../plan/cartesian-trajectory.md)                                                                                                                                                |
| `ur-torque-control/`                     |  3.16 MiB | 保留或归档。含历史负载、增益及长程对照，部分路径也用于脚本输出。 [控制设计](../design/ur-control.md)                                                                                                                                                      |
| `ur_closed_loop_step/`                   |  2.36 MiB | 可整删，若仅保留结论。计划已记录前后动作、状态、力矩逐条一致，CLI 20 步和 seed 0 成功。删除时移除计划目录引用；将失去原始前后对照。 [统一控制器计划](../plan/unified-ur-controller.md)                                                                    |
| `ur_workcell_binding/`                   |  2.35 MiB | 可整删，若仅保留结论。计划已记录双选臂和 seed 0 通过、录制逐条一致及力觉源码哈希一致。删除时移除计划目录引用。 [统一控制器计划](../plan/unified-ur-controller.md)                                                                                         |
| `robotiq-position-dynamics/`             |  1.09 MiB | 保留。整机阶跃仍在计划待办，空载阶跃是现有基线。 [夹爪计划](../plan/robotiq-position-dynamics.md)                                                                                                                                                         |
| `results-organization/`                  |  0.87 MiB | 先将已完成迁移与清理证明归档，再决定整目录移除。结果计划引用此目录。 [归档计划](../plan/results-organization.md)                                                                                                                                          |
| `rnea-evaluation/`                       |  0.75 MiB | 保留或先归档。双 RNEA 已上线，但这里记录切换前后数值和模型约定，当前代码不能重现旧版本评估。 [轨迹计划](../plan/cartesian-trajectory.md)                                                                                                                  |
| `ur-workcell-scene/`                     |   486 KiB | 先归档场景语义、资产和真机 FK 审计。索引、场景说明和可视化命令有引用。 [UR 仿真设计](../design/ur-simulation.md)                                                                                                                                          |
| `ur10e_x_motion/`                        |   396 KiB | 可整删，若无需该次独立回放。轨迹在另一处有相同副本，目录内另有录制、配置，未发现现行文档或代码外部引用。                                                                                                                                                  |
| `ur3e-computed-torque/`                  |   338 KiB | 先归档验证结论和参考指标。整组含阶跃、静止保持、混合录制及历史回放的证据。 [控制设计](../design/ur-control.md)                                                                                                                                            |
| `ur-contact-wrench/`                     |   215 KiB | 先归档。接触载荷验证及碰撞图支撑独立博客，比普通测试日志有更多上下文。 [接触验证](../blog/ur10e-contact-wrench-validation.md)                                                                                                                             |
| `gemini336-wrist-fixture/`               |    57 KiB | 先归档几何分析、安装记录和检查图，再清理；资产说明仍引用这些记录。 [夹具资产](../../assets/objects/fixtures/gemini336_wrist_fixture/README.md)                                                                                                            |
| `ur10e-gemini336-extrinsic-calibration/` |    39 KiB | 先归档历史手眼 YAML 并登记旧 calibration ID 与新位置。归档的 IK 和 Sol 数据仍带旧路径，正式场景已使用 assets。                                                                                                                                            |
| `ur3e-gemini336-extrinsic-calibration/`  |    33 KiB | 同上。历史外参和正式版本不同，避免把历史路径改成当前外参版本。                                                                                                                                                                                            |
| `ur-model-audit/`                        |    30 KiB | 先归档旧资产响应或确认无需该对照。现行模型的编译表可重新导出。 [根索引](../../INDEX.md)                                                                                                                                                                   |
| `ur_contact_wrench/`                     |    26 KiB | 可整删，在将前后对照结论和 4 ms 样本／6 ms 物理步数值写入 Wiki 并去掉计划 JSON 链接后。 [统一控制器计划](../plan/unified-ur-controller.md)                                                                                                                |
| `ur-light-switch-smoke/`                 |    19 KiB | 可整删，若仅保留结论。现有博客已写明 20 mm 和 2.62 mm 按压中断、接触与误差对照，删时去掉两个原数据链接。 [正式 base 博客](../blog/ur10e-ik-formal-base.md)                                                                                                |
| `quaternion-conversion/`                 |    15 KiB | 先归档历史重放和验收摘要。现行回归已覆盖四元数转换，但计划仍引用跨项目重放结果。 [视觉 Agent 计划](../plan/light-switch-vision-agent.md)                                                                                                                  |

### 用户确认后完成的一级目录清理（2026-12-06）

已删除 `ur_closed_loop_step/`、`ur_workcell_binding/`、`ur10e_x_motion/`、`ur_contact_wrench/` 和 `ur-light-switch-smoke/`，共 59 个文件，5,390,627 字节。控制器前后对照、20/29 项测试结论、4 ms/6 ms 力觉时序及 IK 按压比较结论保留在 Wiki。

## 非开灯一级目录的归档决定

范围为当前 `outputs/` 的 13 个一级目录，排除 `ur_light_switch/` 与 `turn_light_switch/`。下表记录清理前的核对；最终处置见下节。

| 一级目录                                 | 处置                  | 保留内容、引用和迁移约束                                                                                                                                                                                                            |
| ---------------------------------------- | --------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ur-model-audit/`                        | 摘录结论后可整删      | 约 30 KiB。把审计报告中的编译模型边界、无重复执行器和旧 PD 阶跃结果写入 [控制设计](../design/ur-control.md)，去掉根索引旧表格与日志链接。当前编译表可重新生成，旧执行器响应不能按新模型复算。审计脚本的默认写入路径仍使用 outputs。 |
| `cartesian-trajectory/`                  | 迁入 results          | 约 18.78 MiB。保留历史关节关键帧、逐步跟踪、动力学对照、两份复现实验脚本。迁移时更新 [轨迹计划](../plan/cartesian-trajectory.md)、索引、开灯录制 README 的输入引用及复现脚本的输出目录。                                            |
| `ur-torque-control/`                     | 迁入 results          | 约 3.16 MiB。保留历史负载、增益、长程误差与工作单元验收。更新 [控制设计](../design/ur-control.md) 的证据引用，脚本生成新验证记录继续写 outputs。                                                                                    |
| `rnea-evaluation/`                       | 迁入 results          | 约 0.75 MiB。保留双 RNEA 正式切换和此前同模型/异模型的数值对照，更新 [轨迹计划](../plan/cartesian-trajectory.md) 与索引。                                                                                                           |
| `ur3e-computed-torque/`                  | 迁入 results          | 约 338 KiB。保留 3 Hz 阶跃、静止保持、惯量及混合录制对照，更新 [控制设计](../design/ur-control.md) 和索引。                                                                                                                         |
| `ur-workcell-scene/`                     | 迁入 results          | 约 486 KiB。保留资产位置审计、工作单元 FK 和场景配置对照，更新 [场景说明](../../assets/scenes/ur_workcell/README.md)、索引和可视化命令的历史证据链接。                                                                              |
| `ur-contact-wrench/`                     | 迁入 results          | 约 215 KiB。保留接触载荷验证输入、实测样本和几何解释图，更新 [接触验证博客](../blog/ur10e-contact-wrench-validation.md)。                                                                                                           |
| `gemini336-wrist-fixture/`               | 迁入 results          | 约 57 KiB。保留安装推导、几何分析和人工检查图；更新 [夹具资产说明](../../assets/objects/fixtures/gemini336_wrist_fixture/README.md)、相机及夹爪说明和索引。                                                                         |
| `ur10e-gemini336-extrinsic-calibration/` | 并入已有 results 目录 | 约 39 KiB。历史手眼文件与已归档的内参在同一结果日期下归并。保留历史 calibration ID 与新路径的对应说明；正式场景源留在 assets。                                                                                                      |
| `ur3e-gemini336-extrinsic-calibration/`  | 并入已有 results 目录 | 约 33 KiB。与 UR10e 同样处理。历史手眼数据对应既有 Sol 与 IK 回读；保留这些记录的原 ID，避免误指当前外参。                                                                                                                          |
| `quaternion-conversion/`                 | 迁入 results          | 约 15 KiB。保留跨仓库历史重放脚本、验收数值及对应输入，更新 [视觉 Agent 计划](../plan/light-switch-vision-agent.md) 的两个回读链接。                                                                                                |
| `results-organization/`                  | 迁入 results          | 约 897 KiB。保留已完成的迁移和删除证明，归档计划及历史结果索引改链；后续验证仍写 outputs。                                                                                                                                          |
| `robotiq-position-dynamics/`             | 暂留                  | 约 1.09 MiB。整机阶跃尚未执行，空载 CSV 和报告仍是后续对照输入。完成该计划后统一归档。 [夹爪计划](../plan/robotiq-position-dynamics.md)                                                                                             |

### 最终处置（2026-12-06）

- 已清理四元数转换及 UR10e、UR3e 两组旧外参目录。四元数验收结论见 [视觉 Agent 计划](../plan/light-switch-vision-agent.md)。归档结果中的旧 calibration_id 保留当时使用的版本标识；现行外参入口见 [场景设计](../design/ur-simulation.md#工作单元场景验收)。
- 已清理工作单元、接触力觉、腕部夹具、早期力矩控制和 UR3e 计算力矩五个目录。保留 [场景验收和安装说明](../design/ur-simulation.md#工作单元场景验收)、[接触力觉结论](../blog/ur10e-contact-wrench-validation.md)及 [力矩控制过程和结论](dynamic-torque-controller.md#历史力矩控制试验)。
- 原 outputs 下的 RNEA 与笛卡尔轨迹两组目录已完整迁到 [RNEA 评估](../../results/rnea-evaluation/)与 [笛卡尔轨迹](../../results/cartesian-trajectory/)。两组均保留原日期分层，绘图和评估新产物继续写入 outputs。
