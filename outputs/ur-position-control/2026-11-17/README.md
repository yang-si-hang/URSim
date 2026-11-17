# UR 位置控制验证记录

此记录汇总 UR10e 关节位置和 Robotiq 2F-85 夹爪位置控制的自动检查结果。

- `pytest.log`：工作单元模型 actuator 命令映射、非法输入拒绝，以及 UR10e 腕部关节和夹爪驱动关节响应检查；3 项通过。
- `ruff format .`：完成。
- `ruff check .`：全部检查通过。
- CLI `--help`：`python -m scripts.control_ur10e --help` 正常显示。

完整命令见[项目命令与运行说明](../../../scripts/visualize-assets.md)。
