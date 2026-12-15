# UR10e 法兰虚拟接触力验证

摘要：在 MotrixSim 0.10.0 中验证法兰安装面上的工具侧接触载荷和 UR10e 导纳接口。设计见 [UR 控制设计](../design/ur-control.md#工具侧虚拟接触力传感器)。

## 复现

```bash
uv run --no-sync python -m scripts.validate_ur_contact_wrench --output outputs/ur-contact-wrench/2026-12-01/validation.yaml
uv run --no-sync python -m pytest -q tests/test_contact_wrench.py tests/test_ur_controller.py tests/test_controller_architecture.py tests/test_ursim_model_recording.py
check/check_quality.sh
```

## 结果

- 完整工作单元识别了腕部夹具下游的 25 个 link 和 16 个碰撞 geom。空载六维读数为零。受控球体与夹爪之间报告 4 个 geom 对，读取到世界 −X 方向的力分量，导纳修正也沿测得的受力方向。样本在对应物理步完成后读取，并用于下一次控制请求。
- 用 1 kg 偏心载荷实测到约 9.81 N 的支持力和 −1.962 N·m 的法兰 Y 轴力矩，卸载后六维归零。最小模型还验证了斜向摩擦内接触仅产生内部载荷、混合接触样本被拒绝，以及工具碰到同一机器人上游组件时诊断保留且导纳输入被拒绝。
- 用非零 TCP 平移和旋转比较实际 URSim 采样转换与 Tel-ur 的 `transform_flange_wrench_to_tcp()` 和 base 旋转路径。六维分量最大绝对差为 `1.78e-15`。完整工作单元用场景所声明的 UR base 合成笛卡尔目标，MotrixSim IK 使用变换后的 world 目标。
- 相关测试 28 项通过，统一质量检查通过。真机测量和长时接触稳定性未纳入此次验收。

## 斜向摩擦内接触的力矩残差

最小模型让两枚半径 50 mm 的碰撞球沿 X 相隔 80 mm、沿 Y 相隔 10 mm，两球均属于工具侧。首个 2 ms 步中，本地 MotrixSim 0.10.0 报告两侧的切向力幅值均为 23.29 N，报告点沿接触法线相距 19.38 mm。分别用两侧报告点和各自连杆质心计算力矩，可以重建净 link 报告。将两侧力矩统一移到法兰原点后，合力为零，世界 Z 轴力矩约为 −0.4513 N·m。该值与两报告点的间距乘以切向力幅值一致。把该工况的摩擦设为零后，残差归零。

理想接触的一对作用力共享同一物理接触点，对工具整体的外部载荷贡献为零。两个报告点分离时，切向力即使成对抵消，也会留下数值力偶。
