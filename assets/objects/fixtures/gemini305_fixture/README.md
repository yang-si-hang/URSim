# Gemini 305 fixture

该资产由用户提供的 `Gemini 305 fixture-v2.STL` 原样复制而来，SHA-256 为 `1dfdd0352214f07b2d79f4a872494fc3b155fa9f96f82e0363081fdcf1fc9b8`。STL 不携带单位；按 SolidWorks 常见毫米导出方式解释，包围盒尺寸为 X=60 mm、Y≈123.109 mm、Z≈31.619 mm。

`gemini305_fixture.xml` 是 MotrixSim 入口，按毫米转米缩放 0.001。兼容网格位于 `motrixsim/` 子目录；它只替换原始二进制 STL 的 80 字节 `solid` 文件头，三角形网格数据完全相同。原始 STL 保留不变。运行 `.venv/bin/python scripts/prepare_fixture_meshes.py` 可重建兼容副本。

此模型尚未加入场景装配。用户确认该夹具由其自行设计构建并用于本项目，不依赖第三方模型许可证。
