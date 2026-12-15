# Robotiq 2F-85

本目录包含 MuJoCo Menagerie 中 Robotiq 2F-85 的原始 MJCF 资产副本，文件保持原样，并保留上游 `LICENSE`、`CHANGELOG.md`、模型说明、图片和 STL 网格。

`2f85.xml` 为夹爪模型入口；`scene.xml` 为 Menagerie 随附场景。上游说明要求 MuJoCo 2.2.2 或更高版本。夹爪通过原始 `base_mount` 安装接口连接到 UR10e Gemini 336 wrist fixture 外表面；场景清单记录已确认的四孔对齐与相对位姿。单体加载和组合安装已在 MotrixSim 中检查，见 [UR10e 末端安装说明](../../../../wiki/design/ur-simulation.md#gemini-336-腕部安装)。 许可为 BSD-2-Clause，详见本目录 `LICENSE`。

MJCF 中 driver joint damping `0.1`、spring-link damping `0.00125` 与 stiffness `0.05`，以及指垫碰撞摩擦系数 `0.6/0.7`，均为上游仿真模型参数；未找到 Robotiq 给出的通用真机关节阻尼/摩擦标定值。Robotiq 手册的摩擦系数示例依赖指定指尖和工件（例如 NBR overmolded fingertip 抓取带润滑油钢件的静摩擦系数示例为 `0.3`），不能泛化为本项目接触参数。现有接触动力学暂不扩展。
