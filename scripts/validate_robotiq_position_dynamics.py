"""Measure the isolated Robotiq 2F-85 position actuator step response."""

from __future__ import annotations

import csv
import time
from pathlib import Path

import motrixsim as mx

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "assets/robots/grippers/robotiq_2f85/2f85.xml"
OUTPUT_DIR = ROOT / "outputs/robotiq-position-dynamics/2026-11-24"
TIMESTEP_S = 0.002
HOLD_S = 5.0
SETTLE_BAND_RAD = 0.016  # 2% of the 0.8 rad actuator command span.
SETTLE_DWELL_S = 0.1
ACTUATOR_NAME = "gripper_fingers_actuator"
DRIVER_JOINT_NAMES = (
    "gripper_right_driver_joint",
    "gripper_left_driver_joint",
)


def build_gripper() -> tuple[mx.SceneModel, mx.SceneData]:
    gripper = mx.msd.from_file(str(ASSET))
    world = mx.msd.World()
    world.attach(gripper, other_prefix="gripper_")
    model = world.build()
    model.options.timestep = TIMESTEP_S
    data = mx.SceneData(model)
    mx.forward_kinematic(model, data)
    return model, data


def actuator_length(model: mx.SceneModel, data: mx.SceneData) -> float:
    positions = [
        float(model.get_joint(name).get_dof_pos(data)[0]) for name in DRIVER_JOINT_NAMES
    ]
    return sum(positions) / len(positions)


def driver_speed(model: mx.SceneModel, data: mx.SceneData) -> float:
    velocities = [
        float(model.get_joint(name).get_dof_vel(data)[0]) for name in DRIVER_JOINT_NAMES
    ]
    return sum(velocities) / len(velocities)


def fingertip_origin_gap(model: mx.SceneModel, data: mx.SceneData) -> float:
    right = model.get_link("gripper_right_pad").get_position(data)
    left = model.get_link("gripper_left_pad").get_position(data)
    return abs(float(right[0] - left[0]))


def format_metric(value: float | str) -> str:
    return f"{value:.3f}" if isinstance(value, float) else value


def run() -> tuple[list[dict[str, float | int]], list[dict[str, float | int]]]:
    model, data = build_gripper()
    actuator_index = model.get_actuator_index(ACTUATOR_NAME)
    if actuator_index is None:
        raise ValueError(f"Missing actuator {ACTUATOR_NAME}")
    joints = [model.get_joint(name) for name in DRIVER_JOINT_NAMES]
    if any(joint is None for joint in joints):
        raise ValueError("Missing driver joint in compiled gripper")

    rows: list[dict[str, float | int]] = []
    summaries: list[dict[str, float | int]] = []
    current_time_s = 0.0
    previous_gap_m = fingertip_origin_gap(model, data)
    previous_command = 0
    segment_specs = ((0, "initial_open_hold"), (255, "close_step"), (0, "open_step"))
    steps_per_segment = round(HOLD_S / TIMESTEP_S)

    for command, segment_name in segment_specs:
        controls = data.actuator_ctrls.copy()
        controls[actuator_index] = float(command)
        data.actuator_ctrls = controls
        target_rad = 0.8 * command / 255.0
        segment_start = current_time_s
        initial_position_rad = actuator_length(model, data)
        segment_rows: list[dict[str, float | int]] = []

        for step in range(steps_per_segment):
            mx.step(model, data)
            current_time_s += TIMESTEP_S
            position_rad = actuator_length(model, data)
            velocity_rad_s = driver_speed(model, data)
            gap_m = fingertip_origin_gap(model, data)
            gap_speed_m_s = (gap_m - previous_gap_m) / TIMESTEP_S
            previous_gap_m = gap_m
            row: dict[str, float | int] = {
                "segment": segment_name,
                "command": command,
                "time_s": current_time_s,
                "segment_time_s": current_time_s - segment_start,
                "target_tendon_length_rad": target_rad,
                "measured_tendon_length_rad": position_rad,
                "position_error_rad": target_rad - position_rad,
                "driver_velocity_rad_s": velocity_rad_s,
                "pad_origin_gap_m": gap_m,
                "pad_origin_gap_speed_m_s": gap_speed_m_s,
            }
            rows.append(row)
            segment_rows.append(row)

        final_position_rad = float(segment_rows[-1]["measured_tendon_length_rad"])
        final_error_rad = target_rad - final_position_rad
        peak_speed_rad_s = max(
            abs(float(row["driver_velocity_rad_s"])) for row in segment_rows
        )
        final_speed_rad_s = abs(float(segment_rows[-1]["driver_velocity_rad_s"]))
        peak_gap_speed_m_s = max(
            abs(float(row["pad_origin_gap_speed_m_s"])) for row in segment_rows
        )
        command_delta_rad = target_rad - initial_position_rad
        progress = [
            (float(row["measured_tendon_length_rad"]) - initial_position_rad)
            / command_delta_rad
            if abs(command_delta_rad) > 1e-9
            else 0.0
            for row in segment_rows
        ]
        t10 = next(
            (
                float(row["segment_time_s"])
                for row, fraction in zip(segment_rows, progress, strict=True)
                if fraction >= 0.1
            ),
            None,
        )
        t90 = next(
            (
                float(row["segment_time_s"])
                for row, fraction in zip(segment_rows, progress, strict=True)
                if fraction >= 0.9
            ),
            None,
        )
        rise_time_10_90_s = (
            t90 - t10 if t10 is not None and t90 is not None else "not_reached"
        )
        peak_overshoot_rad = max(
            0.0,
            max(
                (float(row["measured_tendon_length_rad"]) - target_rad)
                * (1.0 if target_rad >= initial_position_rad else -1.0)
                for row in segment_rows
            ),
        )
        settling_time_s: float | str = "not_settled"
        dwell_steps = round(SETTLE_DWELL_S / TIMESTEP_S)
        for index in range(len(segment_rows) - dwell_steps + 1):
            window = segment_rows[index : index + dwell_steps]
            if all(
                abs(float(row["position_error_rad"])) <= SETTLE_BAND_RAD
                for row in window
            ):
                settling_time_s = float(window[0]["segment_time_s"])
                break
        summaries.append(
            {
                "segment": segment_name,
                "previous_command": previous_command,
                "command": command,
                "target_tendon_length_rad": target_rad,
                "initial_tendon_length_rad": initial_position_rad,
                "final_tendon_length_rad": final_position_rad,
                "final_position_error_rad": final_error_rad,
                "peak_driver_speed_rad_s": peak_speed_rad_s,
                "final_driver_speed_rad_s": final_speed_rad_s,
                "peak_pad_gap_speed_m_s": peak_gap_speed_m_s,
                "rise_time_10_90_s": rise_time_10_90_s,
                "peak_overshoot_rad": peak_overshoot_rad,
                "pad_origin_gap_start_m": float(segment_rows[0]["pad_origin_gap_m"]),
                "pad_origin_gap_end_m": float(segment_rows[-1]["pad_origin_gap_m"]),
                "settling_time_s": settling_time_s,
            }
        )
        previous_command = command

    return rows, summaries


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    start = time.perf_counter()
    rows, summaries = run()
    wall_time_s = time.perf_counter() - start

    csv_path = OUTPUT_DIR / "robotiq-position-step-response.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as output_file:
        writer = csv.DictWriter(output_file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    report_path = OUTPUT_DIR / "robotiq-position-step-response.md"
    with report_path.open("w", encoding="utf-8") as output_file:
        output_file.write(
            "# Robotiq 2F-85 空载位置阶跃测试\n\n"
            "摘要：在 MotrixSim 0.10.0 中对独立 2F-85 模型执行 0→255→0 位置命令，"
            "无外部工件，时间步长 2 ms，每段保持 5 s。测试记录驱动 tendon 长度、"
            "驱动关节速度和两侧 pad link 原点间距。\n\n"
            "## 条件\n\n"
            "- 模型：`assets/robots/grippers/robotiq_2f85/2f85.xml`，保留原始约束、"
            "执行器和碰撞配置；未连接机器人或外部负载。\n"
            f"- 步长：`{TIMESTEP_S:.3f} s`；每阶段：`{HOLD_S:.1f} s`。\n"
            "- 命令序列：0（初始稳定）→ 255（闭合）→ 0（打开）。\n"
            "- tendon 长度代理为左右 driver joint 角度的均值；目标按 MJCF 的"
            "0–0.8 rad 范围线性映射。pad 原点间距是几何行程代理，不是实际接触面间距。\n"
            "- MotrixSim 提示 MJCF 的 `cone`、`impratio` 尚不支持并忽略；本测试无外部"
            "工件接触，结果不覆盖夹持接触求解。\n"
            f"- 到位判据：位置误差不超过 `{SETTLE_BAND_RAD:.3f} rad`，连续保持"
            f" `{SETTLE_DWELL_S:.2f} s`。\n"
            f"- 仿真耗时：墙钟 `{wall_time_s:.3f} s`。\n\n"
            "## 阶段结果\n\n"
            "| 阶段 | 命令 | 初始 tendon (rad) | 末态 tendon (rad) | 末态误差 (rad) | "
            "10–90% 时间 (s) | 峰值驱动速度 (rad/s) | 峰值 pad 间距变化率 (m/s) | "
            "超调 (rad) | "
            "pad 原点间距起→末 (m) | 到位时间 (s) |\n"
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
        )
        for summary in summaries:
            output_file.write(
                "| {segment} | {command} | {initial_tendon_length_rad:.6f} | "
                "{final_tendon_length_rad:.6f} | {final_position_error_rad:.6f} | "
                "{rise_time} | {peak_driver_speed_rad_s:.6f} | "
                "{peak_pad_gap_speed_m_s:.6f} | {peak_overshoot_rad:.6f} | "
                "{pad_origin_gap_start_m:.6f} → {pad_origin_gap_end_m:.6f} | "
                "{settling_time} |\n".format(
                    **summary,
                    rise_time=format_metric(summary["rise_time_10_90_s"]),
                    settling_time=format_metric(summary["settling_time_s"]),
                )
            )
        output_file.write(
            "\n逐步数据见 [`robotiq-position-step-response.csv`]("
            "robotiq-position-step-response.csv)。本次结果只表征该仿真模型的空载"
            "执行器/连杆响应，不是实物夹爪的性能测量。\n"
        )

    print(report_path)
    print(csv_path)
    for summary in summaries:
        print(summary)


if __name__ == "__main__":
    main()
