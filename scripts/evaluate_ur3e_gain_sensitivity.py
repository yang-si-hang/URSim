"""Measure UR3e small-step response under independent PD gain reductions."""

import math
from pathlib import Path

import motrixsim as mx

from scripts.control_ur10e import (
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
)
from scripts.view_ur_workcell_preview import build_workcell

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_PATH = ROOT / "outputs/ur-torque-control/2026-11-23/ur3e-gain-sensitivity.md"
TARGET_DELTA_RAD = 0.01
DURATION_S = 2.0
GAIN_SCALES = (
    (1.0, 1.0),
    (0.75, 1.0),
    (0.5, 1.0),
    (0.25, 1.0),
    (1.0, 0.75),
    (1.0, 0.5),
    (1.0, 0.25),
    (0.75, 0.75),
    (0.5, 0.5),
    (0.25, 0.25),
)


def run_case(kp_scale: float, kd_scale: float) -> dict[str, float | int]:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model)
    robot_ids = ("ur10e", "ur3e")
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in robot_ids
    }
    target = list(initial_positions["ur3e"])
    target[1] += TARGET_DELTA_RAD
    base_kp, base_kd = load_joint_pd_gains("ur3e")
    kp = tuple(value * kp_scale for value in base_kp)
    kd = tuple(value * kd_scale for value in base_kd)
    torque_limits = load_joint_effort_limits("ur3e")
    peak_shoulder_lift_overshoot = 0.0
    peak_speed = [0.0] * 6
    peak_torque = [0.0] * 6
    saturated_joint_steps = [0] * 6
    max_contacts = 0
    step_count = math.ceil(DURATION_S / TORQUE_CONTROL_TIMESTEP_S)

    for _ in range(step_count):
        for robot_id in robot_ids:
            selected = robot_id == "ur3e"
            applied_torque = apply_gravity_compensated_pd(
                model,
                data,
                chains[robot_id],
                robot_id,
                target if selected else initial_positions[robot_id],
                kp if selected else (0.0,) * 6,
                kd if selected else (0.0,) * 6,
                torque_limits if selected else load_joint_effort_limits(robot_id),
            )
            if selected:
                positions, velocities = read_joint_state(model, data, robot_id)
                for index in range(6):
                    peak_speed[index] = max(peak_speed[index], abs(velocities[index]))
                    peak_torque[index] = max(
                        peak_torque[index], abs(applied_torque[index])
                    )
                    saturated_joint_steps[index] += int(
                        abs(applied_torque[index]) >= torque_limits[index] - 1e-8
                    )
                peak_shoulder_lift_overshoot = max(
                    peak_shoulder_lift_overshoot,
                    positions[1] - target[1],
                )
        mx.step(model, data)
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )

    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    final_errors = [
        target_value - actual
        for target_value, actual in zip(target, final_positions, strict=True)
    ]
    return {
        "kp_scale": kp_scale,
        "kd_scale": kd_scale,
        "max_final_error": max(abs(value) for value in final_errors),
        "shoulder_lift_final_error": final_errors[1],
        "max_final_speed": max(abs(value) for value in final_velocities),
        "max_shoulder_lift_overshoot": max(0.0, peak_shoulder_lift_overshoot),
        "max_peak_speed": max(peak_speed),
        "max_peak_torque": max(peak_torque),
        "saturated_joint_steps": sum(saturated_joint_steps),
        "max_contacts": max_contacts,
    }


def main() -> None:
    results = [run_case(*scales) for scales in GAIN_SCALES]
    lines = [
        "# UR3e Kp/Kd 降低对最终响应误差的影响",
        "",
        "工作单元初始姿态，UR3e shoulder-lift 目标增加 `0.01 rad`，使用 UR3e 资产连杆惯量、不额外注入关节惯量，`timestep=2 ms`，仿真 `2 s`；未选中的 UR10e 只做重力补偿保持。分别独立和成对缩放当前 YAML 中的 Kp/Kd，其他设置保持不变。",
        "",
        "| Kp scale | Kd scale | Final max error (rad) | Shoulder-lift final error (rad) | Final max speed (rad/s) | Shoulder-lift overshoot (rad) | Peak max speed (rad/s) | Peak torque (Nm) | Saturated joint-steps | Max contacts |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for result in results:
        lines.append(
            f"| {result['kp_scale']:.2f} | {result['kd_scale']:.2f} "
            f"| {result['max_final_error']:.8g} "
            f"| {result['shoulder_lift_final_error']:.8g} "
            f"| {result['max_final_speed']:.8g} "
            f"| {result['max_shoulder_lift_overshoot']:.8g} "
            f"| {result['max_peak_speed']:.8g} | {result['max_peak_torque']:.8g} "
            f"| {result['saturated_joint_steps']} | {result['max_contacts']} |"
        )
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(OUTPUT_PATH)


if __name__ == "__main__":
    main()
