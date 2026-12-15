"""Evaluate UR10e torque gains in an isolated robot-only scene."""

import math
from pathlib import Path

import motrixsim as mx
import yaml

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    configure_torque_actuators,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
)
from scripts.view_ur_workcell_preview import SCENE_PATH, asset_path, entity_map, mapping

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_PATH = (
    ROOT / "outputs/ur-torque-control/2026-11-22/ur10e-speed-accel-isolated-kp3000.md"
)
UR10E_BASE_HEIGHT_M = 0.82
TARGET_DELTA_RAD = 0.25
SETTLE_TIME_S = 0.5
VELOCITY_FRACTIONS = (0.25, 0.5, 0.75, 0.9, 0.95, 1.0)
JOINT_SPEED_LIMITS_RAD_S = (
    math.radians(120.0),
    math.radians(120.0),
    math.radians(180.0),
    math.radians(180.0),
    math.radians(180.0),
    math.radians(180.0),
)


def build_isolated_ur10e_scene() -> tuple[mx.SceneModel, mx.SceneData]:
    """Build a ground plane and UR10e only, without workcell attachments."""
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    entities = entity_map(scene_config)
    ur10e_entity = entities["ur10e"]
    robot = mx.msd.from_file(str(asset_path(ur10e_entity)))
    configure_torque_actuators(robot, "ur10e")

    world = mx.msd.World()
    world.add_ground_plane(0.0)
    world.attach(
        robot,
        other_translation=(0.0, 0.0, UR10E_BASE_HEIGHT_M),
        other_prefix="ur10e_",
    )
    model = world.build()
    data = mx.SceneData(model)

    initial_positions = ur10e_entity.get("initial_joint_positions_rad")
    if not isinstance(initial_positions, list) or len(initial_positions) != 6:
        raise ValueError("UR10e scene config must contain six initial joint positions")
    for joint_name, position in zip(JOINT_NAMES, initial_positions, strict=True):
        joint = model.get_joint(f"ur10e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing isolated UR10e joint {joint_name}")
        joint.set_dof_pos(data, [float(position)])
    mx.forward_kinematic(model, data)
    return model, data


def run_speed_profile(joint_index: int, speed_fraction: float) -> dict[str, object]:
    """Track one rest-to-rest quintic move and return speed/effort metrics."""
    model, data = build_isolated_ur10e_scene()
    timestep_s = TORQUE_CONTROL_TIMESTEP_S
    model.options.timestep = timestep_s
    chains = build_gravity_compensation_chains(model, robot_ids=("ur10e",))
    limits = load_joint_effort_limits("ur10e")
    kp, kd = load_joint_pd_gains("ur10e")
    initial_positions, _ = read_joint_state(model, data, "ur10e")
    target_positions = list(initial_positions)
    target_positions[joint_index] += TARGET_DELTA_RAD

    target_peak_speed = JOINT_SPEED_LIMITS_RAD_S[joint_index] * speed_fraction
    move_duration_s = 1.875 * TARGET_DELTA_RAD / target_peak_speed
    step_count = math.ceil((move_duration_s + SETTLE_TIME_S) / timestep_s)
    peak_torque = [0.0] * 6
    saturated_steps = [0] * 6
    peak_speed = [0.0] * 6
    peak_acceleration = [0.0] * 6
    max_position_error = [0.0] * 6
    max_contact_count = 0
    previous_velocity: tuple[float, ...] | None = None

    for step in range(step_count):
        time_s = step * timestep_s
        if time_s < move_duration_s:
            phase = time_s / move_duration_s
            blend = 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5
            blend_rate = (
                30.0 * phase**2 - 60.0 * phase**3 + 30.0 * phase**4
            ) / move_duration_s
            desired_positions = [
                start + (target - start) * blend
                for start, target in zip(
                    initial_positions, target_positions, strict=True
                )
            ]
            desired_velocities = [
                0.0 if index != joint_index else TARGET_DELTA_RAD * blend_rate
                for index in range(6)
            ]
        else:
            desired_positions = target_positions
            desired_velocities = [0.0] * 6

        torques = apply_gravity_compensated_pd(
            model,
            data,
            chains["ur10e"],
            "ur10e",
            desired_positions,
            kp,
            kd,
            limits,
            desired_velocity_rad_s=desired_velocities,
        )
        positions, velocities = read_joint_state(model, data, "ur10e")
        for index, (torque, limit) in enumerate(zip(torques, limits, strict=True)):
            peak_torque[index] = max(peak_torque[index], abs(torque))
            saturated_steps[index] += int(abs(torque) >= limit - 1e-8)
            peak_speed[index] = max(peak_speed[index], abs(velocities[index]))
            max_position_error[index] = max(
                max_position_error[index],
                abs(desired_positions[index] - positions[index]),
            )
            if previous_velocity is not None:
                acceleration = (
                    velocities[index] - previous_velocity[index]
                ) / timestep_s
                peak_acceleration[index] = max(
                    peak_acceleration[index], abs(acceleration)
                )
        previous_velocity = velocities
        mx.step(model, data)
        max_contact_count = max(
            max_contact_count, int(model.get_contact_query(data).num_contacts)
        )

    final_positions, final_velocities = read_joint_state(model, data, "ur10e")
    final_errors = [
        target - actual
        for target, actual in zip(target_positions, final_positions, strict=True)
    ]
    return {
        "joint": JOINT_NAMES[joint_index],
        "speed_fraction": speed_fraction,
        "target_peak_speed_rad_s": target_peak_speed,
        "move_duration_s": move_duration_s,
        "peak_torque_nm": peak_torque,
        "saturated_steps": saturated_steps,
        "peak_speed_rad_s": peak_speed,
        "peak_acceleration_rad_s2": peak_acceleration,
        "max_position_error_rad": max_position_error,
        "final_error_rad": final_errors,
        "final_velocity_rad_s": final_velocities,
        "max_contact_count": max_contact_count,
    }


def main() -> None:
    results = [
        run_speed_profile(joint_index, fraction)
        for joint_index in range(6)
        for fraction in VELOCITY_FRACTIONS
    ]
    lines = [
        "# UR10e 隔离场景力矩增益速度/加速度评估",
        "",
        "场景只含 UR10e、地面和必要的支座高度；不包含桌面、工件、夹爪、相机或 UR3e。",
        "UR10e 六关节 Kp/Kd 按专用配置逐关节读取；当前参数由 q=0 关节空间惯量对角项、Kp_max=3000 Nm/rad 和 ζ=1 临界阻尼公式计算。仿真步长固定为 2 ms（500 Hz）。",
        "轨迹为单关节 0.25 rad 五次静止到静止运动，目标峰值速度分 25/50/75/90/95/100% 官方 UR10e 关节速度上限；加速度无官方阈值，报告实测值。",
        "",
        "| Joint | Speed fraction | Target peak speed (rad/s) | Move time (s) | Peak actual speed (rad/s) | Peak actual accel (rad/s²) | Peak torque (Nm) | Saturated steps | Max contacts |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for result in results:
        index = JOINT_NAMES.index(str(result["joint"]))
        peak_speed = float(result["peak_speed_rad_s"][index])
        peak_accel = float(result["peak_acceleration_rad_s2"][index])
        peak_torque = float(result["peak_torque_nm"][index])
        saturated = int(result["saturated_steps"][index])
        lines.append(
            f"| {result['joint']} | {result['speed_fraction']:.0%} "
            f"| {result['target_peak_speed_rad_s']:.3f} "
            f"| {result['move_duration_s']:.3f} | {peak_speed:.3f} "
            f"| {peak_accel:.3f} | {peak_torque:.2f} | {saturated} "
            f"| {result['max_contact_count']} |"
        )
        lines.append("")
        lines.append(
            f"- {result['joint']} {result['speed_fraction']:.0%}: "
            f"max position error by joint = {result['max_position_error_rad']}; "
            f"final error by joint = {result['final_error_rad']}; "
            f"final velocity by joint = {result['final_velocity_rad_s']}"
        )
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(OUTPUT_PATH)


if __name__ == "__main__":
    main()
