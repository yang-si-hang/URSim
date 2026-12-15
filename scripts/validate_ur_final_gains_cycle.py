"""Validate final UR torque gains at the configured 500 Hz physics cycle."""

import csv
import math
import time
from pathlib import Path
from typing import TypedDict

import motrixsim as mx
import yaml

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    RobotId,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    configure_torque_actuators,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
)
from scripts.view_ur_workcell_preview import SCENE_PATH, asset_path, entity_map, mapping

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-24"
CSV_PATH = OUTPUT_DIR / "ur-final-gains-cycle.csv"
REPORT_PATH = OUTPUT_DIR / "ur-final-gains-cycle.md"
WAVE_DURATION_S = 20.0
SETTLE_DURATION_S = 1.0
AMPLITUDE_RAD = 0.05
FREQUENCY_HZ = 0.5


class ResultRow(TypedDict):
    robot_id: str
    timestep_s: float
    wave_duration_s: float
    settle_duration_s: float
    steps: int
    amplitude_rad: float
    frequency_hz: float
    peak_tracking_error_rad: float
    final_error_max_rad: float
    final_speed_max_rad_s: float
    peak_effort_fraction: float
    saturated_joint_steps: int
    max_contacts: int
    wall_time_s: float
    real_time_factor: float


def build_isolated_robot(robot_id: RobotId) -> tuple[mx.SceneModel, mx.SceneData]:
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    robot = mx.msd.from_file(str(asset_path(entity_map(scene_config)[robot_id])))
    configure_torque_actuators(robot, robot_id)
    pending_links = [body.link for body in robot.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        link.disable_self_collision = True
        for geom in link.geoms:
            geom.collision_mask = mx.msd.CollisionMask.non_collidable()
        pending_links.extend(link.children)

    world = mx.msd.World()
    world.attach(robot, other_translation=(0.0, 0.0, 0.0), other_prefix=f"{robot_id}_")
    model = world.build()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    data = mx.SceneData(model)
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"{robot_id}_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing {robot_id} joint {joint_name}")
        joint.set_dof_pos(data, [0.0])
    mx.forward_kinematic(model, data)
    return model, data


def run_robot(robot_id: RobotId) -> ResultRow:
    model, data = build_isolated_robot(robot_id)
    chains = build_gravity_compensation_chains(model, robot_ids=(robot_id,))[robot_id]
    kp, kd = load_joint_pd_gains(robot_id)
    limits = load_joint_effort_limits(robot_id)
    wave_steps = round(WAVE_DURATION_S / TORQUE_CONTROL_TIMESTEP_S)
    settle_steps = round(SETTLE_DURATION_S / TORQUE_CONTROL_TIMESTEP_S)
    peak_tracking_error = 0.0
    peak_effort_fraction = 0.0
    saturated_joint_steps = 0
    max_contacts = 0
    start_time = time.perf_counter()

    for step in range(wave_steps + settle_steps):
        time_s = step * TORQUE_CONTROL_TIMESTEP_S
        if step < wave_steps:
            phase_time_s = time_s
        else:
            phase_time_s = 0.0
        desired: list[float] = []
        desired_velocity: list[float] = []
        for _ in range(6):
            phase = 2.0 * math.pi * FREQUENCY_HZ * phase_time_s
            if step < wave_steps:
                desired.append(0.5 * AMPLITUDE_RAD * (1.0 - math.cos(phase)))
                desired_velocity.append(
                    0.5 * AMPLITUDE_RAD * 2.0 * math.pi * FREQUENCY_HZ * math.sin(phase)
                )
            else:
                desired.append(0.0)
                desired_velocity.append(0.0)

        torques = apply_gravity_compensated_pd(
            model,
            data,
            chains,
            robot_id,
            desired,
            kp,
            kd,
            limits,
            desired_velocity_rad_s=desired_velocity,
        )
        positions, velocities = read_joint_state(model, data, robot_id)
        if not all(
            math.isfinite(value) for value in (*positions, *velocities, *torques)
        ):
            raise RuntimeError(f"Non-finite state in {robot_id} gain-cycle test")
        if step < wave_steps:
            peak_tracking_error = max(
                peak_tracking_error,
                *(abs(desired[index] - positions[index]) for index in range(6)),
            )
        peak_effort_fraction = max(
            peak_effort_fraction,
            *(abs(torques[index]) / limits[index] for index in range(6)),
        )
        saturated_joint_steps += sum(
            abs(torques[index]) >= limits[index] - 1e-8 for index in range(6)
        )
        mx.step(model, data)
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )

    wall_time_s = time.perf_counter() - start_time
    positions, velocities = read_joint_state(model, data, robot_id)
    total_steps = wave_steps + settle_steps
    return {
        "robot_id": robot_id,
        "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
        "wave_duration_s": wave_steps * TORQUE_CONTROL_TIMESTEP_S,
        "settle_duration_s": settle_steps * TORQUE_CONTROL_TIMESTEP_S,
        "steps": total_steps,
        "amplitude_rad": AMPLITUDE_RAD,
        "frequency_hz": FREQUENCY_HZ,
        "peak_tracking_error_rad": peak_tracking_error,
        "final_error_max_rad": max(abs(value) for value in positions),
        "final_speed_max_rad_s": max(abs(value) for value in velocities),
        "peak_effort_fraction": peak_effort_fraction,
        "saturated_joint_steps": saturated_joint_steps,
        "max_contacts": max_contacts,
        "wall_time_s": wall_time_s,
        "real_time_factor": total_steps * TORQUE_CONTROL_TIMESTEP_S / wall_time_s,
    }


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    results = [run_robot(robot_id) for robot_id in ("ur10e", "ur3e")]
    with CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(ResultRow.__annotations__))
        writer.writeheader()
        writer.writerows(results)

    lines = [
        "# Final UR torque gains and 500 Hz cycle validation",
        "",
        "UR10e and UR3e were evaluated sequentially in isolated collision-free scenes using their current YAML gains and effort limits. Each robot tracked a 20 s, 0.5 Hz, 0.05 rad six-joint sinusoidal reference at the configured 2 ms timestep, followed by 1 s at zero target. Each run checked finite state, tracking error, effort utilization, saturation counts, and contact count.",
        "",
        "| Robot | Steps | Peak tracking error (rad) | Final error (rad) | Final speed (rad/s) | Peak effort fraction | Saturated joint-steps | Contacts | Local RTF |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in results:
        lines.append(
            f"| {row['robot_id']} | {row['steps']} | {row['peak_tracking_error_rad']:.6g} | {row['final_error_max_rad']:.6g} | {row['final_speed_max_rad_s']:.6g} | {row['peak_effort_fraction']:.4f} | {row['saturated_joint_steps']} | {row['max_contacts']} | {row['real_time_factor']:.3f} |"
        )
    lines.extend(
        [
            "",
            "Both tests use no payload and no contacts. They validate current gain/cycle response in isolated models; the existing 60 s full-workcell run separately covers the current small-motion workcell baseline.",
            "",
            f"Machine-readable results: `{CSV_PATH.relative_to(ROOT)}`.",
        ]
    )
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
