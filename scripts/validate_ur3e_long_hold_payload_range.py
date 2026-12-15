"""Validate UR3e larger joint excursions and long holds with synthetic payloads."""

import csv
import math
from pathlib import Path
from typing import TypedDict

import motrixsim as mx

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    load_joint_pd_gains,
    load_joint_velocity_limits,
    read_joint_state,
)
from scripts.evaluate_ur3e_critical_damping_gains import build_collision_free_model
from scripts.validate_ur3e_critical_damped_operating_range import (
    PAYLOAD_MASSES_KG,
    build_payload_scene,
)
from scripts.validate_ur3e_extended_motion_contact import (
    POSES,
    MotionRow,
    motion_case,
)

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-24"
RANGE_CSV_PATH = OUTPUT_DIR / "ur3e-plus-minus-1p5rad.csv"
HOLD_CSV_PATH = OUTPUT_DIR / "ur3e-long-hold-payload.csv"
RECOVERY_CSV_PATH = OUTPUT_DIR / "ur3e-saturation-recovery.csv"
REPORT_PATH = OUTPUT_DIR / "ur3e-long-hold-payload-range.md"
LONG_HOLD_S = 20.0
HOLD_STEP_RAD = 0.05
RECOVERY_HOLD_S = 1.0
RECOVERY_SETTLE_S = 5.0


class HoldRow(TypedDict):
    case: str
    start_pose: str
    payload_mass_kg: float
    duration_s: float
    peak_error_rad: float
    final_error_max_rad: float
    final_speed_max_rad_s: float
    peak_effort_fraction: float
    saturated_joint_steps: int
    max_contacts: int


class RecoveryRow(TypedDict):
    case: str
    start_pose: str
    target_joint: str
    payload_mass_kg: float
    target_delta_rad: float
    reference_speed_fraction: float
    duration_s: float
    approach_saturated_joint_steps: int
    hold_saturated_joint_steps: int
    return_saturated_joint_steps: int
    settle_saturated_joint_steps: int
    peak_tracking_error_rad: float
    peak_effort_fraction: float
    peak_speed_rad_s: float
    recovery_time_after_return_s: float
    final_error_max_rad: float
    final_speed_max_rad_s: float
    max_contacts: int


def run_large_range() -> list[MotionRow]:
    model, _data, _inertias = build_collision_free_model()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))["ur3e"]
    kp, kd = load_joint_pd_gains("ur3e")
    limits = load_joint_effort_limits("ur3e")
    velocity_limits = load_joint_velocity_limits("ur3e")
    results: list[MotionRow] = []
    for pose_name, start in POSES.items():
        for joint_index, joint_name in enumerate(JOINT_NAMES):
            delta = [0.0] * 6
            delta[joint_index] = 1.5 if (joint_index + len(results)) % 2 == 0 else -1.5
            results.append(
                motion_case(
                    model,
                    chains,
                    limits,
                    kp,
                    kd,
                    velocity_limits,
                    f"{pose_name}_{joint_name}_1p5rad",
                    pose_name,
                    start,
                    tuple(delta),
                )
            )
    for pose_name, joint_name in (
        ("zero", "shoulder_lift_joint"),
        ("folded", "elbow_joint"),
    ):
        start = POSES[pose_name]
        joint_index = JOINT_NAMES.index(joint_name)
        delta = [0.0] * 6
        delta[joint_index] = 1.5
        for speed_fraction in (0.5, 0.25):
            results.append(
                motion_case(
                    model,
                    chains,
                    limits,
                    kp,
                    kd,
                    velocity_limits,
                    f"{pose_name}_{joint_name}_1p5rad_{speed_fraction:g}speed",
                    pose_name,
                    start,
                    tuple(delta),
                    speed_fraction=speed_fraction,
                )
            )
    return results


def run_long_holds() -> list[HoldRow]:
    limits = load_joint_effort_limits("ur3e")
    kp, kd = load_joint_pd_gains("ur3e")
    results: list[HoldRow] = []
    for pose_name in ("folded", "alternate"):
        start = POSES[pose_name]
        for payload_mass in (0.0, *PAYLOAD_MASSES_KG):
            model = build_payload_scene(payload_mass)
            model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
            chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))[
                "ur3e"
            ]
            data = mx.SceneData(model)
            for joint_name, position in zip(JOINT_NAMES, start, strict=True):
                joint = model.get_joint(f"ur3e_{joint_name}")
                if joint is None:
                    raise ValueError(f"Missing UR3e joint {joint_name}")
                joint.set_dof_pos(data, [position])
            mx.forward_kinematic(model, data)
            target = list(start)
            target[1] += HOLD_STEP_RAD
            step_count = round(LONG_HOLD_S / TORQUE_CONTROL_TIMESTEP_S)
            peak_error = 0.0
            peak_effort_fraction = 0.0
            saturated_joint_steps = 0
            max_contacts = 0

            for _ in range(step_count):
                torques = apply_gravity_compensated_pd(
                    model,
                    data,
                    chains,
                    "ur3e",
                    target,
                    kp,
                    kd,
                    limits,
                )
                positions, velocities = read_joint_state(model, data, "ur3e")
                if not all(
                    math.isfinite(value)
                    for value in (*positions, *velocities, *torques)
                ):
                    raise RuntimeError(
                        f"Non-finite state for {pose_name}, payload {payload_mass} kg"
                    )
                peak_error = max(
                    peak_error,
                    *(abs(target[index] - positions[index]) for index in range(6)),
                )
                peak_effort_fraction = max(
                    peak_effort_fraction,
                    *(abs(torques[index]) / limits[index] for index in range(6)),
                )
                saturated_joint_steps += sum(
                    abs(torques[index]) >= limits[index] - 1e-8 for index in range(6)
                )
                max_contacts = max(
                    max_contacts, int(model.get_contact_query(data).num_contacts)
                )
                mx.step(model, data)

            positions, velocities = read_joint_state(model, data, "ur3e")
            results.append(
                {
                    "case": f"{pose_name}_shoulder_lift_step_{payload_mass:g}kg",
                    "start_pose": pose_name,
                    "payload_mass_kg": payload_mass,
                    "duration_s": step_count * TORQUE_CONTROL_TIMESTEP_S,
                    "peak_error_rad": peak_error,
                    "final_error_max_rad": max(
                        abs(target[index] - positions[index]) for index in range(6)
                    ),
                    "final_speed_max_rad_s": max(abs(value) for value in velocities),
                    "peak_effort_fraction": peak_effort_fraction,
                    "saturated_joint_steps": saturated_joint_steps,
                    "max_contacts": max_contacts,
                }
            )
    return results


def run_saturation_recovery() -> list[RecoveryRow]:
    """Track response while saturated, then measure recovery after target return."""
    limits = load_joint_effort_limits("ur3e")
    kp, kd = load_joint_pd_gains("ur3e")
    velocity_limits = load_joint_velocity_limits("ur3e")
    results: list[RecoveryRow] = []
    test_cases = (
        ("zero", "shoulder_lift_joint", 1.5),
        ("folded", "elbow_joint", 1.5),
        ("alternate", "shoulder_lift_joint", 1.5),
    )

    for pose_name, joint_name, delta_rad in test_cases:
        for payload_mass in (0.0, 1.0):
            model = build_payload_scene(payload_mass)
            model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
            chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))[
                "ur3e"
            ]
            start = POSES[pose_name]
            joint_index = JOINT_NAMES.index(joint_name)
            target = list(start)
            target[joint_index] += delta_rad
            speed_fraction = 0.75
            move_duration = max(
                0.5,
                1.875
                * abs(delta_rad)
                / (velocity_limits[joint_index] * speed_fraction),
            )
            phase_specs = (
                ("approach", start, delta_rad, move_duration),
                ("hold", tuple(target), 0.0, RECOVERY_HOLD_S),
                ("return", tuple(target), -delta_rad, move_duration),
                ("settle", start, 0.0, RECOVERY_SETTLE_S),
            )
            data = mx.SceneData(model)
            for name, position in zip(JOINT_NAMES, start, strict=True):
                joint = model.get_joint(f"ur3e_{name}")
                if joint is None:
                    raise ValueError(f"Missing UR3e joint {name}")
                joint.set_dof_pos(data, [position])
            mx.forward_kinematic(model, data)

            phase_saturations = {name: 0 for name, *_rest in phase_specs}
            peak_tracking_error = 0.0
            peak_effort_fraction = 0.0
            peak_speed = 0.0
            max_contacts = 0
            recovery_time: float | None = None
            return_elapsed = 0.0
            total_steps = 0

            for phase_name, phase_start, phase_delta, phase_duration in phase_specs:
                steps = round(phase_duration / TORQUE_CONTROL_TIMESTEP_S)
                for step in range(steps):
                    local_time = step * TORQUE_CONTROL_TIMESTEP_S
                    if (
                        phase_name in ("approach", "return")
                        and local_time < phase_duration
                    ):
                        phase = local_time / phase_duration
                        blend = 10 * phase**3 - 15 * phase**4 + 6 * phase**5
                        blend_rate = (
                            30 * phase**2 - 60 * phase**3 + 30 * phase**4
                        ) / phase_duration
                    elif phase_name in ("approach", "return"):
                        blend = 1.0
                        blend_rate = 0.0
                    else:
                        blend = 0.0
                        blend_rate = 0.0
                    desired = list(phase_start)
                    desired[joint_index] += phase_delta * blend
                    desired_velocity = [0.0] * 6
                    desired_velocity[joint_index] = phase_delta * blend_rate
                    torques = apply_gravity_compensated_pd(
                        model,
                        data,
                        chains,
                        "ur3e",
                        desired,
                        kp,
                        kd,
                        limits,
                        desired_velocity_rad_s=desired_velocity,
                    )
                    positions, velocities = read_joint_state(model, data, "ur3e")
                    if not all(
                        math.isfinite(value)
                        for value in (*positions, *velocities, *torques)
                    ):
                        raise RuntimeError(
                            f"Non-finite state in saturation case {pose_name}"
                        )
                    peak_tracking_error = max(
                        peak_tracking_error,
                        *(abs(desired[index] - positions[index]) for index in range(6)),
                    )
                    peak_effort_fraction = max(
                        peak_effort_fraction,
                        *(abs(torques[index]) / limits[index] for index in range(6)),
                    )
                    peak_speed = max(peak_speed, *(abs(value) for value in velocities))
                    phase_saturations[phase_name] += sum(
                        abs(torques[index]) >= limits[index] - 1e-8
                        for index in range(6)
                    )
                    max_contacts = max(
                        max_contacts, int(model.get_contact_query(data).num_contacts)
                    )
                    mx.step(model, data)
                    positions, velocities = read_joint_state(model, data, "ur3e")
                    if phase_name == "return":
                        return_elapsed += TORQUE_CONTROL_TIMESTEP_S
                    if (
                        phase_name in ("return", "settle")
                        and recovery_time is None
                        and max(
                            abs(positions[index] - start[index]) for index in range(6)
                        )
                        <= 0.01
                        and max(abs(value) for value in velocities) <= 0.02
                    ):
                        recovery_time = (
                            return_elapsed
                            if phase_name == "return"
                            else move_duration + local_time
                        )
                    total_steps += 1

            positions, velocities = read_joint_state(model, data, "ur3e")
            results.append(
                {
                    "case": f"{pose_name}_{joint_name}_{payload_mass:g}kg_saturation_recovery",
                    "start_pose": pose_name,
                    "target_joint": joint_name,
                    "payload_mass_kg": payload_mass,
                    "target_delta_rad": delta_rad,
                    "reference_speed_fraction": speed_fraction,
                    "duration_s": total_steps * TORQUE_CONTROL_TIMESTEP_S,
                    "approach_saturated_joint_steps": phase_saturations["approach"],
                    "hold_saturated_joint_steps": phase_saturations["hold"],
                    "return_saturated_joint_steps": phase_saturations["return"],
                    "settle_saturated_joint_steps": phase_saturations["settle"],
                    "peak_tracking_error_rad": peak_tracking_error,
                    "peak_effort_fraction": peak_effort_fraction,
                    "peak_speed_rad_s": peak_speed,
                    "recovery_time_after_return_s": (
                        -1.0 if recovery_time is None else recovery_time
                    ),
                    "final_error_max_rad": max(
                        abs(positions[index] - start[index]) for index in range(6)
                    ),
                    "final_speed_max_rad_s": max(abs(value) for value in velocities),
                    "max_contacts": max_contacts,
                }
            )
    return results


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    range_rows = run_large_range()
    hold_rows = run_long_holds()
    recovery_rows = run_saturation_recovery()
    slow_case_rows = {
        str(row["case"]): row
        for row in range_rows
        if float(row["speed_fraction"]) < 0.75
    }
    with RANGE_CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(MotionRow.__annotations__))
        writer.writeheader()
        writer.writerows(range_rows)
    with HOLD_CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(HoldRow.__annotations__))
        writer.writeheader()
        writer.writerows(hold_rows)
    with RECOVERY_CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(RecoveryRow.__annotations__))
        writer.writeheader()
        writer.writerows(recovery_rows)

    lines = [
        "# UR3e long-hold, payload, and larger-range validation",
        "",
        "The current YAML gains were used at 2 ms physics steps. The larger-range set contains ±1.5 rad single-joint quintic moves from the three previously tested start poses, with collisions disabled. It also re-runs the two cases that saturated at a 75% reference speed with slower 50% and 25% speed profiles. Long holds use folded and alternate postures, 0/0.5/1.0 kg synthetic tool0 payloads, and a +0.05 rad shoulder-lift target for 20 s per case; the payload inertia is created using the existing synthetic cuboid approximation.",
        "",
        f"Larger-range cases: {len(range_rows)}; peak tracking error {max(row['peak_tracking_error_rad'] for row in range_rows):.6g} rad; peak final error {max(row['final_error_max_rad'] for row in range_rows):.6g} rad; peak effort fraction {max(row['peak_effort_fraction'] for row in range_rows):.4f}; saturated joint-steps {sum(row['saturated_joint_steps'] for row in range_rows)}; contacts {max(row['max_contacts'] for row in range_rows)}.",
        "",
        "The two high-effort cases also saturated at the slower reference profiles:",
        "",
        "| Case | Reference speed | Saturated joint-steps | Final error (rad) | Peak effort fraction |",
        "|---|---:|---:|---:|---:|",
        *[
            f"| {case} | {slow_case_rows[case]['speed_fraction']:.0%} | {slow_case_rows[case]['saturated_joint_steps']} | {slow_case_rows[case]['final_error_max_rad']:.6g} | {slow_case_rows[case]['peak_effort_fraction']:.4f} |"
            for case in sorted(slow_case_rows)
        ],
        "",
        f"Long-hold cases: {len(hold_rows)}; peak final error {max(row['final_error_max_rad'] for row in hold_rows):.6g} rad; peak final speed {max(row['final_speed_max_rad_s'] for row in hold_rows):.6g} rad/s; peak effort fraction {max(row['peak_effort_fraction'] for row in hold_rows):.4f}; saturated joint-steps {sum(row['saturated_joint_steps'] for row in hold_rows)}; contacts {max(row['max_contacts'] for row in hold_rows)}.",
        "",
        "## Saturation and recovery",
        "",
        "The two previously saturated 1.5 rad cases plus an alternate-posture case were run through approach, 1 s hold, return to the initial target, and 5 s settle at 0 and 1 kg synthetic payload. Saturation counts are reported by phase, while recovery time is the first time after return when all joint errors are ≤0.01 rad and all speeds are ≤0.02 rad/s; a missing recovery is recorded as -1.",
        "",
        f"Saturation-recovery cases: {len(recovery_rows)}; recovered within the measured window: {sum(row['recovery_time_after_return_s'] >= 0.0 for row in recovery_rows)}/{len(recovery_rows)}; maximum final error {max(row['final_error_max_rad'] for row in recovery_rows):.6g} rad; maximum final speed {max(row['final_speed_max_rad_s'] for row in recovery_rows):.6g} rad/s.",
        "",
        "| Case | Saturated steps (approach/hold/return) | Peak tracking error (rad) | Recovery after return (s) | Final error (rad) |",
        "|---|---:|---:|---:|---:|",
        *[
            f"| {row['case']} | {row['approach_saturated_joint_steps']}/{row['hold_saturated_joint_steps']}/{row['return_saturated_joint_steps']} | {row['peak_tracking_error_rad']:.6g} | {row['recovery_time_after_return_s']:.4f} | {row['final_error_max_rad']:.6g} |"
            for row in recovery_rows
        ],
        "",
        "These tests use a synthetic payload and collision-free scenes. They do not establish stability for laboratory tools or contact conditions.",
        "",
        f"Larger-range rows: `{RANGE_CSV_PATH.relative_to(ROOT)}`.",
        f"Long-hold rows: `{HOLD_CSV_PATH.relative_to(ROOT)}`.",
        f"Saturation-recovery rows: `{RECOVERY_CSV_PATH.relative_to(ROOT)}`.",
    ]
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
