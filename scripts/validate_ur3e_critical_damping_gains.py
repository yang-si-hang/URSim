"""Validate inertia-scaled critical-damping PD gains on collision-free UR3e cases."""

import csv
import math
from pathlib import Path

import motrixsim as mx
import numpy as np

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    GravityCompensationChain,
    RobotId,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    read_joint_state,
)
from scripts.evaluate_ur3e_critical_damping_gains import (
    build_collision_free_model,
    compute_zero_pose_mass_matrix,
    critical_damping_gains,
)

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-23"
REPORT_PATH = OUTPUT_DIR / "ur3e-critical-damping-validation.md"
CSV_PATH = OUTPUT_DIR / "ur3e-critical-damping-validation.csv"
DURATION_S = 2.0
STEP_RAD = 0.05
FINAL_ERROR_TOLERANCE_RAD = 0.001


def build_cases() -> list[tuple[str, tuple[float, ...], tuple[float, ...]]]:
    zero = (0.0,) * 6
    cases: list[tuple[str, tuple[float, ...], tuple[float, ...]]] = [
        ("zero_pose_shoulder_lift_0.01", zero, (0.0, 0.01, 0.0, 0.0, 0.0, 0.0)),
        ("zero_pose_multijoint_0.01", zero, (0.01, -0.01, 0.01, -0.01, 0.01, -0.01)),
    ]
    for index, joint_name in enumerate(JOINT_NAMES):
        positive = [0.0] * 6
        positive[index] = STEP_RAD
        negative = [0.0] * 6
        negative[index] = -STEP_RAD
        cases.append((f"zero_pose_{joint_name}_plus_0.05", zero, tuple(positive)))
        cases.append((f"zero_pose_{joint_name}_minus_0.05", zero, tuple(negative)))

    pose_a = (0.0, -0.5, 0.6, -0.2, 0.3, 0.0)
    pose_b = (0.0, 0.4, -0.7, 0.25, -0.2, 0.3)
    multijoint_step = (0.01, -0.01, 0.01, -0.01, 0.01, -0.01)
    cases.extend(
        (
            ("pose_a_multijoint_0.01", pose_a, multijoint_step),
            ("pose_b_multijoint_0.01", pose_b, multijoint_step),
        )
    )
    return cases


def run_case(
    model: mx.SceneModel,
    chains: dict[RobotId, tuple[GravityCompensationChain, ...]],
    limits: tuple[float, ...],
    kp: tuple[float, ...],
    kd: tuple[float, ...],
    name: str,
    initial_pose: tuple[float, ...],
    target_delta: tuple[float, ...],
) -> list[dict[str, float | int | str | bool]]:
    data = mx.SceneData(model)
    for joint_name, position in zip(JOINT_NAMES, initial_pose, strict=True):
        joint = model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(data, [position])
    mx.forward_kinematic(model, data)
    initial_contacts = int(model.get_contact_query(data).num_contacts)
    if initial_contacts != 0:
        raise RuntimeError(f"{name}: expected zero contacts, got {initial_contacts}")

    initial_positions, initial_velocities = read_joint_state(model, data, "ur3e")
    if any(
        abs(actual - requested) > 1e-6
        for actual, requested in zip(initial_positions, initial_pose, strict=True)
    ) or any(abs(velocity) > 1e-6 for velocity in initial_velocities):
        raise RuntimeError(
            f"{name}: initial state {initial_positions}, {initial_velocities} "
            f"did not match {initial_pose}"
        )
    target = tuple(
        start + delta for start, delta in zip(initial_pose, target_delta, strict=True)
    )
    steps = math.ceil(DURATION_S / TORQUE_CONTROL_TIMESTEP_S)
    peak_errors = [0.0] * 6
    peak_velocities = [0.0] * 6
    peak_torques = [0.0] * 6
    saturated_steps = [0] * 6
    max_contacts = initial_contacts
    finite_state = True

    for _ in range(steps):
        torques = apply_gravity_compensated_pd(
            model,
            data,
            chains["ur3e"],
            "ur3e",
            target,
            kp,
            kd,
            limits,
        )
        positions, velocities = read_joint_state(model, data, "ur3e")
        state_values = (*positions, *velocities, *torques)
        if not all(math.isfinite(value) for value in state_values):
            finite_state = False
            break
        for index in range(6):
            peak_errors[index] = max(
                peak_errors[index], abs(target[index] - positions[index])
            )
            peak_velocities[index] = max(peak_velocities[index], abs(velocities[index]))
            peak_torques[index] = max(peak_torques[index], abs(torques[index]))
            saturated_steps[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
        mx.step(model, data)
        contacts = int(model.get_contact_query(data).num_contacts)
        max_contacts = max(max_contacts, contacts)
        if contacts != 0:
            raise RuntimeError(f"{name}: collision detected ({contacts} contacts)")

    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    rows = []
    for index, joint_name in enumerate(JOINT_NAMES):
        final_error = target[index] - final_positions[index]
        rows.append(
            {
                "case": name,
                "joint": joint_name,
                "initial_position_rad": initial_pose[index],
                "target_position_rad": target[index],
                "final_position_rad": final_positions[index],
                "final_error_rad": final_error,
                "peak_abs_error_rad": peak_errors[index],
                "peak_abs_velocity_rad_s": peak_velocities[index],
                "final_velocity_rad_s": final_velocities[index],
                "peak_abs_torque_nm": peak_torques[index],
                "torque_limit_nm": limits[index],
                "saturated_steps": saturated_steps[index],
                "max_contacts": max_contacts,
                "finite_state": finite_state,
            }
        )
    return rows


def main() -> None:
    model, data, link_inertias = build_collision_free_model()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    mass_matrix = compute_zero_pose_mass_matrix(model, data, link_inertias)
    inertia_diagonal = tuple(float(value) for value in np.diag(mass_matrix))
    kp, kd, natural_frequency = critical_damping_gains(inertia_diagonal)
    chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))
    limits = load_joint_effort_limits("ur3e")

    all_rows: list[dict[str, float | int | str | bool]] = []
    for name, initial_pose, target_delta in build_cases():
        all_rows.extend(
            run_case(
                model,
                chains,
                limits,
                kp,
                kd,
                name,
                initial_pose,
                target_delta,
            )
        )

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with CSV_PATH.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(all_rows[0]))
        writer.writeheader()
        writer.writerows(all_rows)

    case_summaries: list[tuple[str, float, float, float, int, int, bool]] = []
    for case_name, _, _ in build_cases():
        rows = [row for row in all_rows if row["case"] == case_name]
        final_error = max(abs(float(row["final_error_rad"])) for row in rows)
        peak_velocity = max(float(row["peak_abs_velocity_rad_s"]) for row in rows)
        peak_torque_ratio = max(
            float(row["peak_abs_torque_nm"]) / float(row["torque_limit_nm"])
            for row in rows
        )
        saturation_count = sum(int(row["saturated_steps"]) for row in rows)
        contacts = max(int(row["max_contacts"]) for row in rows)
        finite = all(bool(row["finite_state"]) for row in rows)
        passed = (
            finite
            and contacts == 0
            and saturation_count == 0
            and final_error <= FINAL_ERROR_TOLERANCE_RAD
        )
        case_summaries.append(
            (
                case_name,
                final_error,
                peak_velocity,
                peak_torque_ratio,
                saturation_count,
                contacts,
                passed,
            )
        )

    lines = [
        "# UR3e critical-damping gain validation",
        "",
        "Only UR3e is loaded; all colliders are disabled, no ground/object is present, and contact count is checked every physics step.",
        "Gains are derived from Mii at q=0, Kp_max=200 Nm/rad and zeta=1. The diagonal-inertia approximation is held fixed across the tested postures.",
        f"Common natural frequency: {natural_frequency:.6g} rad/s. Critical-damping formula yields Kd_max={max(kd):.6g} Nm·s/rad.",
        "",
        "| Case | Max final abs error (rad) | Peak joint speed (rad/s) | Peak torque / limit | Saturated joint-steps | Max contacts | Pass* |",
        "|---|---:|---:|---:|---:|---:|:---:|",
    ]
    for summary in case_summaries:
        lines.append(
            f"| {summary[0]} | {summary[1]:.6g} | {summary[2]:.6g} "
            f"| {summary[3]:.4f} | {summary[4]} | {summary[5]} "
            f"| {summary[6]} |"
        )
    lines.extend(
        [
            "",
            "*Pass criterion: finite state, zero contacts, zero torque saturation, and final absolute position error at or below 0.001 rad for every joint.",
            "",
            "| Joint | Mii(q=0) (kg·m²) | Max effort (Nm) | Kp (Nm/rad) | Kd (Nm·s/rad) |",
            "|---|---:|---:|---:|---:|",
        ]
    )
    for index, joint_name in enumerate(JOINT_NAMES):
        lines.append(
            f"| {joint_name} | {inertia_diagonal[index]:.8g} | {limits[index]:.6g} "
            f"| {kp[index]:.8g} | {kd[index]:.8g} |"
        )
    lines.extend(
        [
            "",
            f"Per-case joint metrics: {CSV_PATH.relative_to(ROOT)}.",
        ]
    )
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
