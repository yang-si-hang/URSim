"""Run remaining isolated stability, zero-feedback, and workcell contact checks."""

import csv
import math
import time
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
    set_joint_torques,
)
from scripts.evaluate_ur3e_critical_damping_gains import (
    build_collision_free_model,
    compute_zero_pose_mass_matrix,
    critical_damping_gains,
)
from scripts.view_ur_workcell_preview import (
    SCENE_PATH,
    asset_path,
    build_workcell,
    entity_map,
    mapping,
)

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-24"
CSV_PATH = OUTPUT_DIR / "ur-torque-remaining-validation.csv"
REPORT_PATH = OUTPUT_DIR / "ur-torque-remaining-validation.md"


def isolated_model(
    timestep_s: float,
) -> tuple[mx.SceneModel, mx.SceneData, tuple[float, ...], tuple[float, ...]]:
    model, data, inertias = build_collision_free_model()
    model.options.timestep = timestep_s
    matrix = compute_zero_pose_mass_matrix(model, data, inertias)
    kp, kd, _ = critical_damping_gains(
        tuple(float(v) for v in matrix.diagonal()), 500.0
    )
    return model, data, kp, kd


def run_isolated(timestep_s: float, duration_s: float) -> dict[str, float | int | str]:
    model, data, kp, kd = isolated_model(timestep_s)
    chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))
    limits = load_joint_effort_limits("ur3e")
    target = (0.0, 0.01, 0.0, 0.0, 0.0, 0.0)
    steps = math.ceil(duration_s / timestep_s)
    peak_error = [0.0] * 6
    peak_torque = [0.0] * 6
    saturated = [0] * 6
    max_contacts = 0
    for _ in range(steps):
        torques = apply_gravity_compensated_pd(
            model, data, chains["ur3e"], "ur3e", target, kp, kd, limits
        )
        positions, velocities = read_joint_state(model, data, "ur3e")
        for index in range(6):
            peak_error[index] = max(
                peak_error[index], abs(target[index] - positions[index])
            )
            peak_torque[index] = max(peak_torque[index], abs(torques[index]))
            saturated[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
        if not all(
            math.isfinite(value) for value in (*positions, *velocities, *torques)
        ):
            raise RuntimeError(f"Non-finite UR3e state at timestep {timestep_s}")
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )
        mx.step(model, data)
    positions, velocities = read_joint_state(model, data, "ur3e")
    return {
        "case": "ur3e_static_step",
        "timestep_s": timestep_s,
        "duration_s": steps * timestep_s,
        "steps": steps,
        "max_final_error_rad": max(abs(target[i] - positions[i]) for i in range(6)),
        "max_peak_error_rad": max(peak_error),
        "max_final_speed_rad_s": max(abs(value) for value in velocities),
        "max_peak_effort_fraction": max(peak_torque[i] / limits[i] for i in range(6)),
        "saturated_joint_steps": sum(saturated),
        "max_contacts": max_contacts,
    }


def run_zero_torque() -> list[dict[str, float | int | str]]:
    rows: list[dict[str, float | int | str]] = []
    for mode in ("zero_motor", "gravity_only"):
        model, data, _kp, _kd = isolated_model(TORQUE_CONTROL_TIMESTEP_S)
        chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))
        limits = load_joint_effort_limits("ur3e")
        initial = read_joint_state(model, data, "ur3e")[0]
        peak_effort = [0.0] * 6
        for _ in range(round(2.0 / TORQUE_CONTROL_TIMESTEP_S)):
            if mode == "zero_motor":
                torques = set_joint_torques(model, data, "ur3e", (0.0,) * 6, limits)
            else:
                torques = apply_gravity_compensated_pd(
                    model,
                    data,
                    chains["ur3e"],
                    "ur3e",
                    initial,
                    (0.0,) * 6,
                    (0.0,) * 6,
                    limits,
                )
            for index, torque in enumerate(torques):
                peak_effort[index] = max(peak_effort[index], abs(torque))
            mx.step(model, data)
        positions, velocities = read_joint_state(model, data, "ur3e")
        rows.append(
            {
                "case": mode,
                "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
                "duration_s": 2.0,
                "steps": round(2.0 / TORQUE_CONTROL_TIMESTEP_S),
                "max_final_error_rad": max(
                    abs(positions[i] - initial[i]) for i in range(6)
                ),
                "max_peak_error_rad": 0.0,
                "max_final_speed_rad_s": max(abs(value) for value in velocities),
                "max_peak_effort_fraction": max(
                    peak_effort[index] / limits[index] for index in range(6)
                ),
                "saturated_joint_steps": 0,
                "max_contacts": int(model.get_contact_query(data).num_contacts),
            }
        )
    return rows


def run_workcell_contact() -> dict[str, float | int | str]:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    model.reports.contact_forces = True
    chains = build_gravity_compensation_chains(model)
    ur3e_limits = load_joint_effort_limits("ur3e")
    ur10e_limits = load_joint_effort_limits("ur10e")
    kp, kd = load_joint_pd_gains("ur3e")
    initial = read_joint_state(model, data, "ur3e")[0]
    ur10e_initial = read_joint_state(model, data, "ur10e")[0]
    target = list(initial)
    target[1] += 0.01
    initial_contacts = int(model.get_contact_query(data).num_contacts)
    max_contacts = initial_contacts
    peak_error = [0.0] * 6
    peak_torque = [0.0] * 6
    ur10e_peak_torque = [0.0] * 6
    saturated = [0] * 6
    ur10e_saturated = [0] * 6
    peak_link_contact_force_n = 0.0
    peak_link_contact_moment_nm = 0.0
    links_with_reported_contact_force: set[str] = set()
    start_time = time.perf_counter()
    for _ in range(round(2.0 / TORQUE_CONTROL_TIMESTEP_S)):
        torques = apply_gravity_compensated_pd(
            model, data, chains["ur3e"], "ur3e", target, kp, kd, ur3e_limits
        )
        ur10e_torques = apply_gravity_compensated_pd(
            model,
            data,
            chains["ur10e"],
            "ur10e",
            ur10e_initial,
            (0.0,) * 6,
            (0.0,) * 6,
            ur10e_limits,
        )
        positions, velocities = read_joint_state(model, data, "ur3e")
        ur10e_positions, ur10e_velocities = read_joint_state(model, data, "ur10e")
        for index in range(6):
            peak_error[index] = max(
                peak_error[index], abs(target[index] - positions[index])
            )
            peak_torque[index] = max(peak_torque[index], abs(torques[index]))
            ur10e_peak_torque[index] = max(
                ur10e_peak_torque[index], abs(ur10e_torques[index])
            )
            saturated[index] += int(abs(torques[index]) >= ur3e_limits[index] - 1e-8)
            ur10e_saturated[index] += int(
                abs(ur10e_torques[index]) >= ur10e_limits[index] - 1e-8
            )
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )
        contact_wrenches = model.get_link_net_contact_forces(data)
        for link, wrench in zip(model.links, contact_wrenches, strict=True):
            force_norm = math.sqrt(sum(float(value) ** 2 for value in wrench[:3]))
            moment_norm = math.sqrt(sum(float(value) ** 2 for value in wrench[3:]))
            peak_link_contact_force_n = max(peak_link_contact_force_n, force_norm)
            peak_link_contact_moment_nm = max(peak_link_contact_moment_nm, moment_norm)
            if force_norm > 1e-5:
                links_with_reported_contact_force.add(str(link.name))
        if not all(
            math.isfinite(value)
            for value in (
                *positions,
                *velocities,
                *torques,
                *ur10e_positions,
                *ur10e_velocities,
                *ur10e_torques,
            )
        ):
            raise RuntimeError("Non-finite state in workcell contact test")
        mx.step(model, data)
    wall_time_s = time.perf_counter() - start_time
    positions, velocities = read_joint_state(model, data, "ur3e")
    return {
        "case": "workcell_existing_contact_step",
        "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
        "duration_s": 2.0,
        "steps": round(2.0 / TORQUE_CONTROL_TIMESTEP_S),
        "initial_contacts": initial_contacts,
        "max_contacts": max_contacts,
        "max_final_error_rad": max(abs(target[i] - positions[i]) for i in range(6)),
        "max_peak_error_rad": max(peak_error),
        "max_final_speed_rad_s": max(abs(value) for value in velocities),
        "max_peak_effort_fraction": max(
            max(
                peak_torque[i] / ur3e_limits[i],
                ur10e_peak_torque[i] / ur10e_limits[i],
            )
            for i in range(6)
        ),
        "saturated_joint_steps": sum(saturated),
        "ur10e_saturated_joint_steps": sum(ur10e_saturated),
        "wall_time_s": wall_time_s,
        "real_time_factor": 2.0 / wall_time_s,
        "peak_link_contact_force_n": peak_link_contact_force_n,
        "peak_link_contact_moment_nm": peak_link_contact_moment_nm,
        "links_with_reported_contact_force": ";".join(
            sorted(links_with_reported_contact_force)
        ),
    }


def run_ur10e_mapping() -> list[dict[str, float | int | str | bool]]:
    """Check positive target direction for every isolated UR10e joint."""
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    robot = mx.msd.from_file(str(asset_path(entity_map(scene_config)["ur10e"])))
    configure_torque_actuators(robot, "ur10e")
    pending_links = [body.link for body in robot.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        link.disable_self_collision = True
        for geom in link.geoms:
            geom.collision_mask = mx.msd.CollisionMask.non_collidable()
        pending_links.extend(link.children)
    world = mx.msd.World()
    world.attach(robot, other_translation=(0.0, 0.0, 0.0), other_prefix="ur10e_")
    model = world.build()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model, robot_ids=("ur10e",))
    limits = load_joint_effort_limits("ur10e")
    kp, kd = load_joint_pd_gains("ur10e")
    rows: list[dict[str, float | int | str | bool]] = []
    for target_index, joint_name in enumerate(JOINT_NAMES):
        data = mx.SceneData(model)
        target = [0.0] * 6
        target[target_index] = 0.01
        for name in JOINT_NAMES:
            joint = model.get_joint(f"ur10e_{name}")
            if joint is None:
                raise ValueError(f"Missing UR10e joint {name}")
            joint.set_dof_pos(data, [0.0])
        mx.forward_kinematic(model, data)
        peak_torque = [0.0] * 6
        peak_error = [0.0] * 6
        saturated = [0] * 6
        for _ in range(round(2.0 / TORQUE_CONTROL_TIMESTEP_S)):
            torques = apply_gravity_compensated_pd(
                model, data, chains["ur10e"], "ur10e", target, kp, kd, limits
            )
            positions, _velocities = read_joint_state(model, data, "ur10e")
            for index in range(6):
                peak_torque[index] = max(peak_torque[index], abs(torques[index]))
                peak_error[index] = max(
                    peak_error[index], abs(target[index] - positions[index])
                )
                saturated[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
            mx.step(model, data)
        positions, velocities = read_joint_state(model, data, "ur10e")
        rows.append(
            {
                "case": "ur10e_positive_joint_step",
                "joint": joint_name,
                "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
                "duration_s": 2.0,
                "target_rad": 0.01,
                "final_position_rad": positions[target_index],
                "direction_correct": positions[target_index] > 0.0,
                "max_final_error_rad": abs(0.01 - positions[target_index]),
                "max_peak_error_rad": max(peak_error),
                "max_final_speed_rad_s": max(abs(value) for value in velocities),
                "max_peak_effort_fraction": max(
                    peak_torque[i] / limits[i] for i in range(6)
                ),
                "saturated_joint_steps": sum(saturated),
                "max_contacts": int(model.get_contact_query(data).num_contacts),
            }
        )
    return rows


def main() -> None:
    rows = [
        run_isolated(0.001, 2.0),
        run_isolated(0.002, 20.0),
        run_isolated(0.004, 2.0),
        *run_zero_torque(),
        run_workcell_contact(),
        *run_ur10e_mapping(),
    ]
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    lines = [
        "# Remaining UR torque-control validation",
        "",
        "UR3e static shoulder-lift +0.01 rad was run at 1, 2, and 4 ms; the 2 ms case ran for 20 s. Zero motor torque and gravity-only (zero Kp/Kd) behavior were compared for 2 s from q=0. The current workcell ran a 2 s UR3e shoulder-lift +0.01 rad hold at 500 Hz with its existing initial contacts; unselected UR10e was held with gravity compensation during this run.",
        "",
        "| Case | dt (s) | Duration (s) | Final error max (rad) | Peak error max (rad) | Final speed max (rad/s) | Peak effort fraction | Saturated steps | Contacts |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        lines.append(
            f"| {row['case']} | {row['timestep_s']:.3f} | {row['duration_s']:.1f} | {row['max_final_error_rad']:.6g} | {row['max_peak_error_rad']:.6g} | {row['max_final_speed_rad_s']:.6g} | {row['max_peak_effort_fraction']:.4f} | {row['saturated_joint_steps']} | {row.get('max_contacts', row.get('initial_contacts', 'n/a'))} |"
        )
    contact_row = next(
        row for row in rows if row["case"] == "workcell_existing_contact_step"
    )
    mapping_rows = [row for row in rows if row["case"] == "ur10e_positive_joint_step"]
    lines.extend(
        [
            "",
            f"With link contact force reporting enabled, peak net link force was {contact_row['peak_link_contact_force_n']:.3f} N and peak net moment was {contact_row['peak_link_contact_moment_nm']:.3f} N·m. Reported links: `{contact_row['links_with_reported_contact_force'] or 'none'}`. These readings aggregate force and moment over each link.",
            f"The 2 s 500 Hz workcell contact case took {contact_row['wall_time_s']:.3f} wall seconds (real-time factor {contact_row['real_time_factor']:.3f}) on this host; it is a local run observation, not a performance guarantee.",
            f"UR3e and UR10e saturated joint-steps: {contact_row['saturated_joint_steps']} and {contact_row['ur10e_saturated_joint_steps']}.",
            f"Isolated UR10e positive 0.01 rad targets moved all six named joints in the positive direction: {all(bool(row['direction_correct']) for row in mapping_rows)}. All six rows are included in the CSV.",
            "",
            "No controlled tool/workpiece contact force claim is made: the scene lacks confirmed tool/workpiece contact parameters and a measured force reference. This run checks only response in the existing workcell contact state.",
            "",
            f"Detailed rows: `{CSV_PATH.relative_to(ROOT)}`.",
        ]
    )
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
