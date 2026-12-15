"""Validate UR3e wider-range motion and a controlled synthetic contact case."""

import csv
import math
import time
from collections.abc import Sequence
from pathlib import Path
from typing import TypedDict

import motrixsim as mx
import numpy as np
import yaml

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    GravityCompensationChain,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    configure_torque_actuators,
    load_joint_effort_limits,
    load_joint_pd_gains,
    load_joint_velocity_limits,
    read_joint_state,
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
MOTION_CSV_PATH = OUTPUT_DIR / "ur3e-extended-motion.csv"
CONTACT_CSV_PATH = OUTPUT_DIR / "ur3e-controlled-contact.csv"
WORKCELL_CSV_PATH = OUTPUT_DIR / "ur3e-workcell-contact-repeats.csv"
REPORT_PATH = OUTPUT_DIR / "ur3e-extended-motion-contact.md"

Pose = tuple[float, float, float, float, float, float]
POSES: dict[str, Pose] = {
    "zero": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "folded": (0.5, -1.6, 1.6, -1.2, 0.6, 0.2),
    "alternate": (-0.6, -2.0, 1.3, -0.4, -0.8, 1.2),
}


class MotionRow(TypedDict):
    case: str
    start_pose: str
    duration_s: float
    max_target_delta_rad: float
    speed_fraction: float
    peak_tracking_error_rad: float
    final_error_max_rad: float
    peak_speed_rad_s: float
    peak_effort_fraction: float
    saturated_joint_steps: int
    max_contacts: int


def motion_case(
    model: mx.SceneModel,
    chains: Sequence[GravityCompensationChain],
    limits: tuple[float, ...],
    kp: tuple[float, ...],
    kd: tuple[float, ...],
    velocity_limits: tuple[float, ...],
    case_name: str,
    pose_name: str,
    start: Pose,
    delta: Pose,
    *,
    speed_fraction: float = 0.75,
) -> MotionRow:
    data = mx.SceneData(model)
    for joint_name, position in zip(JOINT_NAMES, start, strict=True):
        joint = model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(data, [position])
    mx.forward_kinematic(model, data)

    move_duration = max(
        0.5,
        max(
            1.875 * abs(change) / (velocity * speed_fraction)
            for change, velocity in zip(delta, velocity_limits, strict=True)
        ),
    )
    duration = move_duration + 0.75
    steps = math.ceil(duration / TORQUE_CONTROL_TIMESTEP_S)
    peak_error = 0.0
    peak_speed = 0.0
    peak_effort_fraction = 0.0
    saturated_steps = 0
    max_contacts = 0
    target = tuple(start[i] + delta[i] for i in range(6))

    for step in range(steps):
        time_s = step * TORQUE_CONTROL_TIMESTEP_S
        if time_s < move_duration:
            phase = time_s / move_duration
            blend = 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5
            blend_rate = (
                30.0 * phase**2 - 60.0 * phase**3 + 30.0 * phase**4
            ) / move_duration
        else:
            blend = 1.0
            blend_rate = 0.0
        desired = tuple(start[i] + delta[i] * blend for i in range(6))
        desired_velocity = tuple(change * blend_rate for change in delta)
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
            math.isfinite(value) for value in (*positions, *velocities, *torques)
        ):
            raise RuntimeError(f"Non-finite UR3e state in {case_name}")
        peak_error = max(
            peak_error,
            *(abs(desired[i] - positions[i]) for i in range(6)),
        )
        peak_speed = max(peak_speed, *(abs(value) for value in velocities))
        peak_effort_fraction = max(
            peak_effort_fraction,
            *(abs(torques[i]) / limits[i] for i in range(6)),
        )
        saturated_steps += sum(abs(torques[i]) >= limits[i] - 1e-8 for i in range(6))
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )
        mx.step(model, data)

    positions, _velocities = read_joint_state(model, data, "ur3e")
    return {
        "case": case_name,
        "start_pose": pose_name,
        "duration_s": steps * TORQUE_CONTROL_TIMESTEP_S,
        "max_target_delta_rad": max(abs(value) for value in delta),
        "speed_fraction": speed_fraction,
        "peak_tracking_error_rad": peak_error,
        "final_error_max_rad": max(abs(target[i] - positions[i]) for i in range(6)),
        "peak_speed_rad_s": peak_speed,
        "peak_effort_fraction": peak_effort_fraction,
        "saturated_joint_steps": saturated_steps,
        "max_contacts": max_contacts,
    }


def run_extended_motion() -> list[MotionRow]:
    model, data, link_inertias = build_collision_free_model()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    mass_matrix = compute_zero_pose_mass_matrix(model, data, link_inertias)
    kp, kd, _critical = critical_damping_gains(
        tuple(float(value) for value in mass_matrix.diagonal()), 500.0
    )
    chains_by_robot = build_gravity_compensation_chains(model, robot_ids=("ur3e",))
    chains = chains_by_robot["ur3e"]
    limits = load_joint_effort_limits("ur3e")
    velocity_limits = load_joint_velocity_limits("ur3e")

    results: list[MotionRow] = []
    for pose_name, start in POSES.items():
        for joint_index in range(6):
            delta_values = [0.0] * 6
            delta_values[joint_index] = (
                0.5 if (joint_index + len(results)) % 2 == 0 else -0.5
            )
            results.append(
                motion_case(
                    model,
                    chains,
                    limits,
                    kp,
                    kd,
                    velocity_limits,
                    f"{pose_name}_joint_{JOINT_NAMES[joint_index]}_half_rad",
                    pose_name,
                    start,
                    tuple(delta_values),
                )
            )
        multi_delta: Pose = (0.25, -0.25, 0.25, -0.25, 0.25, -0.25)
        results.append(
            motion_case(
                model,
                chains,
                limits,
                kp,
                kd,
                velocity_limits,
                f"{pose_name}_synchronous_half_rad",
                pose_name,
                start,
                multi_delta,
            )
        )
        large_joint = 1 if pose_name != "alternate" else 2
        large_delta = [0.0] * 6
        large_delta[large_joint] = 1.0 if pose_name != "alternate" else -1.0
        results.append(
            motion_case(
                model,
                chains,
                limits,
                kp,
                kd,
                velocity_limits,
                f"{pose_name}_joint_{JOINT_NAMES[large_joint]}_one_rad",
                pose_name,
                start,
                tuple(large_delta),
            )
        )
    return results


def run_controlled_contact() -> dict[str, float | int | str]:
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    robot = mx.msd.from_file(str(asset_path(entity_map(scene_config)["ur3e"])))
    configure_torque_actuators(robot, "ur3e")
    pending_links = [body.link for body in robot.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        link.disable_self_collision = True
        pending_links.extend(link.children)

    world = mx.msd.World()
    world.attach(robot, other_translation=(0.0, 0.0, 0.5), other_prefix="ur3e_")
    preview_model = world.build()
    preview_data = mx.SceneData(preview_model)
    for joint_index, joint_name in enumerate(JOINT_NAMES):
        joint = preview_model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(preview_data, [0.4 if joint_index == 0 else 0.0])
    mx.forward_kinematic(preview_model, preview_data)
    tool_link = preview_model.get_link("ur3e_tool0")
    if tool_link is None:
        raise ValueError("UR3e model has no tool0 link")
    target_position = np.asarray(
        tool_link.get_position(preview_data),
        dtype=np.float64,
    )
    for joint_name in JOINT_NAMES:
        joint = preview_model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(preview_data, [0.0])
    mx.forward_kinematic(preview_model, preview_data)
    start_position = np.asarray(
        tool_link.get_position(preview_data),
        dtype=np.float64,
    )
    direction = target_position - start_position
    direction /= np.linalg.norm(direction)

    obstacle = mx.msd.Geometry()
    obstacle.name = "controlled_contact_sphere"
    obstacle.shape = mx.msd.ShapeType.Sphere
    obstacle.size = [0.05, 0.0, 0.0]
    obstacle.position = (target_position + 0.04 * direction).tolist()
    world.hierarchy.geoms.append(obstacle)

    model = world.build()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    model.reports.contact_forces = True
    data = mx.SceneData(model)
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(data, [0.0])
    mx.forward_kinematic(model, data)
    initial_contacts = int(model.get_contact_query(data).num_contacts)
    if initial_contacts != 0:
        raise RuntimeError(
            f"Controlled contact scene starts with {initial_contacts} contacts"
        )

    chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))["ur3e"]
    limits = load_joint_effort_limits("ur3e")
    kp, kd = load_joint_pd_gains("ur3e")
    phases = (
        ("approach", 0.75, 0.4),
        ("hold", 0.5, 0.4),
        ("retract", 0.75, 0.0),
        ("settle", 0.75, 0.0),
    )
    phase_max_contacts: dict[str, int] = {}
    phase_contact_steps: dict[str, int] = {}
    first_contact_step: int | None = None
    last_contact_step: int | None = None
    total_steps = 0
    peak_tracking_error = 0.0
    peak_speed = 0.0
    peak_effort_fraction = 0.0
    saturated_joint_steps = 0
    peak_link_force = 0.0
    peak_link_moment = 0.0
    for phase_name, phase_duration, target_pan in phases:
        steps = round(phase_duration / TORQUE_CONTROL_TIMESTEP_S)
        phase_max_contacts[phase_name] = 0
        phase_contact_steps[phase_name] = 0
        for step in range(steps):
            local_time = step * TORQUE_CONTROL_TIMESTEP_S
            if phase_name == "approach":
                raw_phase = local_time / phase_duration
                raw_phase_rate = 1.0 / phase_duration
            elif phase_name == "retract":
                raw_phase = 1.0 - local_time / phase_duration
                raw_phase_rate = -1.0 / phase_duration
            else:
                raw_phase = 1.0 if target_pan > 0.0 else 0.0
                raw_phase_rate = 0.0
            raw_phase = min(1.0, max(0.0, raw_phase))
            blend_rate = (
                30.0 * raw_phase**2 - 60.0 * raw_phase**3 + 30.0 * raw_phase**4
            ) * raw_phase_rate
            blend = 10.0 * raw_phase**3 - 15.0 * raw_phase**4 + 6.0 * raw_phase**5
            target = (0.4 * blend, 0.0, 0.0, 0.0, 0.0, 0.0)
            torques = apply_gravity_compensated_pd(
                model,
                data,
                chains,
                "ur3e",
                target,
                kp,
                kd,
                limits,
                desired_velocity_rad_s=(0.4 * blend_rate, 0.0, 0.0, 0.0, 0.0, 0.0),
            )
            positions, velocities = read_joint_state(model, data, "ur3e")
            if not all(
                math.isfinite(value) for value in (*positions, *velocities, *torques)
            ):
                raise RuntimeError(
                    f"Non-finite state during controlled contact {phase_name}"
                )
            peak_tracking_error = max(
                peak_tracking_error,
                *(abs(target[index] - positions[index]) for index in range(6)),
            )
            peak_speed = max(peak_speed, *(abs(value) for value in velocities))
            peak_effort_fraction = max(
                peak_effort_fraction,
                *(abs(torques[index]) / limits[index] for index in range(6)),
            )
            saturated_joint_steps += sum(
                abs(torques[index]) >= limits[index] - 1e-8 for index in range(6)
            )
            mx.step(model, data)
            contacts = int(model.get_contact_query(data).num_contacts)
            phase_max_contacts[phase_name] = max(
                phase_max_contacts[phase_name], contacts
            )
            phase_contact_steps[phase_name] += int(contacts > 0)
            if contacts > 0 and first_contact_step is None:
                first_contact_step = total_steps
            if contacts > 0:
                last_contact_step = total_steps
            contact_wrenches = model.get_link_net_contact_forces(data)
            for wrench in contact_wrenches:
                force_norm = math.sqrt(sum(float(value) ** 2 for value in wrench[:3]))
                moment_norm = math.sqrt(sum(float(value) ** 2 for value in wrench[3:]))
                peak_link_force = max(peak_link_force, force_norm)
                peak_link_moment = max(peak_link_moment, moment_norm)
            total_steps += 1

    positions, velocities = read_joint_state(model, data, "ur3e")
    final_error = max(abs(positions[index]) for index in range(6))
    return {
        "case": "synthetic_static_sphere_pan_approach_hold_retract",
        "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
        "duration_s": total_steps * TORQUE_CONTROL_TIMESTEP_S,
        "sphere_radius_m": 0.05,
        "initial_contacts": initial_contacts,
        "max_contacts": max(phase_max_contacts.values()),
        "approach_max_contacts": phase_max_contacts["approach"],
        "hold_max_contacts": phase_max_contacts["hold"],
        "retract_max_contacts": phase_max_contacts["retract"],
        "settle_max_contacts": phase_max_contacts["settle"],
        "approach_contact_steps": phase_contact_steps["approach"],
        "hold_contact_steps": phase_contact_steps["hold"],
        "retract_contact_steps": phase_contact_steps["retract"],
        "settle_contact_steps": phase_contact_steps["settle"],
        "first_contact_step": -1 if first_contact_step is None else first_contact_step,
        "last_contact_step": -1 if last_contact_step is None else last_contact_step,
        "peak_tracking_error_rad": peak_tracking_error,
        "final_error_max_rad": final_error,
        "final_speed_max_rad_s": max(abs(value) for value in velocities),
        "peak_effort_fraction": peak_effort_fraction,
        "saturated_joint_steps": saturated_joint_steps,
        "peak_link_net_force_n": peak_link_force,
        "peak_link_net_moment_nm": peak_link_moment,
    }


def run_workcell_contact_repeats(
    cycle_count: int = 20,
) -> dict[str, float | int | str]:
    """Run 500 Hz UR3e shoulder-lift contact entry/exit cycles in workcell."""
    if cycle_count < 1:
        raise ValueError("cycle_count must be positive")
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    model.reports.contact_forces = True
    chains = build_gravity_compensation_chains(model)
    ur3e_limits = load_joint_effort_limits("ur3e")
    ur10e_limits = load_joint_effort_limits("ur10e")
    ur3e_kp, ur3e_kd = load_joint_pd_gains("ur3e")
    ur3e_initial = read_joint_state(model, data, "ur3e")[0]
    ur10e_initial = read_joint_state(model, data, "ur10e")[0]
    ur3e_target = list(ur3e_initial)
    ur3e_target[1] += 0.01
    steps_per_half_cycle = round(0.5 / TORQUE_CONTROL_TIMESTEP_S)
    total_steps = steps_per_half_cycle * cycle_count * 2
    initial_contacts = int(model.get_contact_query(data).num_contacts)
    max_contacts = initial_contacts
    peak_tracking_error = 0.0
    peak_speed = 0.0
    peak_effort_fraction = 0.0
    saturated_joint_steps = 0
    peak_link_force = 0.0
    peak_link_moment = 0.0
    active_contact_links: set[str] = set()
    start_time = time.perf_counter()

    for step in range(total_steps):
        phase_index = step // steps_per_half_cycle
        target = ur3e_target if phase_index % 2 == 0 else ur3e_initial
        ur3e_torques = apply_gravity_compensated_pd(
            model,
            data,
            chains["ur3e"],
            "ur3e",
            target,
            ur3e_kp,
            ur3e_kd,
            ur3e_limits,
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
        ur3e_positions, ur3e_velocities = read_joint_state(model, data, "ur3e")
        ur10e_positions, ur10e_velocities = read_joint_state(model, data, "ur10e")
        if not all(
            math.isfinite(value)
            for value in (
                *ur3e_positions,
                *ur3e_velocities,
                *ur3e_torques,
                *ur10e_positions,
                *ur10e_velocities,
                *ur10e_torques,
            )
        ):
            raise RuntimeError(f"Non-finite state during workcell repeat step {step}")
        peak_tracking_error = max(
            peak_tracking_error,
            *(abs(target[index] - ur3e_positions[index]) for index in range(6)),
        )
        peak_speed = max(
            peak_speed,
            *(abs(value) for value in (*ur3e_velocities, *ur10e_velocities)),
        )
        peak_effort_fraction = max(
            peak_effort_fraction,
            *(abs(ur3e_torques[i]) / ur3e_limits[i] for i in range(6)),
            *(abs(ur10e_torques[i]) / ur10e_limits[i] for i in range(6)),
        )
        saturated_joint_steps += sum(
            abs(ur3e_torques[i]) >= ur3e_limits[i] - 1e-8 for i in range(6)
        )
        saturated_joint_steps += sum(
            abs(ur10e_torques[i]) >= ur10e_limits[i] - 1e-8 for i in range(6)
        )
        mx.step(model, data)
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )
        for link, wrench in zip(
            model.links, model.get_link_net_contact_forces(data), strict=True
        ):
            force_norm = math.sqrt(sum(float(value) ** 2 for value in wrench[:3]))
            moment_norm = math.sqrt(sum(float(value) ** 2 for value in wrench[3:]))
            peak_link_force = max(peak_link_force, force_norm)
            peak_link_moment = max(peak_link_moment, moment_norm)
            if force_norm > 1e-5:
                active_contact_links.add(str(link.name))

    wall_time_s = time.perf_counter() - start_time
    ur3e_final, ur3e_final_velocity = read_joint_state(model, data, "ur3e")
    _ur10e_final, ur10e_final_velocity = read_joint_state(model, data, "ur10e")
    return {
        "case": "workcell_ur3e_shoulder_lift_repeated_steps",
        "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
        "duration_s": total_steps * TORQUE_CONTROL_TIMESTEP_S,
        "cycles": cycle_count,
        "initial_contacts": initial_contacts,
        "max_contacts": max_contacts,
        "peak_tracking_error_rad": peak_tracking_error,
        "final_error_max_rad": max(
            abs(ur3e_initial[i] - ur3e_final[i]) for i in range(6)
        ),
        "final_speed_max_rad_s": max(
            abs(value) for value in (*ur3e_final_velocity, *ur10e_final_velocity)
        ),
        "peak_effort_fraction": peak_effort_fraction,
        "saturated_joint_steps": saturated_joint_steps,
        "peak_link_net_force_n": peak_link_force,
        "peak_link_net_moment_nm": peak_link_moment,
        "active_contact_links": ";".join(sorted(active_contact_links)),
        "wall_time_s": wall_time_s,
        "real_time_factor": total_steps * TORQUE_CONTROL_TIMESTEP_S / wall_time_s,
    }


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    motion_rows = run_extended_motion()
    contact_row = run_controlled_contact()
    workcell_row = run_workcell_contact_repeats()
    with MOTION_CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(MotionRow.__annotations__))
        writer.writeheader()
        writer.writerows(motion_rows)
    with CONTACT_CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(contact_row))
        writer.writeheader()
        writer.writerow(contact_row)
    with WORKCELL_CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(workcell_row))
        writer.writeheader()
        writer.writerow(workcell_row)

    lines = [
        "# UR3e extended-range motion and controlled contact validation",
        "",
        "Motion tests use the current UR3e default gains, 2 ms physics steps, and an isolated collision-free model. Three starting postures were evaluated with individual ±0.5 rad joint moves, synchronous ±0.25 rad moves, and one ±1.0 rad single-joint move per posture. A separate collision-enabled model with self-collision disabled uses a fixed 5 cm radius synthetic sphere placed along the UR3e tool0 shoulder-pan path. The controller approaches +0.4 rad, holds, retracts, and settles; the scene starts with zero contacts.",
        "",
        "## Motion results",
        "",
        f"{len(motion_rows)} trajectory cases. Peak final error: {max(row['final_error_max_rad'] for row in motion_rows):.6g} rad. Peak tracking error: {max(row['peak_tracking_error_rad'] for row in motion_rows):.6g} rad. Peak effort fraction: {max(row['peak_effort_fraction'] for row in motion_rows):.4f}. Saturated joint-steps: {sum(row['saturated_joint_steps'] for row in motion_rows)}. Maximum contacts: {max(row['max_contacts'] for row in motion_rows)}.",
        "",
        f"Per-case data: `{MOTION_CSV_PATH.relative_to(ROOT)}`.",
        "",
        "## Controlled synthetic contact",
        "",
        f"Initial contacts: {contact_row['initial_contacts']}; maximum contacts: {contact_row['max_contacts']}; phase contact steps (approach/hold/retract/settle): {contact_row['approach_contact_steps']}/{contact_row['hold_contact_steps']}/{contact_row['retract_contact_steps']}/{contact_row['settle_contact_steps']}. Peak tracking error: {contact_row['peak_tracking_error_rad']:.6g} rad; final error: {contact_row['final_error_max_rad']:.6g} rad; peak effort fraction: {contact_row['peak_effort_fraction']:.4f}; saturated joint-steps: {contact_row['saturated_joint_steps']}; peak link net force/moment: {contact_row['peak_link_net_force_n']:.3f} N / {contact_row['peak_link_net_moment_nm']:.3f} N·m.",
        "",
        "The obstacle is a synthetic static primitive and the robot is elevated without a floor. This is a qualitative solver stability test only; its material and geometry are not a proxy for any laboratory object or tool. Contact reporting is based on aggregate contact count and link net wrench, without per-contact force decomposition.",
        "",
        f"Per-case contact data: `{CONTACT_CSV_PATH.relative_to(ROOT)}`.",
        "",
        "## Repeated workcell contact motion",
        "",
        f"{workcell_row['cycles']} alternating UR3e shoulder-lift `+0.01 rad`/return cycles ran in the full workcell at 500 Hz while UR10e held gravity compensation. Initial/max contact counts: {workcell_row['initial_contacts']}/{workcell_row['max_contacts']}. Peak tracking error: {workcell_row['peak_tracking_error_rad']:.6g} rad; final error: {workcell_row['final_error_max_rad']:.6g} rad; peak effort fraction: {workcell_row['peak_effort_fraction']:.4f}; saturated joint-steps: {workcell_row['saturated_joint_steps']}. Peak link net force/moment: {workcell_row['peak_link_net_force_n']:.3f} N / {workcell_row['peak_link_net_moment_nm']:.3f} N·m. Active links: `{workcell_row['active_contact_links'] or 'none'}`. Instrumented local real-time factor: {workcell_row['real_time_factor']:.3f}.",
        "",
        f"Repeated workcell data: `{WORKCELL_CSV_PATH.relative_to(ROOT)}`.",
    ]
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
