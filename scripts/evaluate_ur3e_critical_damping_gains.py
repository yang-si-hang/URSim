"""Derive inertia-scaled critical-damping gains and evaluate a UR3e step response."""

import csv
import math
from pathlib import Path

import motrixsim as mx
import numpy as np
import yaml

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    configure_torque_actuators,
    load_joint_effort_limits,
    read_joint_state,
)
from scripts.transforms import quaternion_xyzw_to_matrix
from scripts.view_ur_workcell_preview import SCENE_PATH, asset_path, entity_map, mapping

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-23"
REPORT_PATH = OUTPUT_DIR / "ur3e-critical-damped-inertia-gains.md"
CSV_PATH = OUTPUT_DIR / "ur3e-critical-damped-inertia-gains.csv"
MAX_KP_NM_PER_RAD = 200.0
DAMPING_RATIO = 1.0
TARGET_STEP_RAD = 0.01
DURATION_S = 2.0
LINK_BY_JOINT = {
    "shoulder_pan_joint": "shoulder_link",
    "shoulder_lift_joint": "upper_arm_link",
    "elbow_joint": "forearm_link",
    "wrist_1_joint": "wrist_1_link",
    "wrist_2_joint": "wrist_2_link",
    "wrist_3_joint": "wrist_3_link",
}
MovingLinkInertia = tuple[float, np.ndarray, np.ndarray, np.ndarray]


def load_moving_link_inertias(
    robot_world: mx.msd.World,
) -> dict[str, MovingLinkInertia]:
    """Read authored mass, COM, principal frame, and moments from the URDF model."""
    wanted_links = set(LINK_BY_JOINT.values())
    result: dict[str, MovingLinkInertia] = {}
    pending_links = [body.link for body in robot_world.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        pending_links.extend(link.children)
        if link.name not in wanted_links:
            continue
        inertia = link.inertial
        if inertia.mass is None or inertia.pos is None or inertia.diag_inertia is None:
            raise ValueError(f"Missing authored inertia data on {link.name}")
        orientation = (
            np.asarray(inertia.orientation, dtype=np.float64)
            if inertia.orientation is not None
            else np.asarray((0.0, 0.0, 0.0, 1.0), dtype=np.float64)
        )
        result[str(link.name)] = (
            float(inertia.mass),
            np.asarray(inertia.pos, dtype=np.float64),
            orientation,
            np.asarray(inertia.diag_inertia, dtype=np.float64),
        )
    if set(result) != wanted_links:
        raise ValueError(f"Inertial link set mismatch: {sorted(result)}")
    return result


def build_collision_free_model() -> tuple[
    mx.SceneModel, mx.SceneData, dict[str, MovingLinkInertia]
]:
    """Build the zero-pose UR3e with no floor, objects, or enabled colliders."""
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    ur3e_entity = entity_map(scene_config)["ur3e"]
    robot = mx.msd.from_file(str(asset_path(ur3e_entity)))
    link_inertias = load_moving_link_inertias(robot)
    configure_torque_actuators(robot, "ur3e")
    pending_links = [body.link for body in robot.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        link.disable_self_collision = True
        for geom in link.geoms:
            geom.collision_mask = mx.msd.CollisionMask.non_collidable()
        pending_links.extend(link.children)

    world = mx.msd.World()
    world.attach(robot, other_translation=(0.0, 0.0, 0.0), other_prefix="ur3e_")
    model = world.build()
    data = mx.SceneData(model)
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(data, [0.0])
    mx.forward_kinematic(model, data)
    return model, data, link_inertias


def compute_zero_pose_mass_matrix(
    model: mx.SceneModel,
    data: mx.SceneData,
    link_inertias: dict[str, MovingLinkInertia],
) -> np.ndarray:
    """Assemble M(q=0) from link COM and angular Jacobians and link inertias."""
    mass_matrix = np.zeros((6, 6), dtype=np.float64)
    for joint_index, joint_name in enumerate(JOINT_NAMES):
        link_name = LINK_BY_JOINT[joint_name]
        qualified_link = f"ur3e_{link_name}"
        mass, center_of_mass, inertia_orientation, principal_moments = link_inertias[
            link_name
        ]
        link = model.get_link(qualified_link)
        if link is None:
            raise ValueError(f"Missing compiled link {qualified_link}")
        chain = mx.ik.IkChain(
            model,
            end_link=qualified_link,
            start_link="ur3e_base_link",
        )
        jacobian = np.asarray(
            chain.get_end_point_jac(data, center_of_mass), dtype=np.float64
        )
        link_rotation = np.asarray(
            model.get_link_rotation_mats(data, indices=[link.index])[0],
            dtype=np.float64,
        )
        principal_rotation = quaternion_xyzw_to_matrix(inertia_orientation)
        inertia_world = (
            link_rotation
            @ principal_rotation
            @ np.diag(principal_moments)
            @ principal_rotation.T
            @ link_rotation.T
        )
        dof_count = min(jacobian.shape[1], 6)
        jacobian_angular = np.zeros((3, 6), dtype=np.float64)
        jacobian_linear = np.zeros((3, 6), dtype=np.float64)
        jacobian_angular[:, :dof_count] = jacobian[:3, :dof_count]
        jacobian_linear[:, :dof_count] = jacobian[3:, :dof_count]
        mass_matrix += (
            mass * jacobian_linear.T @ jacobian_linear
            + jacobian_angular.T @ inertia_world @ jacobian_angular
        )
    return 0.5 * (mass_matrix + mass_matrix.T)


def critical_damping_gains(
    inertia_diagonal: tuple[float, ...],
    max_kp_nm_per_rad: float = MAX_KP_NM_PER_RAD,
) -> tuple[tuple[float, ...], tuple[float, ...], float]:
    """Scale Kp by Mii and derive Kd with zeta=1 at one common natural frequency."""
    if not math.isfinite(max_kp_nm_per_rad) or max_kp_nm_per_rad <= 0.0:
        raise ValueError("max_kp_nm_per_rad must be a positive finite value")
    maximum_inertia = max(inertia_diagonal)
    kp = tuple(
        max_kp_nm_per_rad * inertia / maximum_inertia for inertia in inertia_diagonal
    )
    kd = tuple(
        2.0 * DAMPING_RATIO * math.sqrt(inertia * proportional)
        for inertia, proportional in zip(inertia_diagonal, kp, strict=True)
    )
    natural_frequency = math.sqrt(max_kp_nm_per_rad / maximum_inertia)
    return kp, kd, natural_frequency


def run_test() -> None:
    model, data, link_inertias = build_collision_free_model()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    initial_contacts = int(model.get_contact_query(data).num_contacts)
    if initial_contacts != 0:
        raise RuntimeError(f"Expected zero initial contacts, got {initial_contacts}")
    mass_matrix = compute_zero_pose_mass_matrix(model, data, link_inertias)
    inertia_diagonal = tuple(float(value) for value in np.diag(mass_matrix))
    kp, kd, natural_frequency = critical_damping_gains(inertia_diagonal)
    limits = load_joint_effort_limits("ur3e")
    chains = build_gravity_compensation_chains(model, robot_ids=("ur3e",))
    initial_positions, _ = read_joint_state(model, data, "ur3e")
    if any(abs(value) > 1e-12 for value in initial_positions):
        raise RuntimeError(f"Expected all-zero initial pose, got {initial_positions}")
    target = list(initial_positions)
    target[1] += TARGET_STEP_RAD

    steps = math.ceil(DURATION_S / TORQUE_CONTROL_TIMESTEP_S)
    peak_error = [0.0] * 6
    peak_velocity = [0.0] * 6
    peak_torque = [0.0] * 6
    saturated_steps = [0] * 6
    max_contacts = initial_contacts
    non_finite = False
    samples: list[dict[str, float]] = []

    for step_index in range(steps):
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
        sample = {"time_s": step_index * TORQUE_CONTROL_TIMESTEP_S}
        for index, joint_name in enumerate(JOINT_NAMES):
            error = target[index] - positions[index]
            peak_error[index] = max(peak_error[index], abs(error))
            peak_velocity[index] = max(peak_velocity[index], abs(velocities[index]))
            peak_torque[index] = max(peak_torque[index], abs(torques[index]))
            saturated_steps[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
            sample[f"target_{joint_name}_rad"] = target[index]
            sample[f"position_{joint_name}_rad"] = positions[index]
            sample[f"error_{joint_name}_rad"] = error
            sample[f"velocity_{joint_name}_rad_s"] = velocities[index]
            sample[f"torque_{joint_name}_nm"] = torques[index]
        samples.append(sample)
        if not all(math.isfinite(value) for value in sample.values()):
            non_finite = True
            break
        mx.step(model, data)
        contacts = int(model.get_contact_query(data).num_contacts)
        max_contacts = max(max_contacts, contacts)
        if contacts != 0:
            raise RuntimeError(f"Collision-free scene generated {contacts} contacts")

    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    final_errors = [target[i] - final_positions[i] for i in range(6)]
    final_sample = {"time_s": DURATION_S}
    for index, joint_name in enumerate(JOINT_NAMES):
        final_sample[f"target_{joint_name}_rad"] = target[index]
        final_sample[f"position_{joint_name}_rad"] = final_positions[index]
        final_sample[f"error_{joint_name}_rad"] = final_errors[index]
        final_sample[f"velocity_{joint_name}_rad_s"] = final_velocities[index]
        final_sample[f"torque_{joint_name}_nm"] = samples[-1][f"torque_{joint_name}_nm"]
    samples.append(final_sample)

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with CSV_PATH.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(samples[0]))
        writer.writeheader()
        writer.writerows(samples)

    lines = [
        "# UR3e inertia-scaled critical-damping PD retest",
        "",
        "Test scene contains only UR3e; all six initial joint positions are zero, no ground or objects are present, and every collider is non-collidable. Contact count remains zero.",
        "At t=0, shoulder-lift target steps +0.01 rad; other joint targets remain zero. Timestep=2 ms, duration=2 s. Gains are derived from the zero-pose joint-space inertia diagonal and zeta=1.",
        f"Maximum Kp: {MAX_KP_NM_PER_RAD:.6g} Nm/rad; corresponding common natural frequency: {natural_frequency:.6g} rad/s; maximum Kd derived from critical damping: {max(kd):.6g} Nm s/rad.",
        f"Initial contacts: {initial_contacts}; maximum contacts: {max_contacts}; non-finite state: {non_finite}.",
        "",
        "| Joint | Mii at q=0 (kg·m²) | max effort (Nm) | Kp (Nm/rad) | Kd (Nm·s/rad) | Final error (rad) | Peak abs error (rad) | Peak speed (rad/s) | Peak torque (Nm) | Saturated steps |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for index, joint_name in enumerate(JOINT_NAMES):
        lines.append(
            f"| {joint_name} | {inertia_diagonal[index]:.8g} | {limits[index]:.6g} "
            f"| {kp[index]:.8g} | {kd[index]:.8g} | {final_errors[index]:.8g} "
            f"| {peak_error[index]:.8g} | {peak_velocity[index]:.8g} "
            f"| {peak_torque[index]:.8g} | {saturated_steps[index]} |"
        )
    lines.extend(
        [
            "",
            "M(q=0) was assembled from each link's mass, COM, principal inertia and COM/angular Jacobians; the MotrixSim joint-inertia-matrix accessor is unavailable in this runtime due to a missing pipeline type. Link inertias are from the UR3e official description; Mii is configuration-dependent and this diagonal scaling ignores off-diagonal coupling.",
            f"Full M(q=0): {np.array2string(mass_matrix, precision=8, separator=', ')}",
            "",
            f"Per-step data: {CSV_PATH.relative_to(ROOT)}",
        ]
    )
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    run_test()
