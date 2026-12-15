"""Exercise critical-damping UR3e gains across speed, contact, and payload cases."""

import csv
import math
from pathlib import Path

import motrixsim as mx
import numpy as np
import yaml

from scripts.control_ur10e import (
    JOINT_NAMES,
    ROBOT_IDS,
    TORQUE_CONTROL_TIMESTEP_S,
    GravityCompensationChain,
    RobotId,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    configure_torque_actuators,
    load_joint_effort_limits,
    load_joint_velocity_limits,
    read_joint_state,
)
from scripts.evaluate_ur3e_critical_damping_gains import (
    MAX_KP_NM_PER_RAD,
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
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-23"
REPORT_PATH = OUTPUT_DIR / "ur3e-critical-damped-operating-range.md"
CSV_PATH = OUTPUT_DIR / "ur3e-critical-damped-operating-range.csv"
TRAJECTORY_DELTA_RAD = 0.1
SETTLE_TIME_S = 0.5
CONTACT_STEP_RAD = 0.01
PAYLOAD_SIDE_M = 0.1
PAYLOAD_COM_OFFSET_M = 0.08
PAYLOAD_MASSES_KG = (0.5, 1.0)
DURATION_S = 2.0


def build_payload_scene(payload_mass_kg: float) -> mx.SceneModel:
    """Build a collider-free UR3e with a synthetic inertial payload on tool0."""
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    ur3e_entity = entity_map(scene_config)["ur3e"]
    robot = mx.msd.from_file(str(asset_path(ur3e_entity)))
    if payload_mass_kg > 0.0:
        pending_links = [body.link for body in robot.hierarchy.bodies]
        tool_link: mx.msd.Link | None = None
        while pending_links:
            link = pending_links.pop()
            pending_links.extend(link.children)
            if link.name == "tool0":
                tool_link = link
                break
        if tool_link is None:
            raise ValueError("UR3e source asset has no tool0 link")
        tool_link.inertial.mass = payload_mass_kg
        tool_link.inertial.pos = np.asarray(
            (0.0, 0.0, PAYLOAD_COM_OFFSET_M), dtype=np.float32
        )
        tool_link.inertial.orientation = np.asarray(
            (0.0, 0.0, 0.0, 1.0), dtype=np.float32
        )
        tool_link.inertial.diag_inertia = np.full(
            3, payload_mass_kg * PAYLOAD_SIDE_M**2 / 6.0, dtype=np.float32
        )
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
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    data = mx.SceneData(model)
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(data, [0.0])
    mx.forward_kinematic(model, data)
    if int(model.get_contact_query(data).num_contacts) != 0:
        raise RuntimeError("Payload scene has initial contacts")
    return model


def make_gains(
    model: mx.SceneModel,
    data: mx.SceneData,
    link_inertias: dict[str, tuple[float, np.ndarray, np.ndarray, np.ndarray]],
    max_kp_nm_per_rad: float = MAX_KP_NM_PER_RAD,
) -> tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"ur3e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR3e joint {joint_name}")
        joint.set_dof_pos(data, [0.0])
    mx.forward_kinematic(model, data)
    matrix = compute_zero_pose_mass_matrix(model, data, link_inertias)
    diagonal = tuple(float(value) for value in np.diag(matrix))
    kp, kd, _ = critical_damping_gains(diagonal, max_kp_nm_per_rad)
    return diagonal, kp, kd


def run_trajectory_case(
    model: mx.SceneModel,
    chains: dict[RobotId, tuple[GravityCompensationChain, ...]],
    limits: tuple[float, ...],
    kp: tuple[float, ...],
    kd: tuple[float, ...],
    case_name: str,
    joint_index: int,
    speed_fraction: float,
    payload_mass_kg: float,
    delta_rad: float = TRAJECTORY_DELTA_RAD,
    settle_time_s: float = SETTLE_TIME_S,
) -> list[dict[str, float | int | str | bool]]:
    data = mx.SceneData(model)
    initial = [0.0] * 6
    target = list(initial)
    target[joint_index] += delta_rad
    speed_limits = load_joint_velocity_limits("ur3e")
    move_duration_s = 1.875 * delta_rad / (speed_limits[joint_index] * speed_fraction)
    step_count = math.ceil(
        (move_duration_s + settle_time_s) / TORQUE_CONTROL_TIMESTEP_S
    )
    peak_error = [0.0] * 6
    peak_velocity = [0.0] * 6
    peak_torque = [0.0] * 6
    saturated_steps = [0] * 6
    max_contacts = 0

    for index, joint_name in enumerate(JOINT_NAMES):
        joint = model.get_joint(f"ur3e_{joint_name}")
        joint.set_dof_pos(data, [initial[index]])
    mx.forward_kinematic(model, data)

    for step_index in range(step_count):
        time_s = step_index * TORQUE_CONTROL_TIMESTEP_S
        if time_s < move_duration_s:
            phase = time_s / move_duration_s
            blend = 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5
            blend_rate = (
                30.0 * phase**2 - 60.0 * phase**3 + 30.0 * phase**4
            ) / move_duration_s
            desired = [
                start + delta * blend
                for start, delta in zip(
                    initial, (target[i] - initial[i] for i in range(6)), strict=True
                )
            ]
            desired_velocity = [
                0.0 if index != joint_index else delta_rad * blend_rate
                for index in range(6)
            ]
        else:
            desired = target
            desired_velocity = [0.0] * 6
        torques = apply_gravity_compensated_pd(
            model,
            data,
            chains["ur3e"],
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
            raise RuntimeError(f"Non-finite state or torque in {case_name}")
        for index in range(6):
            peak_error[index] = max(
                peak_error[index], abs(desired[index] - positions[index])
            )
            peak_velocity[index] = max(peak_velocity[index], abs(velocities[index]))
            peak_torque[index] = max(peak_torque[index], abs(torques[index]))
            saturated_steps[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
        mx.step(model, data)
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )
        if max_contacts:
            raise RuntimeError(f"Unexpected contact in collision-free case {case_name}")

    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    return [
        {
            "case": case_name,
            "payload_mass_kg": payload_mass_kg,
            "joint": JOINT_NAMES[index],
            "speed_fraction": speed_fraction,
            "target_peak_speed_rad_s": speed_limits[joint_index] * speed_fraction,
            "trajectory_delta_rad": delta_rad,
            "peak_error_rad": peak_error[index],
            "final_error_rad": target[index] - final_positions[index],
            "peak_velocity_rad_s": peak_velocity[index],
            "final_velocity_rad_s": final_velocities[index],
            "peak_torque_nm": peak_torque[index],
            "effort_limit_nm": limits[index],
            "saturated_steps": saturated_steps[index],
            "max_contacts": max_contacts,
        }
        for index in range(6)
    ]


def run_synchronous_multijoint_case(
    model: mx.SceneModel,
    chains: dict[RobotId, tuple[GravityCompensationChain, ...]],
    limits: tuple[float, ...],
    kp: tuple[float, ...],
    kd: tuple[float, ...],
) -> list[dict[str, float | int | str | bool]]:
    """Run a simultaneous six-axis 0.1 rad move at up to 50% speed demand."""
    data = mx.SceneData(model)
    initial = [0.0] * 6
    deltas = [0.1, -0.1, 0.1, -0.1, 0.1, -0.1]
    target = [start + delta for start, delta in zip(initial, deltas, strict=True)]
    speed_limits = load_joint_velocity_limits("ur3e")
    move_duration_s = max(
        1.875 * abs(delta) / (limit * 0.5)
        for delta, limit in zip(deltas, speed_limits, strict=True)
    )
    step_count = math.ceil(
        (move_duration_s + SETTLE_TIME_S) / TORQUE_CONTROL_TIMESTEP_S
    )
    peak_error = [0.0] * 6
    peak_velocity = [0.0] * 6
    peak_torque = [0.0] * 6
    saturated_steps = [0] * 6
    for index, joint_name in enumerate(JOINT_NAMES):
        joint = model.get_joint(f"ur3e_{joint_name}")
        joint.set_dof_pos(data, [initial[index]])
    mx.forward_kinematic(model, data)

    for step_index in range(step_count):
        time_s = step_index * TORQUE_CONTROL_TIMESTEP_S
        phase = min(time_s / move_duration_s, 1.0)
        blend = 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5
        blend_rate = (
            (30.0 * phase**2 - 60.0 * phase**3 + 30.0 * phase**4) / move_duration_s
            if phase < 1.0
            else 0.0
        )
        desired = [
            start + delta * blend for start, delta in zip(initial, deltas, strict=True)
        ]
        desired_velocity = [delta * blend_rate for delta in deltas]
        torques = apply_gravity_compensated_pd(
            model,
            data,
            chains["ur3e"],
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
            raise RuntimeError(
                "Non-finite state or torque in synchronous multijoint case"
            )
        for index in range(6):
            peak_error[index] = max(
                peak_error[index], abs(desired[index] - positions[index])
            )
            peak_velocity[index] = max(peak_velocity[index], abs(velocities[index]))
            peak_torque[index] = max(peak_torque[index], abs(torques[index]))
            saturated_steps[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
        mx.step(model, data)
        if int(model.get_contact_query(data).num_contacts):
            raise RuntimeError("Unexpected contact in collision-free multijoint case")

    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    return [
        {
            "case": "synchronous_multijoint_50pct",
            "payload_mass_kg": 0.0,
            "joint": JOINT_NAMES[index],
            "speed_fraction": 1.875
            * abs(deltas[index])
            / move_duration_s
            / speed_limits[index],
            "target_peak_speed_rad_s": 1.875 * abs(deltas[index]) / move_duration_s,
            "trajectory_delta_rad": deltas[index],
            "peak_error_rad": peak_error[index],
            "final_error_rad": target[index] - final_positions[index],
            "peak_velocity_rad_s": peak_velocity[index],
            "final_velocity_rad_s": final_velocities[index],
            "peak_torque_nm": peak_torque[index],
            "effort_limit_nm": limits[index],
            "saturated_steps": saturated_steps[index],
            "max_contacts": 0,
        }
        for index in range(6)
    ]


def run_workcell_contact_case(
    kp: tuple[float, ...],
    kd: tuple[float, ...],
    limits: dict[RobotId, tuple[float, ...]],
) -> list[dict[str, float | int | str | bool]]:
    """Test a small UR3e step in the current contact-rich workcell."""
    model, data = build_workcell(
        actuation_mode="torque",
    )
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model)
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    target = list(initial_positions["ur3e"])
    target[1] += CONTACT_STEP_RAD
    max_contacts = int(model.get_contact_query(data).num_contacts)
    peak_torque = [0.0] * 6
    saturated_steps = [0] * 6
    peak_velocity = [0.0] * 6
    max_error = [0.0] * 6
    for _ in range(math.ceil(DURATION_S / TORQUE_CONTROL_TIMESTEP_S)):
        for robot_id in ROBOT_IDS:
            robot_kp = kp if robot_id == "ur3e" else (0.0,) * 6
            robot_kd = kd if robot_id == "ur3e" else (0.0,) * 6
            robot_target = target if robot_id == "ur3e" else initial_positions[robot_id]
            torques = apply_gravity_compensated_pd(
                model,
                data,
                chains[robot_id],
                robot_id,
                robot_target,
                robot_kp,
                robot_kd,
                limits[robot_id],
            )
            if robot_id == "ur3e":
                positions, velocities = read_joint_state(model, data, "ur3e")
                for index in range(6):
                    peak_torque[index] = max(peak_torque[index], abs(torques[index]))
                    saturated_steps[index] += int(
                        abs(torques[index]) >= limits["ur3e"][index] - 1e-8
                    )
                    max_error[index] = max(
                        max_error[index], abs(target[index] - positions[index])
                    )
                    peak_velocity[index] = max(
                        peak_velocity[index], abs(velocities[index])
                    )
        mx.step(model, data)
        max_contacts = max(
            max_contacts, int(model.get_contact_query(data).num_contacts)
        )
    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    return [
        {
            "case": "workcell_contact_step",
            "payload_mass_kg": 0.0,
            "joint": JOINT_NAMES[index],
            "speed_fraction": 0.0,
            "target_peak_speed_rad_s": 0.0,
            "peak_error_rad": max_error[index],
            "final_error_rad": target[index] - final_positions[index],
            "peak_velocity_rad_s": peak_velocity[index],
            "final_velocity_rad_s": final_velocities[index],
            "peak_torque_nm": peak_torque[index],
            "effort_limit_nm": limits["ur3e"][index],
            "saturated_steps": saturated_steps[index],
            "max_contacts": max_contacts,
        }
        for index in range(6)
    ]


def main() -> None:
    zero_model, zero_data, inertias = build_collision_free_model()
    zero_model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    _diagonal, kp, kd = make_gains(zero_model, zero_data, inertias)
    limits = load_joint_effort_limits("ur3e")
    chains = build_gravity_compensation_chains(zero_model, robot_ids=("ur3e",))

    results: list[dict[str, float | int | str | bool]] = []
    for joint_index, joint_name in enumerate(JOINT_NAMES):
        for fraction in (0.25, 0.5, 0.75, 0.9):
            results.extend(
                run_trajectory_case(
                    zero_model,
                    chains,
                    limits,
                    kp,
                    kd,
                    f"{joint_name}_{fraction:.2f}",
                    joint_index,
                    fraction,
                    0.0,
                )
            )
        results.extend(
            run_trajectory_case(
                zero_model,
                chains,
                limits,
                kp,
                kd,
                f"{joint_name}_fast_0.25rad_90pct",
                joint_index,
                0.9,
                0.0,
                delta_rad=0.25,
            )
        )

    results.extend(run_synchronous_multijoint_case(zero_model, chains, limits, kp, kd))

    shoulder_lift_index = JOINT_NAMES.index("shoulder_lift_joint")
    for payload_mass_kg in (0.0, *PAYLOAD_MASSES_KG):
        if payload_mass_kg == 0.0:
            payload_model = zero_model
            payload_chains = chains
        else:
            payload_model = build_payload_scene(payload_mass_kg)
            payload_chains = build_gravity_compensation_chains(
                payload_model,
                robot_ids=("ur3e",),
            )
        results.extend(
            run_trajectory_case(
                payload_model,
                payload_chains,
                limits,
                kp,
                kd,
                f"payload_{payload_mass_kg:g}kg_shoulder_lift_25pct",
                shoulder_lift_index,
                0.25,
                payload_mass_kg,
                settle_time_s=6.0,
            )
        )

    results.extend(
        run_workcell_contact_case(
            kp,
            kd,
            {
                "ur10e": load_joint_effort_limits("ur10e"),
                "ur3e": limits,
            },
        )
    )

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with CSV_PATH.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)

    summaries = []
    for name in sorted({str(row["case"]) for row in results}):
        rows = [row for row in results if row["case"] == name]
        summaries.append(
            (
                name,
                max(abs(float(row["final_error_rad"])) for row in rows),
                max(float(row["peak_error_rad"]) for row in rows),
                max(float(row["peak_velocity_rad_s"]) for row in rows),
                max(
                    float(row["peak_torque_nm"]) / float(row["effort_limit_nm"])
                    for row in rows
                ),
                sum(int(row["saturated_steps"]) for row in rows),
                max(int(row["max_contacts"]) for row in rows),
            )
        )
    lines = [
        "# UR3e critical-damping gain follow-up tests",
        "",
        f"The UR3e model uses its authored link inertias without injecting additional joint inertia. Collision-free trajectory tests use Kp_max={MAX_KP_NM_PER_RAD:g} Nm/rad and zeta=1 gains derived at q=0. Each joint ran a 0.1 rad quintic move at 25/50/75/90% of its official velocity limit and a 0.25 rad fast move at 90%; all six joints also moved simultaneously by alternating +/-0.1 rad at a common duration. A contact-rich workcell shoulder-lift +0.01 rad step was tested separately.",
        "Payload cases use a synthetic 10 cm cube inertial on tool0 with COM offset 0.08 m and masses 0.5/1.0 kg; compiled model mass and gravity compensation chain were checked to include that mass. The same no-payload gains are retained, with 6 s settling time to separate slow response from persistent offset. These are sensitivity tests, not a lab payload model.",
        "",
        "| Case | Max final abs error (rad) | Max tracking error (rad) | Peak speed (rad/s) | Peak torque / limit | Saturated joint-steps | Max contacts |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for row in summaries:
        lines.append(
            f"| {row[0]} | {row[1]:.6g} | {row[2]:.6g} | {row[3]:.6g} | {row[4]:.4f} | {row[5]} | {row[6]} |"
        )
    lines.extend(["", f"Per-joint results: {CSV_PATH.relative_to(ROOT)}."])
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
