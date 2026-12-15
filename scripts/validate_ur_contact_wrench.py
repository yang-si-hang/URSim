"""Opt-in headless MotrixSim validation of the UR10e flange wrench sensor."""

import argparse
import math
from datetime import date
from pathlib import Path
from typing import TypedDict

import motrixsim as mx
import numpy as np
import yaml

from scripts.contact_wrench import ContactWrenchSensor
from scripts.control_ur10e import (
    TORQUE_CONTROL_TIMESTEP_S,
    build_gravity_compensation_chains,
    read_joint_state,
)
from scripts.transforms import quaternion_xyzw_to_matrix
from scripts.ur_controller import (
    AdmittanceConfig,
    CartesianReference,
    JointReference,
    URWorkcellStepper,
    create_ur_controllers,
)
from scripts.view_ur_workcell_preview import (
    build_workcell,
    quaternion_multiply_xyzw,
    resolve_controller_base_pose_world,
)

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = (
    ROOT
    / "outputs"
    / "ur-contact-wrench"
    / date.today().isoformat()
    / "validation.yaml"
)


class ValidationResult(TypedDict):
    status: str
    motrixsim_timestep_s: float
    flange_link: str
    fixture_root_link: str
    tool_link_count: int
    tool_geom_count: int
    no_contact_force_norm_n: float
    no_contact_moment_norm_nm: float
    controlled_contact_geom_pairs: list[list[str]]
    controlled_contact_force_world_n: list[float]
    controlled_contact_force_flange_tcp_n: list[float]
    controlled_contact_torque_flange_tcp_nm: list[float]
    tool_to_upstream_contacts_detected: list[list[str]]
    upstream_contact_admittance_gate_enabled: bool
    control_request_wrench_time_s: float
    control_request_completed_time_s: float
    control_request_force_base_n: list[float]
    control_request_torque_tcp_base_nm: list[float]
    admittance_offset_m: list[float]
    admittance_offset_world_m: list[float]
    controller_base_world_xyzw: list[float]
    next_step_causality_verified: bool
    invocation: list[str]


def _rotation_vector(quaternion_xyzw: np.ndarray) -> tuple[float, ...]:
    x, y, z, w = (float(value) for value in quaternion_xyzw)
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    angle = 2.0 * math.acos(min(1.0, max(-1.0, w)))
    sine = math.sin(angle / 2.0)
    if angle < 1e-12 or abs(sine) < 1e-12:
        return (0.0, 0.0, 0.0)
    return (x * angle / sine, y * angle / sine, z * angle / sine)


def _make_contact_probe(position_world: np.ndarray) -> mx.msd.World:
    probe_world = mx.msd.World()
    probe = mx.msd.Geometry()
    probe.name = "controlled_contact_probe"
    probe.shape = mx.msd.ShapeType.Sphere
    probe.size = [0.015, 0.0, 0.0]
    probe.position = position_world.tolist()
    probe_world.hierarchy.geoms.append(probe)
    return probe_world


def _controller_base_pose_world() -> tuple[float, ...]:
    return resolve_controller_base_pose_world("ur10e")


def validate(output_path: Path = DEFAULT_OUTPUT) -> ValidationResult:
    timestep_s = TORQUE_CONTROL_TIMESTEP_S
    baseline_model, baseline_data = build_workcell(actuation_mode="torque")
    baseline_model.options.timestep = timestep_s
    baseline_sensor = ContactWrenchSensor(baseline_model)
    baseline_sensor.enable_reports()
    baseline_initial = {
        robot_id: read_joint_state(baseline_model, baseline_data, robot_id)[0]
        for robot_id in ("ur10e", "ur3e")
    }
    baseline_controllers = create_ur_controllers(
        baseline_model,
        baseline_data,
        build_gravity_compensation_chains(baseline_model),
    )
    baseline_stepper = URWorkcellStepper(
        baseline_model, baseline_data, baseline_controllers
    )
    baseline_stepper.step_ur_workcell(
        sim_time_s=0.0,
        ur10e_reference=JointReference(baseline_initial["ur10e"]),
        ur3e_reference=JointReference(baseline_initial["ur3e"]),
    )
    flange_rotation = baseline_model.get_link_rotation_mats(
        baseline_data, indices=(baseline_sensor.flange.index,)
    )[0]
    no_contact = baseline_sensor.sample(
        baseline_data,
        finished_step_time_s=timestep_s,
        active_tcp_rotation_world=flange_rotation,
    )
    no_contact_force_norm = float(np.linalg.norm(no_contact.force_world_n))
    no_contact_moment_norm = float(np.linalg.norm(no_contact.torque_flange_world_nm))
    if no_contact_force_norm > 1e-5 or no_contact_moment_norm > 1e-5:
        raise RuntimeError("Workcell baseline is not unloaded on tool subtree")

    initial_model, initial_data = build_workcell(actuation_mode="torque")
    right_pad = initial_model.get_link(
        "ur10e_gemini336_wrist_robotiq_right_silicone_pad"
    )
    if right_pad is None:
        raise ValueError("Assembled workcell has no Robotiq right silicone pad")
    pad_position = np.asarray(right_pad.get_position(initial_data), dtype=np.float64)
    # The probe overlaps the right pad by 3 mm along world +X; its reaction
    # should therefore act mainly along world -X on the tool subtree.
    probe_position = pad_position + np.asarray((0.012, 0.0, 0.0))
    probe_world = _make_contact_probe(probe_position)
    model, data = build_workcell(
        actuation_mode="torque",
        extra_worlds=((probe_world, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "probe_"),),
    )
    model.options.timestep = timestep_s
    sensor = ContactWrenchSensor(model)
    sensor.enable_reports()
    base_pose = _controller_base_pose_world()
    base_rotation = quaternion_xyzw_to_matrix(base_pose[3:])
    controllers = create_ur_controllers(
        model,
        data,
        build_gravity_compensation_chains(model),
        tcp_links={"ur10e": "ur10e_flange"},
        cartesian_base_poses_world={"ur10e": base_pose},
        admittance_configs={
            "ur10e": AdmittanceConfig(
                enabled=True,
                low_pass_hz=0.0,
                max_acceleration_m_s2=(100.0, 100.0, 100.0),
                max_velocity_m_s=(1.0, 1.0, 1.0),
                max_displacement_m=(0.1, 0.1, 0.1),
            )
        },
    )
    stepper = URWorkcellStepper(model, data, controllers)

    # Hold both measured joint states for the first completed step.
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0]
        for robot_id in ("ur10e", "ur3e")
    }
    stepper.step_ur_workcell(
        sim_time_s=0.0,
        ur10e_reference=JointReference(initial_positions["ur10e"]),
        ur3e_reference=JointReference(initial_positions["ur3e"]),
    )
    flange_pose = model.get_link_poses(data, indices=(sensor.flange.index,))[0]
    flange_rotation = model.get_link_rotation_mats(
        data, indices=(sensor.flange.index,)
    )[0]
    contact = sensor.sample(
        data,
        finished_step_time_s=timestep_s,
        active_tcp_rotation_world=flange_rotation,
    )
    contact_pairs = sensor.contacting_tool_geom_pairs(data)
    if not any(other == "probe_controlled_contact_probe" for _, other in contact_pairs):
        raise RuntimeError("The controlled probe was not in the tool contact report")
    contact_force = np.asarray(contact.force_world_n, dtype=np.float64)
    if np.linalg.norm(contact_force) < 1.0:
        raise RuntimeError("Controlled probe did not produce a measurable tool contact")
    if float(contact_force[0]) >= 0.0:
        raise RuntimeError(
            "Controlled probe force did not follow expected -X direction"
        )
    if contact.upstream_contact_geom_pairs:
        raise RuntimeError("Probe contact unexpectedly touched an upstream UR link")

    sample = contact.tcp_wrench_sample(
        np.asarray(flange_pose[:3], dtype=np.float64),
        np.asarray(flange_pose, dtype=np.float64),
        base_rotation,
    )
    tcp_position_base = base_rotation.T @ (flange_pose[:3] - base_pose[:3])
    bx, by, bz, bw = base_pose[3:]
    fx, fy, fz, fw = (float(value) for value in flange_pose[3:])
    tcp_quaternion_base = quaternion_multiply_xyzw(
        (-bx, -by, -bz, bw), (fx, fy, fz, fw)
    )
    nominal_pose = tuple(
        float(value) for value in tcp_position_base
    ) + _rotation_vector(np.asarray(tcp_quaternion_base))
    # This explicit request consumes the just-finished step's sample. The
    # following physics step then creates the next sample, establishing causality.
    first_results = stepper.step_ur_workcell(
        sim_time_s=timestep_s,
        ur10e_reference=CartesianReference(nominal_pose),
        ur3e_reference=JointReference(initial_positions["ur3e"]),
        ur10e_external_wrench=sample,
    )
    next_rotation = model.get_link_rotation_mats(data, indices=(sensor.flange.index,))[
        0
    ]
    next_contact = sensor.sample(
        data,
        finished_step_time_s=2.0 * timestep_s,
        active_tcp_rotation_world=next_rotation,
    )
    next_sample = next_contact.tcp_wrench_sample(
        np.asarray(model.get_link_poses(data, indices=(sensor.flange.index,))[0, :3]),
        np.asarray(model.get_link_poses(data, indices=(sensor.flange.index,))[0]),
        base_rotation,
    )
    second_results = stepper.step_ur_workcell(
        sim_time_s=2.0 * timestep_s,
        ur10e_reference=CartesianReference(nominal_pose),
        ur3e_reference=JointReference(initial_positions["ur3e"]),
        ur10e_external_wrench=next_sample,
    )
    first_result = first_results["ur10e"]
    second_result = second_results["ur10e"]
    force_base = np.asarray(second_result.wrench_force_base_n, dtype=np.float64)
    offset = np.asarray(second_result.admittance_offset_m, dtype=np.float64)
    offset_world = base_rotation @ offset
    if float(np.dot(next_contact.force_world_n, offset_world)) <= 0.0:
        raise RuntimeError("Next-step admittance did not respond along measured force")
    if first_result.wrench_force_base_n != sample.force_n:
        raise RuntimeError("Explicit wrench sample was not consumed by controller")
    if second_result.wrench_force_base_n != next_sample.force_n:
        raise RuntimeError("Second request did not consume the new contact sample")

    result: ValidationResult = {
        "status": "passed",
        "motrixsim_timestep_s": timestep_s,
        "flange_link": sensor.flange.name,
        "fixture_root_link": sensor.fixture_root.name,
        "tool_link_count": len(sensor.tool_links),
        "tool_geom_count": len(sensor.tool_geoms),
        "no_contact_force_norm_n": no_contact_force_norm,
        "no_contact_moment_norm_nm": no_contact_moment_norm,
        "controlled_contact_geom_pairs": [list(pair) for pair in contact_pairs],
        "controlled_contact_force_world_n": [float(value) for value in contact_force],
        "controlled_contact_force_flange_tcp_n": list(contact.force_tcp_n),
        "controlled_contact_torque_flange_tcp_nm": list(contact.torque_flange_tcp_nm),
        "tool_to_upstream_contacts_detected": [
            list(pair) for pair in contact.upstream_contact_geom_pairs
        ],
        "upstream_contact_admittance_gate_enabled": True,
        "control_request_wrench_time_s": next_sample.sim_time_s,
        "control_request_completed_time_s": 3.0 * timestep_s,
        "control_request_force_base_n": [float(value) for value in force_base],
        "control_request_torque_tcp_base_nm": list(next_sample.torque_nm),
        "admittance_offset_m": [float(value) for value in offset],
        "admittance_offset_world_m": [float(value) for value in offset_world],
        "controller_base_world_xyzw": list(base_pose),
        "next_step_causality_verified": True,
        "invocation": [
            "uv run --no-sync python -m scripts.validate_ur_contact_wrench",
            f"--output {output_path}",
        ],
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(yaml.safe_dump(result, sort_keys=False), encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    print(yaml.safe_dump(validate(args.output), sort_keys=False))


if __name__ == "__main__":
    main()
