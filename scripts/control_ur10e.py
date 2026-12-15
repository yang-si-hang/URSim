"""Run joint-space torque control for a UR robot."""

import argparse
import math
from collections.abc import Sequence
from pathlib import Path
from typing import Literal

import motrixsim as mx
import numpy as np
import yaml

JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
VELOCITY_LIMITS_PATH = (
    Path(__file__).resolve().parents[1] / "assets/robots/ur/joint_velocity_limits.yaml"
)
EFFORT_LIMITS_PATH = (
    Path(__file__).resolve().parents[1] / "assets/robots/ur/joint_effort_limits.yaml"
)
TORQUE_GAINS_PATH = (
    Path(__file__).resolve().parents[1] / "assets/robots/ur/joint_torque_gains.yaml"
)
GRIPPER_ACTUATOR = "ur10e_gemini336_wrist_robotiq_fingers_actuator"
RNEA_METHOD = "compiled_spatial_inertia_rnea"
ROBOT_IDS = ("ur10e", "ur3e")
RobotId = Literal["ur10e", "ur3e"]
TORQUE_CONTROL_TIMESTEP_S = 0.002
JOINT_ACTUATOR_SUFFIXES = tuple(name.removesuffix("_joint") for name in JOINT_NAMES)
IK_CHAIN_LINKS = {
    "ur10e": ("base", "tool0"),
    "ur3e": ("base_link", "tool0"),
}


def load_joint_effort_limits(robot_id: RobotId) -> tuple[float, ...]:
    """Load configured symmetric torque limits in canonical joint order."""
    config = yaml.safe_load(EFFORT_LIMITS_PATH.read_text(encoding="utf-8"))
    if not isinstance(config, dict) or config.get("units") != "Nm":
        raise ValueError(f"Invalid joint effort limits file: {EFFORT_LIMITS_PATH}")
    robots = config.get("robots")
    if not isinstance(robots, dict) or robot_id not in robots:
        raise ValueError(f"No joint effort limits configured for {robot_id}")
    raw_limits = robots[robot_id]
    if not isinstance(raw_limits, dict):
        raise TypeError(f"{robot_id} effort limits must be a mapping")
    values: list[float] = []
    for joint_name in JOINT_NAMES:
        value = raw_limits.get(joint_name)
        if (
            not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0.0
        ):
            raise ValueError(f"Invalid effort limit for {robot_id}.{joint_name}")
        values.append(float(value))
    return tuple(values)


def load_joint_pd_gains(
    robot_id: RobotId,
) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Load configured joint-space PD gains in canonical joint order."""
    config = yaml.safe_load(TORQUE_GAINS_PATH.read_text(encoding="utf-8"))
    if not isinstance(config, dict) or config.get("kp_units") != "Nm/rad":
        raise ValueError(f"Invalid joint torque gains file: {TORQUE_GAINS_PATH}")
    if config.get("kd_units") != "Nm·s/rad":
        raise ValueError(f"Invalid joint torque gains file: {TORQUE_GAINS_PATH}")
    robots = config.get("robots")
    if not isinstance(robots, dict) or robot_id not in robots:
        raise ValueError(f"No joint torque gains configured for {robot_id}")
    robot_config = robots[robot_id]
    if not isinstance(robot_config, dict):
        raise TypeError(f"{robot_id} torque gains must be a mapping")

    raw_joints = robot_config.get("joints")
    if not isinstance(raw_joints, dict):
        raise TypeError(f"{robot_id} torque gains must define a joint mapping")
    proportional: list[float] = []
    derivative: list[float] = []
    for joint_name in JOINT_NAMES:
        joint_gains = raw_joints.get(joint_name)
        if not isinstance(joint_gains, dict):
            raise TypeError(f"No torque gains configured for {robot_id}.{joint_name}")
        kp = joint_gains.get("kp")
        kd = joint_gains.get("kd")
        if (
            not isinstance(kp, (int, float))
            or not math.isfinite(kp)
            or kp < 0.0
            or not isinstance(kd, (int, float))
            or not math.isfinite(kd)
            or kd < 0.0
        ):
            raise ValueError(f"Invalid torque gains for {robot_id}.{joint_name}")
        proportional.append(float(kp))
        derivative.append(float(kd))
    return tuple(proportional), tuple(derivative)


def load_computed_torque_pd_gains(robot_id: RobotId) -> tuple[float, float]:
    """Load online computed-torque acceleration feedback gains."""
    config = yaml.safe_load(TORQUE_GAINS_PATH.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise TypeError(f"Invalid joint torque gains file: {TORQUE_GAINS_PATH}")
    computed_torque = config.get("computed_torque")
    if not isinstance(computed_torque, dict):
        raise TypeError(f"Missing computed-torque gains in {TORQUE_GAINS_PATH}")
    if computed_torque.get("kp_units") != "s^-2":
        raise ValueError(f"Invalid computed-torque Kp units in {TORQUE_GAINS_PATH}")
    if computed_torque.get("kd_units") != "s^-1":
        raise ValueError(f"Invalid computed-torque Kd units in {TORQUE_GAINS_PATH}")
    robots = computed_torque.get("robots")
    if not isinstance(robots, dict) or robot_id not in robots:
        raise ValueError(f"No computed-torque gains configured for {robot_id}")
    robot_gains = robots[robot_id]
    if not isinstance(robot_gains, dict):
        raise TypeError(f"{robot_id} computed-torque gains must be a mapping")
    kp = robot_gains.get("kp")
    kd = robot_gains.get("kd")
    if (
        not isinstance(kp, (int, float))
        or not math.isfinite(kp)
        or kp < 0.0
        or not isinstance(kd, (int, float))
        or not math.isfinite(kd)
        or kd < 0.0
    ):
        raise ValueError(f"Invalid computed-torque gains for {robot_id}")
    return float(kp), float(kd)


def configure_torque_actuators(
    world: mx.msd.World,
    robot_id: RobotId,
) -> None:
    """Replace this robot's position actuators with bounded direct motor actuators."""
    limits = load_joint_effort_limits(robot_id)
    local_names = set(JOINT_ACTUATOR_SUFFIXES)
    world.actuators = [
        actuator for actuator in world.actuators if actuator.name not in local_names
    ]
    for joint_name, actuator_suffix, limit in zip(
        JOINT_NAMES, JOINT_ACTUATOR_SUFFIXES, limits, strict=True
    ):
        actuator = mx.msd.Actuator()
        actuator.name = actuator_suffix
        actuator.target = mx.msd.ActuatorTarget.joint(joint_name)
        actuator.actuator_type = mx.msd.ActuatorType.motor()
        actuator.ctrlrange = mx.msd.Range(lower=-limit, upper=limit)
        actuator.forcerange = mx.msd.Range(lower=-limit, upper=limit)
        world.actuators.append(actuator)


def load_joint_velocity_limits(robot_id: str) -> tuple[float, ...]:
    """Load configured controller-side velocity limits in canonical joint order."""
    config = yaml.safe_load(VELOCITY_LIMITS_PATH.read_text(encoding="utf-8"))
    if not isinstance(config, dict) or config.get("units") != "rad/s":
        raise ValueError(f"Invalid joint velocity limits file: {VELOCITY_LIMITS_PATH}")
    robots = config.get("robots")
    if not isinstance(robots, dict) or robot_id not in robots:
        raise ValueError(f"No joint velocity limits configured for {robot_id}")
    raw_limits = robots[robot_id]
    if not isinstance(raw_limits, dict):
        raise TypeError(f"{robot_id} velocity limits must be a mapping")
    values: list[float] = []
    for joint_name in JOINT_NAMES:
        value = raw_limits.get(joint_name)
        if (
            not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError(f"Invalid velocity limit for {robot_id}.{joint_name}")
        values.append(float(value))
    return tuple(values)


def validate_actuator_control(
    model: mx.SceneModel,
    actuator_name: str,
    command: float,
) -> int:
    if not math.isfinite(command):
        raise ValueError(f"{actuator_name} command must be finite")
    actuator_index = model.get_actuator_index(actuator_name)
    if actuator_index is None:
        raise ValueError(f"Missing actuator {actuator_name} in built scene")

    limits = model.actuator_ctrl_limits
    lower, upper = float(limits[0, actuator_index]), float(limits[1, actuator_index])
    if command < lower or command > upper:
        raise ValueError(
            f"{actuator_name} command {command} is outside model range [{lower}, {upper}]"
        )
    return actuator_index


def set_actuator_control(
    model: mx.SceneModel,
    data: mx.SceneData,
    actuator_name: str,
    command: float,
) -> None:
    actuator_index = validate_actuator_control(model, actuator_name, command)

    controls = data.actuator_ctrls
    controls[actuator_index] = command
    data.actuator_ctrls = controls


GravityCompensationChain = tuple[
    float,
    tuple[float, float, float],
    mx.ik.IkChain,
]


def build_gravity_compensation_chains(
    model: mx.SceneModel,
    robot_ids: Sequence[RobotId] = ROBOT_IDS,
) -> dict[RobotId, tuple[GravityCompensationChain, ...]]:
    """Build center-of-mass Jacobian chains for each robot and attached payload."""
    chains_by_robot: dict[RobotId, tuple[GravityCompensationChain, ...]] = {}
    for robot_id in robot_ids:
        base_link, tool_link = IK_CHAIN_LINKS[robot_id]
        start_link_name = f"{robot_id}_{base_link}"
        end_link_name = f"{robot_id}_{tool_link}"
        start_link = model.get_link(start_link_name)
        if start_link is None:
            raise ValueError(f"Missing torque chain start link {start_link_name}")
        if model.get_link(end_link_name) is None:
            raise ValueError(f"Missing torque chain end link {end_link_name}")
        arm_chain = mx.ik.IkChain(
            model,
            end_link=end_link_name,
            start_link=start_link_name,
        )
        if arm_chain.num_dof_pos != 6 or arm_chain.num_dof_vel != 6:
            raise ValueError(
                f"Expected six DoFs in {robot_id} torque chain; got "
                f"{arm_chain.num_dof_pos} position and "
                f"{arm_chain.num_dof_vel} velocity DoFs"
            )

        robot_chains: list[GravityCompensationChain] = []
        for link in model.links:
            ancestor = link
            is_robot_descendant = False
            while ancestor is not None:
                if ancestor.index == start_link.index:
                    is_robot_descendant = True
                    break
                ancestor = ancestor.parent
            if not is_robot_descendant or link.index == start_link.index:
                continue
            if not math.isfinite(link.mass) or link.mass <= 0.0:
                continue
            link_name = link.name
            if link_name is None:
                continue
            chain = mx.ik.IkChain(
                model,
                end_link=link_name,
                start_link=start_link_name,
            )
            if chain.num_dof_vel == 0:
                continue
            center_of_mass = tuple(float(value) for value in link.center_of_mass)
            if len(center_of_mass) != 3 or not all(
                math.isfinite(value) for value in center_of_mass
            ):
                raise ValueError(f"Invalid center of mass for {link_name}")
            robot_chains.append((float(link.mass), center_of_mass, chain))
        if not robot_chains:
            raise ValueError(f"No massive links found below {start_link_name}")
        chains_by_robot[robot_id] = tuple(robot_chains)
    return chains_by_robot


def read_joint_state(
    model: mx.SceneModel,
    data: mx.SceneData,
    robot_id: RobotId,
) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Read position and velocity in the configured six-joint order."""
    positions: list[float] = []
    velocities: list[float] = []
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"{robot_id}_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing joint {robot_id}_{joint_name} in built scene")
        position = joint.get_dof_pos(data)
        velocity = joint.get_dof_vel(data)
        if position.size != 1 or velocity.size != 1:
            raise ValueError(f"Expected one DoF for {robot_id}_{joint_name}")
        positions.append(float(position[0]))
        velocities.append(float(velocity[0]))
    return tuple(positions), tuple(velocities)


def gravity_compensation_torques(
    model: mx.SceneModel,
    data: mx.SceneData,
    chains: Sequence[GravityCompensationChain],
) -> tuple[float, ...]:
    """Project link gravity forces onto the robot joints through COM Jacobians."""
    world_gravity = np.asarray(model.options.gravity, dtype=np.float64).reshape(-1)
    if world_gravity.size != 3 or not np.all(np.isfinite(world_gravity)):
        raise ValueError("MotrixSim returned an invalid gravity vector")
    gravity = np.zeros(6, dtype=np.float64)
    for mass, center_of_mass, chain in chains:
        jacobian = np.asarray(
            chain.get_end_point_jac(data, center_of_mass), dtype=np.float64
        )
        if jacobian.ndim != 2 or jacobian.shape[0] != 6:
            raise ValueError("MotrixSim returned an invalid center-of-mass Jacobian")
        joint_count = min(jacobian.shape[1], 6)
        gravity[:joint_count] -= jacobian[3:, :joint_count].T @ (mass * world_gravity)
    if not np.all(np.isfinite(gravity)):
        raise ValueError("Computed an invalid six-joint gravity vector")
    return tuple(float(value) for value in gravity)


def compute_gravity_compensated_pd_torques(
    model: mx.SceneModel,
    data: mx.SceneData,
    chains: Sequence[GravityCompensationChain],
    robot_id: RobotId,
    desired_position_rad: Sequence[float],
    proportional_gain_nm_per_rad: Sequence[float],
    derivative_gain_nm_s_per_rad: Sequence[float],
    *,
    desired_velocity_rad_s: Sequence[float] | None = None,
    inverse_dynamics_feedforward_torque_nm: Sequence[float] | None = None,
) -> tuple[float, ...]:
    """Compute PD feedback plus gravity or a full inverse-dynamics feedforward."""
    vectors = (
        desired_position_rad,
        proportional_gain_nm_per_rad,
        derivative_gain_nm_s_per_rad,
    )
    if any(len(values) != 6 for values in vectors):
        raise ValueError("Torque controller inputs must each contain six values")
    desired_velocity = (
        (0.0,) * 6 if desired_velocity_rad_s is None else desired_velocity_rad_s
    )
    if len(desired_velocity) != 6:
        raise ValueError("desired_velocity_rad_s must contain six values")
    if not all(
        math.isfinite(float(value))
        for values in (*vectors, desired_velocity)
        for value in values
    ):
        raise ValueError("Torque controller inputs must be finite")
    if any(value < 0.0 for value in proportional_gain_nm_per_rad):
        raise ValueError("Proportional gains must be non-negative")
    if any(value < 0.0 for value in derivative_gain_nm_s_per_rad):
        raise ValueError("Derivative gains must be non-negative")

    for joint_name, target in zip(JOINT_NAMES, desired_position_rad, strict=True):
        joint = model.get_joint(f"{robot_id}_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing joint {robot_id}_{joint_name} in built scene")
        joint_range = np.asarray(joint.range, dtype=np.float64).reshape(-1)
        if joint_range.size != 2 or np.any(np.isnan(joint_range)):
            raise ValueError(f"Invalid position range for {robot_id}.{joint_name}")
        if target < joint_range[0] or target > joint_range[1]:
            raise ValueError(
                f"{robot_id}.{joint_name} target {target} is outside joint range "
                f"[{joint_range[0]}, {joint_range[1]}]"
            )

    position, velocity = read_joint_state(model, data, robot_id)
    if inverse_dynamics_feedforward_torque_nm is None:
        bias_torque = gravity_compensation_torques(model, data, chains)
    else:
        if len(inverse_dynamics_feedforward_torque_nm) != 6 or not all(
            math.isfinite(float(value))
            for value in inverse_dynamics_feedforward_torque_nm
        ):
            raise ValueError(
                "inverse_dynamics_feedforward_torque_nm must contain six finite values"
            )
        bias_torque = tuple(
            float(value) for value in inverse_dynamics_feedforward_torque_nm
        )
    return tuple(
        kp * (desired - actual) + kd * (target_velocity - actual_velocity) + bias
        for desired, actual, target_velocity, actual_velocity, kp, kd, bias in zip(
            desired_position_rad,
            position,
            desired_velocity,
            velocity,
            proportional_gain_nm_per_rad,
            derivative_gain_nm_s_per_rad,
            bias_torque,
            strict=True,
        )
    )


def set_joint_torques(
    model: mx.SceneModel,
    data: mx.SceneData,
    robot_id: RobotId,
    requested_torque_nm: Sequence[float],
    torque_limits_nm: Sequence[float],
) -> tuple[float, ...]:
    """Write six direct motor commands after symmetric effort limiting."""
    if len(requested_torque_nm) != 6 or len(torque_limits_nm) != 6:
        raise ValueError("Joint torques and limits must each contain six values")
    if not all(math.isfinite(float(value)) for value in requested_torque_nm):
        raise ValueError("Joint torque commands must be finite")
    if not all(
        math.isfinite(float(limit)) and limit > 0.0 for limit in torque_limits_nm
    ):
        raise ValueError("Joint torque limits must be finite and positive")

    actuator_names = tuple(f"{robot_id}_{suffix}" for suffix in JOINT_ACTUATOR_SUFFIXES)
    actuator_indices = [model.get_actuator_index(name) for name in actuator_names]
    if any(index is None for index in actuator_indices):
        missing = [
            name
            for name, index in zip(actuator_names, actuator_indices, strict=True)
            if index is None
        ]
        raise ValueError(f"Missing joint motor actuators in built scene: {missing}")

    accepted_torques = tuple(
        max(-limit, min(limit, float(requested)))
        for requested, limit in zip(requested_torque_nm, torque_limits_nm, strict=True)
    )
    resolved_indices = [int(index) for index in actuator_indices]
    controls = data.actuator_ctrls
    for actuator_name, actuator_index, torque, limit in zip(
        actuator_names,
        resolved_indices,
        accepted_torques,
        torque_limits_nm,
        strict=True,
    ):
        validate_actuator_control(model, actuator_name, torque)
        control_limits = model.actuator_ctrl_limits
        lower = float(control_limits[0, actuator_index])
        upper = float(control_limits[1, actuator_index])
        if lower > -limit or upper < limit:
            raise ValueError(
                f"{actuator_name} control range [{lower}, {upper}] does not "
                f"match configured torque limit ±{limit} Nm"
            )
        controls[actuator_index] = torque
    data.actuator_ctrls = controls
    return accepted_torques


def apply_gravity_compensated_pd(
    model: mx.SceneModel,
    data: mx.SceneData,
    chains: Sequence[GravityCompensationChain],
    robot_id: RobotId,
    desired_position_rad: Sequence[float],
    proportional_gain_nm_per_rad: Sequence[float],
    derivative_gain_nm_s_per_rad: Sequence[float],
    torque_limits_nm: Sequence[float],
    *,
    desired_velocity_rad_s: Sequence[float] | None = None,
    inverse_dynamics_feedforward_torque_nm: Sequence[float] | None = None,
) -> tuple[float, ...]:
    """Compute and apply PD with gravity-only or full inverse-dynamics bias."""
    requested_torques = compute_gravity_compensated_pd_torques(
        model,
        data,
        chains,
        robot_id,
        desired_position_rad,
        proportional_gain_nm_per_rad,
        derivative_gain_nm_s_per_rad,
        desired_velocity_rad_s=desired_velocity_rad_s,
        inverse_dynamics_feedforward_torque_nm=inverse_dynamics_feedforward_torque_nm,
    )
    return set_joint_torques(
        model,
        data,
        robot_id,
        requested_torques,
        torque_limits_nm,
    )


def set_gripper_position(
    model: mx.SceneModel,
    data: mx.SceneData,
    position_command: int,
) -> None:
    if not 0 <= position_command <= 255:
        raise ValueError(
            "Robotiq position must be an integer from 0 (open) to 255 (closed)"
        )
    set_actuator_control(model, data, GRIPPER_ACTUATOR, float(position_command))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Run joint-space torque control in the workcell. "
            "Joint order: shoulder pan/lift, elbow, wrist 1/2/3."
        )
    )
    parser.add_argument(
        "--robot",
        choices=ROBOT_IDS,
        default="ur10e",
        help="robot that follows the requested joint target",
    )
    parser.add_argument(
        "--joint-target-rad",
        nargs=6,
        type=float,
        metavar=("PAN", "LIFT", "ELBOW", "WRIST1", "WRIST2", "WRIST3"),
        help="six joint target angles in radians; defaults to the selected robot's initial pose",
    )
    parser.add_argument(
        "--duration-s",
        type=float,
        default=2.0,
        help="controlled simulation duration before opening the viewer (default: 2 s)",
    )
    parser.add_argument(
        "--gripper-command",
        type=int,
        default=0,
        metavar="0..255",
        help="Robotiq opening command: 0 is fully open and 255 is fully closed (default: 0)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    from scripts.ur_controller import (
        JointReference,
        URWorkcellStepper,
        create_ur_controllers,
    )
    from scripts.view_ur_workcell_preview import (
        build_workcell,
        make_static_viewer_callback,
    )

    if not math.isfinite(args.duration_s) or args.duration_s <= 0.0:
        raise ValueError("--duration-s must be finite and positive")

    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    set_gripper_position(model, data, args.gripper_command)
    gravity_chains = build_gravity_compensation_chains(model)
    controllers = create_ur_controllers(model, data, gravity_chains)
    stepper = URWorkcellStepper(model, data, controllers)
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    selected_target = (
        initial_positions[args.robot]
        if args.joint_target_rad is None
        else tuple(args.joint_target_rad)
    )
    timestep_s = float(model.options.timestep)
    step_count = math.ceil(args.duration_s / timestep_s)
    ur10e_reference = JointReference(
        tuple(selected_target if args.robot == "ur10e" else initial_positions["ur10e"])
    )
    ur3e_reference = JointReference(
        tuple(selected_target if args.robot == "ur3e" else initial_positions["ur3e"])
    )
    for step_index in range(step_count):
        stepper.step_ur_workcell(
            sim_time_s=step_index * timestep_s,
            ur10e_reference=ur10e_reference,
            ur3e_reference=ur3e_reference,
        )
    print("Control mode: online computed torque")
    print(f"Controlled robot: {args.robot}")
    print(f"Joint target (rad): {selected_target}")
    print(f"Simulated {step_count} steps at {timestep_s:g} s/step")
    print(f"Robotiq 2F-85 command: {args.gripper_command} (0=open, 255=closed)")
    mx.viewer.launch(
        model,
        data,
        callback=make_static_viewer_callback(model, data),
    )


if __name__ == "__main__":
    main()
