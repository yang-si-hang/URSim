"""Run UR10e joint position targets and a Robotiq 2F-85 open/close command."""

import argparse
import math
from collections.abc import Sequence

import motrixsim as mx

from scripts.view_ur_workcell_preview import build_workcell

JOINT_ACTUATORS = (
    "ur10e_shoulder_pan",
    "ur10e_shoulder_lift",
    "ur10e_elbow",
    "ur10e_wrist_1",
    "ur10e_wrist_2",
    "ur10e_wrist_3",
)
GRIPPER_ACTUATOR = "ur10e_robotiq_fingers_actuator"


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


def set_joint_position_targets(
    model: mx.SceneModel,
    data: mx.SceneData,
    joint_target_rad: Sequence[float],
) -> None:
    if len(joint_target_rad) != len(JOINT_ACTUATORS):
        raise ValueError("UR10e requires exactly six joint target angles in radians")
    if not all(math.isfinite(value) for value in joint_target_rad):
        raise ValueError("UR10e joint targets must be finite")

    actuator_indices = [
        validate_actuator_control(model, actuator_name, target)
        for actuator_name, target in zip(JOINT_ACTUATORS, joint_target_rad, strict=True)
    ]
    controls = data.actuator_ctrls
    for actuator_index, target in zip(actuator_indices, joint_target_rad, strict=True):
        controls[actuator_index] = target
    data.actuator_ctrls = controls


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


def apply_commands(
    model: mx.SceneModel,
    data: mx.SceneData,
    joint_target_rad: Sequence[float],
    gripper_command: int,
) -> None:
    if not 0 <= gripper_command <= 255:
        raise ValueError(
            "Robotiq position must be an integer from 0 (open) to 255 (closed)"
        )
    validate_actuator_control(model, GRIPPER_ACTUATOR, float(gripper_command))
    set_joint_position_targets(model, data, joint_target_rad)
    set_gripper_position(model, data, gripper_command)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Run the provisional UR workcell with UR10e joint position targets "
            "and a Robotiq 2F-85 command. Joint order: shoulder pan/lift, elbow, "
            "wrist 1/2/3."
        )
    )
    parser.add_argument(
        "--joint-target-rad",
        nargs=6,
        type=float,
        metavar=("PAN", "LIFT", "ELBOW", "WRIST1", "WRIST2", "WRIST3"),
        help="six UR10e joint target angles in radians; defaults to the scene initial pose",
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
    model, data = build_workcell()

    if args.joint_target_rad is None:
        joint_target_rad = [
            0.0,
            -math.pi / 2,
            math.pi / 2,
            -math.pi / 2,
            -math.pi / 2,
            0.0,
        ]
    else:
        joint_target_rad = args.joint_target_rad

    apply_commands(model, data, joint_target_rad, args.gripper_command)
    print(f"UR10e joint target (rad): {joint_target_rad}")
    print(f"Robotiq 2F-85 command: {args.gripper_command} (0=open, 255=closed)")
    print("Showing provisional layout only; robot poses are not lab measurements.")
    mx.viewer.launch(model, data, play=True)


if __name__ == "__main__":
    main()
