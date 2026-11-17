import math

import motrixsim as mx
import pytest

from scripts.control_ur10e import (
    GRIPPER_ACTUATOR,
    JOINT_ACTUATORS,
    apply_commands,
    set_gripper_position,
    set_joint_position_targets,
)
from scripts.view_ur_workcell_preview import build_workcell


@pytest.fixture
def workcell() -> tuple[mx.SceneModel, mx.SceneData]:
    return build_workcell()


def test_position_commands_write_expected_actuator_targets(
    workcell: tuple[mx.SceneModel, mx.SceneData],
) -> None:
    model, data = workcell
    joint_targets = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6)

    set_joint_position_targets(model, data, joint_targets)
    set_gripper_position(model, data, 127)

    controls = data.actuator_ctrls
    for actuator_name, target in zip(JOINT_ACTUATORS, joint_targets, strict=True):
        actuator_index = model.get_actuator_index(actuator_name)
        assert actuator_index is not None
        assert float(controls[actuator_index]) == pytest.approx(target)

    gripper_index = model.get_actuator_index(GRIPPER_ACTUATOR)
    assert gripper_index is not None
    assert float(controls[gripper_index]) == pytest.approx(127.0)


def test_position_commands_reject_invalid_values_without_partial_updates(
    workcell: tuple[mx.SceneModel, mx.SceneData],
) -> None:
    model, data = workcell
    controls_before = data.actuator_ctrls.copy()

    with pytest.raises(ValueError, match="outside model range"):
        set_joint_position_targets(model, data, (0.1, 0.2, 4.0, 0.4, 0.5, 0.6))

    with pytest.raises(ValueError, match=r"0 \(open\) to 255 \(closed\)"):
        apply_commands(model, data, (0.1, 0.2, 0.3, 0.4, 0.5, 0.6), 256)

    assert data.actuator_ctrls == pytest.approx(controls_before)


def test_position_actuators_move_arm_and_gripper(
    workcell: tuple[mx.SceneModel, mx.SceneData],
) -> None:
    model, data = workcell
    wrist_joint = model.get_joint("ur10e_wrist_3_joint")
    gripper_driver = model.get_joint("ur10e_robotiq_right_driver_joint")
    assert wrist_joint is not None
    assert gripper_driver is not None
    wrist_start = float(wrist_joint.get_dof_pos(data)[0])
    gripper_start = float(gripper_driver.get_dof_pos(data)[0])

    targets = [
        0.0,
        -math.pi / 2,
        math.pi / 2,
        -math.pi / 2,
        -math.pi / 2,
        wrist_start + 0.1,
    ]
    apply_commands(model, data, targets, 255)
    for _ in range(100):
        mx.step(model, data)

    wrist_end = float(wrist_joint.get_dof_pos(data)[0])
    gripper_end = float(gripper_driver.get_dof_pos(data)[0])
    assert wrist_end > wrist_start
    assert gripper_end > gripper_start
