import sys

import motrixsim as mx
import pytest

from scripts import view_ur_workcell_preview
from scripts.control_ur10e import (
    GRIPPER_ACTUATOR,
    JOINT_ACTUATOR_SUFFIXES,
    ROBOT_IDS,
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    load_joint_pd_gains,
    main,
    parse_args,
    read_joint_state,
    set_gripper_position,
)
from scripts.view_ur_workcell_preview import (
    build_workcell,
    make_static_viewer_callback,
)


@pytest.fixture
def workcell() -> tuple[mx.SceneModel, mx.SceneData]:
    return build_workcell()


def test_static_preview_retains_asset_position_actuators(
    workcell: tuple[mx.SceneModel, mx.SceneData],
) -> None:
    model, _data = workcell
    for suffix in JOINT_ACTUATOR_SUFFIXES:
        assert model.get_actuator_index(f"ur10e_{suffix}") is not None
        assert model.get_actuator_index(f"ur3e_{suffix}") is None


def test_static_preview_callback_restores_all_dofs_after_a_physics_step(
    workcell: tuple[mx.SceneModel, mx.SceneData],
) -> None:
    model, data = workcell
    initial_positions = data.dof_pos.copy()
    callback = make_static_viewer_callback(model, data)

    assert model.options.disable_gravity
    assert model.options.disable_contacts
    for _ in range(100):
        mx.step(model, data)
        callback(model, data)

    assert data.dof_pos == pytest.approx(initial_positions)
    assert data.dof_vel == pytest.approx([0.0] * model.num_dof_vel)


def test_gripper_commands_write_and_validate_without_partial_updates(
    workcell: tuple[mx.SceneModel, mx.SceneData],
) -> None:
    model, data = workcell
    set_gripper_position(model, data, 127)
    gripper_index = model.get_actuator_index(GRIPPER_ACTUATOR)
    assert gripper_index is not None
    assert float(data.actuator_ctrls[gripper_index]) == pytest.approx(127.0)
    controls_before = data.actuator_ctrls.copy()

    with pytest.raises(ValueError, match=r"0 \(open\) to 255 \(closed\)"):
        set_gripper_position(model, data, 256)

    assert data.actuator_ctrls == pytest.approx(controls_before)


def test_position_mode_uses_gravity_compensated_pd_and_holds_other_arm() -> None:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    gravity_chains = build_gravity_compensation_chains(model)
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    ur10e_target = list(initial_positions["ur10e"])
    ur10e_target[1] += 0.01
    ur10e_kp, ur10e_kd = load_joint_pd_gains("ur10e")
    ur3e_kp, ur3e_kd = load_joint_pd_gains("ur3e")
    effort_limits = {
        robot_id: load_joint_effort_limits(robot_id) for robot_id in ROBOT_IDS
    }

    for _ in range(1000):
        ur10e_torque = apply_gravity_compensated_pd(
            model,
            data,
            gravity_chains["ur10e"],
            "ur10e",
            ur10e_target,
            ur10e_kp,
            ur10e_kd,
            effort_limits["ur10e"],
        )
        ur3e_torque = apply_gravity_compensated_pd(
            model,
            data,
            gravity_chains["ur3e"],
            "ur3e",
            initial_positions["ur3e"],
            ur3e_kp,
            ur3e_kd,
            effort_limits["ur3e"],
        )
        assert all(
            abs(torque) <= limit
            for torque, limit in zip(ur10e_torque, effort_limits["ur10e"], strict=True)
        )
        assert all(
            abs(torque) <= limit
            for torque, limit in zip(ur3e_torque, effort_limits["ur3e"], strict=True)
        )
        mx.step(model, data)

    ur10e_positions, ur10e_velocities = read_joint_state(model, data, "ur10e")
    ur3e_positions, ur3e_velocities = read_joint_state(model, data, "ur3e")
    assert (
        max(
            abs(target - actual)
            for target, actual in zip(ur10e_target, ur10e_positions, strict=True)
        )
        < 0.001
    )
    assert max(abs(value) for value in ur10e_velocities) < 0.001
    assert (
        max(
            abs(target - actual)
            for target, actual in zip(
                initial_positions["ur3e"], ur3e_positions, strict=True
            )
        )
        < 0.001
    )
    assert max(abs(value) for value in ur3e_velocities) < 0.001


def test_position_mode_rejects_targets_outside_joint_range() -> None:
    model, data = build_workcell(actuation_mode="torque")
    chains = build_gravity_compensation_chains(model)
    kp, kd = load_joint_pd_gains("ur10e")
    controls_before = data.actuator_ctrls.copy()
    target = list(read_joint_state(model, data, "ur10e")[0])
    target[2] = 4.0

    with pytest.raises(ValueError, match="outside joint range"):
        apply_gravity_compensated_pd(
            model,
            data,
            chains["ur10e"],
            "ur10e",
            target,
            kp,
            kd,
            load_joint_effort_limits("ur10e"),
        )

    assert data.actuator_ctrls == pytest.approx(controls_before)


def test_ur3e_position_target_uses_ur3e_pd_parameters() -> None:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    gravity_chains = build_gravity_compensation_chains(model)
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    target = list(initial_positions["ur3e"])
    target[1] += 0.01
    ur3e_kp, ur3e_kd = load_joint_pd_gains("ur3e")
    ur10e_kp, ur10e_kd = load_joint_pd_gains("ur10e")
    effort_limits = {
        robot_id: load_joint_effort_limits(robot_id) for robot_id in ROBOT_IDS
    }

    for _ in range(1000):
        apply_gravity_compensated_pd(
            model,
            data,
            gravity_chains["ur10e"],
            "ur10e",
            initial_positions["ur10e"],
            ur10e_kp,
            ur10e_kd,
            effort_limits["ur10e"],
        )
        apply_gravity_compensated_pd(
            model,
            data,
            gravity_chains["ur3e"],
            "ur3e",
            target,
            ur3e_kp,
            ur3e_kd,
            effort_limits["ur3e"],
        )
        mx.step(model, data)

    ur3e_positions, ur3e_velocities = read_joint_state(model, data, "ur3e")
    assert (
        max(
            abs(desired - actual)
            for desired, actual in zip(target, ur3e_positions, strict=True)
        )
        < 0.001
    )
    assert max(abs(value) for value in ur3e_velocities) < 0.001


def test_cli_rejects_removed_control_mode_option(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(sys, "argv", ["control_ur10e", "--control-mode", "torque"])

    with pytest.raises(SystemExit) as error:
        parse_args()

    assert error.value.code == 2


@pytest.mark.parametrize("robot_id", ROBOT_IDS)
def test_cli_main_runs_pd_target_and_holds_other_robot(
    monkeypatch: pytest.MonkeyPatch,
    robot_id: str,
) -> None:
    model, data = build_workcell(actuation_mode="torque")
    initial_positions = {
        candidate: read_joint_state(model, data, candidate)[0]
        for candidate in ROBOT_IDS
    }
    target = list(initial_positions[robot_id])
    target[1] += 0.01
    target_args = [str(value) for value in target]
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "control_ur10e",
            "--robot",
            robot_id,
            "--joint-target-rad",
            *target_args,
            "--duration-s",
            "2",
        ],
    )
    monkeypatch.setattr(
        view_ur_workcell_preview,
        "build_workcell",
        lambda **_kwargs: (model, data),
    )
    viewer_call: dict[str, object] = {}

    def capture_viewer_launch(
        launched_model: mx.SceneModel,
        launched_data: mx.SceneData,
        *,
        callback: object,
    ) -> None:
        viewer_call.update(
            model=launched_model,
            data=launched_data,
            callback=callback,
        )

    monkeypatch.setattr(mx.viewer, "launch", capture_viewer_launch)

    main()

    assert viewer_call["model"] is model
    assert viewer_call["data"] is data
    assert callable(viewer_call["callback"])
    for candidate in ROBOT_IDS:
        positions, velocities = read_joint_state(model, data, candidate)
        expected = target if candidate == robot_id else initial_positions[candidate]
        assert (
            max(
                abs(desired - actual)
                for desired, actual in zip(expected, positions, strict=True)
            )
            < 0.001
        )
        assert max(abs(value) for value in velocities) < 0.001
