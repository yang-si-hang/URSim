"""Checks the UR torque actuator setup and provisional UR3e controller gains."""

import math

import motrixsim as mx
import pytest

from scripts.control_ur10e import (
    JOINT_ACTUATOR_SUFFIXES,
    ROBOT_IDS,
    TORQUE_CONTROL_TIMESTEP_S,
    RobotId,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
    set_joint_torques,
)
from scripts.inverse_dynamics import (
    apply_ur_computed_torque,
    create_ur_computed_torque_controllers,
)
from scripts.view_ur_workcell_preview import build_workcell


def test_ur3e_candidate_torque_control_tracks_small_step_without_saturation() -> None:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    gravity_chains = build_gravity_compensation_chains(model)
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    ur3e_target = list(initial_positions["ur3e"])
    ur3e_target[1] += 0.01
    ur3e_limits = load_joint_effort_limits("ur3e")
    ur10e_limits = load_joint_effort_limits("ur10e")
    ur3e_kp, ur3e_kd = load_joint_pd_gains("ur3e")
    ur10e_kp, ur10e_kd = load_joint_pd_gains("ur10e")

    for robot_id, limits in (("ur10e", ur10e_limits), ("ur3e", ur3e_limits)):
        for suffix, limit in zip(JOINT_ACTUATOR_SUFFIXES, limits, strict=True):
            actuator_name = f"{robot_id}_{suffix}"
            actuator_index = model.get_actuator_index(actuator_name)
            assert actuator_index is not None
            assert model.actuator_ctrl_limits[0, actuator_index] == pytest.approx(
                -limit
            )
            assert model.actuator_ctrl_limits[1, actuator_index] == pytest.approx(limit)

    steps = math.ceil(2.0 / TORQUE_CONTROL_TIMESTEP_S)
    for _ in range(steps):
        ur3e_torque = apply_gravity_compensated_pd(
            model,
            data,
            gravity_chains["ur3e"],
            "ur3e",
            ur3e_target,
            ur3e_kp,
            ur3e_kd,
            ur3e_limits,
        )
        ur10e_torque = apply_gravity_compensated_pd(
            model,
            data,
            gravity_chains["ur10e"],
            "ur10e",
            initial_positions["ur10e"],
            ur10e_kp,
            ur10e_kd,
            ur10e_limits,
        )
        assert all(
            abs(torque) < limit
            for torque, limit in zip(ur3e_torque, ur3e_limits, strict=True)
        )
        assert all(
            abs(torque) < limit
            for torque, limit in zip(ur10e_torque, ur10e_limits, strict=True)
        )
        mx.step(model, data)

    final_positions, final_velocities = read_joint_state(model, data, "ur3e")
    errors = [
        target - actual
        for target, actual in zip(ur3e_target, final_positions, strict=True)
    ]
    assert max(abs(error) for error in errors) < 0.001
    assert max(abs(velocity) for velocity in final_velocities) < 0.001

    accepted_torques = set_joint_torques(
        model,
        data,
        "ur3e",
        (1000.0,) * 6,
        ur3e_limits,
    )
    assert accepted_torques == ur3e_limits


@pytest.mark.parametrize("side", ["left", "right"])
def test_compiled_robotiq_pad_gravity_matches_source_links(side: str) -> None:
    from scripts.control_ur10e import IK_CHAIN_LINKS, gravity_compensation_torques
    from scripts.inverse_dynamics import build_inverse_dynamics_model

    model, data = build_workcell(actuation_mode="torque")
    mx.forward_kinematic(model, data)
    dynamics = build_inverse_dynamics_model(model)
    prefix = f"ur10e_gemini336_wrist_robotiq_{side}_"
    compiled = [
        (mass, com, chain)
        for link, chain, mass, com, _ in dynamics.moving_links
        if link.name == f"{prefix}pad"
    ]
    assert len(compiled) == 1
    source = []
    for part in ("follower", "pad", "silicone_pad"):
        link = model.get_link(f"{prefix}{part}")
        assert link is not None
        chain = mx.ik.IkChain(
            model, start_link=f"ur10e_{IK_CHAIN_LINKS['ur10e'][0]}", end_link=link.name
        )
        source.append((link.mass, link.center_of_mass, chain))

    expected = gravity_compensation_torques(model, data, source)
    actual = gravity_compensation_torques(model, data, compiled)
    assert actual == pytest.approx(expected, abs=1e-6, rel=0)


def test_ur3e_computed_torque_uses_compiled_inertia_and_settles() -> None:
    import numpy as np

    from scripts.inverse_dynamics import URComputedTorque, mass_matrix

    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    gravity_chains = build_gravity_compensation_chains(model)
    controller = URComputedTorque(model, data, gravity_chains["ur3e"], robot_id="ur3e")
    mx.forward_kinematic(model, controller.scratch)
    inertia = mass_matrix(model, controller.scratch, controller.dynamics)
    assert np.linalg.eigvalsh(inertia)[0] > 0.0
    assert inertia[5, 5] > 1e-4

    initial_position = read_joint_state(model, data, "ur3e")[0]
    target = list(initial_position)
    target[1] += 0.01
    effort_limits = load_joint_effort_limits("ur3e")
    saturated_steps = 0

    for _ in range(math.ceil(2.0 / TORQUE_CONTROL_TIMESTEP_S)):
        feedforward, feedback = controller.torques(data, target)
        requested = tuple(
            bias + correction
            for bias, correction in zip(feedforward, feedback, strict=True)
        )
        applied = set_joint_torques(model, data, "ur3e", requested, effort_limits)
        saturated_steps += int(
            any(
                abs(requested_torque - applied_torque) > 1e-12
                for requested_torque, applied_torque in zip(
                    requested, applied, strict=True
                )
            )
        )
        mx.step(model, data)

    final_position, final_velocity = read_joint_state(model, data, "ur3e")
    position_error = max(
        abs(expected - actual)
        for expected, actual in zip(target, final_position, strict=True)
    )
    speed = max(abs(value) for value in final_velocity)
    print(
        f"RNEA: final error={position_error:.6g} rad, "
        f"final speed={speed:.6g} rad/s, saturated steps={saturated_steps}"
    )
    assert position_error < 0.001
    assert speed < 0.001
    assert saturated_steps == 0


def test_shared_apply_matches_previous_computed_torque_output() -> None:
    model, data = build_workcell(actuation_mode="torque")
    chains = build_gravity_compensation_chains(model)
    controllers = create_ur_computed_torque_controllers(model, data, chains)
    controller = controllers["ur10e"]
    position = read_joint_state(model, data, "ur10e")[0]
    target = tuple(value + 0.001 for value in position)
    velocity = (0.01, -0.02, 0.03, -0.04, 0.05, -0.06)
    acceleration = (0.1, 0.0, -0.1, 0.0, 0.05, 0.0)
    limits = load_joint_effort_limits("ur10e")

    # This reproduces the pre-refactor runtime path: controller torque output,
    # component-wise sum, then the existing actuator limiter.
    feedforward, feedback = controller.torques(data, target, velocity, acceleration)
    requested = tuple(ff + fb for ff, fb in zip(feedforward, feedback, strict=True))
    expected = tuple(
        max(-limit, min(limit, torque))
        for torque, limit in zip(requested, limits, strict=True)
    )
    actual_parts = apply_ur_computed_torque(
        model,
        data,
        controller,
        "ur10e",
        target,
        velocity,
        acceleration,
        torque_limits_nm=limits,
    )

    assert actual_parts == (feedforward, feedback, requested, expected)


def test_compiled_inertia_is_packed_about_low_link_origin() -> None:
    import numpy as np

    model = mx.load_mjcf_str(
        """
        <mujoco>
          <worldbody>
            <body name="probe">
              <joint type="hinge" axis="0 0 1"/>
              <inertial pos=".031 -.020 .045" mass="2"
                        fullinertia=".10 .12 .15 .011 .013 .017"/>
            </body>
          </worldbody>
        </mujoco>
        """
    )
    link = model.get_link("probe")
    assert link is not None
    mapping = model.low.link_low_maps[link.index]
    assert mapping.ty == "link"
    assert mapping.l2h_transform == pytest.approx((0, 0, 0, 0, 0, 0, 1))
    offset = int(mapping.index) * 10
    packed = model.low.link_inertias[offset : offset + 10]
    center = np.array([0.031, -0.020, 0.045])
    inertia_com = np.array(
        [[0.10, 0.011, 0.013], [0.011, 0.12, 0.017], [0.013, 0.017, 0.15]]
    )
    inertia_origin = inertia_com + 2 * (
        (center @ center) * np.eye(3) - np.outer(center, center)
    )
    assert packed[:4] == pytest.approx([2, *(2 * center)], abs=1e-7)
    assert packed[4:] == pytest.approx(inertia_origin[np.triu_indices(3)], abs=1e-7)


@pytest.mark.parametrize("robot_id", ROBOT_IDS)
def test_dual_rnea_feedback_omits_velocity_bias(robot_id: RobotId) -> None:
    import numpy as np

    from scripts.inverse_dynamics import (
        RneaSolver,
        build_inverse_dynamics_model,
        mass_matrix,
    )

    model, data = build_workcell(actuation_mode="torque")
    mx.forward_kinematic(model, data)
    dynamics = build_inverse_dynamics_model(model, robot_id)
    acceleration = (0.2, -0.3, 0.4, 0.1, -0.2, 0.3)
    solver = RneaSolver(model, dynamics)
    static_ff, static_fb = solver.dual_torques(
        data, acceleration, acceleration, (0.0,) * 6
    )
    assert static_fb == pytest.approx(
        mass_matrix(model, data, dynamics) @ acceleration, abs=1e-5, rel=0
    )
    velocity = (0.4, -0.7, 0.9, 0.3, -0.6, 0.8)
    moving_ff, moving_fb = solver.dual_torques(
        data, acceleration, acceleration, velocity
    )
    assert moving_fb == pytest.approx(static_fb, abs=1e-10, rel=0)
    assert np.max(np.abs(np.subtract(moving_ff, static_ff))) > 1e-3
