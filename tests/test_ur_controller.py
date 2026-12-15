"""Tests the unified UR reference pipeline and its admittance front-end."""

import math

import numpy as np
import pytest

from scripts.control_ur10e import (
    TORQUE_CONTROL_TIMESTEP_S,
    build_gravity_compensation_chains,
    read_joint_state,
)
from scripts.ur_controller import (
    AdmittanceConfig,
    AdmittanceController,
    CartesianReference,
    ControlRequest,
    JointReference,
    WrenchSample,
    create_ur_controllers,
)
from scripts.view_ur_workcell_preview import build_workcell, quaternion_multiply_xyzw


def _quaternion_to_rotation_vector(quaternion: np.ndarray) -> tuple[float, ...]:
    x, y, z, w = (float(value) for value in quaternion)
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    angle = 2.0 * math.acos(min(1.0, max(-1.0, w)))
    sine = math.sin(angle / 2.0)
    if angle < 1e-12 or abs(sine) < 1e-12:
        return (0.0, 0.0, 0.0)
    return (x * angle / sine, y * angle / sine, z * angle / sine)


def test_admittance_first_sample_and_positive_force_response() -> None:
    controller = AdmittanceController(
        AdmittanceConfig(
            low_pass_hz=0.0,
            max_acceleration_m_s2=(100.0, 100.0, 100.0),
            max_displacement_m=(1.0, 1.0, 1.0),
            max_velocity_m_s=(1.0, 1.0, 1.0),
        )
    )

    assert controller.update(0.0, (10.0, 0.0, 0.0)) == (
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    )
    offset, velocity, acceleration = controller.update(0.1, (10.0, 0.0, 0.0))

    assert acceleration[0] == pytest.approx(5.0)
    assert velocity[0] == pytest.approx(0.5)
    assert offset[0] == pytest.approx(0.05)
    assert offset[1:] == pytest.approx((0.0, 0.0))


def test_unified_controller_accepts_joint_reference() -> None:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model)
    controllers = create_ur_controllers(model, data, chains)
    initial = controllers["ur10e"].computed_torque
    position = tuple(float(value) for value in initial.scratch.dof_pos[:6])

    result = controllers["ur10e"].step(
        ControlRequest(0.0, JointReference(position_rad=position))
    )

    assert result.joint_reference.position_rad == position
    assert result.nominal_cartesian_pose_base is None
    assert result.commanded_cartesian_pose_base is None
    assert np.isfinite(data.actuator_ctrls).all()


def test_cartesian_controller_requires_explicit_formal_base() -> None:
    model, data = build_workcell(actuation_mode="torque")
    with pytest.raises(ValueError, match="explicit formal base world pose"):
        create_ur_controllers(
            model,
            data,
            build_gravity_compensation_chains(model),
            tcp_links={"ur10e": "ur10e_flange"},
        )


def test_admittance_cartesian_reference_is_solved_before_ctc() -> None:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model)
    tcp_link = "ur10e_flange"
    base_position = (0.4, -0.2, 0.7)
    yaw = -math.pi / 2.0
    base_quaternion = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    base_rotation = np.asarray(
        [
            [math.cos(yaw), -math.sin(yaw), 0.0],
            [math.sin(yaw), math.cos(yaw), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    base_poses = {"ur10e": base_position + base_quaternion}
    controllers = create_ur_controllers(
        model,
        data,
        chains,
        tcp_links={"ur10e": tcp_link},
        admittance_configs={
            "ur10e": AdmittanceConfig(enabled=True, low_pass_hz=0.0),
        },
        cartesian_base_poses_world=base_poses,
    )
    tcp_index = next(link.index for link in model.links if link.name == tcp_link)
    measured_pose = np.asarray(model.get_link_poses(data)[tcp_index], dtype=np.float64)
    tcp_position_base = base_rotation.T @ (measured_pose[:3] - base_position)
    inverse_base_quaternion = (0.0, 0.0, -base_quaternion[2], base_quaternion[3])
    qx, qy, qz, qw = (float(value) for value in measured_pose[3:])
    tcp_quaternion_base = quaternion_multiply_xyzw(
        inverse_base_quaternion, (qx, qy, qz, qw)
    )
    pose = tuple(tcp_position_base) + _quaternion_to_rotation_vector(
        np.asarray(tcp_quaternion_base)
    )
    reference = CartesianReference(pose)
    actual_joints, _ = read_joint_state(model, data, "ur10e")

    first = controllers["ur10e"].step(
        ControlRequest(
            0.0,
            reference,
            WrenchSample(0.0, (0.0, 0.0, 0.0), frame="base"),
        )
    )
    second = controllers["ur10e"].step(
        ControlRequest(
            TORQUE_CONTROL_TIMESTEP_S,
            reference,
            WrenchSample(
                TORQUE_CONTROL_TIMESTEP_S,
                (1.0, 0.0, 0.0),
                frame="base",
            ),
        )
    )

    assert first.joint_reference.position_rad == pytest.approx(actual_joints, abs=1e-5)
    assert first.joint_reference.position_rad == pytest.approx(
        second.joint_reference.position_rad, abs=1e-3
    )
    assert second.commanded_cartesian_pose_base is not None
    assert second.commanded_cartesian_pose_base[0] > pose[0]
    assert second.admittance_offset_m[0] > 0.0
    assert np.isfinite(data.actuator_ctrls).all()
