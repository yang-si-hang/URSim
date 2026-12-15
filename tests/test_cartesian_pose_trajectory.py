import math

import motrixsim as mx
import numpy as np
import pytest

from scripts.plan_cartesian_trajectory import (
    CartesianMove,
    _pose_matrix_xyzw,
    _pose_xyzw,
    _slerp_shortest,
    plan_move,
)
from scripts.view_ur_workcell_preview import resolve_controller_base_pose_world
from tasks.turn_light_switch.view_scene import build_scene


def _multiply_xyzw(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return np.asarray(
        [
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        ]
    )


@pytest.fixture
def ur10e_scene() -> tuple[mx.SceneModel, mx.SceneData, np.ndarray]:
    model, data = build_scene(actuation_mode="torque")
    link_index = next(link.index for link in model.links if link.name == "ur10e_tool0")
    start_world = np.asarray(model.get_link_poses(data)[link_index], dtype=np.float64)
    base_world = _pose_matrix_xyzw(resolve_controller_base_pose_world("ur10e"))
    start_pose = _pose_xyzw(np.linalg.inv(base_world) @ _pose_matrix_xyzw(start_world))
    return model, data, start_pose


def test_shortest_slerp_treats_negated_quaternion_as_same_pose() -> None:
    start = np.asarray([0.0, 0.0, 0.0, 1.0])
    target = -start

    midpoint = _slerp_shortest(start, target, 0.5)

    np.testing.assert_allclose(midpoint, start, atol=1e-12)


def test_planner_accepts_rotation_only(
    ur10e_scene: tuple[mx.SceneModel, mx.SceneData, np.ndarray],
) -> None:
    model, data, start_pose = ur10e_scene
    half_angle = math.radians(5.0) / 2
    rotation = np.asarray([0.0, 0.0, math.sin(half_angle), math.cos(half_angle)])
    target_orientation = _multiply_xyzw(start_pose[3:], rotation)
    rotate = plan_move(
        model,
        data,
        CartesianMove(
            (0.0, 0.0, 0.0),
            target_orientation_xyzw=tuple(target_orientation),
        ),
        base_pose_world=resolve_controller_base_pose_world("ur10e"),
    )
    assert rotate["duration_s"] > 0.0
    np.testing.assert_allclose(
        rotate["waypoints"][-1]["pose_xyzw"][3:], target_orientation, atol=1e-5
    )


def test_planner_accepts_long_translation(
    ur10e_scene: tuple[mx.SceneModel, mx.SceneData, np.ndarray],
) -> None:
    model, data, start_pose = ur10e_scene
    translate = plan_move(
        model,
        data,
        CartesianMove(
            (0.0, 0.0, 0.11),
            target_orientation_xyzw=tuple(start_pose[3:]),
        ),
        base_pose_world=resolve_controller_base_pose_world("ur10e"),
    )
    assert translate["duration_s"] > 0.0
    np.testing.assert_allclose(
        translate["waypoints"][-1]["pose_xyzw"][:3],
        start_pose[:3] + np.asarray([0.0, 0.0, 0.11]),
        atol=1e-5,
    )


def test_planner_recognizes_float_scale_noop(
    ur10e_scene: tuple[mx.SceneModel, mx.SceneData, np.ndarray],
) -> None:
    model, data, start_pose = ur10e_scene
    trajectory = plan_move(
        model,
        data,
        CartesianMove(
            (5e-6, 0.0, 0.0),
            target_orientation_xyzw=tuple(start_pose[3:]),
        ),
        base_pose_world=resolve_controller_base_pose_world("ur10e"),
    )

    assert trajectory["duration_s"] == 0.0
    assert trajectory["schema"] == "ursim.cartesian_trajectory.v2"
    np.testing.assert_allclose(
        trajectory["start_pose_xyzw"], trajectory["target_pose_xyzw"], atol=1e-12
    )
    assert len(trajectory["waypoints"]) == 1


def test_formal_base_x_motion_has_expected_world_fk_and_orientation(
    ur10e_scene: tuple[mx.SceneModel, mx.SceneData, np.ndarray],
) -> None:
    model, data, _ = ur10e_scene
    base_pose_world = resolve_controller_base_pose_world("ur10e")
    link_index = next(link.index for link in model.links if link.name == "ur10e_tool0")
    start_world = np.asarray(model.get_link_poses(data)[link_index], dtype=np.float64)
    orientation_delta = np.asarray(
        [0.0, 0.0, math.sin(math.radians(5.0) / 2.0), math.cos(math.radians(5.0) / 2.0)]
    )
    base_quaternion = np.asarray(base_pose_world[3:], dtype=np.float64)
    target_orientation = _multiply_xyzw(ur10e_scene[2][3:], orientation_delta)

    trajectory = plan_move(
        model,
        data,
        CartesianMove(
            (0.01, 0.0, 0.0),
            target_orientation_xyzw=tuple(target_orientation),
        ),
        base_pose_world=base_pose_world,
    )

    final_world = np.asarray(
        model.get_link_poses(data)[
            next(link.index for link in model.links if link.name == "ur10e_tool0")
        ],
        dtype=np.float64,
    )
    np.testing.assert_allclose(
        final_world[:3] - start_world[:3],
        (0.0, -0.01, 0.0),
        atol=2e-4,
    )
    np.testing.assert_allclose(
        trajectory["target_pose_xyzw"][:3],
        np.asarray(trajectory["start_pose_xyzw"][:3]) + (0.01, 0.0, 0.0),
        atol=1e-8,
    )
    expected_world_orientation = _multiply_xyzw(base_quaternion, target_orientation)
    assert abs(float(np.dot(final_world[3:], expected_world_orientation))) > 0.999
