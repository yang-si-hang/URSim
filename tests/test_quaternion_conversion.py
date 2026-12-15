"""Regression tests for the shared MotrixSim quaternion conversion."""

import numpy as np
import pytest

from scripts.transforms import quaternion_xyzw_to_matrix
from tasks.turn_light_switch.env_server import pose_matrix


def test_xyzw_quaternion_uses_expected_rotation_direction() -> None:
    quaternion = np.array([0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)])

    np.testing.assert_allclose(
        quaternion_xyzw_to_matrix(quaternion),
        [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        atol=1e-15,
    )


def test_float32_motrix_pose_produces_orthogonal_camera_rotation() -> None:
    quaternion = np.array(
        [
            0.5390741229057312,
            0.35501158237457275,
            0.3285057842731476,
            0.6895294785499573,
        ],
        dtype=np.float32,
    )

    rotation = quaternion_xyzw_to_matrix(quaternion)
    pose_rotation = pose_matrix(np.array([0.0, 0.0, 0.0, *quaternion]))[:3, :3]

    np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-15)
    assert np.linalg.det(rotation) == pytest.approx(1.0, abs=1e-15)
    np.testing.assert_array_equal(pose_rotation, rotation)


@pytest.mark.parametrize("scale", [1e308, 1e-320])
def test_conversion_is_stable_for_extreme_finite_scale(scale: float) -> None:
    matrix = quaternion_xyzw_to_matrix([0.0, 0.0, scale, scale])

    np.testing.assert_allclose(
        matrix,
        [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        atol=1e-15,
    )


@pytest.mark.parametrize(
    "quaternion",
    [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, np.inf],
    ],
)
def test_conversion_rejects_invalid_quaternions(quaternion: list[float]) -> None:
    with pytest.raises(ValueError):
        quaternion_xyzw_to_matrix(quaternion)
