"""Regression tests for the reviewed IK solver inventory and frame behavior."""

import math
from pathlib import Path

import numpy as np
import pytest

from check import ik_frame_audit
from check.ik_frame_audit import EXPECTED_SOLVERS, _solver_sites, audit
from scripts.transforms import quaternion_xyzw_to_matrix
from scripts.ur_controller import CartesianReference, _CartesianPositionAdapter
from scripts.view_ur_workcell_preview import (
    build_workcell,
    quaternion_multiply_xyzw,
    resolve_controller_base_pose_world,
)


def _quaternion_to_rotation_vector(quaternion: np.ndarray) -> tuple[float, ...]:
    x, y, z, w = (float(value) for value in quaternion)
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    angle = 2.0 * math.acos(min(1.0, max(-1.0, w)))
    sine = math.sin(angle / 2.0)
    if angle < 1e-12 or abs(sine) < 1e-12:
        return (0.0, 0.0, 0.0)
    return (x * angle / sine, y * angle / sine, z * angle / sine)


def test_strict_audit_accepts_only_reviewed_solver_paths() -> None:
    issues, sites, _, _ = audit()

    assert issues == []
    assert {site.path: site.solver for site in sites} == EXPECTED_SOLVERS


def test_solver_inventory_resolves_class_and_module_aliases() -> None:
    source = """
import motrixsim as mx
from motrixsim.ik import DlsSolver as Solver
import motrixsim.ik as ik
Alias = mx.ik.GaussNewtonSolver
a = Solver()
b = ik.DlsSolver()
c = Alias()
reused = c
reused.solve(chain, data, pose)
ik.DlsSolver().solve(chain, data, pose)
"""

    sites, solves, _ = _solver_sites(source, "test.py")

    assert [site.solver for site in sites] == [
        "DlsSolver",
        "DlsSolver",
        "GaussNewtonSolver",
        "DlsSolver",
    ]
    assert [site.solver for site in solves] == ["GaussNewtonSolver", "DlsSolver"]


@pytest.mark.parametrize(
    ("original", "replacement", "finding"),
    [
        (
            "self.solver.solve(self.chain, self.scratch, target_pose)",
            "self.solver.solve(self.chain, self.scratch, target_pose) + self.solver.solve(self.chain, self.scratch, target_pose)",
            "expected one reviewed DlsSolver.solve() call",
        ),
        (
            "pose[:3] = start_pose[:3] + fraction * delta",
            "pose[:3] = start_pose[:3] + 2 * fraction * delta",
            "plan_move formal-base",
        ),
    ],
)
def test_strict_audit_rejects_changed_solve_paths(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    original: str,
    replacement: str,
    finding: str,
) -> None:
    for relative in EXPECTED_SOLVERS:
        target = tmp_path / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        source = (ik_frame_audit.ROOT / relative).read_text()
        if target.name == "ur_controller.py" and original in source:
            source = source.replace(original, replacement, 1)
        elif target.name == "plan_cartesian_trajectory.py" and original in source:
            assert original in source
            source = source.replace(original, replacement, 1)
        target.write_text(source)
    for relative in (
        "scripts/view_ur_workcell_preview.py",
        "scripts/validate_ur_contact_wrench.py",
        "tasks/turn_light_switch/env_server.py",
    ):
        target = tmp_path / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text((ik_frame_audit.ROOT / relative).read_text())
    monkeypatch.setattr(ik_frame_audit, "ROOT", tmp_path)
    issues, _, _, _ = audit()
    assert any(finding in issue for issue in issues)


def test_runtime_controller_transforms_nonidentity_base_once() -> None:
    model, data = build_workcell(actuation_mode="torque")
    tcp_index = next(link.index for link in model.links if link.name == "ur10e_flange")
    measured = np.asarray(model.get_link_poses(data)[tcp_index], dtype=np.float64)
    formal_base = resolve_controller_base_pose_world("ur10e")
    base_position = np.asarray(formal_base[:3], dtype=np.float64)
    base_quaternion = np.asarray(formal_base[3:], dtype=np.float64)
    base_rotation = quaternion_xyzw_to_matrix(base_quaternion)
    pose_base_position = base_rotation.T @ (measured[:3] - base_position)
    inverse_base_quaternion = np.asarray(
        (0.0, 0.0, -base_quaternion[2], base_quaternion[3])
    )
    pose_base_quaternion = np.asarray(
        quaternion_multiply_xyzw(inverse_base_quaternion, measured[3:])
    )
    rotation_vector = _quaternion_to_rotation_vector(pose_base_quaternion)
    adapter = _CartesianPositionAdapter(
        model,
        data,
        "ur10e",
        "ur10e_flange",
        tuple(base_position) + tuple(base_quaternion),
    )

    reference_base = CartesianReference(tuple(pose_base_position) + rotation_vector)
    solved = adapter.to_joint_reference(data, reference_base, 0.0)
    expected = np.asarray(
        [
            float(model.get_joint(f"ur10e_{name}").get_dof_pos(data)[0])
            for name in (
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            )
        ],
        dtype=np.float64,
    )
    np.testing.assert_allclose(solved.position_rad, expected, atol=1e-4)

    with pytest.raises(ValueError, match="explicit formal base"):
        _CartesianPositionAdapter(model, data, "ur10e", "ur10e_flange", None)
    world_pose_as_base = CartesianReference(
        tuple(measured[:3]) + _quaternion_to_rotation_vector(measured[3:])
    )
    double_base = _CartesianPositionAdapter(
        model,
        data,
        "ur10e",
        "ur10e_flange",
        tuple(base_position) + tuple(base_quaternion),
    )
    double_solution = double_base.to_joint_reference(data, world_pose_as_base, 0.0)

    assert np.linalg.norm(np.asarray(double_solution.position_rad) - expected) > 0.1
