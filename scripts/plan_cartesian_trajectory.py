"""Plan a straight Cartesian UR10e motion into joint position keyframes."""

import argparse
import json
import math
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import motrixsim as mx
import numpy as np

from scripts.control_ur10e import JOINT_NAMES
from scripts.transforms import quaternion_xyzw_to_matrix
from scripts.view_ur_workcell_preview import (
    resolve_controller_base_pose_world,
    rotation_matrix_to_quaternion_xyzw,
)
from tasks.turn_light_switch.view_scene import build_scene

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ACCELERATION = 1.2
DEFAULT_SPEED = 0.25
POSITION_NOOP_EPSILON_M = 1e-5
ORIENTATION_NOOP_EPSILON_RAD = 1e-5


@dataclass(frozen=True)
class CartesianMove:
    """A straight Cartesian move with linearly interpolated position and pose."""

    delta_xyz_m: tuple[float, float, float]
    acceleration_m_s2: float = DEFAULT_ACCELERATION
    speed_m_s: float = DEFAULT_SPEED
    sample_hz: float = 10.0
    target_orientation_xyzw: tuple[float, float, float, float] | None = None
    angular_acceleration_rad_s2: float = 1.0
    angular_speed_rad_s: float = 0.5
    max_duration_s: float = 90.0


def trapezoid_duration(distance: float, speed: float, acceleration: float) -> float:
    """Return the shortest rest-to-rest trapezoidal profile duration."""
    if distance <= 0.0 or speed <= 0.0 or acceleration <= 0.0:
        raise ValueError("distance, speed and acceleration must be positive")
    switch_distance = speed * speed / acceleration
    if distance <= switch_distance:
        return 2.0 * math.sqrt(distance / acceleration)
    return 2.0 * speed / acceleration + (distance - switch_distance) / speed


def profile_distance(
    time_s: float, duration_s: float, distance: float, speed: float, acceleration: float
) -> float:
    """Evaluate a symmetric trapezoidal rest-to-rest position profile."""
    switch_distance = speed * speed / acceleration
    if distance <= switch_distance:
        half = duration_s / 2.0
        if time_s <= half:
            return 0.5 * acceleration * time_s * time_s
        remaining = duration_s - time_s
        return distance - 0.5 * acceleration * remaining * remaining
    accel_time = speed / acceleration
    cruise_time = duration_s - 2.0 * accel_time
    if time_s <= accel_time:
        return 0.5 * acceleration * time_s * time_s
    if time_s <= accel_time + cruise_time:
        return 0.5 * acceleration * accel_time * accel_time + speed * (
            time_s - accel_time
        )
    remaining = duration_s - time_s
    return distance - 0.5 * acceleration * remaining * remaining


def _set_chain_position(
    model: mx.SceneModel, data: mx.SceneData, robot_id: str, values: np.ndarray
) -> None:
    for name, value in zip(JOINT_NAMES, values, strict=True):
        joint = model.get_joint(f"{robot_id}_{name}")
        if joint is None:
            raise ValueError(f"Missing joint {robot_id}_{name}")
        joint.set_dof_pos(data, [float(value)])
    mx.forward_kinematic(model, data)


def _normalize_quaternion(value: np.ndarray, label: str) -> np.ndarray:
    quaternion = np.asarray(value, dtype=np.float64)
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all():
        raise ValueError(f"{label} must contain four finite values")
    norm = float(np.linalg.norm(quaternion))
    if norm < 1e-12:
        raise ValueError(f"{label} must have nonzero length")
    return quaternion / norm


def _slerp_shortest(
    start: np.ndarray, target: np.ndarray, fraction: float
) -> np.ndarray:
    """Interpolate unit xyzw quaternions over their shortest rotational arc."""
    start = _normalize_quaternion(start, "start quaternion")
    target = _normalize_quaternion(target, "target quaternion")
    dot = float(np.dot(start, target))
    if dot < 0.0:
        target = -target
        dot = -dot
    dot = min(1.0, dot)
    if dot > 0.9995:
        return _normalize_quaternion(
            start + fraction * (target - start), "interpolated quaternion"
        )
    angle = math.acos(dot)
    sin_angle = math.sin(angle)
    return (
        math.sin((1.0 - fraction) * angle) / sin_angle * start
        + math.sin(fraction * angle) / sin_angle * target
    )


def _quaternion_distance(start: np.ndarray, target: np.ndarray) -> float:
    start = _normalize_quaternion(start, "start quaternion")
    target = _normalize_quaternion(target, "target quaternion")
    dot = min(1.0, abs(float(np.dot(start, target))))
    return 2.0 * math.acos(dot)


def _finite_pose(values: Sequence[float], label: str) -> tuple[float, ...]:
    pose = tuple(float(value) for value in values)
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise ValueError(f"{label} must contain seven finite values")
    return pose


def _pose_matrix_xyzw(pose: Sequence[float]) -> np.ndarray:
    matrix = np.eye(4, dtype=np.float64)
    quaternion = _normalize_quaternion(np.asarray(pose[3:]), "pose quaternion")
    matrix[:3, :3] = quaternion_xyzw_to_matrix(quaternion)
    matrix[:3, 3] = pose[:3]
    return matrix


def _pose_xyzw(matrix: np.ndarray) -> np.ndarray:
    rotation = tuple(
        (float(row[0]), float(row[1]), float(row[2])) for row in matrix[:3, :3]
    )
    quaternion = rotation_matrix_to_quaternion_xyzw(rotation)
    return np.concatenate(
        (
            matrix[:3, 3],
            _normalize_quaternion(np.asarray(quaternion), "pose quaternion"),
        )
    )


def plan_move(
    model: mx.SceneModel,
    data: mx.SceneData,
    move: CartesianMove,
    *,
    base_pose_world: Sequence[float],
    tcp_link: str = "ur10e_tool0",
) -> dict[str, object]:
    """Solve a straight Cartesian path to a base-frame translation and orientation."""
    if move.sample_hz <= 0.0:
        raise ValueError("sample_hz must be positive")
    if move.speed_m_s <= 0.0 or move.acceleration_m_s2 <= 0.0:
        raise ValueError("linear speed and acceleration must be positive")
    if move.angular_speed_rad_s <= 0.0 or move.angular_acceleration_rad_s2 <= 0.0:
        raise ValueError("angular speed and acceleration must be positive")
    if not math.isfinite(move.max_duration_s) or move.max_duration_s <= 0.0:
        raise ValueError("max_duration_s must be finite and positive")
    delta = np.asarray(move.delta_xyz_m, dtype=np.float32)
    if delta.shape != (3,) or not np.isfinite(delta).all():
        raise ValueError("delta_xyz_m must contain three finite values")
    distance = float(np.linalg.norm(delta))
    formal_base_world = _pose_matrix_xyzw(
        _finite_pose(base_pose_world, "formal base world pose")
    )
    chain = mx.ik.IkChain(model, end_link=tcp_link, start_link="ur10e_base")
    links = {link.name: link.index for link in model.links}
    tcp_index = links.get(tcp_link)
    if tcp_index is None:
        raise ValueError(f"Missing TCP link {tcp_link}")
    tcp_world = np.asarray(model.get_link_poses(data)[tcp_index], dtype=np.float64)
    start_pose = _pose_xyzw(
        np.linalg.inv(formal_base_world) @ _pose_matrix_xyzw(tcp_world)
    )
    start_orientation = _normalize_quaternion(
        start_pose[3:], "measured start quaternion"
    )
    target_orientation = (
        start_orientation.copy()
        if move.target_orientation_xyzw is None
        else _normalize_quaternion(
            np.asarray(move.target_orientation_xyzw), "target_orientation_xyzw"
        )
    )
    angle = _quaternion_distance(start_orientation, target_orientation)
    if distance <= POSITION_NOOP_EPSILON_M:
        distance = 0.0
        delta = np.zeros(3, dtype=np.float32)
    if angle <= ORIENTATION_NOOP_EPSILON_RAD:
        angle = 0.0
        target_orientation = start_orientation.copy()
    linear_duration = (
        trapezoid_duration(distance, move.speed_m_s, move.acceleration_m_s2)
        if distance > 1e-12
        else 0.0
    )
    angular_duration = (
        trapezoid_duration(
            angle, move.angular_speed_rad_s, move.angular_acceleration_rad_s2
        )
        if angle > 1e-12
        else 0.0
    )
    nominal_duration = max(linear_duration, angular_duration)
    if nominal_duration > move.max_duration_s:
        raise ValueError(
            f"Cartesian motion exceeds {move.max_duration_s:.1f} s duration limit"
        )
    if nominal_duration == 0.0:
        return {
            "schema": "ursim.cartesian_trajectory.v2",
            "robot_id": "ur10e",
            "frame": "base",
            "tcp_link": tcp_link.removeprefix("ur10e_"),
            "start_pose_xyzw": start_pose.tolist(),
            "target_pose_xyzw": start_pose.tolist(),
            "delta_xyz_m": list(move.delta_xyz_m),
            "duration_s": 0.0,
            "sample_hz": move.sample_hz,
            "waypoints": [
                {
                    "accept_at_sim_time_s": 0.0,
                    "joint_target_rad": np.asarray(
                        chain.get_dof_pos(data), dtype=np.float64
                    )
                    .reshape(-1)
                    .tolist(),
                    "pose_xyzw": start_pose.tolist(),
                    "joint_velocity_rad_s": [0.0] * 6,
                    "joint_acceleration_rad_s2": [0.0] * 6,
                    "ik_residual": 0.0,
                }
            ],
        }
    count = max(1, math.ceil(nominal_duration * move.sample_hz))
    duration = count / move.sample_hz
    target_pose = start_pose.copy()
    target_pose[:3] += delta
    target_pose[3:] = target_orientation
    solver = mx.ik.DlsSolver(max_iter=200, tolerance=1e-5, damping=1e-3)
    samples: list[dict[str, object]] = []
    last_q = np.asarray(chain.get_dof_pos(data), dtype=np.float64).reshape(-1)
    for index in range(count + 1):
        time_s = duration * index / count
        if distance > 1e-12:
            linear_profile_time = time_s * linear_duration / duration
            fraction = (
                profile_distance(
                    linear_profile_time,
                    linear_duration,
                    distance,
                    move.speed_m_s,
                    move.acceleration_m_s2,
                )
                / distance
            )
        else:
            fraction = 0.0
        pose = start_pose.copy()
        pose[:3] = start_pose[:3] + fraction * delta
        if angle > 1e-12:
            angular_profile_time = time_s * angular_duration / duration
            angular_distance = profile_distance(
                angular_profile_time,
                angular_duration,
                angle,
                move.angular_speed_rad_s,
                move.angular_acceleration_rad_s2,
            )
            pose[3:] = _slerp_shortest(
                start_orientation, target_orientation, angular_distance / angle
            )
        else:
            pose[3:] = target_orientation
        pose_world = _pose_xyzw(formal_base_world @ _pose_matrix_xyzw(pose))
        solution = np.asarray(
            solver.solve(chain, data, pose_world), dtype=np.float64
        ).reshape(-1)
        if solution.size < 8:
            raise RuntimeError("MotrixSim IK returned an invalid solution")
        residual = float(solution[1])
        q = solution[2:]
        if residual > 1e-3:
            raise RuntimeError(
                f"IK residual {residual:.6g} exceeds 1e-3 at t={time_s:.6g}s"
            )
        _set_chain_position(model, data, "ur10e", q)
        if not np.all(np.isfinite(q)):
            raise RuntimeError("IK returned non-finite joint positions")
        samples.append(
            {
                "accept_at_sim_time_s": time_s,
                "joint_target_rad": q.tolist(),
                "pose_xyzw": pose.tolist(),
                "ik_residual": residual,
            }
        )
        last_q = q
    positions = np.asarray(
        [sample["joint_target_rad"] for sample in samples], dtype=np.float64
    )
    sample_dt = duration / count
    velocities = np.zeros_like(positions)
    accelerations = np.zeros_like(positions)
    velocities[1:-1] = (positions[2:] - positions[:-2]) / (2.0 * sample_dt)
    accelerations[1:-1] = (positions[2:] - 2.0 * positions[1:-1] + positions[:-2]) / (
        sample_dt * sample_dt
    )
    accelerations[0] = 2.0 * (positions[1] - positions[0]) / (sample_dt * sample_dt)
    accelerations[-1] = 0.0
    for sample, velocity, acceleration in zip(
        samples, velocities, accelerations, strict=True
    ):
        sample["joint_velocity_rad_s"] = velocity.tolist()
        sample["joint_acceleration_rad_s2"] = acceleration.tolist()
    _set_chain_position(model, data, "ur10e", last_q)
    return {
        "schema": "ursim.cartesian_trajectory.v2",
        "robot_id": "ur10e",
        "frame": "base",
        "tcp_link": tcp_link.removeprefix("ur10e_"),
        "start_pose_xyzw": start_pose.tolist(),
        "target_pose_xyzw": target_pose.tolist(),
        "delta_xyz_m": list(move.delta_xyz_m),
        "start_orientation_xyzw": start_orientation.tolist(),
        "target_orientation_xyzw": target_orientation.tolist(),
        "angular_acceleration_rad_s2": move.angular_acceleration_rad_s2,
        "angular_speed_rad_s": move.angular_speed_rad_s,
        "acceleration_m_s2": move.acceleration_m_s2,
        "speed_m_s": move.speed_m_s,
        "duration_s": duration,
        "sample_hz": move.sample_hz,
        "waypoints": samples,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--delta", nargs=3, type=float, required=True, metavar=("X", "Y", "Z")
    )
    parser.add_argument("--acceleration", type=float, default=DEFAULT_ACCELERATION)
    parser.add_argument("--speed", type=float, default=DEFAULT_SPEED)
    parser.add_argument("--sample-hz", type=float, default=10.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    model, data = build_scene(actuation_mode="torque")
    result = plan_move(
        model,
        data,
        CartesianMove(tuple(args.delta), args.acceleration, args.speed, args.sample_hz),
        base_pose_world=resolve_controller_base_pose_world("ur10e"),
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"Saved Cartesian trajectory: {args.output.resolve().relative_to(ROOT)}")


if __name__ == "__main__":
    main()
