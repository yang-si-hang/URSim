"""Compiled-model inverse dynamics for UR robot arms and attached payloads."""

from collections.abc import Sequence
from dataclasses import dataclass

import motrixsim as mx
import numpy as np

from scripts.control_ur10e import (
    IK_CHAIN_LINKS,
    JOINT_NAMES,
    GravityCompensationChain,
    RobotId,
    load_computed_torque_pd_gains,
    read_joint_state,
    set_joint_torques,
)
from scripts.transforms import quaternion_xyzw_to_matrix

MovingLink = tuple[mx.Link, mx.ik.IkChain, float, np.ndarray, np.ndarray]


@dataclass(frozen=True)
class InverseDynamicsModel:
    """Mass properties and kinematic chains for the articulated UR10e subtree."""

    moving_links: tuple[MovingLink, ...]
    armature_kg_m2: tuple[float, ...]
    robot_id: RobotId = "ur10e"


def build_inverse_dynamics_model(
    model: mx.SceneModel, robot_id: RobotId = "ur10e"
) -> InverseDynamicsModel:
    """Capture compiled spatial inertias for one robot subtree and its payload."""
    base_link_name = f"{robot_id}_{IK_CHAIN_LINKS[robot_id][0]}"
    root = model.get_link(base_link_name)
    if root is None:
        raise ValueError(f"Missing {robot_id} base link")

    descendants: list[mx.Link] = []
    for link in model.links:
        ancestor: mx.Link | None = link
        while ancestor is not None and ancestor.index != root.index:
            ancestor = ancestor.parent
        if ancestor is not None:
            descendants.append(link)

    low_model = model.low
    low_indices = sorted(
        {
            int(low_model.link_low_maps[link.index].index)
            for link in descendants
            if low_model.link_low_maps[link.index].ty == "link"
        }
    )
    low_inertias = low_model.link_inertias
    moving_links: list[MovingLink] = []
    for low_index in low_indices:
        offset = low_index * 10
        spatial_inertia = np.asarray(
            low_inertias[offset : offset + 10], dtype=np.float64
        )
        mass = float(spatial_inertia[0])
        if mass <= 0.0:
            continue
        if not np.all(np.isfinite(spatial_inertia)):
            raise ValueError(f"Compiled spatial inertia {low_index} is non-finite")

        candidates = [
            link
            for link in descendants
            if low_model.link_low_maps[link.index].ty == "link"
            and int(low_model.link_low_maps[link.index].index) == low_index
        ]
        if not candidates:
            raise ValueError(f"No high-level link maps to compiled inertia {low_index}")
        link = min(
            candidates,
            key=lambda candidate: (
                float(
                    np.linalg.norm(
                        low_model.link_low_maps[candidate.index].l2h_transform[:3]
                    )
                )
                + float(
                    np.linalg.norm(
                        low_model.link_low_maps[candidate.index].l2h_transform[3:6]
                    )
                )
            ),
        )
        frame_transform = np.asarray(
            low_model.link_low_maps[link.index].l2h_transform, dtype=np.float64
        )
        rotation_high_to_low = quaternion_xyzw_to_matrix(frame_transform[3:7])
        translation_high_to_low = frame_transform[:3]
        com_low = spatial_inertia[1:4] / mass
        com_high = rotation_high_to_low.T @ (com_low - translation_high_to_low)
        ixx, ixy, ixz, iyy, iyz, izz = spatial_inertia[4:10]
        inertia_origin = np.asarray(
            ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz)),
            dtype=np.float64,
        )
        inertia_com = inertia_origin - mass * (
            (com_low @ com_low) * np.eye(3) - np.outer(com_low, com_low)
        )
        inertia_high = rotation_high_to_low.T @ inertia_com @ rotation_high_to_low
        chain = mx.ik.IkChain(
            model,
            end_link=str(link.name),
            start_link=base_link_name,
        )
        if chain.num_dof_vel < 1 or chain.num_dof_vel > 8:
            raise ValueError(f"Unexpected DoF count for {robot_id} link {link.name}")
        moving_links.append((link, chain, mass, com_high, inertia_high))

    armature: list[float] = []
    for joint_name in JOINT_NAMES:
        joint = model.get_joint(f"{robot_id}_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing {robot_id} joint {joint_name}")
        armature.append(float(joint.armature))
    return InverseDynamicsModel(tuple(moving_links), tuple(armature), robot_id)


def mass_matrix(
    model: mx.SceneModel,
    data: mx.SceneData,
    dynamics_model: InverseDynamicsModel,
) -> np.ndarray:
    """Assemble one robot 6x6 mass matrix from compiled spatial inertias."""
    result = np.zeros((6, 6), dtype=np.float64)
    for link, chain, mass, com_local, inertia_local in dynamics_model.moving_links:
        jacobian = np.asarray(
            chain.get_end_point_jac(data, com_local), dtype=np.float64
        )
        if jacobian.ndim != 2 or jacobian.shape[0] != 6 or jacobian.shape[1] > 8:
            raise ValueError(f"Invalid COM Jacobian for {link.name}")
        angular = np.zeros((3, 6), dtype=np.float64)
        linear = np.zeros((3, 6), dtype=np.float64)
        columns = min(jacobian.shape[1], 6)
        angular[:, :columns] = jacobian[:3, :columns]
        linear[:, :columns] = jacobian[3:, :columns]
        rotation_world = np.asarray(
            model.get_link_rotation_mats(data, indices=[link.index])[0],
            dtype=np.float64,
        )
        inertia_world = rotation_world @ inertia_local @ rotation_world.T
        result += mass * linear.T @ linear + angular.T @ inertia_world @ angular

    result += np.diag(dynamics_model.armature_kg_m2)
    result = 0.5 * (result + result.T)
    if not np.all(np.isfinite(result)):
        raise ValueError("Computed robot mass matrix is non-finite")
    if float(np.linalg.eigvalsh(result)[0]) <= 0.0:
        raise ValueError("Computed robot mass matrix is not positive definite")
    return result


def _cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Cross product for single three-vectors."""
    ax, ay, az = a
    bx, by, bz = b
    return np.array((ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx))


class RneaSolver:
    """Fixed-base inverse dynamics sharing geometry across a dual solve."""

    def __init__(self, model: mx.SceneModel, dynamics: InverseDynamicsModel) -> None:
        self.model = model
        robot_id = dynamics.robot_id
        root = model.get_link(f"{robot_id}_{IK_CHAIN_LINKS[robot_id][0]}")
        if root is None:
            raise ValueError(f"Missing {robot_id} root")
        joints = {}
        position_indices = []
        for index, name in enumerate(JOINT_NAMES):
            joint = model.get_joint(f"{robot_id}_{name}")
            if joint is None:
                raise ValueError(f"Missing {robot_id} joint {name}")
            joints[joint.link_index] = (index, np.asarray(joint.axis, dtype=np.float64))
            position_indices.append(joint.dof_pos_index)

        indices = [root.index]
        parents = [-1]
        pending = [root]
        while pending:
            link = pending.pop()
            parent_index = indices.index(link.index)
            for child in link.children:
                indices.append(child.index)
                parents.append(parent_index)
                pending.append(child)

        self.indices = indices
        self.parents = np.asarray(parents)
        self.active = tuple(joints.get(index) for index in indices)
        self.position_indices = position_indices
        self.armature = np.asarray(dynamics.armature_kg_m2)
        bodies = {
            link.index: (mass, com, inertia)
            for link, _, mass, com, inertia in dynamics.moving_links
        }
        empty_body = (0.0, np.zeros(3), np.zeros((3, 3)))
        masses, centers, inertias = zip(
            *(bodies.get(index, empty_body) for index in indices), strict=True
        )
        self.masses = np.asarray(masses)[:, None]
        self.centers = np.asarray(centers)
        self.inertias = np.asarray(inertias)

    def set_positions(self, data: mx.SceneData, position: Sequence[float]) -> None:
        """Update arm positions while preserving the auxiliary configuration."""
        if len(position) != 6 or not np.isfinite(position).all():
            raise ValueError("Expected six finite joint positions")
        positions = data.dof_pos.copy()
        positions[self.position_indices] = position
        data.set_dof_pos(positions, self.model)
        mx.forward_kinematic(self.model, data)

    def _geometry(self, data: mx.SceneData) -> tuple[np.ndarray, ...]:
        positions = np.asarray(
            self.model.get_link_poses(data, indices=self.indices), dtype=np.float64
        )[:, :3]
        rotation = np.asarray(
            self.model.get_link_rotation_mats(data, indices=self.indices),
            dtype=np.float64,
        )
        offsets = positions - positions[self.parents]
        centers = (rotation @ self.centers[..., None])[..., 0]
        inertias = rotation @ self.inertias @ rotation.transpose(0, 2, 1)
        axes = np.zeros_like(positions)
        for i, active in enumerate(self.active):
            if active is not None:
                axes[i] = rotation[i] @ active[1]
        return offsets, centers, inertias, axes

    def _solve(
        self,
        geometry: tuple[np.ndarray, ...],
        acceleration: Sequence[float],
        gravity: Sequence[float],
        velocity: Sequence[float],
    ) -> tuple[float, ...]:
        if len(acceleration) != 6 or len(velocity) != 6 or len(gravity) != 3:
            raise ValueError(
                "RNEA expects six joint velocities and accelerations and three gravity components"
            )
        offsets, centers, inertias, axes = geometry
        omega = np.zeros_like(offsets)
        alpha = np.zeros_like(offsets)
        linear = np.zeros_like(offsets)
        linear[0] = -np.asarray(gravity)
        moving = any(velocity)
        for i in range(1, len(self.indices)):
            parent = self.parents[i]
            linear[i] = linear[parent] + _cross(alpha[parent], offsets[i])
            if moving:
                linear[i] += _cross(omega[parent], _cross(omega[parent], offsets[i]))
            alpha[i] = alpha[parent]
            omega[i] = omega[parent]
            active = self.active[i]
            if active is not None:
                j = active[0]
                alpha[i] += axes[i] * acceleration[j]
                if moving:
                    relative = axes[i] * velocity[j]
                    alpha[i] += _cross(omega[parent], relative)
                    omega[i] += relative

        center_acc = linear + np.cross(alpha, centers)
        if moving:
            center_acc += np.cross(omega, np.cross(omega, centers))
        force = self.masses * center_acc
        moment = (inertias @ alpha[..., None])[..., 0] + np.cross(centers, force)
        if moving:
            moment += np.cross(omega, (inertias @ omega[..., None])[..., 0])

        torque = self.armature * acceleration
        for i in range(len(self.indices) - 1, 0, -1):
            active = self.active[i]
            if active is not None:
                torque[active[0]] += axes[i] @ moment[i]
            parent = self.parents[i]
            moment[parent] += moment[i] + _cross(offsets[i], force[i])
            force[parent] += force[i]
        if not np.isfinite(torque).all():
            raise ValueError("RNEA returned non-finite torque")
        return tuple(float(value) for value in torque)

    def torques(
        self,
        data: mx.SceneData,
        acceleration: Sequence[float],
        gravity: Sequence[float],
        velocity: Sequence[float],
    ) -> tuple[float, ...]:
        return self._solve(self._geometry(data), acceleration, gravity, velocity)

    def dual_torques(
        self,
        data: mx.SceneData,
        target_acceleration: Sequence[float],
        feedback_acceleration: Sequence[float],
        velocity: Sequence[float],
    ) -> tuple[tuple[float, ...], tuple[float, ...]]:
        geometry = self._geometry(data)
        return (
            self._solve(
                geometry, target_acceleration, self.model.options.gravity, velocity
            ),
            self._solve(geometry, feedback_acceleration, (0.0,) * 3, (0.0,) * 6),
        )


class URComputedTorque:
    """Online inverse dynamics and configured acceleration-space PD feedback."""

    def __init__(
        self,
        model: mx.SceneModel,
        data: mx.SceneData,
        gravity_chains: Sequence[GravityCompensationChain],
        robot_id: RobotId = "ur10e",
    ) -> None:
        self.model = model
        # Retain the controller factory signature for existing callers.
        del gravity_chains
        self.robot_id = robot_id
        self.kp, self.kd = load_computed_torque_pd_gains(robot_id)
        self.dynamics = build_inverse_dynamics_model(model, robot_id)
        self.solver = RneaSolver(model, self.dynamics)
        self.scratch = mx.SceneData(model)
        self.scratch.set_dof_pos(data.dof_pos, model)

    def torques(
        self,
        data: mx.SceneData,
        target_position: Sequence[float],
        target_velocity: Sequence[float] = (0.0,) * 6,
        target_acceleration: Sequence[float] = (0.0,) * 6,
    ) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Return dynamics and feedback torques before effort limiting."""
        q, v = read_joint_state(self.model, data, self.robot_id)
        if len(target_position) != 6 or len(target_velocity) != 6:
            raise ValueError("Expected six joint position and velocity targets")
        acceleration_feedback = self.kp * (
            np.asarray(target_position) - q
        ) + self.kd * (np.asarray(target_velocity) - v)
        self.solver.set_positions(self.scratch, q)
        return self.solver.dual_torques(
            self.scratch, target_acceleration, acceleration_feedback, v
        )


UR10eComputedTorque = URComputedTorque


def create_ur_computed_torque_controllers(
    model: mx.SceneModel,
    data: mx.SceneData,
    gravity_chains: dict[RobotId, Sequence[GravityCompensationChain]],
) -> dict[RobotId, URComputedTorque]:
    """Create the required online controller for each configured UR arm."""
    return {
        robot_id: URComputedTorque(
            model, data, gravity_chains[robot_id], robot_id=robot_id
        )
        for robot_id in ("ur10e", "ur3e")
    }


def apply_ur_computed_torque(
    model: mx.SceneModel,
    data: mx.SceneData,
    controller: URComputedTorque,
    robot_id: RobotId,
    target_position: Sequence[float],
    target_velocity: Sequence[float] = (0.0,) * 6,
    target_acceleration: Sequence[float] = (0.0,) * 6,
    *,
    torque_limits_nm: Sequence[float],
) -> tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
    """Compute, limit, and apply one robot's online computed-torque command."""
    if controller.robot_id != robot_id:
        raise ValueError(
            f"Controller for {controller.robot_id} cannot drive {robot_id}"
        )
    feedforward, feedback = controller.torques(
        data, target_position, target_velocity, target_acceleration
    )
    requested = tuple(ff + fb for ff, fb in zip(feedforward, feedback, strict=True))
    applied = set_joint_torques(model, data, robot_id, requested, torque_limits_nm)
    return feedforward, feedback, requested, applied
