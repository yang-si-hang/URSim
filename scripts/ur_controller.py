"""Unified UR position, Cartesian and admittance control pipeline."""

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import motrixsim as mx
import numpy as np

from scripts.control_ur10e import (
    IK_CHAIN_LINKS,
    JOINT_NAMES,
    ROBOT_IDS,
    GravityCompensationChain,
    RobotId,
    load_joint_effort_limits,
    set_joint_torques,
)
from scripts.inverse_dynamics import URComputedTorque
from scripts.transforms import quaternion_xyzw_to_matrix

ReferenceFrame = Literal["base", "tcp"]


@dataclass(frozen=True)
class JointReference:
    """Six-joint reference consumed by the computed-torque inner loop."""

    position_rad: tuple[float, ...]
    velocity_rad_s: tuple[float, ...] = (0.0,) * 6
    acceleration_rad_s2: tuple[float, ...] = (0.0,) * 6


@dataclass(frozen=True)
class CartesianReference:
    """Base-frame TCP pose as XYZ metres followed by an XYZ rotation vector."""

    pose_base: tuple[float, ...]


@dataclass(frozen=True)
class WrenchSample:
    """Gravity-compensated external TCP wrench sample."""

    sim_time_s: float
    force_n: tuple[float, ...]
    torque_nm: tuple[float, ...] = (0.0,) * 3
    frame: ReferenceFrame = "base"
    gravity_compensated: bool = True


@dataclass(frozen=True)
class ControlRequest:
    """One accepted reference and optional external wrench for one physics step."""

    sim_time_s: float
    reference: JointReference | CartesianReference
    external_wrench: WrenchSample | None = None


@dataclass(frozen=True)
class AdmittanceConfig:
    """Configuration for the translational Cartesian reference correction layer."""

    enabled: bool = False
    mass_kg: tuple[float, ...] = (2.0, 2.0, 2.0)
    damping_n_s_m: tuple[float, ...] = (40.0, 40.0, 40.0)
    stiffness_n_m: tuple[float, ...] = (200.0, 200.0, 200.0)
    low_pass_hz: float = 10.0
    deadband_n: float = 0.0
    max_displacement_m: tuple[float, ...] = (0.02, 0.02, 0.02)
    max_velocity_m_s: tuple[float, ...] = (0.2, 0.2, 0.2)
    max_acceleration_m_s2: tuple[float, ...] = (0.5, 0.5, 0.5)
    max_wrench_age_s: float = 0.02


@dataclass(frozen=True)
class ControlResult:
    """Diagnostics returned after one reference has been written to the actuator."""

    robot_id: RobotId
    joint_reference: JointReference
    nominal_cartesian_pose_base: tuple[float, ...] | None
    commanded_cartesian_pose_base: tuple[float, ...] | None
    admittance_offset_m: tuple[float, ...]
    wrench_force_base_n: tuple[float, ...] | None
    feedforward_torque_nm: tuple[float, ...]
    feedback_torque_nm: tuple[float, ...]
    requested_torque_nm: tuple[float, ...]
    applied_torque_nm: tuple[float, ...]
    saturated: tuple[bool, ...]


def _finite_vector(values: Sequence[float], size: int, label: str) -> tuple[float, ...]:
    if len(values) != size:
        raise ValueError(f"{label} must contain {size} values")
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{label} must contain finite values")
    return result


def _validate_joint_reference(reference: JointReference) -> None:
    _finite_vector(reference.position_rad, 6, "Joint position reference")
    _finite_vector(reference.velocity_rad_s, 6, "Joint velocity reference")
    _finite_vector(reference.acceleration_rad_s2, 6, "Joint acceleration reference")


def _validate_cartesian_reference(reference: CartesianReference) -> None:
    _finite_vector(reference.pose_base, 6, "Cartesian pose reference")


def _validate_config(config: AdmittanceConfig) -> None:
    for values, label in (
        (config.mass_kg, "mass_kg"),
        (config.damping_n_s_m, "damping_n_s_m"),
        (config.stiffness_n_m, "stiffness_n_m"),
        (config.max_displacement_m, "max_displacement_m"),
        (config.max_velocity_m_s, "max_velocity_m_s"),
        (config.max_acceleration_m_s2, "max_acceleration_m_s2"),
    ):
        numbers = _finite_vector(values, 3, f"admittance {label}")
        if any(value <= 0.0 for value in numbers):
            raise ValueError(f"admittance {label} must be positive")
    if not math.isfinite(config.low_pass_hz) or config.low_pass_hz < 0.0:
        raise ValueError("admittance low_pass_hz must be finite and non-negative")
    if not math.isfinite(config.deadband_n) or config.deadband_n < 0.0:
        raise ValueError("admittance deadband_n must be finite and non-negative")
    if not math.isfinite(config.max_wrench_age_s) or config.max_wrench_age_s < 0.0:
        raise ValueError("admittance max_wrench_age_s must be finite and non-negative")


class AdmittanceController:
    """Stateful translational admittance reference correction."""

    def __init__(self, config: AdmittanceConfig) -> None:
        _validate_config(config)
        self.config = config
        self._last_time_s: float | None = None
        self._filtered_force = np.zeros(3, dtype=np.float64)
        self._offset = np.zeros(3, dtype=np.float64)
        self._velocity = np.zeros(3, dtype=np.float64)

    def reset(self) -> None:
        self._last_time_s = None
        self._filtered_force.fill(0.0)
        self._offset.fill(0.0)
        self._velocity.fill(0.0)

    def update(
        self, sim_time_s: float, force_base_n: Sequence[float]
    ) -> tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
        force = np.asarray(_finite_vector(force_base_n, 3, "Base-frame force"))
        if not math.isfinite(sim_time_s):
            raise ValueError("Admittance simulation time must be finite")
        if self._last_time_s is None:
            self._filtered_force = force
            self._last_time_s = sim_time_s
            return (0.0,) * 3, (0.0,) * 3, (0.0,) * 3
        dt = sim_time_s - self._last_time_s
        if dt <= 0.0:
            raise ValueError("Admittance simulation time must increase")

        if self.config.low_pass_hz == 0.0:
            alpha = 1.0
        else:
            alpha = 1.0 - math.exp(-2.0 * math.pi * self.config.low_pass_hz * dt)
        self._filtered_force += alpha * (force - self._filtered_force)
        deadband = self.config.deadband_n
        effective_force = np.sign(self._filtered_force) * np.maximum(
            np.abs(self._filtered_force) - deadband, 0.0
        )
        mass = np.asarray(self.config.mass_kg, dtype=np.float64)
        damping = np.asarray(self.config.damping_n_s_m, dtype=np.float64)
        stiffness = np.asarray(self.config.stiffness_n_m, dtype=np.float64)
        acceleration = (
            effective_force - damping * self._velocity - stiffness * self._offset
        ) / mass
        acceleration = np.clip(
            acceleration,
            -np.asarray(self.config.max_acceleration_m_s2),
            np.asarray(self.config.max_acceleration_m_s2),
        )
        self._velocity += dt * acceleration
        velocity_limit = np.asarray(self.config.max_velocity_m_s, dtype=np.float64)
        self._velocity = np.clip(self._velocity, -velocity_limit, velocity_limit)
        self._offset += dt * self._velocity
        displacement_limit = np.asarray(
            self.config.max_displacement_m, dtype=np.float64
        )
        clipped_offset = np.clip(self._offset, -displacement_limit, displacement_limit)
        outward = (clipped_offset != self._offset) & (
            clipped_offset * self._velocity > 0.0
        )
        self._offset = clipped_offset
        self._velocity[outward] = 0.0
        self._last_time_s = sim_time_s
        return (
            tuple(float(value) for value in self._offset),
            tuple(float(value) for value in self._velocity),
            tuple(float(value) for value in acceleration),
        )


def _rotation_vector_to_quaternion_xyzw(rotation_vector: Sequence[float]) -> np.ndarray:
    vector = np.asarray(_finite_vector(rotation_vector, 3, "Rotation vector"))
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.asarray((0.0, 0.0, 0.0, 1.0), dtype=np.float64)
    axis = vector / angle
    half = 0.5 * angle
    return np.asarray(
        (
            axis[0] * math.sin(half),
            axis[1] * math.sin(half),
            axis[2] * math.sin(half),
            math.cos(half),
        ),
        dtype=np.float64,
    )


class _CartesianPositionAdapter:
    """Convert corrected Cartesian targets into continuous joint references."""

    def __init__(
        self,
        model: mx.SceneModel,
        data: mx.SceneData,
        robot_id: RobotId,
        tcp_link: str,
        base_pose_world: Sequence[float] | None,
    ) -> None:
        base_link = f"{robot_id}_{IK_CHAIN_LINKS[robot_id][0]}"
        self.model = model
        self.robot_id = robot_id
        if base_pose_world is None:
            raise ValueError("Cartesian IK requires an explicit formal base world pose")
        base_pose = _finite_vector(base_pose_world, 7, "Cartesian base world pose")
        self.base_position_world = np.asarray(base_pose[:3])
        self.base_quaternion_world = np.asarray(base_pose[3:])
        if not math.isclose(
            float(np.linalg.norm(self.base_quaternion_world)), 1.0, abs_tol=1e-6
        ):
            raise ValueError("Cartesian base quaternion must have unit norm")
        self.base_rotation_world = quaternion_xyzw_to_matrix(base_pose[3:])
        self.chain = mx.ik.IkChain(model, end_link=tcp_link, start_link=base_link)
        if self.chain.num_dof_pos != 6 or self.chain.num_dof_vel != 6:
            raise ValueError(f"Cartesian control for {robot_id} requires six DoFs")
        self.solver = mx.ik.DlsSolver(max_iter=200, tolerance=1e-5, damping=1e-3)
        self.scratch = mx.SceneData(model)
        self._copy_data(data)
        self._last_q: tuple[float, ...] | None = None
        self._last_time_s: float | None = None

    def _copy_data(self, data: mx.SceneData) -> None:
        self.scratch.set_dof_pos(np.asarray(data.dof_pos).copy(), self.model)
        self.scratch.set_dof_vel(np.asarray(data.dof_vel).copy())
        self.scratch.actuator_ctrls = np.asarray(data.actuator_ctrls).copy()
        mx.forward_kinematic(self.model, self.scratch)

    def reset(self) -> None:
        self._last_q = None
        self._last_time_s = None

    def measured_pose_xyzw(self, data: mx.SceneData) -> tuple[float, ...]:
        pose = np.asarray(
            self.chain.get_end_effector_pose(data), dtype=np.float64
        ).reshape(-1)
        if pose.size != 7 or not np.all(np.isfinite(pose)):
            raise ValueError("MotrixSim returned an invalid TCP pose")
        return tuple(float(value) for value in pose)

    def to_joint_reference(
        self,
        data: mx.SceneData,
        reference: CartesianReference,
        sim_time_s: float,
    ) -> JointReference:
        _validate_cartesian_reference(reference)
        self._copy_data(data)
        target = np.asarray(reference.pose_base[:3], dtype=np.float64)
        quaternion = _rotation_vector_to_quaternion_xyzw(reference.pose_base[3:])
        base_vector = self.base_quaternion_world[:3]
        target_vector = quaternion[:3]
        base_scalar = self.base_quaternion_world[3]
        target_scalar = quaternion[3]
        quaternion_world = np.append(
            base_scalar * target_vector
            + target_scalar * base_vector
            + np.cross(base_vector, target_vector),
            base_scalar * target_scalar - np.dot(base_vector, target_vector),
        )
        target_pose = np.concatenate(
            (
                self.base_position_world + self.base_rotation_world @ target,
                quaternion_world,
            )
        )
        solution = np.asarray(
            self.solver.solve(self.chain, self.scratch, target_pose), dtype=np.float64
        ).reshape(-1)
        if solution.size != 8 or not np.all(np.isfinite(solution)):
            raise ValueError("MotrixSim returned an invalid Cartesian IK solution")
        residual = float(solution[1])
        if residual > 1e-3:
            raise ValueError(f"Cartesian IK residual {residual:.6g} exceeds 1e-3")
        position = tuple(float(value) for value in solution[2:])
        if self._last_time_s is None:
            velocity = (0.0,) * 6
        else:
            dt = sim_time_s - self._last_time_s
            if dt <= 0.0:
                raise ValueError("Cartesian reference simulation time must increase")
            if self._last_q is None:
                raise RuntimeError("Cartesian reference history is incomplete")
            velocity = tuple(
                (current - previous) / dt
                for current, previous in zip(position, self._last_q, strict=True)
            )
        for joint_name, value in zip(JOINT_NAMES, position, strict=True):
            joint = self.model.get_joint(f"{self.robot_id}_{joint_name}")
            if joint is None:
                raise ValueError(f"Missing joint {self.robot_id}_{joint_name}")
            lower, upper = np.asarray(joint.range, dtype=np.float64).reshape(-1)
            if value < lower or value > upper:
                raise ValueError(
                    f"Cartesian IK target for {joint_name} is outside [{lower}, {upper}]"
                )
        self._last_q = position
        self._last_time_s = sim_time_s
        return JointReference(position, velocity, (0.0,) * 6)


class URController:
    """One public execution path for joint, Cartesian and admittance references."""

    def __init__(
        self,
        model: mx.SceneModel,
        data: mx.SceneData,
        gravity_chains: Sequence[GravityCompensationChain],
        robot_id: RobotId,
        *,
        tcp_link: str | None = None,
        admittance_config: AdmittanceConfig | None = None,
        cartesian_base_pose_world: Sequence[float] | None = None,
    ) -> None:
        config = AdmittanceConfig() if admittance_config is None else admittance_config
        if config.enabled and tcp_link is None:
            raise ValueError("Enabled admittance requires an explicit TCP link")
        if tcp_link is not None and cartesian_base_pose_world is None:
            raise ValueError(
                "Cartesian control requires an explicit formal base world pose"
            )
        self.robot_id = robot_id
        self.computed_torque = URComputedTorque(
            model, data, gravity_chains, robot_id=robot_id
        )
        self.torque_limits_nm = load_joint_effort_limits(robot_id)
        self.admittance = AdmittanceController(config)
        self._cartesian = (
            None
            if tcp_link is None
            else _CartesianPositionAdapter(
                model, data, robot_id, tcp_link, cartesian_base_pose_world
            )
        )
        self._last_step_time_s: float | None = None
        self._faulted = False
        self.model = model
        self.data = data

    @property
    def admittance_enabled(self) -> bool:
        return self.admittance.config.enabled

    def reset(self) -> None:
        self.admittance.reset()
        if self._cartesian is not None:
            self._cartesian.reset()
        self._last_step_time_s = None
        self._faulted = False

    def _wrench_in_base(
        self, wrench: WrenchSample, measured_pose_xyzw: Sequence[float]
    ) -> tuple[float, ...]:
        if not wrench.gravity_compensated:
            raise ValueError("External wrench must be gravity compensated")
        force = _finite_vector(wrench.force_n, 3, "External force")
        _finite_vector(wrench.torque_nm, 3, "External torque")
        if wrench.frame == "base":
            return force
        if wrench.frame != "tcp" or self._cartesian is None:
            raise ValueError(f"Unsupported external wrench frame: {wrench.frame}")
        rotation = self._cartesian.base_rotation_world.T @ quaternion_xyzw_to_matrix(
            measured_pose_xyzw[3:]
        )
        return tuple(float(value) for value in rotation @ np.asarray(force))

    def step(self, request: ControlRequest) -> ControlResult:
        if self._faulted:
            raise RuntimeError("UR controller is faulted; call reset() before reuse")
        if not math.isfinite(request.sim_time_s):
            raise ValueError("Control simulation time must be finite")
        if (
            self._last_step_time_s is not None
            and request.sim_time_s <= self._last_step_time_s
        ):
            raise ValueError("Control simulation time must increase")
        nominal_pose: tuple[float, ...] | None = None
        commanded_pose: tuple[float, ...] | None = None
        offset = (0.0,) * 3
        force_base: tuple[float, ...] | None = None
        try:
            if isinstance(request.reference, JointReference):
                if request.external_wrench is not None:
                    raise ValueError("External wrench requires a Cartesian reference")
                _validate_joint_reference(request.reference)
                joint_reference = request.reference
            elif isinstance(request.reference, CartesianReference):
                if self._cartesian is None:
                    raise ValueError("Cartesian control requires a configured TCP link")
                _validate_cartesian_reference(request.reference)
                nominal_pose = request.reference.pose_base
                commanded = np.asarray(nominal_pose, dtype=np.float64)
                if self.admittance_enabled:
                    wrench = request.external_wrench
                    if wrench is None:
                        raise ValueError(
                            "Enabled admittance requires an external wrench"
                        )
                    age = request.sim_time_s - wrench.sim_time_s
                    if age < 0.0 or age > self.admittance.config.max_wrench_age_s:
                        raise ValueError(
                            "External wrench sample is stale or from the future"
                        )
                    measured_pose = self._cartesian.measured_pose_xyzw(self.data)
                    force_base = self._wrench_in_base(wrench, measured_pose)
                    offset, _, _ = self.admittance.update(
                        request.sim_time_s, force_base
                    )
                    commanded[:3] += np.asarray(offset)
                elif request.external_wrench is not None:
                    raise ValueError(
                        "External wrench supplied while admittance is disabled"
                    )
                commanded_pose = tuple(float(value) for value in commanded)
                joint_reference = self._cartesian.to_joint_reference(
                    self.data,
                    CartesianReference(commanded_pose),
                    request.sim_time_s,
                )
            else:
                raise TypeError("Unsupported UR control reference")

            feedforward, feedback = self.computed_torque.torques(
                self.data,
                joint_reference.position_rad,
                joint_reference.velocity_rad_s,
                joint_reference.acceleration_rad_s2,
            )
            requested = tuple(
                ff + fb for ff, fb in zip(feedforward, feedback, strict=True)
            )
            applied = set_joint_torques(
                self.model,
                self.data,
                self.robot_id,
                requested,
                self.torque_limits_nm,
            )
            self._last_step_time_s = request.sim_time_s
            return ControlResult(
                robot_id=self.robot_id,
                joint_reference=joint_reference,
                nominal_cartesian_pose_base=nominal_pose,
                commanded_cartesian_pose_base=commanded_pose,
                admittance_offset_m=offset,
                wrench_force_base_n=force_base,
                feedforward_torque_nm=feedforward,
                feedback_torque_nm=feedback,
                requested_torque_nm=requested,
                applied_torque_nm=applied,
                saturated=tuple(
                    abs(requested_value - applied_value) > 1e-9
                    for requested_value, applied_value in zip(
                        requested, applied, strict=True
                    )
                ),
            )
        except (RuntimeError, ValueError, TypeError):
            self._faulted = True
            raise


def create_ur_controllers(
    model: mx.SceneModel,
    data: mx.SceneData,
    gravity_chains: dict[RobotId, Sequence[GravityCompensationChain]],
    *,
    tcp_links: dict[RobotId, str] | None = None,
    admittance_configs: dict[RobotId, AdmittanceConfig] | None = None,
    cartesian_base_poses_world: dict[RobotId, Sequence[float]] | None = None,
) -> dict[RobotId, URController]:
    """Create one unified public controller for each configured UR arm."""
    configured_tcp_links = {} if tcp_links is None else tcp_links
    configured_admittance = {} if admittance_configs is None else admittance_configs
    configured_base_poses = (
        {} if cartesian_base_poses_world is None else cartesian_base_poses_world
    )
    return {
        robot_id: URController(
            model,
            data,
            gravity_chains[robot_id],
            robot_id,
            tcp_link=configured_tcp_links.get(robot_id),
            admittance_config=configured_admittance.get(robot_id),
            cartesian_base_pose_world=configured_base_poses.get(robot_id),
        )
        for robot_id in ROBOT_IDS
    }


class URWorkcellStepper:
    """Bind one scene and its UR10e/UR3e controllers for paired physics steps."""

    def __init__(
        self,
        model: mx.SceneModel,
        data: mx.SceneData,
        controllers: dict[RobotId, URController],
    ) -> None:
        if set(controllers) != set(ROBOT_IDS):
            raise ValueError("Workcell stepper requires exactly both UR controllers")
        for robot_id in ROBOT_IDS:
            controller = controllers[robot_id]
            if controller.robot_id != robot_id:
                raise ValueError(f"Controller identity does not match {robot_id}")
            if controller.model is not model or controller.data is not data:
                raise ValueError(f"Controller {robot_id} belongs to a different scene")
        self._model = model
        self._data = data
        self._ur10e_controller = controllers["ur10e"]
        self._ur3e_controller = controllers["ur3e"]

    def step_ur_workcell(
        self,
        *,
        sim_time_s: float,
        ur10e_reference: JointReference | CartesianReference,
        ur3e_reference: JointReference | CartesianReference,
        ur10e_external_wrench: WrenchSample | None = None,
        ur3e_external_wrench: WrenchSample | None = None,
    ) -> dict[RobotId, ControlResult]:
        """Update both bound controllers and advance exactly one physics step."""
        requests = (
            ControlRequest(sim_time_s, ur10e_reference, ur10e_external_wrench),
            ControlRequest(sim_time_s, ur3e_reference, ur3e_external_wrench),
        )
        results: dict[RobotId, ControlResult] = {
            "ur10e": self._ur10e_controller.step(requests[0]),
            "ur3e": self._ur3e_controller.step(requests[1]),
        }
        mx.step(self._model, self._data)
        return results


__all__ = [
    "AdmittanceConfig",
    "AdmittanceController",
    "CartesianReference",
    "ControlRequest",
    "ControlResult",
    "JointReference",
    "URController",
    "URWorkcellStepper",
    "WrenchSample",
    "create_ur_controllers",
]
