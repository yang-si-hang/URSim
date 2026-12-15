"""Virtual flange contact-wrench sampling for the assembled UR10e workcell."""

import math
from collections.abc import Iterator
from dataclasses import dataclass

import motrixsim as mx
import numpy as np

from scripts.ur_controller import WrenchSample


@dataclass(frozen=True)
class ContactWrenchReading:
    """One completed-step flange reading, expressed in active TCP axes."""

    sim_time_s: float
    force_tcp_n: tuple[float, float, float]
    torque_flange_tcp_nm: tuple[float, float, float]
    force_world_n: tuple[float, float, float]
    torque_flange_world_nm: tuple[float, float, float]
    upstream_contact_geom_pairs: tuple[tuple[str, str], ...]
    valid_for_admittance: bool
    internal_contact_geom_pairs: tuple[tuple[str, str], ...] = ()
    torque_may_have_residual: bool = False

    def tcp_wrench_sample(
        self,
        flange_position_world: np.ndarray,
        tcp_pose_world_xyzw: np.ndarray,
        ur_base_rotation_world: np.ndarray,
    ) -> WrenchSample:
        """Move the flange moment to TCP and express the wrench in UR base axes."""
        if not self.valid_for_admittance:
            reason = (
                "Tool-to-upstream contact"
                if self.upstream_contact_geom_pairs
                else "Mixed internal and external tool contacts"
            )
            raise ValueError(f"{reason} invalidates this admittance wrench sample")
        force_world = np.asarray(self.force_world_n, dtype=np.float64)
        flange_moment_world = np.asarray(self.torque_flange_world_nm, dtype=np.float64)
        tcp_position_world = tcp_pose_world_xyzw[:3]
        tcp_moment_world = flange_moment_world + np.cross(
            flange_position_world - tcp_position_world, force_world
        )
        base_from_world = ur_base_rotation_world.T
        force_base = base_from_world @ force_world
        moment_base = base_from_world @ tcp_moment_world
        return WrenchSample(
            sim_time_s=self.sim_time_s,
            force_n=tuple(float(value) for value in force_base),
            torque_nm=tuple(float(value) for value in moment_base),
            frame="base",
            gravity_compensated=True,
        )


def aggregate_link_contact_wrenches(
    center_positions_world: np.ndarray,
    forces_world: np.ndarray,
    moments_at_centers_world: np.ndarray,
    measurement_position_world: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Sum link contact wrenches after shifting each moment to one point."""
    positions = np.asarray(center_positions_world, dtype=np.float64)
    forces = np.asarray(forces_world, dtype=np.float64)
    moments = np.asarray(moments_at_centers_world, dtype=np.float64)
    point = np.asarray(measurement_position_world, dtype=np.float64)
    if positions.ndim != 2 or positions.shape[1] != 3:
        raise ValueError("Center positions must have shape (N, 3)")
    if forces.shape != positions.shape or moments.shape != positions.shape:
        raise ValueError("Contact force and moment arrays must match center positions")
    if point.shape != (3,) or not all(
        np.isfinite(values).all() for values in (positions, forces, moments, point)
    ):
        raise ValueError("Contact wrench inputs must be finite three-vectors")
    return forces.sum(axis=0), (moments + np.cross(positions - point, forces)).sum(
        axis=0
    )


class ContactWrenchSensor:
    """Aggregate contact reports over the built wrist-fixture subtree."""

    def __init__(
        self,
        model: mx.SceneModel,
        *,
        flange_link_name: str = "ur10e_flange",
        fixture_root_suffix: str = "gemini336_wrist_fixture",
        base_link_name: str = "ur10e_base",
    ) -> None:
        self.model = model
        flange = model.get_link(flange_link_name)
        base = model.get_link(base_link_name)
        if flange is None or base is None:
            raise ValueError("UR10e flange or base link is missing from built model")
        roots = [
            child
            for child in flange.children
            if child.name is not None and child.name.endswith(fixture_root_suffix)
        ]
        if len(roots) != 1:
            raise ValueError(
                "Expected one flange-mounted wrist fixture in assembled topology"
            )
        self.flange = flange
        self.fixture_root = roots[0]
        self.tool_links = tuple(
            sorted(self._subtree(self.fixture_root), key=lambda link: link.index)
        )
        link_names = {link.name for link in self.tool_links if link.name is not None}
        if not any("camera_link" in name for name in link_names) or not any(
            "robotiq_base_mount" in name for name in link_names
        ):
            raise ValueError(
                "Wrist fixture subtree does not contain its camera and gripper"
            )
        self.tool_link_ids = tuple(link.index for link in self.tool_links)
        tool_link_id_set = set(self.tool_link_ids)
        robot_link_ids = {link.index for link in self._subtree(base)}
        if flange.index not in robot_link_ids:
            raise ValueError("Flange must be in the selected UR base subtree")
        self._upstream_link_ids = robot_link_ids - tool_link_id_set
        self.tool_geoms = tuple(
            geom
            for geom in model.geoms
            if not geom.visual_only
            and geom.link is not None
            and geom.link.index in tool_link_id_set
        )
        self.tool_geom_ids = frozenset(geom.index for geom in self.tool_geoms)
        if not self.tool_geoms:
            raise ValueError("Wrist fixture subtree contains no collision geometries")

    @staticmethod
    def _subtree(root: mx.Link) -> tuple[mx.Link, ...]:
        links: list[mx.Link] = []
        pending = [root]
        while pending:
            current = pending.pop()
            links.append(current)
            pending.extend(reversed(current.children))
        return tuple(links)

    def enable_reports(self) -> None:
        """Enable force and geom-pair reports before the first physics step."""
        self.model.reports.contact_forces = True
        self.model.reports.contacting_geoms = True

    def _tool_contacts(self, data: mx.SceneData) -> Iterator[tuple[mx.Geom, mx.Geom]]:
        query = self.model.get_contact_query(data)
        for tool_geom in self.tool_geoms:
            for other_index in query.contacting_geoms(tool_geom):
                other = self.model.geoms[int(other_index)]
                if (
                    other.index not in self.tool_geom_ids
                    or tool_geom.index < other.index
                ):
                    yield tool_geom, other

    def contacting_tool_geom_pairs(
        self, data: mx.SceneData
    ) -> tuple[tuple[str, str], ...]:
        """Return all reported contacts for tool geoms, including diagnostics."""
        pairs = {
            (self._geom_label(tool), self._geom_label(other))
            for tool, other in self._tool_contacts(data)
            if other.index not in self.tool_geom_ids
        }
        return tuple(sorted(pairs))

    @staticmethod
    def _geom_label(geom: mx.Geom) -> str:
        return geom.name if isinstance(geom.name, str) else f"geom[{geom.index}]"

    @staticmethod
    def _vector3(value: object, label: str) -> np.ndarray:
        result = np.asarray(value, dtype=np.float64)
        if result.shape != (3,) or not np.isfinite(result).all():
            raise ValueError(f"{label} must be a finite three-vector")
        return result

    def sample(
        self,
        data: mx.SceneData,
        *,
        finished_step_time_s: float,
        active_tcp_rotation_world: np.ndarray,
    ) -> ContactWrenchReading:
        """Read reports from the just-finished step; never advances simulation."""
        if not math.isfinite(finished_step_time_s):
            raise ValueError("Finished-step time must be finite")
        if not (
            self.model.reports.contact_forces and self.model.reports.contacting_geoms
        ):
            raise RuntimeError("Enable force and geom-pair reports before stepping")
        if not self.model.reports.contacting_geoms:
            raise RuntimeError("Enable contacting geom reports before stepping")
        rotation_tcp = np.asarray(active_tcp_rotation_world, dtype=np.float64)
        if rotation_tcp.shape != (3, 3) or not np.isfinite(rotation_tcp).all():
            raise ValueError("Active TCP rotation must be a finite 3x3 matrix")

        poses = self.model.get_link_poses(data, indices=self.tool_link_ids)
        rotations = self.model.get_link_rotation_mats(data, indices=self.tool_link_ids)
        wrenches = self.model.get_link_net_contact_forces(
            data, indices=self.tool_link_ids
        )
        flange_position = np.asarray(
            self.model.get_link_poses(data, indices=(self.flange.index,))[0, :3],
            dtype=np.float64,
        )
        centers_world: list[np.ndarray] = []
        forces_world: list[np.ndarray] = []
        moments_world: list[np.ndarray] = []
        for index, link in enumerate(self.tool_links):
            local_com = self._vector3(
                link.get_center_of_mass_override(data),
                f"{link.name} effective local COM",
            )
            com_world = poses[index, :3] + rotations[index] @ local_com
            centers_world.append(com_world)
            forces_world.append(np.asarray(wrenches[index, :3], dtype=np.float64))
            moments_world.append(np.asarray(wrenches[index, 3:], dtype=np.float64))
        force_world, moment_flange_world = aggregate_link_contact_wrenches(
            np.asarray(centers_world),
            np.asarray(forces_world),
            np.asarray(moments_world),
            flange_position,
        )
        if (
            not np.isfinite(force_world).all()
            or not np.isfinite(moment_flange_world).all()
        ):
            raise ValueError("Contact report contains non-finite wrench values")
        internal_pairs: set[tuple[str, str]] = set()
        upstream_pairs: set[tuple[str, str]] = set()
        has_external_contact = False
        for tool, other in self._tool_contacts(data):
            pair = (self._geom_label(tool), self._geom_label(other))
            if other.index in self.tool_geom_ids:
                internal_pairs.add(pair)
            else:
                has_external_contact = True
                if (
                    other.link is not None
                    and other.link.index in self._upstream_link_ids
                ):
                    upstream_pairs.add(pair)
        # The 0.10.0 net link report can retain a moment from frictional contacts
        # within the tool. Topology gives a zero external wrench when all contacts
        # are internal; a mixed step cannot be separated using the net report.
        if internal_pairs and not has_external_contact:
            force_world.fill(0.0)
            moment_flange_world.fill(0.0)
        torque_may_have_residual = bool(internal_pairs) and has_external_contact
        return ContactWrenchReading(
            sim_time_s=finished_step_time_s,
            force_tcp_n=tuple(float(value) for value in rotation_tcp.T @ force_world),
            torque_flange_tcp_nm=tuple(
                float(value) for value in rotation_tcp.T @ moment_flange_world
            ),
            force_world_n=tuple(float(value) for value in force_world),
            torque_flange_world_nm=tuple(float(value) for value in moment_flange_world),
            upstream_contact_geom_pairs=tuple(sorted(upstream_pairs)),
            valid_for_admittance=not upstream_pairs and not torque_may_have_residual,
            internal_contact_geom_pairs=tuple(sorted(internal_pairs)),
            torque_may_have_residual=torque_may_have_residual,
        )
