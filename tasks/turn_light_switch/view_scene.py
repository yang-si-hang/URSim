"""Preview the UR workcell with the light switch task object."""

import argparse
from pathlib import Path
from typing import Literal

import motrixsim as mx
import numpy as np

from scripts.view_ur_workcell_preview import (
    build_workcell,
    disable_asset_collision_geometries,
    make_static_viewer_callback,
    rpy_to_quaternion_xyzw,
    vector3,
)
from tasks.turn_light_switch.scene_manifest import (
    contact_point_tcp_m,
    entity_list,
    finite_number,
    load_effective_scene,
    mapping,
)


def build_scene(
    *,
    switch_joint_position_rad: float | None = None,
    switch_pose_in_world: tuple[
        tuple[float, float, float], tuple[float, float, float, float]
    ]
    | None = None,
    switch_pose_free: bool = False,
    switch_only: bool = False,
    actuation_mode: Literal["position", "torque"] = "position",
    camera_fovy_override_deg: float | None = None,
    ur10e_calibrated_camera_fovy_override_deg: float | None = None,
    ur3e_camera_rotation_matrix_override: tuple[tuple[float, float, float], ...]
    | None = None,
    extra_cameras: tuple[mx.msd.Camera, ...] = (),
    extra_camera_mounts: tuple[mx.msd.World, ...] = (),
    disable_switch_collisions: bool = False,
    show_gripper_contact_point: bool = False,
    _contact_marker_world_position: tuple[float, float, float] | None = None,
    _contact_marker_tcp_position: tuple[float, float, float] | None = None,
    _tcp_axes: tuple[tuple[float, ...], ...] = (),
    _pad_corner_offsets: tuple[tuple[str, tuple[float, float, float], bool], ...]
    | None = None,
) -> tuple[mx.SceneModel, mx.SceneData]:
    """Build the validated workcell with the light switch task object."""
    base_scene, config, _ = load_effective_scene()
    switch = entity_list(config, "task scene")[0]
    asset_path = (Path(__file__).resolve().parent / str(switch["asset"])).resolve()
    pose = mapping(
        switch["preview_pose_in_world"], "light_switch.preview_pose_in_world"
    )
    if switch_pose_in_world is None:
        position = vector3(pose.get("translation_m"), "light switch translation_m")
        rpy = vector3(pose.get("rotation_rpy_rad"), "light switch rotation_rpy_rad")
        optical_table = next(
            entity
            for entity in entity_list(base_scene, "base scene")
            if entity.get("id") == "optical_table"
        )
        table_pose = mapping(
            optical_table["pose_in_world"], "optical_table.pose_in_world"
        )
        table_position = vector3(
            table_pose.get("translation_m"), "optical_table translation_m"
        )
        table_rpy = vector3(
            table_pose.get("rotation_rpy_rad"), "optical_table rotation_rpy_rad"
        )
        position = tuple(position[index] + table_position[index] for index in range(3))
        rpy = (rpy[0] + table_rpy[0], rpy[1] + table_rpy[1], rpy[2] + table_rpy[2])
        rotation = rpy_to_quaternion_xyzw(rpy)
    else:
        position, rotation = switch_pose_in_world
    if show_gripper_contact_point and switch_only:
        raise ValueError("The gripper contact point requires the complete workcell")
    if switch_only:
        world = mx.msd.World()
        world.add_ground_plane(0.0)
        switch_asset = mx.msd.from_file(str(asset_path))
        if switch_pose_free:
            switch_asset.hierarchy.bodies[0].free = mx.msd.FreeJoint()
        if disable_switch_collisions:
            disabled_geoms = disable_asset_collision_geometries(switch_asset)
            if not disabled_geoms:
                raise ValueError("Socket asset has no C_ collision geometries")
        world.attach(
            switch_asset,
            other_translation=(0.0, 0.0, 0.043),
            other_rotation=(1.0, 0.0, 0.0, 0.0),
            other_prefix="light_switch_",
        )
        model = world.build()
        data = mx.SceneData(model)
    else:
        switch_asset = mx.msd.from_file(str(asset_path))
        if switch_pose_free:
            switch_asset.hierarchy.bodies[0].free = mx.msd.FreeJoint()
        extra_worlds = ((switch_asset, position, rotation, "light_switch_"),) + tuple(
            (camera_mount, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "")
            for camera_mount in extra_camera_mounts
        )
        marker_worlds = ()
        if _contact_marker_world_position is not None:
            if _pad_corner_offsets is None:
                raise ValueError(
                    "Pad corner offsets are required for the contact marker"
                )
            corner_geoms = []
            pad_colors = {"right": "0.1 0.55 1 1", "left": "1 0.45 0.05 1"}
            for corner_index, (pad_name, offset, highlighted) in enumerate(
                _pad_corner_offsets
            ):
                side = pad_name.split("_")[0]
                color = "0.15 1 0.15 1" if highlighted else pad_colors[side]
                radius = 0.00085 if highlighted else 0.0005
                corner_geoms.append(
                    f'<geom name="{pad_name}_corner_{corner_index}" type="sphere" '
                    f'pos="{offset[0]} {offset[1]} {offset[2]}" size="{radius}" '
                    f'rgba="{color}" contype="0" conaffinity="0" group="2"/>'
                )
            axes_geoms = []
            for axis, color, coordinates in zip(
                "xyz", ("1 0 0 1", "0 1 0 1", "0 0.25 1 1"), _tcp_axes, strict=True
            ):
                fromto = " ".join(str(value) for value in coordinates)
                axes_geoms.append(
                    f'<geom name="tcp_{axis}" type="capsule" fromto="{fromto}" '
                    f'size="0.0015" rgba="{color}" contype="0" conaffinity="0" group="2"/>'
                )
            marker_xml = (
                '<mujoco model="gripper_contact_reference_markers"><worldbody>'
                '<body name="markers">'
                '<geom name="contact_reference" type="sphere" size="0.0015" '
                'rgba="1 0.05 0.75 1" contype="0" conaffinity="0" group="2"/>'
                + "".join(corner_geoms + axes_geoms)
                + "</body></worldbody></mujoco>"
            )
            marker_worlds = (
                (
                    mx.msd.from_str(marker_xml),
                    _contact_marker_world_position,
                    (0.0, 0.0, 0.0, 1.0),
                    "debug_gripper_contact_reference_",
                ),
            )
        model, data = build_workcell(
            extra_worlds=extra_worlds + marker_worlds,
            actuation_mode=actuation_mode,
            disable_collision_asset_prefixes=("light_switch_",)
            if disable_switch_collisions
            else (),
            camera_fovy_override_deg=camera_fovy_override_deg,
            ur10e_calibrated_camera_fovy_override_deg=ur10e_calibrated_camera_fovy_override_deg,
            camera_rotation_matrix_override=ur3e_camera_rotation_matrix_override,
            extra_cameras=extra_cameras,
        )
    joint_name = f"light_switch_{switch['joint']}"
    switch_joint = model.get_joint(joint_name)
    if switch_joint is None:
        raise ValueError(f"Missing {joint_name} in built scene")
    initial_position = finite_number(
        switch["initial_joint_position_rad"], "light_switch.initial_joint_position_rad"
    )
    selected_position = initial_position
    if switch_joint_position_rad is not None:
        selected_position = finite_number(
            switch_joint_position_rad, "switch_joint_position_rad"
        )
    switch_joint.set_dof_pos(data, [selected_position])
    mx.forward_kinematic(model, data)

    if show_gripper_contact_point:
        from tasks.turn_light_switch.env_server import (
            BOX_CORNER_SIGNS,
            CONTACT_OVERLAP_CORNER_PAIRS,
            GRIPPER_JOINT_NAMES,
            TCP_LINK,
            _closed_gripper_joint_positions,
            pose_matrix,
        )

        closed_positions = _closed_gripper_joint_positions()
        for joint_name in GRIPPER_JOINT_NAMES:
            model.get_joint(joint_name).set_dof_pos(
                data, [closed_positions[joint_name]]
            )
        mx.forward_kinematic(model, data)
        if _contact_marker_world_position is None:
            tcp_index = next(
                link.index for link in model.links if link.name == TCP_LINK
            )
            tcp_world = pose_matrix(model.get_link_poses(data)[tcp_index])
            pad_corners_world = []
            for side in ("right", "left"):
                for pad_number in (1, 2):
                    pad_name = f"{side}_pad{pad_number}"
                    pad_geom = model.get_geom(
                        f"ur10e_gemini336_wrist_robotiq_{pad_name}"
                    )
                    if pad_geom is None:
                        raise ValueError(f"Missing {pad_name} collision geometry")
                    pad_world = pose_matrix(pad_geom.get_pose(data))
                    half_size = np.asarray(pad_geom.size, dtype=np.float64)
                    corners_world = (BOX_CORNER_SIGNS * half_size) @ pad_world[
                        :3, :3
                    ].T + pad_world[:3, 3]
                    pad_corners_world.append((pad_name, corners_world))
            midpoint_tcp = np.asarray(contact_point_tcp_m(config))
            marker_world = (tcp_world @ np.r_[midpoint_tcp, 1.0])[:3]
            right_indices, left_indices = zip(
                *CONTACT_OVERLAP_CORNER_PAIRS, strict=True
            )
            highlighted_corners = {
                "right_pad1": set(right_indices),
                "left_pad1": set(left_indices),
            }
            tcp_origin = tcp_world[:3, 3] - marker_world
            tcp_axes = tuple(
                tuple(
                    float(value)
                    for value in np.r_[tcp_origin, tcp_origin + 0.06 * direction]
                )
                for direction in tcp_world[:3, :3].T
            )
            corner_offsets = tuple(
                (
                    pad_name,
                    tuple(float(value) for value in corner - marker_world),
                    corner_index in highlighted_corners.get(pad_name, ()),
                )
                for pad_name, corners in pad_corners_world
                for corner_index, corner in enumerate(corners)
            )
            return build_scene(
                switch_joint_position_rad=switch_joint_position_rad,
                switch_pose_in_world=switch_pose_in_world,
                switch_only=switch_only,
                actuation_mode=actuation_mode,
                camera_fovy_override_deg=camera_fovy_override_deg,
                ur10e_calibrated_camera_fovy_override_deg=ur10e_calibrated_camera_fovy_override_deg,
                ur3e_camera_rotation_matrix_override=ur3e_camera_rotation_matrix_override,
                disable_switch_collisions=disable_switch_collisions,
                show_gripper_contact_point=True,
                _contact_marker_world_position=tuple(float(v) for v in marker_world),
                _contact_marker_tcp_position=tuple(float(v) for v in midpoint_tcp),
                _pad_corner_offsets=corner_offsets,
                _tcp_axes=tcp_axes,
            )
        print(
            "Magenta sphere marks the center of the two closest "
            "corner-pair midpoints. TCP position [m]: "
            f"{_contact_marker_tcp_position}. Blue/orange "
            "spheres mark the right/left pad1 and pad2 collision-box corners. "
            "Bright green marks the two closest corner pairs. TCP axes: X red, Y green, Z blue. All markers are visual-only.",
            flush=True,
        )

    return model, data


def main() -> None:
    """Load the validated base workcell, attach the switch, and open the viewer."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--switch-joint-position-rad",
        type=float,
        help="preview a rocker angle without changing scene.yaml",
    )
    parser.add_argument(
        "--switch-only",
        action="store_true",
        help="show only the socket asset, without the workcell",
    )
    parser.add_argument(
        "--disable-switch-collisions",
        action="store_true",
        help="disable socket C_ collision geoms in this in-memory preview only",
    )
    parser.add_argument(
        "--show-gripper-contact-point",
        action="store_true",
        help="show the closed-gripper +Z_TCP front-tip midpoint and all pad box corners",
    )
    args = parser.parse_args()
    try:
        model, data = build_scene(
            switch_joint_position_rad=args.switch_joint_position_rad,
            switch_only=args.switch_only,
            disable_switch_collisions=args.disable_switch_collisions,
            show_gripper_contact_point=args.show_gripper_contact_point,
        )
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    if args.switch_joint_position_rad is None:
        position_description = "task initial rocker angle"
    else:
        position_description = f"rocker angle {args.switch_joint_position_rad:.6f} rad"
    print(
        f"Showing {('socket asset only' if args.switch_only else 'provisional light switch layout')} "
        f"at {position_description}; the simulated pose is not a measured installation pose.",
        flush=True,
    )
    mx.viewer.launch(
        model,
        data,
        callback=make_static_viewer_callback(model, data),
    )


if __name__ == "__main__":
    main()
