"""Audit light-switch and Robotiq visual/collision geometry separately."""

import argparse
import json
from datetime import date
from pathlib import Path

import motrixsim as mx
import numpy as np

from scripts.transforms import quaternion_xyzw_to_matrix
from tasks.turn_light_switch.env_server import (
    GRIPPER_ASSET,
    GRIPPER_JOINT_NAMES,
    GRIPPER_PREFIX,
    _closed_gripper_joint_positions,
)

ROOT = Path(__file__).resolve().parents[2]
SOCKET_ASSET = ROOT / "assets/objects/socket/socket.xml"


def _aabb(geom: mx.Geom, data: mx.SceneData) -> list[list[float]]:
    return np.asarray(geom.get_world_aabb(data), dtype=np.float64).round(9).tolist()


def _union(boxes: list[list[list[float]]]) -> list[list[float]]:
    values = np.asarray(boxes, dtype=np.float64)
    return (
        np.stack((values[:, 0].min(axis=0), values[:, 1].max(axis=0))).round(9).tolist()
    )


def _geometry_probe(
    name: str, position: np.ndarray, radius_m: float
) -> mx.msd.Geometry:
    probe = mx.msd.Geometry()
    probe.name = name
    probe.shape = mx.msd.ShapeType.Sphere
    probe.size = [radius_m, 0.0, 0.0]
    probe.position = position.tolist()
    return probe


def _pair_collision(
    model: mx.SceneModel, data: mx.SceneData, probe: str, target: str
) -> bool:
    query = model.get_contact_query(data)
    pair = np.asarray(
        [[model.get_geom_index(probe), model.get_geom_index(target)]], dtype=np.uint32
    )
    return bool(query.is_colliding(pair)[0])


def _switch_audit() -> dict[str, object]:
    prefix = "switch_"
    world = mx.msd.World()
    world.attach(mx.msd.from_file(str(SOCKET_ASSET)), other_prefix=prefix)
    model = world.build()
    data = mx.SceneData(model)
    model.get_joint(f"{prefix}JNT_socket_switch").set_dof_pos(data, [0.066323])
    mx.forward_kinematic(model, data)

    visual_names = [
        f"{prefix}V_socket_cover",
        f"{prefix}V_socket_main",
        f"{prefix}V_socket_main_black",
        f"{prefix}V_socket_switch",
    ]
    collision_names = [f"{prefix}C_socket_main_{index:03d}" for index in range(5)] + [
        f"{prefix}C_socket_switch"
    ]
    visual_bounds = {name: _aabb(model.get_geom(name), data) for name in visual_names}
    collision_bounds = {
        name: _aabb(model.get_geom(name), data) for name in collision_names
    }
    rocker_visual_bounds = _aabb(model.get_geom(f"{prefix}V_socket_switch"), data)
    rocker_collision_bounds = _aabb(model.get_geom(f"{prefix}C_socket_switch"), data)
    visual_union = _union(list(visual_bounds.values()))
    collision_union = _union(list(collision_bounds.values()))

    rocker = model.get_geom(f"{prefix}C_socket_switch")
    pose = np.asarray(rocker.get_pose(data), dtype=np.float64)
    rotation = quaternion_xyzw_to_matrix(pose[3:])
    local_normal = np.asarray([0.0, -1.0, 0.0])
    normal = rotation @ local_normal
    local_point = np.asarray([0.0, 0.0, 0.020])
    face = pose[:3] + rotation @ (local_point + local_normal * float(rocker.size[1]))
    radius = 0.001
    penetration = 0.0005
    probe_position = face + normal * (radius - penetration)
    world = mx.msd.World()
    world.attach(mx.msd.from_file(str(SOCKET_ASSET)), other_prefix=prefix)
    world.hierarchy.geoms.append(
        _geometry_probe("probe_rocker_press", probe_position, radius)
    )
    model = world.build()
    data = mx.SceneData(model)
    model.get_joint(f"{prefix}JNT_socket_switch").set_dof_pos(data, [0.066323])
    mx.forward_kinematic(model, data)
    target = f"{prefix}C_socket_switch"
    collided = _pair_collision(model, data, "probe_rocker_press", target)
    probe_pose = np.asarray(
        model.get_geom("probe_rocker_press").get_pose(data), dtype=np.float64
    )
    # Check a near-miss in a fresh model with the same fixed rocker state.
    world2 = mx.msd.World()
    world2.attach(mx.msd.from_file(str(SOCKET_ASSET)), other_prefix=prefix)
    world2.hierarchy.geoms.append(
        _geometry_probe(
            "probe_rocker_near_miss", probe_position + normal * 0.002, radius
        )
    )
    model2 = world2.build()
    data2 = mx.SceneData(model2)
    model2.get_joint(f"{prefix}JNT_socket_switch").set_dof_pos(data2, [0.066323])
    mx.forward_kinematic(model2, data2)
    near_miss = _pair_collision(model2, data2, "probe_rocker_near_miss", target)

    return {
        "visual_geom_aabbs_m": visual_bounds,
        "collision_geom_aabbs_m": collision_bounds,
        "visual_union_aabb_m": visual_union,
        "collision_union_aabb_m": collision_union,
        "visual_minus_collision_union_bounds_m": (
            np.asarray(visual_union) - np.asarray(collision_union)
        )
        .round(9)
        .tolist(),
        "rocker_visual_aabb_m": rocker_visual_bounds,
        "rocker_collision_aabb_m": rocker_collision_bounds,
        "rocker_visual_minus_collision_bounds_m": (
            np.asarray(rocker_visual_bounds) - np.asarray(rocker_collision_bounds)
        )
        .round(9)
        .tolist(),
        "rocker_probe": {
            "state": "initial off position, 0.066323 rad",
            "target_geom": target,
            "contact_point_m": probe_pose[:3].round(9).tolist(),
            "sphere_radius_m": radius,
            "penetration_m": penetration,
            "overlap_detected": collided,
            "near_miss_offset_m": 0.002,
            "near_miss_detected": near_miss,
            "contact_count": int(model.get_contact_query(data).num_contacts),
        },
    }


def _gripper_audit() -> dict[str, object]:
    closed = _closed_gripper_joint_positions()
    prefix = GRIPPER_PREFIX
    world = mx.msd.World()
    world.attach(mx.msd.from_file(str(GRIPPER_ASSET)), other_prefix=prefix)
    model = world.build()
    data = mx.SceneData(model)
    for name in GRIPPER_JOINT_NAMES:
        model.get_joint(name).set_dof_pos(data, [closed[name]])
    mx.forward_kinematic(model, data)

    by_link: dict[str, list[mx.Geom]] = {}
    for geom in model.geoms:
        if geom.link is not None:
            by_link.setdefault(geom.link.name, []).append(geom)
    link_geometry: dict[str, object] = {}
    for side in ("right", "left"):
        for suffix in (
            "base_mount",
            "base",
            "driver",
            "coupler",
            "spring_link",
            "follower",
        ):
            link_name = (
                f"{prefix}{side}_{suffix}"
                if suffix != "base_mount" and suffix != "base"
                else f"{prefix}{suffix}"
            )
            geoms = by_link.get(link_name, [])
            visual = [geom for geom in geoms if geom.visual_only]
            collision = [geom for geom in geoms if not geom.visual_only]
            if visual and collision:
                visual_box = _aabb(visual[0], data)
                collision_box = _aabb(collision[0], data)
                link_geometry[link_name] = {
                    "visual_aabb_m": visual_box,
                    "collision_aabb_m": collision_box,
                    "bounds_match": bool(
                        np.allclose(visual_box, collision_box, atol=1e-8)
                    ),
                }
        pad_link = f"{prefix}{side}_pad"
        pad_visual = [geom for geom in by_link.get(pad_link, []) if geom.visual_only]
        pad_collision = [
            geom for geom in by_link.get(pad_link, []) if not geom.visual_only
        ]
        silicone_link = f"{prefix}{side}_silicone_pad"
        silicone_visual = [
            geom for geom in by_link.get(silicone_link, []) if geom.visual_only
        ]
        visual_box = _aabb(pad_visual[0], data)
        collision_boxes = [_aabb(geom, data) for geom in pad_collision]
        collision_box = _union(collision_boxes)
        link_geometry[pad_link] = {
            "visual_pad_mesh_aabb_m": visual_box,
            "collision_box_union_aabb_m": collision_box,
            "visual_minus_collision_bounds_m": (
                np.asarray(visual_box) - np.asarray(collision_box)
            )
            .round(9)
            .tolist(),
            "silicone_visual_aabb_m": _aabb(silicone_visual[0], data),
            "silicone_has_collision_geom": any(
                not geom.visual_only for geom in by_link.get(silicone_link, [])
            ),
        }
    probes: list[tuple[str, str, np.ndarray, float]] = []
    radius = 0.001
    penetration = 0.0005
    for side in ("right", "left"):
        target = f"{prefix}{side}_pad1"
        geom = model.get_geom(target)
        pose = np.asarray(geom.get_pose(data), dtype=np.float64)
        rotation = quaternion_xyzw_to_matrix(pose[3:])
        local_y = rotation @ np.asarray([0.0, 1.0, 0.0])
        inward = -np.sign(float(pose[0])) * np.asarray([1.0, 0.0, 0.0])
        normal = local_y if np.dot(local_y, inward) > 0.0 else -local_y
        local_normal = np.asarray(
            [0.0, 1.0 if np.dot(local_y, normal) > 0 else -1.0, 0.0]
        )
        face = pose[:3] + rotation @ (local_normal * float(geom.size[1]))
        probe_position = face + normal * (radius - penetration)
        probes.append((side, target, probe_position, radius))

    collisions: dict[str, object] = {}
    for side, target, position, probe_radius in probes:
        test_world = mx.msd.World()
        test_world.attach(mx.msd.from_file(str(GRIPPER_ASSET)), other_prefix=prefix)
        test_world.hierarchy.geoms.append(
            _geometry_probe(f"probe_{side}_pad", position, probe_radius)
        )
        test_model = test_world.build()
        test_data = mx.SceneData(test_model)
        for name in GRIPPER_JOINT_NAMES:
            test_model.get_joint(name).set_dof_pos(test_data, [closed[name]])
        mx.forward_kinematic(test_model, test_data)
        detected = _pair_collision(test_model, test_data, f"probe_{side}_pad", target)
        near_world = mx.msd.World()
        near_world.attach(mx.msd.from_file(str(GRIPPER_ASSET)), other_prefix=prefix)
        near_world.hierarchy.geoms.append(
            _geometry_probe(
                f"probe_{side}_pad_near_miss",
                position
                + (position - np.asarray(model.get_geom(target).get_pose(data)[:3]))
                / np.linalg.norm(
                    position - np.asarray(model.get_geom(target).get_pose(data)[:3])
                )
                * 0.002,
                probe_radius,
            )
        )
        near_model = near_world.build()
        near_data = mx.SceneData(near_model)
        for name in GRIPPER_JOINT_NAMES:
            near_model.get_joint(name).set_dof_pos(near_data, [closed[name]])
        mx.forward_kinematic(near_model, near_data)
        collisions[side] = {
            "target_geom": target,
            "probe_position_m": position.round(9).tolist(),
            "sphere_radius_m": probe_radius,
            "penetration_m": penetration,
            "overlap_detected": detected,
            "near_miss_offset_m": 0.002,
            "near_miss_detected": _pair_collision(
                near_model, near_data, f"probe_{side}_pad_near_miss", target
            ),
            "contact_count": int(test_model.get_contact_query(test_data).num_contacts),
        }
    return {
        "closed_joint_positions_rad": closed,
        "link_visual_and_collision_aabbs_m": link_geometry,
        "inner_pad_contact_probes": collisions,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT
        / "outputs"
        / "ur_light_switch"
        / date.today().isoformat()
        / "collision-visual-audit.json",
        help="JSON output path (defaults to outputs/ur_light_switch/<date>/)",
    )
    args = parser.parse_args()
    report = {
        "schema_version": "ursim.collision_visual_audit.v1",
        "runtime": "MotrixSim 0.10.0",
        "method": "Compiled geometry AABBs plus static sphere contact-query checks against named collision geoms; no asset files modified.",
        "switch": _switch_audit(),
        "robotiq_2f85": _gripper_audit(),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, indent=2, sort_keys=True))
    print(f"Saved audit: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
