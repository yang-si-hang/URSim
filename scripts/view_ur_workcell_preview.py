"""Open the explicitly provisional UR workcell layout in the MotrixSim viewer."""

import math
from pathlib import Path
from typing import cast

import motrixsim as mx
import yaml

ROOT = Path(__file__).resolve().parents[1]
SCENE_PATH = ROOT / "assets/scenes/ur_workcell/scene.yaml"
POSES_PATH = ROOT / "assets/scenes/ur_workcell/robot_poses.yaml"


def mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, dict) or not all(isinstance(key, str) for key in value):
        raise ValueError(f"{label} must be a mapping with string keys")
    return cast(dict[str, object], value)


def vector3(value: object, label: str) -> tuple[float, float, float]:
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{label} must contain exactly three numbers")
    if not all(isinstance(item, (int, float)) for item in value):
        raise ValueError(f"{label} must contain exactly three numbers")
    return (float(value[0]), float(value[1]), float(value[2]))


def rpy_to_quaternion_xyzw(
    rpy: tuple[float, float, float],
) -> tuple[float, float, float, float]:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def entity_map(config: dict[str, object]) -> dict[str, dict[str, object]]:
    raw_entities = config.get("entities")
    if not isinstance(raw_entities, list):
        raise TypeError("scene entities must be a list")

    result: dict[str, dict[str, object]] = {}
    for index, raw_entity in enumerate(raw_entities):
        entity = mapping(raw_entity, f"entities[{index}]")
        entity_id = entity.get("id")
        if not isinstance(entity_id, str):
            raise TypeError(f"entities[{index}].id must be a string")
        result[entity_id] = entity
    return result


def asset_path(entity: dict[str, object]) -> Path:
    raw_path = entity.get("asset")
    if not isinstance(raw_path, str):
        raise TypeError(f"entity {entity.get('id')} has no asset path")
    return (SCENE_PATH.parent / raw_path).resolve()


def configure_optical_table_materials(table_world: mx.msd.World) -> None:
    materials = table_world.assets.materials
    polished_metal = materials["polished_metal"]
    polished_metal.metallic = 0.9
    polished_metal.roughness = 0.08
    polished_metal.reflectance = 0.75
    polished_metal.specular_color = [0.9, 0.9, 0.9, 1.0]

    black_coating = materials["black_matte_coating"]
    black_coating.metallic = 0.0
    black_coating.roughness = 0.95
    black_coating.reflectance = 0.0


def configure_anodized_material(material: mx.msd.Material) -> None:
    material.metallic = 0.7
    material.roughness = 0.3
    material.reflectance = 0.24
    material.specular_color = [0.82, 0.85, 0.9, 1.0]


def configure_robot_materials(robot_world: mx.msd.World) -> None:
    if robot_world.assets.materials:
        for material in robot_world.assets.materials.values():
            configure_anodized_material(material)
        return

    material = mx.msd.Material()
    material.name = "ur3e_anodized_aluminum"
    material.color = [0.58, 0.61, 0.65, 1.0]
    configure_anodized_material(material)
    robot_world.assets.materials[material.name] = material

    pending_links = [body.link for body in robot_world.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        for geom in link.geoms:
            if geom.visual.group == 2:
                geom.visual.material = material.name
        pending_links.extend(link.children)


def preview_pose(
    entity: dict[str, object],
    pose_key: str = "preview_pose_on_table",
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    raw_pose = entity.get(pose_key)
    pose = mapping(raw_pose, f"{entity.get('id')}.{pose_key}")
    position = vector3(pose.get("translation_m"), "preview translation_m")
    rpy = vector3(pose.get("rotation_rpy_rad"), "preview rotation_rpy_rad")
    return position, rpy_to_quaternion_xyzw(rpy)


def robot_preview_pose(
    entity: dict[str, object],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    position, default_rotation = preview_pose(entity)
    if not POSES_PATH.exists():
        return position, default_rotation

    pose_config = mapping(yaml.safe_load(POSES_PATH.read_text()), "robot_poses")
    if pose_config.get("preview_only") is not True:
        raise ValueError("robot_poses.yaml must be marked preview_only")
    poses = mapping(pose_config.get("poses"), "robot_poses.poses")
    robot_id = entity.get("id")
    if not isinstance(robot_id, str) or robot_id not in poses:
        return position, default_rotation

    pose = mapping(poses[robot_id], f"robot_poses.{robot_id}")
    x = pose.get("x_m")
    y = pose.get("y_m")
    yaw_deg = pose.get("yaw_deg")
    if not all(isinstance(value, (int, float)) for value in (x, y, yaw_deg)):
        raise ValueError(f"robot_poses.{robot_id} requires numeric x_m, y_m, yaw_deg")
    return (
        (float(x), float(y), position[2]),
        rpy_to_quaternion_xyzw((0.0, 0.0, math.radians(float(yaw_deg)))),
    )


def set_initial_joint_positions(
    model: mx.SceneModel,
    data: mx.SceneData,
    entity: dict[str, object],
) -> None:
    raw_positions = entity.get("initial_joint_positions_rad")
    if raw_positions is None:
        return
    if not isinstance(raw_positions, list) or len(raw_positions) != 6:
        raise ValueError(
            f"{entity.get('id')}.initial_joint_positions_rad must have six values"
        )
    if not all(isinstance(value, (int, float)) for value in raw_positions):
        raise ValueError(
            f"{entity.get('id')}.initial_joint_positions_rad must be numeric"
        )

    joint_names = (
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    )
    robot_id = entity.get("id")
    for joint_name, position in zip(joint_names, raw_positions, strict=True):
        joint = model.get_joint(f"{robot_id}_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing joint {robot_id}_{joint_name} in built scene")
        joint.set_dof_pos(data, [float(position)])
    if robot_id == "ur10e":
        controls = data.actuator_ctrls
        for actuator_name, position in zip(
            (
                "ur10e_shoulder_pan",
                "ur10e_shoulder_lift",
                "ur10e_elbow",
                "ur10e_wrist_1",
                "ur10e_wrist_2",
                "ur10e_wrist_3",
            ),
            raw_positions,
            strict=True,
        ):
            actuator_index = model.get_actuator_index(actuator_name)
            if actuator_index is None:
                raise ValueError(f"Missing actuator {actuator_name} in built scene")
            controls[actuator_index] = float(position)
        data.actuator_ctrls = controls
    mx.forward_kinematic(model, data)
    print(
        f"Applied initial joint positions for {robot_id}: {raw_positions} rad",
        flush=True,
    )


def build_workcell() -> tuple[mx.SceneModel, mx.SceneData]:
    config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    layout = mapping(config.get("layout"), "layout")
    if layout.get("preview_only") is not True:
        raise ValueError("This viewer only accepts a scene marked preview_only")

    entities = entity_map(config)
    table = entities["optical_table"]
    table_pose = mapping(table.get("pose_in_world"), "optical_table.pose_in_world")
    table_position = vector3(table_pose.get("translation_m"), "table translation_m")
    table_rpy = vector3(table_pose.get("rotation_rpy_rad"), "table rotation_rpy_rad")

    world = mx.msd.World()
    world.add_ground_plane(0.0)
    table_world = mx.msd.from_file(str(asset_path(table)))
    configure_optical_table_materials(table_world)
    world.attach(
        table_world,
        other_translation=table_position,
        other_rotation=rpy_to_quaternion_xyzw(table_rpy),
    )

    for fixture in entities.values():
        if fixture.get("kind") != "mounting_fixture":
            continue
        robot_id = fixture.get("mounts_robot")
        if not isinstance(robot_id, str) or robot_id not in entities:
            raise ValueError(f"{fixture.get('id')}.mounts_robot must name a robot")
        robot_position, fixture_rotation = robot_preview_pose(entities[robot_id])
        fixture_position = (robot_position[0], robot_position[1], 0.0)
        fixture_world = mx.msd.from_file(str(asset_path(fixture)))
        configure_anodized_material(fixture_world.assets.materials["anodized_aluminum"])
        world.attach(
            fixture_world,
            other_translation=(
                fixture_position[0],
                fixture_position[1],
                fixture_position[2] + table_position[2],
            ),
            other_rotation=fixture_rotation,
        )

    ur10e = mx.msd.from_file(str(asset_path(entities["ur10e"])))
    configure_robot_materials(ur10e)
    gripper = mx.msd.from_file(str(asset_path(entities["robotiq_2f85"])))
    # Menagerie UR10e attachment_site: pos="0 0.1 0", quat="-1 1 0 0" (MJCF wxyz).
    ur10e.attach(
        gripper,
        self_link_name="wrist_3_link",
        other_link_name="base_mount",
        other_translation=(0.0, 0.1, 0.0),
        other_rotation=(2**-0.5, 0.0, 0.0, -(2**-0.5)),
        other_prefix="robotiq_",
    )

    ur10e_position, ur10e_rotation = robot_preview_pose(entities["ur10e"])
    world.attach(
        ur10e,
        other_translation=(
            ur10e_position[0],
            ur10e_position[1],
            ur10e_position[2] + table_position[2],
        ),
        other_rotation=ur10e_rotation,
        other_prefix="ur10e_",
    )

    ur3e = mx.msd.from_file(str(asset_path(entities["ur3e"])))
    ur3e_position, ur3e_rotation = robot_preview_pose(entities["ur3e"])
    world.attach(
        ur3e,
        other_translation=(
            ur3e_position[0],
            ur3e_position[1],
            ur3e_position[2] + table_position[2],
        ),
        other_rotation=ur3e_rotation,
        other_prefix="ur3e_",
    )

    model = world.build()
    data = mx.SceneData(model)
    set_initial_joint_positions(model, data, entities["ur10e"])
    set_initial_joint_positions(model, data, entities["ur3e"])
    return model, data


def main() -> None:
    model, data = build_workcell()
    print("Showing provisional layout only; robot poses are not lab measurements.")
    mx.viewer.launch(model, data)


if __name__ == "__main__":
    main()
