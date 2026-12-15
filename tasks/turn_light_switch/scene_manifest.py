"""Load and validate the light-switch scene as a base-scene increment."""

import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import cast

import yaml

from check.verify_socket_asset import verify_socket_asset

TASK_DIRECTORY = Path(__file__).resolve().parent
REPOSITORY_ROOT = TASK_DIRECTORY.parents[1]
MANIFEST_PATH = TASK_DIRECTORY / "scene.yaml"
WORKCELL_SCENE_PATH = REPOSITORY_ROOT / "assets/scenes/ur_workcell/scene.yaml"
REQUIRED_WORKCELL_ENTITY_IDS = {
    "optical_table",
    "ur10e",
    "ur10e_disc_mount",
    "ur3e",
    "ur3e_disc_mount",
    "ur3e_gemini336_base_mount",
    "gemini336_camera",
    "ur3e_gemini336_sim_camera",
    "ur10e_gemini336_sim_camera",
    "gemini336_camera_ur10e",
    "robotiq_2f85",
    "gemini336_wrist_fixture",
}
TASK_ENTITY_FIELDS = {
    "id",
    "kind",
    "asset",
    "root_body",
    "articulated_body",
    "joint",
    "initial_joint_position_rad",
    "target_joint_position_rad",
    "preview_pose_in_world",
    "pose_randomization",
}
TASK_SCENE_FIELDS = {
    "schema",
    "task",
    "runtime",
    "units",
    "world",
    "base_scene",
    "entities",
    "pending",
}


def mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, dict) or not all(isinstance(key, str) for key in value):
        raise ValueError(f"{label} must be a mapping with string keys")
    return cast(dict[str, object], value)


def load_yaml(path: Path, label: str) -> dict[str, object]:
    return mapping(yaml.safe_load(path.read_text(encoding="utf-8")), label)


def relative_asset_path(value: object, source_path: Path, label: str) -> Path:
    if not isinstance(value, str) or Path(value).is_absolute():
        raise ValueError(f"{label} must be a relative path")
    path = (source_path.parent / value).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"{label} does not exist: {path}")
    return path


def entity_list(config: dict[str, object], label: str) -> list[dict[str, object]]:
    raw_entities = config.get("entities")
    if not isinstance(raw_entities, list):
        raise TypeError(f"{label}.entities must be a list")
    result: list[dict[str, object]] = []
    seen_ids: set[str] = set()
    for index, raw_entity in enumerate(raw_entities):
        entity = mapping(raw_entity, f"{label}.entities[{index}]")
        entity_id = entity.get("id")
        if not isinstance(entity_id, str) or not entity_id:
            raise ValueError(f"{label}.entities[{index}].id must be a non-empty string")
        if entity_id in seen_ids:
            raise ValueError(f"Duplicate entity ID in {label}: {entity_id}")
        seen_ids.add(entity_id)
        result.append(entity)
    return result


def finite_number(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be numeric")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{label} must be finite")
    return number


def validate_task_entity(
    entity: dict[str, object], index: int, table_size_m: tuple[float, float]
) -> Path:
    label = f"task.entities[{index}]"
    unknown_fields = set(entity) - TASK_ENTITY_FIELDS
    if unknown_fields:
        raise ValueError(
            f"{label} has unsupported fields (task entities cannot override base fields): "
            f"{', '.join(sorted(unknown_fields))}"
        )
    if entity.get("kind") != "articulated_object":
        raise ValueError(f"{label}.kind must be articulated_object")
    for field in ("root_body", "articulated_body", "joint"):
        value = entity.get(field)
        if not isinstance(value, str) or not value:
            raise ValueError(f"{label}.{field} must be a non-empty string")
    finite_number(
        entity.get("initial_joint_position_rad"), f"{label}.initial_joint_position_rad"
    )
    target_position = entity.get("target_joint_position_rad")
    if target_position is not None:
        finite_number(target_position, f"{label}.target_joint_position_rad")

    pose = mapping(
        entity.get("preview_pose_in_world"), f"{label}.preview_pose_in_world"
    )
    translation = pose.get("translation_m")
    for field in ("translation_m", "rotation_rpy_rad"):
        vector = pose.get(field)
        if not isinstance(vector, list) or len(vector) != 3:
            raise ValueError(
                f"{label}.preview_pose_in_world.{field} must contain three numbers"
            )
        for value in vector:
            finite_number(value, f"{label}.preview_pose_in_world.{field}")

    randomization = mapping(
        entity.get("pose_randomization"), f"{label}.pose_randomization"
    )
    if set(randomization) != {"frame", "enabled", "position_range_m", "yaw_range_rad"}:
        raise ValueError(
            f"{label}.pose_randomization must contain exactly frame, "
            "enabled, position_range_m, and yaw_range_rad"
        )
    if randomization.get("frame") != "optical_table":
        raise ValueError(f"{label}.pose_randomization.frame must be optical_table")
    if not isinstance(randomization.get("enabled"), bool):
        raise TypeError(f"{label}.pose_randomization.enabled must be boolean")
    position_ranges = mapping(
        randomization.get("position_range_m"),
        f"{label}.pose_randomization.position_range_m",
    )
    if set(position_ranges) != {"x", "y", "z"}:
        raise ValueError(
            f"{label}.pose_randomization.position_range_m must define x, y, and z"
        )
    for axis in ("x", "y", "z"):
        axis_range = position_ranges[axis]
        if not isinstance(axis_range, list) or len(axis_range) != 2:
            raise ValueError(
                f"{label}.pose_randomization.position_range_m.{axis} "
                "must contain lower and upper bounds"
            )
        lower = finite_number(
            axis_range[0],
            f"{label}.pose_randomization.position_range_m.{axis}[0]",
        )
        upper = finite_number(
            axis_range[1],
            f"{label}.pose_randomization.position_range_m.{axis}[1]",
        )
        if lower > upper:
            raise ValueError(
                f"{label}.pose_randomization.position_range_m.{axis} "
                "lower bound must not exceed upper bound"
            )
        if axis in {"x", "y"}:
            axis_index = 0 if axis == "x" else 1
            half_extent = table_size_m[axis_index] / 2
            if lower < -half_extent or upper > half_extent:
                raise ValueError(
                    f"{label}.pose_randomization.{axis} position range exceeds "
                    "the optical table bounds"
                )
        if axis == "z":
            preview_z = finite_number(
                cast(list[object], translation)[2],
                f"{label}.preview_pose_in_world.translation_m[2]",
            )
            if lower != preview_z or upper != preview_z:
                raise ValueError(
                    "Light switch Z position randomization is not supported; "
                    "z range must equal the nominal platform-relative height"
                )
    yaw_range = randomization.get("yaw_range_rad")
    if not isinstance(yaw_range, list) or len(yaw_range) != 2:
        raise ValueError(
            f"{label}.pose_randomization.yaw_range_rad must contain two numbers"
        )
    yaw_lower = finite_number(
        yaw_range[0], f"{label}.pose_randomization.yaw_range_rad[0]"
    )
    yaw_upper = finite_number(
        yaw_range[1], f"{label}.pose_randomization.yaw_range_rad[1]"
    )
    if yaw_lower > yaw_upper:
        raise ValueError(
            f"{label}.pose_randomization.yaw_range_rad lower bound "
            "must not exceed upper bound"
        )

    asset_path = relative_asset_path(
        entity.get("asset"), MANIFEST_PATH, f"{label}.asset"
    )
    try:
        xml_root = ET.parse(asset_path).getroot()
    except ET.ParseError as error:
        raise ValueError(f"{label}.asset is not valid XML: {asset_path}") from error
    worldbody = xml_root.find("worldbody")
    if worldbody is None:
        raise ValueError(f"{label}.asset has no worldbody")
    root_bodies = [
        body
        for body in worldbody.findall("body")
        if body.get("name") == entity["root_body"]
    ]
    if len(root_bodies) != 1:
        raise ValueError(
            f"{label}.root_body must identify exactly one root body in asset: "
            f"{entity['root_body']}"
        )
    root_body = root_bodies[0]
    articulated_bodies = [
        body
        for body in root_body.iter("body")
        if body.get("name") == entity["articulated_body"]
    ]
    if len(articulated_bodies) != 1 or articulated_bodies[0] is root_body:
        raise ValueError(
            f"{label}.articulated_body must identify one descendant of root_body "
            f"{entity['root_body']}: {entity['articulated_body']}"
        )
    articulated_body = articulated_bodies[0]
    joints = [
        item
        for item in articulated_body.findall("joint")
        if item.get("name") == entity["joint"]
    ]
    if len(joints) != 1:
        raise ValueError(
            f"{label}.joint must be attached directly to articulated_body "
            f"{entity['articulated_body']}: {entity['joint']}"
        )
    joint = joints[0]
    root_joints = list(root_body.iter("joint"))
    if len(root_joints) != 1 or root_joints[0] is not joint:
        raise ValueError(
            f"{label}.asset must expose only the declared rocker joint as a degree of freedom"
        )
    if joint.get("type") != "hinge":
        raise ValueError(f"{label}.joint must be a hinge joint")
    axis = joint.get("axis")
    if axis is None:
        raise ValueError(f"{label}.joint must declare a hinge axis")
    axis_parts = axis.split()
    if len(axis_parts) != 3:
        raise ValueError(f"{label}.joint axis must contain three numbers")
    try:
        axis_values = [float(part) for part in axis_parts]
    except ValueError as error:
        raise ValueError(f"{label}.joint axis must contain numeric values") from error
    if not all(math.isfinite(value) for value in axis_values) or all(
        value == 0.0 for value in axis_values
    ):
        raise ValueError(f"{label}.joint axis must be finite and non-zero")
    return asset_path


def file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def repository_path(path: Path) -> str:
    try:
        return path.relative_to(REPOSITORY_ROOT).as_posix()
    except ValueError:
        return path.as_posix()


def contact_point_tcp_m(task_scene: dict[str, object]) -> tuple[float, float, float]:
    """Read the fixed contact point in UR10e flange coordinates."""
    task = mapping(task_scene.get("task"), "task")
    coordinates = task.get("contact_point_tcp_m")
    if not isinstance(coordinates, list) or len(coordinates) != 3:
        raise ValueError("task.contact_point_tcp_m must contain three coordinates")
    x, y, z = (
        finite_number(value, "task.contact_point_tcp_m") for value in coordinates
    )
    return x, y, z


def load_effective_scene() -> tuple[
    dict[str, object], dict[str, object], list[dict[str, object]]
]:
    """Validate both manifests and return base, task, and source-tagged entities."""
    verify_socket_asset()
    task = load_yaml(MANIFEST_PATH, "task scene")
    if task.get("schema") != "ursim.task_scene.v1":
        raise ValueError("Invalid or unsupported task scene schema")
    unknown_scene_fields = set(task) - TASK_SCENE_FIELDS
    if unknown_scene_fields:
        raise ValueError(
            "Task scene cannot override base-scene properties: "
            + ", ".join(sorted(unknown_scene_fields))
        )
    task_info = mapping(task.get("task"), "task")
    if task_info.get("id") != "turn_light_switch":
        raise ValueError("task.id must be turn_light_switch")
    contact_point_tcp_m(task)
    runtime = mapping(task.get("runtime"), "runtime")
    if runtime.get("name") != "MotrixSim" or runtime.get("version") != "0.10.0":
        raise ValueError("Task runtime must be MotrixSim 0.10.0")
    units = mapping(task.get("units"), "units")
    if units.get("length") != "m" or units.get("angle") != "rad":
        raise ValueError("Task units must be meters and radians")
    world = mapping(task.get("world"), "world")
    if world.get("preview_only") is not True:
        raise ValueError(
            "Task scene must remain preview_only until placement is confirmed"
        )

    base_scene_path = relative_asset_path(
        task.get("base_scene"), MANIFEST_PATH, "base_scene"
    )
    if base_scene_path != WORKCELL_SCENE_PATH.resolve():
        raise ValueError(
            "base_scene must reference assets/scenes/ur_workcell/scene.yaml"
        )
    base = load_yaml(base_scene_path, "base scene")
    if base.get("schema") != "ursim.scene_parameters.v1":
        raise ValueError("Base scene has an unsupported schema")
    base_runtime = mapping(base.get("runtime"), "base scene.runtime")
    if base_runtime != runtime:
        raise ValueError("Task and base scene runtime configurations must match")
    base_units = mapping(base.get("units"), "base scene.units")
    if base_units != units:
        raise ValueError("Task and base scene units must match")
    base_world = mapping(base.get("world"), "base scene.world")
    for field in ("frame", "origin", "axis_convention"):
        task_frame_value = world.get(field)
        if not isinstance(task_frame_value, str) or not task_frame_value:
            raise ValueError(f"Task world.{field} must be declared")
        if task_frame_value != base_world.get(field):
            raise ValueError(f"Task and base scene world.{field} must match")

    base_entities = entity_list(base, "base scene")
    base_by_id = {entity["id"]: entity for entity in base_entities}
    missing_base_ids = REQUIRED_WORKCELL_ENTITY_IDS - set(base_by_id)
    if missing_base_ids:
        raise ValueError(
            "Base scene is missing required workcell entities: "
            + ", ".join(sorted(missing_base_ids))
        )
    for index, entity in enumerate(base_entities):
        if "asset" in entity:
            relative_asset_path(
                entity.get("asset"), base_scene_path, f"base.entities[{index}].asset"
            )

    task_entities = entity_list(task, "task scene")
    if [entity["id"] for entity in task_entities] != ["light_switch"]:
        raise ValueError("Task scene must add exactly one light_switch entity")
    effective: list[dict[str, object]] = []
    for entity in base_entities:
        effective.append(
            {"id": entity["id"], "kind": entity.get("kind"), "source": "base"}
        )
    table = mapping(
        base_by_id["optical_table"].get("dimensions"), "optical_table.dimensions"
    )
    table_length = finite_number(table.get("length"), "optical_table.dimensions.length")
    table_width = finite_number(table.get("width"), "optical_table.dimensions.width")
    for index, entity in enumerate(task_entities):
        entity_id = cast(str, entity["id"])
        if entity_id in base_by_id:
            raise ValueError(f"Task entity ID duplicates a base entity: {entity_id}")
        validate_task_entity(entity, index, (table_length, table_width))
        effective.append(
            {"id": entity_id, "kind": entity.get("kind"), "source": "task"}
        )

    return base, task, effective


def effective_scene_report() -> dict[str, object]:
    """Return a reproducible, credential-free summary of the composed scene."""
    base, task, entities = load_effective_scene()
    base_path = WORKCELL_SCENE_PATH.resolve()
    task_assets = [
        relative_asset_path(
            entity.get("asset"), MANIFEST_PATH, f"task entity {entity['id']}.asset"
        )
        for entity in entity_list(task, "task scene")
    ]
    return {
        "schema": "ursim.effective_task_scene_report.v1",
        "task_id": mapping(task.get("task"), "task").get("id"),
        "runtime": mapping(task.get("runtime"), "runtime"),
        "sources": {
            "base_scene": {
                "path": repository_path(base_path),
                "sha256": file_sha256(base_path),
            },
            "task_scene": {
                "path": repository_path(MANIFEST_PATH),
                "sha256": file_sha256(MANIFEST_PATH),
            },
            "task_assets": [
                {"path": repository_path(path), "sha256": file_sha256(path)}
                for path in task_assets
            ],
        },
        "entities": entities,
        "entity_count": len(entities),
        "base_entity_count": len(entity_list(base, "base scene")),
        "task_entity_count": len(task_assets),
    }


def write_effective_scene_report(path: Path) -> None:
    report = effective_scene_report()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
