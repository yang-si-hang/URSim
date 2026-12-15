"""Build the formal UR workcell pose or an explicitly selected layout preview."""

import argparse
import math
import time
from collections.abc import Callable
from pathlib import Path
from typing import Literal, cast

import motrixsim as mx
import numpy as np
import numpy.typing as npt
import yaml
from motrixsim.render import RenderApp

from scripts.control_ur10e import configure_torque_actuators
from scripts.transforms import quaternion_xyzw_to_matrix

ROOT = Path(__file__).resolve().parents[1]
SCENE_PATH = ROOT / "assets/scenes/ur_workcell/scene.yaml"
OPTICAL_TO_MOTRIX_CAMERA = np.diag([1.0, -1.0, -1.0])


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


def vector2_int(value: object, label: str) -> tuple[int, int]:
    if (
        not isinstance(value, list)
        or len(value) != 2
        or not all(isinstance(item, int) and item > 0 for item in value)
    ):
        raise ValueError(f"{label} must contain two positive integers")
    return (int(value[0]), int(value[1]))


def numeric_value(value: object, label: str) -> float:
    if not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be numeric")
    return float(value)


def matrix3(value: object, label: str) -> tuple[tuple[float, float, float], ...]:
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{label} must be a 3x3 matrix")
    rows: list[tuple[float, float, float]] = []
    for row in value:
        if not isinstance(row, list) or len(row) != 3:
            raise ValueError(f"{label} must be a 3x3 matrix")
        if not all(isinstance(item, (int, float)) for item in row):
            raise ValueError(f"{label} must contain only numbers")
        rows.append((float(row[0]), float(row[1]), float(row[2])))
    return tuple(rows)


def make_static_viewer_callback(
    model: mx.SceneModel,
    data: mx.SceneData,
) -> Callable[..., None]:
    """Keep the preview at its loaded pose if the viewer's Play button is used."""
    initial_positions = np.asarray(data.dof_pos, dtype=np.float32).copy()
    stopped_velocities = np.zeros_like(np.asarray(data.dof_vel, dtype=np.float32))
    model.options.disable_gravity = True
    model.options.disable_contacts = True

    def restore_preview_pose(*_callback_args: object) -> None:
        data.set_dof_pos(initial_positions, model)
        data.set_dof_vel(stopped_velocities)
        mx.forward_kinematic(model, data)

    return restore_preview_pose


def camera_mount_rotation_looking_at(
    camera_entity: dict[str, object],
    camera_pose: npt.NDArray[np.float32],
    target_world_m: tuple[float, float, float],
) -> tuple[tuple[float, float, float], ...]:
    """Return a preview-only camera rotation that points its -Z axis at a target."""
    mount_pose = mapping(
        camera_entity.get("mount_pose_on_parent"),
        "ur3e_gemini336_sim_camera.mount_pose_on_parent",
    )
    mount_rotation = (
        np.asarray(
            matrix3(mount_pose.get("rotation_matrix"), "camera rotation_matrix"),
            dtype=np.float64,
        )
        @ OPTICAL_TO_MOTRIX_CAMERA
    )
    camera_rotation = quaternion_xyzw_to_matrix(camera_pose[3:7])
    tool_rotation = camera_rotation @ mount_rotation.T
    camera_position = np.asarray(camera_pose[:3], dtype=np.float64)
    forward = np.asarray(target_world_m, dtype=np.float64) - camera_position
    forward /= np.linalg.norm(forward)
    z_axis = -forward
    world_up = np.asarray([0.0, 0.0, 1.0])
    y_axis = world_up - np.dot(world_up, z_axis) * z_axis
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, z_axis)
    desired_camera_rotation = np.column_stack((x_axis, y_axis, z_axis))
    desired_mount_rotation = tool_rotation.T @ desired_camera_rotation
    return tuple(
        tuple(float(component) for component in row) for row in desired_mount_rotation
    )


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


def quaternion_multiply_xyzw(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def rotate_vector_xyzw(
    quaternion: tuple[float, float, float, float],
    vector: tuple[float, float, float],
) -> tuple[float, float, float]:
    qx, qy, qz, qw = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def rotation_matrix_to_quaternion_xyzw(
    matrix: tuple[tuple[float, float, float], ...],
) -> tuple[float, float, float, float]:
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        x = (matrix[2][1] - matrix[1][2]) / scale
        y = (matrix[0][2] - matrix[2][0]) / scale
        z = (matrix[1][0] - matrix[0][1]) / scale
        w = 0.25 * scale
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
        x = 0.25 * scale
        y = (matrix[0][1] + matrix[1][0]) / scale
        z = (matrix[0][2] + matrix[2][0]) / scale
        w = (matrix[2][1] - matrix[1][2]) / scale
    elif matrix[1][1] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
        x = (matrix[0][1] + matrix[1][0]) / scale
        y = 0.25 * scale
        z = (matrix[1][2] + matrix[2][1]) / scale
        w = (matrix[0][2] - matrix[2][0]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
        x = (matrix[0][2] + matrix[2][0]) / scale
        y = (matrix[1][2] + matrix[2][1]) / scale
        z = 0.25 * scale
        w = (matrix[1][0] - matrix[0][1]) / scale
    return (x, y, z, w)


def find_link(world: mx.msd.World, name: str) -> mx.msd.Link:
    pending = [body.link for body in world.hierarchy.bodies]
    while pending:
        link = pending.pop()
        if link.name == name:
            return link
        pending.extend(link.children)
    raise ValueError(f"Missing link {name} in model")


def add_calibrated_camera(
    robot_world: mx.msd.World,
    camera_entity: dict[str, object],
    fovy_override_deg: float | None = None,
    rotation_matrix_override: tuple[tuple[float, float, float], ...] | None = None,
    camera_name: str = "ur3e_gemini336_camera_C",
) -> None:
    parent_frame = camera_entity.get("parent_frame")
    child_frame = camera_entity.get("child_frame")
    if parent_frame not in {"flange", "tool0"} or child_frame != "C":
        raise ValueError("Calibrated camera must be defined as flange/tool0 to C")

    mount_pose = mapping(
        camera_entity.get("mount_pose_on_parent"),
        "ur3e_gemini336_sim_camera.mount_pose_on_parent",
    )
    resolution = camera_entity.get("resolution_px")
    if (
        not isinstance(resolution, list)
        or len(resolution) != 2
        or not all(isinstance(value, int) and value > 0 for value in resolution)
    ):
        raise ValueError(
            "Calibrated camera resolution_px must contain two positive integers"
        )
    projection = mapping(
        camera_entity.get("native_projection"),
        "ur3e_gemini336_sim_camera.native_projection",
    )
    fovy_deg = projection.get("fovy_deg")
    if not isinstance(fovy_deg, (int, float)):
        raise TypeError("Calibrated camera fovy_deg must be numeric")

    calibrated_rotation = (
        np.asarray(
            matrix3(
                mount_pose.get("rotation_matrix"),
                "calibrated camera rotation_matrix",
            ),
            dtype=np.float64,
        )
        @ OPTICAL_TO_MOTRIX_CAMERA
    )
    camera_rotation = (
        rotation_matrix_override
        if rotation_matrix_override is not None
        else tuple(
            tuple(float(component) for component in row) for row in calibrated_rotation
        )
    )
    camera = mx.msd.Camera(
        name=camera_name,
        position=vector3(
            mount_pose.get("translation_m"), "calibrated camera translation_m"
        ),
        orientation=rotation_matrix_to_quaternion_xyzw(camera_rotation),
        position_track=mx.msd.PositionTrack.FixedLocal,
        rotation_track=mx.msd.RotationTrack.FixedLocal,
        fovy=float(fovy_override_deg if fovy_override_deg is not None else fovy_deg),
        resolution_x=resolution[0],
        resolution_y=resolution[1],
    )
    find_link(robot_world, parent_frame).cameras.append(camera)


def inverse_brown_conrady_map(
    width: int,
    height: int,
    intrinsics_px: tuple[float, float, float, float],
    distortion_coefficients: tuple[float, float, float, float, float],
) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
    """Map each distorted output pixel to its ideal normalized camera ray."""
    fx, fy, cx, cy = intrinsics_px
    k1, k2, p1, p2, k3 = distortion_coefficients
    output_x, output_y = np.meshgrid(
        np.arange(width, dtype=np.float64),
        np.arange(height, dtype=np.float64),
    )
    distorted_x = (output_x - cx) / fx
    distorted_y = (output_y - cy) / fy
    undistorted_x = distorted_x.copy()
    undistorted_y = distorted_y.copy()

    for _ in range(10):
        radius_squared = undistorted_x**2 + undistorted_y**2
        radius_fourth = radius_squared**2
        radius_sixth = radius_fourth * radius_squared
        radial = 1.0 + k1 * radius_squared + k2 * radius_fourth + k3 * radius_sixth
        tangent_x = 2.0 * p1 * undistorted_x * undistorted_y + p2 * (
            radius_squared + 2.0 * undistorted_x**2
        )
        tangent_y = (
            p1 * (radius_squared + 2.0 * undistorted_y**2)
            + 2.0 * p2 * undistorted_x * undistorted_y
        )
        undistorted_x = (distorted_x - tangent_x) / radial
        undistorted_y = (distorted_y - tangent_y) / radial
    return undistorted_x, undistorted_y


def overscan_fovy_deg(
    width: int,
    height: int,
    undistorted_x: npt.NDArray[np.float64],
    undistorted_y: npt.NDArray[np.float64],
) -> float:
    """Choose a slightly wider source view so every output pixel has a source."""
    max_x = float(np.max(np.abs(undistorted_x)))
    max_y = float(np.max(np.abs(undistorted_y)))
    source_cx = width / 2.0
    source_cy = height / 2.0
    available_x = min(source_cx, width - 1.0 - source_cx) - 1.0
    available_y = min(source_cy, height - 1.0 - source_cy) - 1.0
    source_focal = min(available_x / max_x, available_y / max_y)
    if not math.isfinite(source_focal) or source_focal <= 0.0:
        raise ValueError("Could not derive a valid overscan camera field of view")
    return math.degrees(2.0 * math.atan(height / (2.0 * source_focal)))


def distort_camera_image(
    image: npt.NDArray[np.uint8],
    undistorted_x: npt.NDArray[np.float64],
    undistorted_y: npt.NDArray[np.float64],
    source_fovy_deg: float,
) -> npt.NDArray[np.uint8]:
    """Remap an overscanned pinhole render to the calibrated distorted image."""
    if image.ndim != 3 or image.shape[2] not in (3, 4):
        raise ValueError("Camera image must have shape (height, width, 3 or 4)")
    if image.dtype != np.uint8:
        raise ValueError("Camera image pixels must use uint8 values")

    height, width, _ = image.shape
    source_focal = height / (2.0 * math.tan(math.radians(source_fovy_deg) / 2.0))
    source_cx = width / 2.0
    source_cy = height / 2.0
    source_x = source_focal * undistorted_x + source_cx
    source_y = source_focal * undistorted_y + source_cy
    valid = (
        (source_x >= 0.0)
        & (source_x <= width - 1.0)
        & (source_y >= 0.0)
        & (source_y <= height - 1.0)
    )

    x0 = np.floor(source_x).astype(np.intp)
    y0 = np.floor(source_y).astype(np.intp)
    x1 = np.minimum(x0 + 1, width - 1)
    y1 = np.minimum(y0 + 1, height - 1)
    x0 = np.clip(x0, 0, width - 1)
    y0 = np.clip(y0, 0, height - 1)
    weight_x = (source_x - x0)[..., np.newaxis]
    weight_y = (source_y - y0)[..., np.newaxis]

    source = image.astype(np.float64)
    top = source[y0, x0] * (1.0 - weight_x) + source[y0, x1] * weight_x
    bottom = source[y1, x0] * (1.0 - weight_x) + source[y1, x1] * weight_x
    pixels = top * (1.0 - weight_y) + bottom * weight_y
    pixels[~valid] = 0.0
    return np.rint(np.clip(pixels, 0.0, 255.0)).astype(np.uint8)


def capture_calibrated_camera(
    model: mx.SceneModel,
    data: mx.SceneData,
    camera_entity: dict[str, object],
    output_directory: Path,
    camera_name: str,
) -> None:
    camera_id = camera_entity.get("id")
    if not isinstance(camera_id, str):
        raise TypeError("Calibrated camera entity must have a string id")
    width, height = vector2_int(
        camera_entity.get("resolution_px"),
        f"{camera_id}.resolution_px",
    )
    intrinsic_values = mapping(
        camera_entity.get("intrinsics_px"),
        f"{camera_id}.intrinsics_px",
    )
    intrinsics = tuple(
        numeric_value(intrinsic_values.get(key), f"intrinsics_px.{key}")
        for key in ("fx", "fy", "cx", "cy")
    )
    if intrinsics[0] <= 0.0 or intrinsics[1] <= 0.0:
        raise ValueError("Camera focal lengths fx and fy must be positive")
    distortion = mapping(
        camera_entity.get("distortion"),
        f"{camera_id}.distortion",
    )
    if distortion.get("model") != "BROWN_CONRADY":
        raise ValueError("Only BROWN_CONRADY distortion is supported")
    if distortion.get("coefficient_order") != ["k1", "k2", "p1", "p2", "k3"]:
        raise ValueError("Brown-Conrady coefficient_order must be [k1, k2, p1, p2, k3]")
    raw_coefficients = distortion.get("coefficients")
    if (
        not isinstance(raw_coefficients, list)
        or len(raw_coefficients) != 5
        or not all(isinstance(value, (int, float)) for value in raw_coefficients)
    ):
        raise ValueError("Brown-Conrady coefficients must contain k1, k2, p1, p2, k3")
    coefficients = cast(
        tuple[float, float, float, float, float],
        tuple(float(value) for value in raw_coefficients),
    )
    projection = mapping(
        camera_entity.get("native_projection"),
        f"{camera_id}.native_projection",
    )
    numeric_value(projection.get("fovy_deg"), "native_projection.fovy_deg")
    undistorted_x, undistorted_y = inverse_brown_conrady_map(
        width,
        height,
        cast(tuple[float, float, float, float], intrinsics),
        coefficients,
    )
    source_fovy_deg = overscan_fovy_deg(width, height, undistorted_x, undistorted_y)

    if not output_directory.is_absolute():
        output_directory = ROOT / output_directory
    output_directory = output_directory.resolve()
    outputs_root = (ROOT / "outputs").resolve()
    if not output_directory.is_relative_to(outputs_root):
        raise ValueError(
            "Camera capture output must be inside the repository outputs directory"
        )
    output_directory.mkdir(parents=True, exist_ok=True)

    matching_cameras = [
        camera for camera in model.cameras.cameras if camera.name.endswith(camera_name)
    ]
    if len(matching_cameras) != 1:
        raise ValueError(
            f"Expected one camera ending in {camera_name}, found {len(matching_cameras)}"
        )
    model_camera = matching_cameras[0]
    model_camera.set_render_target("image", width, height)
    with RenderApp(headless=True) as render_app:
        render_app.launch(model)
        render_app.set_all_scene_vis(True)
        render_app.sync(data, wait=True)
        time.sleep(1.0)
        render_app.sync(data, wait=True)
        render_camera = render_app.get_camera(model_camera.index)
        if render_camera is None:
            raise RuntimeError(f"Missing render camera {camera_name}")
        capture = render_camera.capture()
        render_app.sync(data, wait=True)
        if capture.state == "pending":
            render_app.sync(data, wait=True)
        if capture.state != "done":
            raise RuntimeError(f"Camera capture ended in state {capture.state}")
        raw_image = capture.take_image()
        if raw_image is None:
            raise RuntimeError("MotrixSim camera capture returned no image")
        raw_pixels = np.asarray(raw_image.pixels, dtype=np.uint8)
        if raw_pixels.shape[:2] != (height, width):
            raise ValueError(
                f"Captured image has shape {raw_pixels.shape}, expected {height}x{width}"
            )

        raw_path = output_directory / "gemini336_camera_raw_overscan.png"
        distorted_path = output_directory / "gemini336_camera_distorted.png"
        raw_image.save_to_disk(str(raw_path))
        distorted_pixels = distort_camera_image(
            raw_pixels,
            undistorted_x,
            undistorted_y,
            source_fovy_deg,
        )
        processed_image = render_app.create_image(
            np.ascontiguousarray(distorted_pixels),
            is_srgb=True,
            keep_in_cpu=True,
        )
        processed_image.save_to_disk(str(distorted_path))

    print(f"Saved raw camera image: {raw_path}", flush=True)
    print(f"Saved distorted camera image: {distorted_path}", flush=True)
    print(f"Overscan source vertical FOV: {source_fovy_deg:.6f} deg", flush=True)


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


def configure_white_resin_material(material: mx.msd.Material) -> None:
    material.color = [0.96, 0.96, 0.93, 1.0]
    material.metallic = 0.0
    material.roughness = 0.72
    material.reflectance = 0.12
    material.specular_color = [0.96, 0.96, 0.93, 1.0]


def configure_camera_plastic_material(material: mx.msd.Material) -> None:
    material.color = [0.025, 0.028, 0.032, 1.0]
    material.metallic = 0.0
    material.roughness = 0.68
    material.reflectance = 0.08
    material.specular_color = [0.10, 0.10, 0.11, 1.0]


def camera_preview_world(camera_entity: dict[str, object]) -> mx.msd.World:
    """Load a camera shell for preview, removing URDF sensor-frame proxy meshes."""
    camera_world = mx.msd.from_file(str(asset_path(camera_entity)))
    camera_world.hierarchy.bodies[0].free = None
    camera_plastic = mx.msd.Material()
    camera_plastic.name = "gemini336_black_plastic"
    configure_camera_plastic_material(camera_plastic)
    camera_world.assets.materials[camera_plastic.name] = camera_plastic
    pending_links = [camera_world.hierarchy.bodies[0].link]
    while pending_links:
        camera_link = pending_links.pop()
        pending_links.extend(camera_link.children)
        if camera_link.name == "camera_link":
            for geom in camera_link.geoms:
                if geom.visual.group == 2:
                    geom.visual.material = camera_plastic.name
        else:
            camera_link.geoms.clear()
    return camera_world


def add_ur10e_recording_camera(
    camera_world: mx.msd.World,
    resolution_px: tuple[int, int],
    fovy_deg: float,
) -> None:
    """Attach a pinhole render camera to the Gemini color optical frame."""
    optical_frame = find_link(camera_world, "camera_color_optical_frame")
    optical_frame.cameras.append(
        mx.msd.Camera(
            name="ur10e_gemini336_camera_capture",
            position=(0.0, 0.0, 0.0),
            orientation=(1.0, 0.0, 0.0, 0.0),
            position_track=mx.msd.PositionTrack.FixedLocal,
            rotation_track=mx.msd.RotationTrack.FixedLocal,
            fovy=fovy_deg,
            resolution_x=resolution_px[0],
            resolution_y=resolution_px[1],
        )
    )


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


def coordinate_frame_world(
    name: str,
    axis_length_m: float,
    *,
    origin_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rotation_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
    axis_rgba: tuple[str, str, str] = (
        "1 0.08 0.08 1",
        "0.08 1 0.08 1",
        "0.08 0.28 1 1",
    ),
    origin_rgba: str = "1 0.82 0.05 1",
) -> mx.msd.World:
    """Create a colored XYZ triad at a chosen point in the parent link frame."""
    xml = f'''<mujoco model="{name}">
      <worldbody>
        <body name="frame_axes" pos="{origin_m[0]} {origin_m[1]} {origin_m[2]}"
          quat="{rotation_wxyz[0]} {rotation_wxyz[1]} {rotation_wxyz[2]} {rotation_wxyz[3]}">
          <geom name="origin_marker" type="sphere" size="0.004"
            rgba="{origin_rgba}" contype="0" conaffinity="0" group="2"/>
          <geom name="x_axis" type="capsule" fromto="0 0 0 {axis_length_m} 0 0"
            size="0.0025" rgba="{axis_rgba[0]}" contype="0" conaffinity="0" group="2"/>
          <geom name="y_axis" type="capsule" fromto="0 0 0 0 {axis_length_m} 0"
            size="0.0025" rgba="{axis_rgba[1]}" contype="0" conaffinity="0" group="2"/>
          <geom name="z_axis" type="capsule" fromto="0 0 0 0 0 {axis_length_m}"
            size="0.0025" rgba="{axis_rgba[2]}" contype="0" conaffinity="0" group="2"/>
        </body>
      </worldbody>
    </mujoco>'''
    return mx.msd.from_str(xml)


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
    pose_config_path: Path,
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    position, default_rotation = preview_pose(entity)
    if not pose_config_path.exists():
        return position, default_rotation

    pose_config = mapping(yaml.safe_load(pose_config_path.read_text()), "robot_poses")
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


def robot_controller_base_pose_on_table(
    entity: dict[str, object],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """Return the scene's declared controller base, in optical-table coordinates."""
    formal_pose = mapping(
        entity.get("base_pose_on_table"),
        f"{entity.get('id')}.base_pose_on_table",
    )
    position = vector3(
        formal_pose.get("translation_m"),
        f"{entity.get('id')}.base_pose_on_table.translation_m",
    )
    rotation_rpy = vector3(
        formal_pose.get("rotation_rpy_rad"),
        f"{entity.get('id')}.base_pose_on_table.rotation_rpy_rad",
    )
    return position, rpy_to_quaternion_xyzw(rotation_rpy)


def resolve_controller_base_pose_world(robot_id: str) -> tuple[float, ...]:
    """Resolve a robot's formal controller base from the scene manifest."""
    config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    entities = entity_map(config)
    robot = entities.get(robot_id)
    if robot is None or robot.get("kind") != "robot":
        raise ValueError(f"Scene has no robot entity {robot_id!r}")
    table = entities.get("optical_table")
    if table is None:
        raise ValueError("Scene has no optical_table entity")
    table_pose = mapping(table.get("pose_in_world"), "optical_table.pose_in_world")
    table_position = vector3(
        table_pose.get("translation_m"), "optical_table.pose_in_world.translation_m"
    )
    table_rotation = rpy_to_quaternion_xyzw(
        vector3(
            table_pose.get("rotation_rpy_rad"),
            "optical_table.pose_in_world.rotation_rpy_rad",
        )
    )
    base_position_table, base_rotation_table = robot_controller_base_pose_on_table(
        robot
    )
    offset_world = rotate_vector_xyzw(table_rotation, base_position_table)
    base_position_world = tuple(
        table_position[index] + offset_world[index] for index in range(3)
    )
    base_rotation_world = quaternion_multiply_xyzw(table_rotation, base_rotation_table)
    return (*base_position_world, *base_rotation_world)


def robot_formal_pose(
    entity: dict[str, object],
    table_position_world: tuple[float, float, float],
    table_rotation_world: tuple[float, float, float, float],
    pose_mode: Literal["formal", "preview"],
    preview_pose_config_path: Path,
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """Resolve a robot model-root pose from formal base data or preview edits."""
    if pose_mode == "preview":
        table_position, table_rotation = robot_preview_pose(
            entity, preview_pose_config_path
        )
    else:
        base_position, base_rotation = robot_controller_base_pose_on_table(entity)
        root_offset = mapping(
            entity.get("controller_base_to_model_root"),
            f"{entity.get('id')}.controller_base_to_model_root",
        )
        offset_translation = vector3(
            root_offset.get("translation_m"),
            f"{entity.get('id')}.controller_base_to_model_root.translation_m",
        )
        offset_rotation_rpy = vector3(
            root_offset.get("rotation_rpy_rad"),
            f"{entity.get('id')}.controller_base_to_model_root.rotation_rpy_rad",
        )
        local_root_translation = rotate_vector_xyzw(base_rotation, offset_translation)
        table_position = tuple(
            base_position[index] + local_root_translation[index] for index in range(3)
        )
        table_rotation = quaternion_multiply_xyzw(
            base_rotation,
            rpy_to_quaternion_xyzw(offset_rotation_rpy),
        )

    rotated_table_position = rotate_vector_xyzw(table_rotation_world, table_position)
    world_position = tuple(
        table_position_world[index] + rotated_table_position[index]
        for index in range(3)
    )
    world_rotation = quaternion_multiply_xyzw(table_rotation_world, table_rotation)
    return world_position, world_rotation


def set_initial_joint_positions(
    model: mx.SceneModel,
    data: mx.SceneData,
    entity: dict[str, object],
    actuation_mode: Literal["position", "torque"],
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
    if actuation_mode == "position" and robot_id == "ur10e":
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
    elif actuation_mode == "torque":
        controls = data.actuator_ctrls
        for actuator_suffix in (
            "shoulder_pan",
            "shoulder_lift",
            "elbow",
            "wrist_1",
            "wrist_2",
            "wrist_3",
        ):
            actuator_name = f"{robot_id}_{actuator_suffix}"
            actuator_index = model.get_actuator_index(actuator_name)
            if actuator_index is None:
                raise ValueError(
                    f"Missing torque actuator {actuator_name} in built scene"
                )
            controls[actuator_index] = 0.0
        data.actuator_ctrls = controls
    mx.forward_kinematic(model, data)
    print(
        f"Applied initial joint positions for {robot_id}: {raw_positions} rad",
        flush=True,
    )


def build_workcell(
    extra_assets: tuple[
        tuple[
            Path,
            tuple[float, float, float],
            tuple[float, float, float, float],
            str,
        ],
        ...,
    ] = (),
    extra_worlds: tuple[
        tuple[
            mx.msd.World,
            tuple[float, float, float],
            tuple[float, float, float, float],
            str,
        ],
        ...,
    ] = (),
    extra_cameras: tuple[mx.msd.Camera, ...] = (),
    *,
    actuation_mode: Literal["position", "torque"] = "position",
    pose_mode: Literal["formal", "preview"] = "formal",
    show_fixture_frames: bool = False,
    show_raw_stl_frame: bool = False,
    camera_fovy_override_deg: float | None = None,
    ur10e_calibrated_camera_fovy_override_deg: float | None = None,
    camera_rotation_matrix_override: tuple[tuple[float, float, float], ...]
    | None = None,
    ur10e_camera_capture_config: dict[str, object] | None = None,
    disable_collision_asset_prefixes: tuple[str, ...] = (),
) -> tuple[mx.SceneModel, mx.SceneData]:
    config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    layout = mapping(config.get("layout"), "layout")
    pose_config_value = layout.get("preview_pose_config")
    if pose_mode == "preview" and not isinstance(pose_config_value, str):
        raise TypeError("layout.preview_pose_config must be a relative path")
    pose_config_path = (
        (SCENE_PATH.parent / pose_config_value).resolve()
        if isinstance(pose_config_value, str)
        else SCENE_PATH.parent / "robot_poses.yaml"
    )

    entities = entity_map(config)
    table = entities["optical_table"]
    table_pose = mapping(table.get("pose_in_world"), "optical_table.pose_in_world")
    table_position = vector3(table_pose.get("translation_m"), "table translation_m")
    table_rpy = vector3(table_pose.get("rotation_rpy_rad"), "table rotation_rpy_rad")
    table_rotation = rpy_to_quaternion_xyzw(table_rpy)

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
        robot_position, fixture_rotation = robot_formal_pose(
            entities[robot_id],
            table_position,
            table_rotation,
            pose_mode,
            pose_config_path,
        )
        fixture_position = (robot_position[0], robot_position[1], table_position[2])
        fixture_world = mx.msd.from_file(str(asset_path(fixture)))
        configure_anodized_material(fixture_world.assets.materials["anodized_aluminum"])
        world.attach(
            fixture_world,
            other_translation=(
                fixture_position[0],
                fixture_position[1],
                fixture_position[2],
            ),
            other_rotation=fixture_rotation,
        )

    ur10e = mx.msd.from_file(str(asset_path(entities["ur10e"])))
    if actuation_mode == "torque":
        configure_torque_actuators(ur10e, "ur10e")
    configure_robot_materials(ur10e)
    add_calibrated_camera(
        ur10e,
        entities["ur10e_gemini336_sim_camera"],
        ur10e_calibrated_camera_fovy_override_deg,
        camera_name="ur10e_gemini336_camera_C",
    )
    wrist_fixture_entity = entities["gemini336_wrist_fixture"]
    wrist_fixture = mx.msd.from_file(str(asset_path(wrist_fixture_entity)))
    configure_white_resin_material(
        wrist_fixture.assets.materials["fixture_white_resin"]
    )
    gripper_entity = entities["robotiq_2f85"]
    gripper = mx.msd.from_file(str(asset_path(gripper_entity)))
    # Confirmed mount: the Robotiq base_mount four-hole face contacts the
    # fixture's outer STL z=0 face; jaws point away from the fixture.
    wrist_fixture.attach(
        gripper,
        self_link_name="gemini336_wrist_fixture",
        other_link_name="base_mount",
        other_translation=(0.0, 0.0, 0.0),
        other_rotation=(1.0, 0.0, 0.0, 0.0),
        other_prefix="robotiq_",
    )
    ur10e_camera_entity = entities["gemini336_camera_ur10e"]
    ur10e_camera = camera_preview_world(ur10e_camera_entity)
    if ur10e_camera_capture_config is not None:
        capture_resolution = vector2_int(
            ur10e_camera_capture_config.get("resolution_px"),
            "gemini336_camera_ur10e recording resolution_px",
        )
        capture_fovy = numeric_value(
            ur10e_camera_capture_config.get("fovy_deg"),
            "gemini336_camera_ur10e recording fovy_deg",
        )
        if not 0.0 < capture_fovy < 180.0:
            raise ValueError(
                "UR10e Gemini 336 recording fovy_deg must be between 0 and 180"
            )
        add_ur10e_recording_camera(
            ur10e_camera,
            capture_resolution,
            capture_fovy,
        )
    ur10e_camera_pose = mapping(
        ur10e_camera_entity.get("mount_pose_on_parent"),
        "gemini336_camera_ur10e.mount_pose_on_parent",
    )
    # The slanted fixture face has a 45 mm hole pair. Align it to the camera's
    # rear holes and place the rear face on the fixture's exposed surface.
    if show_fixture_frames:
        ur10e_camera.attach(
            coordinate_frame_world(
                "gemini336_ur10e_camera_link_frame",
                0.055,
                origin_rgba="1 0.2 0.75 1",
            ),
            self_link_name="camera_link",
            other_link_name="frame_axes",
            other_prefix="debug_ur10e_camera_",
        )
        ur10e_camera.attach(
            coordinate_frame_world(
                "gemini336_ur10e_optical_frame",
                0.045,
                axis_rgba=("1 0.25 0.85 1", "0.15 1 0.9 1", "1 0.8 0.1 1"),
                origin_rgba="1 0.25 0.85 1",
            ),
            self_link_name="camera_color_optical_frame",
            other_link_name="frame_axes",
            other_prefix="debug_ur10e_optical_",
        )
    wrist_fixture.attach(
        ur10e_camera,
        self_link_name="gemini336_wrist_fixture",
        other_link_name="camera_link",
        other_translation=vector3(
            ur10e_camera_pose.get("translation_m"), "UR10e camera translation_m"
        ),
        other_rotation=rpy_to_quaternion_xyzw(
            vector3(
                ur10e_camera_pose.get("rotation_rpy_rad"),
                "UR10e camera rotation_rpy_rad",
            )
        ),
        other_prefix="ur10e_gemini336_",
    )
    # Fixture datum is aligned with the UR10e flange frame at the physical
    # outward face center; fixture -Z maps to flange +Z and fixture +Y to
    # flange -Y (a 180-degree rotation around flange X).
    ur10e.attach(
        wrist_fixture,
        self_link_name="flange",
        other_link_name="gemini336_wrist_fixture",
        other_translation=(0.0, 0.0, 0.007),
        other_rotation=(1.0, 0.0, 0.0, 0.0),
        other_prefix="gemini336_wrist_",
    )
    if show_fixture_frames:
        ur10e.attach(
            coordinate_frame_world(
                "ur10e_flange_frame",
                0.065,
                origin_rgba="1 0.82 0.05 1",
            ),
            self_link_name="flange",
            other_link_name="frame_axes",
            other_translation=(0.0, 0.0, 0.007),
            other_rotation=(0.0, 0.0, 0.0, 1.0),
            other_prefix="debug_ur10e_attachment_",
        )
        ur10e.attach(
            coordinate_frame_world(
                "gemini336_wrist_fixture_datum_frame",
                0.09,
                axis_rgba=("1 0.35 0.05 1", "0.1 0.9 0.95 1", "0.25 0.55 1 1"),
                origin_rgba="1 0.2 0.75 1",
            ),
            self_link_name="flange",
            other_link_name="frame_axes",
            other_translation=(0.0, 0.0, 0.007),
            other_rotation=(1.0, 0.0, 0.0, 0.0),
            other_prefix="debug_wrist_fixture_datum_",
        )
        calibrated_camera = mapping(
            entities["ur10e_gemini336_sim_camera"].get("mount_pose_on_parent"),
            "ur10e_gemini336_sim_camera.mount_pose_on_parent",
        )
        calibrated_rotation_xyzw = rotation_matrix_to_quaternion_xyzw(
            matrix3(
                calibrated_camera.get("rotation_matrix"),
                "UR10e calibrated camera rotation_matrix",
            )
        )
        ur10e.attach(
            coordinate_frame_world(
                "ur10e_calibrated_C_frame",
                0.045,
                axis_rgba=("1 0.55 0.05 1", "0.2 0.85 1 1", "0.95 0.1 0.15 1"),
                origin_rgba="0.95 0.1 0.15 1",
            ),
            self_link_name="flange",
            other_link_name="frame_axes",
            other_translation=vector3(
                calibrated_camera.get("translation_m"),
                "UR10e calibrated camera translation_m",
            ),
            other_rotation=(
                calibrated_rotation_xyzw[3],
                calibrated_rotation_xyzw[0],
                calibrated_rotation_xyzw[1],
                calibrated_rotation_xyzw[2],
            ),
            other_prefix="debug_ur10e_calibrated_C_",
        )

    ur10e_position, ur10e_rotation = robot_formal_pose(
        entities["ur10e"], table_position, table_rotation, pose_mode, pose_config_path
    )
    world.attach(
        ur10e,
        other_translation=ur10e_position,
        other_rotation=ur10e_rotation,
        other_prefix="ur10e_",
    )

    ur3e = mx.msd.from_file(str(asset_path(entities["ur3e"])))
    if actuation_mode == "torque":
        configure_torque_actuators(ur3e, "ur3e")
    add_calibrated_camera(
        ur3e,
        entities["ur3e_gemini336_sim_camera"],
        camera_fovy_override_deg,
        camera_rotation_matrix_override,
        camera_name="ur3e_gemini336_camera_C",
    )
    ur3e_mount = entities["ur3e_gemini336_base_mount"]
    mount_pose = mapping(
        ur3e_mount.get("mount_pose_on_parent"),
        "ur3e_gemini336_base_mount.mount_pose_on_parent",
    )
    ur3e_mount_world = mx.msd.from_file(str(asset_path(ur3e_mount)))
    configure_white_resin_material(ur3e_mount_world.assets.materials["white_resin"])
    ur3e.attach(
        ur3e_mount_world,
        self_link_name="flange",
        other_link_name="gemini336_base_fixture",
        other_translation=vector3(
            mount_pose.get("translation_m"), "mount translation_m"
        ),
        other_rotation=rpy_to_quaternion_xyzw(
            vector3(mount_pose.get("rotation_rpy_rad"), "mount rotation_rpy_rad")
        ),
    )
    camera_entity = entities["gemini336_camera"]
    camera_pose = mapping(
        camera_entity.get("mount_pose_on_parent"),
        "gemini336_camera.mount_pose_on_parent",
    )
    camera_world = camera_preview_world(camera_entity)
    ur3e.attach(
        camera_world,
        self_link_name="gemini336_base_fixture",
        other_link_name="camera_link",
        other_translation=vector3(
            camera_pose.get("translation_m"), "camera translation_m"
        ),
        other_rotation=rpy_to_quaternion_xyzw(
            vector3(camera_pose.get("rotation_rpy_rad"), "camera rotation_rpy_rad")
        ),
        other_prefix="gemini336_",
    )
    if show_fixture_frames:
        ur3e.attach(
            coordinate_frame_world(
                "ur3e_flange_interface_frame",
                0.06,
                # Interface XYZ = flange (+Y, +Z, +X); +Z is the
                # physical flange-face normal for this URDF convention.
                rotation_wxyz=(0.5, 0.5, 0.5, 0.5),
            ),
            self_link_name="flange",
            other_link_name="frame_axes",
            other_prefix="debug_flange_interface_frame_",
        )
        ur3e.attach(
            coordinate_frame_world(
                "gemini336_fixture_mount_frame",
                0.09,
                origin_m=(0.0315, 0.0, 0.0315),
                # Mount-frame XYZ maps to STL (+X, +Z, -Y), so +Z points
                # outward from the y=0 mounting face.
                rotation_wxyz=(2**-0.5, 2**-0.5, 0.0, 0.0),
            ),
            self_link_name="gemini336_base_fixture",
            other_link_name="frame_axes",
            other_prefix="debug_fixture_mount_frame_",
        )
    if show_raw_stl_frame:
        ur3e.attach(
            coordinate_frame_world(
                "gemini336_raw_stl_frame",
                0.03,
                axis_rgba=(
                    "1 0.45 0.05 1",
                    "0.8 0.1 0.9 1",
                    "0.05 0.8 0.9 1",
                ),
                origin_rgba="1 0.2 0.6 1",
            ),
            self_link_name="gemini336_base_fixture",
            other_link_name="frame_axes",
            other_prefix="debug_raw_stl_frame_",
        )
    ur3e_position, ur3e_rotation = robot_formal_pose(
        entities["ur3e"], table_position, table_rotation, pose_mode, pose_config_path
    )
    world.attach(
        ur3e,
        other_translation=ur3e_position,
        other_rotation=ur3e_rotation,
        other_prefix="ur3e_",
    )

    for extra_asset_path, position, rotation, prefix in extra_assets:
        extra_asset = mx.msd.from_file(str(extra_asset_path))
        if prefix in disable_collision_asset_prefixes:
            disabled_geoms = disable_asset_collision_geometries(extra_asset)
            if not disabled_geoms:
                raise ValueError(
                    f"No C_ collision geometries found in asset {extra_asset_path}"
                )
        world.attach(
            extra_asset,
            other_translation=position,
            other_rotation=rotation,
            other_prefix=prefix,
        )

    for extra_world, position, rotation, prefix in extra_worlds:
        world.attach(
            extra_world,
            other_translation=position,
            other_rotation=rotation,
            other_prefix=prefix,
        )

    world.hierarchy.cameras.extend(extra_cameras)
    model = world.build()
    data = mx.SceneData(model)
    set_initial_joint_positions(model, data, entities["ur10e"], actuation_mode)
    set_initial_joint_positions(model, data, entities["ur3e"], actuation_mode)
    return model, data


def disable_asset_collision_geometries(asset: mx.msd.World) -> tuple[str, ...]:
    """Disable the C_-prefixed collision geoms in an in-memory MSD asset."""
    disabled: list[str] = []

    def visit_link(link: mx.msd.Link) -> None:
        for geom in link.geoms:
            if isinstance(geom.name, str) and geom.name.startswith("C_"):
                geom.collision_mask = mx.msd.CollisionMask.non_collidable()
                disabled.append(geom.name)
        for child in link.children:
            visit_link(child)

    for body in asset.hierarchy.bodies:
        visit_link(body.link)
    return tuple(disabled)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--preview-poses",
        action="store_true",
        help="use the editable robot_poses.yaml model-root overrides instead of formal base poses",
    )
    parser.add_argument(
        "--show-fixture-frames",
        action="store_true",
        help="draw flange, fixture, physical optical, and calibrated camera frames",
    )
    parser.add_argument(
        "--show-raw-stl-frame",
        action="store_true",
        help="also draw axes of the STL vertex coordinate system at its origin",
    )
    parser.add_argument(
        "--capture-ur3e-camera",
        type=Path,
        metavar="OUTPUT_DIR",
        help="capture UR3e raw and Brown-Conrady distorted images under outputs/",
    )
    parser.add_argument(
        "--capture-ur10e-camera",
        type=Path,
        metavar="OUTPUT_DIR",
        help="capture UR10e raw and Brown-Conrady distorted images under outputs/",
    )
    parser.add_argument(
        "--camera-look-at-table",
        action="store_true",
        help="aim the virtual camera at the table center for preview diagnostics",
    )
    args = parser.parse_args()
    if args.capture_ur3e_camera is not None and args.capture_ur10e_camera is not None:
        parser.error("choose only one calibrated camera capture option")
    capture_output: Path | None = (
        args.capture_ur3e_camera
        if args.capture_ur3e_camera is not None
        else args.capture_ur10e_camera
    )
    capture_robot_id = (
        "ur3e"
        if args.capture_ur3e_camera is not None or args.capture_ur10e_camera is None
        else "ur10e"
    )
    camera_entity: dict[str, object] | None = None
    camera_fovy_override_deg: float | None = None
    ur10e_camera_fovy_override_deg: float | None = None
    if capture_output is not None:
        scene = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
        camera_entity = entity_map(scene)[f"{capture_robot_id}_gemini336_sim_camera"]
        width, height = vector2_int(
            camera_entity.get("resolution_px"),
            f"{capture_robot_id}_gemini336_sim_camera.resolution_px",
        )
        intrinsics_raw = mapping(
            camera_entity.get("intrinsics_px"),
            f"{capture_robot_id}_gemini336_sim_camera.intrinsics_px",
        )
        intrinsics = cast(
            tuple[float, float, float, float],
            tuple(
                numeric_value(intrinsics_raw.get(key), f"intrinsics_px.{key}")
                for key in ("fx", "fy", "cx", "cy")
            ),
        )
        distortion = mapping(
            camera_entity.get("distortion"),
            f"{capture_robot_id}_gemini336_sim_camera.distortion",
        )
        coefficients_raw = distortion.get("coefficients")
        if (
            not isinstance(coefficients_raw, list)
            or len(coefficients_raw) != 5
            or not all(isinstance(value, (int, float)) for value in coefficients_raw)
        ):
            raise ValueError("Brown-Conrady coefficients must contain five numbers")
        coefficients = cast(
            tuple[float, float, float, float, float],
            tuple(float(value) for value in coefficients_raw),
        )
        undistorted_x, undistorted_y = inverse_brown_conrady_map(
            width, height, intrinsics, coefficients
        )
        capture_fovy_override_deg = overscan_fovy_deg(
            width, height, undistorted_x, undistorted_y
        )
        if capture_robot_id == "ur3e":
            camera_fovy_override_deg = capture_fovy_override_deg
        else:
            ur10e_camera_fovy_override_deg = capture_fovy_override_deg
    model, data = build_workcell(
        pose_mode="preview" if args.preview_poses else "formal",
        show_fixture_frames=args.show_fixture_frames,
        show_raw_stl_frame=args.show_raw_stl_frame,
        camera_fovy_override_deg=camera_fovy_override_deg,
        ur10e_calibrated_camera_fovy_override_deg=ur10e_camera_fovy_override_deg,
    )
    camera_rotation_matrix_override = None
    if args.camera_look_at_table:
        if camera_entity is None:
            scene = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
            camera_entity = entity_map(scene)["ur3e_gemini336_sim_camera"]
        camera_name = f"{capture_robot_id}_gemini336_camera_C"
        matching_cameras = [
            camera
            for camera in model.cameras.cameras
            if camera.name.endswith(camera_name)
        ]
        if len(matching_cameras) != 1:
            raise ValueError(
                f"Expected one camera ending in {camera_name}, found {len(matching_cameras)}"
            )
        camera = matching_cameras[0]
        camera_rotation_matrix_override = camera_mount_rotation_looking_at(
            camera_entity,
            np.asarray(camera.get_pose(data), dtype=np.float32),
            (0.0, 0.0, 0.8),
        )
        model, data = build_workcell(
            pose_mode="preview" if args.preview_poses else "formal",
            show_fixture_frames=args.show_fixture_frames,
            show_raw_stl_frame=args.show_raw_stl_frame,
            camera_fovy_override_deg=camera_fovy_override_deg,
            ur10e_calibrated_camera_fovy_override_deg=ur10e_camera_fovy_override_deg,
            camera_rotation_matrix_override=camera_rotation_matrix_override,
        )
    if capture_output is not None:
        if camera_entity is None:
            raise RuntimeError("Camera configuration was not loaded for capture")
        capture_calibrated_camera(
            model,
            data,
            camera_entity,
            capture_output,
            camera_name=f"{capture_robot_id}_gemini336_camera_C",
        )
        return
    mode_label = "preview override" if args.preview_poses else "formal scene pose"
    print(f"Showing workcell using {mode_label}.")
    mx.viewer.launch(
        model,
        data,
        callback=make_static_viewer_callback(model, data),
    )


if __name__ == "__main__":
    main()
